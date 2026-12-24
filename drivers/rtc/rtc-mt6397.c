// SPDX-License-Identifier: GPL-2.0-only
/*
* Copyright (c) 2014-2015 MediaTek Inc.
* Author: Tianping.Fang <tianping.fang@mediatek.com>
*/

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/mfd/mt6397/rtc.h>

/*
 * The YEAR field counts years from 1968, the base TF-A
 * (plat/mediatek/drivers/rtc/rtc_mt6359p.h RTC_MIN_YEAR) and U-Boot
 * (drivers/rtc/mt6358-rtc.c RTC_MIN_YEAR) both read and write it against.
 * struct rtc_time counts years from 1900, so the gap goes in on the way out
 * and comes back on the way in. Restored from before 34bbdc12d04e2 ("rtc:
 * mt6359: Add RTC hardware range and add support for start-year"), which left
 * this to the RTC core's start_secs offset; that offset is skipped for any
 * reading at or above start_secs and applied below it, so one field value
 * meant two different dates depending on which side of 1968 the 1900-based
 * reading fell.
 */
#define RTC_MIN_YEAR_OFFSET	68

static int mtk_rtc_write_trigger(struct mt6397_rtc *rtc)
{
	int ret;
	u32 data;

	ret = regmap_write(rtc->regmap, rtc->addr_base + rtc->data->wrtgr, 1);
	if (ret < 0)
		return ret;

	ret = regmap_read_poll_timeout(rtc->regmap,
					rtc->addr_base + RTC_BBPU, data,
					!(data & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US,
					MTK_RTC_POLL_TIMEOUT);
	if (ret < 0)
		dev_err(rtc->rtc_dev->dev.parent,
			"failed to write WRTGR: %d\n", ret);

	return ret;
}

static irqreturn_t mtk_rtc_irq_handler_thread(int irq, void *data)
{
	struct mt6397_rtc *rtc = data;
	u32 irqsta, irqen;
	int ret;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_IRQ_STA, &irqsta);
	if ((ret >= 0) && (irqsta & RTC_IRQ_STA_AL)) {
		rtc_update_irq(rtc->rtc_dev, 1, RTC_IRQF | RTC_AF);
		irqen = irqsta & ~RTC_IRQ_EN_AL;
		mutex_lock(&rtc->lock);
		if (regmap_write(rtc->regmap, rtc->addr_base + RTC_IRQ_EN,
				 irqen) == 0)
			mtk_rtc_write_trigger(rtc);
		mutex_unlock(&rtc->lock);

		return IRQ_HANDLED;
	}

	return IRQ_NONE;
}

static int __mtk_rtc_read_time(struct mt6397_rtc *rtc,
			       struct rtc_time *tm, int *sec)
{
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_TC_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	tm->tm_sec = data[RTC_OFFSET_SEC];
	tm->tm_min = data[RTC_OFFSET_MIN];
	tm->tm_hour = data[RTC_OFFSET_HOUR];
	tm->tm_mday = data[RTC_OFFSET_DOM];
	tm->tm_wday = data[RTC_OFFSET_DOW];
	tm->tm_mon = data[RTC_OFFSET_MTH] & RTC_TC_MTH_MASK;
	tm->tm_year = data[RTC_OFFSET_YEAR];

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_TC_SEC, sec);
exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int sec, ret;

	do {
		ret = __mtk_rtc_read_time(rtc, tm, &sec);
		if (ret < 0)
			goto exit;
	} while (sec < tm->tm_sec);

	/* HW register use 7 bits to store year data, minus
	 * RTC_MIN_YEAR_OFFSET before write year data to register, and plus
	 * RTC_MIN_YEAR_OFFSET back after read year from register
	 */
	tm->tm_year += RTC_MIN_YEAR_OFFSET;

	/* HW register start mon/wday from one, but tm_mon/tm_wday start from zero. */
	tm->tm_mon--;
	tm->tm_wday--;

exit:
	return ret;
}

static int mtk_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	tm->tm_year -= RTC_MIN_YEAR_OFFSET;
	tm->tm_mon++;
	tm->tm_wday++;

	data[RTC_OFFSET_SEC] = tm->tm_sec;
	data[RTC_OFFSET_MIN] = tm->tm_min;
	data[RTC_OFFSET_HOUR] = tm->tm_hour;
	data[RTC_OFFSET_DOM] = tm->tm_mday;
	data[RTC_OFFSET_DOW] = tm->tm_wday;
	data[RTC_OFFSET_MTH] = tm->tm_mon;
	data[RTC_OFFSET_YEAR] = tm->tm_year;

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_write(rtc->regmap, rtc->addr_base + RTC_TC_SEC,
				data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	/* Time register write to hardware after call trigger function */
	ret = mtk_rtc_write_trigger(rtc);
	if (ret < 0 || !rtc->data->valid_mark)
		goto exit;

	/* Last, once the time is in: the clock is valid again */
	ret = regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_SPAR0,
				 RTC_SPAR0_LC_MASK, RTC_SPAR0_LC_VALID);
	if (ret < 0)
		goto exit;
	ret = mtk_rtc_write_trigger(rtc);

exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

/*
 * RTC_VL_READ: the time is invalid unless our set_time's pattern is in SPAR0
 * [15:8]. The firmware's time-reset wipe and a loss of the RTC's supply both
 * clear it, and a power-off or warm reset keeps it (measured on the MT6358 and
 * MT6359P: the design notes).
 * A clock last set by another kernel reads invalid until our first set.
 */
static int mtk_rtc_ioctl(struct device *dev, unsigned int cmd,
			 unsigned long arg)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	unsigned int spar0, flags = 0;
	int ret;

	if (cmd != RTC_VL_READ || !rtc->data->valid_mark)
		return -ENOIOCTLCMD;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_SPAR0, &spar0);
	if (ret < 0)
		return ret;
	if ((spar0 & RTC_SPAR0_LC_MASK) != RTC_SPAR0_LC_VALID)
		flags = RTC_VL_DATA_INVALID;

	return put_user(flags, (unsigned int __user *)arg);
}

static int mtk_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct rtc_time *tm = &alm->time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	u32 irqen, pdn2;
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	mutex_lock(&rtc->lock);
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_IRQ_EN, &irqen);
	if (ret < 0)
		goto err_exit;
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN2, &pdn2);
	if (ret < 0)
		goto err_exit;

	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto err_exit;

	alm->enabled = !!(irqen & RTC_IRQ_EN_AL);
	alm->pending = !!(pdn2 & RTC_PDN2_PWRON_ALARM);
	mutex_unlock(&rtc->lock);

	tm->tm_sec = data[RTC_OFFSET_SEC] & RTC_AL_SEC_MASK;
	tm->tm_min = data[RTC_OFFSET_MIN] & RTC_AL_MIN_MASK;
	tm->tm_hour = data[RTC_OFFSET_HOUR] & RTC_AL_HOU_MASK;
	tm->tm_mday = data[RTC_OFFSET_DOM] & RTC_AL_DOM_MASK;
	tm->tm_mon = data[RTC_OFFSET_MTH] & RTC_AL_MTH_MASK;
	tm->tm_year = data[RTC_OFFSET_YEAR] & RTC_AL_YEA_MASK;

	tm->tm_year += RTC_MIN_YEAR_OFFSET;
	tm->tm_mon--;

	return 0;
err_exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct rtc_time *tm = &alm->time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	tm->tm_year -= RTC_MIN_YEAR_OFFSET;
	tm->tm_mon++;

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	data[RTC_OFFSET_SEC] = ((data[RTC_OFFSET_SEC] & ~(RTC_AL_SEC_MASK)) |
				(tm->tm_sec & RTC_AL_SEC_MASK));
	data[RTC_OFFSET_MIN] = ((data[RTC_OFFSET_MIN] & ~(RTC_AL_MIN_MASK)) |
				(tm->tm_min & RTC_AL_MIN_MASK));
	data[RTC_OFFSET_HOUR] = ((data[RTC_OFFSET_HOUR] & ~(RTC_AL_HOU_MASK)) |
				(tm->tm_hour & RTC_AL_HOU_MASK));
	data[RTC_OFFSET_DOM] = ((data[RTC_OFFSET_DOM] & ~(RTC_AL_DOM_MASK)) |
				(tm->tm_mday & RTC_AL_DOM_MASK));
	data[RTC_OFFSET_MTH] = ((data[RTC_OFFSET_MTH] & ~(RTC_AL_MTH_MASK)) |
				(tm->tm_mon & RTC_AL_MTH_MASK));
	data[RTC_OFFSET_YEAR] = ((data[RTC_OFFSET_YEAR] & ~(RTC_AL_YEA_MASK)) |
				(tm->tm_year & RTC_AL_YEA_MASK));

	if (alm->enabled) {
		ret = regmap_bulk_write(rtc->regmap,
					rtc->addr_base + RTC_AL_SEC,
					data, RTC_OFFSET_COUNT);
		if (ret < 0)
			goto exit;
		ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_AL_MASK,
				   RTC_AL_MASK_DOW);
		if (ret < 0)
			goto exit;
		ret = regmap_update_bits(rtc->regmap,
					 rtc->addr_base + RTC_IRQ_EN,
					 RTC_IRQ_EN_ONESHOT_AL,
					 RTC_IRQ_EN_ONESHOT_AL);
		if (ret < 0)
			goto exit;
	} else {
		ret = regmap_update_bits(rtc->regmap,
					 rtc->addr_base + RTC_IRQ_EN,
					 RTC_IRQ_EN_ONESHOT_AL, 0);
		if (ret < 0)
			goto exit;
	}

	/* All alarm time register write to hardware after calling
	 * mtk_rtc_write_trigger. This can avoid race condition if alarm
	 * occur happen during writing alarm time register.
	 */
	ret = mtk_rtc_write_trigger(rtc);
exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&rtc->lock);
	ret = regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_IRQ_EN,
				 RTC_IRQ_EN_ONESHOT_AL,
				 enabled ? RTC_IRQ_EN_ONESHOT_AL : 0);
	if (ret == 0)
		ret = mtk_rtc_write_trigger(rtc);
	mutex_unlock(&rtc->lock);

	return ret;
}

static const struct rtc_class_ops mtk_rtc_ops = {
	.read_time  = mtk_rtc_read_time,
	.set_time   = mtk_rtc_set_time,
	.read_alarm = mtk_rtc_read_alarm,
	.set_alarm  = mtk_rtc_set_alarm,
	.alarm_irq_enable = mtk_rtc_alarm_irq_enable,
	.ioctl      = mtk_rtc_ioctl,
};

/*
 * The spare byte of each of these registers, in the order a board addresses
 * them as RTC_NEW_SPARE0 to RTC_NEW_SPARE3.
 */
static const u32 mtk_rtc_spare_reg[] = {
	RTC_AL_HOU, RTC_AL_DOM, RTC_AL_DOW, RTC_AL_MTH,
};

static int mtk_rtc_nvram_read(void *priv, unsigned int offset, void *val,
			      size_t bytes)
{
	struct mt6397_rtc *rtc = priv;
	u8 *buf = val;
	u32 data;
	int ret = 0;

	if (offset >= ARRAY_SIZE(mtk_rtc_spare_reg) ||
	    bytes > ARRAY_SIZE(mtk_rtc_spare_reg) - offset)
		return -EINVAL;

	mutex_lock(&rtc->lock);

	while (bytes--) {
		ret = regmap_read(rtc->regmap,
				  rtc->addr_base + mtk_rtc_spare_reg[offset++],
				  &data);
		if (ret)
			break;

		*buf++ = FIELD_GET(RTC_SPARE_MASK, data);
	}

	mutex_unlock(&rtc->lock);

	return ret;
}

static int mtk_rtc_nvram_write(void *priv, unsigned int offset, void *val,
			       size_t bytes)
{
	struct mt6397_rtc *rtc = priv;
	u8 *buf = val;
	int ret = 0;

	if (offset >= ARRAY_SIZE(mtk_rtc_spare_reg) ||
	    bytes > ARRAY_SIZE(mtk_rtc_spare_reg) - offset)
		return -EINVAL;

	mutex_lock(&rtc->lock);

	while (bytes--) {
		ret = regmap_update_bits(rtc->regmap,
					 rtc->addr_base + mtk_rtc_spare_reg[offset++],
					 RTC_SPARE_MASK,
					 FIELD_PREP(RTC_SPARE_MASK, *buf++));
		if (ret)
			goto out;
	}

	/*
	 * None of it reaches the always-on domain until the write trigger,
	 * which commits every pending alarm register at once -- so this runs
	 * under the same lock the alarm paths take, rather than landing in
	 * the middle of one of them.
	 */
	ret = mtk_rtc_write_trigger(rtc);
out:
	mutex_unlock(&rtc->lock);

	return ret;
}

static int mtk_rtc_probe(struct platform_device *pdev)
{
	struct resource *res;
	struct mt6397_chip *mt6397_chip = dev_get_drvdata(pdev->dev.parent);
	struct nvmem_config nvmem_cfg = {
		.name = "mt6397_rtc_spare",
		.word_size = 1,
		.stride = 1,
		.size = ARRAY_SIZE(mtk_rtc_spare_reg),
		.type = NVMEM_TYPE_BATTERY_BACKED,
		.reg_read = mtk_rtc_nvram_read,
		.reg_write = mtk_rtc_nvram_write,
	};
	struct mt6397_rtc *rtc;
	int ret;

	rtc = devm_kzalloc_obj(&pdev->dev, struct mt6397_rtc);
	if (!rtc)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	rtc->addr_base = res->start;

	rtc->data = of_device_get_match_data(&pdev->dev);

	rtc->irq = platform_get_irq(pdev, 0);
	if (rtc->irq < 0)
		return rtc->irq;

	rtc->regmap = mt6397_chip->regmap;
	mutex_init(&rtc->lock);

	platform_set_drvdata(pdev, rtc);

	rtc->rtc_dev = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(rtc->rtc_dev))
		return PTR_ERR(rtc->rtc_dev);

	ret = devm_request_threaded_irq(&pdev->dev, rtc->irq, NULL,
					mtk_rtc_irq_handler_thread,
					IRQF_ONESHOT | IRQF_TRIGGER_HIGH,
					"mt6397-rtc", rtc);

	if (ret) {
		dev_err(&pdev->dev, "Failed to request alarm IRQ: %d: %d\n",
			rtc->irq, ret);
		return ret;
	}

	device_init_wakeup(&pdev->dev, true);

	rtc->rtc_dev->ops = &mtk_rtc_ops;
	/*
	 * The seven-bit year field is the whole range, read from the 1968 base
	 * above: 1968 + 0 .. 1968 + 127. No start_secs and no set_start_time,
	 * so rtc_set_offset() leaves offset_secs at 0 and the core adds nothing
	 * to or takes nothing from what the driver returns.
	 */
	rtc->rtc_dev->range_min = mktime64(1968, 1, 1, 0, 0, 0);
	rtc->rtc_dev->range_max = mktime64(2095, 12, 31, 23, 59, 59);

	ret = devm_rtc_register_device(rtc->rtc_dev);
	if (ret)
		return ret;

	nvmem_cfg.priv = rtc;

	return devm_rtc_nvmem_register(rtc->rtc_dev, &nvmem_cfg);
}

#ifdef CONFIG_PM_SLEEP
static int mt6397_rtc_suspend(struct device *dev)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		enable_irq_wake(rtc->irq);

	return 0;
}

static int mt6397_rtc_resume(struct device *dev)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(rtc->irq);

	return 0;
}
#endif

static SIMPLE_DEV_PM_OPS(mt6397_pm_ops, mt6397_rtc_suspend,
			mt6397_rtc_resume);

/* MT6357: the MT6358's trigger; its spare bits are unmapped, so no valid mark */
static const struct mtk_rtc_data mt6357_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6358,
};

/* MT6358 and MT6359 (which binds this compatible): the valid mark measured */
static const struct mtk_rtc_data mt6358_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6358,
	.valid_mark = true,
};

static const struct mtk_rtc_data mt6397_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6397,
};

static const struct of_device_id mt6397_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6323-rtc", .data = &mt6397_rtc_data },
	{ .compatible = "mediatek,mt6357-rtc", .data = &mt6357_rtc_data },
	{ .compatible = "mediatek,mt6358-rtc", .data = &mt6358_rtc_data },
	{ .compatible = "mediatek,mt6397-rtc", .data = &mt6397_rtc_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_rtc_of_match);

static struct platform_driver mtk_rtc_driver = {
	.driver = {
		.name = "mt6397-rtc",
		.of_match_table = mt6397_rtc_of_match,
		.pm = &mt6397_pm_ops,
	},
	.probe	= mtk_rtc_probe,
};

module_platform_driver(mtk_rtc_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Tianping Fang <tianping.fang@mediatek.com>");
MODULE_DESCRIPTION("RTC Driver for MediaTek MT6397 PMIC");
