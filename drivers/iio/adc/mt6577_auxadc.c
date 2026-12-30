// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Zhiyong Tao <zhiyong.tao@mediatek.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/iopoll.h>
#include <linux/io.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>

/* Register definitions */
#define MT6577_AUXADC_CON0                    0x00
#define MT6577_AUXADC_CON1                    0x04
#define MT6577_AUXADC_CON2                    0x10
#define MT6577_AUXADC_STA                     BIT(0)

#define MT6577_AUXADC_DAT0                    0x14
#define MT6577_AUXADC_RDY0                    BIT(12)

/* Background detection & threshold interrupt registers (MT8390 Table 3-205) */
#define MT6577_AUXADC_DET_VOLT                0x84
#define MT6577_AUXADC_DET_VOL_MASK            GENMASK(11, 0)
#define MT6577_AUXADC_DET_INV                 BIT(15)
#define MT6577_AUXADC_DET_SEL                 0x88
#define MT6577_AUXADC_DET_CHSEL_MASK          GENMASK(3, 0)
#define MT6577_AUXADC_DET_PERIOD              0x8c
#define MT6577_AUXADC_DET_PERIOD_MASK         GENMASK(13, 0)
#define MT6577_AUXADC_DET_DEBT                0x90
#define MT6577_AUXADC_DET_DEBT_MASK           GENMASK(13, 0)

#define MT6577_AUXADC_DET_DEFAULT_PERIOD      1024 /* ~31.25 ms @ 32 kHz */
#define MT6577_AUXADC_DET_DEFAULT_DEBT        4

#define MT6577_AUXADC_MISC                    0x94
#define MT6577_AUXADC_PDN_EN                  BIT(14)

#define MT6577_AUXADC_DAT_MASK                0xfff
#define MT6577_AUXADC_SLEEP_US                1000
#define MT6577_AUXADC_TIMEOUT_US              10000
#define MT6577_AUXADC_POWER_READY_MS          1
#define MT6577_AUXADC_SAMPLE_READY_US         25

struct mtk_auxadc_compatible {
	bool sample_data_cali;
	bool check_global_idle;
};

struct mt6577_auxadc_device {
	void __iomem *reg_base;
	struct clk *adc_clk;
	struct mutex lock;
	const struct mtk_auxadc_compatible *dev_comp;
	int irq;
	bool bg_enabled;
	u8 bg_chan;
	bool bg_rising;
	u16 bg_thresh_raw;
	u16 bg_period;
	u16 bg_debt;
};

static const struct mtk_auxadc_compatible mt8186_compat = {
	.sample_data_cali = false,
	.check_global_idle = false,
};

static const struct mtk_auxadc_compatible mt8173_compat = {
	.sample_data_cali = false,
	.check_global_idle = true,
};

static const struct mtk_auxadc_compatible mt6765_compat = {
	.sample_data_cali = true,
	.check_global_idle = false,
};

static const struct iio_event_spec mt6577_auxadc_events[] = {
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_RISING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE) |
				 BIT(IIO_EV_INFO_ENABLE) |
				 BIT(IIO_EV_INFO_PERIOD),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_FALLING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE) |
				 BIT(IIO_EV_INFO_ENABLE) |
				 BIT(IIO_EV_INFO_PERIOD),
	},
};

#define MT6577_AUXADC_CHANNEL(idx) {				    \
		.type = IIO_VOLTAGE,				    \
		.indexed = 1,					    \
		.channel = (idx),				    \
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED), \
}

#define MT6577_AUXADC_CHANNEL_EV(idx) {				    \
		.type = IIO_VOLTAGE,				    \
		.indexed = 1,					    \
		.channel = (idx),				    \
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED), \
		.event_spec = mt6577_auxadc_events,		    \
		.num_event_specs = ARRAY_SIZE(mt6577_auxadc_events),\
}

static const struct iio_chan_spec mt6577_auxadc_iio_channels[] = {
	MT6577_AUXADC_CHANNEL(0),
	MT6577_AUXADC_CHANNEL(1),
	MT6577_AUXADC_CHANNEL(2),
	MT6577_AUXADC_CHANNEL(3),
	MT6577_AUXADC_CHANNEL(4),
	MT6577_AUXADC_CHANNEL(5),
	MT6577_AUXADC_CHANNEL(6),
	MT6577_AUXADC_CHANNEL(7),
	MT6577_AUXADC_CHANNEL(8),
	MT6577_AUXADC_CHANNEL(9),
	MT6577_AUXADC_CHANNEL(10),
	MT6577_AUXADC_CHANNEL(11),
	MT6577_AUXADC_CHANNEL(12),
	MT6577_AUXADC_CHANNEL(13),
	MT6577_AUXADC_CHANNEL(14),
	MT6577_AUXADC_CHANNEL(15),
};

static const struct iio_chan_spec mt6577_auxadc_iio_channels_ev[] = {
	MT6577_AUXADC_CHANNEL_EV(0),
	MT6577_AUXADC_CHANNEL_EV(1),
	MT6577_AUXADC_CHANNEL_EV(2),
	MT6577_AUXADC_CHANNEL_EV(3),
	MT6577_AUXADC_CHANNEL_EV(4),
	MT6577_AUXADC_CHANNEL_EV(5),
	MT6577_AUXADC_CHANNEL_EV(6),
	MT6577_AUXADC_CHANNEL_EV(7),
	MT6577_AUXADC_CHANNEL_EV(8),
	MT6577_AUXADC_CHANNEL_EV(9),
	MT6577_AUXADC_CHANNEL_EV(10),
	MT6577_AUXADC_CHANNEL_EV(11),
	MT6577_AUXADC_CHANNEL_EV(12),
	MT6577_AUXADC_CHANNEL_EV(13),
	MT6577_AUXADC_CHANNEL_EV(14),
	MT6577_AUXADC_CHANNEL_EV(15),
};

/* For Voltage calculation */
#define VOLTAGE_FULL_RANGE  1500	/* VA voltage */
#define AUXADC_PRECISE      4096	/* 12 bits */

static int mt_auxadc_get_cali_data(int rawdata, bool enable_cali)
{
	return rawdata;
}

static inline void mt6577_auxadc_mod_reg(void __iomem *reg,
					 u32 or_mask, u32 and_mask)
{
	u32 val;

	val = readl(reg);
	val |= or_mask;
	val &= ~and_mask;
	writel(val, reg);
}

static void mt6577_auxadc_bg_apply_locked(struct mt6577_auxadc_device *adc_dev)
{
	u32 volt;

	/* Stop background detection before reprogramming */
	writel(0, adc_dev->reg_base + MT6577_AUXADC_DET_PERIOD);
	if (!adc_dev->bg_enabled)
		return;

	volt = FIELD_PREP(MT6577_AUXADC_DET_VOL_MASK, adc_dev->bg_thresh_raw);
	if (adc_dev->bg_rising)
		volt |= MT6577_AUXADC_DET_INV;

	writel(volt, adc_dev->reg_base + MT6577_AUXADC_DET_VOLT);
	writel(FIELD_PREP(MT6577_AUXADC_DET_CHSEL_MASK, adc_dev->bg_chan),
	       adc_dev->reg_base + MT6577_AUXADC_DET_SEL);
	writel(FIELD_PREP(MT6577_AUXADC_DET_DEBT_MASK, adc_dev->bg_debt),
	       adc_dev->reg_base + MT6577_AUXADC_DET_DEBT);
	/* Non-zero DET_PERIOD activates background detection */
	writel(FIELD_PREP(MT6577_AUXADC_DET_PERIOD_MASK, adc_dev->bg_period),
	       adc_dev->reg_base + MT6577_AUXADC_DET_PERIOD);
}

static int mt6577_auxadc_read(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan)
{
	u32 val;
	void __iomem *reg_channel;
	int ret;
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);

	reg_channel = adc_dev->reg_base + MT6577_AUXADC_DAT0 +
		      chan->channel * 0x04;

	mutex_lock(&adc_dev->lock);

	/*
	 * Background detection stops immediate-mode conversions while
	 * DET_PERIOD is non-zero; pause it for the duration of this read.
	 */
	if (adc_dev->bg_enabled)
		writel(0, adc_dev->reg_base + MT6577_AUXADC_DET_PERIOD);

	mt6577_auxadc_mod_reg(adc_dev->reg_base + MT6577_AUXADC_CON1,
			      0, 1 << chan->channel);

	/* read channel and make sure old ready bit == 0 */
	ret = readl_poll_timeout(reg_channel, val,
				 ((val & MT6577_AUXADC_RDY0) == 0),
				 MT6577_AUXADC_SLEEP_US,
				 MT6577_AUXADC_TIMEOUT_US);
	if (ret < 0) {
		dev_err(indio_dev->dev.parent,
			"wait for channel[%d] ready bit clear time out\n",
			chan->channel);
		goto err_timeout;
	}

	/* set bit to trigger sample */
	mt6577_auxadc_mod_reg(adc_dev->reg_base + MT6577_AUXADC_CON1,
			      1 << chan->channel, 0);

	/* we must delay here for hardware sample channel data */
	udelay(MT6577_AUXADC_SAMPLE_READY_US);

	if (adc_dev->dev_comp->check_global_idle) {
		/* check MTK_AUXADC_CON2 if auxadc is idle */
		ret = readl_poll_timeout(adc_dev->reg_base + MT6577_AUXADC_CON2,
					 val, ((val & MT6577_AUXADC_STA) == 0),
					 MT6577_AUXADC_SLEEP_US,
					 MT6577_AUXADC_TIMEOUT_US);
		if (ret < 0) {
			dev_err(indio_dev->dev.parent,
				"wait for auxadc idle time out\n");
			goto err_timeout;
		}
	}

	/* read channel and make sure ready bit == 1 */
	ret = readl_poll_timeout(reg_channel, val,
				 ((val & MT6577_AUXADC_RDY0) != 0),
				 MT6577_AUXADC_SLEEP_US,
				 MT6577_AUXADC_TIMEOUT_US);
	if (ret < 0) {
		dev_err(indio_dev->dev.parent,
			"wait for channel[%d] data ready time out\n",
			chan->channel);
		goto err_timeout;
	}

	/* read data */
	val = readl(reg_channel) & MT6577_AUXADC_DAT_MASK;

	if (adc_dev->bg_enabled)
		writel(FIELD_PREP(MT6577_AUXADC_DET_PERIOD_MASK,
				  adc_dev->bg_period),
		       adc_dev->reg_base + MT6577_AUXADC_DET_PERIOD);

	mutex_unlock(&adc_dev->lock);

	return val;

err_timeout:
	if (adc_dev->bg_enabled)
		writel(FIELD_PREP(MT6577_AUXADC_DET_PERIOD_MASK,
				  adc_dev->bg_period),
		       adc_dev->reg_base + MT6577_AUXADC_DET_PERIOD);

	mutex_unlock(&adc_dev->lock);

	return -ETIMEDOUT;
}

static int mt6577_auxadc_read_raw(struct iio_dev *indio_dev,
				  struct iio_chan_spec const *chan,
				  int *val,
				  int *val2,
				  long info)
{
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);

	switch (info) {
	case IIO_CHAN_INFO_PROCESSED:
		*val = mt6577_auxadc_read(indio_dev, chan);
		if (*val < 0) {
			dev_err(indio_dev->dev.parent,
				"failed to sample data on channel[%d]\n",
				chan->channel);
			return *val;
		}
		if (adc_dev->dev_comp->sample_data_cali)
			*val = mt_auxadc_get_cali_data(*val, true);

		/* Convert adc raw data to voltage: 0 - 1500 mV */
		*val = *val * VOLTAGE_FULL_RANGE / AUXADC_PRECISE;

		return IIO_VAL_INT;

	default:
		return -EINVAL;
	}
}

static int mt6577_auxadc_read_event_config(struct iio_dev *indio_dev,
					   const struct iio_chan_spec *chan,
					   enum iio_event_type type,
					   enum iio_event_direction dir)
{
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);
	bool rising = (dir == IIO_EV_DIR_RISING);
	int enabled;

	if (type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	mutex_lock(&adc_dev->lock);
	enabled = adc_dev->bg_enabled && adc_dev->bg_chan == chan->channel &&
		  adc_dev->bg_rising == rising;
	mutex_unlock(&adc_dev->lock);

	return enabled;
}

static int mt6577_auxadc_write_event_config(struct iio_dev *indio_dev,
					    const struct iio_chan_spec *chan,
					    enum iio_event_type type,
					    enum iio_event_direction dir,
					    bool state)
{
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);
	bool rising = (dir == IIO_EV_DIR_RISING);

	if (type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	mutex_lock(&adc_dev->lock);
	if (state) {
		adc_dev->bg_enabled = true;
		adc_dev->bg_chan = chan->channel;
		adc_dev->bg_rising = rising;
		mt6577_auxadc_bg_apply_locked(adc_dev);
	} else if (adc_dev->bg_enabled && adc_dev->bg_chan == chan->channel &&
		   adc_dev->bg_rising == rising) {
		adc_dev->bg_enabled = false;
		mt6577_auxadc_bg_apply_locked(adc_dev);
	}
	mutex_unlock(&adc_dev->lock);

	return 0;
}

static int mt6577_auxadc_read_event_value(struct iio_dev *indio_dev,
					  const struct iio_chan_spec *chan,
					  enum iio_event_type type,
					  enum iio_event_direction dir,
					  enum iio_event_info info,
					  int *val, int *val2)
{
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);

	if (type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	mutex_lock(&adc_dev->lock);
	switch (info) {
	case IIO_EV_INFO_VALUE:
		*val = adc_dev->bg_thresh_raw * VOLTAGE_FULL_RANGE /
		       AUXADC_PRECISE;
		mutex_unlock(&adc_dev->lock);
		return IIO_VAL_INT;
	case IIO_EV_INFO_PERIOD:
		*val = adc_dev->bg_period;
		mutex_unlock(&adc_dev->lock);
		return IIO_VAL_INT;
	default:
		mutex_unlock(&adc_dev->lock);
		return -EINVAL;
	}
}

static int mt6577_auxadc_write_event_value(struct iio_dev *indio_dev,
					   const struct iio_chan_spec *chan,
					   enum iio_event_type type,
					   enum iio_event_direction dir,
					   enum iio_event_info info,
					   int val, int val2)
{
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);

	if (type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	mutex_lock(&adc_dev->lock);
	switch (info) {
	case IIO_EV_INFO_VALUE:
		if (val < 0 || val > VOLTAGE_FULL_RANGE) {
			mutex_unlock(&adc_dev->lock);
			return -EINVAL;
		}
		adc_dev->bg_thresh_raw = clamp_t(int,
						 val * AUXADC_PRECISE /
						 VOLTAGE_FULL_RANGE,
						 0, MT6577_AUXADC_DAT_MASK);
		break;
	case IIO_EV_INFO_PERIOD:
		if (val < 1 || val > FIELD_MAX(MT6577_AUXADC_DET_PERIOD_MASK)) {
			mutex_unlock(&adc_dev->lock);
			return -EINVAL;
		}
		adc_dev->bg_period = val;
		break;
	default:
		mutex_unlock(&adc_dev->lock);
		return -EINVAL;
	}
	if (adc_dev->bg_enabled)
		mt6577_auxadc_bg_apply_locked(adc_dev);
	mutex_unlock(&adc_dev->lock);

	return 0;
}

static irqreturn_t mt6577_auxadc_irq_thread(int irq, void *data)
{
	struct iio_dev *indio_dev = data;
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);
	enum iio_event_direction dir;
	u8 chan;

	mutex_lock(&adc_dev->lock);
	if (!adc_dev->bg_enabled) {
		mutex_unlock(&adc_dev->lock);
		return IRQ_NONE;
	}
	chan = adc_dev->bg_chan;
	dir = adc_dev->bg_rising ? IIO_EV_DIR_RISING : IIO_EV_DIR_FALLING;
	mutex_unlock(&adc_dev->lock);

	iio_push_event(indio_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_VOLTAGE, chan,
					    IIO_EV_TYPE_THRESH, dir),
		       iio_get_time_ns(indio_dev));

	return IRQ_HANDLED;
}

static const struct iio_info mt6577_auxadc_info = {
	.read_raw = &mt6577_auxadc_read_raw,
};

static const struct iio_info mt6577_auxadc_info_ev = {
	.read_raw = &mt6577_auxadc_read_raw,
	.read_event_config = &mt6577_auxadc_read_event_config,
	.write_event_config = &mt6577_auxadc_write_event_config,
	.read_event_value = &mt6577_auxadc_read_event_value,
	.write_event_value = &mt6577_auxadc_write_event_value,
};

static int mt6577_auxadc_resume(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);
	int ret;

	ret = clk_prepare_enable(adc_dev->adc_clk);
	if (ret) {
		pr_err("failed to enable auxadc clock\n");
		return ret;
	}

	mt6577_auxadc_mod_reg(adc_dev->reg_base + MT6577_AUXADC_MISC,
			      MT6577_AUXADC_PDN_EN, 0);
	mdelay(MT6577_AUXADC_POWER_READY_MS);

	mutex_lock(&adc_dev->lock);
	if (adc_dev->bg_enabled)
		mt6577_auxadc_bg_apply_locked(adc_dev);
	mutex_unlock(&adc_dev->lock);

	return 0;
}

static int mt6577_auxadc_suspend(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct mt6577_auxadc_device *adc_dev = iio_priv(indio_dev);

	mutex_lock(&adc_dev->lock);
	if (adc_dev->bg_enabled)
		writel(0, adc_dev->reg_base + MT6577_AUXADC_DET_PERIOD);
	mutex_unlock(&adc_dev->lock);

	mt6577_auxadc_mod_reg(adc_dev->reg_base + MT6577_AUXADC_MISC,
			      0, MT6577_AUXADC_PDN_EN);
	clk_disable_unprepare(adc_dev->adc_clk);

	return 0;
}

static void mt6577_power_off(void *data)
{
	struct mt6577_auxadc_device *adc_dev = data;

	writel(0, adc_dev->reg_base + MT6577_AUXADC_DET_PERIOD);
	mt6577_auxadc_mod_reg(adc_dev->reg_base + MT6577_AUXADC_MISC,
			      0, MT6577_AUXADC_PDN_EN);
}

static int mt6577_auxadc_probe(struct platform_device *pdev)
{
	struct mt6577_auxadc_device *adc_dev;
	unsigned long adc_clk_rate;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(&pdev->dev, sizeof(*adc_dev));
	if (!indio_dev)
		return -ENOMEM;

	adc_dev = iio_priv(indio_dev);
	indio_dev->name = dev_name(&pdev->dev);
	indio_dev->info = &mt6577_auxadc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = mt6577_auxadc_iio_channels;
	indio_dev->num_channels = ARRAY_SIZE(mt6577_auxadc_iio_channels);

	adc_dev->reg_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adc_dev->reg_base))
		return dev_err_probe(&pdev->dev, PTR_ERR(adc_dev->reg_base),
				     "failed to get auxadc base address\n");

	adc_dev->adc_clk = devm_clk_get_enabled(&pdev->dev, "main");
	if (IS_ERR(adc_dev->adc_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(adc_dev->adc_clk),
				     "failed to enable auxadc clock\n");

	adc_clk_rate = clk_get_rate(adc_dev->adc_clk);
	if (!adc_clk_rate)
		return dev_err_probe(&pdev->dev, -EINVAL, "null clock rate\n");

	adc_dev->dev_comp = device_get_match_data(&pdev->dev);
	adc_dev->bg_period = MT6577_AUXADC_DET_DEFAULT_PERIOD;
	adc_dev->bg_debt = MT6577_AUXADC_DET_DEFAULT_DEBT;

	mutex_init(&adc_dev->lock);

	mt6577_auxadc_mod_reg(adc_dev->reg_base + MT6577_AUXADC_MISC,
			      MT6577_AUXADC_PDN_EN, 0);
	mdelay(MT6577_AUXADC_POWER_READY_MS);
	platform_set_drvdata(pdev, indio_dev);

	ret = devm_add_action_or_reset(&pdev->dev, mt6577_power_off, adc_dev);
	if (ret)
		return ret;

	adc_dev->irq = platform_get_irq_optional(pdev, 0);
	if (adc_dev->irq > 0) {
		indio_dev->info = &mt6577_auxadc_info_ev;
		indio_dev->channels = mt6577_auxadc_iio_channels_ev;
		indio_dev->num_channels = ARRAY_SIZE(mt6577_auxadc_iio_channels_ev);
		ret = devm_request_threaded_irq(&pdev->dev, adc_dev->irq, NULL,
						mt6577_auxadc_irq_thread,
						IRQF_ONESHOT,
						dev_name(&pdev->dev), indio_dev);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to request auxadc irq\n");
	} else if (adc_dev->irq != -ENXIO) {
		return dev_err_probe(&pdev->dev, adc_dev->irq,
				     "failed to get auxadc irq\n");
	}

	ret = devm_iio_device_register(&pdev->dev, indio_dev);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "failed to register iio device\n");

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6577_auxadc_pm_ops,
				mt6577_auxadc_suspend,
				mt6577_auxadc_resume);

static const struct of_device_id mt6577_auxadc_of_match[] = {
	{ .compatible = "mediatek,mt2701-auxadc", .data = &mt8173_compat },
	{ .compatible = "mediatek,mt2712-auxadc", .data = &mt8173_compat },
	{ .compatible = "mediatek,mt7622-auxadc", .data = &mt8173_compat },
	{ .compatible = "mediatek,mt8173-auxadc", .data = &mt8173_compat },
	{ .compatible = "mediatek,mt8186-auxadc", .data = &mt8186_compat },
	{ .compatible = "mediatek,mt6765-auxadc", .data = &mt6765_compat },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6577_auxadc_of_match);

static struct platform_driver mt6577_auxadc_driver = {
	.driver = {
		.name   = "mt6577-auxadc",
		.of_match_table = mt6577_auxadc_of_match,
		.pm = pm_sleep_ptr(&mt6577_auxadc_pm_ops),
	},
	.probe	= mt6577_auxadc_probe,
};
module_platform_driver(mt6577_auxadc_driver);

MODULE_AUTHOR("Zhiyong Tao <zhiyong.tao@mediatek.com>");
MODULE_DESCRIPTION("MTK AUXADC Device Driver");
MODULE_LICENSE("GPL v2");
