// SPDX-License-Identifier: GPL-2.0
/*
 * A modelled battery-backed RTC: a chip of software for the gates a board
 * without a chip cannot otherwise run.
 *
 * Copyright (C) 2026 Libre Computer
 *
 * rtc-test is the system clock plus an offset. It cannot refuse, fail, drift,
 * or keep time over a sleep the system clock does not survive, so as `rtc0` it
 * tells the RTC core's suspend and hibernate paths nothing about a chip: the
 * seconds a `test_resume` takes are in the record and not in it, and the driver
 * sends a correction of the wrong clock over a right record instead (the 2026
 * G12B runs, the design notes
 * finding 2). This models the chip a board has none of, so those gates run.
 *
 * The model is a base and a counter, which is what a chip is:
 *
 *	time = base + (arch counter now - counter at base) / counter freq
 *
 * probe() takes the base from the system clock, as a chip with nothing in it
 * reads the epoch plus its boot, and set_time() takes it from the caller, which
 * is the write to a chip's registers. Nothing reads the system clock, so the
 * model runs on while the clock stands still, and a `hwclock --set` on the model
 * moves the model alone.
 *
 * The counter is the one the CPU's clocksource reads, not a ktime the kernel
 * carries forward. What the model does across a suspend is therefore what the
 * SoC's counter does, which is a fact about the silicon and not a property of
 * this driver: where the counter's domain is powered down, the model stands
 * still for the sleep and comes out behind by it, where a coin-cell chip would
 * come out even. The gate that reaches that records which it saw.
 */

#include <linux/err.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/time64.h>
#include <linux/timekeeping.h>

#include <asm/arch_timer.h>

#include <clocksource/arm_arch_timer.h>

struct rtc_model_data {
	struct rtc_device *rtc;
	spinlock_t lock;		/* the pair below moves together */
	time64_t base;			/* the chip's seconds at cnt_base */
	u64 cnt_base;			/* the arch counter when base was taken */
	u32 freq;			/* the counter's ticks per second, its oscillator */
};

static struct platform_device *pdev;

/*
 * The model's time at a reading of the counter, and no time when it has none.
 *
 * A restored kernel comes back with the base and the stamp of the boot that
 * froze them, while the counter under it has restarted -- the power cut under a
 * hibernated image. The counter is then behind its own stamp, and the plain
 * arithmetic is base minus the gap: a plausible date that rtc_valid_tm() lets
 * through as a good chip's time, which is the reading this driver must not
 * give. A chip whose counter restarted has no time, so this says there is none
 * and read_time passes on the -EINVAL that is a dead chip's reading.
 */
static int model_secs(const struct rtc_model_data *rtd, u64 cnt, time64_t *secs)
{
	if (!rtd->freq) {
		/* No oscillator to count on: the stamp the base came with is all. */
		*secs = rtd->base;
		return 0;
	}

	if (cnt < rtd->cnt_base)
		return -EINVAL;

	*secs = rtd->base + div_u64(cnt - rtd->cnt_base, rtd->freq);
	return 0;
}

static int model_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct rtc_model_data *rtd = dev_get_drvdata(dev);
	unsigned long flags;
	time64_t secs;
	int ret;

	spin_lock_irqsave(&rtd->lock, flags);
	ret = model_secs(rtd, arch_timer_read_counter(), &secs);
	spin_unlock_irqrestore(&rtd->lock, flags);
	if (ret)
		return ret;

	rtc_time64_to_tm(secs, tm);

	return rtc_valid_tm(tm);
}

/*
 * The chip's own reset. The system clock is not touched: a chip set to a time
 * it was given keeps that time, whatever the SoC's clock does after.
 */
static int model_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct rtc_model_data *rtd = dev_get_drvdata(dev);
	unsigned long flags;
	u64 cnt = arch_timer_read_counter();
	time64_t t = rtc_tm_to_time64(tm);

	spin_lock_irqsave(&rtd->lock, flags);
	rtd->base = t;
	rtd->cnt_base = cnt;
	spin_unlock_irqrestore(&rtd->lock, flags);

	dev_info(dev, "SET_TIME %lld at counter %llu\n", (long long)t, cnt);

	return 0;
}

/*
 * No alarm: the model keeps a time, it wakes nothing. The board's wake stays
 * the vRTC's, which is the device with a line to the firmware.
 */
static const struct rtc_class_ops model_rtc_ops = {
	.read_time = model_rtc_read_time,
	.set_time = model_rtc_set_time,
};

static int model_probe(struct platform_device *plat_dev)
{
	struct rtc_model_data *rtd;

	/* No oscillator and no clocksource counter to model a chip on. */
	if (!arch_timer_get_cntfrq() || !arch_timer_read_counter)
		return -ENODEV;

	rtd = devm_kzalloc(&plat_dev->dev, sizeof(*rtd), GFP_KERNEL);
	if (!rtd)
		return -ENOMEM;

	platform_set_drvdata(plat_dev, rtd);
	spin_lock_init(&rtd->lock);

	/* A chip with nothing in it: the epoch plus this boot, as ktime has it
	 * before anyone has set it, and the counter from this instant. */
	rtd->freq = arch_timer_get_cntfrq();
	rtd->base = ktime_get_real_seconds();
	rtd->cnt_base = arch_timer_read_counter();

	rtd->rtc = devm_rtc_allocate_device(&plat_dev->dev);
	if (IS_ERR(rtd->rtc))
		return PTR_ERR(rtd->rtc);

	rtd->rtc->ops = &model_rtc_ops;

	dev_info(&plat_dev->dev, "modelled chip: base %lld at counter %llu, %u Hz\n",
		 (long long)rtd->base, rtd->cnt_base, rtd->freq);

	return devm_rtc_register_device(rtd->rtc);
}

static struct platform_driver model_driver = {
	.probe	= model_probe,
	.driver = {
		.name = "rtc-model",
	},
};

static int __init model_init(void)
{
	int err;

	err = platform_driver_register(&model_driver);
	if (err)
		return err;

	pdev = platform_device_alloc("rtc-model", 0);
	if (!pdev) {
		platform_driver_unregister(&model_driver);
		return -ENOMEM;
	}

	err = platform_device_add(pdev);
	if (err) {
		platform_device_put(pdev);
		pdev = NULL;
		platform_driver_unregister(&model_driver);
	}

	return err;
}

static void __exit model_exit(void)
{
	if (pdev)
		platform_device_unregister(pdev);

	platform_driver_unregister(&model_driver);
}

MODULE_AUTHOR("Libre Computer");
MODULE_DESCRIPTION("Modelled battery-backed RTC (test only)");
MODULE_LICENSE("GPL v2");

module_init(model_init);
module_exit(model_exit);
