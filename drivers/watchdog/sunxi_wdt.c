// SPDX-License-Identifier: GPL-2.0-or-later
/*
 *      sunxi Watchdog Driver
 *
 *      Copyright (c) 2013 Carlo Caione
 *                    2012 Henrik Nordstrom
 *
 *      Based on xen_wdt.c
 *      (c) Copyright 2010 Novell, Inc.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/stringify.h>
#include <linux/watchdog.h>

#define WDT_MAX_TIMEOUT         16
#define WDT_MIN_TIMEOUT         1
#define WDT_TIMEOUT_MASK        0x0F

#define WDT_CTRL_RELOAD         ((1 << 0) | (0x0a57 << 1))

#define WDT_MODE_EN             (1 << 0)

#define DRV_NAME		"sunxi-wdt"
#define DRV_VERSION		"1.0"

static bool nowayout = WATCHDOG_NOWAYOUT;
static unsigned int timeout;

/*
 * This structure stores the register offsets for different variants
 * of Allwinner's watchdog hardware.
 */
struct sunxi_wdt_reg {
	u8 wdt_ctrl;
	u8 wdt_cfg;
	u8 wdt_mode;
	u8 wdt_timeout_shift;
	u8 wdt_reset_mask;
	u8 wdt_reset_val;
	u8 wdt_irq_en;
	u8 wdt_irq_sta;
	u8 wdt_irq_val;
	u32 wdt_key_val;
};

struct sunxi_wdt_dev {
	struct watchdog_device wdt_dev;
	void __iomem *wdt_base;
	const struct sunxi_wdt_reg *wdt_regs;
	spinlock_t lock;
	int irq;
};

/*
 * wdt_timeout_map maps the watchdog timer interval value in seconds to
 * the value of the register WDT_MODE at bits .wdt_timeout_shift ~ +3
 *
 * [timeout seconds] = register value
 *
 */

static const int wdt_timeout_map[] = {
	[1] = 0x1,  /* 1s  */
	[2] = 0x2,  /* 2s  */
	[3] = 0x3,  /* 3s  */
	[4] = 0x4,  /* 4s  */
	[5] = 0x5,  /* 5s  */
	[6] = 0x6,  /* 6s  */
	[8] = 0x7,  /* 8s  */
	[10] = 0x8, /* 10s */
	[12] = 0x9, /* 12s */
	[14] = 0xA, /* 14s */
	[16] = 0xB, /* 16s */
};


static int sunxi_wdt_restart(struct watchdog_device *wdt_dev,
			     unsigned long action, void *data)
{
	struct sunxi_wdt_dev *sunxi_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = sunxi_wdt->wdt_base;
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;
	u32 val;

	/* Set system reset function */
	val = readl(wdt_base + regs->wdt_cfg);
	val &= ~(regs->wdt_reset_mask);
	val |= regs->wdt_reset_val;
	val |= regs->wdt_key_val;
	writel(val, wdt_base + regs->wdt_cfg);

	/* Set lowest timeout and enable watchdog */
	val = readl(wdt_base + regs->wdt_mode);
	val &= ~(WDT_TIMEOUT_MASK << regs->wdt_timeout_shift);
	val |= WDT_MODE_EN;
	val |= regs->wdt_key_val;
	writel(val, wdt_base + regs->wdt_mode);

	/*
	 * Restart the watchdog. The default (and lowest) interval
	 * value for the watchdog is 0.5s.
	 */
	writel(WDT_CTRL_RELOAD, wdt_base + regs->wdt_ctrl);

	while (1) {
		mdelay(5);
		val = readl(wdt_base + regs->wdt_mode);
		val |= WDT_MODE_EN;
		val |= regs->wdt_key_val;
		writel(val, wdt_base + regs->wdt_mode);
	}
	return 0;
}

static void sunxi_wdt_arm_locked(struct sunxi_wdt_dev *sunxi_wdt,
				 unsigned int secs, bool irq_only)
{
	void __iomem *wdt_base = sunxi_wdt->wdt_base;
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;
	u32 reg;

	if (secs < WDT_MIN_TIMEOUT)
		secs = WDT_MIN_TIMEOUT;
	if (secs > WDT_MAX_TIMEOUT)
		secs = WDT_MAX_TIMEOUT;
	if (wdt_timeout_map[secs] == 0)
		secs++;

	if (regs->wdt_irq_val)
		writel(0, wdt_base + regs->wdt_irq_en);

	reg = readl(wdt_base + regs->wdt_cfg);
	reg &= ~(regs->wdt_reset_mask);
	reg |= irq_only ? regs->wdt_irq_val : regs->wdt_reset_val;
	reg |= regs->wdt_key_val;
	writel(reg, wdt_base + regs->wdt_cfg);

	reg = readl(wdt_base + regs->wdt_mode);
	reg &= ~(WDT_TIMEOUT_MASK << regs->wdt_timeout_shift);
	reg |= wdt_timeout_map[secs] << regs->wdt_timeout_shift;
	reg |= WDT_MODE_EN;
	reg |= regs->wdt_key_val;
	writel(reg, wdt_base + regs->wdt_mode);

	writel(WDT_CTRL_RELOAD, wdt_base + regs->wdt_ctrl);

	if (regs->wdt_irq_val) {
		writel(1, wdt_base + regs->wdt_irq_sta);
		if (irq_only)
			writel(1, wdt_base + regs->wdt_irq_en);
	}
}

static int sunxi_wdt_ping(struct watchdog_device *wdt_dev)
{
	struct sunxi_wdt_dev *sunxi_wdt = watchdog_get_drvdata(wdt_dev);
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;
	unsigned long flags;

	spin_lock_irqsave(&sunxi_wdt->lock, flags);
	if (regs->wdt_irq_val && sunxi_wdt->irq > 0 &&
	    wdt_dev->pretimeout > 0 && wdt_dev->pretimeout < wdt_dev->timeout)
		sunxi_wdt_arm_locked(sunxi_wdt,
				     wdt_dev->timeout - wdt_dev->pretimeout,
				     true);
	else
		writel(WDT_CTRL_RELOAD, sunxi_wdt->wdt_base + regs->wdt_ctrl);
	spin_unlock_irqrestore(&sunxi_wdt->lock, flags);

	return 0;
}

static bool sunxi_wdt_is_running(struct watchdog_device *wdt_dev)
{
	struct sunxi_wdt_dev *sunxi_wdt = watchdog_get_drvdata(wdt_dev);
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;

	return readl(sunxi_wdt->wdt_base + regs->wdt_mode) & WDT_MODE_EN;
}

static unsigned int sunxi_wdt_get_timeout(struct watchdog_device *wdt_dev)
{
	struct sunxi_wdt_dev *sunxi_wdt = watchdog_get_drvdata(wdt_dev);
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;
	unsigned int timeout;
	u32 interval;

	interval = readl(sunxi_wdt->wdt_base + regs->wdt_mode);
	interval >>= regs->wdt_timeout_shift;
	interval &= WDT_TIMEOUT_MASK;
	/* Round the 0.5-second interval up to the minimum representable timeout. */
	if (!interval)
		return WDT_MIN_TIMEOUT;

	for (timeout = WDT_MIN_TIMEOUT;
	     timeout < ARRAY_SIZE(wdt_timeout_map); timeout++) {
		if (wdt_timeout_map[timeout] == interval)
			return timeout;
	}

	/* Reserved interval encoding. */
	return 0;
}

static int sunxi_wdt_set_timeout(struct watchdog_device *wdt_dev,
		unsigned int timeout)
{
	struct sunxi_wdt_dev *sunxi_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = sunxi_wdt->wdt_base;
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;
	unsigned long flags;
	u32 reg;

	if (wdt_timeout_map[timeout] == 0)
		timeout++;

	sunxi_wdt->wdt_dev.timeout = timeout;

	spin_lock_irqsave(&sunxi_wdt->lock, flags);
	if (regs->wdt_irq_val && sunxi_wdt->irq > 0 &&
	    wdt_dev->pretimeout > 0 && wdt_dev->pretimeout < timeout) {
		if (watchdog_active(wdt_dev))
			sunxi_wdt_arm_locked(sunxi_wdt,
					     timeout - wdt_dev->pretimeout,
					     true);
		spin_unlock_irqrestore(&sunxi_wdt->lock, flags);
		return 0;
	}

	reg = readl(wdt_base + regs->wdt_mode);
	reg &= ~(WDT_TIMEOUT_MASK << regs->wdt_timeout_shift);
	reg |= wdt_timeout_map[timeout] << regs->wdt_timeout_shift;
	reg |= regs->wdt_key_val;
	writel(reg, wdt_base + regs->wdt_mode);
	writel(WDT_CTRL_RELOAD, wdt_base + regs->wdt_ctrl);
	spin_unlock_irqrestore(&sunxi_wdt->lock, flags);

	return 0;
}

static int sunxi_wdt_set_pretimeout(struct watchdog_device *wdt_dev,
				    unsigned int pretimeout)
{
	struct sunxi_wdt_dev *sunxi_wdt = watchdog_get_drvdata(wdt_dev);
	unsigned long flags;

	wdt_dev->pretimeout = pretimeout;

	if (watchdog_active(wdt_dev)) {
		spin_lock_irqsave(&sunxi_wdt->lock, flags);
		if (pretimeout > 0 && pretimeout < wdt_dev->timeout)
			sunxi_wdt_arm_locked(sunxi_wdt,
					     wdt_dev->timeout - pretimeout,
					     true);
		else
			sunxi_wdt_arm_locked(sunxi_wdt, wdt_dev->timeout,
					     false);
		spin_unlock_irqrestore(&sunxi_wdt->lock, flags);
	}

	return 0;
}

static irqreturn_t sunxi_wdt_isr(int irq, void *dev_id)
{
	struct sunxi_wdt_dev *sunxi_wdt = dev_id;
	void __iomem *wdt_base = sunxi_wdt->wdt_base;
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;
	unsigned long flags;
	u32 sta;

	spin_lock_irqsave(&sunxi_wdt->lock, flags);
	sta = readl(wdt_base + regs->wdt_irq_sta);
	if (!(sta & 1)) {
		spin_unlock_irqrestore(&sunxi_wdt->lock, flags);
		return IRQ_NONE;
	}

	/* Clear IRQ and arm Stage-2 hardware system reset for pretimeout secs */
	sunxi_wdt_arm_locked(sunxi_wdt,
			     sunxi_wdt->wdt_dev.pretimeout ?: WDT_MIN_TIMEOUT,
			     false);

	/*
	 * WDOG0 runs in the 32.768 kHz LOSC domain (~30.5 us/tick); wait for
	 * WDT_IRQ_STA to deassert before returning so the level-triggered GIC
	 * line does not re-enter the ISR across the LOSC sync window.
	 */
	for (int i = 0; i < 40 && (readl(wdt_base + regs->wdt_irq_sta) & 1); i++) {
		writel(1, wdt_base + regs->wdt_irq_sta);
		udelay(5);
	}
	spin_unlock_irqrestore(&sunxi_wdt->lock, flags);

	watchdog_notify_pretimeout(&sunxi_wdt->wdt_dev);

	return IRQ_HANDLED;
}

static int sunxi_wdt_stop(struct watchdog_device *wdt_dev)
{
	struct sunxi_wdt_dev *sunxi_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = sunxi_wdt->wdt_base;
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;
	unsigned long flags;

	spin_lock_irqsave(&sunxi_wdt->lock, flags);
	if (regs->wdt_irq_val) {
		writel(0, wdt_base + regs->wdt_irq_en);
		writel(1, wdt_base + regs->wdt_irq_sta);
	}
	writel(regs->wdt_key_val, wdt_base + regs->wdt_mode);
	spin_unlock_irqrestore(&sunxi_wdt->lock, flags);

	return 0;
}

static int sunxi_wdt_start(struct watchdog_device *wdt_dev)
{
	struct sunxi_wdt_dev *sunxi_wdt = watchdog_get_drvdata(wdt_dev);
	const struct sunxi_wdt_reg *regs = sunxi_wdt->wdt_regs;
	unsigned long flags;
	bool use_pretimeout;

	spin_lock_irqsave(&sunxi_wdt->lock, flags);
	use_pretimeout = regs->wdt_irq_val && sunxi_wdt->irq > 0 &&
			 wdt_dev->pretimeout > 0 &&
			 wdt_dev->pretimeout < wdt_dev->timeout;
	if (use_pretimeout)
		sunxi_wdt_arm_locked(sunxi_wdt,
				     wdt_dev->timeout - wdt_dev->pretimeout,
				     true);
	else
		sunxi_wdt_arm_locked(sunxi_wdt, wdt_dev->timeout, false);
	spin_unlock_irqrestore(&sunxi_wdt->lock, flags);

	return 0;
}

static const struct watchdog_info sunxi_wdt_info = {
	.identity	= DRV_NAME,
	.options	= WDIOF_SETTIMEOUT |
			  WDIOF_KEEPALIVEPING |
			  WDIOF_MAGICCLOSE,
};

static const struct watchdog_info sunxi_wdt_info_pretimeout = {
	.identity	= DRV_NAME,
	.options	= WDIOF_SETTIMEOUT |
			  WDIOF_KEEPALIVEPING |
			  WDIOF_MAGICCLOSE |
			  WDIOF_PRETIMEOUT,
};

static const struct watchdog_ops sunxi_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= sunxi_wdt_start,
	.stop		= sunxi_wdt_stop,
	.ping		= sunxi_wdt_ping,
	.set_timeout	= sunxi_wdt_set_timeout,
	.set_pretimeout	= sunxi_wdt_set_pretimeout,
	.restart	= sunxi_wdt_restart,
};

static const struct sunxi_wdt_reg sun4i_wdt_reg = {
	.wdt_ctrl = 0x00,
	.wdt_cfg = 0x04,
	.wdt_mode = 0x04,
	.wdt_timeout_shift = 3,
	.wdt_reset_mask = 0x02,
	.wdt_reset_val = 0x02,
};

static const struct sunxi_wdt_reg sun6i_wdt_reg = {
	.wdt_ctrl = 0x10,
	.wdt_cfg = 0x14,
	.wdt_mode = 0x18,
	.wdt_timeout_shift = 4,
	.wdt_reset_mask = 0x03,
	.wdt_reset_val = 0x01,
	.wdt_irq_en = 0x00,
	.wdt_irq_sta = 0x04,
	.wdt_irq_val = 0x02,
};

static const struct sunxi_wdt_reg sun20i_wdt_reg = {
	.wdt_ctrl = 0x10,
	.wdt_cfg = 0x14,
	.wdt_mode = 0x18,
	.wdt_timeout_shift = 4,
	.wdt_reset_mask = 0x03,
	.wdt_reset_val = 0x01,
	.wdt_key_val = 0x16aa0000,
};

static const struct sunxi_wdt_reg sun55i_wdt_reg = {
	.wdt_ctrl = 0x0c,
	.wdt_cfg = 0x10,
	.wdt_mode = 0x14,
	.wdt_timeout_shift = 4,
	.wdt_reset_mask = 0x03,
	.wdt_reset_val = 0x01,
	.wdt_key_val = 0x16aa0000,
};

static const struct of_device_id sunxi_wdt_dt_ids[] = {
	{ .compatible = "allwinner,sun4i-a10-wdt", .data = &sun4i_wdt_reg },
	{ .compatible = "allwinner,sun6i-a31-wdt", .data = &sun6i_wdt_reg },
	{ .compatible = "allwinner,sun20i-d1-wdt", .data = &sun20i_wdt_reg },
	{ .compatible = "allwinner,sun55i-a523-wdt", .data = &sun55i_wdt_reg },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sunxi_wdt_dt_ids);

static int sunxi_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sunxi_wdt_dev *sunxi_wdt;
	unsigned int running_timeout;
	int err;

	sunxi_wdt = devm_kzalloc_obj(dev, *sunxi_wdt);
	if (!sunxi_wdt)
		return -ENOMEM;

	sunxi_wdt->wdt_regs = of_device_get_match_data(dev);
	if (!sunxi_wdt->wdt_regs)
		return -ENODEV;

	sunxi_wdt->wdt_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sunxi_wdt->wdt_base))
		return PTR_ERR(sunxi_wdt->wdt_base);

	spin_lock_init(&sunxi_wdt->lock);
	sunxi_wdt->irq = -ENXIO;
	sunxi_wdt->wdt_dev.info = &sunxi_wdt_info;
	if (sunxi_wdt->wdt_regs->wdt_irq_val) {
		int irq = platform_get_irq_optional(pdev, 0);

		if (irq > 0) {
			err = devm_request_irq(dev, irq, sunxi_wdt_isr, 0,
					       DRV_NAME, sunxi_wdt);
			if (!err) {
				sunxi_wdt->irq = irq;
				sunxi_wdt->wdt_dev.info =
					&sunxi_wdt_info_pretimeout;
			}
		}
	}

	sunxi_wdt->wdt_dev.ops = &sunxi_wdt_ops;
	sunxi_wdt->wdt_dev.timeout = WDT_MAX_TIMEOUT;
	sunxi_wdt->wdt_dev.max_timeout = WDT_MAX_TIMEOUT;
	sunxi_wdt->wdt_dev.min_timeout = WDT_MIN_TIMEOUT;
	sunxi_wdt->wdt_dev.parent = dev;

	watchdog_init_timeout(&sunxi_wdt->wdt_dev, timeout, dev);
	watchdog_set_nowayout(&sunxi_wdt->wdt_dev, nowayout);
	watchdog_set_restart_priority(&sunxi_wdt->wdt_dev, 128);

	watchdog_set_drvdata(&sunxi_wdt->wdt_dev, sunxi_wdt);
	platform_set_drvdata(pdev, sunxi_wdt);

	if (sunxi_wdt_is_running(&sunxi_wdt->wdt_dev)) {
		running_timeout = sunxi_wdt_get_timeout(&sunxi_wdt->wdt_dev);
		if (running_timeout)
			sunxi_wdt->wdt_dev.timeout = running_timeout;

		err = sunxi_wdt_start(&sunxi_wdt->wdt_dev);
		if (err)
			return err;

		set_bit(WDOG_HW_RUNNING, &sunxi_wdt->wdt_dev.status);
	}

	watchdog_stop_on_reboot(&sunxi_wdt->wdt_dev);
	err = devm_watchdog_register_device(dev, &sunxi_wdt->wdt_dev);
	if (unlikely(err))
		return err;

	dev_info(dev, "Watchdog enabled (timeout=%d sec, nowayout=%d)",
		 sunxi_wdt->wdt_dev.timeout, nowayout);

	return 0;
}

/*
 * The counter keeps running while the system sleeps and nobody pings it,
 * so a running watchdog resets the board partway into a suspend. Stop it
 * on the way down and restart it (which also reloads the counter) on the
 * way up.
 */
static bool sunxi_wdt_needs_pm(struct sunxi_wdt_dev *sunxi_wdt)
{
	return watchdog_active(&sunxi_wdt->wdt_dev) ||
	       watchdog_hw_running(&sunxi_wdt->wdt_dev);
}

static int sunxi_wdt_suspend(struct device *dev)
{
	struct sunxi_wdt_dev *sunxi_wdt = dev_get_drvdata(dev);

	if (sunxi_wdt_needs_pm(sunxi_wdt))
		return sunxi_wdt_stop(&sunxi_wdt->wdt_dev);

	return 0;
}

static int sunxi_wdt_resume(struct device *dev)
{
	struct sunxi_wdt_dev *sunxi_wdt = dev_get_drvdata(dev);

	if (sunxi_wdt_needs_pm(sunxi_wdt))
		return sunxi_wdt_start(&sunxi_wdt->wdt_dev);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sunxi_wdt_pm_ops, sunxi_wdt_suspend,
				sunxi_wdt_resume);

static struct platform_driver sunxi_wdt_driver = {
	.probe		= sunxi_wdt_probe,
	.driver		= {
		.name		= DRV_NAME,
		.of_match_table	= sunxi_wdt_dt_ids,
		.pm		= pm_sleep_ptr(&sunxi_wdt_pm_ops),
	},
};

module_platform_driver(sunxi_wdt_driver);

module_param(timeout, uint, 0);
MODULE_PARM_DESC(timeout, "Watchdog heartbeat in seconds");

module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started "
		"(default=" __stringify(WATCHDOG_NOWAYOUT) ")");

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Carlo Caione <carlo.caione@gmail.com>");
MODULE_AUTHOR("Henrik Nordstrom <henrik@henriknordstrom.net>");
MODULE_DESCRIPTION("sunxi WatchDog Timer Driver");
MODULE_VERSION(DRV_VERSION);
