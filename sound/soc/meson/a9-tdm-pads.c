// SPDX-License-Identifier: GPL-2.0
//
// Copyright (c) 2026 Da Xue <da@libre.computer>

/*
 * TDM data pads of the Amlogic A9 used as inputs.
 *
 * On older SoCs a pin has separate functions for TDM data in and out. A9 has
 * one function per data pad, and registers in the audio block that choose the
 * direction. After a reset of that block every pad is an output. If the pin
 * already has the TDM function then, the SoC drives against the codec. The
 * driver core selects a "default" pin state before probe, which is too early,
 * so this driver selects the states itself: the pins get the TDM function
 * only while the pads are known to be inputs.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/slab.h>

/* Source pad of each TDM input lane, 4 lanes per register */
#define TDM_PADS_IN_SEL(lane)		(((lane) / 4) * 4)
#define TDM_PADS_IN_SEL_SHIFT(lane)	(((lane) % 4) * 8)
#define TDM_PADS_IN_SEL_MASK		GENMASK(4, 0)
/* One bit per pad: 0 = direction from TDM_PADS_OEN, 1 = from the TDM output */
#define TDM_PADS_OEN_SEL		0x38
/* One bit per pad: 0 = output, 1 = input */
#define TDM_PADS_OEN			0x3c

#define TDM_PADS_LANES			24
#define TDM_PADS_NUM			32

struct a9_tdm_pads {
	void __iomem *regs;
	struct clk *clk;
	struct pinctrl *pinctrl;
	struct pinctrl_state *idle;
	struct pinctrl_state *input;
	unsigned int num;
	u32 map[TDM_PADS_LANES * 2];
};

static void a9_tdm_pads_update(struct a9_tdm_pads *pads, unsigned int reg,
			       u32 mask, u32 val)
{
	u32 tmp = readl(pads->regs + reg);

	writel((tmp & ~mask) | val, pads->regs + reg);
}

/* Turn the pads into inputs, then connect the pins, in this order */
static int a9_tdm_pads_connect(struct device *dev)
{
	struct a9_tdm_pads *pads = dev_get_drvdata(dev);
	u32 inputs = 0;
	unsigned int i;
	int ret;

	ret = clk_prepare_enable(pads->clk);
	if (ret)
		return ret;

	for (i = 0; i < pads->num; i += 2) {
		u32 lane = pads->map[i];
		u32 pad = pads->map[i + 1];

		a9_tdm_pads_update(pads, TDM_PADS_IN_SEL(lane),
				   TDM_PADS_IN_SEL_MASK << TDM_PADS_IN_SEL_SHIFT(lane),
				   pad << TDM_PADS_IN_SEL_SHIFT(lane));
		inputs |= BIT(pad);
	}

	/* The direction first, so that no pad follows the register too early */
	a9_tdm_pads_update(pads, TDM_PADS_OEN, inputs, inputs);
	a9_tdm_pads_update(pads, TDM_PADS_OEN_SEL, inputs, 0);

	/* This read also makes sure that the writes have reached the pads */
	if ((readl(pads->regs + TDM_PADS_OEN) & inputs) != inputs ||
	    readl(pads->regs + TDM_PADS_OEN_SEL) & inputs) {
		dev_err(dev, "the pads did not turn into inputs\n");
		ret = -EIO;
	}

	clk_disable_unprepare(pads->clk);
	if (ret)
		return ret;

	return pinctrl_select_state(pads->pinctrl, pads->input);
}

static int a9_tdm_pads_parse(struct device *dev, struct a9_tdm_pads *pads)
{
	int i, num, ret;

	num = device_property_count_u32(dev, "amlogic,tdmin-pads");
	if (num < 0)
		return num;
	if (!num || num % 2 || num > ARRAY_SIZE(pads->map))
		return -EINVAL;

	ret = device_property_read_u32_array(dev, "amlogic,tdmin-pads",
					     pads->map, num);
	if (ret)
		return ret;

	for (i = 0; i < num; i += 2)
		if (pads->map[i] >= TDM_PADS_LANES ||
		    pads->map[i + 1] >= TDM_PADS_NUM)
			return -EINVAL;

	pads->num = num;

	return 0;
}

static int a9_tdm_pads_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a9_tdm_pads *pads;
	int ret;

	pads = devm_kzalloc(dev, sizeof(*pads), GFP_KERNEL);
	if (!pads)
		return -ENOMEM;
	platform_set_drvdata(pdev, pads);

	ret = a9_tdm_pads_parse(dev, pads);
	if (ret)
		return dev_err_probe(dev, ret, "bad amlogic,tdmin-pads\n");

	pads->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pads->regs))
		return PTR_ERR(pads->regs);

	/* The provider resets the pads before it registers this clock */
	pads->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(pads->clk))
		return dev_err_probe(dev, PTR_ERR(pads->clk), "failed to get clock\n");

	pads->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(pads->pinctrl))
		return dev_err_probe(dev, PTR_ERR(pads->pinctrl), "failed to get pins\n");

	pads->idle = pinctrl_lookup_state(pads->pinctrl, "idle");
	if (IS_ERR(pads->idle))
		return dev_err_probe(dev, PTR_ERR(pads->idle), "no idle pin state\n");

	pads->input = pinctrl_lookup_state(pads->pinctrl, "input");
	if (IS_ERR(pads->input))
		return dev_err_probe(dev, PTR_ERR(pads->input), "no input pin state\n");

	/* The firmware may have left the pins with the TDM function */
	ret = pinctrl_select_state(pads->pinctrl, pads->idle);
	if (ret)
		return dev_err_probe(dev, ret, "failed to disconnect the pins\n");

	ret = a9_tdm_pads_connect(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to connect the pads\n");

	return 0;
}

static void a9_tdm_pads_remove(struct platform_device *pdev)
{
	struct a9_tdm_pads *pads = platform_get_drvdata(pdev);

	pinctrl_select_state(pads->pinctrl, pads->idle);
}

/* The audio power domain goes off in suspend, which undoes the direction */
static int a9_tdm_pads_suspend(struct device *dev)
{
	struct a9_tdm_pads *pads = dev_get_drvdata(dev);

	return pinctrl_select_state(pads->pinctrl, pads->idle);
}

static DEFINE_SIMPLE_DEV_PM_OPS(a9_tdm_pads_pm_ops, a9_tdm_pads_suspend,
				a9_tdm_pads_connect);

static const struct of_device_id a9_tdm_pads_of_match[] = {
	{ .compatible = "amlogic,a9-tdm-pads", },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, a9_tdm_pads_of_match);

static struct platform_driver a9_tdm_pads_driver = {
	.probe	= a9_tdm_pads_probe,
	.remove	= a9_tdm_pads_remove,
	.driver	= {
		.name		= "a9-tdm-pads",
		.of_match_table	= a9_tdm_pads_of_match,
		.pm		= pm_sleep_ptr(&a9_tdm_pads_pm_ops),
	},
};
module_platform_driver(a9_tdm_pads_driver);

MODULE_DESCRIPTION("Amlogic A9 TDM data pad driver");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
