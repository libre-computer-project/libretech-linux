// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic SM1 audio loopback A
 *
 * Copyright (c) 2026 Libre Computer
 *
 * Loopback A takes a capture source (its data-in: TDMIN_A, B or C) and
 * hands it on as one stream, which a capture FIFO takes as TODDR input 7
 * and the VAD takes as its source 7 (LOOPBACK_A). The SM1 VAD computes on
 * nothing else from TDM, so this block is the VAD's input stage.
 *
 * Only the data-in side is driven. The reference side (TDMIN_LB) is not.
 * The data-in format is the vendor's for TDM: 32-bit slots, msb 31, lsb 0,
 * two channels, at the data-in's rate.
 *
 * The bus gate is taken at probe and held until unbind: a read with it off
 * stalls the bus.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <sound/soc.h>

#define LB_CTRL0			0x00
#define  LB_CTRL0_ENABLE		BIT(31)
#define  LB_CTRL0_LB_RATE		BIT(30)	/* clear: the data-in's rate */
#define  LB_CTRL0_EXT_SIGNED		BIT(29)
#define  LB_CTRL0_CHNUM_EN		BIT(27)
#define  LB_CTRL0_TYPE			GENMASK(15, 13)
#define  LB_CTRL0_MSB			GENMASK(12, 8)
#define  LB_CTRL0_LSB			GENMASK(7, 3)
#define  LB_CTRL0_SEL_SHIFT		0
#define LB_CTRL1			0x04
#define LB_CTRL2			0x08
#define  LB_CTRL2_CHNUM			GENMASK(23, 16)	/* channels - 1 */
#define  LB_CTRL2_CHMASK		GENMASK(15, 0)
#define LB_CTRL3			0x0c
#define LB_STS				0x30

#define LB_CHANNELS			2

static const char * const meson_lb_sel_texts[] = { "IN 0", "IN 1", "IN 2" };

static SOC_ENUM_SINGLE_DECL(meson_lb_sel_enum, LB_CTRL0, LB_CTRL0_SEL_SHIFT,
			    meson_lb_sel_texts);

static const struct snd_kcontrol_new meson_lb_in_mux =
	SOC_DAPM_ENUM("Input Source", meson_lb_sel_enum);

static int meson_lb_event(struct snd_soc_dapm_widget *w,
			  struct snd_kcontrol *control, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(component, LB_CTRL0,
			LB_CTRL0_LB_RATE | LB_CTRL0_EXT_SIGNED |
			LB_CTRL0_TYPE | LB_CTRL0_MSB | LB_CTRL0_LSB,
			FIELD_PREP(LB_CTRL0_TYPE, 0) |
			FIELD_PREP(LB_CTRL0_MSB, 31) |
			FIELD_PREP(LB_CTRL0_LSB, 0));
		snd_soc_component_write(component, LB_CTRL2,
			FIELD_PREP(LB_CTRL2_CHNUM, LB_CHANNELS - 1) |
			FIELD_PREP(LB_CTRL2_CHMASK, GENMASK(LB_CHANNELS - 1, 0)));
		snd_soc_component_update_bits(component, LB_CTRL0,
			LB_CTRL0_ENABLE | LB_CTRL0_CHNUM_EN,
			LB_CTRL0_ENABLE | LB_CTRL0_CHNUM_EN);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		snd_soc_component_update_bits(component, LB_CTRL0,
			LB_CTRL0_ENABLE | LB_CTRL0_CHNUM_EN, 0);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget meson_lb_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("IN 0", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("IN 1", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("IN 2", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MUX("SRC SEL", SND_SOC_NOPM, 0, 0, &meson_lb_in_mux),
	SND_SOC_DAPM_PGA_E("LB", SND_SOC_NOPM, 0, 0, NULL, 0, meson_lb_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_AIF_OUT("OUT", NULL, 0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route meson_lb_dapm_routes[] = {
	{ "SRC SEL", "IN 0", "IN 0" },
	{ "SRC SEL", "IN 1", "IN 1" },
	{ "SRC SEL", "IN 2", "IN 2" },
	{ "LB", NULL, "SRC SEL" },
	{ "OUT", NULL, "LB" },
};

static const struct snd_soc_component_driver meson_lb_component_drv = {
	.dapm_widgets		= meson_lb_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(meson_lb_dapm_widgets),
	.dapm_routes		= meson_lb_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(meson_lb_dapm_routes),
};

static const struct regmap_config meson_lb_regmap_cfg = {
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= LB_STS,
};

static int meson_lb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regmap *map;
	struct clk *pclk;
	void __iomem *regs;

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	/* Held until unbind: see the top of this file */
	pclk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(pclk))
		return dev_err_probe(dev, PTR_ERR(pclk), "failed to get pclk\n");

	map = devm_regmap_init_mmio(dev, regs, &meson_lb_regmap_cfg);
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map),
				     "failed to init regmap\n");

	/* Off until DAPM powers the path */
	regmap_update_bits(map, LB_CTRL0, LB_CTRL0_ENABLE | LB_CTRL0_CHNUM_EN, 0);

	return devm_snd_soc_register_component(dev, &meson_lb_component_drv,
					       NULL, 0);
}

static const struct of_device_id meson_lb_of_match[] = {
	{ .compatible = "amlogic,sm1-loopback" },
	{}
};
MODULE_DEVICE_TABLE(of, meson_lb_of_match);

static struct platform_driver meson_lb_pdrv = {
	.probe = meson_lb_probe,
	.driver = {
		.name = "meson-loopback",
		.of_match_table = meson_lb_of_match,
	},
};
module_platform_driver(meson_lb_pdrv);

MODULE_DESCRIPTION("Amlogic SM1 audio loopback");
MODULE_LICENSE("GPL");
