// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek eDP PHY (MT8189, MT8196).
 *
 * Registered by the DP transmitter driver as "mediatek-edp-phy" with the PHY
 * register regmap. From the ChromeOS driver (chromeos-6.6
 * drivers/phy/mediatek/phy-mtk-edp.c), with only the MT8189 and MT8196 data.
 *
 * Several ChromeOS regmap_update_bits() calls pass value and mask swapped.
 * This driver writes what those calls really write, because that is the
 * sequence the panels were brought up with: no IPMUX write, no PHY reset
 * pulse (the reset is only released), and lane enable bits [3:0] set to 0xf on
 * MT8196 and 0 on MT8189.
 *
 * Copyright (c) 2019-2022 MediaTek Inc.
 * Copyright (c) 2022 BayLibre
 */

#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/mediatek/mtk-edp-phy.h>

#define PHYD_DIG_LAN0_OFFSET		0x1000
#define PHYD_DIG_LAN_STRIDE		0x100
#define PHYD_DIG_GLB_OFFSET		0x1400

#define DP_PHY_DIG_PLL_CTL_0		(PHYD_DIG_GLB_OFFSET + 0x10)
#define FORCE_PWORE_STATE_FLDMASK		GENMASK(2, 0)
#define FORCE_PWORE_STATE_VALUE			0x7

#define MTK_DP_PHY_DIG_PLL_CTL_1	(PHYD_DIG_GLB_OFFSET + 0x14)
#define TPLL_SSC_EN				BIT(8)

#define MTK_DP_PHY_DIG_SW_RST		(PHYD_DIG_GLB_OFFSET + 0x38)
#define DP_GLB_SW_RST_PHYD			BIT(0)

#define MTK_DP_PHY_DIG_BIT_RATE		(PHYD_DIG_GLB_OFFSET + 0x3c)

#define DP_PHY_DIG_TX_CTL_0		(PHYD_DIG_GLB_OFFSET + 0x74)
#define TX_LN_EN_FLDMASK			GENMASK(3, 0)

/* per-lane drive force register, offset from the lane base */
#define DRIVING_FORCE			0x30
#define DRIVING_FORCE_MT8189		0x18

#define MTK_EDP_MAX_LANES		4

struct mtk_edp_phy_conf {
	u32 tx_ln_en_val;	/* written to DP_PHY_DIG_TX_CTL_0[3:0] */
	u8 bit_rate[4];		/* RBR, HBR, HBR2, HBR3 */
	u32 driving_force;
	u32 swing_mask;
	u8 swing_pos;
	u32 pre_emph_mask;
	u8 pre_emph_pos;
};

struct mtk_edp_phy {
	struct regmap *regs;
	const struct mtk_edp_phy_conf *conf;
};

static const struct mtk_edp_phy_conf mt8196_edp_phy_conf = {
	.tx_ln_en_val = 0xf,
	.bit_rate = { 0x1, 0x4, 0x7, 0x9 },
	.driving_force = DRIVING_FORCE,
	.swing_mask = GENMASK(2, 1),
	.swing_pos = 1,
	.pre_emph_mask = GENMASK(4, 3),
	.pre_emph_pos = 3,
};

static const struct mtk_edp_phy_conf mt8189_edp_phy_conf = {
	.tx_ln_en_val = 0x0,
	.bit_rate = { 0x0, 0x1, 0x2, 0x3 },
	.driving_force = DRIVING_FORCE_MT8189,
	.swing_mask = GENMASK(2, 1),
	.swing_pos = 1,
	.pre_emph_mask = GENMASK(6, 5),
	.pre_emph_pos = 5,
};

static u32 mtk_edp_phy_drive_reg(struct mtk_edp_phy *edp_phy, unsigned int lane)
{
	return PHYD_DIG_LAN0_OFFSET + lane * PHYD_DIG_LAN_STRIDE +
	       edp_phy->conf->driving_force;
}

static int mtk_edp_phy_init(struct phy *phy)
{
	struct mtk_edp_phy *edp_phy = phy_get_drvdata(phy);

	regmap_update_bits(edp_phy->regs, DP_PHY_DIG_PLL_CTL_0,
			   FORCE_PWORE_STATE_FLDMASK, FORCE_PWORE_STATE_VALUE);

	return 0;
}

static int mtk_edp_phy_configure(struct phy *phy, union phy_configure_opts *opts)
{
	struct mtk_edp_phy *edp_phy = phy_get_drvdata(phy);
	const struct mtk_edp_phy_conf *conf = edp_phy->conf;
	unsigned int lane;
	u32 val;

	if (opts->dp.set_rate) {
		switch (opts->dp.link_rate) {
		case 1620:
			val = conf->bit_rate[0];
			break;
		case 2700:
			val = conf->bit_rate[1];
			break;
		case 5400:
			val = conf->bit_rate[2];
			break;
		case 8100:
			val = conf->bit_rate[3];
			break;
		default:
			dev_err(&phy->dev, "Unknown link rate %u\n", opts->dp.link_rate);
			return -EINVAL;
		}
		regmap_write(edp_phy->regs, MTK_DP_PHY_DIG_BIT_RATE, val);
	}

	if (opts->dp.set_lanes)
		regmap_update_bits(edp_phy->regs, DP_PHY_DIG_TX_CTL_0,
				   TX_LN_EN_FLDMASK, conf->tx_ln_en_val);

	if (opts->dp.set_voltages) {
		if (opts->dp.lanes != 1 && opts->dp.lanes != 2 && opts->dp.lanes != 4) {
			dev_err(&phy->dev, "Wrong lanes config: %u\n", opts->dp.lanes);
			return -EINVAL;
		}
		for (lane = 0; lane < opts->dp.lanes; lane++)
			regmap_update_bits(edp_phy->regs, mtk_edp_phy_drive_reg(edp_phy, lane),
					   conf->swing_mask | conf->pre_emph_mask,
					   opts->dp.voltage[lane] << conf->swing_pos |
					   opts->dp.pre[lane] << conf->pre_emph_pos);
	}

	regmap_update_bits(edp_phy->regs, MTK_DP_PHY_DIG_PLL_CTL_1,
			   TPLL_SSC_EN, opts->dp.ssc ? 0 : TPLL_SSC_EN);

	return 0;
}

static int mtk_edp_phy_reset(struct phy *phy)
{
	struct mtk_edp_phy *edp_phy = phy_get_drvdata(phy);
	const struct mtk_edp_phy_conf *conf = edp_phy->conf;
	unsigned int lane;

	/* release the PHY digital reset and clear the lane drive levels */
	regmap_update_bits(edp_phy->regs, MTK_DP_PHY_DIG_SW_RST,
			   DP_GLB_SW_RST_PHYD, DP_GLB_SW_RST_PHYD);
	for (lane = 0; lane < MTK_EDP_MAX_LANES; lane++)
		regmap_update_bits(edp_phy->regs, mtk_edp_phy_drive_reg(edp_phy, lane),
				   conf->swing_mask | conf->pre_emph_mask, 0);

	return 0;
}

static const struct phy_ops mtk_edp_phy_ops = {
	.init = mtk_edp_phy_init,
	.configure = mtk_edp_phy_configure,
	.reset = mtk_edp_phy_reset,
	.owner = THIS_MODULE,
};

static int mtk_edp_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_edp_phy_data *pdata = dev->platform_data;
	struct mtk_edp_phy *edp_phy;
	struct phy *phy;

	if (!pdata || !pdata->phy_regs)
		return dev_err_probe(dev, -EINVAL, "No eDP PHY regmap passed\n");

	edp_phy = devm_kzalloc(dev, sizeof(*edp_phy), GFP_KERNEL);
	if (!edp_phy)
		return -ENOMEM;

	edp_phy->regs = pdata->phy_regs;
	switch (pdata->edp_ver) {
	case MTK_EDP_SOC_TYPE_MT8196:
		edp_phy->conf = &mt8196_edp_phy_conf;
		break;
	case MTK_EDP_SOC_TYPE_MT8189:
		edp_phy->conf = &mt8189_edp_phy_conf;
		break;
	default:
		return dev_err_probe(dev, -EINVAL, "Unknown eDP version %u\n",
				     pdata->edp_ver);
	}

	phy = devm_phy_create(dev, NULL, &mtk_edp_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "Failed to create eDP PHY\n");

	phy_set_drvdata(phy, edp_phy);
	if (!dev->of_node)
		phy_create_lookup(phy, "edp", dev_name(dev));

	return 0;
}

static struct platform_driver mtk_edp_phy_driver = {
	.probe = mtk_edp_phy_probe,
	.driver = {
		.name = "mediatek-edp-phy",
	},
};
module_platform_driver(mtk_edp_phy_driver);

MODULE_DESCRIPTION("MediaTek eDP PHY driver");
MODULE_LICENSE("GPL");
