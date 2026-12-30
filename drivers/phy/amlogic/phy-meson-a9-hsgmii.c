// SPDX-License-Identifier: (GPL-2.0+ OR MIT)
/*
 * Amlogic A9 HSGMII SerDes PHY
 *
 * Register use and values follow the vendor driver:
 * Copyright (c) 2026 Amlogic, Inc. All rights reserved.
 *
 * The block starts its PLL and receiver by itself and takes the line rate from
 * the speed bits of the MAC, so there is no rate to program here. Only the
 * vendor's default "fast link" start is supported.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/ethtool.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mux/consumer.h>
#include <linux/phy.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#define HSG_RX_CFG0			0x000
#define HSG_RX_CFG1			0x004
#define  HSG_RX_CFG1_TERM		GENMASK(7, 4)
#define HSG_RX_CFG2			0x008
#define HSG_RX_CFG3			0x00c
#define HSG_RX_CFG4			0x010
#define HSG_RX_CFG7			0x01c
#define HSG_RX_CFG8			0x020
#define HSG_RX_CFG9			0x024
#define HSG_TX_CFG0			0x080
#define HSG_TX_CFG1			0x084
#define HSG_TX_CFG2			0x088
#define  HSG_TX_CFG2_AMPLITUDE		GENMASK(4, 0)
#define  HSG_TX_CFG2_PULL_UP		GENMASK(7, 5)
#define  HSG_TX_CFG2_PULL_DOWN		GENMASK(10, 8)
#define HSG_INIT_CTRL			0x090
#define  HSG_INIT_CTRL_PHY_SYNC		BIT(5)
#define HSG_BYPASS_PLL_CTRL		0x0c8
#define  HSG_BYPASS_PLL_CTRL_MANUAL	BIT(0)
#define HSG_PLL0_HCSL_L_REG0		0x0cc
#define HSG_PLL0_L_REG0			0x0d0
#define HSG_PLL0_L_REG1			0x0d4
#define HSG_PLL1_L_REG0			0x0d8
#define HSG_PLL1_L_REG1			0x0dc
#define HSG_PLL1_L_REG2			0x0e0
#define HSG_PLL0_HCSL_H_REG0		0x0e4
#define HSG_PLL0_H_REG0			0x0e8
#define HSG_PLL0_H_REG1			0x0ec
#define HSG_PLL1_H_REG0			0x0f0
#define HSG_PLL1_H_REG1			0x0f4
#define HSG_PLL1_H_REG2			0x0f8
#define HSG_PLL_INIT_DEBUG		0x208
#define  HSG_PLL_INIT_DEBUG_PLL1_LOCK	BIT(1)
#define HSG_RX_CTRL_DEBUG		0x20c
#define  HSG_RX_CTRL_DEBUG_PCS_SYNC	BIT(0)
#define  HSG_RX_CTRL_DEBUG_CDR_LOCK	BIT(1)
#define  HSG_RX_CTRL_DEBUG_RX_READY	BIT(2)
#define  HSG_RX_CTRL_DEBUG_UP		(HSG_RX_CTRL_DEBUG_PCS_SYNC | \
					 HSG_RX_CTRL_DEBUG_CDR_LOCK | \
					 HSG_RX_CTRL_DEBUG_RX_READY)

/* "trim" region, one fused word */
#define TRIM_TX_PULL_DOWN		GENMASK(2, 0)
#define TRIM_TX_PULL_UP			GENMASK(5, 3)
#define TRIM_TX_TERM_VALID		BIT(6)
#define TRIM_TX_AMPLITUDE		GENMASK(11, 7)
#define TRIM_TX_AMPLITUDE_VALID		BIT(12)
#define TRIM_RX_TERM			GENMASK(16, 13)
#define TRIM_RX_TERM_VALID		BIT(17)

/* State of the lane switch that connects the lane to this PHY */
#define LANE_HSGMII			0

#define HSG_LOCK_POLL_US		1500
#define HSG_LOCK_TIMEOUT_US		750000

struct meson_a9_hsgmii {
	struct device *dev;
	void __iomem *base;
	void __iomem *trim;
	struct reset_control *rst_phy;
	struct reset_control *rst_apb;
	struct mux_control *lane;
	phy_interface_t interface;
};

struct meson_a9_hsgmii_reg {
	u32 reg;
	u32 val;
};

static const struct meson_a9_hsgmii_reg meson_a9_hsgmii_on[] = {
	/* Receiver. CFG8 and CFG9 are for 2.5G, CFG2 and CFG3 for 1G. */
	{ HSG_RX_CFG1, 0xe9943075 },
	{ HSG_RX_CFG8, 0x5c144268 },
	{ HSG_RX_CFG9, 0x2c0014d4 },
	{ HSG_RX_CFG2, 0x54164268 },
	{ HSG_RX_CFG3, 0x2c001cd4 },
	{ HSG_RX_CFG4, 0x2011104f },
	{ HSG_RX_CFG0, 0x00007600 },
	{ HSG_RX_CFG7, 0x0078e80a },
	/* Transmitter at 2.5G and 1G, without boost and de-emphasis */
	{ HSG_TX_CFG0, 0x00153c5a },
	{ HSG_TX_CFG1, 0x0015fc5a },
};

static const struct meson_a9_hsgmii_reg meson_a9_hsgmii_off[] = {
	/* PLLs at 2.5G, then at 1G */
	{ HSG_PLL0_HCSL_H_REG0, 0x80899788 },
	{ HSG_PLL0_H_REG0, 0x02ee55e9 },
	{ HSG_PLL0_H_REG1, 0x002a4085 },
	{ HSG_PLL1_H_REG0, 0x40000071 },
	{ HSG_PLL1_H_REG1, 0x1842a320 },
	{ HSG_PLL1_H_REG2, 0x00000050 },
	{ HSG_PLL0_HCSL_L_REG0, 0x80899788 },
	{ HSG_PLL0_L_REG0, 0x01f455e9 },
	{ HSG_PLL0_L_REG1, 0x0009e7e5 },
	{ HSG_PLL1_L_REG0, 0x40000071 },
	{ HSG_PLL1_L_REG1, 0x1842a320 },
	{ HSG_PLL1_L_REG2, 0x00000050 },
	/* Receiver */
	{ HSG_RX_CFG4, 0x00000000 },
	{ HSG_RX_CFG9, 0x00000000 },
	{ HSG_RX_CFG8, 0x00000200 },
	{ HSG_RX_CFG3, 0x00000000 },
	{ HSG_RX_CFG2, 0x00000200 },
	{ HSG_RX_CFG1, 0x00000075 },
	{ HSG_RX_CFG0, 0x0000f600 },
	/* Transmitter */
	{ HSG_TX_CFG0, 0x001800b0 },
	{ HSG_TX_CFG1, 0x001800b0 },
};

static void meson_a9_hsgmii_update(struct meson_a9_hsgmii *priv, u32 reg,
				   u32 mask, u32 val)
{
	writel((readl(priv->base + reg) & ~mask) | val, priv->base + reg);
}

static void meson_a9_hsgmii_write(struct meson_a9_hsgmii *priv,
				  const struct meson_a9_hsgmii_reg *regs,
				  unsigned int num)
{
	unsigned int i;

	for (i = 0; i < num; i++)
		writel(regs[i].val, priv->base + regs[i].reg);
}

static void meson_a9_hsgmii_calibrate(struct meson_a9_hsgmii *priv)
{
	u32 fuse = readl(priv->trim);

	if (fuse & TRIM_TX_TERM_VALID)
		meson_a9_hsgmii_update(priv, HSG_TX_CFG2,
				       HSG_TX_CFG2_PULL_DOWN |
				       HSG_TX_CFG2_PULL_UP,
				       FIELD_PREP(HSG_TX_CFG2_PULL_DOWN,
						  FIELD_GET(TRIM_TX_PULL_DOWN, fuse)) |
				       FIELD_PREP(HSG_TX_CFG2_PULL_UP,
						  FIELD_GET(TRIM_TX_PULL_UP, fuse)));

	if (fuse & TRIM_TX_AMPLITUDE_VALID)
		meson_a9_hsgmii_update(priv, HSG_TX_CFG2, HSG_TX_CFG2_AMPLITUDE,
				       FIELD_PREP(HSG_TX_CFG2_AMPLITUDE,
						  FIELD_GET(TRIM_TX_AMPLITUDE, fuse)));

	if (fuse & TRIM_RX_TERM_VALID)
		meson_a9_hsgmii_update(priv, HSG_RX_CFG1, HSG_RX_CFG1_TERM,
				       FIELD_PREP(HSG_RX_CFG1_TERM,
						  FIELD_GET(TRIM_RX_TERM, fuse)));
}

static int meson_a9_hsgmii_restart(struct meson_a9_hsgmii *priv)
{
	int ret;

	/* A pulse. It restarts the start-up sequence and keeps the registers. */
	ret = reset_control_reset(priv->rst_phy);
	if (ret)
		return ret;
	usleep_range(100, 200);

	return 0;
}

static int meson_a9_hsgmii_init(struct phy *phy)
{
	struct meson_a9_hsgmii *priv = phy_get_drvdata(phy);
	int ret;

	ret = mux_control_try_select(priv->lane, LANE_HSGMII);
	if (ret) {
		dev_err(priv->dev, "lane switch: %s\n",
			ret == -EBUSY ? "in use by USB or PCIe" : "failed");
		return ret;
	}

	ret = reset_control_deassert(priv->rst_apb);
	if (ret)
		goto err_mux;

	ret = reset_control_deassert(priv->rst_phy);
	if (ret)
		goto err_mux;

	ret = meson_a9_hsgmii_restart(priv);
	if (ret)
		goto err_mux;

	return 0;

err_mux:
	mux_control_deselect(priv->lane);
	return ret;
}

static int meson_a9_hsgmii_exit(struct phy *phy)
{
	struct meson_a9_hsgmii *priv = phy_get_drvdata(phy);
	int ret;

	ret = meson_a9_hsgmii_restart(priv);
	mux_control_deselect(priv->lane);

	return ret;
}

static int meson_a9_hsgmii_power_on(struct phy *phy)
{
	struct meson_a9_hsgmii *priv = phy_get_drvdata(phy);

	meson_a9_hsgmii_write(priv, meson_a9_hsgmii_on,
			      ARRAY_SIZE(meson_a9_hsgmii_on));
	meson_a9_hsgmii_update(priv, HSG_BYPASS_PLL_CTRL,
			       HSG_BYPASS_PLL_CTRL_MANUAL, 0);
	meson_a9_hsgmii_update(priv, HSG_INIT_CTRL, HSG_INIT_CTRL_PHY_SYNC, 0);
	meson_a9_hsgmii_calibrate(priv);

	return 0;
}

static int meson_a9_hsgmii_power_off(struct phy *phy)
{
	struct meson_a9_hsgmii *priv = phy_get_drvdata(phy);

	meson_a9_hsgmii_update(priv, HSG_BYPASS_PLL_CTRL,
			       HSG_BYPASS_PLL_CTRL_MANUAL,
			       HSG_BYPASS_PLL_CTRL_MANUAL);
	meson_a9_hsgmii_write(priv, meson_a9_hsgmii_off,
			      ARRAY_SIZE(meson_a9_hsgmii_off));

	return 0;
}

static int meson_a9_hsgmii_set_mode(struct phy *phy, enum phy_mode mode,
				    int submode)
{
	struct meson_a9_hsgmii *priv = phy_get_drvdata(phy);

	if (mode != PHY_MODE_ETHERNET)
		return -EINVAL;

	if (submode != PHY_INTERFACE_MODE_SGMII &&
	    submode != PHY_INTERFACE_MODE_2500BASEX)
		return -EINVAL;

	priv->interface = submode;

	return 0;
}

/* The caller has set the speed in the MAC, and the link partner is sending. */
static int meson_a9_hsgmii_set_speed(struct phy *phy, int speed)
{
	struct meson_a9_hsgmii *priv = phy_get_drvdata(phy);
	u32 val;
	int ret;

	switch (speed) {
	case SPEED_10:
	case SPEED_100:
	case SPEED_1000:
		if (priv->interface != PHY_INTERFACE_MODE_SGMII)
			return -EINVAL;
		break;
	case SPEED_2500:
		if (priv->interface != PHY_INTERFACE_MODE_2500BASEX)
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	ret = meson_a9_hsgmii_restart(priv);
	if (ret)
		return ret;

	ret = readl_poll_timeout(priv->base + HSG_PLL_INIT_DEBUG, val,
				 val & HSG_PLL_INIT_DEBUG_PLL1_LOCK,
				 HSG_LOCK_POLL_US, HSG_LOCK_TIMEOUT_US);
	if (ret) {
		dev_err(priv->dev, "PLL not locked, status %#010x\n", val);
		return ret;
	}

	ret = readl_poll_timeout(priv->base + HSG_RX_CTRL_DEBUG, val,
				 (val & HSG_RX_CTRL_DEBUG_UP) == HSG_RX_CTRL_DEBUG_UP,
				 HSG_LOCK_POLL_US, HSG_LOCK_TIMEOUT_US);
	if (ret)
		dev_err(priv->dev, "receiver not in sync, status %#010x\n", val);

	return ret;
}

static const struct phy_ops meson_a9_hsgmii_ops = {
	.init		= meson_a9_hsgmii_init,
	.exit		= meson_a9_hsgmii_exit,
	.power_on	= meson_a9_hsgmii_power_on,
	.power_off	= meson_a9_hsgmii_power_off,
	.set_mode	= meson_a9_hsgmii_set_mode,
	.set_speed	= meson_a9_hsgmii_set_speed,
	.owner		= THIS_MODULE,
};

static int meson_a9_hsgmii_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct meson_a9_hsgmii *priv;
	struct resource *res;
	struct clk *clk;
	struct phy *phy;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->interface = PHY_INTERFACE_MODE_SGMII;

	priv->base = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	/* Several PHYs read this word, so it is mapped but not claimed. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "trim");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no trim region\n");
	priv->trim = devm_ioremap(dev, res->start, resource_size(res));
	if (!priv->trim)
		return -ENOMEM;

	/* The vendor driver warns that this clock must not be turned off. */
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no clock\n");

	priv->rst_phy = devm_reset_control_get_exclusive(dev, "phy");
	if (IS_ERR(priv->rst_phy))
		return dev_err_probe(dev, PTR_ERR(priv->rst_phy), "no phy reset\n");

	priv->rst_apb = devm_reset_control_get_exclusive(dev, "apb");
	if (IS_ERR(priv->rst_apb))
		return dev_err_probe(dev, PTR_ERR(priv->rst_apb), "no apb reset\n");

	priv->lane = devm_mux_control_get(dev, NULL);
	if (IS_ERR(priv->lane))
		return dev_err_probe(dev, PTR_ERR(priv->lane), "no lane switch\n");

	phy = devm_phy_create(dev, NULL, &meson_a9_hsgmii_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "no PHY\n");

	phy_set_drvdata(phy, priv);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id meson_a9_hsgmii_of_match[] = {
	{ .compatible = "amlogic,a9-hsgmii-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, meson_a9_hsgmii_of_match);

static struct platform_driver meson_a9_hsgmii_driver = {
	.probe = meson_a9_hsgmii_probe,
	.driver = {
		.name = "phy-meson-a9-hsgmii",
		.of_match_table = meson_a9_hsgmii_of_match,
	},
};
module_platform_driver(meson_a9_hsgmii_driver);

MODULE_DESCRIPTION("Amlogic A9 HSGMII SerDes PHY driver");
MODULE_LICENSE("Dual MIT/GPL");
