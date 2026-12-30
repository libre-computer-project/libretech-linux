// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic A9 USB 3.0 PHY
 *
 * The power-up order and the receiver and transmitter setup follow the
 * vendor driver, which is
 * Copyright (c) 2019 Amlogic, Inc. All rights reserved.
 *
 * The lanes of port B are shared with a PCIe PHY and an Ethernet PHY. If
 * another PHY has them, or if this one does not start, the controller gets a
 * substitute PIPE clock and the port goes on working at USB 2.0 speed.
 *
 * Port A is a Type-C socket, and its lanes are shared with DisplayPort. There
 * the PHY runs only while a plug is in, because the lane switch must know which
 * way round it is. Without one the controller gets the substitute clock.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/mux/consumer.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/unaligned.h>
#include <linux/usb/typec_mux.h>

/* "cfg" region */
#define CFG_R4				0x00
#define  CFG_R4_PIPE_CLK_MUX		BIT(2)
#define  CFG_R4_BYPASS_PIPE3		BIT(3)

/* "ctrl" region */
#define RX_MISC				0x00
#define  RX_MISC_SQ_VH			GENMASK(11, 9)
#define RX_AFE				0x04
#define  RX_AFE_RTERM_TRIM		GENMASK(7, 4)
#define RX_DFE				0x08
#define  RX_DFE_TAP_EN			GENMASK(13, 9)
#define RX_CDR				0x10
#define  RX_CDR_PH_DIV			GENMASK(2, 0)
#define  RX_CDR_FR_DIV			GENMASK(5, 4)
#define  RX_CDR_PI_DIV			GENMASK(11, 10)
#define RX_EQ				0x14
#define  RX_EQ_DFE_EN			BIT(16)
/* RX_CFG8 makes the values in RX_CFG9 and RX_CFG10 count. */
#define RX_CFG8				0x20
#define  RX_CFG8_EQ_BYP_VAL		BIT(9)
#define  RX_CFG8_SQH_EN			BIT(24)
#define RX_CFG9				0x24
#define  RX_CFG9_EQ_BYP_VAL		GENMASK(18, 14)
#define RX_CFG10			0x28
#define  RX_CFG10_SQH_EN		BIT(9)
#define PLL1_R0				0x38
#define  PLL1_R0_BIAS_EN		BIT(2)
#define  PLL1_R0_CLK_SEL		BIT(3)
#define  PLL1_R0_LOCK_EN		BIT(27)
#define PLL1_R2				0x40
#define  PLL1_R2_RSTN			BIT(13)
#define  PLL1_R2_LOCK_RSTN		BIT(14)
#define  PLL1_R2_SDM_EN			BIT(15)
#define  PLL1_R2_SS_MODE		GENMASK(20, 19)
#define  PLL1_R2_SSC_DEP_SEL		GENMASK(24, 21)
#define  PLL1_R2_SSC_STR_M		GENMASK(28, 25)
#define  PLL1_R2_SSC_EN			BIT(29)
/* TX_CFG0 makes the values in TX_CFG1 count. */
#define TX_CFG0				0xbc
#define  TX_CFG0_BOOST_CTRL		BIT(0)
#define  TX_CFG0_PDIO_MAIN		BIT(14)
#define  TX_CFG0_PUIO_MAIN		BIT(17)
#define TX_CFG1				0xc0
#define  TX_CFG1_BOOST_CTRL		GENMASK(4, 0)
#define  TX_CFG1_PUIO_MAIN		GENMASK(25, 23)
#define  TX_CFG1_PDIO_MAIN		GENMASK(28, 26)
/* Transmitter settings per link state */
#define TX_U0_CFG0			0xc8
#define TX_U1_CFG0			0xd0
#define TX_U2_CFG0			0xd8
#define TX_U3_CFG0			0xe0
#define TX_U3_CFG1			0xe4
#define TX_LFPS_CFG0			0xe8
#define TX_IDLE_CFG0			0xf8
#define  TX_STATE_CFG0_BOOST_EN		BIT(0)
#define  TX_STATE_CFG0_LOW_AMP_EN	BIT(29)
#define  TX_STATE_CFG1_SEL_DC_MODE	BIT(3)
#define TXDETRX_TIMER			0x104
#define  TXDETRX_TIMER_1ST		GENMASK(15, 0)
#define PMA_STATUS			0x154
#define  PMA_STATUS_PLL1_LOCKED		BIT(24)

/* "trim" region, one fused word */
#define TRIM_TX_PDIO			GENMASK(2, 0)
#define TRIM_TX_PUIO			GENMASK(5, 3)
#define TRIM_TX_TERM_VALID		BIT(6)
#define TRIM_TX_BOOST			GENMASK(11, 7)
#define TRIM_TX_BOOST_VALID		BIT(12)
#define TRIM_RX_TERM			GENMASK(16, 13)
#define TRIM_RX_TERM_VALID		BIT(17)

/* State of the lane switch that connects the lanes to this PHY */
#define LANES_USB3			2
/* The same for a Type-C port, for each way round of the plug */
#define LANES_TYPEC_USB3		0xa0
#define LANES_TYPEC_USB3_FLIPPED	0xd0

/* Version 2 of the chip id: a version word, then major, minor, ... */
#define CHIP_ID_VERSION			2
#define CHIP_ID_SIZE			20
#define CHIP_ID_MINOR			5
#define CHIP_REV_A			0xa

struct meson_a9_usb3_phy {
	struct device *dev;
	void __iomem *cfg;
	void __iomem *ctrl;
	void __iomem *trim;
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst_phy;
	struct reset_control *rst_apb;
	struct mux_control *lanes;
	bool dfe_off;
	/* Type-C port only */
	bool typec;
	struct typec_switch_dev *sw;
	/* Protects the fields below and the PHY's state */
	struct mutex lock;
	enum typec_orientation orientation;
	bool initialized;
	bool running;
	bool substitute_clk;
};

static void meson_a9_usb3_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/* Feed the controller's PIPE side from the 250 MHz clock, not from the PHY. */
static void meson_a9_usb3_substitute_clk(struct meson_a9_usb3_phy *priv, bool on)
{
	u32 mask = CFG_R4_BYPASS_PIPE3 | CFG_R4_PIPE_CLK_MUX;

	/* The vendor saw the PLL fail to start after repeated writes. */
	if (on == priv->substitute_clk)
		return;

	meson_a9_usb3_update(priv->cfg + CFG_R4, mask, on ? mask : 0);
	priv->substitute_clk = on;
}

static void meson_a9_usb3_ssc_enable(struct meson_a9_usb3_phy *priv)
{
	void __iomem *r0 = priv->ctrl + PLL1_R0;
	void __iomem *r2 = priv->ctrl + PLL1_R2;

	meson_a9_usb3_update(r0, 0, PLL1_R0_BIAS_EN);
	meson_a9_usb3_update(r0, 0, PLL1_R0_LOCK_EN);
	meson_a9_usb3_update(r0, 0, PLL1_R0_CLK_SEL);

	meson_a9_usb3_update(r2, 0, PLL1_R2_RSTN);
	meson_a9_usb3_update(r2, 0, PLL1_R2_LOCK_RSTN);
	meson_a9_usb3_update(r2, 0, PLL1_R2_SDM_EN);
	/* Spread downwards only, by 4500 ppm */
	meson_a9_usb3_update(r2, PLL1_R2_SS_MODE,
			     FIELD_PREP(PLL1_R2_SS_MODE, 2));
	meson_a9_usb3_update(r2, PLL1_R2_SSC_DEP_SEL,
			     FIELD_PREP(PLL1_R2_SSC_DEP_SEL, 9));
	meson_a9_usb3_update(r2, PLL1_R2_SSC_STR_M,
			     FIELD_PREP(PLL1_R2_SSC_STR_M, 1));
	meson_a9_usb3_update(r2, 0, PLL1_R2_SSC_EN);
}

static void meson_a9_usb3_apply_trim(struct meson_a9_usb3_phy *priv)
{
	static const u16 boost_regs[] = {
		TX_U0_CFG0, TX_U1_CFG0, TX_U2_CFG0, TX_U3_CFG0, TX_LFPS_CFG0,
		TX_IDLE_CFG0,
	};
	void __iomem *ctrl = priv->ctrl;
	u32 fuse = readl(priv->trim);
	unsigned int i;

	if (fuse & TRIM_TX_TERM_VALID) {
		meson_a9_usb3_update(ctrl + TX_CFG0, 0, TX_CFG0_PDIO_MAIN);
		meson_a9_usb3_update(ctrl + TX_CFG1, TX_CFG1_PDIO_MAIN,
				     FIELD_PREP(TX_CFG1_PDIO_MAIN,
						FIELD_GET(TRIM_TX_PDIO, fuse)));
		meson_a9_usb3_update(ctrl + TX_CFG0, 0, TX_CFG0_PUIO_MAIN);
		meson_a9_usb3_update(ctrl + TX_CFG1, TX_CFG1_PUIO_MAIN,
				     FIELD_PREP(TX_CFG1_PUIO_MAIN,
						FIELD_GET(TRIM_TX_PUIO, fuse)));
	}

	if (fuse & TRIM_TX_BOOST_VALID) {
		/*
		 * The boost must stay off during receiver detection, so set it
		 * for each of the other states, not for all through TX_CFG0.
		 */
		for (i = 0; i < ARRAY_SIZE(boost_regs); i++)
			meson_a9_usb3_update(ctrl + boost_regs[i], 0,
					     TX_STATE_CFG0_BOOST_EN);
		meson_a9_usb3_update(ctrl + TX_CFG0, 0, TX_CFG0_BOOST_CTRL);
		meson_a9_usb3_update(ctrl + TX_CFG1, TX_CFG1_BOOST_CTRL,
				     FIELD_PREP(TX_CFG1_BOOST_CTRL,
						FIELD_GET(TRIM_TX_BOOST, fuse)));
	}

	if (fuse & TRIM_RX_TERM_VALID)
		meson_a9_usb3_update(ctrl + RX_AFE, RX_AFE_RTERM_TRIM,
				     FIELD_PREP(RX_AFE_RTERM_TRIM,
						FIELD_GET(TRIM_RX_TERM, fuse)));
}

static void meson_a9_usb3_calibrate(struct meson_a9_usb3_phy *priv)
{
	void __iomem *ctrl = priv->ctrl;

	/* A lower squelch threshold, for long channels; then restart squelch */
	meson_a9_usb3_update(ctrl + RX_MISC, RX_MISC_SQ_VH,
			     FIELD_PREP(RX_MISC_SQ_VH, 1));
	meson_a9_usb3_update(ctrl + RX_CFG8, 0, RX_CFG8_SQH_EN);
	meson_a9_usb3_update(ctrl + RX_CFG10, RX_CFG10_SQH_EN, 0);
	usleep_range(300, 500);
	meson_a9_usb3_update(ctrl + RX_CFG10, 0, RX_CFG10_SQH_EN);

	meson_a9_usb3_update(ctrl + RX_DFE, RX_DFE_TAP_EN,
			     FIELD_PREP(RX_DFE_TAP_EN, 1));
	meson_a9_usb3_update(ctrl + RX_CDR, RX_CDR_PH_DIV,
			     FIELD_PREP(RX_CDR_PH_DIV, 4));
	meson_a9_usb3_update(ctrl + RX_CDR, RX_CDR_FR_DIV,
			     FIELD_PREP(RX_CDR_FR_DIV, 2));
	meson_a9_usb3_update(ctrl + RX_CDR, RX_CDR_PI_DIV,
			     FIELD_PREP(RX_CDR_PI_DIV, 1));
	meson_a9_usb3_update(ctrl + RX_EQ, RX_EQ_DFE_EN,
			     priv->dfe_off ? 0 : RX_EQ_DFE_EN);

	/* Equalizer training starts from 0 */
	meson_a9_usb3_update(ctrl + RX_CFG8, 0, RX_CFG8_EQ_BYP_VAL);
	meson_a9_usb3_update(ctrl + RX_CFG9, RX_CFG9_EQ_BYP_VAL, 0);

	meson_a9_usb3_update(ctrl + TX_U3_CFG1, 0, TX_STATE_CFG1_SEL_DC_MODE);
	meson_a9_usb3_update(ctrl + TX_U3_CFG0, 0, TX_STATE_CFG0_LOW_AMP_EN);
	/* 5 us */
	meson_a9_usb3_update(ctrl + TXDETRX_TIMER, TXDETRX_TIMER_1ST,
			     FIELD_PREP(TXDETRX_TIMER_1ST, 0x78));
}

static unsigned int meson_a9_usb3_lanes(struct meson_a9_usb3_phy *priv)
{
	if (!priv->typec)
		return LANES_USB3;

	return priv->orientation == TYPEC_ORIENTATION_REVERSE ?
	       LANES_TYPEC_USB3_FLIPPED : LANES_TYPEC_USB3;
}

static int meson_a9_usb3_start(struct meson_a9_usb3_phy *priv)
{
	u32 val;
	int ret;

	ret = reset_control_deassert(priv->rst_phy);
	if (ret)
		goto err_reset;
	ret = reset_control_deassert(priv->rst_apb);
	if (ret)
		goto err_reset;

	/*
	 * The PHY may miss settings made before it has the lanes. Do not wait
	 * for them: another PHY keeps them for as long as it is in use.
	 */
	ret = mux_control_try_select(priv->lanes, meson_a9_usb3_lanes(priv));
	if (ret) {
		dev_warn(priv->dev, "lane switch: %s\n",
			 ret == -EBUSY ? "in use by another PHY" : "failed");
		goto err_reset;
	}

	/* The second pulse also makes the hardware start the PLL. */
	ret = reset_control_reset(priv->rst_apb);
	if (ret)
		goto err_mux;
	ret = reset_control_reset(priv->rst_phy);
	if (ret)
		goto err_mux;

	usleep_range(100, 200);
	ret = readl_poll_timeout(priv->ctrl + PMA_STATUS, val,
				 val & PMA_STATUS_PLL1_LOCKED, 100, 4000);
	if (ret) {
		dev_warn(priv->dev, "PLL not locked, status %#010x\n", val);
		goto err_mux;
	}

	meson_a9_usb3_ssc_enable(priv);
	meson_a9_usb3_apply_trim(priv);
	meson_a9_usb3_calibrate(priv);

	return 0;

err_mux:
	mux_control_deselect(priv->lanes);
err_reset:
	reset_control_assert(priv->rst_phy);
	reset_control_assert(priv->rst_apb);
	return ret;
}

static void meson_a9_usb3_stop(struct meson_a9_usb3_phy *priv)
{
	reset_control_assert(priv->rst_phy);
	reset_control_assert(priv->rst_apb);
	mux_control_deselect(priv->lanes);
	priv->running = false;
}

/*
 * An error does not go to the caller: it would stop the controller, and the
 * USB 2.0 side of the port with it.
 */
static void meson_a9_usb3_try_start(struct meson_a9_usb3_phy *priv)
{
	int ret;

	ret = meson_a9_usb3_start(priv);
	priv->running = !ret;
	if (ret)
		dev_warn(priv->dev, "not started (%d), USB 2.0 only\n", ret);

	meson_a9_usb3_substitute_clk(priv, !priv->running);
}

static int meson_a9_usb3_init(struct phy *phy)
{
	struct meson_a9_usb3_phy *priv = phy_get_drvdata(phy);
	int ret;

	ret = clk_bulk_prepare_enable(priv->num_clks, priv->clks);
	if (ret)
		return ret;

	guard(mutex)(&priv->lock);

	priv->initialized = true;
	if (priv->typec)
		meson_a9_usb3_substitute_clk(priv, true);
	if (!priv->typec || priv->orientation != TYPEC_ORIENTATION_NONE)
		meson_a9_usb3_try_start(priv);

	return 0;
}

static int meson_a9_usb3_exit(struct phy *phy)
{
	struct meson_a9_usb3_phy *priv = phy_get_drvdata(phy);

	scoped_guard(mutex, &priv->lock) {
		if (priv->running)
			meson_a9_usb3_stop(priv);
		else
			meson_a9_usb3_substitute_clk(priv, false);
		priv->initialized = false;
	}

	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);

	return 0;
}

/* Tells the controller whether a Type-C port has its SuperSpeed lanes now. */
static int meson_a9_usb3_validate(struct phy *phy, enum phy_mode mode,
				  int submode, union phy_configure_opts *opts)
{
	struct meson_a9_usb3_phy *priv = phy_get_drvdata(phy);

	if (!priv->typec)
		return -EOPNOTSUPP;

	guard(mutex)(&priv->lock);

	return priv->running ? 0 : -ENOLINK;
}

static const struct phy_ops meson_a9_usb3_ops = {
	.init		= meson_a9_usb3_init,
	.exit		= meson_a9_usb3_exit,
	.validate	= meson_a9_usb3_validate,
	.owner		= THIS_MODULE,
};

static int meson_a9_usb3_set_orientation(struct typec_switch_dev *sw,
					 enum typec_orientation orientation)
{
	struct meson_a9_usb3_phy *priv = typec_switch_get_drvdata(sw);

	guard(mutex)(&priv->lock);

	if (orientation == priv->orientation)
		return 0;
	priv->orientation = orientation;

	if (!priv->initialized)
		return 0;

	/* The controller must have a clock before the PHY's own one stops. */
	meson_a9_usb3_substitute_clk(priv, true);
	if (priv->running)
		meson_a9_usb3_stop(priv);
	if (orientation != TYPEC_ORIENTATION_NONE)
		meson_a9_usb3_try_start(priv);

	return 0;
}

static void meson_a9_usb3_unregister_switch(void *data)
{
	struct meson_a9_usb3_phy *priv = data;

	typec_switch_unregister(priv->sw);
}

static int meson_a9_usb3_register_switch(struct meson_a9_usb3_phy *priv)
{
	struct typec_switch_desc desc = {
		.fwnode = dev_fwnode(priv->dev),
		.set = meson_a9_usb3_set_orientation,
		.drvdata = priv,
	};

	priv->sw = typec_switch_register(priv->dev, &desc);
	if (IS_ERR(priv->sw))
		return dev_err_probe(priv->dev, PTR_ERR(priv->sw),
				     "no Type-C switch\n");

	return devm_add_action_or_reset(priv->dev,
					meson_a9_usb3_unregister_switch, priv);
}

/* The vendor turns the decision feedback equalizer off on revision A only. */
static int meson_a9_usb3_read_revision(struct meson_a9_usb3_phy *priv)
{
	struct meson_sm_firmware *fw;
	struct device_node *np;
	u8 id[CHIP_ID_SIZE];
	int ret;

	np = of_parse_phandle(priv->dev->of_node, "amlogic,secure-monitor", 0);
	if (!np)
		return dev_err_probe(priv->dev, -EINVAL, "no secure monitor\n");
	fw = meson_sm_get(np);
	of_node_put(np);
	if (!fw)
		return -EPROBE_DEFER;

	ret = meson_sm_call_read(fw, id, sizeof(id), SM_GET_CHIP_ID,
				 CHIP_ID_VERSION, 0, 0, 0, 0);
	if (ret < 0 || get_unaligned_le32(id) != CHIP_ID_VERSION) {
		dev_warn(priv->dev, "unknown chip revision, assuming B or later\n");
		return 0;
	}

	priv->dfe_off = id[CHIP_ID_MINOR] == CHIP_REV_A;

	return 0;
}

/* For registers that another device claims, or that several devices read */
static void __iomem *meson_a9_usb3_map_shared(struct platform_device *pdev,
					      const char *name)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return NULL;

	return devm_ioremap(&pdev->dev, res->start, resource_size(res));
}

static int meson_a9_usb3_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct meson_a9_usb3_phy *priv;
	struct phy_provider *provider;
	struct phy *phy;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->typec = device_property_read_bool(dev, "orientation-switch");

	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	priv->ctrl = devm_platform_ioremap_resource_byname(pdev, "ctrl");
	if (IS_ERR(priv->ctrl))
		return PTR_ERR(priv->ctrl);

	/* Part of the USB 2.0 PHY's "ctrl" region */
	priv->cfg = meson_a9_usb3_map_shared(pdev, "cfg");
	if (!priv->cfg)
		return dev_err_probe(dev, -ENOMEM, "no cfg region\n");

	priv->trim = meson_a9_usb3_map_shared(pdev, "trim");
	if (!priv->trim)
		return dev_err_probe(dev, -ENOMEM, "no trim region\n");

	priv->num_clks = devm_clk_bulk_get_all(dev, &priv->clks);
	if (priv->num_clks < 0)
		return dev_err_probe(dev, priv->num_clks, "no clocks\n");

	priv->rst_phy = devm_reset_control_get_exclusive(dev, "phy");
	if (IS_ERR(priv->rst_phy))
		return dev_err_probe(dev, PTR_ERR(priv->rst_phy), "no phy reset\n");

	priv->rst_apb = devm_reset_control_get_exclusive(dev, "apb");
	if (IS_ERR(priv->rst_apb))
		return dev_err_probe(dev, PTR_ERR(priv->rst_apb), "no apb reset\n");

	priv->lanes = devm_mux_control_get(dev, NULL);
	if (IS_ERR(priv->lanes))
		return dev_err_probe(dev, PTR_ERR(priv->lanes), "no lane switch\n");

	ret = meson_a9_usb3_read_revision(priv);
	if (ret)
		return ret;

	/* The bootloader may have left the PHY on. */
	ret = reset_control_assert(priv->rst_phy);
	if (ret)
		return ret;
	ret = reset_control_assert(priv->rst_apb);
	if (ret)
		return ret;

	phy = devm_phy_create(dev, NULL, &meson_a9_usb3_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "no PHY\n");

	phy_set_drvdata(phy, priv);
	if (priv->typec) {
		ret = meson_a9_usb3_register_switch(priv);
		if (ret)
			return ret;
	}

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id meson_a9_usb3_of_match[] = {
	{ .compatible = "amlogic,a9-usb3-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, meson_a9_usb3_of_match);

static struct platform_driver meson_a9_usb3_driver = {
	.probe = meson_a9_usb3_probe,
	.driver = {
		.name = "phy-meson-a9-usb3",
		.of_match_table = meson_a9_usb3_of_match,
	},
};
module_platform_driver(meson_a9_usb3_driver);

MODULE_DESCRIPTION("Amlogic A9 USB 3.0 PHY driver");
MODULE_LICENSE("GPL");
