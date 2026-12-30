// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic A9 PCI Express PHYs
 *
 * Two blocks with nearly the same registers: a Gen3 PHY with two lanes, and a
 * Gen2 PHY with one lane whose pins are shared with USB 3.0 and HSGMII.
 *
 * Register use, values and order follow the vendor driver,
 * Copyright (c) 2019 Amlogic, Inc. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#define LANE_STRIDE			0x1000

#define LINK_EN				0x000
#define  LINK_EN_2X1			BIT(0)
#define TX_CTRL_GEN2			0x03c	/* Gen2 PHY */
#define  TX_CTRL_GEN2_PDIO		GENMASK(10, 8)
#define  TX_CTRL_GEN2_PUIO		GENMASK(14, 12)
#define  TX_CTRL_GEN2_BOOST		GENMASK(20, 16)
#define TX_CTRL				0x044	/* Gen3 PHY */
#define  TX_CTRL_BOOST			GENMASK(24, 20)
#define  TX_CTRL_CALIB			GENMASK(31, 28)
#define RX_DR0				0x050
#define  RX_DR0_EQ_BYP_VAL		GENMASK(9, 5)
#define RX_DR1				0x054
#define  RX_DR1_SQH_EN			BIT(5)
#define RX_CTRL0			0x05c
#define  RX_CTRL0_SQH_EN_BYPASS		BIT(20)
#define MISC_LPBK			0x064
#define AFE_GEN1			0x07c
#define AFE_GEN2			0x080
#define AFE_GEN3			0x084
#define  AFE_RX_TRIM			GENMASK(7, 4)
#define DFE_GEN1			0x090
#define DFE_GEN2			0x094
#define PLL_STATE			0x17c
#define  PLL_STATE_PLL1_LOCK		BIT(24)
#define  PLL_STATE_DONE			BIT(25)
#define PCIE_REG0			0x1b8
#define  PCIE_REG0_FAST_SIM		BIT(21)

/* "trim" region, one fused word */
#define TRIM_GEN2_PDIO			GENMASK(2, 0)
#define TRIM_GEN2_PUIO			GENMASK(5, 3)
#define TRIM_GEN2_IO_VALID		BIT(6)
#define TRIM_BOOST			GENMASK(11, 7)
#define TRIM_BOOST_VALID		BIT(12)
#define TRIM_GEN2_RX			GENMASK(16, 13)
#define TRIM_GEN2_RX_VALID		BIT(17)
#define TRIM_GEN3_TX			GENMASK(21, 18)
#define TRIM_GEN3_TX_VALID		BIT(22)
#define TRIM_GEN3_RX			GENMASK(26, 23)
#define TRIM_GEN3_RX_VALID		BIT(27)

#define MAX_LANES			2

struct a9_pcie_phy_write {
	u16 reg;
	u32 val;
};

struct a9_pcie_phy_pll {
	const struct a9_pcie_phy_write *writes;
	unsigned int num_writes;
	u16 state_reg;
	/* These bits together mean that the PLL already runs. */
	u32 running;
};

struct a9_pcie_phy_data {
	const struct a9_pcie_phy_pll *plls;
	unsigned int num_plls;
	unsigned int num_lanes;
	bool gen2;
};

struct a9_pcie_phy;

struct a9_pcie_phy_lane {
	struct a9_pcie_phy *priv;
	struct phy *phy;
	struct reset_control *rst_phy;
	struct reset_control *rst_pipe;
	unsigned int index;
	/* Lanes of the link, set by phy_init() */
	unsigned int width;
};

struct a9_pcie_phy {
	struct device *dev;
	const struct a9_pcie_phy_data *data;
	void __iomem *base;
	void __iomem *trim;
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst_apb;
	/* Protects what the lanes share: "users", the "apb" reset, the PLLs. */
	struct mutex lock;
	unsigned int users;
	struct a9_pcie_phy_lane lanes[MAX_LANES];
};

/* Gen3 PHY. One PLL in the registers of each lane; every link needs both. */
static const struct a9_pcie_phy_write a9_pcie3_pll0_writes[] = {
	{ 0x0018, 0x01f455ed },
	{ 0x001c, 0x0909e7e5 },
	{ 0x0018, 0x0df455ed },
	{ 0x0020, 0xa03b9788 },
	{ 0x000c, 0x40000071 },
	{ 0x000c, 0x4000007d },
};

static const struct a9_pcie_phy_write a9_pcie3_pll1_writes[] = {
	{ 0x1020, 0xa03b9788 },
	{ 0x100c, 0x40000071 },
	{ 0x100c, 0x4000007d },
};

static const struct a9_pcie_phy_pll a9_pcie3_plls[] = {
	{
		.writes = a9_pcie3_pll0_writes,
		.num_writes = ARRAY_SIZE(a9_pcie3_pll0_writes),
		.state_reg = PLL_STATE,
		.running = PLL_STATE_DONE,
	}, {
		.writes = a9_pcie3_pll1_writes,
		.num_writes = ARRAY_SIZE(a9_pcie3_pll1_writes),
		.state_reg = LANE_STRIDE + PLL_STATE,
		.running = PLL_STATE_DONE | PLL_STATE_PLL1_LOCK,
	},
};

static const struct a9_pcie_phy_write a9_pcie2_pll_writes[] = {
	{ 0x0014, 0x01f455ed },
	{ 0x0018, 0x0909e7e5 },
	{ 0x0014, 0x0df455ed },
	{ 0x0028, 0xa03b9788 },
	{ 0x001c, 0x40000071 },
	{ 0x001c, 0x4000007d },
};

static const struct a9_pcie_phy_pll a9_pcie2_plls[] = {
	{
		.writes = a9_pcie2_pll_writes,
		.num_writes = ARRAY_SIZE(a9_pcie2_pll_writes),
		.state_reg = PLL_STATE,
		.running = PLL_STATE_DONE,
	},
};

static void a9_pcie_phy_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static int a9_pcie_phy_apb_reset(struct a9_pcie_phy *priv)
{
	int ret;

	ret = reset_control_assert(priv->rst_apb);
	if (ret)
		return ret;
	usleep_range(100, 200);

	ret = reset_control_deassert(priv->rst_apb);
	if (ret)
		return ret;
	usleep_range(100, 200);

	return 0;
}

/*
 * The other lanes of a wide link have no PHY user of their own. The vendor
 * driver leaves their resets as the bootloader set them.
 */
static int a9_pcie_phy_assert_others(struct a9_pcie_phy_lane *lane)
{
	unsigned int i;
	int ret, err = 0;

	for (i = 1; i < lane->width; i++) {
		ret = reset_control_assert(lane[i].rst_pipe);
		err = err ?: ret;
		ret = reset_control_assert(lane[i].rst_phy);
		err = err ?: ret;
	}

	return err;
}

static int a9_pcie_phy_deassert_others(struct a9_pcie_phy_lane *lane)
{
	unsigned int i;
	int ret;

	for (i = 1; i < lane->width; i++) {
		ret = reset_control_deassert(lane[i].rst_phy);
		if (ret)
			return ret;
		usleep_range(10, 20);
		ret = reset_control_deassert(lane[i].rst_pipe);
		if (ret)
			return ret;
		usleep_range(10, 20);
	}

	return 0;
}

static int a9_pcie_phy_init(struct phy *phy)
{
	struct a9_pcie_phy_lane *lane = phy_get_drvdata(phy);
	struct a9_pcie_phy *priv = lane->priv;
	int ret;

	lane->width = max(phy_get_bus_width(phy), 1);
	if (lane->index + lane->width > priv->data->num_lanes) {
		dev_err(priv->dev, "no x%u link from lane %u\n", lane->width,
			lane->index);
		return -EINVAL;
	}

	ret = clk_bulk_prepare_enable(priv->num_clks, priv->clks);
	if (ret)
		return ret;

	/* This reset clears both lanes, so only the first user may pulse it. */
	mutex_lock(&priv->lock);
	ret = priv->users ? 0 : a9_pcie_phy_apb_reset(priv);
	if (!ret)
		priv->users++;
	mutex_unlock(&priv->lock);
	if (ret)
		goto err_clk;

	ret = reset_control_assert(lane->rst_phy);
	if (ret)
		goto err_user;
	ret = reset_control_assert(lane->rst_pipe);
	if (ret)
		goto err_user;

	ret = reset_control_deassert(lane->rst_phy);
	if (ret)
		goto err_user;
	usleep_range(10, 20);
	ret = reset_control_deassert(lane->rst_pipe);
	if (ret)
		goto err_user;
	usleep_range(10, 20);

	ret = a9_pcie_phy_deassert_others(lane);
	if (ret)
		goto err_others;

	return 0;

err_others:
	a9_pcie_phy_assert_others(lane);
err_user:
	mutex_lock(&priv->lock);
	priv->users--;
	mutex_unlock(&priv->lock);
err_clk:
	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);
	return ret;
}

static int a9_pcie_phy_exit(struct phy *phy)
{
	struct a9_pcie_phy_lane *lane = phy_get_drvdata(phy);
	struct a9_pcie_phy *priv = lane->priv;
	int ret;

	ret = a9_pcie_phy_assert_others(lane);

	/* No reset here: the other lane may still use this lane's PLL. */
	mutex_lock(&priv->lock);
	priv->users--;
	mutex_unlock(&priv->lock);

	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);

	return ret;
}

static void a9_pcie_phy_setup_rx(void __iomem *base)
{
	a9_pcie_phy_update(base + RX_DR0, RX_DR0_EQ_BYP_VAL, 0);
	writel(0x7200, base + MISC_LPBK);

	/* Turn the squelch detector on by hand, then release the override. */
	a9_pcie_phy_update(base + RX_CTRL0, 0, RX_CTRL0_SQH_EN_BYPASS);
	a9_pcie_phy_update(base + RX_DR1, 0, RX_DR1_SQH_EN);
	a9_pcie_phy_update(base + RX_CTRL0, RX_CTRL0_SQH_EN_BYPASS, 0);
}

static void a9_pcie3_phy_trim(void __iomem *base, u32 fuse)
{
	u32 rx;

	if (fuse & TRIM_BOOST_VALID)
		a9_pcie_phy_update(base + TX_CTRL, TX_CTRL_BOOST,
				   FIELD_PREP(TX_CTRL_BOOST,
					      FIELD_GET(TRIM_BOOST, fuse)));

	if (fuse & TRIM_GEN3_TX_VALID)
		a9_pcie_phy_update(base + TX_CTRL, TX_CTRL_CALIB,
				   FIELD_PREP(TX_CTRL_CALIB,
					      FIELD_GET(TRIM_GEN3_TX, fuse)));

	if (fuse & TRIM_GEN3_RX_VALID) {
		rx = FIELD_PREP(AFE_RX_TRIM, FIELD_GET(TRIM_GEN3_RX, fuse));
		a9_pcie_phy_update(base + AFE_GEN1, AFE_RX_TRIM, rx);
		a9_pcie_phy_update(base + AFE_GEN2, AFE_RX_TRIM, rx);
		a9_pcie_phy_update(base + AFE_GEN3, AFE_RX_TRIM, rx);
	}
}

static void a9_pcie2_phy_trim(void __iomem *base, u32 fuse)
{
	u32 rx;

	if (fuse & TRIM_BOOST_VALID)
		a9_pcie_phy_update(base + TX_CTRL_GEN2, TX_CTRL_GEN2_BOOST,
				   FIELD_PREP(TX_CTRL_GEN2_BOOST,
					      FIELD_GET(TRIM_BOOST, fuse)));

	if (fuse & TRIM_GEN2_IO_VALID)
		a9_pcie_phy_update(base + TX_CTRL_GEN2,
				   TX_CTRL_GEN2_PUIO | TX_CTRL_GEN2_PDIO,
				   FIELD_PREP(TX_CTRL_GEN2_PUIO,
					      FIELD_GET(TRIM_GEN2_PUIO, fuse)) |
				   FIELD_PREP(TX_CTRL_GEN2_PDIO,
					      FIELD_GET(TRIM_GEN2_PDIO, fuse)));

	if (fuse & TRIM_GEN2_RX_VALID) {
		rx = FIELD_PREP(AFE_RX_TRIM, FIELD_GET(TRIM_GEN2_RX, fuse));
		a9_pcie_phy_update(base + AFE_GEN1, AFE_RX_TRIM, rx);
		a9_pcie_phy_update(base + AFE_GEN2, AFE_RX_TRIM, rx);
	}
}

static int a9_pcie_phy_start_plls(struct a9_pcie_phy *priv)
{
	const struct a9_pcie_phy_pll *pll;
	void __iomem *state;
	unsigned int i, j;
	u32 val;
	int ret;

	for (i = 0; i < priv->data->num_plls; i++) {
		pll = &priv->data->plls[i];
		state = priv->base + pll->state_reg;

		/* The other lane may have started it, and may be in use. */
		if ((readl(state) & pll->running) == pll->running)
			continue;

		for (j = 0; j < pll->num_writes; j++) {
			writel(pll->writes[j].val,
			       priv->base + pll->writes[j].reg);
			usleep_range(100, 200);
		}

		ret = readl_poll_timeout(state, val, val & PLL_STATE_DONE,
					 200, 500000);
		if (ret) {
			dev_err(priv->dev, "PLL %u not locked, state %#010x\n",
				i, val);
			return ret;
		}
	}

	return 0;
}

static int a9_pcie_phy_power_on(struct phy *phy)
{
	struct a9_pcie_phy_lane *lane = phy_get_drvdata(phy);
	struct a9_pcie_phy *priv = lane->priv;
	void __iomem *base = priv->base + lane->index * LANE_STRIDE;
	unsigned int width = lane->width;
	u32 fuse = readl(priv->trim);

	guard(mutex)(&priv->lock);

	if (width == 1) {
		/* The link mode and FAST_SIM bits of lane 0 act on both. */
		a9_pcie_phy_update(priv->base + LINK_EN, 0, LINK_EN_2X1);
		a9_pcie_phy_update(priv->base + PCIE_REG0, PCIE_REG0_FAST_SIM, 0);
		if (lane->index)
			a9_pcie_phy_update(base + LINK_EN, 0, LINK_EN_2X1);
	}

	/* The vendor driver leaves this at its default for x1 on lane 0. */
	if (!priv->data->gen2 && (width == 2 || lane->index))
		writel(0xff951071, base + AFE_GEN3);

	a9_pcie_phy_setup_rx(base);

	if (priv->data->gen2) {
		/* Equalizer (DFE) off at both speeds. */
		writel(0x54154268, base + DFE_GEN1);
		writel(0x54144268, base + DFE_GEN2);
		a9_pcie2_phy_trim(base, fuse);
	} else {
		a9_pcie3_phy_trim(base, fuse);
	}

	return a9_pcie_phy_start_plls(priv);
}

static const struct phy_ops a9_pcie_phy_ops = {
	.init		= a9_pcie_phy_init,
	.exit		= a9_pcie_phy_exit,
	.power_on	= a9_pcie_phy_power_on,
	.owner		= THIS_MODULE,
};

static struct phy *a9_pcie_phy_xlate(struct device *dev,
				     const struct of_phandle_args *args)
{
	struct a9_pcie_phy *priv = dev_get_drvdata(dev);

	if (args->args_count != 1 || args->args[0] >= priv->data->num_lanes)
		return ERR_PTR(-EINVAL);

	return priv->lanes[args->args[0]].phy;
}

static int a9_pcie_phy_probe_lane(struct a9_pcie_phy *priv, unsigned int index)
{
	static const char * const phy_names[MAX_LANES] = { "phy0", "phy1" };
	static const char * const pipe_names[MAX_LANES] = { "pipe0", "pipe1" };
	struct a9_pcie_phy_lane *lane = &priv->lanes[index];
	struct device *dev = priv->dev;

	lane->priv = priv;
	lane->index = index;

	lane->rst_phy = devm_reset_control_get_exclusive(dev, phy_names[index]);
	if (IS_ERR(lane->rst_phy))
		return dev_err_probe(dev, PTR_ERR(lane->rst_phy),
				     "no %s reset\n", phy_names[index]);

	lane->rst_pipe = devm_reset_control_get_exclusive(dev, pipe_names[index]);
	if (IS_ERR(lane->rst_pipe))
		return dev_err_probe(dev, PTR_ERR(lane->rst_pipe),
				     "no %s reset\n", pipe_names[index]);

	lane->phy = devm_phy_create(dev, NULL, &a9_pcie_phy_ops);
	if (IS_ERR(lane->phy))
		return dev_err_probe(dev, PTR_ERR(lane->phy), "no PHY\n");

	phy_set_drvdata(lane->phy, lane);

	return 0;
}

static int a9_pcie_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct a9_pcie_phy *priv;
	struct resource *res;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->data = device_get_match_data(dev);
	platform_set_drvdata(pdev, priv);

	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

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

	priv->num_clks = devm_clk_bulk_get_all(dev, &priv->clks);
	if (priv->num_clks < 0)
		return dev_err_probe(dev, priv->num_clks, "no clocks\n");

	priv->rst_apb = devm_reset_control_get_exclusive(dev, "apb");
	if (IS_ERR(priv->rst_apb))
		return dev_err_probe(dev, PTR_ERR(priv->rst_apb), "no apb reset\n");

	for (i = 0; i < priv->data->num_lanes; i++) {
		ret = a9_pcie_phy_probe_lane(priv, i);
		if (ret)
			return ret;
	}

	provider = devm_of_phy_provider_register(dev, a9_pcie_phy_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct a9_pcie_phy_data a9_pcie2_phy_data = {
	.plls = a9_pcie2_plls,
	.num_plls = ARRAY_SIZE(a9_pcie2_plls),
	.num_lanes = 1,
	.gen2 = true,
};

static const struct a9_pcie_phy_data a9_pcie3_phy_data = {
	.plls = a9_pcie3_plls,
	.num_plls = ARRAY_SIZE(a9_pcie3_plls),
	.num_lanes = 2,
};

static const struct of_device_id a9_pcie_phy_of_match[] = {
	{ .compatible = "amlogic,a9-pcie2-phy", .data = &a9_pcie2_phy_data },
	{ .compatible = "amlogic,a9-pcie3-phy", .data = &a9_pcie3_phy_data },
	{ }
};
MODULE_DEVICE_TABLE(of, a9_pcie_phy_of_match);

static struct platform_driver a9_pcie_phy_driver = {
	.probe = a9_pcie_phy_probe,
	.driver = {
		.name = "phy-meson-a9-pcie",
		.of_match_table = a9_pcie_phy_of_match,
	},
};
module_platform_driver(a9_pcie_phy_driver);

MODULE_DESCRIPTION("Amlogic A9 PCI Express PHY driver");
MODULE_LICENSE("GPL");
