// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic A9 HDMI TX PHY and PLL
 *
 * The PLL is a clock provider, because the pixel clock of the video encoder
 * and of the HDMI controller comes from it. phy_configure() sets its rate.
 * The PLL runs while the PHY is on or a consumer has prepared an output.
 *
 * TMDS up to 340 MHz with 8 bits per component is supported. The meaning of
 * the PHY analog words is not documented; they are the vendor driver's values.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

/* "pll" region */
#define PLL_CNTL0			0x00
#define  PLL_CNTL0_M			GENMASK(8, 0)
#define  PLL_CNTL0_DIV_0P5_EN		BIT(12)
#define  PLL_CNTL0_LOAD			BIT(13)
#define  PLL_CNTL0_FREE_RUN		GENMASK(17, 16)
#define  PLL_CNTL0_FREE_RUN_EN		BIT(18)
#define  PLL_CNTL0_OD00			GENMASK(22, 20)
#define  PLL_CNTL0_OD01			GENMASK(25, 23)
#define  PLL_CNTL0_BIAS_EN		BIT(28)
#define  PLL_CNTL0_LOCK_RSTN		BIT(29)
#define  PLL_CNTL0_RSTN			BIT(30)
#define  PLL_CNTL0_DONE			BIT(31)
#define PLL_CNTL1			0x04
#define  PLL_CNTL1_VALUE		0x9040137d
#define PLL_CNTL2			0x08
#define  PLL_CNTL2_VALUE		0x04000000
#define PLL_CNTL3			0x0c
#define  PLL_CNTL3_FRAC			GENMASK(16, 0)
#define  PLL_CNTL3_OUTPUT_GATE		GENMASK(18, 17)
#define  PLL_CNTL3_HDMI_CLK_SEL		BIT(19)
#define  PLL_CNTL3_SDM_EN		BIT(20)
#define  PLL_CNTL3_OD1			GENMASK(23, 22)
#define  PLL_CNTL3_OD2			GENMASK(29, 24)
#define PLL_STS				0x1c

/* "phy" region */
#define PHY_CNTL0			0x00
#define PHY_CNTL1			0x04
#define  PHY_CNTL1_SOFT_RESET		BIT(0)
#define  PHY_CNTL1_CLK_EN		BIT(1)
#define  PHY_CNTL1_FIFO_EN		BIT(2)
#define  PHY_CNTL1_FIFO_WR_EN		BIT(3)
#define  PHY_CNTL1_RUN			(PHY_CNTL1_CLK_EN | PHY_CNTL1_FIFO_EN | \
					 PHY_CNTL1_FIFO_WR_EN)
#define  PHY_CNTL1_BIT_INVERT		BIT(17)
#define  PHY_CNTL1_LANES		GENMASK(31, 16)
#define  PHY_CNTL1_LANES_VALUE		0x0390
#define PHY_CNTL3			0x0c
#define  PHY_CNTL3_TODIG		GENMASK(1, 0)
#define  PHY_CNTL3_TODIG_EN		BIT(3)
#define PHY_CNTL5			0x14
#define  PHY_CNTL5_VALUE		0x2555

#define PLL_FRAC_BITS			17
#define PLL_VCO_MIN			3000000000ULL
#define PLL_VCO_MAX			6000000000ULL
#define PLL_MAX_SHIFT			4
#define PLL_LOCK_TRIES			3

/* The PLL drives the PHY at the bit rate, ten times the TMDS clock. */
#define TMDS_BITS			10
#define TMDS_RATE_MIN			25000000UL
#define TMDS_RATE_MAX			340000000UL

enum {
	A9_HDMI_CLK_OUT2,
	A9_HDMI_CLK_PIX,
	A9_HDMI_CLK_NUM,
};

struct meson_a9_hdmi_pll_cfg {
	u32 m;
	u32 frac;
	u32 shift;
};

struct meson_a9_hdmi_phy_words {
	unsigned long min_rate;
	u32 cntl0;
	u32 cntl3;
};

struct meson_a9_hdmi_phy {
	struct device *dev;
	void __iomem *pll;
	void __iomem *phy;
	struct clk_hw pll_hw;
	struct clk *pll_clk;
	struct meson_a9_hdmi_pll_cfg cfg;
	unsigned long tmds_rate;
};

/* Highest rate first */
static const struct meson_a9_hdmi_phy_words meson_a9_hdmi_phy_words[] = {
	{ 300000001, 0x8003cada, 0x884ef24b },
	{ 150000001, 0x800380dd, 0x884ef34b },
	{ 148500000, 0x82038088, 0x884ef24b },
	{         0, 0x82038088, 0x884ef34b },
};

static void meson_a9_hdmi_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/* PLL */

static struct meson_a9_hdmi_phy *pll_hw_to_priv(struct clk_hw *hw)
{
	return container_of(hw, struct meson_a9_hdmi_phy, pll_hw);
}

/* VCO = ref / 2 * (m + frac / 2^17), output = VCO / 2^shift */
static int meson_a9_hdmi_pll_calc(unsigned long rate, unsigned long ref,
				  struct meson_a9_hdmi_pll_cfg *cfg)
{
	u64 vco = rate;
	u32 shift = 0;
	u64 n;

	if (ref < 2)
		return -EINVAL;

	while (vco < PLL_VCO_MIN && shift < PLL_MAX_SHIFT) {
		vco <<= 1;
		shift++;
	}
	if (vco < PLL_VCO_MIN || vco >= PLL_VCO_MAX)
		return -EINVAL;

	n = DIV_ROUND_CLOSEST_ULL(vco << PLL_FRAC_BITS, ref / 2);
	if (n >> PLL_FRAC_BITS > FIELD_MAX(PLL_CNTL0_M))
		return -EINVAL;

	cfg->m = n >> PLL_FRAC_BITS;
	cfg->frac = n & PLL_CNTL3_FRAC;
	cfg->shift = shift;

	return 0;
}

static unsigned long
meson_a9_hdmi_pll_rate(const struct meson_a9_hdmi_pll_cfg *cfg,
		       unsigned long ref)
{
	u64 n = ((u64)cfg->m << PLL_FRAC_BITS) | cfg->frac;

	return (n * (ref / 2)) >> (PLL_FRAC_BITS + cfg->shift);
}

/* 0 until the first phy_configure() */
static unsigned long meson_a9_hdmi_pll_recalc_rate(struct clk_hw *hw,
						   unsigned long parent_rate)
{
	return meson_a9_hdmi_pll_rate(&pll_hw_to_priv(hw)->cfg, parent_rate);
}

static int meson_a9_hdmi_pll_determine_rate(struct clk_hw *hw,
					    struct clk_rate_request *req)
{
	struct meson_a9_hdmi_pll_cfg cfg;
	int ret;

	req->rate = clamp(req->rate, TMDS_RATE_MIN * TMDS_BITS,
			  TMDS_RATE_MAX * TMDS_BITS);
	ret = meson_a9_hdmi_pll_calc(req->rate, req->best_parent_rate, &cfg);
	if (ret)
		return ret;

	req->rate = meson_a9_hdmi_pll_rate(&cfg, req->best_parent_rate);

	return 0;
}

/* CLK_SET_RATE_GATE: the PLL is off here, and prepare writes the registers. */
static int meson_a9_hdmi_pll_set_rate(struct clk_hw *hw, unsigned long rate,
				      unsigned long parent_rate)
{
	return meson_a9_hdmi_pll_calc(rate, parent_rate,
				      &pll_hw_to_priv(hw)->cfg);
}

static void meson_a9_hdmi_pll_unprepare(struct clk_hw *hw)
{
	struct meson_a9_hdmi_phy *priv = pll_hw_to_priv(hw);

	writel(0, priv->pll + PLL_CNTL0);
	writel(0, priv->pll + PLL_CNTL3);
}

static int meson_a9_hdmi_pll_wait_lock(struct meson_a9_hdmi_phy *priv)
{
	void __iomem *cntl0 = priv->pll + PLL_CNTL0;
	unsigned int i;
	u32 val;

	for (i = 0; i < PLL_LOCK_TRIES; i++) {
		if (!readl_poll_timeout(cntl0, val, val & PLL_CNTL0_DONE,
					50, 1000))
			return 0;

		/* Reset is active low: end each retry with it released. */
		meson_a9_hdmi_update(cntl0, PLL_CNTL0_RSTN, 0);
		usleep_range(10, 20);
		meson_a9_hdmi_update(cntl0, 0, PLL_CNTL0_RSTN);
	}

	dev_err(priv->dev, "PLL not locked, cntl0 %#010x sts %#010x\n",
		readl(cntl0), readl(priv->pll + PLL_STS));

	return -ETIMEDOUT;
}

static int meson_a9_hdmi_pll_prepare(struct clk_hw *hw)
{
	struct meson_a9_hdmi_phy *priv = pll_hw_to_priv(hw);
	const struct meson_a9_hdmi_pll_cfg *cfg = &priv->cfg;
	void __iomem *cntl0 = priv->pll + PLL_CNTL0;
	void __iomem *cntl3 = priv->pll + PLL_CNTL3;
	u32 od00 = min(cfg->shift, 3);
	u32 od01 = cfg->shift - od00;
	int ret;

	/* No rate was set */
	if (!cfg->m)
		return -EINVAL;

	meson_a9_hdmi_pll_unprepare(hw);

	writel(FIELD_PREP(PLL_CNTL0_FREE_RUN, 1) | PLL_CNTL0_LOAD |
	       PLL_CNTL0_DIV_0P5_EN | FIELD_PREP(PLL_CNTL0_M, cfg->m), cntl0);
	writel(PLL_CNTL1_VALUE, priv->pll + PLL_CNTL1);
	writel(PLL_CNTL2_VALUE, priv->pll + PLL_CNTL2);
	writel(FIELD_PREP(PLL_CNTL3_OD2, 1) | PLL_CNTL3_SDM_EN |
	       PLL_CNTL3_OUTPUT_GATE | FIELD_PREP(PLL_CNTL3_FRAC, cfg->frac),
	       cntl3);

	meson_a9_hdmi_update(cntl0, 0, PLL_CNTL0_BIAS_EN);
	usleep_range(10, 20);
	meson_a9_hdmi_update(cntl0, 0, PLL_CNTL0_FREE_RUN_EN);
	usleep_range(10, 20);
	meson_a9_hdmi_update(cntl0, 0, PLL_CNTL0_RSTN);
	meson_a9_hdmi_update(cntl0, PLL_CNTL0_FREE_RUN_EN, 0);
	usleep_range(80, 90);
	meson_a9_hdmi_update(cntl0, 0, PLL_CNTL0_LOCK_RSTN);
	usleep_range(80, 90);

	ret = meson_a9_hdmi_pll_wait_lock(priv);
	if (ret) {
		meson_a9_hdmi_pll_unprepare(hw);
		return ret;
	}

	/*
	 * OD00 and OD01 divide the VCO by 2^shift for the PHY. OD2 = 1 gives
	 * hdmi_clk_out2 half of that, OD1 = 0 gives pix_clk a tenth of it.
	 */
	meson_a9_hdmi_update(cntl3, 0, PLL_CNTL3_HDMI_CLK_SEL);
	meson_a9_hdmi_update(cntl3, PLL_CNTL3_OD1, 0);
	meson_a9_hdmi_update(cntl3, PLL_CNTL3_OD2, FIELD_PREP(PLL_CNTL3_OD2, 1));
	meson_a9_hdmi_update(cntl0, PLL_CNTL0_OD01 | PLL_CNTL0_OD00,
			     FIELD_PREP(PLL_CNTL0_OD01, od01) |
			     FIELD_PREP(PLL_CNTL0_OD00, od00));

	return 0;
}

static int meson_a9_hdmi_pll_is_prepared(struct clk_hw *hw)
{
	u32 on = PLL_CNTL0_RSTN | PLL_CNTL0_BIAS_EN;

	return (readl(pll_hw_to_priv(hw)->pll + PLL_CNTL0) & on) == on;
}

static const struct clk_ops meson_a9_hdmi_pll_ops = {
	.prepare	= meson_a9_hdmi_pll_prepare,
	.unprepare	= meson_a9_hdmi_pll_unprepare,
	.is_prepared	= meson_a9_hdmi_pll_is_prepared,
	.recalc_rate	= meson_a9_hdmi_pll_recalc_rate,
	.determine_rate	= meson_a9_hdmi_pll_determine_rate,
	.set_rate	= meson_a9_hdmi_pll_set_rate,
};

static int meson_a9_hdmi_register_clks(struct meson_a9_hdmi_phy *priv)
{
	static const struct clk_parent_data ref = { .index = 0 };
	const struct clk_init_data init = {
		.name = "hdmi_pll",
		.ops = &meson_a9_hdmi_pll_ops,
		.parent_data = &ref,
		.num_parents = 1,
		.flags = CLK_SET_RATE_GATE,
	};
	struct clk_hw_onecell_data *data;
	struct device *dev = priv->dev;
	struct clk_hw *hw;
	int ret;

	data = devm_kzalloc(dev, struct_size(data, hws, A9_HDMI_CLK_NUM),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = A9_HDMI_CLK_NUM;

	priv->pll_hw.init = &init;
	ret = devm_clk_hw_register(dev, &priv->pll_hw);
	if (ret)
		return ret;

	hw = devm_clk_hw_register_fixed_factor_parent_hw(dev, "hdmi_clk_out2",
							 &priv->pll_hw, 0, 1, 2);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	data->hws[A9_HDMI_CLK_OUT2] = hw;

	hw = devm_clk_hw_register_fixed_factor_parent_hw(dev, "hdmi_pix_clk",
							 &priv->pll_hw, 0, 1,
							 TMDS_BITS);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	data->hws[A9_HDMI_CLK_PIX] = hw;

	priv->pll_clk = devm_clk_hw_get_clk(dev, &priv->pll_hw, "phy");
	if (IS_ERR(priv->pll_clk))
		return PTR_ERR(priv->pll_clk);

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

/* PHY */

static int meson_a9_hdmi_phy_set_mode(struct phy *phy, enum phy_mode mode,
				      int submode)
{
	if (mode != PHY_MODE_HDMI || submode != PHY_HDMI_MODE_TMDS)
		return -EINVAL;

	return 0;
}

static int meson_a9_hdmi_phy_validate(struct phy *phy, enum phy_mode mode,
				      int submode,
				      union phy_configure_opts *opts)
{
	if (mode != PHY_MODE_HDMI || submode != PHY_HDMI_MODE_TMDS)
		return -EINVAL;

	/* Deep colour needs other PLL dividers. 0 means not given. */
	if (opts->hdmi.bpc && opts->hdmi.bpc != 8)
		return -EINVAL;

	if (opts->hdmi.tmds_char_rate < TMDS_RATE_MIN ||
	    opts->hdmi.tmds_char_rate > TMDS_RATE_MAX)
		return -EINVAL;

	return 0;
}

/* The PLL must be off, or the clock framework returns -EBUSY. */
static int meson_a9_hdmi_phy_configure(struct phy *phy,
				       union phy_configure_opts *opts)
{
	struct meson_a9_hdmi_phy *priv = phy_get_drvdata(phy);
	unsigned long rate;
	int ret;

	ret = meson_a9_hdmi_phy_validate(phy, PHY_MODE_HDMI, PHY_HDMI_MODE_TMDS,
					 opts);
	if (ret)
		return ret;

	rate = opts->hdmi.tmds_char_rate;
	ret = clk_set_rate(priv->pll_clk, rate * TMDS_BITS);
	if (ret)
		return ret;

	priv->tmds_rate = rate;

	return 0;
}

static int meson_a9_hdmi_phy_power_on(struct phy *phy)
{
	struct meson_a9_hdmi_phy *priv = phy_get_drvdata(phy);
	const struct meson_a9_hdmi_phy_words *words = meson_a9_hdmi_phy_words;
	void __iomem *cntl1 = priv->phy + PHY_CNTL1;
	void __iomem *cntl3 = priv->phy + PHY_CNTL3;
	unsigned int i;
	int ret;

	if (!priv->tmds_rate)
		return -EINVAL;

	ret = clk_prepare_enable(priv->pll_clk);
	if (ret)
		return ret;

	/* Clock from the PHY to the HDMI controller */
	meson_a9_hdmi_update(cntl3, PHY_CNTL3_TODIG_EN | BIT(1), 0);
	usleep_range(100, 110);
	meson_a9_hdmi_update(cntl3, 0, PHY_CNTL3_TODIG);
	meson_a9_hdmi_update(cntl3, 0, PHY_CNTL3_TODIG_EN);

	writel(0, priv->phy + PHY_CNTL0);
	meson_a9_hdmi_update(cntl1, PHY_CNTL1_LANES,
			     FIELD_PREP(PHY_CNTL1_LANES, PHY_CNTL1_LANES_VALUE));
	/* The vendor driver pulses this bit; the reason is not documented. */
	meson_a9_hdmi_update(cntl1, 0, PHY_CNTL1_BIT_INVERT);
	meson_a9_hdmi_update(cntl1, PHY_CNTL1_BIT_INVERT, 0);
	meson_a9_hdmi_update(cntl1, PHY_CNTL1_RUN | PHY_CNTL1_SOFT_RESET, 0);
	msleep(20);

	for (i = 0; i < 3; i++) {
		meson_a9_hdmi_update(cntl1, 0,
				     PHY_CNTL1_RUN | PHY_CNTL1_SOFT_RESET);
		usleep_range(2000, 2100);
		meson_a9_hdmi_update(cntl1, PHY_CNTL1_SOFT_RESET, 0);
		usleep_range(2000, 2100);
	}

	/* The last entry has a minimum of 0. */
	while (priv->tmds_rate < words->min_rate)
		words++;

	writel(words->cntl0, priv->phy + PHY_CNTL0);
	writel(PHY_CNTL5_VALUE, priv->phy + PHY_CNTL5);
	writel(words->cntl3, cntl3);

	/* These bits must be set after the others, in this order. */
	usleep_range(100, 110);
	meson_a9_hdmi_update(cntl3, 0, GENMASK(11, 10));
	meson_a9_hdmi_update(cntl3, 0, BIT(4));
	usleep_range(1000, 1010);
	meson_a9_hdmi_update(cntl3, 0, GENMASK(29, 28));
	meson_a9_hdmi_update(cntl3, 0, BIT(30));

	return 0;
}

static int meson_a9_hdmi_phy_power_off(struct phy *phy)
{
	struct meson_a9_hdmi_phy *priv = phy_get_drvdata(phy);

	writel(0, priv->phy + PHY_CNTL0);
	writel(0, priv->phy + PHY_CNTL5);
	writel(0x704efc1b, priv->phy + PHY_CNTL3);
	writel(0x00000c1b, priv->phy + PHY_CNTL3);

	clk_disable_unprepare(priv->pll_clk);

	return 0;
}

static const struct phy_ops meson_a9_hdmi_phy_ops = {
	.set_mode	= meson_a9_hdmi_phy_set_mode,
	.validate	= meson_a9_hdmi_phy_validate,
	.configure	= meson_a9_hdmi_phy_configure,
	.power_on	= meson_a9_hdmi_phy_power_on,
	.power_off	= meson_a9_hdmi_phy_power_off,
	.owner		= THIS_MODULE,
};

static int meson_a9_hdmi_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct meson_a9_hdmi_phy *priv;
	struct phy_provider *provider;
	struct reset_control *rst;
	struct phy *phy;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;

	priv->pll = devm_platform_ioremap_resource_byname(pdev, "pll");
	if (IS_ERR(priv->pll))
		return PTR_ERR(priv->pll);

	priv->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(priv->phy))
		return PTR_ERR(priv->phy);

	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "no reset\n");

	ret = meson_a9_hdmi_register_clks(priv);
	if (ret)
		return dev_err_probe(dev, ret, "no clocks\n");

	phy = devm_phy_create(dev, NULL, &meson_a9_hdmi_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "no PHY\n");

	phy_set_drvdata(phy, priv);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id meson_a9_hdmi_phy_of_match[] = {
	{ .compatible = "amlogic,a9-hdmi-tx-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, meson_a9_hdmi_phy_of_match);

static struct platform_driver meson_a9_hdmi_phy_driver = {
	.probe = meson_a9_hdmi_phy_probe,
	.driver = {
		.name = "phy-meson-a9-hdmi-tx",
		.of_match_table = meson_a9_hdmi_phy_of_match,
	},
};
module_platform_driver(meson_a9_hdmi_phy_driver);

MODULE_DESCRIPTION("Amlogic A9 HDMI TX PHY driver");
MODULE_LICENSE("GPL");
