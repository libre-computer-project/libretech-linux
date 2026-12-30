// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic A9 PLL clock controllers
 *
 * The rate of a PLL is in0 / 2 / 2^N * (M + frac / frac_max) / 2^OD.
 *
 * The bootloader or a coprocessor may be using a PLL when Linux starts. A PLL
 * that is locked at probe therefore keeps running at its rate.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "clk-pll.h"
#include "clk-regmap.h"
#include "meson-clkc-utils.h"

#include <dt-bindings/clock/amlogic,a9-pll-clkc.h>

#define PLL_CTRL0	0x00
#define  PLL_CTRL0_N		GENMASK(14, 12)
#define  PLL_CTRL0_EN		BIT(28)
#define  PLL_CTRL0_RST_N	BIT(29)
#define  PLL_CTRL0_L_RST_N	BIT(30)
#define  PLL_CTRL0_LOCK	BIT(31)
#define PLL_CTRL1	0x04
#define PLL_CTRL2	0x08
#define PLL_CTRL3	0x0c
#define MCLK_OUT_CTRL	0x0c
#define MCLK_CTRL4	0x10

struct a9_pll_data {
	struct meson_clk_hw_data hw_clks;
	/* the clock to hold if the PLL is locked at probe */
	unsigned int out;
	/* analog settings, for a PLL that this driver may start */
	const struct reg_sequence *init_regs;
	unsigned int init_count;
};

/* The PLLs multiply half of their input */
#define A9_PLL_REF(_name)						\
struct clk_fixed_factor a9_##_name##_ref = {				\
	.mult = 1,							\
	.div = 2,							\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name "_ref",					\
		.ops = &clk_fixed_factor_ops,				\
		.parent_data = &(const struct clk_parent_data) {	\
			.fw_name = "in0",				\
		},							\
		.num_parents = 1,					\
	},								\
}

#define __A9_PLL_DIV(_name, _reg, _shift, _width, _dflags, _ops,	\
		     _iflags, _parent)					\
struct clk_regmap a9_##_name = {					\
	.data = &(struct clk_regmap_div_data) {				\
		.offset = (_reg),					\
		.shift = (_shift),					\
		.width = (_width),					\
		.flags = (_dflags),					\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name,						\
		.ops = &_ops,						\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = (_iflags),					\
	},								\
}

#define A9_PLL_DIV_RO(_name, _reg, _shift, _width, _dflags, _parent)	\
	__A9_PLL_DIV(_name, _reg, _shift, _width,			\
		     (_dflags) | CLK_DIVIDER_READ_ONLY,			\
		     clk_regmap_divider_ro_ops, 0, _parent)

#define A9_PLL_DIV(_name, _reg, _shift, _width, _dflags, _iflags,	\
		   _parent)						\
	__A9_PLL_DIV(_name, _reg, _shift, _width, _dflags,		\
		     clk_regmap_divider_ops, _iflags, _parent)

/* N is not described here: it is the clock before this one */
#define A9_PLL_DCO_RO(_name, _mwidth, _fwidth, _fmax, _parent)		\
struct clk_regmap a9_##_name = {					\
	.data = &(struct meson_clk_pll_data) {				\
		.en = {							\
			.reg_off = PLL_CTRL0,				\
			.shift   = 28,					\
			.width   = 1,					\
		},							\
		.m = {							\
			.reg_off = PLL_CTRL0,				\
			.shift   = 0,					\
			.width   = (_mwidth),				\
		},							\
		.frac = {						\
			.reg_off = PLL_CTRL1,				\
			.shift   = 0,					\
			.width   = (_fwidth),				\
		},							\
		.l = {							\
			.reg_off = PLL_CTRL0,				\
			.shift   = 31,					\
			.width   = 1,					\
		},							\
		.frac_max = (_fmax),					\
		.flags = CLK_MESON_PLL_ZERO_IF_OFF,			\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name,						\
		.ops = &meson_clk_pll_boot_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = CLK_GET_RATE_NOCACHE,				\
	},								\
}

/* The rate cannot change while the PLL is in use */
#define A9_PLL_DCO(_name, _mwidth, _fwidth, _fmax, _table, _range,	\
		   _parent)						\
struct clk_regmap a9_##_name = {					\
	.data = &(struct meson_clk_pll_data) {				\
		.en = {							\
			.reg_off = PLL_CTRL0,				\
			.shift   = 28,					\
			.width   = 1,					\
		},							\
		.m = {							\
			.reg_off = PLL_CTRL0,				\
			.shift   = 0,					\
			.width   = (_mwidth),				\
		},							\
		.frac = {						\
			.reg_off = PLL_CTRL1,				\
			.shift   = 0,					\
			.width   = (_fwidth),				\
		},							\
		.l = {							\
			.reg_off = PLL_CTRL0,				\
			.shift   = 31,					\
			.width   = 1,					\
		},							\
		.rst = {						\
			.reg_off = PLL_CTRL0,				\
			.shift   = 29,					\
			.width   = 1,					\
		},							\
		.l_rst_n = {						\
			.reg_off = PLL_CTRL0,				\
			.shift   = 30,					\
			.width   = 1,					\
		},							\
		.table = (_table),					\
		.range = (_range),					\
		.frac_max = (_fmax),					\
		.flags = CLK_MESON_PLL_RST_N,				\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name,						\
		.ops = &meson_clk_pll_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = CLK_SET_RATE_GATE,				\
	},								\
}

static A9_PLL_REF(gp0_pll);
static A9_PLL_DIV_RO(gp0_pll_n, PLL_CTRL0, 12, 3, CLK_DIVIDER_POWER_OF_TWO,
		     gp0_pll_ref);
static A9_PLL_DCO_RO(gp0_pll_dco, 9, 17, 0, gp0_pll_n);
static A9_PLL_DIV_RO(gp0_pll, PLL_CTRL0, 20, 3, CLK_DIVIDER_POWER_OF_TWO,
		     gp0_pll_dco);

static struct clk_hw *a9_gp0_hw_clks[] = {
	[CLKID_A9_PLL_REF]	= &a9_gp0_pll_ref.hw,
	[CLKID_A9_PLL_N]	= &a9_gp0_pll_n.hw,
	[CLKID_A9_PLL_DCO]	= &a9_gp0_pll_dco.hw,
	[CLKID_A9_PLL]		= &a9_gp0_pll.hw,
};

static const struct a9_pll_data a9_gp0_data = {
	.hw_clks = {
		.hws = a9_gp0_hw_clks,
		.num = ARRAY_SIZE(a9_gp0_hw_clks),
	},
	.out = CLKID_A9_PLL,
};

/*
 * With the fraction, which counts in 1/100000, these reach 1966.08 MHz for the
 * 48 kHz family and 1806.336 MHz for the 44.1 kHz family.
 */
static const struct pll_params_table a9_hifi_pll_table[] = {
	PLL_PARAMS(150, 1),
	PLL_PARAMS(163, 1),
	{ /* sentinel */ }
};

static const struct reg_sequence a9_hifi_init_regs[] = {
	{ .reg = PLL_CTRL0,	.def = 0x08010000 },
	{ .reg = PLL_CTRL1,	.def = 0x11480000 },
	{ .reg = PLL_CTRL2,	.def = 0x1219b010 },
	{ .reg = PLL_CTRL3,	.def = 0x00008010 },
};

static A9_PLL_REF(hifi0_pll);
static A9_PLL_DIV_RO(hifi0_pll_n, PLL_CTRL0, 12, 3, CLK_DIVIDER_POWER_OF_TWO,
		     hifi0_pll_ref);
static A9_PLL_DCO(hifi0_pll_dco, 9, 17, 100000, a9_hifi_pll_table, NULL,
		  hifi0_pll_n);
static A9_PLL_DIV(hifi0_pll, PLL_CTRL0, 20, 3, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT | CLK_SET_RATE_GATE, hifi0_pll_dco);

static struct clk_hw *a9_hifi0_hw_clks[] = {
	[CLKID_A9_PLL_REF]	= &a9_hifi0_pll_ref.hw,
	[CLKID_A9_PLL_N]	= &a9_hifi0_pll_n.hw,
	[CLKID_A9_PLL_DCO]	= &a9_hifi0_pll_dco.hw,
	[CLKID_A9_PLL]		= &a9_hifi0_pll.hw,
};

static const struct a9_pll_data a9_hifi0_data = {
	.hw_clks = {
		.hws = a9_hifi0_hw_clks,
		.num = ARRAY_SIZE(a9_hifi0_hw_clks),
	},
	.out = CLKID_A9_PLL,
	.init_regs = a9_hifi_init_regs,
	.init_count = ARRAY_SIZE(a9_hifi_init_regs),
};

static A9_PLL_REF(hifi1_pll);
static A9_PLL_DIV_RO(hifi1_pll_n, PLL_CTRL0, 12, 3, CLK_DIVIDER_POWER_OF_TWO,
		     hifi1_pll_ref);
static A9_PLL_DCO(hifi1_pll_dco, 9, 17, 100000, a9_hifi_pll_table, NULL,
		  hifi1_pll_n);
static A9_PLL_DIV(hifi1_pll, PLL_CTRL0, 20, 3, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT | CLK_SET_RATE_GATE, hifi1_pll_dco);

static struct clk_hw *a9_hifi1_hw_clks[] = {
	[CLKID_A9_PLL_REF]	= &a9_hifi1_pll_ref.hw,
	[CLKID_A9_PLL_N]	= &a9_hifi1_pll_n.hw,
	[CLKID_A9_PLL_DCO]	= &a9_hifi1_pll_dco.hw,
	[CLKID_A9_PLL]		= &a9_hifi1_pll.hw,
};

static const struct a9_pll_data a9_hifi1_data = {
	.hw_clks = {
		.hws = a9_hifi1_hw_clks,
		.num = ARRAY_SIZE(a9_hifi1_hw_clks),
	},
	.out = CLKID_A9_PLL,
	.init_regs = a9_hifi_init_regs,
	.init_count = ARRAY_SIZE(a9_hifi_init_regs),
};

/*
 * The MCLK PLLs have no fraction and no divider of their own. Each has two outputs
 * for camera sensors, which can also take the oscillator or 50 MHz. Those two come
 * first in the list, so that 24 MHz does not need the PLL. The outputs share it: for
 * 37.125 and 74.25 MHz it runs at 2376 MHz.
 */
static u32 a9_mclk_parents_val_table[] = { 1, 2, 0 };

#define A9_MCLK_SEL(_name, _shift, _parent)				\
struct clk_regmap a9_##_name##_sel = {					\
	.data = &(struct clk_regmap_mux_data) {				\
		.offset = MCLK_OUT_CTRL,				\
		.table = a9_mclk_parents_val_table,			\
		.mask = 0x7,						\
		.shift = (_shift),					\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name "_sel",					\
		.ops = &clk_regmap_mux_ops,				\
		.parent_data = (const struct clk_parent_data []) {	\
			{ .fw_name = "in0", },				\
			{ .fw_name = "in1", },				\
			{ .hw = &a9_##_parent.hw, },			\
		},							\
		.num_parents = 3,					\
		.flags = CLK_SET_RATE_PARENT,				\
	},								\
}

#define A9_MCLK_GATE(_name, _bit, _parent)				\
struct clk_regmap a9_##_name = {					\
	.data = &(struct clk_regmap_gate_data) {			\
		.offset = MCLK_OUT_CTRL,				\
		.bit_idx = (_bit),					\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name,						\
		.ops = &clk_regmap_gate_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = CLK_SET_RATE_PARENT,				\
	},								\
}

static const struct pll_mult_range a9_mclk_pll_range = {
	.min = 117,
	.max = 233,
};

static const struct reg_sequence a9_mclk_init_regs[] = {
	{ .reg = PLL_CTRL1,	.def = 0x00422000 },
	{ .reg = PLL_CTRL2,	.def = 0x60000100 },
	{ .reg = MCLK_OUT_CTRL,	.def = 0x02000200 },
	{ .reg = MCLK_CTRL4,	.def = 0xd616d616 },
};

static A9_PLL_REF(mclk0_pll);
static A9_PLL_DIV_RO(mclk0_pll_n, PLL_CTRL0, 12, 3, CLK_DIVIDER_POWER_OF_TWO,
		     mclk0_pll_ref);
static A9_PLL_DCO(mclk0_pll, 8, 0, 0, NULL, &a9_mclk_pll_range, mclk0_pll_n);

static A9_PLL_DIV(mclk0_0_od, MCLK_OUT_CTRL, 0, 2, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT, mclk0_pll);
static A9_PLL_DIV(mclk0_0_pre, MCLK_OUT_CTRL, 3, 5, CLK_DIVIDER_MAX_AT_ZERO,
		  CLK_SET_RATE_PARENT, mclk0_0_od);
static A9_MCLK_SEL(mclk0_0, 12, mclk0_0_pre);
static A9_PLL_DIV(mclk0_0_div, MCLK_OUT_CTRL, 10, 1, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT, mclk0_0_sel);
static A9_MCLK_GATE(mclk0_0, 8, mclk0_0_div);

static A9_PLL_DIV(mclk0_1_od, MCLK_OUT_CTRL, 16, 2, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT, mclk0_pll);
static A9_PLL_DIV(mclk0_1_pre, MCLK_OUT_CTRL, 19, 5, CLK_DIVIDER_MAX_AT_ZERO,
		  CLK_SET_RATE_PARENT, mclk0_1_od);
static A9_MCLK_SEL(mclk0_1, 28, mclk0_1_pre);
static A9_PLL_DIV(mclk0_1_div, MCLK_OUT_CTRL, 26, 1, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT, mclk0_1_sel);
static A9_MCLK_GATE(mclk0_1, 24, mclk0_1_div);

static struct clk_hw *a9_mclk0_hw_clks[] = {
	[CLKID_A9_PLL_REF]		= &a9_mclk0_pll_ref.hw,
	[CLKID_A9_PLL_N]		= &a9_mclk0_pll_n.hw,
	[CLKID_A9_PLL_DCO]		= &a9_mclk0_pll.hw,
	[CLKID_A9_MCLK_0_OD]		= &a9_mclk0_0_od.hw,
	[CLKID_A9_MCLK_0_PRE]		= &a9_mclk0_0_pre.hw,
	[CLKID_A9_MCLK_0_SEL]		= &a9_mclk0_0_sel.hw,
	[CLKID_A9_MCLK_0_DIV]		= &a9_mclk0_0_div.hw,
	[CLKID_A9_MCLK_0]		= &a9_mclk0_0.hw,
	[CLKID_A9_MCLK_1_OD]		= &a9_mclk0_1_od.hw,
	[CLKID_A9_MCLK_1_PRE]		= &a9_mclk0_1_pre.hw,
	[CLKID_A9_MCLK_1_SEL]		= &a9_mclk0_1_sel.hw,
	[CLKID_A9_MCLK_1_DIV]		= &a9_mclk0_1_div.hw,
	[CLKID_A9_MCLK_1]		= &a9_mclk0_1.hw,
};

static const struct a9_pll_data a9_mclk0_data = {
	.hw_clks = {
		.hws = a9_mclk0_hw_clks,
		.num = ARRAY_SIZE(a9_mclk0_hw_clks),
	},
	.out = CLKID_A9_PLL_DCO,
	.init_regs = a9_mclk_init_regs,
	.init_count = ARRAY_SIZE(a9_mclk_init_regs),
};

static A9_PLL_REF(mclk1_pll);
static A9_PLL_DIV_RO(mclk1_pll_n, PLL_CTRL0, 12, 3, CLK_DIVIDER_POWER_OF_TWO,
		     mclk1_pll_ref);
static A9_PLL_DCO(mclk1_pll, 8, 0, 0, NULL, &a9_mclk_pll_range, mclk1_pll_n);

static A9_PLL_DIV(mclk1_0_od, MCLK_OUT_CTRL, 0, 2, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT, mclk1_pll);
static A9_PLL_DIV(mclk1_0_pre, MCLK_OUT_CTRL, 3, 5, CLK_DIVIDER_MAX_AT_ZERO,
		  CLK_SET_RATE_PARENT, mclk1_0_od);
static A9_MCLK_SEL(mclk1_0, 12, mclk1_0_pre);
static A9_PLL_DIV(mclk1_0_div, MCLK_OUT_CTRL, 10, 1, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT, mclk1_0_sel);
static A9_MCLK_GATE(mclk1_0, 8, mclk1_0_div);

static A9_PLL_DIV(mclk1_1_od, MCLK_OUT_CTRL, 16, 2, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT, mclk1_pll);
static A9_PLL_DIV(mclk1_1_pre, MCLK_OUT_CTRL, 19, 5, CLK_DIVIDER_MAX_AT_ZERO,
		  CLK_SET_RATE_PARENT, mclk1_1_od);
static A9_MCLK_SEL(mclk1_1, 28, mclk1_1_pre);
static A9_PLL_DIV(mclk1_1_div, MCLK_OUT_CTRL, 26, 1, CLK_DIVIDER_POWER_OF_TWO,
		  CLK_SET_RATE_PARENT, mclk1_1_sel);
static A9_MCLK_GATE(mclk1_1, 24, mclk1_1_div);

static struct clk_hw *a9_mclk1_hw_clks[] = {
	[CLKID_A9_PLL_REF]		= &a9_mclk1_pll_ref.hw,
	[CLKID_A9_PLL_N]		= &a9_mclk1_pll_n.hw,
	[CLKID_A9_PLL_DCO]		= &a9_mclk1_pll.hw,
	[CLKID_A9_MCLK_0_OD]		= &a9_mclk1_0_od.hw,
	[CLKID_A9_MCLK_0_PRE]		= &a9_mclk1_0_pre.hw,
	[CLKID_A9_MCLK_0_SEL]		= &a9_mclk1_0_sel.hw,
	[CLKID_A9_MCLK_0_DIV]		= &a9_mclk1_0_div.hw,
	[CLKID_A9_MCLK_0]		= &a9_mclk1_0.hw,
	[CLKID_A9_MCLK_1_OD]		= &a9_mclk1_1_od.hw,
	[CLKID_A9_MCLK_1_PRE]		= &a9_mclk1_1_pre.hw,
	[CLKID_A9_MCLK_1_SEL]		= &a9_mclk1_1_sel.hw,
	[CLKID_A9_MCLK_1_DIV]		= &a9_mclk1_1_div.hw,
	[CLKID_A9_MCLK_1]		= &a9_mclk1_1.hw,
};

static const struct a9_pll_data a9_mclk1_data = {
	.hw_clks = {
		.hws = a9_mclk1_hw_clks,
		.num = ARRAY_SIZE(a9_mclk1_hw_clks),
	},
	.out = CLKID_A9_PLL_DCO,
	.init_regs = a9_mclk_init_regs,
	.init_count = ARRAY_SIZE(a9_mclk_init_regs),
};

static void a9_pll_release_rate(void *clk)
{
	clk_rate_exclusive_put(clk);
}

static void a9_pll_release(void *clk)
{
	clk_disable_unprepare(clk);
}

/*
 * The PLL runs, and something Linux does not know of may use it. Nobody may change
 * its rate, and its input must stay on: that can have a gate, which would be closed
 * as unused.
 */
static int a9_pll_hold(struct device *dev, struct clk_hw *hw)
{
	struct clk *clk;
	int ret;

	clk = devm_clk_hw_get_clk(dev, hw, "boot");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ret = clk_rate_exclusive_get(clk);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, a9_pll_release_rate, clk);
	if (ret)
		return ret;

	/* The clocks work without this, so do not fail for it */
	ret = clk_prepare_enable(clk);
	if (ret) {
		dev_warn(dev, "cannot hold the input clock: %d\n", ret);
		return 0;
	}

	return devm_add_action_or_reset(dev, a9_pll_release, clk);
}

/* Stop the PLL and load its analog settings. The rate is set later. */
static int a9_pll_init(struct regmap *map, const struct a9_pll_data *data)
{
	int ret;

	ret = regmap_clear_bits(map, PLL_CTRL0, PLL_CTRL0_RST_N | PLL_CTRL0_L_RST_N |
						PLL_CTRL0_EN | PLL_CTRL0_N);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(map, data->init_regs, data->init_count);
	if (ret)
		return ret;

	return regmap_set_bits(map, PLL_CTRL0, PLL_CTRL0_RST_N);
}

static int a9_pll_probe(struct platform_device *pdev)
{
	struct regmap_config regmap_cfg = {
		.reg_bits	= 32,
		.val_bits	= 32,
		.reg_stride	= 4,
	};
	struct device *dev = &pdev->dev;
	const struct a9_pll_data *data;
	struct resource *res;
	struct regmap *map;
	void __iomem *base;
	unsigned int i;
	bool locked;
	u32 val;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	regmap_cfg.max_register = resource_size(res) - regmap_cfg.reg_stride;
	map = devm_regmap_init_mmio(dev, base, &regmap_cfg);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, PLL_CTRL0, &val);
	if (ret)
		return ret;

	locked = (val & PLL_CTRL0_EN) && (val & PLL_CTRL0_LOCK);
	if (!locked && data->init_count) {
		ret = a9_pll_init(map, data);
		if (ret)
			return ret;
	}

	for (i = 0; i < data->hw_clks.num; i++) {
		ret = devm_clk_hw_register(dev, data->hw_clks.hws[i]);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register clock %u\n", i);
	}

	/* Before the provider exists, as that applies the rates of the device tree */
	if (locked) {
		ret = a9_pll_hold(dev, data->hw_clks.hws[data->out]);
		if (ret)
			return ret;
	}

	return devm_of_clk_add_hw_provider(dev, meson_clk_hw_get, (void *)&data->hw_clks);
}

static const struct of_device_id a9_pll_match_table[] = {
	{ .compatible = "amlogic,a9-gp0-pll",	.data = &a9_gp0_data, },
	{ .compatible = "amlogic,a9-hifi0-pll",	.data = &a9_hifi0_data, },
	{ .compatible = "amlogic,a9-hifi1-pll",	.data = &a9_hifi1_data, },
	{ .compatible = "amlogic,a9-mclk0-pll",	.data = &a9_mclk0_data, },
	{ .compatible = "amlogic,a9-mclk1-pll",	.data = &a9_mclk1_data, },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, a9_pll_match_table);

static struct platform_driver a9_pll_driver = {
	.probe = a9_pll_probe,
	.driver = {
		.name = "a9-pll-clkc",
		.of_match_table = a9_pll_match_table,
	},
};
module_platform_driver(a9_pll_driver);

MODULE_DESCRIPTION("Amlogic A9 PLL Clock Controller driver");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("CLK_MESON");
