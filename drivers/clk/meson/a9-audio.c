// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Audio clock controllers of the Amlogic A9 SoC family
 *
 * The main controller keeps the SM1 register layout for the blocks both have,
 * but its source clocks differ, and the memory arbiter and PDM clocks moved
 * to a second controller in the always-on part.
 */

#include <linux/auxiliary_bus.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "clk-phase.h"
#include "clk-regmap.h"
#include "meson-clkc-utils.h"
#include "sclk-div.h"

#include <dt-bindings/clock/amlogic,a9-audio-clkc.h>

/* Main controller */
#define AUDIO_CLK_GATE_EN0		0x00
#define  AUDIO_CLK_GATE_EN0_DDR_ARB	BIT(0)
#define AUDIO_CLK_GATE_EN1		0x04
#define AUDIO_MCLK_A_CTRL		0x08
#define AUDIO_MCLK_B_CTRL		0x0c
#define AUDIO_MCLK_C_CTRL		0x10
#define AUDIO_MCLK_D_CTRL		0x14
#define AUDIO_MCLK_E_CTRL		0x18
#define AUDIO_MCLK_F_CTRL		0x1c
#define AUDIO_MST_A_SCLK_CTRL0		0x40
#define AUDIO_MST_A_SCLK_CTRL1		0x44
#define AUDIO_MST_B_SCLK_CTRL0		0x48
#define AUDIO_MST_B_SCLK_CTRL1		0x4c
#define AUDIO_MST_C_SCLK_CTRL0		0x50
#define AUDIO_MST_C_SCLK_CTRL1		0x54
#define AUDIO_MST_D_SCLK_CTRL0		0x58
#define AUDIO_MST_D_SCLK_CTRL1		0x5c
#define AUDIO_MST_E_SCLK_CTRL0		0x60
#define AUDIO_MST_E_SCLK_CTRL1		0x64
#define AUDIO_MST_F_SCLK_CTRL0		0x68
#define AUDIO_MST_F_SCLK_CTRL1		0x6c
#define AUDIO_CLK_TDMIN_A_CTRL		0x80
#define AUDIO_CLK_TDMIN_B_CTRL		0x84
#define AUDIO_CLK_TDMIN_C_CTRL		0x88
#define AUDIO_CLK_TDMOUT_A_CTRL		0x90
#define AUDIO_CLK_TDMOUT_B_CTRL		0x94
#define AUDIO_CLK_TDMOUT_C_CTRL		0x98
#define AUDIO_CLK_SPDIFOUT_CTRL		0xa0
#define AUDIO_CLK_SPDIFOUT_B_CTRL	0xb4

/* Main controller, second region */
#define AUDIO_PAD_BASE			0xe80
#define AUDIO_MCLK_PAD_CTRL0		0xe80
#define AUDIO_MCLK_PAD_CTRL1		0xe84
#define AUDIO_SCLK_PAD_CTRL0		0xe88
#define AUDIO_SCLK_PAD_CTRL1		0xe8c

/* Always-on controller */
#define AUDIO_AO_CLK_GATE_EN0		0x0c
#define AUDIO_AO_CLK_PDMIN_CTRL0	0x58
#define AUDIO_AO_CLK_PDMIN_CTRL1	0x5c

static const struct clk_parent_data a9_aud_pclk_parents = {
	.fw_name = "pclk",
};

#define A9_AUD_PCLK(_name, _reg, _bit) \
	MESON_PCLK(a9_aud_##_name, _reg, _bit, &a9_aud_pclk_parents, 0)

/*
 * The PLL inputs are optional: without them the fixed dividers still give
 * rates within 0.7 % of the usual ones. Input 4 is not connected.
 */
static const struct clk_parent_data a9_aud_mst_parents[] = {
	{ .fw_name = "xtal", },
	{ .fw_name = "hifi0", },
	{ .fw_name = "hifi1", },
	{ .fw_name = "rtc", },
	{ .fw_name = "fdiv3", },
	{ .fw_name = "fdiv4", },
	{ .fw_name = "fdiv5", },
};

static u32 a9_aud_mst_parents_val_table[] = { 0, 1, 2, 3, 5, 6, 7 };

#define A9_AUD_COMP(_name, _reg, _width)				\
static MESON_COMP_SEL(a9_, _name, _reg, 24, 0x7, a9_aud_mst_parents,	\
		      a9_aud_mst_parents_val_table,			\
		      CLK_MUX_ROUND_CLOSEST, 0);			\
static MESON_COMP_DIV(a9_, _name, _reg, 0, _width,			\
		      CLK_DIVIDER_ROUND_CLOSEST, CLK_SET_RATE_PARENT);	\
static MESON_COMP_GATE(a9_, _name, _reg, 31, CLK_SET_RATE_PARENT)

static A9_AUD_PCLK(pdm,		AUDIO_CLK_GATE_EN0, 1);
static A9_AUD_PCLK(tdmin_a,	AUDIO_CLK_GATE_EN0, 2);
static A9_AUD_PCLK(tdmin_b,	AUDIO_CLK_GATE_EN0, 3);
static A9_AUD_PCLK(tdmin_c,	AUDIO_CLK_GATE_EN0, 4);
static A9_AUD_PCLK(tdmin_lb,	AUDIO_CLK_GATE_EN0, 5);
static A9_AUD_PCLK(tdmout_a,	AUDIO_CLK_GATE_EN0, 6);
static A9_AUD_PCLK(tdmout_b,	AUDIO_CLK_GATE_EN0, 7);
static A9_AUD_PCLK(tdmout_c,	AUDIO_CLK_GATE_EN0, 8);
static A9_AUD_PCLK(frddr_a,	AUDIO_CLK_GATE_EN0, 9);
static A9_AUD_PCLK(frddr_b,	AUDIO_CLK_GATE_EN0, 10);
static A9_AUD_PCLK(frddr_c,	AUDIO_CLK_GATE_EN0, 11);
static A9_AUD_PCLK(toddr_a,	AUDIO_CLK_GATE_EN0, 12);
static A9_AUD_PCLK(toddr_b,	AUDIO_CLK_GATE_EN0, 13);
static A9_AUD_PCLK(toddr_c,	AUDIO_CLK_GATE_EN0, 14);
static A9_AUD_PCLK(loopback_a,	AUDIO_CLK_GATE_EN0, 15);
static A9_AUD_PCLK(spdifin,	AUDIO_CLK_GATE_EN0, 16);
static A9_AUD_PCLK(spdifout_a,	AUDIO_CLK_GATE_EN0, 17);
static A9_AUD_PCLK(resample_a,	AUDIO_CLK_GATE_EN0, 18);
static A9_AUD_PCLK(spdifout_b,	AUDIO_CLK_GATE_EN0, 21);
static A9_AUD_PCLK(resample_b,	AUDIO_CLK_GATE_EN0, 26);
static A9_AUD_PCLK(locker,	AUDIO_CLK_GATE_EN0, 28);

static A9_AUD_PCLK(frddr_d,	AUDIO_CLK_GATE_EN1, 0);
static A9_AUD_PCLK(toddr_d,	AUDIO_CLK_GATE_EN1, 1);
static A9_AUD_PCLK(earctx,	AUDIO_CLK_GATE_EN1, 5);
static A9_AUD_PCLK(earcrx,	AUDIO_CLK_GATE_EN1, 6);
static A9_AUD_PCLK(pcpd_mon,	AUDIO_CLK_GATE_EN1, 15);
static A9_AUD_PCLK(mixer,	AUDIO_CLK_GATE_EN1, 19);

A9_AUD_COMP(aud_mclk_a, AUDIO_MCLK_A_CTRL, 16);
A9_AUD_COMP(aud_mclk_b, AUDIO_MCLK_B_CTRL, 16);
A9_AUD_COMP(aud_mclk_c, AUDIO_MCLK_C_CTRL, 16);
A9_AUD_COMP(aud_mclk_d, AUDIO_MCLK_D_CTRL, 16);
A9_AUD_COMP(aud_mclk_e, AUDIO_MCLK_E_CTRL, 16);
A9_AUD_COMP(aud_mclk_f, AUDIO_MCLK_F_CTRL, 16);
A9_AUD_COMP(aud_spdifout_a_clk, AUDIO_CLK_SPDIFOUT_CTRL, 10);
A9_AUD_COMP(aud_spdifout_b_clk, AUDIO_CLK_SPDIFOUT_B_CTRL, 10);

/*
 * Bit and sample clocks of the TDM interfaces. Each master clock feeds one
 * pair. The layout is that of SM1.
 */
#define A9_AUD_HW_GATE(_name, _reg, _bit, _parent, _iflags)		\
static struct clk_regmap a9_aud_##_name = {				\
	.data = &(struct clk_regmap_gate_data) {			\
		.offset = (_reg),					\
		.bit_idx = (_bit),					\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = "aud_" #_name,					\
		.ops = &clk_regmap_gate_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_aud_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = CLK_DUTY_CYCLE_PARENT | (_iflags),		\
	},								\
}

#define A9_AUD_HW_MUX(_name, _reg, _shift, _mask, _dflags, _parents, _iflags) \
static struct clk_regmap a9_aud_##_name = {				\
	.data = &(struct clk_regmap_mux_data) {				\
		.offset = (_reg),					\
		.mask = (_mask),					\
		.shift = (_shift),					\
		.flags = (_dflags),					\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = "aud_" #_name,					\
		.ops = &clk_regmap_mux_ops,				\
		.parent_hws = (_parents),				\
		.num_parents = ARRAY_SIZE(_parents),			\
		.flags = CLK_DUTY_CYCLE_PARENT | (_iflags),		\
	},								\
}

#define A9_AUD_SCLK_DIV(_name, _reg, _shift, _hi_shift, _hi_width,	\
			_parent, _iflags)				\
static struct clk_regmap a9_aud_##_name = {				\
	.data = &(struct meson_sclk_div_data) {				\
		.div = {						\
			.reg_off = (_reg),				\
			.shift   = (_shift),				\
			.width   = 10,					\
		},							\
		.hi = {							\
			.reg_off = (_reg),				\
			.shift   = (_hi_shift),				\
			.width   = (_hi_width),				\
		},							\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = "aud_" #_name,					\
		.ops = &meson_sclk_div_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_aud_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = (_iflags),					\
	},								\
}

/* The pad, the inputs and the outputs each have an inverter: keep them equal */
#define A9_AUD_TRIPHASE(_name, _reg, _shift, _parent)			\
static struct clk_regmap a9_aud_##_name = {				\
	.data = &(struct meson_clk_triphase_data) {			\
		.ph0 = {						\
			.reg_off = (_reg),				\
			.shift   = (_shift),				\
			.width   = 1,					\
		},							\
		.ph1 = {						\
			.reg_off = (_reg),				\
			.shift   = (_shift) + 2,			\
			.width   = 1,					\
		},							\
		.ph2 = {						\
			.reg_off = (_reg),				\
			.shift   = (_shift) + 4,			\
			.width   = 1,					\
		},							\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = "aud_" #_name,					\
		.ops = &meson_clk_triphase_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_aud_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = CLK_DUTY_CYCLE_PARENT | CLK_SET_RATE_PARENT,	\
	},								\
}

#define A9_AUD_PHASE(_name, _reg, _shift, _parent)			\
static struct clk_regmap a9_aud_##_name = {				\
	.data = &(struct meson_clk_phase_data) {			\
		.ph = {							\
			.reg_off = (_reg),				\
			.shift   = (_shift),				\
			.width   = 1,					\
		},							\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = "aud_" #_name,					\
		.ops = &meson_clk_phase_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_aud_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = CLK_DUTY_CYCLE_PARENT | CLK_SET_RATE_PARENT,	\
	},								\
}

/* The formatter samples the frame clock on the edge opposite to the data's */
#define A9_AUD_SCLK_WS(_name, _reg, _parent)				\
static struct clk_regmap a9_aud_##_name = {				\
	.data = &(struct meson_sclk_ws_inv_data) {			\
		.ph = {							\
			.reg_off = (_reg),				\
			.shift   = 29,					\
			.width   = 1,					\
		},							\
		.ws = {							\
			.reg_off = (_reg),				\
			.shift   = 28,					\
			.width   = 1,					\
		},							\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = "aud_" #_name,					\
		.ops = &meson_sclk_ws_inv_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&a9_aud_##_parent.hw				\
		},							\
		.num_parents = 1,					\
		.flags = CLK_DUTY_CYCLE_PARENT | CLK_SET_RATE_PARENT,	\
	},								\
}

#define A9_AUD_MST(_n, _ctrl0, _ctrl1)					\
	A9_AUD_HW_GATE(mst_##_n##_sclk_pre_en, _ctrl0, 31,		\
		       mclk_##_n, 0);					\
	A9_AUD_SCLK_DIV(mst_##_n##_sclk_div, _ctrl0, 20, 0, 0,		\
			mst_##_n##_sclk_pre_en, CLK_SET_RATE_PARENT);	\
	A9_AUD_HW_GATE(mst_##_n##_sclk_post_en, _ctrl0, 30,		\
		       mst_##_n##_sclk_div, CLK_SET_RATE_PARENT);	\
	A9_AUD_TRIPHASE(mst_##_n##_sclk, _ctrl1, 0,			\
			mst_##_n##_sclk_post_en);			\
	A9_AUD_SCLK_DIV(mst_##_n##_lrclk_div, _ctrl0, 0, 10, 10,	\
			mst_##_n##_sclk_post_en, 0);			\
	A9_AUD_TRIPHASE(mst_##_n##_lrclk, _ctrl1, 1,			\
			mst_##_n##_lrclk_div)

A9_AUD_MST(a, AUDIO_MST_A_SCLK_CTRL0, AUDIO_MST_A_SCLK_CTRL1);
A9_AUD_MST(b, AUDIO_MST_B_SCLK_CTRL0, AUDIO_MST_B_SCLK_CTRL1);
A9_AUD_MST(c, AUDIO_MST_C_SCLK_CTRL0, AUDIO_MST_C_SCLK_CTRL1);
A9_AUD_MST(d, AUDIO_MST_D_SCLK_CTRL0, AUDIO_MST_D_SCLK_CTRL1);
A9_AUD_MST(e, AUDIO_MST_E_SCLK_CTRL0, AUDIO_MST_E_SCLK_CTRL1);
A9_AUD_MST(f, AUDIO_MST_F_SCLK_CTRL0, AUDIO_MST_F_SCLK_CTRL1);

static const struct clk_hw *a9_aud_sclk_parents[] = {
	&a9_aud_mst_a_sclk.hw,
	&a9_aud_mst_b_sclk.hw,
	&a9_aud_mst_c_sclk.hw,
	&a9_aud_mst_d_sclk.hw,
	&a9_aud_mst_e_sclk.hw,
	&a9_aud_mst_f_sclk.hw,
};

static const struct clk_hw *a9_aud_lrclk_parents[] = {
	&a9_aud_mst_a_lrclk.hw,
	&a9_aud_mst_b_lrclk.hw,
	&a9_aud_mst_c_lrclk.hw,
	&a9_aud_mst_d_lrclk.hw,
	&a9_aud_mst_e_lrclk.hw,
	&a9_aud_mst_f_lrclk.hw,
};

#define A9_AUD_TDMOUT(_n, _reg)						\
	A9_AUD_HW_MUX(tdmout_##_n##_sclk_sel, _reg, 24, 0xf,		\
		      CLK_MUX_ROUND_CLOSEST, a9_aud_sclk_parents, 0);	\
	A9_AUD_HW_GATE(tdmout_##_n##_sclk_pre_en, _reg, 31,		\
		       tdmout_##_n##_sclk_sel, CLK_SET_RATE_PARENT);	\
	A9_AUD_HW_GATE(tdmout_##_n##_sclk_post_en, _reg, 30,		\
		       tdmout_##_n##_sclk_pre_en, CLK_SET_RATE_PARENT);	\
	A9_AUD_SCLK_WS(tdmout_##_n##_sclk, _reg,			\
		       tdmout_##_n##_sclk_post_en);			\
	A9_AUD_HW_MUX(tdmout_##_n##_lrclk, _reg, 20, 0xf,		\
		      CLK_MUX_ROUND_CLOSEST, a9_aud_lrclk_parents, 0)

A9_AUD_TDMOUT(a, AUDIO_CLK_TDMOUT_A_CTRL);
A9_AUD_TDMOUT(b, AUDIO_CLK_TDMOUT_B_CTRL);
A9_AUD_TDMOUT(c, AUDIO_CLK_TDMOUT_C_CTRL);

/*
 * The formatters can also run from the clocks of 10 slaves, inputs 6 to 15.
 * Slave 5, input 11, is the HDMI receiver, which only the TDM inputs need. 6 and
 * 7 are the clock pads and 12 is a Wi-Fi signal: not described. The others are
 * not connected.
 */
static const struct clk_parent_data a9_aud_tdmin_sclk_parents[] = {
	{ .hw = &a9_aud_mst_a_sclk.hw, },
	{ .hw = &a9_aud_mst_b_sclk.hw, },
	{ .hw = &a9_aud_mst_c_sclk.hw, },
	{ .hw = &a9_aud_mst_d_sclk.hw, },
	{ .hw = &a9_aud_mst_e_sclk.hw, },
	{ .hw = &a9_aud_mst_f_sclk.hw, },
	{ .fw_name = "slv_sclk5", },
};

static const struct clk_parent_data a9_aud_tdmin_lrclk_parents[] = {
	{ .hw = &a9_aud_mst_a_lrclk.hw, },
	{ .hw = &a9_aud_mst_b_lrclk.hw, },
	{ .hw = &a9_aud_mst_c_lrclk.hw, },
	{ .hw = &a9_aud_mst_d_lrclk.hw, },
	{ .hw = &a9_aud_mst_e_lrclk.hw, },
	{ .hw = &a9_aud_mst_f_lrclk.hw, },
	{ .fw_name = "slv_lrclk5", },
};

static u32 a9_aud_tdmin_parents_val_table[] = { 0, 1, 2, 3, 4, 5, 11 };

#define A9_AUD_TDMIN_MUX(_name, _reg, _shift, _parents)			\
static struct clk_regmap a9_aud_##_name = {				\
	.data = &(struct clk_regmap_mux_data) {				\
		.offset = (_reg),					\
		.mask = 0xf,						\
		.shift = (_shift),					\
		.table = a9_aud_tdmin_parents_val_table,		\
		.flags = CLK_MUX_ROUND_CLOSEST,				\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = "aud_" #_name,					\
		.ops = &clk_regmap_mux_ops,				\
		.parent_data = (_parents),				\
		.num_parents = ARRAY_SIZE(_parents),			\
		.flags = CLK_DUTY_CYCLE_PARENT,				\
	},								\
}

#define A9_AUD_TDMIN(_n, _reg)						\
	A9_AUD_TDMIN_MUX(tdmin_##_n##_sclk_sel, _reg, 24,		\
			 a9_aud_tdmin_sclk_parents);			\
	A9_AUD_HW_GATE(tdmin_##_n##_sclk_pre_en, _reg, 31,		\
		       tdmin_##_n##_sclk_sel, CLK_SET_RATE_PARENT);	\
	A9_AUD_HW_GATE(tdmin_##_n##_sclk_post_en, _reg, 30,		\
		       tdmin_##_n##_sclk_pre_en, CLK_SET_RATE_PARENT);	\
	A9_AUD_PHASE(tdmin_##_n##_sclk, _reg, 29,			\
		     tdmin_##_n##_sclk_post_en);			\
	A9_AUD_TDMIN_MUX(tdmin_##_n##_lrclk, _reg, 20,			\
			 a9_aud_tdmin_lrclk_parents)

A9_AUD_TDMIN(a, AUDIO_CLK_TDMIN_A_CTRL);
A9_AUD_TDMIN(b, AUDIO_CLK_TDMIN_B_CTRL);
A9_AUD_TDMIN(c, AUDIO_CLK_TDMIN_C_CTRL);

/*
 * Clock pads. A pad carries one of the master, bit or sample clocks, chosen
 * by the board. The master clock pads have a divider and a gate of their own.
 */
static const struct clk_parent_data a9_aud_mclk_pad_parents[] = {
	{ .hw = &a9_aud_mclk_a.hw, },
	{ .hw = &a9_aud_mclk_b.hw, },
	{ .hw = &a9_aud_mclk_c.hw, },
	{ .hw = &a9_aud_mclk_d.hw, },
	{ .hw = &a9_aud_mclk_e.hw, },
	{ .hw = &a9_aud_mclk_f.hw, },
};

#define A9_AUD_MCLK_PAD(_name, _reg, _shift)				\
static MESON_COMP_SEL(a9_, _name, _reg, (_shift) + 8, 0x7,		\
		      a9_aud_mclk_pad_parents, NULL, 0,			\
		      CLK_SET_RATE_NO_REPARENT);			\
static MESON_COMP_DIV(a9_, _name, _reg, _shift, 8, 0,			\
		      CLK_SET_RATE_PARENT);				\
static MESON_COMP_GATE(a9_, _name, _reg, (_shift) + 15, CLK_SET_RATE_PARENT)

A9_AUD_MCLK_PAD(aud_mclk_pad0, AUDIO_MCLK_PAD_CTRL0, 0);
A9_AUD_MCLK_PAD(aud_mclk_pad1, AUDIO_MCLK_PAD_CTRL0, 16);
A9_AUD_MCLK_PAD(aud_mclk_pad2, AUDIO_MCLK_PAD_CTRL1, 0);

#define A9_AUD_SCLK_PAD(_name, _shift)					\
	A9_AUD_HW_MUX(_name, AUDIO_SCLK_PAD_CTRL0, _shift, 0x7, 0,	\
		      a9_aud_sclk_parents, CLK_SET_RATE_NO_REPARENT)
#define A9_AUD_LRCLK_PAD(_name, _shift)					\
	A9_AUD_HW_MUX(_name, AUDIO_SCLK_PAD_CTRL1, _shift, 0x7, 0,	\
		      a9_aud_lrclk_parents, CLK_SET_RATE_NO_REPARENT)

A9_AUD_SCLK_PAD(sclk_pad0, 0);
A9_AUD_SCLK_PAD(sclk_pad1, 4);
A9_AUD_SCLK_PAD(sclk_pad2, 8);
A9_AUD_SCLK_PAD(sclk_pad3, 16);
A9_AUD_SCLK_PAD(sclk_pad4, 20);
A9_AUD_LRCLK_PAD(lrclk_pad0, 0);
A9_AUD_LRCLK_PAD(lrclk_pad1, 4);
A9_AUD_LRCLK_PAD(lrclk_pad2, 8);
A9_AUD_LRCLK_PAD(lrclk_pad3, 12);
A9_AUD_LRCLK_PAD(lrclk_pad4, 16);

/*
 * The registers of the main audio block answer only while bit 7 is open. The
 * datasheet calls it the gate of an interrupt FIFO counter and does not mention
 * this. The memory arbiter has its registers there too, so make bit 7 the
 * parent of its gate: who takes the arbiter clock then holds both.
 */
static A9_AUD_PCLK(ao_irqfifocnt2,	AUDIO_AO_CLK_GATE_EN0, 7);

static const struct clk_parent_data a9_aud_ao_ddr_arb_parents = {
	.hw = &a9_aud_ao_irqfifocnt2.hw,
};

static MESON_PCLK(a9_aud_ao_ddr_arb, AUDIO_AO_CLK_GATE_EN0, 0,
		  &a9_aud_ao_ddr_arb_parents, 0);
static A9_AUD_PCLK(ao_pdm,	AUDIO_AO_CLK_GATE_EN0, 1);
static A9_AUD_PCLK(ao_toddr_c,	AUDIO_AO_CLK_GATE_EN0, 3);

A9_AUD_COMP(aud_ao_pdm_dclk, AUDIO_AO_CLK_PDMIN_CTRL0, 16);
A9_AUD_COMP(aud_ao_pdm_sysclk, AUDIO_AO_CLK_PDMIN_CTRL1, 16);

static struct clk_hw *a9_audio_hw_clks[] = {
	[CLKID_AUD_PDM]			= &a9_aud_pdm.hw,
	[CLKID_AUD_TDMIN_A]		= &a9_aud_tdmin_a.hw,
	[CLKID_AUD_TDMIN_B]		= &a9_aud_tdmin_b.hw,
	[CLKID_AUD_TDMIN_C]		= &a9_aud_tdmin_c.hw,
	[CLKID_AUD_TDMIN_LB]		= &a9_aud_tdmin_lb.hw,
	[CLKID_AUD_TDMOUT_A]		= &a9_aud_tdmout_a.hw,
	[CLKID_AUD_TDMOUT_B]		= &a9_aud_tdmout_b.hw,
	[CLKID_AUD_TDMOUT_C]		= &a9_aud_tdmout_c.hw,
	[CLKID_AUD_FRDDR_A]		= &a9_aud_frddr_a.hw,
	[CLKID_AUD_FRDDR_B]		= &a9_aud_frddr_b.hw,
	[CLKID_AUD_FRDDR_C]		= &a9_aud_frddr_c.hw,
	[CLKID_AUD_FRDDR_D]		= &a9_aud_frddr_d.hw,
	[CLKID_AUD_TODDR_A]		= &a9_aud_toddr_a.hw,
	[CLKID_AUD_TODDR_B]		= &a9_aud_toddr_b.hw,
	[CLKID_AUD_TODDR_C]		= &a9_aud_toddr_c.hw,
	[CLKID_AUD_TODDR_D]		= &a9_aud_toddr_d.hw,
	[CLKID_AUD_LOOPBACK_A]		= &a9_aud_loopback_a.hw,
	[CLKID_AUD_SPDIFIN]		= &a9_aud_spdifin.hw,
	[CLKID_AUD_SPDIFOUT_A]		= &a9_aud_spdifout_a.hw,
	[CLKID_AUD_SPDIFOUT_B]		= &a9_aud_spdifout_b.hw,
	[CLKID_AUD_RESAMPLE_A]		= &a9_aud_resample_a.hw,
	[CLKID_AUD_RESAMPLE_B]		= &a9_aud_resample_b.hw,
	[CLKID_AUD_LOCKER]		= &a9_aud_locker.hw,
	[CLKID_AUD_EARCTX]		= &a9_aud_earctx.hw,
	[CLKID_AUD_EARCRX]		= &a9_aud_earcrx.hw,
	[CLKID_AUD_PCPD_MON]		= &a9_aud_pcpd_mon.hw,
	[CLKID_AUD_MIXER]		= &a9_aud_mixer.hw,
	[CLKID_AUD_MCLK_A_SEL]		= &a9_aud_mclk_a_sel.hw,
	[CLKID_AUD_MCLK_A_DIV]		= &a9_aud_mclk_a_div.hw,
	[CLKID_AUD_MCLK_A]		= &a9_aud_mclk_a.hw,
	[CLKID_AUD_MCLK_B_SEL]		= &a9_aud_mclk_b_sel.hw,
	[CLKID_AUD_MCLK_B_DIV]		= &a9_aud_mclk_b_div.hw,
	[CLKID_AUD_MCLK_B]		= &a9_aud_mclk_b.hw,
	[CLKID_AUD_MCLK_C_SEL]		= &a9_aud_mclk_c_sel.hw,
	[CLKID_AUD_MCLK_C_DIV]		= &a9_aud_mclk_c_div.hw,
	[CLKID_AUD_MCLK_C]		= &a9_aud_mclk_c.hw,
	[CLKID_AUD_MCLK_D_SEL]		= &a9_aud_mclk_d_sel.hw,
	[CLKID_AUD_MCLK_D_DIV]		= &a9_aud_mclk_d_div.hw,
	[CLKID_AUD_MCLK_D]		= &a9_aud_mclk_d.hw,
	[CLKID_AUD_MCLK_E_SEL]		= &a9_aud_mclk_e_sel.hw,
	[CLKID_AUD_MCLK_E_DIV]		= &a9_aud_mclk_e_div.hw,
	[CLKID_AUD_MCLK_E]		= &a9_aud_mclk_e.hw,
	[CLKID_AUD_MCLK_F_SEL]		= &a9_aud_mclk_f_sel.hw,
	[CLKID_AUD_MCLK_F_DIV]		= &a9_aud_mclk_f_div.hw,
	[CLKID_AUD_MCLK_F]		= &a9_aud_mclk_f.hw,
	[CLKID_AUD_SPDIFOUT_A_CLK_SEL]	= &a9_aud_spdifout_a_clk_sel.hw,
	[CLKID_AUD_SPDIFOUT_A_CLK_DIV]	= &a9_aud_spdifout_a_clk_div.hw,
	[CLKID_AUD_SPDIFOUT_A_CLK]	= &a9_aud_spdifout_a_clk.hw,
	[CLKID_AUD_SPDIFOUT_B_CLK_SEL]	= &a9_aud_spdifout_b_clk_sel.hw,
	[CLKID_AUD_SPDIFOUT_B_CLK_DIV]	= &a9_aud_spdifout_b_clk_div.hw,
	[CLKID_AUD_SPDIFOUT_B_CLK]	= &a9_aud_spdifout_b_clk.hw,
	[CLKID_AUD_MST_A_SCLK_PRE_EN]	= &a9_aud_mst_a_sclk_pre_en.hw,
	[CLKID_AUD_MST_A_SCLK_DIV]	= &a9_aud_mst_a_sclk_div.hw,
	[CLKID_AUD_MST_A_SCLK_POST_EN]	= &a9_aud_mst_a_sclk_post_en.hw,
	[CLKID_AUD_MST_A_SCLK]		= &a9_aud_mst_a_sclk.hw,
	[CLKID_AUD_MST_A_LRCLK_DIV]	= &a9_aud_mst_a_lrclk_div.hw,
	[CLKID_AUD_MST_A_LRCLK]		= &a9_aud_mst_a_lrclk.hw,
	[CLKID_AUD_MST_B_SCLK_PRE_EN]	= &a9_aud_mst_b_sclk_pre_en.hw,
	[CLKID_AUD_MST_B_SCLK_DIV]	= &a9_aud_mst_b_sclk_div.hw,
	[CLKID_AUD_MST_B_SCLK_POST_EN]	= &a9_aud_mst_b_sclk_post_en.hw,
	[CLKID_AUD_MST_B_SCLK]		= &a9_aud_mst_b_sclk.hw,
	[CLKID_AUD_MST_B_LRCLK_DIV]	= &a9_aud_mst_b_lrclk_div.hw,
	[CLKID_AUD_MST_B_LRCLK]		= &a9_aud_mst_b_lrclk.hw,
	[CLKID_AUD_MST_C_SCLK_PRE_EN]	= &a9_aud_mst_c_sclk_pre_en.hw,
	[CLKID_AUD_MST_C_SCLK_DIV]	= &a9_aud_mst_c_sclk_div.hw,
	[CLKID_AUD_MST_C_SCLK_POST_EN]	= &a9_aud_mst_c_sclk_post_en.hw,
	[CLKID_AUD_MST_C_SCLK]		= &a9_aud_mst_c_sclk.hw,
	[CLKID_AUD_MST_C_LRCLK_DIV]	= &a9_aud_mst_c_lrclk_div.hw,
	[CLKID_AUD_MST_C_LRCLK]		= &a9_aud_mst_c_lrclk.hw,
	[CLKID_AUD_MST_D_SCLK_PRE_EN]	= &a9_aud_mst_d_sclk_pre_en.hw,
	[CLKID_AUD_MST_D_SCLK_DIV]	= &a9_aud_mst_d_sclk_div.hw,
	[CLKID_AUD_MST_D_SCLK_POST_EN]	= &a9_aud_mst_d_sclk_post_en.hw,
	[CLKID_AUD_MST_D_SCLK]		= &a9_aud_mst_d_sclk.hw,
	[CLKID_AUD_MST_D_LRCLK_DIV]	= &a9_aud_mst_d_lrclk_div.hw,
	[CLKID_AUD_MST_D_LRCLK]		= &a9_aud_mst_d_lrclk.hw,
	[CLKID_AUD_MST_E_SCLK_PRE_EN]	= &a9_aud_mst_e_sclk_pre_en.hw,
	[CLKID_AUD_MST_E_SCLK_DIV]	= &a9_aud_mst_e_sclk_div.hw,
	[CLKID_AUD_MST_E_SCLK_POST_EN]	= &a9_aud_mst_e_sclk_post_en.hw,
	[CLKID_AUD_MST_E_SCLK]		= &a9_aud_mst_e_sclk.hw,
	[CLKID_AUD_MST_E_LRCLK_DIV]	= &a9_aud_mst_e_lrclk_div.hw,
	[CLKID_AUD_MST_E_LRCLK]		= &a9_aud_mst_e_lrclk.hw,
	[CLKID_AUD_MST_F_SCLK_PRE_EN]	= &a9_aud_mst_f_sclk_pre_en.hw,
	[CLKID_AUD_MST_F_SCLK_DIV]	= &a9_aud_mst_f_sclk_div.hw,
	[CLKID_AUD_MST_F_SCLK_POST_EN]	= &a9_aud_mst_f_sclk_post_en.hw,
	[CLKID_AUD_MST_F_SCLK]		= &a9_aud_mst_f_sclk.hw,
	[CLKID_AUD_MST_F_LRCLK_DIV]	= &a9_aud_mst_f_lrclk_div.hw,
	[CLKID_AUD_MST_F_LRCLK]		= &a9_aud_mst_f_lrclk.hw,
	[CLKID_AUD_TDMOUT_A_SCLK_SEL]	= &a9_aud_tdmout_a_sclk_sel.hw,
	[CLKID_AUD_TDMOUT_A_SCLK_PRE_EN]	= &a9_aud_tdmout_a_sclk_pre_en.hw,
	[CLKID_AUD_TDMOUT_A_SCLK_POST_EN]	= &a9_aud_tdmout_a_sclk_post_en.hw,
	[CLKID_AUD_TDMOUT_A_SCLK]	= &a9_aud_tdmout_a_sclk.hw,
	[CLKID_AUD_TDMOUT_A_LRCLK]	= &a9_aud_tdmout_a_lrclk.hw,
	[CLKID_AUD_TDMOUT_B_SCLK_SEL]	= &a9_aud_tdmout_b_sclk_sel.hw,
	[CLKID_AUD_TDMOUT_B_SCLK_PRE_EN]	= &a9_aud_tdmout_b_sclk_pre_en.hw,
	[CLKID_AUD_TDMOUT_B_SCLK_POST_EN]	= &a9_aud_tdmout_b_sclk_post_en.hw,
	[CLKID_AUD_TDMOUT_B_SCLK]	= &a9_aud_tdmout_b_sclk.hw,
	[CLKID_AUD_TDMOUT_B_LRCLK]	= &a9_aud_tdmout_b_lrclk.hw,
	[CLKID_AUD_TDMOUT_C_SCLK_SEL]	= &a9_aud_tdmout_c_sclk_sel.hw,
	[CLKID_AUD_TDMOUT_C_SCLK_PRE_EN]	= &a9_aud_tdmout_c_sclk_pre_en.hw,
	[CLKID_AUD_TDMOUT_C_SCLK_POST_EN]	= &a9_aud_tdmout_c_sclk_post_en.hw,
	[CLKID_AUD_TDMOUT_C_SCLK]	= &a9_aud_tdmout_c_sclk.hw,
	[CLKID_AUD_TDMOUT_C_LRCLK]	= &a9_aud_tdmout_c_lrclk.hw,
	[CLKID_AUD_MCLK_PAD0_SEL]	= &a9_aud_mclk_pad0_sel.hw,
	[CLKID_AUD_MCLK_PAD0_DIV]	= &a9_aud_mclk_pad0_div.hw,
	[CLKID_AUD_MCLK_PAD0]		= &a9_aud_mclk_pad0.hw,
	[CLKID_AUD_MCLK_PAD1_SEL]	= &a9_aud_mclk_pad1_sel.hw,
	[CLKID_AUD_MCLK_PAD1_DIV]	= &a9_aud_mclk_pad1_div.hw,
	[CLKID_AUD_MCLK_PAD1]		= &a9_aud_mclk_pad1.hw,
	[CLKID_AUD_MCLK_PAD2_SEL]	= &a9_aud_mclk_pad2_sel.hw,
	[CLKID_AUD_MCLK_PAD2_DIV]	= &a9_aud_mclk_pad2_div.hw,
	[CLKID_AUD_MCLK_PAD2]		= &a9_aud_mclk_pad2.hw,
	[CLKID_AUD_SCLK_PAD0]		= &a9_aud_sclk_pad0.hw,
	[CLKID_AUD_SCLK_PAD1]		= &a9_aud_sclk_pad1.hw,
	[CLKID_AUD_SCLK_PAD2]		= &a9_aud_sclk_pad2.hw,
	[CLKID_AUD_SCLK_PAD3]		= &a9_aud_sclk_pad3.hw,
	[CLKID_AUD_SCLK_PAD4]		= &a9_aud_sclk_pad4.hw,
	[CLKID_AUD_LRCLK_PAD0]		= &a9_aud_lrclk_pad0.hw,
	[CLKID_AUD_LRCLK_PAD1]		= &a9_aud_lrclk_pad1.hw,
	[CLKID_AUD_LRCLK_PAD2]		= &a9_aud_lrclk_pad2.hw,
	[CLKID_AUD_LRCLK_PAD3]		= &a9_aud_lrclk_pad3.hw,
	[CLKID_AUD_LRCLK_PAD4]		= &a9_aud_lrclk_pad4.hw,
	[CLKID_AUD_TDMIN_A_SCLK_SEL]	= &a9_aud_tdmin_a_sclk_sel.hw,
	[CLKID_AUD_TDMIN_A_SCLK_PRE_EN]	= &a9_aud_tdmin_a_sclk_pre_en.hw,
	[CLKID_AUD_TDMIN_A_SCLK_POST_EN]	= &a9_aud_tdmin_a_sclk_post_en.hw,
	[CLKID_AUD_TDMIN_A_SCLK]	= &a9_aud_tdmin_a_sclk.hw,
	[CLKID_AUD_TDMIN_A_LRCLK]	= &a9_aud_tdmin_a_lrclk.hw,
	[CLKID_AUD_TDMIN_B_SCLK_SEL]	= &a9_aud_tdmin_b_sclk_sel.hw,
	[CLKID_AUD_TDMIN_B_SCLK_PRE_EN]	= &a9_aud_tdmin_b_sclk_pre_en.hw,
	[CLKID_AUD_TDMIN_B_SCLK_POST_EN]	= &a9_aud_tdmin_b_sclk_post_en.hw,
	[CLKID_AUD_TDMIN_B_SCLK]	= &a9_aud_tdmin_b_sclk.hw,
	[CLKID_AUD_TDMIN_B_LRCLK]	= &a9_aud_tdmin_b_lrclk.hw,
	[CLKID_AUD_TDMIN_C_SCLK_SEL]	= &a9_aud_tdmin_c_sclk_sel.hw,
	[CLKID_AUD_TDMIN_C_SCLK_PRE_EN]	= &a9_aud_tdmin_c_sclk_pre_en.hw,
	[CLKID_AUD_TDMIN_C_SCLK_POST_EN]	= &a9_aud_tdmin_c_sclk_post_en.hw,
	[CLKID_AUD_TDMIN_C_SCLK]	= &a9_aud_tdmin_c_sclk.hw,
	[CLKID_AUD_TDMIN_C_LRCLK]	= &a9_aud_tdmin_c_lrclk.hw,
};

static struct clk_hw *a9_audio_ao_hw_clks[] = {
	[CLKID_AUD_AO_DDR_ARB]		= &a9_aud_ao_ddr_arb.hw,
	[CLKID_AUD_AO_PDM]		= &a9_aud_ao_pdm.hw,
	[CLKID_AUD_AO_TODDR_C]		= &a9_aud_ao_toddr_c.hw,
	[CLKID_AUD_AO_PDM_DCLK_SEL]	= &a9_aud_ao_pdm_dclk_sel.hw,
	[CLKID_AUD_AO_PDM_DCLK_DIV]	= &a9_aud_ao_pdm_dclk_div.hw,
	[CLKID_AUD_AO_PDM_DCLK]		= &a9_aud_ao_pdm_dclk.hw,
	[CLKID_AUD_AO_PDM_SYSCLK_SEL]	= &a9_aud_ao_pdm_sysclk_sel.hw,
	[CLKID_AUD_AO_PDM_SYSCLK_DIV]	= &a9_aud_ao_pdm_sysclk_div.hw,
	[CLKID_AUD_AO_PDM_SYSCLK]	= &a9_aud_ao_pdm_sysclk.hw,
	[CLKID_AUD_AO_IRQFIFOCNT2]	= &a9_aud_ao_irqfifocnt2.hw,
};

struct a9_audio_clkc_data {
	struct meson_clk_hw_data hw_clks;
	const char *rst_drvname;
	/* offset of the second region, 0 if there is none */
	unsigned int pad_base;
	/* clock of its registers besides pclk, NULL if there is none */
	const char *reg_clk;
	/* gates of the first register to open once and leave open */
	u32 gate_en0;
};

/*
 * The clock pads sit behind the FIFOs and formatters, which have drivers of
 * their own. Join the two regions, as a regmap clock knows only one map.
 */
struct a9_audio_regs {
	void __iomem *base;
	void __iomem *pads;
	unsigned int size;
	unsigned int pad_base;
	unsigned int pad_size;
};

static void __iomem *a9_audio_reg_addr(struct a9_audio_regs *regs,
				       unsigned int reg)
{
	if (reg < regs->size)
		return regs->base + reg;

	if (regs->pads && reg >= regs->pad_base &&
	    reg - regs->pad_base < regs->pad_size)
		return regs->pads + reg - regs->pad_base;

	return NULL;
}

static int a9_audio_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	void __iomem *addr = a9_audio_reg_addr(context, reg);

	if (!addr)
		return -EINVAL;

	*val = readl(addr);

	return 0;
}

static int a9_audio_reg_write(void *context, unsigned int reg, unsigned int val)
{
	void __iomem *addr = a9_audio_reg_addr(context, reg);

	if (!addr)
		return -EINVAL;

	writel(val, addr);

	return 0;
}

static struct regmap *a9_audio_regmap_init(struct platform_device *pdev,
					   unsigned int pad_base)
{
	struct regmap_config cfg = {
		.reg_bits	= 32,
		.val_bits	= 32,
		.reg_stride	= 4,
		.reg_read	= a9_audio_reg_read,
		.reg_write	= a9_audio_reg_write,
		.fast_io	= true,
	};
	struct device *dev = &pdev->dev;
	struct a9_audio_regs *regs;
	struct resource *res;

	regs = devm_kzalloc(dev, sizeof(*regs), GFP_KERNEL);
	if (!regs)
		return ERR_PTR(-ENOMEM);

	regs->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(regs->base))
		return ERR_CAST(regs->base);

	regs->size = resource_size(res);
	cfg.max_register = regs->size - cfg.reg_stride;

	if (pad_base) {
		regs->pads = devm_platform_get_and_ioremap_resource(pdev, 1, &res);
		if (IS_ERR(regs->pads))
			return ERR_CAST(regs->pads);

		regs->pad_base = pad_base;
		regs->pad_size = resource_size(res);
		cfg.max_register = pad_base + regs->pad_size - cfg.reg_stride;
	}

	return devm_regmap_init(dev, NULL, regs, &cfg);
}

static int a9_audio_clkc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct a9_audio_clkc_data *data;
	struct auxiliary_device *auxdev;
	struct regmap *map;
	struct clk *clk;
	unsigned int i;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	map = a9_audio_regmap_init(pdev, data->pad_base);
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map), "failed to init regmap\n");

	/* The registers of the whole subsystem need this clock */
	clk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get pclk\n");

	/*
	 * The register clock comes from the always-on controller. An access to
	 * the main one without it hangs the bus, so never let go of it.
	 */
	if (data->reg_clk) {
		clk = devm_clk_get_enabled(dev, data->reg_clk);
		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk),
					     "failed to get %s\n",
					     data->reg_clk);
	}

	/*
	 * Both controllers share a reset line, which Amlogic's driver does not
	 * use. Leave it alone too.
	 */
	if (data->gate_en0) {
		ret = regmap_set_bits(map, AUDIO_CLK_GATE_EN0, data->gate_en0);
		if (ret)
			return ret;
	}

	for (i = 0; i < data->hw_clks.num; i++) {
		struct clk_hw *hw = data->hw_clks.hws[i];
		const char *name = hw->init->name;

		ret = devm_clk_hw_register(dev, hw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register clock %s\n",
					     name);
	}

	ret = devm_of_clk_add_hw_provider(dev, meson_clk_hw_get,
					  (void *)&data->hw_clks);
	if (ret)
		return ret;

	auxdev = __devm_auxiliary_device_create(dev, dev->driver->name,
						data->rst_drvname, NULL, 0);
	if (!auxdev)
		return -ENODEV;

	return 0;
}

static const struct a9_audio_clkc_data a9_audio_clkc_data = {
	.hw_clks = {
		.hws = a9_audio_hw_clks,
		.num = ARRAY_SIZE(a9_audio_hw_clks),
	},
	.rst_drvname = "rst-a9",
	.reg_clk = "regs",
	.pad_base = AUDIO_PAD_BASE,
	/*
	 * The arbiter's gate is in the always-on controller. Amlogic's driver
	 * opens the arbiter bit of older SoCs here too, so do the same.
	 */
	.gate_en0 = AUDIO_CLK_GATE_EN0_DDR_ARB,
};

static const struct a9_audio_clkc_data a9_audio_ao_clkc_data = {
	.hw_clks = {
		.hws = a9_audio_ao_hw_clks,
		.num = ARRAY_SIZE(a9_audio_ao_hw_clks),
	},
	.rst_drvname = "rst-a9-ao",
};

static const struct of_device_id a9_audio_clkc_match_table[] = {
	{
		.compatible = "amlogic,a9-audio-clkc",
		.data = &a9_audio_clkc_data,
	}, {
		.compatible = "amlogic,a9-audio-ao-clkc",
		.data = &a9_audio_ao_clkc_data,
	},
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, a9_audio_clkc_match_table);

static struct platform_driver a9_audio_clkc_driver = {
	.probe		= a9_audio_clkc_probe,
	.driver		= {
		.name	= "a9-audio-clkc",
		.of_match_table = a9_audio_clkc_match_table,
	},
};
module_platform_driver(a9_audio_clkc_driver);

MODULE_DESCRIPTION("Amlogic A9 Audio Clock Controller driver");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("CLK_MESON");
