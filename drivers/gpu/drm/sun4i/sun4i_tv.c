// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2015 Free Electrons
 * Copyright (C) 2015 NextThing Co
 *
 * Maxime Ripard <maxime.ripard@free-electrons.com>
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_encoder.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#include "sun4i_crtc.h"
#include "sun4i_drv.h"
#include "sunxi_engine.h"

#define SUN4I_TVE_EN_REG		0x000
#define SUN4I_TVE_EN_DAC_MAP_MASK		GENMASK(19, 4)
#define SUN4I_TVE_EN_DAC_MAP(dac, out)		(((out) & 0xf) << (dac + 1) * 4)
#define SUN4I_TVE_EN_ENABLE			BIT(0)

#define SUN4I_TVE_CFG0_REG		0x004
#define SUN4I_TVE_CFG0_DAC_CONTROL_54M		BIT(26)
#define SUN4I_TVE_CFG0_CORE_DATAPATH_54M	BIT(25)
#define SUN4I_TVE_CFG0_CORE_CONTROL_54M		BIT(24)
#define SUN4I_TVE_CFG0_YC_EN			BIT(17)
#define SUN4I_TVE_CFG0_COMP_EN			BIT(16)
#define SUN4I_TVE_CFG0_RES(x)			((x) & 0xf)
#define SUN4I_TVE_CFG0_RES_480i			SUN4I_TVE_CFG0_RES(0)
#define SUN4I_TVE_CFG0_RES_576i			SUN4I_TVE_CFG0_RES(1)

#define SUN4I_TVE_DAC0_REG		0x008
#define SUN4I_TVE_DAC0_CLOCK_INVERT		BIT(24)
#define SUN4I_TVE_DAC0_LUMA(x)			(((x) & 3) << 20)
#define SUN4I_TVE_DAC0_LUMA_0_4			SUN4I_TVE_DAC0_LUMA(3)
#define SUN4I_TVE_DAC0_CHROMA(x)		(((x) & 3) << 18)
#define SUN4I_TVE_DAC0_CHROMA_0_75		SUN4I_TVE_DAC0_CHROMA(3)
#define SUN4I_TVE_DAC0_INTERNAL_DAC(x)		(((x) & 3) << 16)
#define SUN4I_TVE_DAC0_INTERNAL_DAC_37_5_OHMS	SUN4I_TVE_DAC0_INTERNAL_DAC(3)
#define SUN4I_TVE_DAC0_DAC_EN(dac)		BIT(dac)

#define SUN4I_TVE_NOTCH_REG		0x00c
#define SUN4I_TVE_NOTCH_DAC0_TO_DAC_DLY(dac, x)	((4 - (x)) << (dac * 3))

#define SUN4I_TVE_CHROMA_FREQ_REG	0x010

#define SUN4I_TVE_PORCH_REG		0x014
#define SUN4I_TVE_PORCH_BACK(x)			((x) << 16)
#define SUN4I_TVE_PORCH_FRONT(x)		(x)

#define SUN4I_TVE_LINE_REG		0x01c
#define SUN4I_TVE_LINE_FIRST(x)			((x) << 16)
#define SUN4I_TVE_LINE_NUMBER(x)		(x)

#define SUN4I_TVE_LEVEL_REG		0x020
#define SUN4I_TVE_LEVEL_BLANK(x)		((x) << 16)
#define SUN4I_TVE_LEVEL_BLACK(x)		(x)

#define SUN4I_TVE_DAC1_REG		0x024
#define SUN4I_TVE_DAC1_AMPLITUDE(dac, x)	((x) << (dac * 8))

#define SUN4I_TVE_DETECT_STA_REG	0x038
#define SUN4I_TVE_DETECT_STA_DAC(dac)		BIT((dac * 8))
#define SUN4I_TVE_DETECT_STA_UNCONNECTED		0
#define SUN4I_TVE_DETECT_STA_CONNECTED			1
#define SUN4I_TVE_DETECT_STA_GROUND			2

#define SUN4I_TVE_CB_CR_LVL_REG		0x10c
#define SUN4I_TVE_CB_CR_LVL_CR_BURST(x)		((x) << 8)
#define SUN4I_TVE_CB_CR_LVL_CB_BURST(x)		(x)

#define SUN4I_TVE_TINT_BURST_PHASE_REG	0x110
#define SUN4I_TVE_TINT_BURST_PHASE_CHROMA(x)	(x)

#define SUN4I_TVE_BURST_WIDTH_REG	0x114
#define SUN4I_TVE_BURST_WIDTH_BREEZEWAY(x)	((x) << 16)
#define SUN4I_TVE_BURST_WIDTH_BURST_WIDTH(x)	((x) << 8)
#define SUN4I_TVE_BURST_WIDTH_HSYNC_WIDTH(x)	(x)

#define SUN4I_TVE_CB_CR_GAIN_REG	0x118
#define SUN4I_TVE_CB_CR_GAIN_CR(x)		((x) << 8)
#define SUN4I_TVE_CB_CR_GAIN_CB(x)		(x)

#define SUN4I_TVE_SYNC_VBI_REG		0x11c
#define SUN4I_TVE_SYNC_VBI_SYNC(x)		((x) << 16)
#define SUN4I_TVE_SYNC_VBI_VBLANK(x)		(x)

#define SUN4I_TVE_ACTIVE_LINE_REG	0x124
#define SUN4I_TVE_ACTIVE_LINE(x)		(x)

#define SUN4I_TVE_CHROMA_REG		0x128
#define SUN4I_TVE_CHROMA_COMP_GAIN(x)		((x) & 3)
#define SUN4I_TVE_CHROMA_COMP_GAIN_50		SUN4I_TVE_CHROMA_COMP_GAIN(2)

#define SUN4I_TVE_12C_REG		0x12c
#define SUN4I_TVE_12C_NOTCH_WIDTH_WIDE		BIT(8)
#define SUN4I_TVE_12C_COMP_YUV_EN		BIT(0)

#define SUN4I_TVE_RESYNC_REG		0x130
#define SUN4I_TVE_RESYNC_FIELD			BIT(31)
#define SUN4I_TVE_RESYNC_LINE(x)		((x) << 16)
#define SUN4I_TVE_RESYNC_PIXEL(x)		(x)

#define SUN4I_TVE_SLAVE_REG		0x134

#define SUN4I_TVE_WSS_DATA2_REG		0x244

/*
 * H3 encoder registers beyond the A10 set, named by their offset as in the
 * BSP (de_tvec.h): the DAC level (0x300), the DAC calibration word and its
 * trigger bits (0x304), its measured error (0x308) and PAL's 0x3a0.
 */
#define SUN8I_TVE_EN_CLOCK_GATE			BIT(31)
#define SUN8I_TVE_DAC0_EN			BIT(0)
#define SUN8I_TVE_AUTO_DETECT_EN_REG	0x030
#define SUN8I_TVE_DAC_LEVEL_REG		0x300
#define SUN8I_TVE_DAC_LEVEL_FORCE		BIT(0)
#define SUN8I_TVE_DAC_CALI_REG		0x304
#define SUN8I_TVE_DAC_CALI_START		BIT(0)
#define SUN8I_TVE_DAC_CALI_ENABLE		BIT(4)
#define SUN8I_TVE_DAC_CALI(err)			((err) << 16 | 0xc << 8)
#define SUN8I_TVE_DAC_CALI_ERR_REG	0x308
#define SUN8I_TVE_DAC_CALI_ERR(v)		(((v) >> 16) & 0x3ff)
#define SUN8I_TVE_DAC_CALI_ERR_POSITIVE		BIT(9)
#define SUN8I_TVE_MAX_REG		0x3fc

struct color_gains {
	u16	cb;
	u16	cr;
};

struct burst_levels {
	u16	cb;
	u16	cr;
};

struct video_levels {
	u16	black;
	u16	blank;
};

struct resync_parameters {
	bool	field;
	u16	line;
	u16	pixel;
};

struct tv_mode {
	char		*name;

	unsigned int	tv_mode;

	u32		mode;
	u32		chroma_freq;
	u16		back_porch;
	u16		front_porch;
	u16		vblank_level;

	bool		yc_en;
	bool		dac3_en;
	bool		dac_bit25_en;

	const struct color_gains	*color_gains;
	const struct burst_levels	*burst_levels;
	const struct video_levels	*video_levels;
	const struct resync_parameters	*resync_params;
};

struct sun4i_tv;

/*
 * Per-SoC encoder programming. setup() loads everything for the mode but
 * the output enable, open() and close() switch the output.
 */
struct sun4i_tv_variant {
	unsigned int	max_register;
	bool		progressive_feed;
	void		(*init)(struct sun4i_tv *tv);
	void		(*setup)(struct sun4i_tv *tv,
				 const struct drm_display_mode *mode,
				 unsigned int tv_mode);
	void		(*open)(struct sun4i_tv *tv);
	void		(*close)(struct sun4i_tv *tv);
};

struct sun4i_tv {
	struct drm_connector	connector;
	struct drm_encoder	encoder;

	struct clk		*clk;
	struct regmap		*regs;
	struct reset_control	*reset;

	struct sun4i_drv	*drv;
	const struct sun4i_tv_variant	*variant;
};

static const struct video_levels ntsc_video_levels = {
	.black = 282,	.blank = 240,
};

static const struct video_levels pal_video_levels = {
	.black = 252,	.blank = 252,
};

static const struct burst_levels ntsc_burst_levels = {
	.cb = 79,	.cr = 0,
};

static const struct burst_levels pal_burst_levels = {
	.cb = 40,	.cr = 40,
};

static const struct color_gains ntsc_color_gains = {
	.cb = 160,	.cr = 160,
};

static const struct color_gains pal_color_gains = {
	.cb = 224,	.cr = 224,
};

static const struct resync_parameters ntsc_resync_parameters = {
	.field = false,	.line = 14,	.pixel = 12,
};

static const struct resync_parameters pal_resync_parameters = {
	.field = true,	.line = 13,	.pixel = 12,
};

static const struct tv_mode tv_modes[] = {
	{
		.tv_mode	= DRM_MODE_TV_MODE_NTSC,
		.mode		= SUN4I_TVE_CFG0_RES_480i,
		.chroma_freq	= 0x21f07c1f,
		.yc_en		= true,
		.dac3_en	= true,
		.dac_bit25_en	= true,

		.back_porch	= 118,
		.front_porch	= 32,

		.vblank_level	= 240,

		.color_gains	= &ntsc_color_gains,
		.burst_levels	= &ntsc_burst_levels,
		.video_levels	= &ntsc_video_levels,
		.resync_params	= &ntsc_resync_parameters,
	},
	{
		.tv_mode	= DRM_MODE_TV_MODE_PAL,
		.mode		= SUN4I_TVE_CFG0_RES_576i,
		.chroma_freq	= 0x2a098acb,

		.back_porch	= 138,
		.front_porch	= 24,

		.vblank_level	= 252,

		.color_gains	= &pal_color_gains,
		.burst_levels	= &pal_burst_levels,
		.video_levels	= &pal_video_levels,
		.resync_params	= &pal_resync_parameters,
	},
};

static inline struct sun4i_tv *
drm_encoder_to_sun4i_tv(struct drm_encoder *encoder)
{
	return container_of(encoder, struct sun4i_tv,
			    encoder);
}

static const struct tv_mode *
sun4i_tv_find_tv_by_mode(unsigned int mode)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(tv_modes); i++) {
		const struct tv_mode *tv_mode = &tv_modes[i];

		if (tv_mode->tv_mode == mode)
			return tv_mode;
	}

	return NULL;
}

static void sun4i_tv_a10_close(struct sun4i_tv *tv)
{
	regmap_update_bits(tv->regs, SUN4I_TVE_EN_REG,
			   SUN4I_TVE_EN_ENABLE,
			   0);
}

static void sun4i_tv_a10_open(struct sun4i_tv *tv)
{
	regmap_update_bits(tv->regs, SUN4I_TVE_EN_REG,
			   SUN4I_TVE_EN_ENABLE,
			   SUN4I_TVE_EN_ENABLE);
}

static void sun4i_tv_a10_setup(struct sun4i_tv *tv,
			       const struct drm_display_mode *mode,
			       unsigned int mode_id)
{
	const struct tv_mode *tv_mode = sun4i_tv_find_tv_by_mode(mode_id);

	/* Enable and map the DAC to the output */
	regmap_update_bits(tv->regs, SUN4I_TVE_EN_REG,
			   SUN4I_TVE_EN_DAC_MAP_MASK,
			   SUN4I_TVE_EN_DAC_MAP(0, 1) |
			   SUN4I_TVE_EN_DAC_MAP(1, 2) |
			   SUN4I_TVE_EN_DAC_MAP(2, 3) |
			   SUN4I_TVE_EN_DAC_MAP(3, 4));

	/* Set PAL settings */
	regmap_write(tv->regs, SUN4I_TVE_CFG0_REG,
		     tv_mode->mode |
		     (tv_mode->yc_en ? SUN4I_TVE_CFG0_YC_EN : 0) |
		     SUN4I_TVE_CFG0_COMP_EN |
		     SUN4I_TVE_CFG0_DAC_CONTROL_54M |
		     SUN4I_TVE_CFG0_CORE_DATAPATH_54M |
		     SUN4I_TVE_CFG0_CORE_CONTROL_54M);

	/* Configure the DAC for a composite output */
	regmap_write(tv->regs, SUN4I_TVE_DAC0_REG,
		     SUN4I_TVE_DAC0_DAC_EN(0) |
		     (tv_mode->dac3_en ? SUN4I_TVE_DAC0_DAC_EN(3) : 0) |
		     SUN4I_TVE_DAC0_INTERNAL_DAC_37_5_OHMS |
		     SUN4I_TVE_DAC0_CHROMA_0_75 |
		     SUN4I_TVE_DAC0_LUMA_0_4 |
		     SUN4I_TVE_DAC0_CLOCK_INVERT |
		     (tv_mode->dac_bit25_en ? BIT(25) : 0) |
		     BIT(30));

	/* Configure the sample delay between DAC0 and the other DAC */
	regmap_write(tv->regs, SUN4I_TVE_NOTCH_REG,
		     SUN4I_TVE_NOTCH_DAC0_TO_DAC_DLY(1, 0) |
		     SUN4I_TVE_NOTCH_DAC0_TO_DAC_DLY(2, 0));

	regmap_write(tv->regs, SUN4I_TVE_CHROMA_FREQ_REG,
		     tv_mode->chroma_freq);

	/* Set the front and back porch */
	regmap_write(tv->regs, SUN4I_TVE_PORCH_REG,
		     SUN4I_TVE_PORCH_BACK(tv_mode->back_porch) |
		     SUN4I_TVE_PORCH_FRONT(tv_mode->front_porch));

	/* Set the lines setup */
	regmap_write(tv->regs, SUN4I_TVE_LINE_REG,
		     SUN4I_TVE_LINE_FIRST(22) |
		     SUN4I_TVE_LINE_NUMBER(mode->vtotal));

	regmap_write(tv->regs, SUN4I_TVE_LEVEL_REG,
		     SUN4I_TVE_LEVEL_BLANK(tv_mode->video_levels->blank) |
		     SUN4I_TVE_LEVEL_BLACK(tv_mode->video_levels->black));

	regmap_write(tv->regs, SUN4I_TVE_DAC1_REG,
		     SUN4I_TVE_DAC1_AMPLITUDE(0, 0x18) |
		     SUN4I_TVE_DAC1_AMPLITUDE(1, 0x18) |
		     SUN4I_TVE_DAC1_AMPLITUDE(2, 0x18) |
		     SUN4I_TVE_DAC1_AMPLITUDE(3, 0x18));

	regmap_write(tv->regs, SUN4I_TVE_CB_CR_LVL_REG,
		     SUN4I_TVE_CB_CR_LVL_CB_BURST(tv_mode->burst_levels->cb) |
		     SUN4I_TVE_CB_CR_LVL_CR_BURST(tv_mode->burst_levels->cr));

	/* Set burst width for a composite output */
	regmap_write(tv->regs, SUN4I_TVE_BURST_WIDTH_REG,
		     SUN4I_TVE_BURST_WIDTH_HSYNC_WIDTH(126) |
		     SUN4I_TVE_BURST_WIDTH_BURST_WIDTH(68) |
		     SUN4I_TVE_BURST_WIDTH_BREEZEWAY(22));

	regmap_write(tv->regs, SUN4I_TVE_CB_CR_GAIN_REG,
		     SUN4I_TVE_CB_CR_GAIN_CB(tv_mode->color_gains->cb) |
		     SUN4I_TVE_CB_CR_GAIN_CR(tv_mode->color_gains->cr));

	regmap_write(tv->regs, SUN4I_TVE_SYNC_VBI_REG,
		     SUN4I_TVE_SYNC_VBI_SYNC(0x10) |
		     SUN4I_TVE_SYNC_VBI_VBLANK(tv_mode->vblank_level));

	regmap_write(tv->regs, SUN4I_TVE_ACTIVE_LINE_REG,
		     SUN4I_TVE_ACTIVE_LINE(1440));

	/* Set composite chroma gain to 50 % */
	regmap_write(tv->regs, SUN4I_TVE_CHROMA_REG,
		     SUN4I_TVE_CHROMA_COMP_GAIN_50);

	regmap_write(tv->regs, SUN4I_TVE_12C_REG,
		     SUN4I_TVE_12C_COMP_YUV_EN |
		     SUN4I_TVE_12C_NOTCH_WIDTH_WIDE);

	regmap_write(tv->regs, SUN4I_TVE_RESYNC_REG,
		     SUN4I_TVE_RESYNC_PIXEL(tv_mode->resync_params->pixel) |
		     SUN4I_TVE_RESYNC_LINE(tv_mode->resync_params->line) |
		     (tv_mode->resync_params->field ?
		      SUN4I_TVE_RESYNC_FIELD : 0));

	regmap_write(tv->regs, SUN4I_TVE_SLAVE_REG, 0);
}

static const struct sun4i_tv_variant sun4i_a10_tv_variant = {
	.max_register	= SUN4I_TVE_WSS_DATA2_REG,
	.setup		= sun4i_tv_a10_setup,
	.open		= sun4i_tv_a10_open,
	.close		= sun4i_tv_a10_close,
};

/*
 * The H3 encoder, programmed as the Allwinner BSP's de_tve_sun8iw7.c does.
 * Its DAC, notch, chroma and resync registers differ from the A10's, so the
 * A10 tables above do not apply.
 */
struct sun8i_tve_reg {
	u16	reg;
	u32	val;
};

static const struct sun8i_tve_reg sun8i_h3_tve_ntsc[] = {
	{ 0x000, 0x00000300 }, { 0x004, 0x07070000 }, { 0x00c, 0x30001400 },
	{ 0x010, 0x21f07c1f }, { 0x014, 0x00760020 }, { 0x018, 0x00000016 },
	{ 0x01c, 0x0016020d }, { 0x020, 0x00f0011a }, { 0x100, 0x00000001 },
	{ 0x104, 0x00000000 }, { 0x108, 0x00000002 }, { 0x10c, 0x0000004f },
	{ 0x110, 0x00000000 }, { 0x114, 0x0016447e }, { 0x118, 0x0000a0a0 },
	{ 0x11c, 0x001000f0 }, { 0x120, 0x01e80320 }, { 0x124, 0x000005a0 },
	{ 0x128, 0x00010000 }, { 0x12c, 0x00000101 }, { 0x130, 0x20050368 },
	{ 0x134, 0x00000000 }, { 0x138, 0x00000000 }, { 0x13c, 0x00000000 },
};

static const struct sun8i_tve_reg sun8i_h3_tve_pal[] = {
	{ 0x000, 0x00000300 }, { 0x004, 0x07070001 }, { 0x00c, 0x30001400 },
	{ 0x010, 0x2a098acb }, { 0x014, 0x008a0018 }, { 0x018, 0x00000016 },
	{ 0x01c, 0x00160271 }, { 0x020, 0x00fc00fc }, { 0x100, 0x00000000 },
	{ 0x104, 0x00000001 }, { 0x108, 0x00000005 }, { 0x10c, 0x00002929 },
	{ 0x110, 0x00000000 }, { 0x114, 0x0016447e }, { 0x118, 0x0000a8a8 },
	{ 0x11c, 0x001000fc }, { 0x120, 0x01e80320 }, { 0x124, 0x000005a0 },
	{ 0x128, 0x00010000 }, { 0x12c, 0x00000101 }, { 0x130, 0x2005000a },
	{ 0x134, 0x00000000 }, { 0x138, 0x00000000 }, { 0x13c, 0x00000000 },
	{ 0x3a0, 0x00030001 },
};

/* The BSP's DAC level for a zero board offset: 784 * 1100 / 1030 */
#define SUN8I_H3_TVE_DAC_LEVEL		837
#define SUN8I_H3_TVE_DAC_SETUP		0x433e12b1

static int sun8i_tve_cali_err(u32 v)
{
	return (v & SUN8I_TVE_DAC_CALI_ERR_POSITIVE) ? (v & 0x1ff) : -(v & 0x1ff);
}

/*
 * DAC auto-calibration (tve_low_dac_auto_cali): measure the DAC error three
 * times, keep the reading closest to the other two, and load it unless it
 * is 100 or more away from the eFuse's value. The eFuse value is taken as 0,
 * which is what the BSP gets from a blank eFuse.
 */
static void sun8i_tve_dac_calibrate(struct sun4i_tv *tv)
{
	int err[3], d01, d12, d20, best;
	unsigned int i, v;
	u32 word;

	regmap_write(tv->regs, SUN4I_TVE_EN_REG, SUN8I_TVE_EN_CLOCK_GATE | 0x300);
	regmap_write(tv->regs, SUN8I_TVE_AUTO_DETECT_EN_REG, 0);
	regmap_write(tv->regs, SUN4I_TVE_DAC0_REG, SUN8I_H3_TVE_DAC_SETUP);
	regmap_write(tv->regs, SUN8I_TVE_DAC_CALI_REG, SUN8I_TVE_DAC_CALI(0));
	regmap_set_bits(tv->regs, SUN8I_TVE_DAC_LEVEL_REG,
			SUN8I_TVE_DAC_LEVEL_FORCE);

	for (i = 0; i < 3; i++) {
		regmap_set_bits(tv->regs, SUN8I_TVE_DAC_CALI_REG,
				SUN8I_TVE_DAC_CALI_ENABLE);
		usleep_range(1000, 1100);
		regmap_set_bits(tv->regs, SUN8I_TVE_DAC_CALI_REG,
				SUN8I_TVE_DAC_CALI_START);
		usleep_range(1000, 1100);
		regmap_read(tv->regs, SUN8I_TVE_DAC_CALI_ERR_REG, &v);
		err[i] = sun8i_tve_cali_err(SUN8I_TVE_DAC_CALI_ERR(v));
		regmap_clear_bits(tv->regs, SUN8I_TVE_DAC_CALI_REG,
				  SUN8I_TVE_DAC_CALI_START |
				  SUN8I_TVE_DAC_CALI_ENABLE);
		usleep_range(1000, 1100);
	}

	d01 = abs(err[1] - err[0]);
	d12 = abs(err[2] - err[1]);
	d20 = abs(err[0] - err[2]);
	if (d20 + d01 < d01 + d12 && d20 + d01 < d12 + d20)
		best = err[0];
	else if (d01 + d12 < d20 + d01 && d01 + d12 < d12 + d20)
		best = err[1];
	else
		best = err[2];
	if (abs(best) >= 100)
		best = 0;

	word = best >= 0 ? SUN8I_TVE_DAC_CALI_ERR_POSITIVE | best : -best;
	regmap_write(tv->regs, SUN8I_TVE_DAC_CALI_REG, SUN8I_TVE_DAC_CALI(word));
	regmap_clear_bits(tv->regs, SUN8I_TVE_DAC_LEVEL_REG,
			  SUN8I_TVE_DAC_LEVEL_FORCE);
	/* plug detect on, as the BSP leaves it */
	regmap_write(tv->regs, SUN8I_TVE_AUTO_DETECT_EN_REG, 1);

	DRM_DEBUG_DRIVER("TVE DAC calibration: %d %d %d, loaded %d\n",
			 err[0], err[1], err[2], best);
}

static void sun8i_h3_tv_init(struct sun4i_tv *tv)
{
	regmap_write(tv->regs, SUN8I_TVE_DAC_CALI_REG, SUN8I_TVE_DAC_CALI(0));
	regmap_write(tv->regs, SUN8I_TVE_DAC_LEVEL_REG,
		     SUN8I_H3_TVE_DAC_LEVEL << 16);
	regmap_write(tv->regs, SUN4I_TVE_DAC0_REG, SUN8I_H3_TVE_DAC_SETUP);
	regmap_write(tv->regs, SUN4I_TVE_EN_REG, SUN8I_TVE_EN_CLOCK_GATE);
}

static void sun8i_h3_tv_setup(struct sun4i_tv *tv,
			      const struct drm_display_mode *mode,
			      unsigned int mode_id)
{
	const struct sun8i_tve_reg *tbl;
	unsigned int i, n;

	sun8i_tve_dac_calibrate(tv);

	if (mode_id == DRM_MODE_TV_MODE_PAL) {
		tbl = sun8i_h3_tve_pal;
		n = ARRAY_SIZE(sun8i_h3_tve_pal);
	} else {
		tbl = sun8i_h3_tve_ntsc;
		n = ARRAY_SIZE(sun8i_h3_tve_ntsc);
	}
	for (i = 0; i < n; i++)
		regmap_write(tv->regs, tbl[i].reg, tbl[i].val);
}

static void sun8i_h3_tv_open(struct sun4i_tv *tv)
{
	regmap_clear_bits(tv->regs, SUN4I_TVE_EN_REG, SUN8I_TVE_EN_CLOCK_GATE);
	regmap_set_bits(tv->regs, SUN4I_TVE_EN_REG, SUN4I_TVE_EN_ENABLE);
	regmap_set_bits(tv->regs, SUN4I_TVE_DAC0_REG, SUN8I_TVE_DAC0_EN);
}

static void sun8i_h3_tv_close(struct sun4i_tv *tv)
{
	regmap_clear_bits(tv->regs, SUN4I_TVE_EN_REG, SUN4I_TVE_EN_ENABLE);
	regmap_set_bits(tv->regs, SUN4I_TVE_EN_REG, SUN8I_TVE_EN_CLOCK_GATE);
}

static const struct sun4i_tv_variant sun8i_h3_tv_variant = {
	.max_register	= SUN8I_TVE_MAX_REG,
	.progressive_feed = true,
	.init		= sun8i_h3_tv_init,
	.setup		= sun8i_h3_tv_setup,
	.open		= sun8i_h3_tv_open,
	.close		= sun8i_h3_tv_close,
};

/*
 * The H5 encoder (the BSP's de_tve_v1.c) takes the H3's mode tables,
 * calibration and switching; only its init differs: the calibration word
 * starts at the BSP's blank-eFuse value 0x285 with no 0xc << 8, 0x30c gets
 * 0x00101110 (unnamed in the BSP), and the DAC level (0x300) is left as reset.
 */
#define SUN50I_H5_TVE_DAC_CALI_BLANK	0x285
#define SUN50I_H5_TVE_30C_REG		0x30c
#define SUN50I_H5_TVE_30C_VAL		0x00101110

static void sun50i_h5_tv_init(struct sun4i_tv *tv)
{
	regmap_write(tv->regs, SUN8I_TVE_DAC_CALI_REG,
		     SUN50I_H5_TVE_DAC_CALI_BLANK << 16);
	regmap_write(tv->regs, SUN50I_H5_TVE_30C_REG, SUN50I_H5_TVE_30C_VAL);
	regmap_write(tv->regs, SUN4I_TVE_DAC0_REG, SUN8I_H3_TVE_DAC_SETUP);
	regmap_write(tv->regs, SUN4I_TVE_EN_REG, SUN8I_TVE_EN_CLOCK_GATE);
}

static const struct sun4i_tv_variant sun50i_h5_tv_variant = {
	.max_register	= SUN8I_TVE_MAX_REG,
	.progressive_feed = true,
	.init		= sun50i_h5_tv_init,
	.setup		= sun8i_h3_tv_setup,
	.open		= sun8i_h3_tv_open,
	.close		= sun8i_h3_tv_close,
};

static void sun4i_tv_disable(struct drm_encoder *encoder,
			    struct drm_atomic_commit *state)
{
	struct sun4i_tv *tv = drm_encoder_to_sun4i_tv(encoder);
	struct sun4i_crtc *crtc = drm_crtc_to_sun4i_crtc(encoder->crtc);

	DRM_DEBUG_DRIVER("Disabling the TV Output\n");

	tv->variant->close(tv);

	sunxi_engine_disable_color_correction(crtc->engine);
}

static void sun4i_tv_enable(struct drm_encoder *encoder,
			    struct drm_atomic_commit *state)
{
	struct sun4i_tv *tv = drm_encoder_to_sun4i_tv(encoder);
	struct sun4i_crtc *crtc = drm_crtc_to_sun4i_crtc(encoder->crtc);
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, encoder->crtc);
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, &tv->connector);

	DRM_DEBUG_DRIVER("Enabling the TV Output\n");

	tv->variant->setup(tv, &crtc_state->mode, conn_state->tv.mode);

	sunxi_engine_apply_color_correction(crtc->engine);

	tv->variant->open(tv);
}

static const struct drm_encoder_funcs sun4i_tv_funcs = {
	.destroy = drm_encoder_cleanup,
};

/*
 * The H3 encoder interlaces by itself: it takes whole progressive frames at
 * the field rate (the BSP's TV timings have b_interlace = 0), so the TCON and
 * mixer are given the 480i/576i mode as a progressive one at twice the pixel
 * clock (858x525 or 864x625 at 27 MHz).
 */
static int sun4i_tv_atomic_check(struct drm_encoder *encoder,
				 struct drm_crtc_state *crtc_state,
				 struct drm_connector_state *conn_state)
{
	struct sun4i_tv *tv = drm_encoder_to_sun4i_tv(encoder);
	struct drm_display_mode *adj = &crtc_state->adjusted_mode;

	if (tv->variant->progressive_feed &&
	    (adj->flags & DRM_MODE_FLAG_INTERLACE)) {
		adj->flags &= ~DRM_MODE_FLAG_INTERLACE;
		adj->clock *= 2;
		drm_mode_set_crtcinfo(adj, 0);
	}

	return 0;
}

static const struct drm_encoder_helper_funcs sun4i_tv_helper_funcs = {
	.atomic_check	= sun4i_tv_atomic_check,
	.atomic_disable	= sun4i_tv_disable,
	.atomic_enable	= sun4i_tv_enable,
};

static const struct drm_connector_helper_funcs sun4i_tv_comp_connector_helper_funcs = {
	.atomic_check	= drm_atomic_helper_connector_tv_check,
	.get_modes	= drm_connector_helper_tv_get_modes,
};

static enum drm_connector_status
sun4i_tv_connector_detect(struct drm_connector *connector, bool force)
{
	/*
	 * The DAC's plug detection is not known to work, so whether a display
	 * is attached is unknown. "unknown" keeps the modes, and lets a
	 * connected output win: with "connected", every board has a second
	 * display that may not be there.
	 */
	return connector_status_unknown;
}

static void sun4i_tv_connector_reset(struct drm_connector *connector)
{
	drm_atomic_helper_connector_reset(connector);
	drm_atomic_helper_connector_tv_reset(connector);
}

static const struct drm_connector_funcs sun4i_tv_comp_connector_funcs = {
	.detect			= sun4i_tv_connector_detect,
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.destroy		= drm_connector_cleanup,
	.reset			= sun4i_tv_connector_reset,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

static const struct regmap_config sun4i_tv_regmap_config = {
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= SUN4I_TVE_WSS_DATA2_REG,
	.name		= "tv-encoder",
};

static int sun4i_tv_bind(struct device *dev, struct device *master,
			 void *data)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct drm_device *drm = data;
	struct sun4i_drv *drv = drm->dev_private;
	struct regmap_config regmap_config = sun4i_tv_regmap_config;
	struct sun4i_tv *tv;
	void __iomem *regs;
	int ret;

	tv = devm_kzalloc_obj(dev, *tv);
	if (!tv)
		return -ENOMEM;
	tv->drv = drv;
	tv->variant = of_device_get_match_data(dev);
	if (!tv->variant)
		return -EINVAL;
	regmap_config.max_register = tv->variant->max_register;
	dev_set_drvdata(dev, tv);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs)) {
		dev_err(dev, "Couldn't map the TV encoder registers\n");
		return PTR_ERR(regs);
	}

	tv->regs = devm_regmap_init_mmio(dev, regs, &regmap_config);
	if (IS_ERR(tv->regs)) {
		dev_err(dev, "Couldn't create the TV encoder regmap\n");
		return PTR_ERR(tv->regs);
	}

	tv->reset = devm_reset_control_get(dev, NULL);
	if (IS_ERR(tv->reset)) {
		dev_err(dev, "Couldn't get our reset line\n");
		return PTR_ERR(tv->reset);
	}

	ret = reset_control_deassert(tv->reset);
	if (ret) {
		dev_err(dev, "Couldn't deassert our reset line\n");
		return ret;
	}

	tv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(tv->clk)) {
		dev_err(dev, "Couldn't get the TV encoder clock\n");
		ret = PTR_ERR(tv->clk);
		goto err_assert_reset;
	}
	clk_prepare_enable(tv->clk);

	if (tv->variant->init)
		tv->variant->init(tv);

	drm_encoder_helper_add(&tv->encoder,
			       &sun4i_tv_helper_funcs);
	ret = drm_encoder_init(drm, &tv->encoder, &sun4i_tv_funcs,
			       DRM_MODE_ENCODER_TVDAC, NULL);
	if (ret) {
		dev_err(dev, "Couldn't initialise the TV encoder\n");
		goto err_disable_clk;
	}

	tv->encoder.possible_crtcs = drm_of_find_possible_crtcs(drm,
								dev->of_node);
	if (!tv->encoder.possible_crtcs) {
		ret = -EPROBE_DEFER;
		goto err_disable_clk;
	}

	drm_connector_helper_add(&tv->connector,
				 &sun4i_tv_comp_connector_helper_funcs);
	ret = drm_connector_init(drm, &tv->connector,
				 &sun4i_tv_comp_connector_funcs,
				 DRM_MODE_CONNECTOR_Composite);
	if (ret) {
		dev_err(dev,
			"Couldn't initialise the Composite connector\n");
		goto err_cleanup_encoder;
	}
	tv->connector.interlace_allowed = true;

	drm_connector_attach_encoder(&tv->connector, &tv->encoder);

	ret = drm_mode_create_tv_properties(drm,
					    BIT(DRM_MODE_TV_MODE_NTSC) |
					    BIT(DRM_MODE_TV_MODE_PAL));
	if (ret)
		goto err_cleanup_connector;

	drm_object_attach_property(&tv->connector.base,
				   drm->mode_config.tv_mode_property,
				   DRM_MODE_TV_MODE_NTSC);

	return 0;

err_cleanup_connector:
	drm_connector_cleanup(&tv->connector);
err_cleanup_encoder:
	drm_encoder_cleanup(&tv->encoder);
err_disable_clk:
	clk_disable_unprepare(tv->clk);
err_assert_reset:
	reset_control_assert(tv->reset);
	return ret;
}

static void sun4i_tv_unbind(struct device *dev, struct device *master,
			    void *data)
{
	struct sun4i_tv *tv = dev_get_drvdata(dev);

	drm_connector_cleanup(&tv->connector);
	drm_encoder_cleanup(&tv->encoder);
	clk_disable_unprepare(tv->clk);
	reset_control_assert(tv->reset);
}

static const struct component_ops sun4i_tv_ops = {
	.bind	= sun4i_tv_bind,
	.unbind	= sun4i_tv_unbind,
};

static int sun4i_tv_probe(struct platform_device *pdev)
{
	return component_add(&pdev->dev, &sun4i_tv_ops);
}

static void sun4i_tv_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &sun4i_tv_ops);
}

static const struct of_device_id sun4i_tv_of_table[] = {
	{
		.compatible = "allwinner,sun4i-a10-tv-encoder",
		.data = &sun4i_a10_tv_variant,
	},
	{
		.compatible = "allwinner,sun8i-h3-tv-encoder",
		.data = &sun8i_h3_tv_variant,
	},
	{
		.compatible = "allwinner,sun50i-h5-tv-encoder",
		.data = &sun50i_h5_tv_variant,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, sun4i_tv_of_table);

static struct platform_driver sun4i_tv_platform_driver = {
	.probe		= sun4i_tv_probe,
	.remove		= sun4i_tv_remove,
	.driver		= {
		.name		= "sun4i-tve",
		.of_match_table	= sun4i_tv_of_table,
	},
};
module_platform_driver(sun4i_tv_platform_driver);

MODULE_AUTHOR("Maxime Ripard <maxime.ripard@free-electrons.com>");
MODULE_DESCRIPTION("Allwinner A10 TV Encoder Driver");
MODULE_LICENSE("GPL");
