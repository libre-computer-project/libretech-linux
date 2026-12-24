/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2017 Icenowy Zheng <icenowy@aosc.io>
 */

#ifndef _SUN8I_MIXER_H_
#define _SUN8I_MIXER_H_

#include <linux/clk.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <drm/drm_plane.h>

#include "sunxi_engine.h"

#define SUN8I_MIXER_SIZE(w, h)			(((h) - 1) << 16 | ((w) - 1))
#define SUN8I_MIXER_COORD(x, y)			((y) << 16 | (x))

#define SUN8I_MIXER_GLOBAL_CTL			0x0
#define SUN8I_MIXER_GLOBAL_STATUS		0x4
#define SUN8I_MIXER_GLOBAL_DBUFF		0x8
#define SUN8I_MIXER_GLOBAL_SIZE			0xc

#define SUN50I_MIXER_GLOBAL_SIZE		0x8
#define SUN50I_MIXER_GLOBAL_CLK			0xc

#define SUN8I_MIXER_GLOBAL_CTL_RT_EN		BIT(0)

#define SUN8I_MIXER_GLOBAL_DBUFF_ENABLE		BIT(0)

/*
 * DE2 output colour matrix (DCSC) after the blender, in the mixer's own
 * space: an enable word (SUN8I_MIXER_DCSC_EN below), then three rows of three
 * 13-bit two's complement coefficients (0x400 = 1.0) and a 20-bit constant,
 * rows and columns R, G, B. The writeback unit captures after it.
 */
#define SUN8I_MIXER_DCSC_COEF(row, col)		(0xb0010 + 0x10 * (row) + 4 * (col))
#define SUN8I_MIXER_DCSC_EN_ENABLE		BIT(0)

/*
 * DE2 LTI (luma transient improvement): edge sharpening of VI channel 0,
 * after its scaler and before the blender; UI channels never pass through
 * it. A 5-tap high-pass FIR finds luma edges and the gain (0-15) scales the
 * overshoot added at each. Layout from the Allwinner BSP (de_lti_type.h).
 * The control word is SUN8I_MIXER_LTI_EN below.
 */
#define SUN8I_MIXER_LTI_EN_ENABLE		BIT(0)
#define SUN8I_MIXER_LTI_SIZE			0xa400c
#define SUN8I_MIXER_LTI_SIZE_VAL(w, h)		(((w) - 1) | (((h) - 1) << 16))
#define SUN8I_MIXER_LTI_FIR_COEF0		0xa4010	/* c0 7:0, c1 23:16 */
#define SUN8I_MIXER_LTI_FIR_COEF1		0xa4014	/* c2 7:0, c3 23:16 */
#define SUN8I_MIXER_LTI_FIR_COEF2		0xa4018	/* c4 7:0 */
#define SUN8I_MIXER_LTI_FIR_GAIN		0xa401c
#define SUN8I_MIXER_LTI_FIR_GAIN_MAX		15
#define SUN8I_MIXER_LTI_COR_TH			0xa4020
#define SUN8I_MIXER_LTI_DIFF_CTL		0xa4024	/* offset 7:0, slope 20:16 */
#define SUN8I_MIXER_LTI_EDGE_GAIN		0xa4028
#define SUN8I_MIXER_LTI_OS_CON			0xa402c	/* core_x 7:0, clip 23:16, peak_limit 30:28 */
#define SUN8I_MIXER_LTI_WIN_EXPANSION		0xa4030
#define SUN8I_MIXER_LTI_EDGE_LEVEL_TH		0xa4034

/*
 * DE2 ASE (adaptive saturation enhancement) of VI channel 0, beside the LTI:
 * raises chroma saturation by a 5-bit gain, grey untouched. Layout from the
 * Allwinner BSP (de_ase_type.h). The control word is SUN8I_MIXER_ASE_EN.
 */
#define SUN8I_MIXER_ASE_EN_ENABLE		BIT(0)
#define SUN8I_MIXER_ASE_SIZE			0xa8004
#define SUN8I_MIXER_ASE_SIZE_VAL(w, h)		(((w) - 1) | (((h) - 1) << 16))
#define SUN8I_MIXER_ASE_GAIN			0xa8010
#define SUN8I_MIXER_ASE_GAIN_MAX		31

/*
 * DE2 FCE of VI channel 0: a 256-bin luma histogram of every frame (every
 * other pixel counted) and a 256-entry luma curve (CE LUT), which the bus
 * may write only while CE_STATUS hands it the table. Layout from the
 * Allwinner BSP (de_fce_type.h). The control word is SUN8I_MIXER_FCE_EN.
 */
#define SUN8I_MIXER_FCE_EN_ENABLE		BIT(0)
#define SUN8I_MIXER_FCE_HIST_EN			BIT(16)
#define SUN8I_MIXER_FCE_CE_EN			BIT(17)
#define SUN8I_MIXER_FCE_SIZE			0xa0004
#define SUN8I_MIXER_FCE_SIZE_VAL(w, h)		(((w) - 1) | (((h) - 1) << 16))
#define SUN8I_MIXER_FCE_HIST_SUM		0xa0020
#define SUN8I_MIXER_FCE_CE_STATUS		0xa0028
#define SUN8I_MIXER_FCE_CE_STATUS_BUS		BIT(0)
#define SUN8I_MIXER_FCE_CE_LUT(i)		(0xa0100 + 4 * (i))	/* 4 entries each */
#define SUN8I_MIXER_FCE_HIST(i)			(0xa0200 + 4 * (i))
#define SUN8I_MIXER_FCE_HIST_MASK		GENMASK(21, 0)

/*
 * DE2 BWS (black/white stretch) of VI channel 0: a piecewise luma curve,
 * identity between BLACK and WHITE, slope S1 down to MIN and S2 up to MAX
 * (8.8 fixed point). Layout from the Allwinner BSP (de_bws_type.h). The
 * control word is SUN8I_MIXER_BWS_EN.
 */
#define SUN8I_MIXER_BWS_EN_ENABLE		BIT(0)
#define SUN8I_MIXER_BWS_SIZE			0xa2004
#define SUN8I_MIXER_BWS_SIZE_VAL(w, h)		(((w) - 1) | (((h) - 1) << 16))
#define SUN8I_MIXER_BWS_BLACK_THR		0xa2020	/* min 7:0, black 23:16 */
#define SUN8I_MIXER_BWS_WHITE_THR		0xa2024	/* white 7:0, max 23:16 */
#define SUN8I_MIXER_BWS_BLACK_SLOPE		0xa2028	/* s0 15:0, s1 31:16 */
#define SUN8I_MIXER_BWS_WHITE_SLOPE		0xa202c	/* s2 15:0, s3 31:16 */
#define SUN8I_MIXER_BWS_PAIR(lo, hi)		((lo) | ((hi) << 16))

/*
 * DE2 PEAK (luma peaking) of VI channel 0: adds a filtered high-pass of the
 * luma back, overshooting edges. Layout from the Allwinner BSP
 * (de_peak_type.h). The control word is SUN8I_MIXER_PEAK_EN.
 */
#define SUN8I_MIXER_PEAK_EN_ENABLE		BIT(0)
#define SUN8I_MIXER_PEAK_SIZE			0xa6004
#define SUN8I_MIXER_PEAK_SIZE_VAL(w, h)		(((w) - 1) | (((h) - 1) << 16))
#define SUN8I_MIXER_PEAK_FILTER			0xa6010
#define SUN8I_MIXER_PEAK_FILTER_VAL(hp, bp0)	(((hp) << 16) | ((bp0) << 8))
#define SUN8I_MIXER_PEAK_GAIN			0xa6020
#define SUN8I_MIXER_PEAK_GAINCTRL		0xa6024
#define SUN8I_MIXER_PEAK_GAINCTRL_VAL(dif_up)	((dif_up) << 16)	/* beta 0 */
#define SUN8I_MIXER_PEAK_SHOOTCTRL		0xa6028	/* neg_gain 5:0 */
#define SUN8I_MIXER_PEAK_CORING			0xa602c	/* corthr 7:0 */

/*
 * DE2 FCC (fancy colour curvature) of VI channel 0: six hue ranges, each
 * with a saturation and a hue gain. Layout from the Allwinner BSP
 * (de_fcc_type.h). The control word is SUN8I_MIXER_FCC_EN; the global
 * alpha register at +0x90 belongs to the VI plane's alpha where used.
 */
#define SUN8I_MIXER_FCC_EN_ENABLE		BIT(0)
#define SUN8I_MIXER_FCC_SIZE			0xaa004
#define SUN8I_MIXER_FCC_SIZE_VAL(w, h)		(((w) - 1) | (((h) - 1) << 16))
#define SUN8I_MIXER_FCC_RANGE(i)		(0xaa010 + 4 * (i))	/* hmin 11:0, hmax 27:16 */
#define SUN8I_MIXER_FCC_GAIN(i)			(0xaa030 + 4 * (i))	/* sgain 8:0, hgain 24:16 */

#define DE2_MIXER_UNIT_SIZE			0x6000
#define DE3_MIXER_UNIT_SIZE			0x3000

#define DE2_BLD_BASE				0x1000
#define DE2_CH_BASE				0x2000
#define DE2_CH_SIZE				0x1000

#define DE3_BLD_BASE				0x0800
#define DE3_CH_BASE				0x1000
#define DE3_CH_SIZE				0x0800

#define DE33_CH_BASE				0x1000
#define DE33_CH_SIZE				0x20000

#define SUN8I_MIXER_BLEND_PIPE_CTL(base)	((base) + 0)
#define SUN8I_MIXER_BLEND_ATTR_FCOLOR(base, x)	((base) + 0x4 + 0x10 * (x))
#define SUN8I_MIXER_BLEND_ATTR_INSIZE(base, x)	((base) + 0x8 + 0x10 * (x))
#define SUN8I_MIXER_BLEND_ATTR_COORD(base, x)	((base) + 0xc + 0x10 * (x))
#define SUN8I_MIXER_BLEND_ROUTE(base)		((base) + 0x80)
#define SUN8I_MIXER_BLEND_PREMULTIPLY(base)	((base) + 0x84)
#define SUN8I_MIXER_BLEND_BKCOLOR(base)		((base) + 0x88)
#define SUN8I_MIXER_BLEND_OUTSIZE(base)		((base) + 0x8c)
#define SUN8I_MIXER_BLEND_MODE(base, x)		((base) + 0x90 + 0x04 * (x))
#define SUN8I_MIXER_BLEND_CK_CTL(base)		((base) + 0xb0)
#define SUN8I_MIXER_BLEND_CK_CFG(base)		((base) + 0xb4)
#define SUN8I_MIXER_BLEND_CK_MAX(base, x)	((base) + 0xc0 + 0x04 * (x))
#define SUN8I_MIXER_BLEND_CK_MIN(base, x)	((base) + 0xe0 + 0x04 * (x))
#define SUN8I_MIXER_BLEND_OUTCTL(base)		((base) + 0xfc)
#define SUN50I_MIXER_BLEND_CSC_CTL(base)	((base) + 0x100)
#define SUN50I_MIXER_BLEND_CSC_COEFF(base, layer, x) \
	((base) + 0x110 + (layer) * 0x30 +  (x) * 4)

#define SUN8I_MIXER_BLEND_PIPE_CTL_EN_MSK	GENMASK(12, 8)
#define SUN8I_MIXER_BLEND_PIPE_CTL_EN(pipe)	BIT(8 + pipe)
#define SUN8I_MIXER_BLEND_PIPE_CTL_FC_EN(pipe)	BIT(pipe)

/* colors are always in AARRGGBB format */
#define SUN8I_MIXER_BLEND_COLOR_BLACK		0xff000000
/*
 * Blend mode register N sets how pipe N + 1 is blended over pipes 0..N: byte 0
 * the colour source factor, byte 1 the colour destination factor (0x01 one,
 * 0x03 one minus source alpha), bytes 2 and 3 the same for alpha, so this is
 * source over. The source is multiplied by its alpha first unless its pipe's
 * bit is set in the premultiply register. Measured on the H5 through writeback.
 */
#define SUN8I_MIXER_BLEND_MODE_DEF		0x03010301

#define SUN8I_MIXER_BLEND_ROUTE_PIPE_MSK(n)	(0xf << ((n) << 2))
#define SUN8I_MIXER_BLEND_ROUTE_PIPE_SHIFT(n)	((n) << 2)

#define SUN8I_MIXER_BLEND_OUTCTL_INTERLACED	BIT(1)

#define SUN50I_MIXER_BLEND_CSC_CTL_EN(ch)	BIT(ch)
#define SUN50I_MIXER_BLEND_CSC_CONST_VAL(d, c)	(((d) << 16) | ((c) & 0xffff))

#define SUN8I_MIXER_FBFMT_ARGB8888	0
#define SUN8I_MIXER_FBFMT_ABGR8888	1
#define SUN8I_MIXER_FBFMT_RGBA8888	2
#define SUN8I_MIXER_FBFMT_BGRA8888	3
#define SUN8I_MIXER_FBFMT_XRGB8888	4
#define SUN8I_MIXER_FBFMT_XBGR8888	5
#define SUN8I_MIXER_FBFMT_RGBX8888	6
#define SUN8I_MIXER_FBFMT_BGRX8888	7
#define SUN8I_MIXER_FBFMT_RGB888	8
#define SUN8I_MIXER_FBFMT_BGR888	9
#define SUN8I_MIXER_FBFMT_RGB565	10
#define SUN8I_MIXER_FBFMT_BGR565	11
#define SUN8I_MIXER_FBFMT_ARGB4444	12
#define SUN8I_MIXER_FBFMT_ABGR4444	13
#define SUN8I_MIXER_FBFMT_RGBA4444	14
#define SUN8I_MIXER_FBFMT_BGRA4444	15
#define SUN8I_MIXER_FBFMT_ARGB1555	16
#define SUN8I_MIXER_FBFMT_ABGR1555	17
#define SUN8I_MIXER_FBFMT_RGBA5551	18
#define SUN8I_MIXER_FBFMT_BGRA5551	19
#define SUN8I_MIXER_FBFMT_ARGB2101010	20
#define SUN8I_MIXER_FBFMT_ABGR2101010	21
#define SUN8I_MIXER_FBFMT_RGBA1010102	22
#define SUN8I_MIXER_FBFMT_BGRA1010102	23

#define SUN8I_MIXER_FBFMT_YUYV		0
#define SUN8I_MIXER_FBFMT_UYVY		1
#define SUN8I_MIXER_FBFMT_YVYU		2
#define SUN8I_MIXER_FBFMT_VYUY		3
#define SUN8I_MIXER_FBFMT_NV16		4
#define SUN8I_MIXER_FBFMT_NV61		5
#define SUN8I_MIXER_FBFMT_YUV422	6
/* format 7 doesn't exist */
#define SUN8I_MIXER_FBFMT_NV12		8
#define SUN8I_MIXER_FBFMT_NV21		9
#define SUN8I_MIXER_FBFMT_YUV420	10
/* format 11 doesn't exist */
/* format 12 is semi-planar YUV411 UVUV */
/* format 13 is semi-planar YUV411 VUVU */
#define SUN8I_MIXER_FBFMT_YUV411	14
/* format 15 doesn't exist */
#define SUN8I_MIXER_FBFMT_P010_YUV	16
/* format 17 is P010 YVU */
#define SUN8I_MIXER_FBFMT_P210_YUV	18
/* format 19 is P210 YVU */
/* format 20 is packed YVU444 10-bit */
/* format 21 is packed YUV444 10-bit */

/*
 * Sub-engines listed bellow are disabled at bind; apart from the DCSC and the
 * DE2 LTI (both described above), the EN registers are here only to be used to
 * disable them.
 */
#define SUN8I_MIXER_FCE_EN			0xa0000
#define SUN8I_MIXER_BWS_EN			0xa2000
#define SUN8I_MIXER_LTI_EN			0xa4000
#define SUN8I_MIXER_PEAK_EN			0xa6000
#define SUN8I_MIXER_ASE_EN			0xa8000
#define SUN8I_MIXER_FCC_EN			0xaa000
#define SUN8I_MIXER_DCSC_EN			0xb0000

#define SUN50I_MIXER_FCE_EN			0x70000
#define SUN50I_MIXER_PEAK_EN			0x70800
#define SUN50I_MIXER_LCTI_EN			0x71000
#define SUN50I_MIXER_BLS_EN			0x71800
#define SUN50I_MIXER_FCC_EN			0x72000
#define SUN50I_MIXER_DNS_EN			0x80000
#define SUN50I_MIXER_DRC_EN			0xa0000
#define SUN50I_MIXER_FMT_EN			0xa8000
#define SUN50I_MIXER_CDC0_EN			0xd0000
#define SUN50I_MIXER_CDC1_EN			0xd8000

enum {
	/* First mixer or second mixer with VEP support. */
	CCSC_MIXER0_LAYOUT,
	/* Second mixer without VEP support. */
	CCSC_MIXER1_LAYOUT,
	/* First mixer with the MMIO layout found in the D1 SoC. */
	CCSC_D1_MIXER0_LAYOUT,
};

enum sun8i_mixer_type {
	SUN8I_MIXER_DE2,
	SUN8I_MIXER_DE3,
	SUN8I_MIXER_DE33,
};

/**
 * struct sun8i_layer_cfg - layer configuration
 * @vi_scaler_num: Number of VI scalers. Used on DE2 and DE3.
 * @scaler_mask: bitmask which tells which channel supports scaling
 *	First, scaler supports for VI channels is defined and after that, scaler
 *	support for UI channels. For example, if mixer has 2 VI channels without
 *	scaler and 2 UI channels with scaler, bitmask would be 0xC.
 * @ccsc: select set of CCSC base addresses from the enumeration above.
 * @de_type: sun8i_mixer_type enum representing the display engine generation.
 * @scaline_yuv: size of a scanline for VI scaler for YUV formats.
 * @de2_fcc_alpha: use FCC for missing DE2 VI alpha capability
 *	Most DE2 cores has FCC. If number of VI planes is one, enable this.
 */
struct sun8i_layer_cfg {
	unsigned int	vi_scaler_num;
	int		scaler_mask;
	int		ccsc;
	unsigned int	de_type;
	unsigned int	scanline_yuv;
	unsigned int	de2_fcc_alpha : 1;
};

/**
 * struct sun8i_mixer_cfg - mixer HW configuration
 * @lay_cfg: layer configuration
 * @vi_num: number of VI channels
 * @ui_num: number of UI channels
 * @de_type: sun8i_mixer_type enum representing the display engine generation.
 * @mod_rate: module clock rate that needs to be set in order to have
 *	a functional block.
 * @map: channel map for DE variants processing YUV separately (DE33)
 * @has_wb: true if the DE has a writeback engine at DE_BASE + 0x010000.
 * @has_lti: true if VI channel 0 has the DE2 LTI block at mixer + 0xa4000.
 * @has_ase: true if VI channel 0 has the DE2 ASE block at mixer + 0xa8000.
 * @has_fce: true if VI channel 0 has the DE2 FCE block at mixer + 0xa0000.
 * @has_bws: true if VI channel 0 has the DE2 BWS block at mixer + 0xa2000.
 * @has_peak: true if VI channel 0 has the DE2 PEAK block at mixer + 0xa6000.
 * @has_fcc: true if VI channel 0 has the DE2 FCC block at mixer + 0xaa000.
 * @has_tv_csc: true if the output matrix (DCSC) turns the blender's RGB into
 *	YCbCr for a TV encoder on request (sunxi_engine color correction)
 *	rather than carrying the CRTC's CTM.
 */

struct sun8i_mixer_cfg {
	struct sun8i_layer_cfg	lay_cfg;
	int			vi_num;
	int			ui_num;
	unsigned int		de_type;
	unsigned long		mod_rate;
	unsigned int		map[6];
	unsigned int		has_wb : 1;
	unsigned int		has_dcsc : 1;
	unsigned int		has_lti : 1;
	unsigned int		has_ase : 1;
	unsigned int		has_fce : 1;
	unsigned int		has_bws : 1;
	unsigned int		has_peak : 1;
	unsigned int		has_fcc : 1;
	unsigned int		has_tv_csc : 1;
};

struct sun8i_wb;
struct sun8i_fce;

struct sun8i_mixer {
	struct sunxi_engine		engine;

	const struct sun8i_mixer_cfg	*cfg;

	struct reset_control		*reset;

	struct clk			*bus_clk;
	struct clk			*mod_clk;

	struct regmap			*top_regs;
	struct regmap			*disp_regs;

	struct sun8i_wb			*wb;

	/* AUTO_CONTRAST state, NULL without an FCE */
	struct sun8i_fce		*fce;
};

enum {
	SUN8I_LAYER_TYPE_UI,
	SUN8I_LAYER_TYPE_VI,
};

struct sun8i_layer {
	struct drm_plane		plane;
	int				type;
	int				index;
	int				channel;
	int				overlay;
	struct regmap			*regs;
	const struct sun8i_layer_cfg	*cfg;
};

static inline struct sun8i_layer *
plane_to_sun8i_layer(struct drm_plane *plane)
{
	return container_of(plane, struct sun8i_layer, plane);
}

static inline struct sun8i_mixer *
engine_to_sun8i_mixer(struct sunxi_engine *engine)
{
	return container_of(engine, struct sun8i_mixer, engine);
}

static inline u32
sun8i_blender_base(struct sun8i_mixer *mixer)
{
	return mixer->cfg->de_type == SUN8I_MIXER_DE3 ? DE3_BLD_BASE : DE2_BLD_BASE;
}

static inline struct regmap *
sun8i_blender_regmap(struct sun8i_mixer *mixer)
{
	return mixer->cfg->de_type == SUN8I_MIXER_DE33 ?
		mixer->disp_regs : mixer->engine.regs;
}

static inline u32
sun8i_channel_base(struct sun8i_layer *layer)
{
	if (layer->cfg->de_type == SUN8I_MIXER_DE33)
		return DE33_CH_BASE + layer->channel * DE33_CH_SIZE;
	else if (layer->cfg->de_type == SUN8I_MIXER_DE3)
		return DE3_CH_BASE + layer->channel * DE3_CH_SIZE;
	else
		return DE2_CH_BASE + layer->channel * DE2_CH_SIZE;
}

int sun8i_mixer_drm_format_to_hw(u32 format, u32 *hw_format);
#endif /* _SUN8I_MIXER_H_ */
