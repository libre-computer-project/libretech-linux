// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2017 Icenowy Zheng <icenowy@aosc.io>
 *
 * Based on sun4i_backend.c, which is:
 *   Copyright (C) 2015 Free Electrons
 *   Copyright (C) 2015 NextThing Co
 */

#include <linux/component.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_blend.h>
#include <drm/drm_crtc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#include "sun4i_crtc.h"
#include "sun4i_drv.h"
#include "sun8i_fce.h"
#include "sun8i_mixer.h"
#include "sun8i_ui_layer.h"
#include "sun8i_vi_layer.h"
#include "sun8i_wb.h"
#include "sunxi_engine.h"

struct de2_fmt_info {
	u32	drm_fmt;
	u32	de2_fmt;
};

static const struct de2_fmt_info de2_formats[] = {
	{
		.drm_fmt = DRM_FORMAT_ARGB8888,
		.de2_fmt = SUN8I_MIXER_FBFMT_ARGB8888,
	},
	{
		.drm_fmt = DRM_FORMAT_ABGR8888,
		.de2_fmt = SUN8I_MIXER_FBFMT_ABGR8888,
	},
	{
		.drm_fmt = DRM_FORMAT_RGBA8888,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGBA8888,
	},
	{
		.drm_fmt = DRM_FORMAT_BGRA8888,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGRA8888,
	},
	{
		.drm_fmt = DRM_FORMAT_XRGB8888,
		.de2_fmt = SUN8I_MIXER_FBFMT_XRGB8888,
	},
	{
		.drm_fmt = DRM_FORMAT_XBGR8888,
		.de2_fmt = SUN8I_MIXER_FBFMT_XBGR8888,
	},
	{
		.drm_fmt = DRM_FORMAT_RGBX8888,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGBX8888,
	},
	{
		.drm_fmt = DRM_FORMAT_BGRX8888,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGRX8888,
	},
	{
		.drm_fmt = DRM_FORMAT_RGB888,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGB888,
	},
	{
		.drm_fmt = DRM_FORMAT_BGR888,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGR888,
	},
	{
		.drm_fmt = DRM_FORMAT_RGB565,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGB565,
	},
	{
		.drm_fmt = DRM_FORMAT_BGR565,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGR565,
	},
	{
		.drm_fmt = DRM_FORMAT_ARGB4444,
		.de2_fmt = SUN8I_MIXER_FBFMT_ARGB4444,
	},
	{
		/* for DE2 VI layer which ignores alpha */
		.drm_fmt = DRM_FORMAT_XRGB4444,
		.de2_fmt = SUN8I_MIXER_FBFMT_ARGB4444,
	},
	{
		.drm_fmt = DRM_FORMAT_ABGR4444,
		.de2_fmt = SUN8I_MIXER_FBFMT_ABGR4444,
	},
	{
		/* for DE2 VI layer which ignores alpha */
		.drm_fmt = DRM_FORMAT_XBGR4444,
		.de2_fmt = SUN8I_MIXER_FBFMT_ABGR4444,
	},
	{
		.drm_fmt = DRM_FORMAT_RGBA4444,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGBA4444,
	},
	{
		/* for DE2 VI layer which ignores alpha */
		.drm_fmt = DRM_FORMAT_RGBX4444,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGBA4444,
	},
	{
		.drm_fmt = DRM_FORMAT_BGRA4444,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGRA4444,
	},
	{
		/* for DE2 VI layer which ignores alpha */
		.drm_fmt = DRM_FORMAT_BGRX4444,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGRA4444,
	},
	{
		.drm_fmt = DRM_FORMAT_ARGB1555,
		.de2_fmt = SUN8I_MIXER_FBFMT_ARGB1555,
	},
	{
		/* for DE2 VI layer which ignores alpha */
		.drm_fmt = DRM_FORMAT_XRGB1555,
		.de2_fmt = SUN8I_MIXER_FBFMT_ARGB1555,
	},
	{
		.drm_fmt = DRM_FORMAT_ABGR1555,
		.de2_fmt = SUN8I_MIXER_FBFMT_ABGR1555,
	},
	{
		/* for DE2 VI layer which ignores alpha */
		.drm_fmt = DRM_FORMAT_XBGR1555,
		.de2_fmt = SUN8I_MIXER_FBFMT_ABGR1555,
	},
	{
		.drm_fmt = DRM_FORMAT_RGBA5551,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGBA5551,
	},
	{
		/* for DE2 VI layer which ignores alpha */
		.drm_fmt = DRM_FORMAT_RGBX5551,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGBA5551,
	},
	{
		.drm_fmt = DRM_FORMAT_BGRA5551,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGRA5551,
	},
	{
		/* for DE2 VI layer which ignores alpha */
		.drm_fmt = DRM_FORMAT_BGRX5551,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGRA5551,
	},
	{
		.drm_fmt = DRM_FORMAT_ARGB2101010,
		.de2_fmt = SUN8I_MIXER_FBFMT_ARGB2101010,
	},
	{
		.drm_fmt = DRM_FORMAT_ABGR2101010,
		.de2_fmt = SUN8I_MIXER_FBFMT_ABGR2101010,
	},
	{
		.drm_fmt = DRM_FORMAT_RGBA1010102,
		.de2_fmt = SUN8I_MIXER_FBFMT_RGBA1010102,
	},
	{
		.drm_fmt = DRM_FORMAT_BGRA1010102,
		.de2_fmt = SUN8I_MIXER_FBFMT_BGRA1010102,
	},
	{
		.drm_fmt = DRM_FORMAT_UYVY,
		.de2_fmt = SUN8I_MIXER_FBFMT_UYVY,
	},
	{
		.drm_fmt = DRM_FORMAT_VYUY,
		.de2_fmt = SUN8I_MIXER_FBFMT_VYUY,
	},
	{
		.drm_fmt = DRM_FORMAT_YUYV,
		.de2_fmt = SUN8I_MIXER_FBFMT_YUYV,
	},
	{
		.drm_fmt = DRM_FORMAT_YVYU,
		.de2_fmt = SUN8I_MIXER_FBFMT_YVYU,
	},
	{
		.drm_fmt = DRM_FORMAT_NV16,
		.de2_fmt = SUN8I_MIXER_FBFMT_NV16,
	},
	{
		.drm_fmt = DRM_FORMAT_NV61,
		.de2_fmt = SUN8I_MIXER_FBFMT_NV61,
	},
	{
		.drm_fmt = DRM_FORMAT_NV12,
		.de2_fmt = SUN8I_MIXER_FBFMT_NV12,
	},
	{
		.drm_fmt = DRM_FORMAT_NV21,
		.de2_fmt = SUN8I_MIXER_FBFMT_NV21,
	},
	{
		.drm_fmt = DRM_FORMAT_YUV422,
		.de2_fmt = SUN8I_MIXER_FBFMT_YUV422,
	},
	{
		.drm_fmt = DRM_FORMAT_YUV420,
		.de2_fmt = SUN8I_MIXER_FBFMT_YUV420,
	},
	{
		.drm_fmt = DRM_FORMAT_YUV411,
		.de2_fmt = SUN8I_MIXER_FBFMT_YUV411,
	},
	{
		.drm_fmt = DRM_FORMAT_YVU422,
		.de2_fmt = SUN8I_MIXER_FBFMT_YUV422,
	},
	{
		.drm_fmt = DRM_FORMAT_YVU420,
		.de2_fmt = SUN8I_MIXER_FBFMT_YUV420,
	},
	{
		.drm_fmt = DRM_FORMAT_YVU411,
		.de2_fmt = SUN8I_MIXER_FBFMT_YUV411,
	},
	{
		.drm_fmt = DRM_FORMAT_P010,
		.de2_fmt = SUN8I_MIXER_FBFMT_P010_YUV,
	},
	{
		.drm_fmt = DRM_FORMAT_P210,
		.de2_fmt = SUN8I_MIXER_FBFMT_P210_YUV,
	},
};

int sun8i_mixer_drm_format_to_hw(u32 format, u32 *hw_format)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(de2_formats); ++i)
		if (de2_formats[i].drm_fmt == format) {
			*hw_format = de2_formats[i].de2_fmt;
			return 0;
		}

	return -EINVAL;
}

/* The CRTC's CTM into the DE2 output matrix, or the matrix off without one. */
static void sun8i_mixer_set_ctm(struct sun8i_mixer *mixer,
				const struct drm_property_blob *blob)
{
	struct regmap *regs = mixer->engine.regs;
	const struct drm_color_ctm *ctm;
	int row, col;

	if (!blob) {
		regmap_write(regs, SUN8I_MIXER_DCSC_EN, 0);
		return;
	}

	ctm = blob->data;
	for (row = 0; row < 3; row++) {
		for (col = 0; col < 3; col++)
			regmap_write(regs, SUN8I_MIXER_DCSC_COEF(row, col),
				     drm_color_ctm_s31_32_to_qm_n(ctm->matrix[row * 3 + col],
								  3, 10));
		regmap_write(regs, SUN8I_MIXER_DCSC_COEF(row, 3), 0);
	}
	regmap_write(regs, SUN8I_MIXER_DCSC_EN, SUN8I_MIXER_DCSC_EN_ENABLE);
}

/*
 * The CRTC's SHARPNESS_STRENGTH into the LTI of VI channel 0, sized to that
 * channel's output (w x h, 0 when the VI plane is off). Strength 0 or no VI
 * plane turns the block off; 1-255 maps linearly onto FIR gain 1-15. The
 * other parameters are the Allwinner BSP's (de_lti.c, de_lti_set_para).
 * UI planes, the usual primary, are not sharpened: the block is VI-only.
 */
static void sun8i_mixer_set_lti(struct sun8i_mixer *mixer, u8 strength,
				u32 w, u32 h)
{
	struct regmap *regs = mixer->engine.regs;

	if (!strength || !w || !h) {
		regmap_write(regs, SUN8I_MIXER_LTI_EN, 0);
		return;
	}

	regmap_write(regs, SUN8I_MIXER_LTI_SIZE, SUN8I_MIXER_LTI_SIZE_VAL(w, h));
	/* high-pass taps 127, 64, -32, -64, -32, as 8-bit two's complement */
	regmap_write(regs, SUN8I_MIXER_LTI_FIR_COEF0, 127 | (64 << 16));
	regmap_write(regs, SUN8I_MIXER_LTI_FIR_COEF1, 0xe0 | (0xc0 << 16));
	regmap_write(regs, SUN8I_MIXER_LTI_FIR_COEF2, 0xe0);
	regmap_write(regs, SUN8I_MIXER_LTI_FIR_GAIN,
		     DIV_ROUND_UP(strength * SUN8I_MIXER_LTI_FIR_GAIN_MAX, 255));
	regmap_write(regs, SUN8I_MIXER_LTI_COR_TH, 4);
	regmap_write(regs, SUN8I_MIXER_LTI_DIFF_CTL, 32 | (4 << 16));
	regmap_write(regs, SUN8I_MIXER_LTI_EDGE_GAIN, 1);
	regmap_write(regs, SUN8I_MIXER_LTI_OS_CON, (40 << 16) | (1 << 28));
	regmap_write(regs, SUN8I_MIXER_LTI_WIN_EXPANSION, 2);
	regmap_write(regs, SUN8I_MIXER_LTI_EDGE_LEVEL_TH, 32);
	regmap_write(regs, SUN8I_MIXER_LTI_EN, SUN8I_MIXER_LTI_EN_ENABLE);
}

/*
 * The CRTC's SATURATION_BOOST into the ASE of VI channel 0, sized like the
 * LTI. 0 or no VI plane turns the block off; 1-31 is the ASE gain (the
 * Allwinner BSP's "auto colour" uses 12, de_ase.c de_ase_info2para).
 */
static void sun8i_mixer_set_ase(struct sun8i_mixer *mixer, u8 gain,
				u32 w, u32 h)
{
	struct regmap *regs = mixer->engine.regs;

	if (!gain || !w || !h) {
		regmap_write(regs, SUN8I_MIXER_ASE_EN, 0);
		return;
	}

	regmap_write(regs, SUN8I_MIXER_ASE_SIZE, SUN8I_MIXER_ASE_SIZE_VAL(w, h));
	regmap_write(regs, SUN8I_MIXER_ASE_GAIN,
		     min_t(u32, gain, SUN8I_MIXER_ASE_GAIN_MAX));
	regmap_write(regs, SUN8I_MIXER_ASE_EN, SUN8I_MIXER_ASE_EN_ENABLE);
}

/*
 * The CRTC's BLACK_WHITE_STRETCH into the BWS of VI channel 0. On is the
 * Allwinner BSP's curve: de_bws.c de_bws_tasklet computes a model and then
 * always programs these constants. Off or no VI plane turns the block off.
 */
static void sun8i_mixer_set_bws(struct sun8i_mixer *mixer, u8 mode,
				u32 w, u32 h)
{
	struct regmap *regs = mixer->engine.regs;

	if (mode != SUN4I_CRTC_BW_STRETCH_ON || !w || !h) {
		regmap_write(regs, SUN8I_MIXER_BWS_EN, 0);
		return;
	}

	regmap_write(regs, SUN8I_MIXER_BWS_SIZE, SUN8I_MIXER_BWS_SIZE_VAL(w, h));
	regmap_write(regs, SUN8I_MIXER_BWS_BLACK_THR, SUN8I_MIXER_BWS_PAIR(32, 64));
	regmap_write(regs, SUN8I_MIXER_BWS_WHITE_THR, SUN8I_MIXER_BWS_PAIR(224, 240));
	regmap_write(regs, SUN8I_MIXER_BWS_BLACK_SLOPE,
		     SUN8I_MIXER_BWS_PAIR(192, 320));
	regmap_write(regs, SUN8I_MIXER_BWS_WHITE_SLOPE,
		     SUN8I_MIXER_BWS_PAIR(384, 128));
	regmap_write(regs, SUN8I_MIXER_BWS_EN, SUN8I_MIXER_BWS_EN_ENABLE);
}

/*
 * The CRTC's PEAKING into the PEAK of VI channel 0: the Allwinner BSP's
 * modes 1 and 2 (de_peak.c de_peak_info2para's gain / high-pass / band-pass
 * table, de_peak_set_para's fixed controls). Off or no VI plane turns the
 * block off.
 */
static void sun8i_mixer_set_peak(struct sun8i_mixer *mixer, u8 mode,
				 u32 w, u32 h)
{
	static const u8 gain[] = { 0, 36, 48 }, hp[] = { 0, 4, 14 },
			bp0[] = { 0, 12, 2 };
	struct regmap *regs = mixer->engine.regs;

	if (!mode || mode >= ARRAY_SIZE(gain) || !w || !h) {
		regmap_write(regs, SUN8I_MIXER_PEAK_EN, 0);
		return;
	}

	regmap_write(regs, SUN8I_MIXER_PEAK_SIZE, SUN8I_MIXER_PEAK_SIZE_VAL(w, h));
	regmap_write(regs, SUN8I_MIXER_PEAK_FILTER,
		     SUN8I_MIXER_PEAK_FILTER_VAL(hp[mode], bp0[mode]));
	regmap_write(regs, SUN8I_MIXER_PEAK_GAIN, gain[mode]);
	regmap_write(regs, SUN8I_MIXER_PEAK_GAINCTRL,
		     SUN8I_MIXER_PEAK_GAINCTRL_VAL(128));
	regmap_write(regs, SUN8I_MIXER_PEAK_SHOOTCTRL, 31);
	regmap_write(regs, SUN8I_MIXER_PEAK_CORING, 4);
	regmap_write(regs, SUN8I_MIXER_PEAK_EN, SUN8I_MIXER_PEAK_EN_ENABLE);
}

/*
 * The CRTC's FANCY_COLOR_RED/GREEN/BLUE into the FCC of VI channel 0: the
 * Allwinner BSP's fancycolor settings (de_fcc.c de_fcc_info2para: the
 * saturation gains of hue ranges 0-2 at levels 1 and 2, the ranges of
 * de_vep_table.c fcc_range_gain). All Off or no VI plane turns the block
 * off, since an enabled FCC nudges chroma even at gain 0. The global alpha
 * register is left alone.
 */
static void sun8i_mixer_set_fcc(struct sun8i_mixer *mixer, const u8 *mode,
				u32 w, u32 h)
{
	static const u32 range[6] = {
		0x01550eaa, 0x070503f3, 0x0bdd084f,
		0x0a000705, 0x0eaa0bdd, 0x03330155,
	};
	static const u8 gain[3][3] = { { 0, 5, 10 }, { 0, 12, 24 }, { 0, 4, 8 } };
	struct regmap *regs = mixer->engine.regs;
	bool on = false;
	int i;

	for (i = 0; i < 3; i++)
		on |= mode[i] && mode[i] < ARRAY_SIZE(gain[i]);
	if (!on || !w || !h) {
		regmap_write(regs, SUN8I_MIXER_FCC_EN, 0);
		return;
	}

	regmap_write(regs, SUN8I_MIXER_FCC_SIZE, SUN8I_MIXER_FCC_SIZE_VAL(w, h));
	for (i = 0; i < 6; i++) {
		regmap_write(regs, SUN8I_MIXER_FCC_RANGE(i), range[i]);
		regmap_write(regs, SUN8I_MIXER_FCC_GAIN(i),
			     i < 3 && mode[i] < ARRAY_SIZE(gain[i]) ?
			     gain[i][mode[i]] : 0);
	}
	regmap_write(regs, SUN8I_MIXER_FCC_EN, SUN8I_MIXER_FCC_EN_ENABLE);
}

static void sun8i_mixer_commit(struct sunxi_engine *engine,
			       struct drm_crtc *crtc,
			       struct drm_atomic_commit *state)
{
	struct sun8i_mixer *mixer = engine_to_sun8i_mixer(engine);
	u32 bld_base = sun8i_blender_base(mixer);
	struct regmap *bld_regs = sun8i_blender_regmap(mixer);
	struct drm_plane_state *plane_state;
	struct drm_plane *plane;
	u32 route = 0, pipe_en = 0, premul = 0, vi_w = 0, vi_h = 0;

	DRM_DEBUG_DRIVER("Committing changes\n");

	drm_for_each_plane(plane, state->dev) {
		struct sun8i_layer *layer = plane_to_sun8i_layer(plane);
		int w, h, x, y, zpos;
		bool enable;

		if (!(plane->possible_crtcs & drm_crtc_mask(crtc)))
			continue;

		plane_state = drm_atomic_get_new_plane_state(state, plane);
		if (!plane_state)
			plane_state = plane->state;

		enable = plane_state->crtc && plane_state->visible;
		zpos = plane_state->normalized_zpos;
		x = plane_state->dst.x1;
		y = plane_state->dst.y1;
		w = drm_rect_width(&plane_state->dst);
		h = drm_rect_height(&plane_state->dst);

		DRM_DEBUG_DRIVER("  plane %d: chan=%d ovl=%d en=%d zpos=%d x=%d y=%d w=%d h=%d\n",
				 plane->base.id, layer->index, layer->overlay,
				 enable, zpos, x, y, w, h);

		if (!enable)
			continue;

		if (layer->type == SUN8I_LAYER_TYPE_VI && layer->channel == 0) {
			vi_w = drm_rect_width(&plane_state->dst);
			vi_h = drm_rect_height(&plane_state->dst);
		}

		/* Route layer to pipe based on zpos */
		route |= layer->index << SUN8I_MIXER_BLEND_ROUTE_PIPE_SHIFT(zpos);
		pipe_en |= SUN8I_MIXER_BLEND_PIPE_CTL_EN(zpos);

		regmap_write(bld_regs,
			     SUN8I_MIXER_BLEND_ATTR_COORD(bld_base, zpos),
			     SUN8I_MIXER_COORD(x, y));
		regmap_write(bld_regs,
			     SUN8I_MIXER_BLEND_ATTR_INSIZE(bld_base, zpos),
			     SUN8I_MIXER_SIZE(w, h));

		/*
		 * Every blend register stays source-over (MODE_DEF), which
		 * multiplies the source by its alpha unless its pipe is marked
		 * premultiplied. "None" is the UI layer's alpha mode. A plane
		 * without the property keeps the old behaviour (Coverage).
		 */
		if (plane->blend_mode_property &&
		    plane_state->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI)
			premul |= BIT(zpos);
	}

	regmap_write(bld_regs, SUN8I_MIXER_BLEND_PREMULTIPLY(bld_base), premul);
	regmap_write(bld_regs, SUN8I_MIXER_BLEND_ROUTE(bld_base), route);
	regmap_write(bld_regs, SUN8I_MIXER_BLEND_PIPE_CTL(bld_base),
		     pipe_en | SUN8I_MIXER_BLEND_PIPE_CTL_FC_EN(0));

	if (mixer->cfg->has_dcsc) {
		struct drm_crtc_state *crtc_state =
			drm_atomic_get_new_crtc_state(state, crtc);

		if (crtc_state && crtc_state->color_mgmt_changed)
			sun8i_mixer_set_ctm(mixer, crtc_state->ctm);
	}

	/* every commit: the VI plane's size or visibility may have changed */
	if (mixer->cfg->has_lti)
		sun8i_mixer_set_lti(mixer, crtc->state->sharpness_strength,
				    vi_w, vi_h);
	if (mixer->cfg->has_ase)
		sun8i_mixer_set_ase(mixer,
				    to_sun4i_crtc_state(crtc->state)->saturation,
				    vi_w, vi_h);
	if (mixer->fce)
		sun8i_fce_set(mixer,
			      to_sun4i_crtc_state(crtc->state)->auto_contrast,
			      vi_w, vi_h);
	if (mixer->cfg->has_bws)
		sun8i_mixer_set_bws(mixer,
				    to_sun4i_crtc_state(crtc->state)->bw_stretch,
				    vi_w, vi_h);
	if (mixer->cfg->has_peak)
		sun8i_mixer_set_peak(mixer,
				     to_sun4i_crtc_state(crtc->state)->peaking,
				     vi_w, vi_h);
	if (mixer->cfg->has_fcc)
		sun8i_mixer_set_fcc(mixer,
				    to_sun4i_crtc_state(crtc->state)->fancy_color,
				    vi_w, vi_h);

	/* latches the double-buffered registers, the matrix included */
	if (mixer->cfg->de_type != SUN8I_MIXER_DE33)
		regmap_write(engine->regs, SUN8I_MIXER_GLOBAL_DBUFF,
			     SUN8I_MIXER_GLOBAL_DBUFF_ENABLE);
}

static struct drm_plane **sun8i_layers_init(struct drm_device *drm,
					    struct sunxi_engine *engine)
{
	struct drm_plane **planes;
	struct sun8i_mixer *mixer = engine_to_sun8i_mixer(engine);
	int plane_cnt = mixer->cfg->ui_num + mixer->cfg->vi_num;
	enum drm_plane_type type;
	unsigned int phy_index;
	int i;

	planes = devm_kzalloc_objs(drm->dev, *planes, plane_cnt + 1);
	if (!planes)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < mixer->cfg->vi_num; i++) {
		struct sun8i_layer *layer;

		if (i == 0 && !mixer->cfg->ui_num)
			type = DRM_PLANE_TYPE_PRIMARY;
		else
			type = DRM_PLANE_TYPE_OVERLAY;

		phy_index = i;
		if (mixer->cfg->de_type == SUN8I_MIXER_DE33)
			phy_index = mixer->cfg->map[i];

		layer = sun8i_vi_layer_init_one(drm, type, mixer->engine.regs,
						i, phy_index, plane_cnt,
						&mixer->cfg->lay_cfg);
		if (IS_ERR(layer)) {
			dev_err(drm->dev,
				"Couldn't initialize overlay plane\n");
			return ERR_CAST(layer);
		}

		planes[i] = &layer->plane;
	}

	for (i = 0; i < mixer->cfg->ui_num; i++) {
		unsigned int index = mixer->cfg->vi_num + i;
		struct sun8i_layer *layer;

		if (i == 0)
			type = DRM_PLANE_TYPE_PRIMARY;
		else if (i == mixer->cfg->ui_num - 1 && mixer->cfg->ui_num > 2)
			type = DRM_PLANE_TYPE_CURSOR;
		else
			type = DRM_PLANE_TYPE_OVERLAY;

		phy_index = index;
		if (mixer->cfg->de_type == SUN8I_MIXER_DE33)
			phy_index = mixer->cfg->map[index];

		layer = sun8i_ui_layer_init_one(drm, type, mixer->engine.regs,
						index, phy_index, plane_cnt,
						&mixer->cfg->lay_cfg);
		if (IS_ERR(layer)) {
			dev_err(drm->dev, "Couldn't initialize %s plane\n",
				i ? "overlay" : "primary");
			return ERR_CAST(layer);
		}

		planes[index] = &layer->plane;
	}

	return planes;
}

static void sun8i_mixer_mode_set(struct sunxi_engine *engine,
				 const struct drm_display_mode *mode)
{
	struct sun8i_mixer *mixer = engine_to_sun8i_mixer(engine);
	struct regmap *bld_regs;
	u32 bld_base, size, val;
	bool interlaced;

	bld_base = sun8i_blender_base(mixer);
	bld_regs = sun8i_blender_regmap(mixer);
	interlaced = !!(mode->flags & DRM_MODE_FLAG_INTERLACE);
	size = SUN8I_MIXER_SIZE(mode->hdisplay, mode->vdisplay);

	DRM_DEBUG_DRIVER("Updating global size W: %u H: %u\n",
			 mode->hdisplay, mode->vdisplay);

	if (mixer->cfg->de_type == SUN8I_MIXER_DE33)
		regmap_write(mixer->top_regs, SUN50I_MIXER_GLOBAL_SIZE, size);
	else
		regmap_write(mixer->engine.regs, SUN8I_MIXER_GLOBAL_SIZE, size);

	regmap_write(bld_regs, SUN8I_MIXER_BLEND_OUTSIZE(bld_base), size);

	if (interlaced)
		val = SUN8I_MIXER_BLEND_OUTCTL_INTERLACED;
	else
		val = 0;

	regmap_update_bits(bld_regs, SUN8I_MIXER_BLEND_OUTCTL(bld_base),
			   SUN8I_MIXER_BLEND_OUTCTL_INTERLACED, val);

	DRM_DEBUG_DRIVER("Switching display mixer interlaced mode %s\n",
			 interlaced ? "on" : "off");
}

static void sun8i_mixer_wb_reset_put(void *rst)
{
	reset_control_assert(rst);
	reset_control_put(rst);
}

/*
 * The DE2 writeback block: its registers ("wb", DE_BASE + 0x10000), its two
 * clocks ("bus-wb", "wb") and its reset (the node's second reset). Without
 * all of them in the device tree the block cannot run (unclocked, it drops
 * every write), so no connector is registered. The reset is shared: on the
 * H3 and A83T mixer 1 sits on the same line (ccu-sun8i-de2.c).
 */
static int sun8i_mixer_wb_bind(struct device *dev, struct drm_device *drm,
			       struct sun8i_mixer *mixer)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct reset_control *rst;
	void __iomem *regs;
	struct clk *clk;
	int ret;

	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "wb") == NULL)
		return -ENODEV;
	regs = devm_platform_ioremap_resource_byname(pdev, "wb");
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	rst = of_reset_control_get_shared_by_index(dev->of_node, 1);
	if (IS_ERR(rst))
		return PTR_ERR(rst);
	ret = reset_control_deassert(rst);
	if (ret) {
		reset_control_put(rst);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, sun8i_mixer_wb_reset_put, rst);
	if (ret)
		return ret;

	clk = devm_clk_get_enabled(dev, "bus-wb");
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	clk = devm_clk_get_enabled(dev, "wb");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	return sun8i_wb_init(drm, mixer, regs);
}

static void sun8i_mixer_vblank_quirk(struct sunxi_engine *engine)
{
	struct sun8i_mixer *mixer = engine_to_sun8i_mixer(engine);

	if (mixer->wb)
		sun8i_wb_finish(mixer->wb);
	if (mixer->fce)
		sun8i_fce_vblank(mixer);
}

/* The CRTC went off or came up: a writeback capture node learns it */
static void sun8i_mixer_crtc_changed(struct sunxi_engine *engine, bool on,
				     const struct drm_display_mode *mode)
{
	struct sun8i_mixer *mixer = engine_to_sun8i_mixer(engine);

	if (mixer->wb)
		sun8i_wb_crtc_changed(mixer->wb, on, on ? mode->hdisplay : 0,
				      on ? mode->vdisplay : 0);
}

/*
 * RGB to BT.601 limited-range YCbCr for a TV encoder, rows Y, Cb, Cr in the
 * DCSC's format (0x400 = 1.0, 13-bit two's complement; the constant 16.5 and
 * 128.5 with rounding): the A10 backend's sunxi_rgb2yuv_coef at DE2 scale.
 */
static const u32 sun8i_mixer_rgb2yuv_bt601[3][4] = {
	{ 0x00107, 0x00204, 0x00064, 0x04200 },
	{ 0x01f68, 0x01ed6, 0x001c2, 0x20200 },
	{ 0x001c2, 0x01e87, 0x01fb7, 0x20200 },
};

static void sun8i_mixer_apply_color_correction(struct sunxi_engine *engine)
{
	struct sun8i_mixer *mixer = engine_to_sun8i_mixer(engine);
	int row, col;

	if (!mixer->cfg->has_tv_csc)
		return;

	for (row = 0; row < 3; row++)
		for (col = 0; col < 4; col++)
			regmap_write(engine->regs, SUN8I_MIXER_DCSC_COEF(row, col),
				     sun8i_mixer_rgb2yuv_bt601[row][col]);
	regmap_write(engine->regs, SUN8I_MIXER_DCSC_EN,
		     SUN8I_MIXER_DCSC_EN_ENABLE);
}

static void sun8i_mixer_disable_color_correction(struct sunxi_engine *engine)
{
	struct sun8i_mixer *mixer = engine_to_sun8i_mixer(engine);

	if (mixer->cfg->has_tv_csc)
		regmap_write(engine->regs, SUN8I_MIXER_DCSC_EN, 0);
}

static const struct sunxi_engine_ops sun8i_engine_ops = {
	.commit				= sun8i_mixer_commit,
	.layers_init			= sun8i_layers_init,
	.mode_set			= sun8i_mixer_mode_set,
	.vblank_quirk			= sun8i_mixer_vblank_quirk,
	.crtc_changed			= sun8i_mixer_crtc_changed,
	.apply_color_correction		= sun8i_mixer_apply_color_correction,
	.disable_color_correction	= sun8i_mixer_disable_color_correction,
};

static const struct regmap_config sun8i_mixer_regmap_config = {
	.name		= "layers",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= 0xffffc, /* guessed */
};

static const struct regmap_config sun8i_top_regmap_config = {
	.name		= "top",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= 0x3c,
};

static const struct regmap_config sun8i_disp_regmap_config = {
	.name		= "display",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= 0x20000,
};

static int sun8i_mixer_of_get_id(struct device_node *node)
{
	struct device_node *ep, *remote;
	struct of_endpoint of_ep;

	/* Output port is 1, and we want the first endpoint. */
	ep = of_graph_get_endpoint_by_regs(node, 1, -1);
	if (!ep)
		return -EINVAL;

	remote = of_graph_get_remote_endpoint(ep);
	of_node_put(ep);
	if (!remote)
		return -EINVAL;

	of_graph_parse_endpoint(remote, &of_ep);
	of_node_put(remote);
	return of_ep.id;
}

static void sun8i_mixer_init(struct sun8i_mixer *mixer)
{
	struct regmap *top_regs, *disp_regs;
	unsigned int base = sun8i_blender_base(mixer);
	int plane_cnt, i;

	if (mixer->cfg->de_type == SUN8I_MIXER_DE33) {
		top_regs = mixer->top_regs;
		disp_regs = mixer->disp_regs;
	} else {
		top_regs = mixer->engine.regs;
		disp_regs = mixer->engine.regs;
	}

	/* Enable the mixer */
	regmap_write(top_regs, SUN8I_MIXER_GLOBAL_CTL,
		     SUN8I_MIXER_GLOBAL_CTL_RT_EN);

	if (mixer->cfg->de_type == SUN8I_MIXER_DE33)
		regmap_write(top_regs, SUN50I_MIXER_GLOBAL_CLK, 1);

	/* Set background color to black */
	regmap_write(disp_regs, SUN8I_MIXER_BLEND_BKCOLOR(base),
		     SUN8I_MIXER_BLEND_COLOR_BLACK);

	/*
	 * Set fill color of bottom plane to black. Generally not needed
	 * except when VI plane is at bottom (zpos = 0) and enabled.
	 */
	regmap_write(disp_regs, SUN8I_MIXER_BLEND_PIPE_CTL(base),
		     SUN8I_MIXER_BLEND_PIPE_CTL_FC_EN(0));
	regmap_write(disp_regs, SUN8I_MIXER_BLEND_ATTR_FCOLOR(base, 0),
		     SUN8I_MIXER_BLEND_COLOR_BLACK);

	plane_cnt = mixer->cfg->vi_num + mixer->cfg->ui_num;
	for (i = 0; i < plane_cnt; i++)
		regmap_write(disp_regs,
			     SUN8I_MIXER_BLEND_MODE(base, i),
			     SUN8I_MIXER_BLEND_MODE_DEF);

	regmap_update_bits(disp_regs, SUN8I_MIXER_BLEND_PIPE_CTL(base),
			   SUN8I_MIXER_BLEND_PIPE_CTL_EN_MSK, 0);
}

static int sun8i_mixer_bind(struct device *dev, struct device *master,
			      void *data)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct drm_device *drm = data;
	struct sun4i_drv *drv = drm->dev_private;
	struct sun8i_mixer *mixer;
	void __iomem *regs;
	int i, ret;

	/*
	 * The mixer uses single 32-bit register to store memory
	 * addresses, so that it cannot deal with 64-bit memory
	 * addresses.
	 * Restrict the DMA mask so that the mixer won't be
	 * allocated some memory that is too high.
	 */
	ret = dma_set_mask(dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(dev, "Cannot do 32-bit DMA.\n");
		return ret;
	}

	mixer = devm_kzalloc_obj(dev, *mixer);
	if (!mixer)
		return -ENOMEM;
	dev_set_drvdata(dev, mixer);
	mixer->engine.ops = &sun8i_engine_ops;
	mixer->engine.node = dev->of_node;

	/*
	 * This assume we have the same DMA constraints for all our the
	 * devices in our pipeline (all the backends, but also the
	 * frontends). This sounds bad, but it has always been the case
	 * for us, and DRM doesn't do per-device allocation either, so
	 * we would need to fix DRM first...
	 *
	 * Always use the first bound backend as the DMA device. While
	 * our device trees always have all backends enabled, some in
	 * the wild may actually have the first one disabled. If both
	 * are enabled, the order in which they are bound is guaranteed
	 * since the driver adds components in order.
	 */
	if (drm_dev_dma_dev(drm) == drm->dev)
		drm_dev_set_dma_dev(drm, dev);

	/*
	 * While this function can fail, we shouldn't do anything
	 * if this happens. Some early DE2 DT entries don't provide
	 * mixer id but work nevertheless because matching between
	 * TCON and mixer is done by comparing node pointers (old
	 * way) instead comparing ids. If this function fails and
	 * id is needed, it will fail during id matching anyway.
	 */
	mixer->engine.id = sun8i_mixer_of_get_id(dev->of_node);

	mixer->cfg = of_device_get_match_data(dev);
	if (!mixer->cfg)
		return -EINVAL;
	mixer->engine.has_ctm = mixer->cfg->has_dcsc;
	mixer->engine.has_sharpness = mixer->cfg->has_lti;
	mixer->engine.has_saturation = mixer->cfg->has_ase;
	mixer->engine.has_bw_stretch = mixer->cfg->has_bws;
	mixer->engine.has_peaking = mixer->cfg->has_peak;
	mixer->engine.has_fancy_color = mixer->cfg->has_fcc;
	if (mixer->cfg->has_fce) {
		mixer->fce = devm_kzalloc(dev, sizeof(*mixer->fce), GFP_KERNEL);
		if (!mixer->fce)
			return -ENOMEM;
		spin_lock_init(&mixer->fce->lock);
		mixer->engine.has_auto_contrast = true;
	}

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	mixer->engine.regs = devm_regmap_init_mmio(dev, regs,
						   &sun8i_mixer_regmap_config);
	if (IS_ERR(mixer->engine.regs)) {
		dev_err(dev, "Couldn't create the mixer regmap\n");
		return PTR_ERR(mixer->engine.regs);
	}

	if (mixer->cfg->de_type == SUN8I_MIXER_DE33) {
		regs = devm_platform_ioremap_resource_byname(pdev, "top");
		if (IS_ERR(regs))
			return PTR_ERR(regs);

		mixer->top_regs = devm_regmap_init_mmio(dev, regs,
							&sun8i_top_regmap_config);
		if (IS_ERR(mixer->top_regs)) {
			dev_err(dev, "Couldn't create the top regmap\n");
			return PTR_ERR(mixer->top_regs);
		}

		regs = devm_platform_ioremap_resource_byname(pdev, "display");
		if (IS_ERR(regs))
			return PTR_ERR(regs);

		mixer->disp_regs = devm_regmap_init_mmio(dev, regs,
							 &sun8i_disp_regmap_config);
		if (IS_ERR(mixer->disp_regs)) {
			dev_err(dev, "Couldn't create the disp regmap\n");
			return PTR_ERR(mixer->disp_regs);
		}
	}

	/* Shared: the H3's and A83T's mixer 1 is reset with the writeback unit */
	mixer->reset = devm_reset_control_get_shared(dev, NULL);
	if (IS_ERR(mixer->reset)) {
		dev_err(dev, "Couldn't get our reset line\n");
		return PTR_ERR(mixer->reset);
	}

	ret = reset_control_deassert(mixer->reset);
	if (ret) {
		dev_err(dev, "Couldn't deassert our reset line\n");
		return ret;
	}

	mixer->bus_clk = devm_clk_get(dev, "bus");
	if (IS_ERR(mixer->bus_clk)) {
		dev_err(dev, "Couldn't get the mixer bus clock\n");
		ret = PTR_ERR(mixer->bus_clk);
		goto err_assert_reset;
	}
	clk_prepare_enable(mixer->bus_clk);

	mixer->mod_clk = devm_clk_get(dev, "mod");
	if (IS_ERR(mixer->mod_clk)) {
		dev_err(dev, "Couldn't get the mixer module clock\n");
		ret = PTR_ERR(mixer->mod_clk);
		goto err_disable_bus_clk;
	}

	/*
	 * It seems that we need to enforce that rate for whatever
	 * reason for the mixer to be functional. Make sure it's the
	 * case.
	 */
	if (mixer->cfg->mod_rate)
		clk_set_rate(mixer->mod_clk, mixer->cfg->mod_rate);

	clk_prepare_enable(mixer->mod_clk);

	list_add_tail(&mixer->engine.list, &drv->engine_list);

	/* Reset registers and disable unused sub-engines */
	if (mixer->cfg->de_type == SUN8I_MIXER_DE3) {
		for (i = 0; i < DE3_MIXER_UNIT_SIZE; i += 4)
			regmap_write(mixer->engine.regs, i, 0);

		regmap_write(mixer->engine.regs, SUN50I_MIXER_FCE_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_PEAK_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_LCTI_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_BLS_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_FCC_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_DNS_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_DRC_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_FMT_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_CDC0_EN, 0);
		regmap_write(mixer->engine.regs, SUN50I_MIXER_CDC1_EN, 0);
	} else if (mixer->cfg->de_type == SUN8I_MIXER_DE2) {
		for (i = 0; i < DE2_MIXER_UNIT_SIZE; i += 4)
			regmap_write(mixer->engine.regs, i, 0);

		regmap_write(mixer->engine.regs, SUN8I_MIXER_FCE_EN, 0);
		regmap_write(mixer->engine.regs, SUN8I_MIXER_BWS_EN, 0);
		regmap_write(mixer->engine.regs, SUN8I_MIXER_LTI_EN, 0);
		regmap_write(mixer->engine.regs, SUN8I_MIXER_PEAK_EN, 0);
		regmap_write(mixer->engine.regs, SUN8I_MIXER_ASE_EN, 0);
		regmap_write(mixer->engine.regs, SUN8I_MIXER_FCC_EN, 0);
		regmap_write(mixer->engine.regs, SUN8I_MIXER_DCSC_EN, 0);
	}

	sun8i_mixer_init(mixer);

	/* The writeback connector, when the device tree describes the block */
	if (mixer->cfg->has_wb) {
		ret = sun8i_mixer_wb_bind(dev, drm, mixer);
		if (ret)
			dev_info(dev, "no writeback connector: %d\n", ret);
	}

	return 0;

err_disable_bus_clk:
	clk_disable_unprepare(mixer->bus_clk);
err_assert_reset:
	reset_control_assert(mixer->reset);
	return ret;
}

static void sun8i_mixer_unbind(struct device *dev, struct device *master,
				 void *data)
{
	struct sun8i_mixer *mixer = dev_get_drvdata(dev);

	list_del(&mixer->engine.list);

	clk_disable_unprepare(mixer->mod_clk);
	clk_disable_unprepare(mixer->bus_clk);
	reset_control_assert(mixer->reset);
}

static const struct component_ops sun8i_mixer_ops = {
	.bind	= sun8i_mixer_bind,
	.unbind	= sun8i_mixer_unbind,
};

static int sun8i_mixer_probe(struct platform_device *pdev)
{
	return component_add(&pdev->dev, &sun8i_mixer_ops);
}

static void sun8i_mixer_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &sun8i_mixer_ops);
}

static const struct sun8i_mixer_cfg sun8i_a83t_mixer0_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER0_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0xf,
		.scanline_yuv	= 2048,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.ui_num		= 3,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun8i_a83t_mixer1_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER1_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0x3,
		.scanline_yuv	= 2048,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.ui_num		= 1,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun8i_h3_mixer0_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER0_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0xf,
		.scanline_yuv	= 2048,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 432000000,
	.ui_num		= 3,
	.vi_num		= 1,
	.has_wb		= true,
	.has_dcsc	= true,
	.has_lti	= true,
	.has_ase	= true,
	.has_fce	= true,
	.has_bws	= true,
	.has_peak	= true,
	.has_fcc	= true,
};

/*
 * H3/H5 DE2 mixer 1: one VI and one UI channel, both scaled, the BSP's
 * second (TV) mixer. Its output matrix serves the TV encoder.
 */
static const struct sun8i_mixer_cfg sun8i_h3_mixer1_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER1_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0x3,
		.scanline_yuv	= 2048,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 432000000,
	.ui_num		= 1,
	.vi_num		= 1,
	.has_tv_csc	= true,
};

static const struct sun8i_mixer_cfg sun8i_r40_mixer0_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER0_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0xf,
		.scanline_yuv	= 2048,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 297000000,
	.ui_num		= 3,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun8i_r40_mixer1_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER1_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0x3,
		.scanline_yuv	= 2048,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 297000000,
	.ui_num		= 1,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun8i_v3s_mixer_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER0_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 2,
		.scaler_mask	= 0x3,
		.scanline_yuv	= 1024,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 150000000,
	.vi_num		= 2,
	.ui_num		= 1,
};

static const struct sun8i_mixer_cfg sun20i_d1_mixer0_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_D1_MIXER0_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0x3,
		.scanline_yuv	= 2048,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 297000000,
	.ui_num		= 1,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun20i_d1_mixer1_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER1_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0x1,
		.scanline_yuv	= 1024,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 297000000,
	.ui_num		= 0,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun50i_a64_mixer0_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER0_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0xf,
		.scanline_yuv	= 4096,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 297000000,
	.ui_num		= 3,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun50i_a64_mixer1_cfg = {
	.lay_cfg = {
		.ccsc		= CCSC_MIXER1_LAYOUT,
		.de_type	= SUN8I_MIXER_DE2,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0x3,
		.scanline_yuv	= 2048,
		.de2_fcc_alpha	= 1,
	},
	.de_type	= SUN8I_MIXER_DE2,
	.mod_rate	= 297000000,
	.ui_num		= 1,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun50i_h6_mixer0_cfg = {
	.lay_cfg = {
		.de_type	= SUN8I_MIXER_DE3,
		.vi_scaler_num	= 1,
		.scaler_mask	= 0xf,
		.scanline_yuv	= 4096,
	},
	.de_type	= SUN8I_MIXER_DE3,
	.mod_rate	= 600000000,
	.ui_num		= 3,
	.vi_num		= 1,
};

static const struct sun8i_mixer_cfg sun50i_h616_mixer0_cfg = {
	.lay_cfg = {
		.de_type	= SUN8I_MIXER_DE33,
		.scaler_mask	= 0xf,
		.scanline_yuv	= 4096,
	},
	.de_type	= SUN8I_MIXER_DE33,
	.mod_rate	= 600000000,
	.ui_num		= 3,
	.vi_num		= 1,
	.map		= {0, 6, 7, 8},
};

static const struct of_device_id sun8i_mixer_of_table[] = {
	{
		.compatible = "allwinner,sun8i-a83t-de2-mixer-0",
		.data = &sun8i_a83t_mixer0_cfg,
	},
	{
		.compatible = "allwinner,sun8i-a83t-de2-mixer-1",
		.data = &sun8i_a83t_mixer1_cfg,
	},
	{
		.compatible = "allwinner,sun8i-h3-de2-mixer-0",
		.data = &sun8i_h3_mixer0_cfg,
	},
	{
		.compatible = "allwinner,sun8i-h3-de2-mixer-1",
		.data = &sun8i_h3_mixer1_cfg,
	},
	{
		.compatible = "allwinner,sun8i-r40-de2-mixer-0",
		.data = &sun8i_r40_mixer0_cfg,
	},
	{
		.compatible = "allwinner,sun8i-r40-de2-mixer-1",
		.data = &sun8i_r40_mixer1_cfg,
	},
	{
		.compatible = "allwinner,sun8i-v3s-de2-mixer",
		.data = &sun8i_v3s_mixer_cfg,
	},
	{
		.compatible = "allwinner,sun20i-d1-de2-mixer-0",
		.data = &sun20i_d1_mixer0_cfg,
	},
	{
		.compatible = "allwinner,sun20i-d1-de2-mixer-1",
		.data = &sun20i_d1_mixer1_cfg,
	},
	{
		.compatible = "allwinner,sun50i-a64-de2-mixer-0",
		.data = &sun50i_a64_mixer0_cfg,
	},
	{
		.compatible = "allwinner,sun50i-a64-de2-mixer-1",
		.data = &sun50i_a64_mixer1_cfg,
	},
	{
		.compatible = "allwinner,sun50i-h6-de3-mixer-0",
		.data = &sun50i_h6_mixer0_cfg,
	},
	{
		.compatible = "allwinner,sun50i-h616-de33-mixer-0",
		.data = &sun50i_h616_mixer0_cfg,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, sun8i_mixer_of_table);

static struct platform_driver sun8i_mixer_platform_driver = {
	.probe		= sun8i_mixer_probe,
	.remove		= sun8i_mixer_remove,
	.driver		= {
		.name		= "sun8i-mixer",
		.of_match_table	= sun8i_mixer_of_table,
	},
};
module_platform_driver(sun8i_mixer_platform_driver);

MODULE_AUTHOR("Icenowy Zheng <icenowy@aosc.io>");
MODULE_DESCRIPTION("Allwinner DE2 Mixer driver");
MODULE_LICENSE("GPL");
