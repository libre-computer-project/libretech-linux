// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 * Copyright (C) 2014 Endless Mobile
 *
 * Written by:
 *     Jasper St. Pierre <jstpierre@mecheye.net>
 */

#include <linux/bitfield.h>
#include <linux/of.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_device.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>

#include <linux/soc/amlogic/meson-canvas.h>

#include "meson_overlay.h"
#include "meson_plane.h"
#include "meson_registers.h"
#include "meson_viu.h"
#include "meson_osd_afbcd.h"

/* OSD scaler macros are in meson_viu.h */

struct meson_plane {
	struct drm_plane base;
	struct meson_drm *priv;
	bool enabled;
};
#define to_meson_plane(x) container_of(x, struct meson_plane, base)

struct meson_plane_state {
	struct drm_plane_state base;
	struct meson_vd1_pipe pipe;
};
#define to_meson_plane_state(x) \
	container_of(x, struct meson_plane_state, base)

static struct drm_plane_state *
meson_plane_create_state(struct drm_plane *plane)
{
	struct meson_plane_state *mps;

	mps = kzalloc_obj(*mps);
	if (!mps)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_plane_state_init(&mps->base, plane);
	return &mps->base;
}

static struct drm_plane_state *
meson_plane_duplicate_state(struct drm_plane *plane)
{
	struct meson_plane_state *old = to_meson_plane_state(plane->state);
	struct meson_plane_state *mps;

	mps = kzalloc_obj(*mps);
	if (!mps)
		return NULL;

	__drm_atomic_helper_plane_duplicate_state(plane, &mps->base);
	mps->pipe = old->pipe;
	return &mps->base;
}

static void meson_plane_destroy_state(struct drm_plane *plane,
				      struct drm_plane_state *state)
{
	struct meson_plane_state *mps = to_meson_plane_state(state);

	__drm_atomic_helper_plane_destroy_state(state);
	kfree(mps);
}

#define FRAC_16_16(mult, div)    (((mult) << 16) / (div))

static int meson_plane_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct meson_plane *meson_plane = to_meson_plane(plane);
	struct drm_plane_state *new_plane_state = drm_atomic_get_new_plane_state(state,
										 plane);
	struct drm_framebuffer *fb = new_plane_state->fb;
	struct drm_gem_dma_object *gem;
	struct drm_crtc_state *crtc_state;
	u32 alignment = 8;
	int ret;

	if (!new_plane_state->crtc)
		return 0;

	if (meson_vpu_is_compatible(meson_plane->priv, VPU_COMPATIBLE_G12A)) {
		ret = meson_hdr2_pipe_check_rgb(plane, state,
						&to_meson_plane_state(new_plane_state)->pipe);
		if (ret)
			return ret;
	}

	crtc_state = drm_atomic_get_crtc_state(state,
					       new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	/*
	 * Allow :
	 * - Upscaling up to 5x, vertical and horizontal
	 * - Downscaling up to 5x, vertical and horizontal
	 * - Final coordinates must match crtc size
	 */
	ret = drm_atomic_helper_check_plane_state(new_plane_state,
						  crtc_state,
						  FRAC_16_16(1, 5),
						  FRAC_16_16(5, 1),
						  false, true);
	if (ret)
		return ret;

	/*
	 * The scanout canvas this fb is programmed into holds (stride+7)>>3
	 * words in a 12-bit field and the height in a 13-bit one
	 * (meson-canvas.h), and this plane's fb->pitches[0] and fb->height go
	 * into those two fields directly. An fb past either does not get a
	 * wider field: at a 32768 B pitch the word count is 4096 and the
	 * overflow lands in the height, and at 8192 lines the height lands in
	 * the wrap field -- so the entry stops describing this fb at all, and
	 * the flip that follows scans out a buffer whose canvas says something
	 * else, with no error anywhere. atomic_check is the last place this can
	 * still fail cleanly, and a TEST_ONLY commit reaches this same path.
	 */
	if (fb) {
		u32 pitch = fb->pitches[0];
		u32 fh = fb->height;
		bool refused = false;

		/* Name the axis that actually offended. The first version printed
		 * both numbers under one "past the canvas entry" verb, so a refusal
		 * that was about the stride arrived saying "768 lines past the canvas
		 * entry" for a height comfortably inside the field -- and a
		 * diagnostic that indicts an innocent parameter is how the next
		 * reader chases the wrong one. */
		if (pitch > MESON_CANVAS_MAX_STRIDE) {
			DRM_DEV_ERROR(plane->dev->dev,
				      "osd1: plane %u stride %u B past the canvas stride field (max %d B)\n",
				      plane->base.id, pitch, MESON_CANVAS_MAX_STRIDE);
			refused = true;
		}
		if (fh > MESON_CANVAS_MAX_HEIGHT) {
			DRM_DEV_ERROR(plane->dev->dev,
				      "osd1: plane %u height %u lines past the canvas height field (max %d lines)\n",
				      plane->base.id, fh, MESON_CANVAS_MAX_HEIGHT);
			refused = true;
		}
		if (refused)
			return -EINVAL;

		if (fb->modifier != DRM_FORMAT_MOD_LINEAR)
			alignment = meson_vpu_is_compatible(meson_plane->priv,
							    VPU_COMPATIBLE_G12A) ? 64 : 16;

		gem = drm_fb_dma_get_gem_obj(fb, 0);
		if (!IS_ALIGNED(gem->dma_addr + fb->offsets[0], alignment))
			return -EINVAL;
	}

	return 0;
}

#define MESON_MOD_AFBC_VALID_BITS (AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |	\
				   AFBC_FORMAT_MOD_BLOCK_SIZE_32x8 |	\
				   AFBC_FORMAT_MOD_YTR |		\
				   AFBC_FORMAT_MOD_SPARSE |		\
				   AFBC_FORMAT_MOD_SPLIT)

/* Takes a fixed 16.16 number and converts it to integer. */
static inline int64_t fixed16_to_int(int64_t value)
{
	return value >> 16;
}

static u32 meson_g12a_afbcd_line_stride(struct meson_drm *priv)
{
	u32 line_stride = 0;

	switch (priv->afbcd.format) {
	case DRM_FORMAT_RGB565:
		line_stride = ((priv->viu.osd1_width << 4) + 127) >> 7;
		break;
	case DRM_FORMAT_RGB888:
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_RGBA8888:
	case DRM_FORMAT_BGRX8888:
	case DRM_FORMAT_BGRA8888:
		line_stride = ((priv->viu.osd1_width << 5) + 127) >> 7;
		break;
	}

	return ((line_stride + 1) >> 1) << 1;
}

static void meson_plane_atomic_update(struct drm_plane *plane,
				      struct drm_atomic_commit *state)
{
	struct meson_plane *meson_plane = to_meson_plane(plane);
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state,
									   plane);
	struct drm_rect dest = drm_plane_state_dest(new_state);
	struct meson_drm *priv = meson_plane->priv;
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_gem_dma_object *gem;
	unsigned long flags;
	int vsc_ini_rcv_num, vsc_ini_rpt_p0_num;
	int vsc_bot_rcv_num, vsc_bot_rpt_p0_num;
	int hsc_ini_rcv_num, hsc_ini_rpt_p0_num;
	int hf_phase_step, vf_phase_step;
	u64 vf_phase_step64;
	int src_w, src_h, dst_w, dst_h;
	int bot_ini_phase;
	int hf_bank_len;
	int vf_bank_len;
	u8 canvas_id_osd1;

	/*
	 * Update Coordinates
	 * Update Formats
	 * Update Buffer
	 * Enable Plane
	 */
	spin_lock_irqsave(&priv->drm->event_lock, flags);

	/* Check if AFBC decoder is required for this buffer */
	if (priv->afbcd.ops && drm_is_afbc(fb->modifier))
		priv->viu.osd1_afbcd = true;
	else
		priv->viu.osd1_afbcd = false;

	/* Enable OSD and BLK0, set global alpha from plane state */
	priv->viu.osd1_ctrl_stat = OSD_ENABLE |
				   (((new_state->alpha + 1) >> 8) << OSD_GLOBAL_ALPHA_SHIFT) |
				   OSD_BLK0_ENABLE;

	priv->viu.osd1_ctrl_stat2 = readl(priv->io_base +
					  _REG(VIU_OSD1_CTRL_STAT2));

	canvas_id_osd1 = priv->canvas_id_osd1;

	/* Set up BLK0 to point to the right canvas */
	priv->viu.osd1_blk0_cfg[0] = canvas_id_osd1 << OSD_CANVAS_SEL;

	if (priv->viu.osd1_afbcd) {
		if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
			/* This is the internal decoding memory address */
			priv->viu.osd1_blk1_cfg4 = MESON_G12A_AFBCD_OUT_ADDR;
			priv->viu.osd1_blk0_cfg[0] |= OSD_ENDIANNESS_BE;
			priv->viu.osd1_ctrl_stat2 |= OSD_PENDING_STAT_CLEAN;
			priv->viu.osd1_ctrl_stat |= VIU_OSD1_CFG_SYN_EN;
		}

		if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM)) {
			priv->viu.osd1_blk0_cfg[0] |= OSD_ENDIANNESS_LE;
			priv->viu.osd1_ctrl_stat2 |= OSD_DPATH_MALI_AFBCD;
		}
	} else {
		priv->viu.osd1_blk0_cfg[0] |= OSD_ENDIANNESS_LE;

		if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM))
			priv->viu.osd1_ctrl_stat2 &= ~OSD_DPATH_MALI_AFBCD;
	}

	/* On GXBB, Use the old non-HDR RGB2YUV converter */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXBB))
		priv->viu.osd1_blk0_cfg[0] |= OSD_OUTPUT_COLOR_RGB;

	if (priv->viu.osd1_afbcd &&
	    meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		priv->viu.osd1_blk0_cfg[0] |= OSD_MALI_SRC_EN |
			priv->afbcd.ops->fmt_to_blk_mode(fb->modifier,
							  fb->format->format);
	} else {
		switch (fb->format->format) {
		case DRM_FORMAT_XRGB8888:
		case DRM_FORMAT_ARGB8888:
			priv->viu.osd1_blk0_cfg[0] |= OSD_BLK_MODE_32 |
						OSD_COLOR_MATRIX_32_ARGB;
			break;
		case DRM_FORMAT_XBGR8888:
		case DRM_FORMAT_ABGR8888:
			priv->viu.osd1_blk0_cfg[0] |= OSD_BLK_MODE_32 |
						OSD_COLOR_MATRIX_32_ABGR;
			break;
		case DRM_FORMAT_RGBA8888:
		case DRM_FORMAT_RGBX8888:
			priv->viu.osd1_blk0_cfg[0] |= OSD_BLK_MODE_32 |
						OSD_COLOR_MATRIX_32_RGBA;
			break;
		case DRM_FORMAT_BGRA8888:
		case DRM_FORMAT_BGRX8888:
			priv->viu.osd1_blk0_cfg[0] |= OSD_BLK_MODE_32 |
						OSD_COLOR_MATRIX_32_BGRA;
			break;
		case DRM_FORMAT_RGB888:
			priv->viu.osd1_blk0_cfg[0] |= OSD_BLK_MODE_24 |
						OSD_COLOR_MATRIX_24_RGB;
			break;
		case DRM_FORMAT_RGB565:
			priv->viu.osd1_blk0_cfg[0] |= OSD_BLK_MODE_16 |
						OSD_COLOR_MATRIX_16_RGB565;
			break;
		}
	}

	switch (fb->format->format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_BGRX8888:
		/* For xRGB variants, replace the pixel's alpha by 0xFF */
		priv->viu.osd1_ctrl_stat2 |= OSD_REPLACE_EN;
		break;
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_RGBA8888:
	case DRM_FORMAT_BGRA8888:
		/* For ARGB variants, use the pixel's alpha */
		priv->viu.osd1_ctrl_stat2 &= ~OSD_REPLACE_EN;
		break;
	}

	/* Pixel blend mode None: the pixel's alpha replaced by 0xFF, as for X formats */
	if (new_state->pixel_blend_mode == DRM_MODE_BLEND_PIXEL_NONE)
		priv->viu.osd1_ctrl_stat2 |= OSD_REPLACE_EN;

	/* Default scaler parameters */
	vsc_bot_rcv_num = 0;
	vsc_bot_rpt_p0_num = 0;
	hf_bank_len = 4;
	vf_bank_len = 4;

	if (new_state->crtc->mode.flags & DRM_MODE_FLAG_INTERLACE) {
		vsc_bot_rcv_num = 6;
		vsc_bot_rpt_p0_num = 2;
	}

	hsc_ini_rcv_num = hf_bank_len;
	vsc_ini_rcv_num = vf_bank_len;
	hsc_ini_rpt_p0_num = (hf_bank_len / 2) - 1;
	vsc_ini_rpt_p0_num = (vf_bank_len / 2) - 1;

	src_w = fixed16_to_int(new_state->src_w);
	src_h = fixed16_to_int(new_state->src_h);
	dst_w = new_state->crtc_w;
	dst_h = new_state->crtc_h;

	/*
	 * When the output is interlaced, the OSD must switch between
	 * each field using the INTERLACE_SEL_ODD (0) of VIU_OSD1_BLK0_CFG_W0
	 * at each vsync.
	 * But the vertical scaler can provide such funtionnality if
	 * is configured for 2:1 scaling with interlace options enabled.
	 */
	if (new_state->crtc->mode.flags & DRM_MODE_FLAG_INTERLACE) {
		dest.y1 /= 2;
		dest.y2 /= 2;
		dst_h /= 2;
	}

	hf_phase_step = ((src_w << 18) / dst_w) << 6;

	/*
	 * #15b: src_h can be as large as 4096 (mode_config.max_height in
	 * meson_drv.c), so src_h << 20 overflows a 32-bit signed int for
	 * src_h >= 2048 -- the identical bug OSD2's scaler had before being
	 * widened to u64 (meson_plane2.c). Do the shift in 64-bit before
	 * narrowing back down for the register field.
	 */
	vf_phase_step64 = ((u64)src_h << 20) / dst_h;

	if (new_state->crtc->mode.flags & DRM_MODE_FLAG_INTERLACE)
		bot_ini_phase = ((vf_phase_step64 / 2) >> 4);
	else
		bot_ini_phase = 0;

	vf_phase_step = (int)(vf_phase_step64 << 4);

	/* In interlaced mode, scaler is always active */
	if (src_h != dst_h || src_w != dst_w) {
		priv->viu.osd_sc_i_wh_m1 = SCI_WH_M1_W(src_w - 1) |
					   SCI_WH_M1_H(src_h - 1);
		priv->viu.osd_sc_o_h_start_end = SCO_HV_START(dest.x1) |
						 SCO_HV_END(dest.x2 - 1);
		priv->viu.osd_sc_o_v_start_end = SCO_HV_START(dest.y1) |
						 SCO_HV_END(dest.y2 - 1);
		/* Enable OSD Scaler */
		priv->viu.osd_sc_ctrl0 = SC_CTRL0_PATH_EN | SC_CTRL0_SEL_OSD1;
	} else {
		priv->viu.osd_sc_i_wh_m1 = 0;
		priv->viu.osd_sc_o_h_start_end = 0;
		priv->viu.osd_sc_o_v_start_end = 0;
		priv->viu.osd_sc_ctrl0 = 0;
	}

	/* In interlaced mode, vertical scaler is always active */
	if (src_h != dst_h) {
		priv->viu.osd_sc_v_ctrl0 =
					VSC_BANK_LEN(vf_bank_len) |
					VSC_TOP_INI_RCV_NUM(vsc_ini_rcv_num) |
					VSC_TOP_RPT_L0_NUM(vsc_ini_rpt_p0_num) |
					VSC_VERTICAL_SCALER_EN;

		if (new_state->crtc->mode.flags & DRM_MODE_FLAG_INTERLACE)
			priv->viu.osd_sc_v_ctrl0 |=
					VSC_BOT_INI_RCV_NUM(vsc_bot_rcv_num) |
					VSC_BOT_RPT_L0_NUM(vsc_bot_rpt_p0_num) |
					VSC_PROG_INTERLACE;

		priv->viu.osd_sc_v_phase_step = SC_PHASE_STEP(vf_phase_step);
		priv->viu.osd_sc_v_ini_phase = VSC_INI_PHASE_BOT(bot_ini_phase);
	} else {
		priv->viu.osd_sc_v_ctrl0 = 0;
		priv->viu.osd_sc_v_phase_step = 0;
		priv->viu.osd_sc_v_ini_phase = 0;
	}

	/* Horizontal scaler is only used if width does not match */
	if (src_w != dst_w) {
		priv->viu.osd_sc_h_ctrl0 =
					HSC_BANK_LENGTH(hf_bank_len) |
					HSC_INI_RCV_NUM0(hsc_ini_rcv_num) |
					HSC_RPT_P0_NUM0(hsc_ini_rpt_p0_num) |
					HSC_HORIZ_SCALER_EN;
		priv->viu.osd_sc_h_phase_step = SC_PHASE_STEP(hf_phase_step);
		priv->viu.osd_sc_h_ini_phase = 0;
	} else {
		priv->viu.osd_sc_h_ctrl0 = 0;
		priv->viu.osd_sc_h_phase_step = 0;
		priv->viu.osd_sc_h_ini_phase = 0;
	}

	/*
	 * The format of these registers is (x2 << 16 | x1),
	 * where x2 is exclusive.
	 * e.g. +30x1920 would be (1919 << 16) | 30
	 */
	priv->viu.osd1_blk0_cfg[1] =
				((fixed16_to_int(new_state->src.x2) - 1) << 16) |
				fixed16_to_int(new_state->src.x1);
	priv->viu.osd1_blk0_cfg[2] =
				((fixed16_to_int(new_state->src.y2) - 1) << 16) |
				fixed16_to_int(new_state->src.y1);
	priv->viu.osd1_blk0_cfg[3] = ((dest.x2 - 1) << 16) | dest.x1;
	priv->viu.osd1_blk0_cfg[4] = ((dest.y2 - 1) << 16) | dest.y1;

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		priv->viu.osd_blend_din0_scope_h = ((dest.x2 - 1) << 16) | dest.x1;
		priv->viu.osd_blend_din0_scope_v = ((dest.y2 - 1) << 16) | dest.y1;
		priv->viu.osb_blend0_size = dst_h << 16 | dst_w;
		priv->viu.osb_blend1_size = dst_h << 16 | dst_w;
	}

	/* Update Canvas with buffer address */
	gem = drm_fb_dma_get_gem_obj(fb, 0);

	priv->viu.osd1_addr = gem->dma_addr + fb->offsets[0];
	priv->viu.osd1_stride = fb->pitches[0];
	priv->viu.osd1_height = fb->height;
	priv->viu.osd1_width = fb->width;

	if (priv->viu.osd1_afbcd) {
		priv->afbcd.modifier = fb->modifier;
		priv->afbcd.format = fb->format->format;
		priv->afbcd.aligned_height = fb_to_afbc_fb(fb)->aligned_height;

		/* Calculate decoder write stride */
		if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
			priv->viu.osd1_blk2_cfg4 =
				meson_g12a_afbcd_line_stride(priv);
	}

	if (!meson_plane->enabled) {
		/* Reset OSD1 before enabling it on GXL+ SoCs */
		if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM) ||
		    meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXL))
			meson_viu_osd1_reset(priv);

		meson_plane->enabled = true;
	}

	priv->viu.osd1_zpos = new_state->zpos;
	priv->viu.osd1_enabled = true;

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		meson_osd1_hdr2_set_pipe(priv, &to_meson_plane_state(new_state)->pipe);
}

static void meson_plane_atomic_disable(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct meson_plane *meson_plane = to_meson_plane(plane);
	struct meson_drm *priv = meson_plane->priv;
	unsigned long flags;

	spin_lock_irqsave(&priv->drm->event_lock, flags);

	/* Disable OSD1 */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		writel_bits_relaxed(VIU_OSD1_POSTBLD_SRC_OSD1, 0,
				    priv->io_base + _REG(OSD1_BLEND_SRC_CTRL));
		if (priv->viu.osd1_afbcd)
			meson_viu_g12a_disable_osd1_afbc(priv);
	} else {
		writel_bits_relaxed(VPP_OSD1_POSTBLEND, 0,
				    priv->io_base + _REG(VPP_MISC));
	}

	meson_plane->enabled = false;
	priv->viu.osd1_enabled = false;
	priv->viu.osd1_afbcd = false;

	if (priv->afbcd.ops) {
		priv->afbcd.ops->reset(priv);
		if (priv->viu.osd2_afbcd || priv->viu.osd3_afbcd) {
			priv->afbcd.ops->setup(priv);
			priv->afbcd.ops->enable(priv);
		} else {
			priv->afbcd.ops->disable(priv);
		}
	}

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		meson_osd1_hdr2_set_pipe(priv, NULL);
}

static const struct drm_plane_helper_funcs meson_plane_helper_funcs = {
	.atomic_check	= meson_plane_atomic_check,
	.atomic_disable	= meson_plane_atomic_disable,
	.atomic_update	= meson_plane_atomic_update,
};

/*
 * A9: the OSD reads the framebuffer at its address, without a canvas. Address
 * and stride are counted in 16 bytes; 64 bytes is what the vendor driver keeps.
 */
#define MESON_A9_OSD_ALIGN		64
#define MESON_A9_OSD_MAX_STRIDE		(0xfff * 16)

int meson_a9_osd_atomic_check(struct drm_plane *plane,
			      struct drm_atomic_commit *state, bool can_position)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb = new_state->fb;
	int ret;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(state, new_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  can_position, true);
	if (ret || !new_state->visible)
		return ret;

	if (!IS_ALIGNED(fb->pitches[0], MESON_A9_OSD_ALIGN) ||
	    !IS_ALIGNED(fb->offsets[0], MESON_A9_OSD_ALIGN) ||
	    fb->pitches[0] > MESON_A9_OSD_MAX_STRIDE) {
		drm_dbg_atomic(plane->dev, "OSD cannot read stride %u, offset %u\n",
			       fb->pitches[0], fb->offsets[0]);
		return -EINVAL;
	}

	return 0;
}

/* What the vsync handler writes for an OSD, meson_a9_crtc_enable_osd() */
void meson_a9_osd_prepare(const struct drm_plane_state *state,
			  struct meson_a9_osd *osd)
{
	struct drm_framebuffer *fb = state->fb;
	const struct drm_rect *dst = &state->dst;
	u32 cfg, alpha = state->alpha >> 8;
	struct drm_rect src;

	drm_rect_fp_to_int(&src, &state->src);

	switch (fb->format->format) {
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_XBGR8888:
		cfg = OSD_COLOR_MATRIX_32_ABGR;
		break;
	case DRM_FORMAT_RGBA8888:
	case DRM_FORMAT_RGBX8888:
		cfg = OSD_COLOR_MATRIX_32_RGBA;
		break;
	case DRM_FORMAT_BGRA8888:
	case DRM_FORMAT_BGRX8888:
		cfg = OSD_COLOR_MATRIX_32_BGRA;
		break;
	default:
		cfg = OSD_COLOR_MATRIX_32_ARGB;
		break;
	}

	osd->blk0_cfg[0] = OSD_ENDIANNESS_LE | OSD_BLK_MODE_32 | cfg;
	osd->blk0_cfg[1] = (src.x2 - 1) << 16 | src.x1;
	osd->blk0_cfg[2] = (src.y2 - 1) << 16 | src.y1;
	osd->addr = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr + fb->offsets[0];
	osd->stride = fb->pitches[0];
	osd->scope_h = (dst->x2 - 1) << 16 | dst->x1;
	osd->scope_v = (dst->y2 - 1) << 16 | dst->y1;

	/* The plane's alpha goes up to 0x100 */
	if (alpha == 0xff)
		alpha = 0x100;
	osd->ctrl_stat = OSD_BLK0_ENABLE | OSD_MEM_LINEAR_ADDR |
			 alpha << OSD_GLOBAL_ALPHA_SHIFT;

	/* Without alpha in the pixels, replace it by opaque */
	osd->ctrl_stat2 = 0;
	osd->premult = false;
	if (!fb->format->has_alpha ||
	    state->pixel_blend_mode == DRM_MODE_BLEND_PIXEL_NONE)
		osd->ctrl_stat2 = OSD_REPLACE_EN | 0xff << OSD_REPLACE_SHIFT;
	else
		osd->premult = state->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI;
}

static int meson_a9_plane_atomic_check(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	return meson_a9_osd_atomic_check(plane, state, false);
}

static void meson_a9_plane_atomic_update(struct drm_plane *plane,
					 struct drm_atomic_commit *state)
{
	struct meson_drm *priv = to_meson_plane(plane)->priv;
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	unsigned long flags;

	spin_lock_irqsave(&priv->drm->event_lock, flags);

	meson_a9_osd_prepare(new_state, &priv->viu.a9_osd[0]);
	priv->viu.osd1_zpos = new_state->zpos;
	priv->viu.osd1_enabled = true;

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static void meson_a9_plane_atomic_disable(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	struct meson_drm *priv = to_meson_plane(plane)->priv;
	unsigned long flags;

	/* Not between the writes of the vsync handler */
	spin_lock_irqsave(&priv->drm->event_lock, flags);

	priv->viu.osd1_enabled = false;
	meson_viu_a9_blend(priv);
	writel_bits_relaxed(OSD_BLK0_ENABLE, 0,
			    priv->io_base + _REG(VIU_OSD1_CTRL_STAT));
	writel_bits_relaxed(VIU_OSD1_MIF_READ_EN, 0,
			    priv->io_base + _REG(VIU_OSD1_MIF_CTRL_A9));

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static const struct drm_plane_helper_funcs meson_a9_plane_helper_funcs = {
	.atomic_check	= meson_a9_plane_atomic_check,
	.atomic_disable	= meson_a9_plane_atomic_disable,
	.atomic_update	= meson_a9_plane_atomic_update,
};

static bool meson_plane_format_mod_supported(struct drm_plane *plane,
					     u32 format, u64 modifier)
{
	struct meson_plane *meson_plane = to_meson_plane(plane);
	struct meson_drm *priv = meson_plane->priv;
	int i;

	if (modifier == DRM_FORMAT_MOD_INVALID)
		return false;

	if (modifier == DRM_FORMAT_MOD_LINEAR)
		return true;

	if (!priv->afbcd.ops)
		return false;

	if (modifier & ~DRM_FORMAT_MOD_ARM_AFBC(MESON_MOD_AFBC_VALID_BITS))
		return false;

	for (i = 0 ; i < plane->modifier_count ; ++i)
		if (plane->modifiers[i] == modifier)
			break;

	if (i == plane->modifier_count) {
		DRM_DEBUG_KMS("Unsupported modifier\n");
		return false;
	}

	if (priv->afbcd.ops && priv->afbcd.ops->supported_fmt)
		return priv->afbcd.ops->supported_fmt(modifier, format);

	DRM_DEBUG_KMS("AFBC Unsupported\n");
	return false;
}

static const struct drm_plane_funcs meson_plane_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.atomic_create_state	= meson_plane_create_state,
	.atomic_duplicate_state = meson_plane_duplicate_state,
	.atomic_destroy_state	= meson_plane_destroy_state,
	.format_mod_supported   = meson_plane_format_mod_supported,
};

static const uint32_t supported_drm_formats[] = {
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGRA8888,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGBX8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_RGB565,
};

static const u32 meson_a9_drm_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGBX8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGRA8888,
};

static const uint64_t format_modifiers_afbc_gxm[] = {
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |
				AFBC_FORMAT_MOD_SPARSE |
				AFBC_FORMAT_MOD_YTR),
	/* SPLIT mandates SPARSE, RGB modes mandates YTR */
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |
				AFBC_FORMAT_MOD_YTR |
				AFBC_FORMAT_MOD_SPARSE |
				AFBC_FORMAT_MOD_SPLIT),
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static const uint64_t format_modifiers_afbc_g12a[] = {
	/*
	 * - TOFIX Support AFBC modifiers for YUV formats (16x16 + TILED)
	 * - SPLIT is mandatory for performances reasons when in 16x16
	 *   block size
	 * - 32x8 block size + SPLIT is mandatory with 4K frame size
	 *   for performances reasons
	 */
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |
				AFBC_FORMAT_MOD_SPARSE |
				AFBC_FORMAT_MOD_SPLIT),
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |
				AFBC_FORMAT_MOD_YTR |
				AFBC_FORMAT_MOD_SPARSE |
				AFBC_FORMAT_MOD_SPLIT),
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_32x8 |
				AFBC_FORMAT_MOD_SPARSE),
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_32x8 |
				AFBC_FORMAT_MOD_YTR |
				AFBC_FORMAT_MOD_SPARSE),
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_32x8 |
				AFBC_FORMAT_MOD_SPARSE |
				AFBC_FORMAT_MOD_SPLIT),
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_32x8 |
				AFBC_FORMAT_MOD_YTR |
				AFBC_FORMAT_MOD_SPARSE |
				AFBC_FORMAT_MOD_SPLIT),
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static const uint64_t format_modifiers_default[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

int meson_plane_create(struct meson_drm *priv)
{
	struct meson_plane *meson_plane;
	struct drm_plane *plane;
	const uint64_t *format_modifiers = format_modifiers_default;
	const u32 *formats = supported_drm_formats;
	unsigned int num_formats = ARRAY_SIZE(supported_drm_formats);
	int ret;

	meson_plane = devm_kzalloc_obj(priv->drm->dev, *meson_plane);
	if (!meson_plane)
		return -ENOMEM;

	meson_plane->priv = priv;
	plane = &meson_plane->base;

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM))
		format_modifiers = format_modifiers_afbc_gxm;
	else if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		format_modifiers = format_modifiers_afbc_g12a;

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_A9)) {
		formats = meson_a9_drm_formats;
		num_formats = ARRAY_SIZE(meson_a9_drm_formats);
	}

	ret = drm_universal_plane_init(priv->drm, plane, 0xFF,
					&meson_plane_funcs,
					formats, num_formats,
					format_modifiers,
					DRM_PLANE_TYPE_PRIMARY, "meson_primary_plane");
	if (ret) {
		devm_kfree(priv->drm->dev, meson_plane);
		return ret;
	}

	/* A9: behind the video plane, or in front of it with alpha */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_A9)) {
		drm_plane_helper_add(plane, &meson_a9_plane_helper_funcs);
		drm_plane_create_alpha_property(plane);
		drm_plane_create_blend_mode_property(plane,
						     BIT(DRM_MODE_BLEND_PIXEL_NONE) |
						     BIT(DRM_MODE_BLEND_PREMULTI) |
						     BIT(DRM_MODE_BLEND_COVERAGE));
		drm_plane_create_zpos_property(plane, 0, 0, 1);
		priv->primary_plane = plane;
		return 0;
	}

	drm_plane_helper_add(plane, &meson_plane_helper_funcs);

	drm_plane_create_alpha_property(plane);

	/*
	 * G12A+: None replaces the pixel's alpha by 0xFF; Coverage and
	 * Pre-multiplied (DRM's required default) are both blended as coverage,
	 * the one alpha the OSD path blends correctly (meson_g12a_port_premult()).
	 */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		drm_plane_create_blend_mode_property(plane,
						     BIT(DRM_MODE_BLEND_PIXEL_NONE) |
						     BIT(DRM_MODE_BLEND_PREMULTI) |
						     BIT(DRM_MODE_BLEND_COVERAGE));

	/* OSD1 z-order is mutable on G12A+ across the full [0,3] plane space:
	 * swappable with OSD2 via the OSD blender (stage 1) and orderable against
	 * the video group via the VPP post-blend ports (stage 2). Default 2 places
	 * the OSD band (OSD1=2,OSD2=3) above the video band (VD1=0,VD2=1), matching
	 * the legacy composite. GXL/GXM have a fixed blend stack -> immutable, at
	 * the same value: OSD1 over both video planes, under OSD2. */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		drm_plane_create_zpos_property(plane, 2, 0, 4);
	else
		drm_plane_create_zpos_immutable_property(plane, 2);

	if ((of_machine_is_compatible("amlogic,sm1") || of_machine_is_compatible("amlogic,g12b")) &&
	    meson_hdr2_pipe_create_rgb(plane, "OSD1 HDR2"))
		drm_warn(priv->drm, "OSD1: no colour pipeline\n");

	priv->primary_plane = plane;

	return 0;
}
