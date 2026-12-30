// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2026 Libre Computer Project
 *
 * OSD3 overlay plane for G12A/G12B/SM1 (unscaled, with ARM AFBC MAFBC S2).
 */

#include <linux/bitfield.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_device.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>

#include <linux/soc/amlogic/meson-canvas.h>

#include "meson_plane.h"
#include "meson_plane3.h"
#include "meson_osd_afbcd.h"
#include "meson_registers.h"
#include "meson_viu.h"

#define MESON_MOD_AFBC_VALID_BITS (AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |	\
				   AFBC_FORMAT_MOD_BLOCK_SIZE_32x8 |	\
				   AFBC_FORMAT_MOD_YTR |		\
				   AFBC_FORMAT_MOD_SPARSE |		\
				   AFBC_FORMAT_MOD_SPLIT)

struct meson_plane3 {
	struct drm_plane base;
	struct meson_drm *priv;
};
#define to_meson_plane3(x) container_of(x, struct meson_plane3, base)

static inline int64_t fixed16_to_int(int64_t value)
{
	return value >> 16;
}

static u32 meson_plane3_g12a_afbcd_line_stride(struct meson_drm *priv)
{
	u32 line_stride = 0;

	switch (priv->afbcd.format3) {
	case DRM_FORMAT_RGB565:
		line_stride = ((priv->viu.osd3_width << 4) + 127) >> 7;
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
		line_stride = ((priv->viu.osd3_width << 5) + 127) >> 7;
		break;
	}

	return ((line_stride + 1) >> 1) << 1;
}

static int meson_plane3_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	int ret;

	if (!new_plane_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(state, new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	/*
	 * OSD3 has no dedicated hardware scaler on G12A/G12B/SM1, so it
	 * supports 1:1 scanout only and refuses interlaced modes cleanly.
	 */
	if (crtc_state->mode.flags & DRM_MODE_FLAG_INTERLACE)
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(new_plane_state,
						  crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret)
		return ret;

	if (new_plane_state->fb) {
		struct drm_framebuffer *fb = new_plane_state->fb;
		struct drm_gem_dma_object *gem;
		u32 alignment = (fb->modifier != DRM_FORMAT_MOD_LINEAR) ? 64 : 8;
		u32 pitch = fb->pitches[0];
		u32 fh = fb->height;
		bool refused = false;

		if (pitch > MESON_CANVAS_MAX_STRIDE) {
			DRM_DEV_ERROR(plane->dev->dev,
				      "osd3: plane %u stride %u B past the canvas stride field (max %d B)\n",
				      plane->base.id, pitch, MESON_CANVAS_MAX_STRIDE);
			refused = true;
		}
		if (fh > MESON_CANVAS_MAX_HEIGHT) {
			DRM_DEV_ERROR(plane->dev->dev,
				      "osd3: plane %u height %u lines past the canvas height field (max %d lines)\n",
				      plane->base.id, fh, MESON_CANVAS_MAX_HEIGHT);
			refused = true;
		}
		if (refused)
			return -EINVAL;

		gem = drm_fb_dma_get_gem_obj(fb, 0);
		if (!IS_ALIGNED(gem->dma_addr + fb->offsets[0], alignment))
			return -EINVAL;
	}

	return 0;
}

static void meson_plane3_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct meson_plane3 *meson_plane3 = to_meson_plane3(plane);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_rect dest = drm_plane_state_dest(new_state);
	struct meson_drm *priv = meson_plane3->priv;
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_gem_dma_object *gem;
	unsigned long flags;

	spin_lock_irqsave(&priv->drm->event_lock, flags);

	if (priv->afbcd.ops && drm_is_afbc(fb->modifier))
		priv->viu.osd3_afbcd = true;
	else
		priv->viu.osd3_afbcd = false;

	priv->viu.osd3_ctrl_stat = OSD_ENABLE |
				   (((new_state->alpha + 1) >> 8) << OSD_GLOBAL_ALPHA_SHIFT) |
				   OSD_BLK0_ENABLE;

	priv->viu.osd3_ctrl_stat2 = readl(priv->io_base +
					  _REG(VIU_OSD3_CTRL_STAT2));

	priv->viu.osd3_blk0_cfg[0] = priv->canvas_id_osd3 << OSD_CANVAS_SEL;

	if (priv->viu.osd3_afbcd) {
		priv->viu.osd3_blk1_cfg4 = MESON_G12A_AFBCD_OUT_ADDR_S2;
		priv->viu.osd3_blk0_cfg[0] |= OSD_ENDIANNESS_BE;
		priv->viu.osd3_ctrl_stat2 |= OSD_PENDING_STAT_CLEAN;
		priv->viu.osd3_ctrl_stat |= VIU_OSD1_CFG_SYN_EN;
	} else {
		priv->viu.osd3_blk0_cfg[0] |= OSD_ENDIANNESS_LE;
	}

	if (priv->viu.osd3_afbcd) {
		priv->viu.osd3_blk0_cfg[0] |= OSD_MALI_SRC_EN |
			priv->afbcd.ops->fmt_to_blk_mode(fb->modifier,
							 fb->format->format);
	} else {
		switch (fb->format->format) {
		case DRM_FORMAT_XRGB8888:
		case DRM_FORMAT_ARGB8888:
			priv->viu.osd3_blk0_cfg[0] |= OSD_BLK_MODE_32 |
						OSD_COLOR_MATRIX_32_ARGB;
			break;
		case DRM_FORMAT_XBGR8888:
		case DRM_FORMAT_ABGR8888:
			priv->viu.osd3_blk0_cfg[0] |= OSD_BLK_MODE_32 |
						OSD_COLOR_MATRIX_32_ABGR;
			break;
		case DRM_FORMAT_RGBA8888:
		case DRM_FORMAT_RGBX8888:
			priv->viu.osd3_blk0_cfg[0] |= OSD_BLK_MODE_32 |
						OSD_COLOR_MATRIX_32_RGBA;
			break;
		case DRM_FORMAT_BGRA8888:
		case DRM_FORMAT_BGRX8888:
			priv->viu.osd3_blk0_cfg[0] |= OSD_BLK_MODE_32 |
						OSD_COLOR_MATRIX_32_BGRA;
			break;
		case DRM_FORMAT_RGB888:
			priv->viu.osd3_blk0_cfg[0] |= OSD_BLK_MODE_24 |
						OSD_COLOR_MATRIX_24_RGB;
			break;
		case DRM_FORMAT_RGB565:
			priv->viu.osd3_blk0_cfg[0] |= OSD_BLK_MODE_16 |
						OSD_COLOR_MATRIX_16_RGB565;
			break;
		}
	}

	switch (fb->format->format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_BGRX8888:
		priv->viu.osd3_ctrl_stat2 |= OSD_REPLACE_EN;
		break;
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_RGBA8888:
	case DRM_FORMAT_BGRA8888:
		priv->viu.osd3_ctrl_stat2 &= ~OSD_REPLACE_EN;
		break;
	}

	if (new_state->pixel_blend_mode == DRM_MODE_BLEND_PIXEL_NONE)
		priv->viu.osd3_ctrl_stat2 |= OSD_REPLACE_EN;

	priv->viu.osd3_blk0_cfg[1] =
			((fixed16_to_int(new_state->src.x2) - 1) << 16) |
			fixed16_to_int(new_state->src.x1);
	priv->viu.osd3_blk0_cfg[2] =
			((fixed16_to_int(new_state->src.y2) - 1) << 16) |
			fixed16_to_int(new_state->src.y1);
	priv->viu.osd3_blk0_cfg[3] = ((dest.x2 - 1) << 16) | dest.x1;
	priv->viu.osd3_blk0_cfg[4] = ((dest.y2 - 1) << 16) | dest.y1;

	priv->viu.osd_blend_din2_scope_h = ((dest.x2 - 1) << 16) | dest.x1;
	priv->viu.osd_blend_din2_scope_v = ((dest.y2 - 1) << 16) | dest.y1;

	gem = drm_fb_dma_get_gem_obj(fb, 0);

	priv->viu.osd3_addr = gem->dma_addr + fb->offsets[0];
	priv->viu.osd3_stride = fb->pitches[0];
	priv->viu.osd3_height = fb->height;
	priv->viu.osd3_width = fb->width;

	if (priv->viu.osd3_afbcd) {
		priv->afbcd.modifier3 = fb->modifier;
		priv->afbcd.format3 = fb->format->format;
		priv->afbcd.aligned_height3 = fb_to_afbc_fb(fb)->aligned_height;
		priv->viu.osd3_blk2_cfg4 =
			meson_plane3_g12a_afbcd_line_stride(priv);
	}

	priv->viu.osd3_zpos = new_state->zpos;
	priv->viu.osd3_enabled = true;

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static void meson_plane3_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct meson_plane3 *meson_plane3 = to_meson_plane3(plane);
	struct meson_drm *priv = meson_plane3->priv;
	unsigned long flags;

	spin_lock_irqsave(&priv->drm->event_lock, flags);

	writel_bits_relaxed(VIU_OSD1_OSD_BLK_ENABLE | VIU_OSD1_OSD_ENABLE, 0,
			    priv->io_base + _REG(VIU_OSD3_CTRL_STAT));
	if (priv->viu.osd3_afbcd)
		meson_viu_g12a_disable_osd3_afbc(priv);

	priv->viu.osd3_afbcd = false;
	priv->viu.osd3_enabled = false;

	if (priv->afbcd.ops) {
		priv->afbcd.ops->reset(priv);
		if (priv->viu.osd1_afbcd || priv->viu.osd2_afbcd) {
			priv->afbcd.ops->setup(priv);
			priv->afbcd.ops->enable(priv);
		} else {
			priv->afbcd.ops->disable(priv);
		}
	}

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static bool meson_plane3_format_mod_supported(struct drm_plane *plane,
					      u32 format, u64 modifier)
{
	struct meson_plane3 *meson_plane3 = to_meson_plane3(plane);
	struct meson_drm *priv = meson_plane3->priv;
	int i;

	if (modifier == DRM_FORMAT_MOD_INVALID)
		return false;

	if (modifier == DRM_FORMAT_MOD_LINEAR)
		return true;

	if (!priv->afbcd.ops)
		return false;

	if (modifier & ~DRM_FORMAT_MOD_ARM_AFBC(MESON_MOD_AFBC_VALID_BITS))
		return false;

	for (i = 0; i < plane->modifier_count; ++i)
		if (plane->modifiers[i] == modifier)
			break;

	if (i == plane->modifier_count)
		return false;

	if (priv->afbcd.ops->supported_fmt)
		return priv->afbcd.ops->supported_fmt(modifier, format);

	return false;
}

static const struct drm_plane_helper_funcs meson_plane3_helper_funcs = {
	.atomic_check	= meson_plane3_atomic_check,
	.atomic_disable	= meson_plane3_atomic_disable,
	.atomic_update	= meson_plane3_atomic_update,
};

static const struct drm_plane_funcs meson_plane3_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.atomic_create_state	= drm_atomic_helper_plane_create_state,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_plane_destroy_state,
	.format_mod_supported	= meson_plane3_format_mod_supported,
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

static const uint64_t format_modifiers_afbc_g12a[] = {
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

int meson_plane3_create(struct meson_drm *priv)
{
	struct meson_plane3 *meson_plane3;
	struct drm_plane *plane;
	const uint64_t *format_modifiers = format_modifiers_default;
	int ret;

	meson_plane3 = devm_kzalloc(priv->drm->dev, sizeof(*meson_plane3),
				    GFP_KERNEL);
	if (!meson_plane3)
		return -ENOMEM;

	meson_plane3->priv = priv;
	plane = &meson_plane3->base;

	if (priv->afbcd.ops)
		format_modifiers = format_modifiers_afbc_g12a;

	ret = drm_universal_plane_init(priv->drm, plane, 0xFF,
				       &meson_plane3_funcs,
				       supported_drm_formats,
				       ARRAY_SIZE(supported_drm_formats),
				       format_modifiers,
				       DRM_PLANE_TYPE_OVERLAY,
				       "meson_osd3_plane");
	if (ret) {
		devm_kfree(priv->drm->dev, meson_plane3);
		return ret;
	}

	drm_plane_helper_add(plane, &meson_plane3_helper_funcs);
	drm_plane_create_alpha_property(plane);
	drm_plane_create_blend_mode_property(plane,
					     BIT(DRM_MODE_BLEND_PIXEL_NONE) |
					     BIT(DRM_MODE_BLEND_PREMULTI) |
					     BIT(DRM_MODE_BLEND_COVERAGE));
	drm_plane_create_zpos_property(plane, 4, 0, 4);

	priv->osd3_plane = plane;

	return 0;
}
