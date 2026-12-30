// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 Libre Computer
 *
 * Second video overlay plane (VD2) for the Amlogic Meson VPU.
 *
 * The mainline meson DRM driver exposes a single video plane (VD1, in
 * meson_overlay.c) and leaves the VD2 hardware layer dormant: VD2's IF0
 * registers were mirror-written from VD1 in the vsync handler, but VD2 was
 * never enabled in the blend tree (VD2_BLEND_SRC_CTRL / VPP_VD2_* were only
 * ever cleared). This file brings VD2 up as an independent DRM_PLANE_TYPE_OVERLAY
 * plane so two video buffers can be composited at once (picture-in-picture).
 *
 * From G12A on VD2 has a polyphase scaler of its own (VD2_SCALE_COEF_IDX ..
 * VD2_SC_MISC), used for a scaled linear framebuffer; a 1:1 plane leaves it off.
 * Before G12A, and for an AMLOGIC_FBC framebuffer, VD2 is 1:1 only.
 *
 * The actual register flush + VD2 blend enable/disable happens in
 * meson_crtc_irq() (meson_crtc.c); this file fills the priv->viu.vd2_* shadow
 * state, modelled on meson_overlay.c's non-AFBC VD1 path.
 */

#include <linux/bitfield.h>
#include <linux/math64.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_device.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_print.h>

#include "meson_overlay.h"
#include "meson_overlay2.h"
#include "meson_registers.h"
#include "meson_viu.h"
#include "meson_vpp.h"

/* VD2_IF0_GEN_REG (same field layout as VD1_IF0_GEN_REG) */
#define VD_URGENT_CHROMA		BIT(28)
#define VD_URGENT_LUMA			BIT(27)
#define VD_HOLD_LINES(lines)		FIELD_PREP(GENMASK(24, 19), lines)
#define VD_DEMUX_MODE_RGB		BIT(16)
#define VD_BYTES_PER_PIXEL(val)		FIELD_PREP(GENMASK(15, 14), val)
#define VD_CHRO_RPT_LASTL_CTRL		BIT(6)
#define VD_LITTLE_ENDIAN		BIT(4)
#define VD_SEPARATE_EN			BIT(1)
#define VD_ENABLE			BIT(0)

/* VD2_IF0_CANVAS0 */
#define CANVAS_ADDR2(addr)		FIELD_PREP(GENMASK(23, 16), addr)
#define CANVAS_ADDR1(addr)		FIELD_PREP(GENMASK(15, 8), addr)
#define CANVAS_ADDR0(addr)		FIELD_PREP(GENMASK(7, 0), addr)

/* VD2_IF0_LUMA_X0 VD2_IF0_CHROMA_X0 */
#define VD_X_START(value)		FIELD_PREP(GENMASK(14, 0), value)
#define VD_X_END(value)			FIELD_PREP(GENMASK(30, 16), value)

/* VD2_IF0_LUMA_Y0 VD2_IF0_CHROMA_Y0 */
#define VD_Y_START(value)		FIELD_PREP(GENMASK(12, 0), value)
#define VD_Y_END(value)			FIELD_PREP(GENMASK(28, 16), value)

/* VD2_IF0_GEN_REG2 */
#define VD_COLOR_MAP(value)		FIELD_PREP(GENMASK(1, 0), value)

/* VIU_VD2_FMT_CTRL */
#define VD_FMT_BIT29_A9			BIT(29)	/* the vendor sets it, no meaning given */
#define VD_HORZ_INITIAL_PHASE(value)	FIELD_PREP(GENMASK(27, 24), value)
#define VD_HORZ_Y_C_RATIO(value)	FIELD_PREP(GENMASK(22, 21), value)
#define VD_HORZ_FMT_EN			BIT(20)
#define VD_VERT_RPT_LINE0		BIT(16)
#define VD_VERT_INITIAL_PHASE(value)	FIELD_PREP(GENMASK(11, 8), value)
#define VD_VERT_PHASE_STEP(value)	FIELD_PREP(GENMASK(7, 1), value)
#define VD_VERT_FMT_EN			BIT(0)

/* VIU_VD2_FMT_W */
#define VD_V_WIDTH(value)		FIELD_PREP(GENMASK(11, 0), value)
#define VD_H_WIDTH(value)		FIELD_PREP(GENMASK(27, 16), value)

/* VPP_BLEND_VD2_H_START_END (destination window into the preblend) */
#define VD_H_END(value)			FIELD_PREP(GENMASK(11, 0), value)
#define VD_H_START(value)		FIELD_PREP(GENMASK(27, 16), \
						   ((value) & GENMASK(13, 0)))

/* VPP_BLEND_VD2_V_START_END */
#define VD_V_END(value)			FIELD_PREP(GENMASK(11, 0), value)
#define VD_V_START(value)		FIELD_PREP(GENMASK(27, 16), value)

/* VD2_HSC_REGION34_STARTP VD2_VSC_REGION34_STARTP */
#define VD_REGION24_START(value)	FIELD_PREP(GENMASK(11, 0), value)
#define VD_REGION13_END(value)		FIELD_PREP(GENMASK(27, 16), value)

#define FRAC_16_16(mult, div)		(((mult) << 16) / (div))

/* VD2 AFBC decoder field macros (AFBC-002), mirroring meson_overlay.c's VD1 set
 * -- this file already duplicates the VD_* macros from there in the same style. */
#define AFBC_DEC_ENABLE			BIT(8)
#define AFBC_COMPBITS_YUV(value)	FIELD_PREP(GENMASK(13, 8), value)
#define AFBC_COMPBITS_8BIT		0
#define AFBC_COMPBITS_10BIT		(2 | (2 << 2) | (2 << 4))
#define AFBC_BURST_LEN(value)		FIELD_PREP(GENMASK(15, 14), value)
#define AFBC_HOLD_LINE_NUM(value)	FIELD_PREP(GENMASK(22, 16), value)
#define AFBC_MIF_URGENT(value)		FIELD_PREP(GENMASK(25, 24), value)
#define AFBC_BLK_MEM_MODE		BIT(28)
#define AFBC_SCATTER_MODE		BIT(29)
#define AFBC_HSIZE_IN(value)		FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_VSIZE_IN(value)		FIELD_PREP(GENMASK(12, 0), value)
#define AFBC_DEF_COLOR_Y(value)		FIELD_PREP(GENMASK(29, 20), value)
#define AFBC_DEF_COLOR_U(value)		FIELD_PREP(GENMASK(19, 10), value)
#define AFBC_DEF_COLOR_V(value)		FIELD_PREP(GENMASK(9, 0), value)
#define AFBC_CONV_LBUF_LEN(value)	FIELD_PREP(GENMASK(11, 0), value)
#define AFBC_HSIZE_OUT(value)		FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_VSIZE_OUT(value)		FIELD_PREP(GENMASK(12, 0), value)
#define AFBC_HORZ_RPT_PIXEL0		BIT(23)
#define AFBC_HORZ_Y_C_RATIO(value)	FIELD_PREP(GENMASK(22, 21), value)
#define AFBC_HORZ_FMT_EN		BIT(20)
#define AFBC_VERT_RPT_LINE0		BIT(16)
#define AFBC_VERT_INITIAL_PHASE(value)	FIELD_PREP(GENMASK(11, 8), value)
#define AFBC_VERT_PHASE_STEP(value)	FIELD_PREP(GENMASK(7, 1), value)
#define AFBC_VERT_FMT_EN		BIT(0)
#define AFBC_VD_V_WIDTH(value)		FIELD_PREP(GENMASK(11, 0), value)
#define AFBC_VD_H_WIDTH(value)		FIELD_PREP(GENMASK(27, 16), value)
#define AFBC_MIF_BLK_BGN_H(value)	FIELD_PREP(GENMASK(25, 16), value)
#define AFBC_MIF_BLK_END_H(value)	FIELD_PREP(GENMASK(9, 0), value)
#define AFBC_MIF_BLK_BGN_V(value)	FIELD_PREP(GENMASK(27, 16), value)
#define AFBC_MIF_BLK_END_V(value)	FIELD_PREP(GENMASK(11, 0), value)
#define AFBC_DEC_PIXEL_BGN_H(value)	FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_DEC_PIXEL_END_H(value)	FIELD_PREP(GENMASK(12, 0), value)
#define AFBC_DEC_PIXEL_BGN_V(value)	FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_DEC_PIXEL_END_V(value)	FIELD_PREP(GENMASK(12, 0), value)
#define AFBC_VD_HEIGHT(value)		FIELD_PREP(GENMASK(12, 0), value)

struct meson_overlay2 {
	struct drm_plane base;
	struct meson_drm *priv;
};
#define to_meson_overlay2(x) container_of(x, struct meson_overlay2, base)

struct meson_overlay2_state {
	struct drm_plane_state base;
	struct meson_vd1_pipe pipe;
};
#define to_meson_overlay2_state(x) \
	container_of(x, struct meson_overlay2_state, base)

static struct drm_plane_state *
meson_overlay2_create_state(struct drm_plane *plane)
{
	struct meson_overlay2_state *mos;

	mos = kzalloc_obj(*mos);
	if (!mos)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_plane_state_init(&mos->base, plane);
	return &mos->base;
}

static struct drm_plane_state *
meson_overlay2_duplicate_state(struct drm_plane *plane)
{
	struct meson_overlay2_state *old = to_meson_overlay2_state(plane->state);
	struct meson_overlay2_state *mos;

	mos = kzalloc_obj(*mos);
	if (!mos)
		return NULL;

	__drm_atomic_helper_plane_duplicate_state(plane, &mos->base);
	mos->pipe = old->pipe;
	return &mos->base;
}

static void meson_overlay2_destroy_state(struct drm_plane *plane,
					 struct drm_plane_state *state)
{
	struct meson_overlay2_state *mos = to_meson_overlay2_state(state);

	__drm_atomic_helper_plane_destroy_state(state);
	kfree(mos);
}

static int meson_overlay2_atomic_check(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct meson_drm *priv = to_meson_overlay2(plane)->priv;
	int min_scale = DRM_PLANE_NO_SCALING, max_scale = DRM_PLANE_NO_SCALING;
	struct drm_crtc_state *crtc_state;
	int ret;

	if (!new_plane_state->crtc)
		return 0;

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		ret = meson_hdr2_pipe_check(plane, state,
					    &to_meson_overlay2_state(new_plane_state)->pipe);
		if (ret)
			return ret;
	}

	crtc_state = drm_atomic_get_crtc_state(state, new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	/*
	 * VD2's scaler exists from G12A on, with VD1's range. Its AFBC input is
	 * programmed for 1:1 only (atomic_update), so a scaled AFBC frame is refused,
	 * as any scaling is before G12A. Positioning (crtc_x/y) is always allowed.
	 */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A) && new_plane_state->fb &&
	    (new_plane_state->fb->modifier & DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) !=
			DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) {
		min_scale = FRAC_16_16(1, 5);
		max_scale = FRAC_16_16(5, 1);
	}

	ret = drm_atomic_helper_check_plane_state(new_plane_state,
						   crtc_state,
						   min_scale, max_scale,
						   true, true);
	if (ret)
		return ret;

	/*
	 * #19: VD2 has no interlace handling at all -- unlike VD1 (Phase 3
	 * per-field VFORMATTER phase override, meson_overlay.c) and OSD1/OSD2
	 * (destination-window halving + vertical-scaler VSC_PROG_INTERLACE),
	 * VD2's destination window (vd2_dst_h_start_end/vd2_dst_v_start_end,
	 * atomic_update below) stays in full-frame coordinates on an
	 * interlaced mode, with no field-phase selection. Correct support
	 * needs the same per-commit field state VD1 gets from
	 * meson_overlay_state (a VD2-specific plane-state extension this file
	 * does not have) plus hardware verification. Refuse cleanly instead
	 * of compositing wrong output.
	 */
	if (crtc_state->mode.flags & DRM_MODE_FLAG_INTERLACE)
		return -EINVAL;

	/*
	 * #17: VD2's 1:1 fetch window (VD_X_START/VD_Y_START, atomic_update
	 * below) now honours a non-zero source crop for linear buffers. AFBC
	 * input still hardcodes afbc_left=afbc_top=0 (full-frame): VD1's AFBC
	 * crop math is derived from meson_overlay_setup_scaler_params()'s
	 * scaler-coupled vd_start_lines/hd_start_lines, which does not carry
	 * over to VD2's 1:1 (no-scaler) case without a re-derivation this
	 * cannot be verified without hardware. Reject a non-zero crop on an
	 * AFBC framebuffer instead of silently ignoring it, and one that hangs
	 * over the screen's edge, which clips to the same thing.
	 */
	if (new_plane_state->fb &&
	    (new_plane_state->fb->modifier & DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) ==
			DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0) &&
	    (new_plane_state->src_x || new_plane_state->src_y ||
	     (new_plane_state->visible &&
	      (drm_rect_width(&new_plane_state->dst) != new_plane_state->crtc_w ||
	       drm_rect_height(&new_plane_state->dst) != new_plane_state->crtc_h))))
		return -EINVAL;

	return meson_overlay_check_canvas(plane, new_plane_state->fb, "vd2");
}

/* Takes a fixed 16.16 number and converts it to integer. */
static inline int64_t fixed16_to_int(int64_t value)
{
	return value >> 16;
}

/*
 * VD2's scaler for a plane whose framebuffer window is src_w x src_h and whose
 * (clipped) window on the screen is dst_w x dst_h. The steps come from the
 * rectangles as userspace set them, so clipping does not change the ratio. They
 * are 24-bit fractions, as VD1's (meson_overlay_setup_scaler_params()).
 */
static void meson_overlay2_setup_scaler(struct meson_drm *priv,
					struct drm_plane_state *state,
					unsigned int src_w, unsigned int src_h,
					unsigned int dst_w, unsigned int dst_h)
{
	/* 18-bit fractions: a 16.16 source size over a destination size */
	unsigned int ratio_x = div_u64((u64)state->src_w << 2, state->crtc_w);
	unsigned int ratio_y = div_u64((u64)state->src_h << 2, state->crtc_h);
	int phase, repeat_skip;

	meson_overlay_get_vertical_phase(ratio_y, &phase, &repeat_skip, false);

	priv->viu.vd2_hsc_region34_startp = VD_REGION13_END(dst_w) |
					    VD_REGION24_START(dst_w);
	priv->viu.vd2_hsc_region4_endp = dst_w - 1;
	priv->viu.vd2_hsc_start_phase_step = ratio_x << 6;
	/* [21] repeat pixel 0 once, [19:16] 4 pixels received first, as VD1's */
	priv->viu.vd2_hsc_phase_ctrl = (1 << 21) | (4 << 16);

	priv->viu.vd2_vsc_region34_startp = VD_REGION13_END(dst_h) |
					    VD_REGION24_START(dst_h);
	priv->viu.vd2_vsc_region4_endp = dst_h - 1;
	priv->viu.vd2_vsc_start_phase_step = ratio_y << 6;
	priv->viu.vd2_vsc_ini_phase = phase << 8;
	priv->viu.vd2_vsc_phase_ctrl = (1 << 13) | (4 << 8) | repeat_skip;

	/* the scaler's input size: left 0, an enabled scaler takes no line */
	priv->viu.vd2_hdr_in_size = src_h << 16 | src_w;
	priv->viu.vd2_sc_misc = VPP_VSC_BANK_LENGTH(4) | VPP_HSC_BANK_LENGTH(4) |
				VPP_SC_VD_EN_ENABLE | VPP_SC_TOP_EN_ENABLE |
				VPP_SC_HSC_EN_ENABLE | VPP_SC_VSC_EN_ENABLE;
}

static void meson_overlay2_atomic_disable(struct drm_plane *plane,
					  struct drm_atomic_commit *state);

static void meson_overlay2_atomic_update(struct drm_plane *plane,
					 struct drm_atomic_commit *state)
{
	struct meson_overlay2 *meson_overlay2 = to_meson_overlay2(plane);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct meson_drm *priv = meson_overlay2->priv;
	struct drm_gem_dma_object *gem;
	unsigned int src_w, src_h, src_x, src_y, dst_x, dst_y, dst_w, dst_h;
	unsigned long flags;
	bool scaled;

	DRM_DEBUG_DRIVER("\n");

	/* wholly off the screen: nothing to fetch */
	if (!new_state->visible) {
		meson_overlay2_atomic_disable(plane, state);
		return;
	}

	/*
	 * The rectangles are the ones drm_atomic_helper_check_plane_state() clipped
	 * to the mode: the window registers take no negative start and no end off
	 * the screen.
	 */
	scaled = new_state->src_w >> 16 != new_state->crtc_w ||
		 new_state->src_h >> 16 != new_state->crtc_h;
	src_w = fixed16_to_int(drm_rect_width(&new_state->src));
	src_h = fixed16_to_int(drm_rect_height(&new_state->src));
	/* #17: crop offset into the framebuffer (linear formats only -- AFBC
	 * crop is rejected in atomic_check, see the comment there). */
	src_x = fixed16_to_int(new_state->src.x1);
	src_y = fixed16_to_int(new_state->src.y1);
	if (scaled) {
		/* clipping a scaled plane leaves fractions: fetch the last pixel too */
		src_w = DIV_ROUND_UP(new_state->src.x2, 1 << 16) - src_x;
		src_h = DIV_ROUND_UP(new_state->src.y2, 1 << 16) - src_y;
	}
	dst_x = new_state->dst.x1;
	dst_y = new_state->dst.y1;
	dst_w = drm_rect_width(&new_state->dst);
	dst_h = drm_rect_height(&new_state->dst);

	spin_lock_irqsave(&priv->drm->event_lock, flags);

	/* Phase 2 stage 2: stash zpos for the VPP post-blend port assignment */
	priv->viu.vd2_zpos = new_state->zpos;

	if (scaled) {
		meson_overlay2_setup_scaler(priv, new_state, src_w, src_h, dst_w, dst_h);
	} else {
		/* the scaler off: the reset values */
		priv->viu.vd2_hdr_in_size = 0;
		priv->viu.vd2_sc_misc = VPP_VSC_BANK_LENGTH(4) |
					VPP_HSC_BANK_LENGTH(4) | VPP_SC_VD_EN_ENABLE;
	}

	if ((fb->modifier & DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) ==
			    DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) {
		/*
		 * AFBC-002: VD2 AMLOGIC_FBC input -- mirror of the VD1 AFBC path
		 * in meson_overlay.c, with the scope math collapsed for the 1:1
		 * (no-scaler) VD2 case: afbc_left=afbc_top=0, full-frame block-
		 * aligned right/bottom. Feeds VD2 via the VD2_AFBC_* (0x3180)
		 * block + the VD2_AFBCD1_MISC_CTRL routing set in the crtc.
		 */
		u32 afbc_bottom = round_up(src_h, 4);
		u32 afbc_bottom_src = round_up(src_h + 1, 4);
		u32 afbc_right = round_up(src_w, 32);

		priv->viu.vd2_afbc = true;

		priv->viu.vd2_afbc_mode = AFBC_MIF_URGENT(3) |
					  AFBC_HOLD_LINE_NUM(8) |
					  AFBC_BURST_LEN(2);
		if (fb->modifier & DRM_FORMAT_MOD_AMLOGIC_FBC(0,
						AMLOGIC_FBC_OPTION_MEM_SAVING))
			priv->viu.vd2_afbc_mode |= AFBC_BLK_MEM_MODE;
		if ((fb->modifier & __fourcc_mod_amlogic_layout_mask) ==
				AMLOGIC_FBC_LAYOUT_SCATTER)
			priv->viu.vd2_afbc_mode |= AFBC_SCATTER_MODE;

		priv->viu.vd2_afbc_en = 0x1600 | AFBC_DEC_ENABLE;
		priv->viu.vd2_afbc_conv_ctrl = AFBC_CONV_LBUF_LEN(256);
		priv->viu.vd2_afbc_dec_def_color = AFBC_DEF_COLOR_Y(1023);
		priv->viu.vd2_afbc_vd_cfmt_ctrl = AFBC_HORZ_RPT_PIXEL0 |
						  AFBC_HORZ_Y_C_RATIO(1) |
						  AFBC_HORZ_FMT_EN |
						  AFBC_VERT_RPT_LINE0 |
						  AFBC_VERT_INITIAL_PHASE(12) |
						  AFBC_VERT_PHASE_STEP(8) |
						  AFBC_VERT_FMT_EN;

		switch (fb->format->format) {
		case DRM_FORMAT_YUV420_10BIT:
			priv->viu.vd2_afbc_mode |=
				AFBC_COMPBITS_YUV(AFBC_COMPBITS_10BIT);
			priv->viu.vd2_afbc_dec_def_color |=
				AFBC_DEF_COLOR_U(512) | AFBC_DEF_COLOR_V(512);
			break;
		case DRM_FORMAT_YUV420_8BIT:
			priv->viu.vd2_afbc_dec_def_color |=
				AFBC_DEF_COLOR_U(128) | AFBC_DEF_COLOR_V(128);
			break;
		}

		priv->viu.vd2_afbc_vd_cfmt_w =
				AFBC_VD_H_WIDTH(afbc_right) |
				AFBC_VD_V_WIDTH(afbc_right / 2);
		priv->viu.vd2_afbc_vd_cfmt_h = AFBC_VD_HEIGHT(afbc_bottom / 2);
		priv->viu.vd2_afbc_mif_hor_scope =
				AFBC_MIF_BLK_BGN_H(0) |
				AFBC_MIF_BLK_END_H((afbc_right / 32) - 1);
		priv->viu.vd2_afbc_mif_ver_scope =
				AFBC_MIF_BLK_BGN_V(0) |
				AFBC_MIF_BLK_END_V((afbc_bottom / 4) - 1);
		priv->viu.vd2_afbc_size_out =
				AFBC_HSIZE_OUT(afbc_right) |
				AFBC_VSIZE_OUT(afbc_bottom);
		priv->viu.vd2_afbc_pixel_hor_scope =
				AFBC_DEC_PIXEL_BGN_H(0) |
				AFBC_DEC_PIXEL_END_H(src_w - 1);
		priv->viu.vd2_afbc_pixel_ver_scope =
				AFBC_DEC_PIXEL_BGN_V(0) |
				AFBC_DEC_PIXEL_END_V(src_h - 1);
		priv->viu.vd2_afbc_size_in =
				AFBC_HSIZE_IN(afbc_right) |
				AFBC_VSIZE_IN(afbc_bottom_src);

		/* AFBC bypasses the canvas IF0 fetch path */
		priv->viu.vd2_if0_gen_reg = 0;
		priv->viu.vd2_if0_gen_reg2 = 0;
		priv->viu.vd2_if0_canvas0 = 0;
		priv->viu.viu_vd2_fmt_ctrl = 0;
		priv->viu.vd2_if0_repeat_loop = 0;
		priv->viu.vd2_if0_luma0_rpt_pat = 0;
		priv->viu.vd2_if0_chroma0_rpt_pat = 0;
		goto fetch;
	}

	priv->viu.vd2_afbc = false;

	priv->viu.vd2_if0_gen_reg = VD_URGENT_CHROMA |
				    VD_URGENT_LUMA |
				    VD_HOLD_LINES(9) |
				    VD_CHRO_RPT_LASTL_CTRL |
				    VD_ENABLE;

	priv->viu.vd2_if0_repeat_loop = 0;
	priv->viu.vd2_if0_luma0_rpt_pat = 0;
	priv->viu.vd2_if0_chroma0_rpt_pat = 0;

	/* Default values for RGB888/YUV444 */
	priv->viu.vd2_if0_gen_reg2 = 0;
	priv->viu.viu_vd2_fmt_ctrl = 0;

	switch (fb->format->format) {
	case DRM_FORMAT_RGB888:
		priv->viu.vd2_if0_gen_reg |= VD_DEMUX_MODE_RGB |
					     VD_BYTES_PER_PIXEL(2) |
					     VD_LITTLE_ENDIAN;
		priv->viu.vd2_if0_canvas0 =
					CANVAS_ADDR2(priv->canvas_id_vd2_0) |
					CANVAS_ADDR1(priv->canvas_id_vd2_0) |
					CANVAS_ADDR0(priv->canvas_id_vd2_0);
		break;
	case DRM_FORMAT_YUYV:
		priv->viu.vd2_if0_gen_reg |= VD_BYTES_PER_PIXEL(1);
		priv->viu.vd2_if0_canvas0 =
					CANVAS_ADDR2(priv->canvas_id_vd2_0) |
					CANVAS_ADDR1(priv->canvas_id_vd2_0) |
					CANVAS_ADDR0(priv->canvas_id_vd2_0);
		priv->viu.viu_vd2_fmt_ctrl = VD_HORZ_Y_C_RATIO(1) | /* /2 */
					     VD_HORZ_FMT_EN |
					     VD_VERT_RPT_LINE0 |
					     VD_VERT_INITIAL_PHASE(12) |
					     VD_VERT_PHASE_STEP(16) | /* /2 */
					     VD_VERT_FMT_EN;
		break;
	case DRM_FORMAT_NV12:
	case DRM_FORMAT_NV21:
		priv->viu.vd2_if0_gen_reg |= VD_SEPARATE_EN;
		priv->viu.vd2_if0_canvas0 =
					CANVAS_ADDR2(priv->canvas_id_vd2_1) |
					CANVAS_ADDR1(priv->canvas_id_vd2_1) |
					CANVAS_ADDR0(priv->canvas_id_vd2_0);
		if (fb->format->format == DRM_FORMAT_NV12)
			priv->viu.vd2_if0_gen_reg2 = VD_COLOR_MAP(1);
		else
			priv->viu.vd2_if0_gen_reg2 = VD_COLOR_MAP(2);
		priv->viu.viu_vd2_fmt_ctrl = VD_HORZ_Y_C_RATIO(1) | /* /2 */
					     VD_HORZ_FMT_EN |
					     VD_VERT_RPT_LINE0 |
					     VD_VERT_INITIAL_PHASE(12) |
					     VD_VERT_PHASE_STEP(8) | /* /4 */
					     VD_VERT_FMT_EN;
		break;
	case DRM_FORMAT_YUV420:
		/* 4:2:0 planar (3 plane). 4:2:2/4:4:4 planar are NOT supported
		 * yet: this plane's chroma-height is hardcoded to src_h/2 below
		 * (correct only for 4:2:0). */
		priv->viu.vd2_if0_gen_reg |= VD_SEPARATE_EN;
		priv->viu.vd2_if0_canvas0 =
					CANVAS_ADDR2(priv->canvas_id_vd2_2) |
					CANVAS_ADDR1(priv->canvas_id_vd2_1) |
					CANVAS_ADDR0(priv->canvas_id_vd2_0);
		priv->viu.viu_vd2_fmt_ctrl = VD_HORZ_Y_C_RATIO(1) | /* /2 */
					     VD_HORZ_FMT_EN |
					     VD_VERT_RPT_LINE0 |
					     VD_VERT_INITIAL_PHASE(12) |
					     VD_VERT_PHASE_STEP(8) | /* /4 */
					     VD_VERT_FMT_EN;
		break;
	}

	/* Source crop (#17: honour a non-zero src_x/src_y offset into the framebuffer instead of always
	 * reading from the top-left corner -- byte-identical to the old code
	 * when src_x==src_y==0, the common case). Chroma offset/extent halved
	 * to match the existing chroma-height halving (correct for 4:2:0). */
	priv->viu.vd2_if0_luma_x0 = VD_X_START(src_x) | VD_X_END(src_x + src_w - 1);
	priv->viu.vd2_if0_luma_y0 = VD_Y_START(src_y) | VD_Y_END(src_y + src_h - 1);
	priv->viu.vd2_if0_chroma_x0 =
			VD_X_START(src_x / 2) |
			VD_X_END((src_x + src_w - 1) / 2);
	priv->viu.vd2_if0_chroma_y0 =
			VD_Y_START(src_y / 2) |
			VD_Y_END((src_y + src_h - 1) / 2);

	/* chroma columns from the first to the last one fetched, as VD1 counts them */
	priv->viu.viu_vd2_fmt_w = VD_H_WIDTH(src_w) |
				  VD_V_WIDTH((src_x + src_w - 1) / 2 - src_x / 2 + 1);

fetch:
	/* Destination window into the preblend */
	priv->viu.vd2_dst_h_start_end =
			VD_H_START(dst_x) | VD_H_END(dst_x + dst_w - 1);
	priv->viu.vd2_dst_v_start_end =
			VD_V_START(dst_y) | VD_V_END(dst_y + dst_h - 1);

	/* Update canvas with buffer address */
	priv->viu.vd2_planes = fb->format->num_planes;

	switch (priv->viu.vd2_planes) {
	case 3:
		gem = drm_fb_dma_get_gem_obj(fb, 2);
		priv->viu.vd2_addr2 = gem->dma_addr + fb->offsets[2];
		priv->viu.vd2_stride2 = fb->pitches[2];
		priv->viu.vd2_height2 =
			drm_format_info_plane_height(fb->format, fb->height, 2);
		fallthrough;
	case 2:
		gem = drm_fb_dma_get_gem_obj(fb, 1);
		priv->viu.vd2_addr1 = gem->dma_addr + fb->offsets[1];
		priv->viu.vd2_stride1 = fb->pitches[1];
		priv->viu.vd2_height1 =
			drm_format_info_plane_height(fb->format, fb->height, 1);
		fallthrough;
	case 1:
		gem = drm_fb_dma_get_gem_obj(fb, 0);
		priv->viu.vd2_addr0 = gem->dma_addr + fb->offsets[0];
		priv->viu.vd2_stride0 = fb->pitches[0];
		priv->viu.vd2_height0 =
			drm_format_info_plane_height(fb->format, fb->height, 0);
	}

	if (priv->viu.vd2_afbc) {
		dma_addr_t fbc_header;

		/*
		 * Head/body addr -- ported from meson_overlay.c's VD1 AFBC fix
		 * (AFBC-002). Scatter mode STILL needs the body base address:
		 * zeroing body_addr made the AFBC decoder fetch body
		 * superblocks from address 0 -> garbage (the exact bug VD1
		 * documents fixing, SM1 10-bit AMSA, 7.64 dB HDMI-capture
		 * loopback). Layout: [body @ offsets[0]][header @ +body_size].
		 * Scatter mode sizes the body from the frame WIDTH (the FB
		 * pitch is 0 for AFBC), matching VD1's scatter branch exactly;
		 * non-scatter sizes it from the actual stride, unchanged.
		 */
		if (priv->viu.vd2_afbc_mode & AFBC_SCATTER_MODE) {
			unsigned long block_size =
				(priv->viu.vd2_afbc_mode & AFBC_BLK_MEM_MODE) ?
					3072 : 4096;
			unsigned long body_size =
				(ALIGN(fb->width, 64) / 64) *
				(ALIGN(priv->viu.vd2_height0, 32) / 32) *
				block_size;

			priv->viu.vd2_afbc_body_addr = priv->viu.vd2_addr0 >> 4;
			priv->viu.vd2_afbc_head_addr =
				(priv->viu.vd2_addr0 + body_size) >> 4;
		} else {
			unsigned long block_size = 4096; /* 4k per superblock */
			unsigned long body_size;

			if (priv->viu.vd2_afbc_mode & AFBC_BLK_MEM_MODE)
				block_size = 3072; /* 8bit mem-saving */

			body_size = (ALIGN(priv->viu.vd2_stride0, 64) / 64) *
				    (ALIGN(priv->viu.vd2_height0, 32) / 32) *
				    block_size;

			priv->viu.vd2_afbc_body_addr = priv->viu.vd2_addr0 >> 4;
			priv->viu.vd2_afbc_head_addr =
				(priv->viu.vd2_addr0 + body_size) >> 4;
		}

		/*
		 * Finding #2: mirror VD1's registered-
		 * header lookup. For a use_mmu decode (G12A+/SM1) the compress
		 * HEADER is NOT in the vb2 buffer -- meson-vdec wrote it to a
		 * separate per-slot buffer and registered the {body base ->
		 * header} association via meson_overlay_fbc_set_header(). If
		 * the registry has a header for this body base, point the AFBC
		 * HEAD at it and keep the body at the vb2 base; this supersedes
		 * the computed head above. If NOT registered (e.g. a non-decoder
		 * FBC FB, or a decode path that didn't register), fall back to
		 * the computed head -- do not crash.
		 */
		fbc_header = meson_overlay_fbc_get_header(priv->viu.vd2_addr0);
		if (fbc_header) {
			priv->viu.vd2_afbc_body_addr = priv->viu.vd2_addr0 >> 4;
			priv->viu.vd2_afbc_head_addr = fbc_header >> 4;
		} else {
			DRM_DEBUG("VD2 AFBC body 0x%x: no registered compress header, using computed head 0x%x\n",
				  priv->viu.vd2_addr0,
				  priv->viu.vd2_afbc_head_addr);
		}
	}

	priv->viu.vd2_enabled = true;

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		meson_overlay2_hdr2_set_pipe(priv,
					     &to_meson_overlay2_state(new_state)->pipe,
					     src_w, src_h);

	DRM_DEBUG_DRIVER("\n");
}

static void meson_overlay2_atomic_disable(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	struct meson_overlay2 *meson_overlay2 = to_meson_overlay2(plane);
	struct meson_drm *priv = meson_overlay2->priv;

	DRM_DEBUG_DRIVER("\n");

	priv->viu.vd2_enabled = false;
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		meson_overlay2_hdr2_set_pipe(priv, NULL, 0, 0);

	/* Disable VD2 in the blend tree */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		writel_relaxed(0, priv->io_base + _REG(VD2_BLEND_SRC_CTRL));
		writel_relaxed(0, priv->io_base + _REG(VD2_IF0_GEN_REG + 0x17b0));
	} else {
		writel_bits_relaxed(VPP_VD2_POSTBLEND | VPP_VD2_PREBLEND, 0,
				    priv->io_base + _REG(VPP_MISC));
	}
}

static const struct drm_plane_helper_funcs meson_overlay2_helper_funcs = {
	.atomic_check	= meson_overlay2_atomic_check,
	.atomic_disable	= meson_overlay2_atomic_disable,
	.atomic_update	= meson_overlay2_atomic_update,
};

/* AFBC-002: accept linear (for the non-FBC formats) + AMLOGIC_FBC (8/10-bit
 * YUV420 only), mirroring meson_overlay.c's VD1 modifier validation. */
static bool meson_overlay2_format_mod_supported(struct drm_plane *plane,
						u32 format, u64 modifier)
{
	if (modifier == DRM_FORMAT_MOD_LINEAR &&
	    format != DRM_FORMAT_YUV420_8BIT &&
	    format != DRM_FORMAT_YUV420_10BIT)
		return true;

	if ((modifier & DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) ==
			DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) {
		unsigned int layout = modifier &
			DRM_FORMAT_MOD_AMLOGIC_FBC(
				__fourcc_mod_amlogic_layout_mask, 0);
		unsigned int options =
			(modifier >> __fourcc_mod_amlogic_options_shift) &
			__fourcc_mod_amlogic_options_mask;

		/* AMLOGIC_FBC is G12A+ only (no video FBC decoder on pre-G12A, and the
		 * meson-vdec there outputs linear NV12). Gate it off so GXL/GXM stop
		 * advertising an unusable modifier. Mirror of the VD1 overlay gate. */
		if (!meson_vpu_is_compatible(to_meson_overlay2(plane)->priv,
					     VPU_COMPATIBLE_G12A))
			return false;

		if (format != DRM_FORMAT_YUV420_8BIT &&
		    format != DRM_FORMAT_YUV420_10BIT)
			return false;
		if (layout != AMLOGIC_FBC_LAYOUT_BASIC &&
		    layout != AMLOGIC_FBC_LAYOUT_SCATTER)
			return false;
		if (options && options != AMLOGIC_FBC_OPTION_MEM_SAVING)
			return false;

		return true;
	}

	return false;
}

static const struct drm_plane_funcs meson_overlay2_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.atomic_create_state	= meson_overlay2_create_state,
	.atomic_duplicate_state = meson_overlay2_duplicate_state,
	.atomic_destroy_state	= meson_overlay2_destroy_state,
	.format_mod_supported	= meson_overlay2_format_mod_supported,
};

/*
 * Linear: 4:2:0 family + RGB888 (planar 4:2:2/4:4:4 deferred -- the 1:1 path
 * hardcodes chroma height to src_h/2, valid for 4:2:0). AFBC-only formats
 * (YUV420 8/10-bit) are accepted via the AMLOGIC_FBC modifiers below.
 *
 * #18: DRM_FORMAT_YUYV (packed 4:2:2) used to be advertised here despite this
 * file's own chroma-height math being 4:2:0-only (src_h/2 on BOTH axes;
 * 4:2:2 chroma is full height, not halved) -- and despite the vertical
 * formatter (VD_VERT_FMT_EN/VD_VERT_PHASE_STEP) YUYV's switch case programs
 * applying that same wrong /2 vertical chroma decimation. Fixing the
 * formatter geometry needs datasheet-level VD-formatter detail; drop the
 * format from the advertised list instead of shipping one that silently
 * loses vertical chroma resolution.
 */
static const uint32_t supported_drm_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_YUV420,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_YUV420_8BIT,  /* Amlogic FBC only */
	DRM_FORMAT_YUV420_10BIT, /* Amlogic FBC only */
};

/* AFBC-002: advertise the AMLOGIC_FBC layouts (mirror of the VD1 overlay) */
static const uint64_t format_modifiers[] = {
	DRM_FORMAT_MOD_AMLOGIC_FBC(AMLOGIC_FBC_LAYOUT_SCATTER,
				   AMLOGIC_FBC_OPTION_MEM_SAVING),
	DRM_FORMAT_MOD_AMLOGIC_FBC(AMLOGIC_FBC_LAYOUT_BASIC,
				   AMLOGIC_FBC_OPTION_MEM_SAVING),
	DRM_FORMAT_MOD_AMLOGIC_FBC(AMLOGIC_FBC_LAYOUT_SCATTER, 0),
	DRM_FORMAT_MOD_AMLOGIC_FBC(AMLOGIC_FBC_LAYOUT_BASIC, 0),
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

/*
 * A9: VD2 reads a linear buffer at its address, without a canvas. Its HDR block
 * turns YCbCr into RGB, because the blenders carry RGB there (meson_viu_a9_init()).
 *
 * The read interface has no mode for 16-bit samples (P010) and none for 32-bit
 * pixels with 8-bit components (XRGB8888), so neither format is offered.
 */
#define MESON_A9_VD_MAX_WIDTH		4096	/* the line buffer behind the read */
#define MESON_A9_VD_MAX_HEIGHT		2160
#define MESON_A9_VD_ADDR_ALIGN		64
#define MESON_A9_VD_STRIDE_ALIGN	16
#define MESON_A9_VD_MAX_STRIDE		(0x1fff * 16)

static const int meson_a9_vd2_mtx_bgr888[9] = { 1024, 0, 0,  0, 1024, 0,  0, 0, 1024 };
static const int meson_a9_vd2_mtx_rgb888[9] = { 0, 0, 1024,  0, 1024, 0,  1024, 0, 0 };
static const int meson_a9_vd2_off_zero[3];

struct meson_a9_vd2_geometry {
	struct drm_rect src;		/* the pixels to fetch */
	u32 ratio_x, ratio_y;		/* 18-bit fractions, after the pre-scalers */
	bool scaled, pre_h, pre_v;
};

static void meson_a9_overlay2_geometry(const struct drm_plane_state *state,
				       struct meson_a9_vd2_geometry *geo)
{
	struct drm_rect *src = &geo->src;

	/* From the rectangles as set, so that clipping does not change the ratio */
	geo->scaled = state->src_w != state->crtc_w << 16 ||
		      state->src_h != state->crtc_h << 16;
	geo->ratio_x = div_u64((u64)state->src_w << 2, state->crtc_w);
	geo->ratio_y = div_u64((u64)state->src_h << 2, state->crtc_h);

	/*
	 * The vertical pre-scaler buffers lines of half the width that VD2 reads,
	 * so it works only behind the horizontal one.
	 */
	geo->pre_h = geo->ratio_x >= 2 << 18;
	geo->pre_v = geo->pre_h && geo->ratio_y >= 2 << 18;
	geo->ratio_x >>= geo->pre_h;
	geo->ratio_y >>= geo->pre_v;

	/* Whole pixels around a clipped source */
	src->x1 = state->src.x1 >> 16;
	src->y1 = state->src.y1 >> 16;
	src->x2 = DIV_ROUND_UP(state->src.x2, 1 << 16);
	src->y2 = DIV_ROUND_UP(state->src.y2, 1 << 16);

	if (!geo->scaled)
		return;

	/* Clipping can leave an odd start or size: a pixel less at the edge */
	if (state->fb->format->vsub == 2)
		src->y1 = round_down(src->y1, 2);
	if (geo->pre_h)
		src->x2 -= drm_rect_width(src) & 1;
	if (geo->pre_v)
		src->y2 -= drm_rect_height(src) & 1;
}

/*
 * VD2 reads and scales the lines of the source while the encoder shows those of
 * the plane, at one pixel per clock and with the vendor driver's margin of 1/16.
 */
static bool meson_a9_overlay2_fast_enough(struct meson_drm *priv,
					  const struct drm_plane_state *state,
					  const struct drm_display_mode *mode)
{
	u64 rate = (u64)(state->src_w >> 16) * (state->src_h >> 16);

	/* times the lines per second, over the lines of the plane */
	rate = div_u64(rate * mode->clock, mode->htotal);
	rate = div_u64(rate * 1000, state->crtc_h);

	return rate + rate / 16 <= priv->vpu_rate;
}

static int meson_a9_overlay2_atomic_check(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct meson_drm *priv = to_meson_overlay2(plane)->priv;
	struct drm_crtc_state *crtc_state;
	struct meson_a9_vd2_geometry geo;
	int i, ret;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(state, new_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  FRAC_16_16(1, 5),
						  FRAC_16_16(4, 1),
						  true, true);
	if (ret || !new_state->visible)
		return ret;

	if (crtc_state->mode.flags & DRM_MODE_FLAG_INTERLACE)
		return -EINVAL;

	meson_a9_overlay2_geometry(new_state, &geo);
	if (drm_rect_width(&geo.src) > MESON_A9_VD_MAX_WIDTH ||
	    drm_rect_height(&geo.src) > MESON_A9_VD_MAX_HEIGHT) {
		drm_dbg_atomic(plane->dev, "VD2 cannot read " DRM_RECT_FMT "\n",
			       DRM_RECT_ARG(&geo.src));
		return -EINVAL;
	}

	if (geo.scaled &&
	    !meson_a9_overlay2_fast_enough(priv, new_state, &crtc_state->mode)) {
		drm_dbg_atomic(plane->dev, "VD2 is too slow to scale %ux%u to %ux%u\n",
			       new_state->src_w >> 16, new_state->src_h >> 16,
			       new_state->crtc_w, new_state->crtc_h);
		return -EINVAL;
	}

	/* The chroma phase is set for a source that starts on an even line */
	if (fb->format->vsub == 2 &&
	    (geo.src.y1 & 1 || new_state->src_y >> 16 & 1)) {
		drm_dbg_atomic(plane->dev, "VD2 cannot start on odd line %d\n",
			       geo.src.y1);
		return -EINVAL;
	}

	for (i = 0; i < fb->format->num_planes; i++) {
		if (!IS_ALIGNED(fb->offsets[i], MESON_A9_VD_ADDR_ALIGN) ||
		    !IS_ALIGNED(fb->pitches[i], MESON_A9_VD_STRIDE_ALIGN) ||
		    fb->pitches[i] > MESON_A9_VD_MAX_STRIDE) {
			drm_dbg_atomic(plane->dev,
				       "VD2 cannot read plane %d, stride %u, offset %u\n",
				       i, fb->pitches[i], fb->offsets[i]);
			return -EINVAL;
		}
	}

	return 0;
}

static void meson_a9_overlay2_atomic_disable(struct drm_plane *plane,
					     struct drm_atomic_commit *state)
{
	struct meson_drm *priv = to_meson_overlay2(plane)->priv;
	unsigned long flags;

	/* Not between the writes of the vsync handler */
	spin_lock_irqsave(&priv->drm->event_lock, flags);

	priv->viu.vd2_enabled = false;
	meson_viu_a9_blend(priv);
	writel_relaxed(0, priv->io_base + _REG(VD2_IF0_GEN_REG_A9));

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static void meson_a9_overlay2_setup_scaler(struct meson_drm *priv,
					   const struct meson_a9_vd2_geometry *geo,
					   const struct drm_rect *dst)
{
	u32 last_x = drm_rect_width(dst) - 1, last_y = drm_rect_height(dst) - 1;
	int phase, repeat_skip;

	if (!geo->scaled) {
		priv->viu.vd2_sc_misc = VPP_SC_VD_EN_ENABLE;
		return;
	}

	meson_overlay_get_vertical_phase(geo->ratio_y, &phase, &repeat_skip, false);

	priv->viu.vd2_hsc_soft = geo->ratio_x >= 2 << 18;
	priv->viu.vd2_hsc_region34_startp = last_x << 16 | last_x;
	priv->viu.vd2_hsc_region4_endp = last_x;
	priv->viu.vd2_hsc_start_phase_step = geo->ratio_x << 6;
	/* 8 taps: the first pixel three times more, for those left of it */
	priv->viu.vd2_hsc_phase_ctrl = FIELD_PREP(VD2_HSC_INI_RPT_NUM, 3) |
				       FIELD_PREP(VD2_HSC_INI_RCV_NUM, 8);

	priv->viu.vd2_vsc_soft = geo->ratio_y >= 2 << 18;
	priv->viu.vd2_vsc_region34_startp = last_y << 16 | last_y;
	priv->viu.vd2_vsc_region4_endp = last_y;
	priv->viu.vd2_vsc_start_phase_step = geo->ratio_y << 6;
	priv->viu.vd2_vsc_ini_phase = phase << 8;
	priv->viu.vd2_vsc_phase_ctrl = repeat_skip;

	priv->viu.vd2_sc_misc = VPP_VSC_BANK_LENGTH(4) |
				FIELD_PREP(VD2_SC_HBANK_LENGTH, 8) |
				VPP_SC_VD_EN_ENABLE | VPP_SC_TOP_EN_ENABLE |
				VPP_SC_HSC_EN_ENABLE | VPP_SC_VSC_EN_ENABLE |
				VD2_SC_LAST_LINE_FIX;
	if (geo->pre_h)
		priv->viu.vd2_sc_misc |= VD2_SC_PREHSC_EN;
	if (geo->pre_v)
		priv->viu.vd2_sc_misc |= VD2_SC_PREVSC_EN | VD2_SC_LINE_BUFFER_EN;
}

/* The registers are written at the next vsync, by meson_a9_crtc_enable_vd2() */
static void meson_a9_overlay2_atomic_update(struct drm_plane *plane,
					    struct drm_atomic_commit *state)
{
	struct meson_drm *priv = to_meson_overlay2(plane)->priv;
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	const struct drm_rect *dst = &new_state->dst;
	const int *coef, *preoff = meson_a9_vd2_off_zero;
	u32 gen_reg, gen_reg2 = 0, fmt_ctrl = 0, burst;
	struct meson_a9_vd2_geometry geo;
	struct drm_rect src;
	unsigned long flags;
	u32 chroma_w;

	if (!new_state->visible) {
		meson_a9_overlay2_atomic_disable(plane, state);
		return;
	}

	meson_a9_overlay2_geometry(new_state, &geo);
	src = geo.src;
	chroma_w = drm_rect_width(&src);

	gen_reg = VD_URGENT_CHROMA | VD_URGENT_LUMA | VD_HOLD_LINES(8) |
		  VD_CHRO_RPT_LASTL_CTRL | VD_LITTLE_ENDIAN | VD_ENABLE;

	switch (fb->format->format) {
	case DRM_FORMAT_NV12:
	case DRM_FORMAT_NV21:
		gen_reg |= VD_SEPARATE_EN;
		/* The other way round than with the canvas of older SoCs */
		gen_reg2 = VD_COLOR_MAP(fb->format->format == DRM_FORMAT_NV12 ? 2 : 1);
		fmt_ctrl = VD_HORZ_Y_C_RATIO(1) | VD_HORZ_FMT_EN |
			   VD_VERT_RPT_LINE0 | VD_VERT_INITIAL_PHASE(12) |
			   VD_VERT_PHASE_STEP(8) | VD_VERT_FMT_EN;
		/* An odd first pixel is the second one of its chroma sample */
		if (src.x1 & 1)
			fmt_ctrl |= VD_HORZ_INITIAL_PHASE(8);
		chroma_w = (src.x2 - 1) / 2 - src.x1 / 2 + 1;
		meson_hdr2_get_yuv_to_rgb(new_state->color_encoding,
					  new_state->color_range, &coef, &preoff);
		break;
	case DRM_FORMAT_RGB888:
		gen_reg |= VD_DEMUX_MODE_RGB | VD_BYTES_PER_PIXEL(2);
		coef = meson_a9_vd2_mtx_rgb888;
		break;
	default: /* DRM_FORMAT_BGR888, red is the first byte */
		gen_reg |= VD_DEMUX_MODE_RGB | VD_BYTES_PER_PIXEL(2);
		coef = meson_a9_vd2_mtx_bgr888;
		break;
	}

	/* The longest burst that a line holds a whole number of */
	if (!IS_ALIGNED(fb->pitches[0], 32))
		burst = 0;
	else if (!IS_ALIGNED(fb->pitches[0], 64))
		burst = 1;
	else
		burst = 2;

	spin_lock_irqsave(&priv->drm->event_lock, flags);

	priv->viu.vd2_if0_gen_reg = gen_reg;
	priv->viu.vd2_if0_gen_reg2 = gen_reg2;
	priv->viu.vd2_if0_gen_reg3 = FIELD_PREP(VD2_IF0_BURST_LEN, burst) |
				     FIELD_PREP(VD2_IF0_BURST_LEN_CB, burst) |
				     FIELD_PREP(VD2_IF0_BURST_LEN_CR, burst);
	priv->viu.viu_vd2_fmt_ctrl = fmt_ctrl | VD_FMT_BIT29_A9;
	/* 13 bits each, one more than on older SoCs */
	priv->viu.viu_vd2_fmt_w = drm_rect_width(&src) << 16 | chroma_w;
	priv->viu.vd2_if0_luma_x0 = VD_X_START(src.x1) | VD_X_END(src.x2 - 1);
	priv->viu.vd2_if0_luma_y0 = VD_Y_START(src.y1) | VD_Y_END(src.y2 - 1);
	priv->viu.vd2_if0_chroma_x0 = 0;
	priv->viu.vd2_if0_chroma_y0 = 0;
	priv->viu.vd2_addr0 = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr + fb->offsets[0];
	priv->viu.vd2_stride0 = fb->pitches[0];
	priv->viu.vd2_addr1 = 0;
	priv->viu.vd2_stride1 = 0;
	if (fb->format->num_planes == 2) {
		priv->viu.vd2_if0_chroma_x0 = VD_X_START(src.x1 / 2) |
					      VD_X_END((src.x2 - 1) / 2);
		priv->viu.vd2_if0_chroma_y0 = VD_Y_START(src.y1 / 2) |
					      VD_Y_END((src.y2 - 1) / 2);
		priv->viu.vd2_addr1 = drm_fb_dma_get_gem_obj(fb, 1)->dma_addr +
				      fb->offsets[1];
		priv->viu.vd2_stride1 = fb->pitches[1];
	}
	priv->viu.vd2_mtx_coef = coef;
	priv->viu.vd2_mtx_preoff = preoff;

	priv->viu.vd2_hdr_in_size = drm_rect_height(&src) << 16 |
				    drm_rect_width(&src);
	meson_a9_overlay2_setup_scaler(priv, &geo, dst);
	priv->viu.vd2_dst_h_start_end = dst->x1 << 16 | (dst->x2 - 1);
	priv->viu.vd2_dst_v_start_end = dst->y1 << 16 | (dst->y2 - 1);
	priv->viu.vd2_zpos = new_state->zpos;
	priv->viu.vd2_enabled = true;

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static const struct drm_plane_helper_funcs meson_a9_overlay2_helper_funcs = {
	.atomic_check	= meson_a9_overlay2_atomic_check,
	.atomic_disable	= meson_a9_overlay2_atomic_disable,
	.atomic_update	= meson_a9_overlay2_atomic_update,
};

static const u32 meson_a9_overlay2_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_BGR888,
};

static const u64 meson_a9_overlay2_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static int meson_a9_overlay2_create(struct meson_drm *priv,
				    struct drm_plane *plane)
{
	int ret;

	ret = drm_universal_plane_init(priv->drm, plane, 0xFF,
				       &meson_overlay2_funcs,
				       meson_a9_overlay2_formats,
				       ARRAY_SIZE(meson_a9_overlay2_formats),
				       meson_a9_overlay2_modifiers,
				       DRM_PLANE_TYPE_OVERLAY, "meson_overlay2_plane");
	if (ret)
		return ret;

	drm_plane_helper_add(plane, &meson_a9_overlay2_helper_funcs);

	/* In front of OSD1 or behind it, but not between the OSDs */
	drm_plane_create_zpos_property(plane, 1, 0, 1);
	drm_plane_create_color_properties(plane,
					  BIT(DRM_COLOR_YCBCR_BT601) |
					  BIT(DRM_COLOR_YCBCR_BT709),
					  BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
					  BIT(DRM_COLOR_YCBCR_FULL_RANGE),
					  DRM_COLOR_YCBCR_BT709,
					  DRM_COLOR_YCBCR_LIMITED_RANGE);

	priv->overlay2_plane = plane;

	return 0;
}

int meson_overlay2_create(struct meson_drm *priv)
{
	struct meson_overlay2 *meson_overlay2;
	struct drm_plane *plane;
	int ret;

	DRM_DEBUG_DRIVER("\n");

	meson_overlay2 = devm_kzalloc(priv->drm->dev, sizeof(*meson_overlay2),
				      GFP_KERNEL);
	if (!meson_overlay2)
		return -ENOMEM;

	meson_overlay2->priv = priv;
	plane = &meson_overlay2->base;

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_A9)) {
		ret = meson_a9_overlay2_create(priv, plane);
		if (ret)
			devm_kfree(priv->drm->dev, meson_overlay2);
		return ret;
	}

	/* #29: return value used to go unchecked. */
	ret = drm_universal_plane_init(priv->drm, plane, 0xFF,
					&meson_overlay2_funcs,
					supported_drm_formats,
					ARRAY_SIZE(supported_drm_formats),
					format_modifiers,
					DRM_PLANE_TYPE_OVERLAY, "meson_overlay2_plane");
	if (ret) {
		devm_kfree(priv->drm->dev, meson_overlay2);
		return ret;
	}

	drm_plane_helper_add(plane, &meson_overlay2_helper_funcs);

	/* VD2 video plane. On G12A+ the VPP post-blend ports are reassignable, so
	 * zpos is mutable [0,3] (default 1 = above VD1, below the OSD band 2/3 ->
	 * video group below OSD, matching the Phase-1 default composite).
	 *
	 * #28: pre-G12A (GXL/GXM) used to expose an immutable zpos of 3 (above
	 * OSD2=2/OSD1=1), contradicting the G12A+ "video below OSD" default and
	 * VD1's own pre-G12A immutable value of 0. The legacy VPP_MISC layout
	 * gives VD1/VD2 a dedicated PREBLEND stage (VPP_VD1_PREBLEND/
	 * VPP_VD2_PREBLEND, bits 14/15) combining them into one video signal
	 * upstream of the fixed POSTBLEND stack, while OSD1/OSD2 use
	 * POSTBLEND-only + FG-select bits -- the classic legacy Amlogic layout
	 * where preblended video sits below the OSD band. The vendor BSP
	 * (video_hw.c vpp_zorder_check()) also programs VD1/VD2 order
	 * dynamically via these same bits, confirming "immutable" here is this
	 * driver's own Phase-1 simplification (meson_crtc.c's pre-G12A
	 * enable_vd2()/enable_osd2() just toggle static bits, consuming neither
	 * vd2_zpos nor osd2_zpos) rather than a silicon constraint -- so the
	 * exposed VALUE should reflect the correct default composite.
	 *
	 * Measured through VDIN writeback on GXL (overlapping rectangles): VD2
	 * composites above VD1 and below both OSDs. So GXL reports the same
	 * stack as the G12A+ defaults, each plane its own value: VD1 0, VD2 1,
	 * OSD1 2, OSD2 3. VD2 used to share VD1's 0, which left the order to
	 * the plane-id tie-break of drm_atomic_normalize_zpos(). */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		drm_plane_create_zpos_property(plane, 1, 0, 4);
	else
		drm_plane_create_zpos_immutable_property(plane, 1);

	/*
	 * VD2 has no input matrix on G12A/SM1 (the vendor converts VD1 only), and
	 * the post-blend takes video as BT.709 limited (measured on SM1): that is
	 * the one encoding this plane shows correctly.
	 */
	drm_plane_create_color_properties(plane, BIT(DRM_COLOR_YCBCR_BT709),
					  BIT(DRM_COLOR_YCBCR_LIMITED_RANGE),
					  DRM_COLOR_YCBCR_BT709,
					  DRM_COLOR_YCBCR_LIMITED_RANGE);

	if ((of_machine_is_compatible("amlogic,sm1") || of_machine_is_compatible("amlogic,g12b")) &&
	    meson_hdr2_pipe_create(plane, "VD2 HDR2"))
		drm_warn(priv->drm, "VD2: no colour pipeline\n");

	priv->overlay2_plane = plane;

	DRM_DEBUG_DRIVER("\n");

	return 0;
}
