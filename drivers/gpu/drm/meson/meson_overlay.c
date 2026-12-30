// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_device.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_colorop.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_property.h>
#include <linux/soc/amlogic/meson-canvas.h>

#include "meson_overlay.h"
#include "meson_registers.h"
#include "meson_venc.h"
#include "meson_viu.h"
#include "meson_vpp.h"

/* VD1_IF0_GEN_REG */
#define VD_URGENT_CHROMA		BIT(28)
#define VD_URGENT_LUMA			BIT(27)
#define VD_HOLD_LINES(lines)		FIELD_PREP(GENMASK(24, 19), lines)
#define VD_DEMUX_MODE_RGB		BIT(16)
#define VD_BYTES_PER_PIXEL(val)		FIELD_PREP(GENMASK(15, 14), val)
#define VD_CHRO_RPT_LASTL_CTRL		BIT(6)
#define VD_LITTLE_ENDIAN		BIT(4)
#define VD_SEPARATE_EN			BIT(1)
#define VD_ENABLE			BIT(0)

/* VD1_IF0_CANVAS0 */
#define CANVAS_ADDR2(addr)		FIELD_PREP(GENMASK(23, 16), addr)
#define CANVAS_ADDR1(addr)		FIELD_PREP(GENMASK(15, 8), addr)
#define CANVAS_ADDR0(addr)		FIELD_PREP(GENMASK(7, 0), addr)

/* VD1_IF0_LUMA_X0 VD1_IF0_CHROMA_X0 */
#define VD_X_START(value)		FIELD_PREP(GENMASK(14, 0), value)
#define VD_X_END(value)			FIELD_PREP(GENMASK(30, 16), value)

/* VD1_IF0_LUMA_Y0 VD1_IF0_CHROMA_Y0 */
#define VD_Y_START(value)		FIELD_PREP(GENMASK(12, 0), value)
#define VD_Y_END(value)			FIELD_PREP(GENMASK(28, 16), value)

/* VD1_IF0_GEN_REG2 */
#define VD_COLOR_MAP(value)		FIELD_PREP(GENMASK(1, 0), value)

/* VIU_VD1_FMT_CTRL */
#define VD_HORZ_Y_C_RATIO(value)	FIELD_PREP(GENMASK(22, 21), value)
#define VD_HORZ_FMT_EN			BIT(20)
#define VD_VERT_RPT_LINE0		BIT(16)
#define VD_VERT_INITIAL_PHASE(value)	FIELD_PREP(GENMASK(11, 8), value)
#define VD_VERT_PHASE_STEP(value)	FIELD_PREP(GENMASK(7, 1), value)
#define VD_VERT_FMT_EN			BIT(0)

/* VPP_POSTBLEND_VD1_H_START_END */
#define VD_H_END(value)			FIELD_PREP(GENMASK(11, 0), value)
#define VD_H_START(value)		FIELD_PREP(GENMASK(27, 16), \
						   ((value) & GENMASK(13, 0)))

/* VPP_POSTBLEND_VD1_V_START_END */
#define VD_V_END(value)			FIELD_PREP(GENMASK(11, 0), value)
#define VD_V_START(value)		FIELD_PREP(GENMASK(27, 16), value)

/* VPP_BLEND_VD2_V_START_END */
#define VD2_V_END(value)		FIELD_PREP(GENMASK(11, 0), value)
#define VD2_V_START(value)		FIELD_PREP(GENMASK(27, 16), value)

/* VIU_VD1_FMT_W */
#define VD_V_WIDTH(value)		FIELD_PREP(GENMASK(11, 0), value)
#define VD_H_WIDTH(value)		FIELD_PREP(GENMASK(27, 16), value)

/* VPP_HSC_REGION12_STARTP VPP_HSC_REGION34_STARTP */
#define VD_REGION24_START(value)	FIELD_PREP(GENMASK(11, 0), value)
#define VD_REGION13_END(value)		FIELD_PREP(GENMASK(27, 16), value)

/* AFBC_ENABLE */
#define AFBC_DEC_ENABLE			BIT(8)
#define AFBC_FRM_START			BIT(0)

/* AFBC_MODE */
#define AFBC_HORZ_SKIP_UV(value)	FIELD_PREP(GENMASK(1, 0), value)
#define AFBC_VERT_SKIP_UV(value)	FIELD_PREP(GENMASK(3, 2), value)
#define AFBC_HORZ_SKIP_Y(value)		FIELD_PREP(GENMASK(5, 4), value)
#define AFBC_VERT_SKIP_Y(value)		FIELD_PREP(GENMASK(7, 6), value)
#define AFBC_COMPBITS_YUV(value)	FIELD_PREP(GENMASK(13, 8), value)
#define AFBC_COMPBITS_8BIT		0
#define AFBC_COMPBITS_10BIT		(2 | (2 << 2) | (2 << 4))
#define AFBC_BURST_LEN(value)		FIELD_PREP(GENMASK(15, 14), value)
#define AFBC_HOLD_LINE_NUM(value)	FIELD_PREP(GENMASK(22, 16), value)
#define AFBC_MIF_URGENT(value)		FIELD_PREP(GENMASK(25, 24), value)
#define AFBC_REV_MODE(value)		FIELD_PREP(GENMASK(27, 26), value)
#define AFBC_BLK_MEM_MODE		BIT(28)
#define AFBC_SCATTER_MODE		BIT(29)
#define AFBC_SOFT_RESET			BIT(31)

/* AFBC_SIZE_IN */
#define AFBC_HSIZE_IN(value)		FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_VSIZE_IN(value)		FIELD_PREP(GENMASK(12, 0), value)

/* AFBC_DEC_DEF_COLOR */
#define AFBC_DEF_COLOR_Y(value)		FIELD_PREP(GENMASK(29, 20), value)
#define AFBC_DEF_COLOR_U(value)		FIELD_PREP(GENMASK(19, 10), value)
#define AFBC_DEF_COLOR_V(value)		FIELD_PREP(GENMASK(9, 0), value)

/* AFBC_CONV_CTRL */
#define AFBC_CONV_LBUF_LEN(value)	FIELD_PREP(GENMASK(11, 0), value)

/* AFBC_LBUF_DEPTH */
#define AFBC_DEC_LBUF_DEPTH(value)	FIELD_PREP(GENMASK(27, 16), value)
#define AFBC_MIF_LBUF_DEPTH(value)	FIELD_PREP(GENMASK(11, 0), value)

/* AFBC_OUT_XSCOPE/AFBC_SIZE_OUT */
#define AFBC_HSIZE_OUT(value)		FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_VSIZE_OUT(value)		FIELD_PREP(GENMASK(12, 0), value)
#define AFBC_OUT_HORZ_BGN(value)	FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_OUT_HORZ_END(value)	FIELD_PREP(GENMASK(12, 0), value)

/* AFBC_OUT_YSCOPE */
#define AFBC_OUT_VERT_BGN(value)	FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_OUT_VERT_END(value)	FIELD_PREP(GENMASK(12, 0), value)

/* AFBC_VD_CFMT_CTRL */
#define AFBC_HORZ_RPT_PIXEL0		BIT(23)
#define AFBC_HORZ_Y_C_RATIO(value)	FIELD_PREP(GENMASK(22, 21), value)
#define AFBC_HORZ_FMT_EN		BIT(20)
#define AFBC_VERT_RPT_LINE0		BIT(16)
#define AFBC_VERT_INITIAL_PHASE(value)	FIELD_PREP(GENMASK(11, 8), value)
#define AFBC_VERT_PHASE_STEP(value)	FIELD_PREP(GENMASK(7, 1), value)
#define AFBC_VERT_FMT_EN		BIT(0)

/* AFBC_VD_CFMT_W */
#define AFBC_VD_V_WIDTH(value)		FIELD_PREP(GENMASK(11, 0), value)
#define AFBC_VD_H_WIDTH(value)		FIELD_PREP(GENMASK(27, 16), value)

/* AFBC_MIF_HOR_SCOPE */
#define AFBC_MIF_BLK_BGN_H(value)	FIELD_PREP(GENMASK(25, 16), value)
#define AFBC_MIF_BLK_END_H(value)	FIELD_PREP(GENMASK(9, 0), value)

/* AFBC_MIF_VER_SCOPE */
#define AFBC_MIF_BLK_BGN_V(value)	FIELD_PREP(GENMASK(27, 16), value)
#define AFBC_MIF_BLK_END_V(value)	FIELD_PREP(GENMASK(11, 0), value)

/* AFBC_PIXEL_HOR_SCOPE */
#define AFBC_DEC_PIXEL_BGN_H(value)	FIELD_PREP(GENMASK(28, 16), \
						   ((value) & GENMASK(12, 0)))
#define AFBC_DEC_PIXEL_END_H(value)	FIELD_PREP(GENMASK(12, 0), value)

/* AFBC_PIXEL_VER_SCOPE */
#define AFBC_DEC_PIXEL_BGN_V(value)	FIELD_PREP(GENMASK(28, 16), value)
#define AFBC_DEC_PIXEL_END_V(value)	FIELD_PREP(GENMASK(12, 0), value)

/* AFBC_VD_CFMT_H */
#define AFBC_VD_HEIGHT(value)		FIELD_PREP(GENMASK(12, 0), value)

/*
 * Phase 3: per-commit interlaced field input mode. Drives the VD1 VFORMATTER
 * vertical init-phase (VIU_VD1_FMT_CTRL[11:8]): progressive=0xc (default, the
 * chroma-siting value), top field=0xe, bottom field=0xa (BSP-confirmed). This
 * is field-phase selection (bob/weave), not motion-adaptive deinterlace (that
 * stays the DI block's job). Userspace alternates top/bottom per field flip.
 */
enum meson_overlay_field {
	MESON_FIELD_PROGRESSIVE = 0,
	MESON_FIELD_TOP = 1,
	MESON_FIELD_BOTTOM = 2,
};

struct meson_overlay {
	struct drm_plane base;
	struct meson_drm *priv;
	struct drm_property *field_prop;
};
#define to_meson_overlay(x) container_of(x, struct meson_overlay, base)

/* Plane state subclass: the custom "field" property value and the colour pipeline */
struct meson_overlay_state {
	struct drm_plane_state base;
	u32 field;
	struct meson_vd1_pipe pipe;
};
#define to_meson_overlay_state(x) \
	container_of(x, struct meson_overlay_state, base)

#define FRAC_16_16(mult, div)    (((mult) << 16) / (div))

/*
 * FBC-output compress-header registry.
 *
 * For an FBC-output (am21c) decode on use_mmu SoCs (G12A+/SM1), the decoder
 * writes the compress HEADER to a SEPARATE per-slot buffer mmu_header_paddr[slot]
 * (codec_hevc.c:1657-1658, HEVC_CM_HEADER_START_ADDR) -- it is NOT inside the
 * vb2 capture buffer.  The BODY *is* contiguous at offset 0 of the vb2 capture
 * buffer (vb2_dma_contig).  The VD1 AFBC scatter decoder therefore needs
 * AFBC_HEAD_BADDR = mmu_header_paddr[slot] and AFBC_BODY_BADDR = vb2 base.
 * The display side only has a handle to the vb2 buffer (the DRM FB), so
 * meson-vdec must hand us the per-buffer header phys addr.
 *
 * This registry is the channel.  It lives in meson-DRM (built-in =y) and is
 * written by meson-vdec (=m) via the EXPORT_SYMBOL_GPL'd setter below -- a =m
 * module may call a symbol exported by =y code, but not the reverse, so the
 * registry MUST live on the DRM side.  Keyed/looked-up by the body base (the
 * vb2 capture-buffer dma_addr, which equals gem->dma_addr + offsets[0] on the
 * display side).  No IOMMU anywhere on this fleet (GXL/G12A/G12B/SM1), so the
 * addresses are raw phys.  S0 PoC proved head=mmu_header_paddr -> 23.4 dB
 * (vs 7.7 dB for any vb2-buffer-based head); this supersedes the S0 PoC
 * debugfs node + fbc_head_override module param.
 */
#define MESON_FBC_HDR_REG_SIZE 32

struct meson_fbc_hdr_entry {
	dma_addr_t body_base;		/* vb2 capture-buffer base (AFBC body) */
	dma_addr_t header_paddr;	/* mmu_header_paddr[slot] (AFBC head) */
	u64 seq;			/* insertion order, for oldest-slot evict */
};

static struct meson_fbc_hdr_entry meson_fbc_hdr_reg[MESON_FBC_HDR_REG_SIZE];
static u64 meson_fbc_hdr_seq;
static DEFINE_SPINLOCK(meson_fbc_hdr_lock);

/**
 * meson_overlay_fbc_set_header - associate an FBC-output body base with its
 *	compress-header phys addr.
 * @body_base:   vb2 capture-buffer dma_addr (the contiguous am21c body base).
 * @header_paddr: mmu_header_paddr[slot] for that frame (the am21c compress
 *	header the VD1 AFBC scatter HEAD must read).  Pass 0 to clear the entry.
 *
 * Called by meson-vdec (codec_hevc_set_sao) per FBC-output frame, right after
 * the HW is programmed to write the header to mmu_header_paddr[slot].  Replaces
 * an existing entry for the same body_base; otherwise takes a free slot, or
 * evicts the oldest.  Strict no-op channel for non-FBC decode (meson-vdec only
 * calls this for use_mmu && codec_hevc_is_fbc_output).
 */
void meson_overlay_fbc_set_header(dma_addr_t body_base, dma_addr_t header_paddr)
{
	unsigned long flags;
	int i, free = -1, oldest = 0;
	u64 oldest_seq = U64_MAX;

	if (!body_base)
		return;

	spin_lock_irqsave(&meson_fbc_hdr_lock, flags);

	for (i = 0; i < MESON_FBC_HDR_REG_SIZE; i++) {
		if (meson_fbc_hdr_reg[i].body_base == body_base) {
			/* Update in place (header_paddr==0 clears the entry). */
			if (header_paddr) {
				meson_fbc_hdr_reg[i].header_paddr = header_paddr;
				meson_fbc_hdr_reg[i].seq = ++meson_fbc_hdr_seq;
			} else {
				meson_fbc_hdr_reg[i].body_base = 0;
				meson_fbc_hdr_reg[i].header_paddr = 0;
			}
			spin_unlock_irqrestore(&meson_fbc_hdr_lock, flags);
			return;
		}
		if (meson_fbc_hdr_reg[i].body_base == 0 && free < 0)
			free = i;
		if (meson_fbc_hdr_reg[i].seq < oldest_seq) {
			oldest_seq = meson_fbc_hdr_reg[i].seq;
			oldest = i;
		}
	}

	if (header_paddr) {
		/* Insert: prefer a free slot, else evict the oldest. */
		i = free >= 0 ? free : oldest;
		meson_fbc_hdr_reg[i].body_base = body_base;
		meson_fbc_hdr_reg[i].header_paddr = header_paddr;
		meson_fbc_hdr_reg[i].seq = ++meson_fbc_hdr_seq;
	}

	spin_unlock_irqrestore(&meson_fbc_hdr_lock, flags);
}
EXPORT_SYMBOL_GPL(meson_overlay_fbc_set_header);

/**
 * meson_overlay_fbc_get_header - look up the compress-header phys addr for
 *	an FBC-output body base.
 * @body_base: vb2 capture-buffer dma_addr (the contiguous am21c body base)
 *	to look up, as registered by meson_overlay_fbc_set_header().
 *
 * Returns the registered mmu_header_paddr[slot] for @body_base, or 0 if no
 * header is registered (caller then falls back to the legacy vb2-buffer-
 * based head computation -- see the VD1 AFBC path in
 * meson_overlay_atomic_update() for the canonical caller pattern). Exported
 * so meson_overlay2.c's VD2 AFBC path can consult the same registry.
 *
 */
dma_addr_t meson_overlay_fbc_get_header(dma_addr_t body_base)
{
	unsigned long flags;
	dma_addr_t header = 0;
	int i;

	spin_lock_irqsave(&meson_fbc_hdr_lock, flags);
	for (i = 0; i < MESON_FBC_HDR_REG_SIZE; i++) {
		if (meson_fbc_hdr_reg[i].body_base == body_base) {
			header = meson_fbc_hdr_reg[i].header_paddr;
			break;
		}
	}
	spin_unlock_irqrestore(&meson_fbc_hdr_lock, flags);

	return header;
}
EXPORT_SYMBOL_GPL(meson_overlay_fbc_get_header);

static int meson_vd1_pipe_check(struct drm_plane *plane, struct drm_atomic_commit *state);

/*
 * Refuse a linear fb a video plane's canvas entries cannot describe.
 *
 * VD1 and VD2 program each plane of a linear fb into its own canvas entry,
 * fb->pitches[i] into the 12-bit word-count field and the plane's height
 * into the 13-bit height field (meson-canvas.h), at commit time from the
 * vsync path in meson_crtc.c. The provider refuses an argument past either
 * field (finding K77), but by then the commit cannot fail: the refusal is
 * logged, the entry keeps whatever it held before -- another fb's address,
 * or another plane's -- and the flip scans that out. atomic_check is the
 * last place this fails cleanly, as the OSD planes already do in
 * meson_plane_atomic_check() (finding K97). An AFBC fb uses no canvas.
 */
int meson_overlay_check_canvas(struct drm_plane *plane,
			       const struct drm_framebuffer *fb,
			       const char *name)
{
	bool refused = false;
	unsigned int i;

	if (!fb || (fb->modifier & DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) ==
		   DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0))
		return 0;

	for (i = 0; i < fb->format->num_planes; i++) {
		u32 h = drm_format_info_plane_height(fb->format, fb->height, i);

		if (fb->pitches[i] > MESON_CANVAS_MAX_STRIDE) {
			DRM_DEV_ERROR(plane->dev->dev,
				      "%s: plane %u fb plane %u stride %u B past the canvas stride field (max %d B)\n",
				      name, plane->base.id, i, fb->pitches[i],
				      MESON_CANVAS_MAX_STRIDE);
			refused = true;
		}
		if (h > MESON_CANVAS_MAX_HEIGHT) {
			DRM_DEV_ERROR(plane->dev->dev,
				      "%s: plane %u fb plane %u height %u lines past the canvas height field (max %d lines)\n",
				      name, plane->base.id, i, h,
				      MESON_CANVAS_MAX_HEIGHT);
			refused = true;
		}
	}

	return refused ? -EINVAL : 0;
}

static int meson_overlay_atomic_check(struct drm_plane *plane,
				      struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_plane_state = drm_atomic_get_new_plane_state(state,
										 plane);
	struct drm_crtc_state *crtc_state;
	int ret;

	if (!new_plane_state->crtc)
		return 0;

	ret = meson_vd1_pipe_check(plane, state);
	if (ret)
		return ret;

	crtc_state = drm_atomic_get_crtc_state(state,
					       new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	ret = drm_atomic_helper_check_plane_state(new_plane_state,
						  crtc_state,
						  FRAC_16_16(1, 5),
						  FRAC_16_16(5, 1),
						  true, true);
	if (ret)
		return ret;

	return meson_overlay_check_canvas(plane, new_plane_state->fb, "vd1");
}

/* Takes a fixed 16.16 number and converts it to integer. */
static inline int64_t fixed16_to_int(int64_t value)
{
	return value >> 16;
}

static const uint8_t skip_tab[6] = {
	0x24, 0x04, 0x68, 0x48, 0x28, 0x08,
};

void meson_overlay_get_vertical_phase(unsigned int ratio_y, int *phase,
				      int *repeat, bool interlace)
{
	int offset_in = 0;
	int offset_out = 0;
	int repeat_skip = 0;

	if (!interlace && ratio_y > (1 << 18))
		offset_out = (1 * ratio_y) >> 10;

	while ((offset_in + (4 << 8)) <= offset_out) {
		repeat_skip++;
		offset_in += 4 << 8;
	}

	*phase = (offset_out - offset_in) >> 2;

	if (*phase > 0x100)
		repeat_skip++;

	*phase = *phase & 0xff;

	if (repeat_skip > 5)
		repeat_skip = 5;

	*repeat = skip_tab[repeat_skip];
}

static void meson_overlay_setup_scaler_params(struct meson_drm *priv,
					      struct drm_plane *plane,
					      bool interlace_mode)
{
	struct drm_crtc_state *crtc_state = priv->crtc->state;
	int video_top, video_left, video_width, video_height;
	struct drm_plane_state *state = plane->state;
	unsigned int vd_start_lines, vd_end_lines;
	unsigned int hd_start_lines, hd_end_lines;
	unsigned int crtc_height, crtc_width;
	unsigned int vsc_startp, vsc_endp;
	unsigned int hsc_startp, hsc_endp;
	unsigned int crop_top, crop_left;
	int vphase, vphase_repeat_skip;
	unsigned int ratio_x, ratio_y;
	int temp_height, temp_width;
	unsigned int w_in, h_in;
	int afbc_left, afbc_right;
	int afbc_top_src, afbc_bottom_src;
	int afbc_top, afbc_bottom;
	int temp, start, end;

	if (!crtc_state) {
		DRM_ERROR("Invalid crtc_state\n");
		return;
	}

	crtc_height = crtc_state->mode.vdisplay;
	crtc_width = crtc_state->mode.hdisplay;

	w_in = fixed16_to_int(state->src_w);
	h_in = fixed16_to_int(state->src_h);
	crop_top = fixed16_to_int(state->src_y);
	crop_left = fixed16_to_int(state->src_x);

	video_top = state->crtc_y;
	video_left = state->crtc_x;
	video_width = state->crtc_w;
	video_height = state->crtc_h;

	DRM_DEBUG("crtc_width %d crtc_height %d interlace %d\n",
		  crtc_width, crtc_height, interlace_mode);
	DRM_DEBUG("w_in %d h_in %d crop_top %d crop_left %d\n",
		  w_in, h_in, crop_top, crop_left);
	DRM_DEBUG("video top %d left %d width %d height %d\n",
		  video_top, video_left, video_width, video_height);

	ratio_x = (w_in << 18) / video_width;
	ratio_y = (h_in << 18) / video_height;

	if (ratio_x * video_width < (w_in << 18))
		ratio_x++;

	DRM_DEBUG("ratio x 0x%x y 0x%x\n", ratio_x, ratio_y);

	meson_overlay_get_vertical_phase(ratio_y, &vphase, &vphase_repeat_skip,
					 interlace_mode);

	DRM_DEBUG("vphase 0x%x skip %d\n", vphase, vphase_repeat_skip);

	/* Vertical */

	start = video_top + video_height / 2 - ((h_in << 17) / ratio_y);
	end = (h_in << 18) / ratio_y + start - 1;

	if (video_top < 0 && start < 0)
		vd_start_lines = (-(start) * ratio_y) >> 18;
	else if (start < video_top)
		vd_start_lines = ((video_top - start) * ratio_y) >> 18;
	else
		vd_start_lines = 0;

	if (video_top < 0)
		temp_height = min_t(unsigned int,
				    video_top + video_height - 1,
				    crtc_height - 1);
	else
		temp_height = min_t(unsigned int,
				    video_top + video_height - 1,
				    crtc_height - 1) - video_top + 1;

	temp = vd_start_lines + (temp_height * ratio_y >> 18);
	vd_end_lines = (temp <= (h_in - 1)) ? temp : (h_in - 1);

	vd_start_lines += crop_top;
	vd_end_lines += crop_top;

	/*
	 * TOFIX: Input frames are handled and scaled like progressive frames,
	 * proper handling of interlaced field input frames need to be figured
	 * out using the proper framebuffer flags set by userspace.
	 */
	if (interlace_mode) {
		start >>= 1;
		end >>= 1;
	}

	vsc_startp = max_t(int, start,
			   max_t(int, 0, video_top));
	vsc_endp = min_t(int, end,
			 min_t(int, crtc_height - 1,
			       video_top + video_height - 1));

	DRM_DEBUG("vsc startp %d endp %d start_lines %d end_lines %d\n",
		 vsc_startp, vsc_endp, vd_start_lines, vd_end_lines);

	afbc_top = round_down(vd_start_lines, 4);
	afbc_bottom = round_up(vd_end_lines + 1, 4);
	afbc_top_src = 0;
	afbc_bottom_src = round_up(h_in + 1, 4);

	DRM_DEBUG("afbc top %d (src %d) bottom %d (src %d)\n",
		  afbc_top, afbc_top_src, afbc_bottom, afbc_bottom_src);

	/* Horizontal */

	start = video_left + video_width / 2 - ((w_in << 17) / ratio_x);
	end = (w_in << 18) / ratio_x + start - 1;

	if (video_left < 0 && start < 0)
		hd_start_lines = (-(start) * ratio_x) >> 18;
	else if (start < video_left)
		hd_start_lines = ((video_left - start) * ratio_x) >> 18;
	else
		hd_start_lines = 0;

	if (video_left < 0)
		temp_width = min_t(unsigned int,
				   video_left + video_width - 1,
				   crtc_width - 1);
	else
		temp_width = min_t(unsigned int,
				   video_left + video_width - 1,
				   crtc_width - 1) - video_left + 1;

	temp = hd_start_lines + (temp_width * ratio_x >> 18);
	hd_end_lines = (temp <= (w_in - 1)) ? temp : (w_in - 1);

	priv->viu.vpp_line_in_length = hd_end_lines - hd_start_lines + 1;
	hsc_startp = max_t(int, start, max_t(int, 0, video_left));
	hsc_endp = min_t(int, end, min_t(int, crtc_width - 1,
					 video_left + video_width - 1));

	hd_start_lines += crop_left;
	hd_end_lines += crop_left;

	DRM_DEBUG("hsc startp %d endp %d start_lines %d end_lines %d\n",
		 hsc_startp, hsc_endp, hd_start_lines, hd_end_lines);

	/*
	 * The AFBC decoder is given the framebuffer's whole width, the cropped one
	 * would misplace its blocks; the pixel scope below picks the columns shown.
	 */
	afbc_left = 0;
	afbc_right = round_up(state->fb->width, 32);

	DRM_DEBUG("afbc left %d right %d\n", afbc_left, afbc_right);

	priv->viu.vpp_vsc_start_phase_step = ratio_y << 6;

	priv->viu.vpp_vsc_ini_phase = vphase << 8;
	priv->viu.vpp_vsc_phase_ctrl = (1 << 13) | (4 << 8) |
				       vphase_repeat_skip;

	priv->viu.vd1_if0_luma_x0 = VD_X_START(hd_start_lines) |
				    VD_X_END(hd_end_lines);
	priv->viu.vd1_if0_chroma_x0 = VD_X_START(hd_start_lines >> 1) |
				      VD_X_END(hd_end_lines >> 1);

	priv->viu.viu_vd1_fmt_w =
			VD_H_WIDTH(hd_end_lines - hd_start_lines + 1) |
			VD_V_WIDTH(hd_end_lines/2 - hd_start_lines/2 + 1);

	priv->viu.vd1_afbc_vd_cfmt_w =
			AFBC_VD_H_WIDTH(afbc_right - afbc_left) |
			AFBC_VD_V_WIDTH(afbc_right / 2 - afbc_left / 2);

	priv->viu.vd1_afbc_vd_cfmt_h =
			AFBC_VD_HEIGHT((afbc_bottom - afbc_top) / 2);

	priv->viu.vd1_afbc_mif_hor_scope = AFBC_MIF_BLK_BGN_H(afbc_left / 32) |
				AFBC_MIF_BLK_END_H((afbc_right / 32) - 1);

	priv->viu.vd1_afbc_mif_ver_scope = AFBC_MIF_BLK_BGN_V(afbc_top / 4) |
				AFBC_MIF_BLK_END_H((afbc_bottom / 4) - 1);

	priv->viu.vd1_afbc_size_out =
			AFBC_HSIZE_OUT(afbc_right - afbc_left) |
			AFBC_VSIZE_OUT(afbc_bottom - afbc_top);

	priv->viu.vd1_afbc_pixel_hor_scope =
			AFBC_DEC_PIXEL_BGN_H(hd_start_lines - afbc_left) |
			AFBC_DEC_PIXEL_END_H(hd_end_lines - afbc_left);

	priv->viu.vd1_afbc_pixel_ver_scope =
			AFBC_DEC_PIXEL_BGN_V(vd_start_lines - afbc_top) |
			AFBC_DEC_PIXEL_END_V(vd_end_lines - afbc_top);

	priv->viu.vd1_afbc_size_in =
				AFBC_HSIZE_IN(afbc_right - afbc_left) |
				AFBC_VSIZE_IN(afbc_bottom_src - afbc_top_src);

	priv->viu.vd1_if0_luma_y0 = VD_Y_START(vd_start_lines) |
				    VD_Y_END(vd_end_lines);

	priv->viu.vd1_if0_chroma_y0 = VD_Y_START(vd_start_lines >> 1) |
				      VD_Y_END(vd_end_lines >> 1);

	priv->viu.vpp_pic_in_height = h_in;

	priv->viu.vpp_postblend_vd1_h_start_end = VD_H_START(hsc_startp) |
						  VD_H_END(hsc_endp);
	priv->viu.vpp_blend_vd2_h_start_end = VD_H_START(hd_start_lines) |
					      VD_H_END(hd_end_lines);
	priv->viu.vpp_hsc_region12_startp = VD_REGION13_END(0) |
					    VD_REGION24_START(hsc_startp);
	priv->viu.vpp_hsc_region34_startp =
				VD_REGION13_END(hsc_startp) |
				VD_REGION24_START(hsc_endp - hsc_startp);
	priv->viu.vpp_hsc_region4_endp = hsc_endp - hsc_startp;
	priv->viu.vpp_hsc_start_phase_step = ratio_x << 6;
	priv->viu.vpp_hsc_region1_phase_slope = 0;
	priv->viu.vpp_hsc_region3_phase_slope = 0;
	priv->viu.vpp_hsc_phase_ctrl = (1 << 21) | (4 << 16);

	priv->viu.vpp_line_in_length = hd_end_lines - hd_start_lines + 1;
	priv->viu.vpp_preblend_h_size = hd_end_lines - hd_start_lines + 1;

	priv->viu.vpp_postblend_vd1_v_start_end = VD_V_START(vsc_startp) |
						  VD_V_END(vsc_endp);
	priv->viu.vpp_blend_vd2_v_start_end =
				VD2_V_START((vd_end_lines + 1) >> 1) |
				VD2_V_END(vd_end_lines);

	priv->viu.vpp_vsc_region12_startp = 0;
	priv->viu.vpp_vsc_region34_startp =
				VD_REGION13_END(vsc_endp - vsc_startp) |
				VD_REGION24_START(vsc_endp - vsc_startp);
	priv->viu.vpp_vsc_region4_endp = vsc_endp - vsc_startp;
	priv->viu.vpp_vsc_start_phase_step = ratio_y << 6;
}

/*
 * HDR-002 Phase 2/3 bring-up: VD1 HDR2 in matrix-only mode (LUTs bypassed).
 *   0 = HDR2 off (upstream default)
 *   1 = identity MATRIXI/MATRIXO -> visually TRANSPARENT (Phase 2 de-risk; md5 a
 *       captured frame with param 0 vs 1, must match)
 *   2 = Cb/Cr-swap MATRIXO -> a deterministic, easily-verified colour swap
 *       (Phase 3: validates the matrix coefficient packing + enable path)
 *   3 = real BT.2020-YCbCr->RGB (MATRIXI) + RGB->BT.709-YCbCr (MATRIXO) CSC
 *       coefficients from the BSP (Phase 3: the matrices the full HDR path uses)
 *   5 = HDR10 (PQ, BT.2020) -> SDR BT.709: the matrices of 3 with the gamut matrix
 *       and the EOTF, OOTF and OETF tables. G12B and SM1.
 */
static int hdr2_bypass;
module_param(hdr2_bypass, int, 0644);
MODULE_PARM_DESC(hdr2_bypass,
		 "VD1 HDR2 matrix-only mode: 0=off 1=identity 2=CbCr-swap 3=BT.2020->709 CSC 5=HDR10->SDR");

/* 3x3 matrices, row-major, 1.0 = 1024 (13-bit signed); from BSP amvecm set_hdr2_v0.c */
static const int hdr2_mtx_identity[9]    = {1024, 0, 0,  0, 1024, 0,  0, 0, 1024};
static const int hdr2_mtxo_cbcr_swap[9]  = {1024, 0, 0,  0, 0, 1024,  0, 1024, 0};
static const int hdr2_mtxi_yuv2020_rgb[9] = {1196, 0, 1724,  1196, -193, -668,  1196, 2200, 0};
static const int hdr2_mtxo_rgb_yuv709[9]  = {186, 627, 63,  -103, -345, 448,  448, -407, -41};
/* MATRIXO that halves channel 0 (Y, since MATRIXI=identity feeds YUV as "RGB"):
 * a predictable transform -- output luma -> 0.5*input luma, chroma unchanged --
 * for an unambiguous matrix-packing check (captured mean luma must halve). */
static const int hdr2_mtxo_luma_half[9] = {512, 0, 0,  0, 1024, 0,  0, 0, 1024};
static const int hdr2_off_zero[3]  = {0, 0, 0};
static const int hdr2_ipre_2020[3] = {-64, -512, -512}; /* MATRIXI pre-offset (limited-range in) */
static const int hdr2_opost_709[3] = {64, 512, 512};    /* MATRIXO post-offset (limited-range out) */

/* Program one HDR2 3x3 matrix: coef0_reg..+4, pre/post offset regs, enable reg. */
void meson_hdr2_set_matrix(struct meson_drm *priv, unsigned int coef0_reg,
			   unsigned int preoff_reg, unsigned int postoff_reg,
			   unsigned int en_reg, const int c[9],
			   const int preoff[3], const int postoff[3])
{
	writel_relaxed(((c[0] & 0x1fff) << 16) | (c[1] & 0x1fff), priv->io_base + _REG(coef0_reg));
	writel_relaxed(((c[2] & 0x1fff) << 16) | (c[3] & 0x1fff), priv->io_base + _REG(coef0_reg + 1));
	writel_relaxed(((c[4] & 0x1fff) << 16) | (c[5] & 0x1fff), priv->io_base + _REG(coef0_reg + 2));
	writel_relaxed(((c[6] & 0x1fff) << 16) | (c[7] & 0x1fff), priv->io_base + _REG(coef0_reg + 3));
	writel_relaxed(c[8] & 0x1fff, priv->io_base + _REG(coef0_reg + 4));
	writel_relaxed(((preoff[0] & 0xfff) << 16) | (preoff[1] & 0xfff), priv->io_base + _REG(preoff_reg));
	writel_relaxed(preoff[2] & 0xfff, priv->io_base + _REG(preoff_reg + 1));
	writel_relaxed(((postoff[0] & 0xfff) << 16) | (postoff[1] & 0xfff), priv->io_base + _REG(postoff_reg));
	writel_relaxed(postoff[2] & 0xfff, priv->io_base + _REG(postoff_reg + 1));
	writel_relaxed(1, priv->io_base + _REG(en_reg));
}

/*
 * HDR10 (PQ, BT.2020) -> SDR BT.709, from the BSP amvecm set_hdr2_v0.c HDR_SDR
 * mode for parts before TM2: eo_y_lut_hdr_def (14-bit mantissa, exponent above),
 * oe_y_lut_sdr (gamma 2.2, 12 bit) and oo_y_lut_hdr_sdr (gain over the linear
 * maximum).
 */
static const u32 hdr2_eotf_pq[HDR2_EOTF_LUT_SIZE] = {
	1032192, 1032192, 1032192, 1032192, 16384, 16384, 16384, 16384,
	32768, 32768, 32768, 32768, 40960, 40960, 40960, 49152, 49152,
	73728, 86016, 94208, 100352, 104448, 108544, 112640, 117760, 123904,
	128000, 133632, 137728, 141824, 146944, 150272, 153344, 157440,
	161536, 165248, 167808, 170880, 174208, 177792, 181056, 183360,
	185792, 188480, 191552, 194880, 197536, 199520, 201696, 204128,
	206688, 209568, 212640, 214480, 216336, 218320, 220464, 222832,
	225360, 228112, 230248, 231864, 233608, 235496, 237544, 239752,
	242136, 244712, 246628, 248132, 249748, 251492, 253364, 255388,
	257564, 259908, 262290, 263646, 265106, 266678, 268366, 270182,
	272134, 274230, 276486, 278717, 280017, 281415, 282915, 284525,
	286255, 288113, 290107, 292247, 294545, 295961, 297284, 298705,
	300229, 301866, 303622, 305507, 307530, 309701, 311664, 312915,
	314257, 315698, 317246, 318907, 320690, 322605, 324662, 326871,
	328461, 329735, 331104, 332575, 334155, 335853, 337679, 339642,
	341752, 344021, 345263, 346576, 347989, 349509, 351145, 352907,
	354805, 356848, 359050, 360935, 362214, 363593, 365080, 366684,
	368414, 370283, 372300, 374478, 376832,
};

static const u16 hdr2_oetf_sdr[HDR2_OETF_LUT_SIZE] = {
	0, 0, 0, 1, 1, 2, 2, 4, 5, 6, 6, 7, 7, 8, 9, 9, 10, 11, 12, 13,
	14, 15, 16, 18, 19, 21, 23, 24, 26, 29, 31, 34, 36, 40, 43, 46,
	49, 55, 59, 64, 68, 75, 81, 87, 93, 98, 103, 107, 112, 116, 120,
	124, 128, 135, 141, 147, 153, 159, 165, 170, 175, 185, 194, 202,
	210, 218, 226, 233, 240, 253, 266, 277, 289, 299, 309, 319, 329,
	347, 364, 380, 396, 410, 424, 438, 451, 476, 499, 521, 542, 562,
	582, 600, 618, 652, 684, 714, 743, 771, 797, 823, 847, 894, 938,
	979, 1019, 1056, 1093, 1127, 1161, 1225, 1285, 1342, 1396, 1448,
	1497, 1545, 1591, 1679, 1761, 1839, 1913, 1984, 2052, 2118, 2181,
	2301, 2414, 2520, 2622, 2719, 2812, 2902, 2989, 3072, 3153, 3231,
	3308, 3382, 3454, 3525, 3593, 3661, 3727, 3791, 3854, 3916, 3977,
	4037, 4095,
};

/*
 * The curves the vendor has no table for, computed on the tables' sample points:
 * EOTF, code i / 1024 up to 16 / 1024, then every 8 / 1024, 2^23 = the top of the
 * curve as (exponent << 14 | mantissa); inverse curves, see hdr2_axis().
 */
static const u32 hdr2_eotf_gamma22[HDR2_EOTF_LUT_SIZE] = {
	1032192, 16383, 51588, 72113, 87154, 99580, 108295, 116816,
	123137, 130483, 134974, 139707, 144985, 149137, 152336, 155822,
	159598, 181241, 196607, 206992, 216596, 224667, 231812, 237379,
	243740, 248337, 252337, 256758, 261607, 264517, 267378, 270463,
	273773, 277311, 279804, 281805, 283924, 286162, 288519, 290997,
	293598, 295616, 297040, 298525, 300074, 301686, 303361, 305100,
	306904, 308773, 310707, 312001, 313033, 314099, 315198, 316331,
	317497, 318697, 319931, 321199, 322501, 323838, 325209, 326615,
	327868, 328606, 329361, 330134, 330925, 331734, 332560, 333405,
	334267, 335147, 336046, 336962, 337897, 338850, 339822, 340811,
	341820, 342846, 343892, 344510, 345051, 345601, 346162, 346731,
	347310, 347898, 348496, 349103, 349720, 350347, 350983, 351628,
	352284, 352949, 353623, 354308, 355002, 355705, 356419, 357142,
	357876, 358619, 359372, 360134, 360677, 361069, 361465, 361866,
	362272, 362684, 363100, 363521, 363948, 364379, 364816, 365257,
	365704, 366155, 366612, 367074, 367541, 368013, 368490, 368973,
	369460, 369953, 370451, 370954, 371462, 371976, 372494, 373018,
	373547, 374081, 374621, 375166, 375716, 376271, 376832,
};

static const u32 hdr2_eotf_srgb[HDR2_EOTF_LUT_SIZE] = {
	1032192, 151361, 167745, 177890, 184129, 189202, 194274, 197977,
	200513, 203050, 205586, 208122, 210658, 213093, 214361, 215629,
	216897, 227042, 233281, 238354, 243699, 247708, 251000, 254613,
	258555, 262489, 264802, 267291, 269960, 272813, 275853, 278806,
	280518, 282328, 284239, 286251, 288366, 290586, 292912, 295128,
	296399, 297725, 299106, 300544, 302038, 303591, 305201, 306871,
	308599, 310388, 311766, 312721, 313708, 314725, 315773, 316854,
	317966, 319110, 320287, 321497, 322739, 324015, 325324, 326667,
	327862, 328568, 329290, 330031, 330788, 331564, 332356, 333167,
	333996, 334843, 335707, 336590, 337492, 338412, 339350, 340307,
	341283, 342278, 343292, 344194, 344720, 345256, 345801, 346356,
	346921, 347496, 348081, 348676, 349280, 349895, 350519, 351154,
	351799, 352455, 353120, 353796, 354482, 355179, 355886, 356603,
	357331, 358070, 358819, 359579, 360350, 360789, 361185, 361587,
	361994, 362406, 362824, 363248, 363677, 364111, 364551, 364997,
	365448, 365905, 366367, 366835, 367309, 367789, 368274, 368765,
	369262, 369764, 370273, 370787, 371307, 371833, 372364, 372902,
	373445, 373995, 374550, 375111, 375679, 376252, 376832,
};

static const u16 hdr2_oetf_srgb[HDR2_OETF_LUT_SIZE] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 3,
	3, 4, 5, 6, 6, 8, 10, 11, 13, 15, 16, 18,
	19, 21, 23, 24, 26, 29, 32, 36, 39, 42, 45, 48,
	52, 58, 65, 71, 78, 84, 90, 97, 103, 116, 129, 142,
	155, 168, 180, 192, 203, 225, 245, 264, 282, 299, 316, 332,
	347, 376, 403, 428, 452, 475, 497, 518, 538, 577, 613, 647,
	679, 710, 739, 767, 794, 845, 894, 939, 982, 1023, 1062, 1099,
	1136, 1204, 1268, 1329, 1386, 1441, 1493, 1543, 1591, 1683, 1768, 1849,
	1926, 1998, 2068, 2135, 2199, 2321, 2436, 2543, 2646, 2743, 2836, 2925,
	3011, 3094, 3174, 3252, 3327, 3400, 3471, 3540, 3607, 3673, 3737, 3800,
	3861, 3921, 3980, 4038, 4095,
};

/* MATRIXI per enum drm_colorop_fixed_matrix_type, 1.0 = 1024, full-range 10-bit RGB out */
static const int hdr2_mtxi_fm[DRM_COLOROP_FM_COUNT][9] = {
	[DRM_COLOROP_FM_YCBCR601_FULL_RGB] = { 1024, 0, 1436, 1024, -352, -731, 1024, 1815, 0 },
	[DRM_COLOROP_FM_YCBCR601_LIMITED_RGB] = { 1196, 0, 1639, 1196, -402, -835, 1196, 2072, 0 },
	[DRM_COLOROP_FM_YCBCR709_FULL_RGB] = { 1024, 0, 1613, 1024, -192, -479, 1024, 1900, 0 },
	[DRM_COLOROP_FM_YCBCR709_LIMITED_RGB] = { 1196, 0, 1841, 1196, -219, -547, 1196, 2169, 0 },
	[DRM_COLOROP_FM_YCBCR2020_NC_FULL_RGB] = { 1024, 0, 1510, 1024, -169, -585, 1024, 1927, 0 },
	[DRM_COLOROP_FM_YCBCR2020_NC_LIMITED_RGB] = { 1196, 0, 1724, 1196, -193, -668, 1196, 2200, 0 },
};

static const int hdr2_ipre_full[3] = { 0, -512, -512 };

static bool meson_fm_is_full(unsigned int fm)
{
	return fm == DRM_COLOROP_FM_YCBCR601_FULL_RGB ||
	       fm == DRM_COLOROP_FM_YCBCR709_FULL_RGB ||
	       fm == DRM_COLOROP_FM_YCBCR2020_NC_FULL_RGB;
}

/* The input matrix and its pre-offset that turn YCbCr into full range RGB */
void meson_hdr2_get_yuv_to_rgb(enum drm_color_encoding encoding,
			       enum drm_color_range range,
			       const int **coef, const int **preoff)
{
	bool full = range == DRM_COLOR_YCBCR_FULL_RANGE;
	unsigned int fm;

	if (encoding == DRM_COLOR_YCBCR_BT601)
		fm = full ? DRM_COLOROP_FM_YCBCR601_FULL_RGB :
			    DRM_COLOROP_FM_YCBCR601_LIMITED_RGB;
	else
		fm = full ? DRM_COLOROP_FM_YCBCR709_FULL_RGB :
			    DRM_COLOROP_FM_YCBCR709_LIMITED_RGB;

	*coef = hdr2_mtxi_fm[fm];
	*preoff = full ? hdr2_ipre_full : hdr2_ipre_2020;
}

/* The same choice as COLOR_ENCODING * 2 + COLOR_RANGE, for the VD1 matrix */
static unsigned int meson_fm_to_csc(unsigned int fm)
{
	unsigned int enc = DRM_COLOR_YCBCR_BT2020;

	if (fm == DRM_COLOROP_FM_YCBCR601_FULL_RGB ||
	    fm == DRM_COLOROP_FM_YCBCR601_LIMITED_RGB)
		enc = DRM_COLOR_YCBCR_BT601;
	else if (fm == DRM_COLOROP_FM_YCBCR709_FULL_RGB ||
		 fm == DRM_COLOROP_FM_YCBCR709_LIMITED_RGB)
		enc = DRM_COLOR_YCBCR_BT709;

	return enc * 2 + (meson_fm_is_full(fm) ? DRM_COLOR_YCBCR_FULL_RANGE :
						 DRM_COLOR_YCBCR_LIMITED_RANGE);
}

/*
 * Sample point i of the OETF and OOTF tables, 2^24 = 1.0: four linear steps, 4 per
 * octave from 2^-22, 8 per octave from 2^-12, 16 from 1/2 (from the vendor's identity
 * table and its gamma table).
 */
static u32 hdr2_axis(unsigned int i)
{
	if (i < 4)
		return i;
	if (i < 44)
		return (4 + (i - 4) % 4) << ((i - 4) / 4);
	if (i < 132)
		return (8 + (i - 44) % 8) << (9 + (i - 44) / 8);
	return (16 + (i - 132)) << 19;
}

/* A 149-entry curve at x, 2^24 = 1.0 */
static u16 hdr2_curve_at(const u16 *curve, u32 x)
{
	unsigned int i = 1;
	u32 a, b;

	if (x >= BIT(24))
		return curve[HDR2_OETF_LUT_SIZE - 1];
	while (hdr2_axis(i) <= x)
		i++;
	a = hdr2_axis(i - 1);
	b = hdr2_axis(i);

	return curve[i - 1] + (u32)div_u64((u64)(curve[i] - curve[i - 1]) * (x - a) +
					   (b - a) / 2, b - a);
}

/*
 * VD1's colour pipeline (G12B and SM1), in this order:
 *
 *   Fixed Matrix	YCbCr to RGB; required, the video is YCbCr
 *   1D Curve		the source's EOTF (PQ 125, gamma 2.2, sRGB)
 *   3x4 Matrix		gamut; no offsets
 *   Multiplier
 *   1D LUT		a tone curve over [0, 1], the same for R, G and B
 *   1D Curve		the inverse curve the display side takes (gamma 2.2, sRGB)
 *
 * With every operation but the first bypassed the VD1 matrix converts, as it does
 * for COLOR_ENCODING and COLOR_RANGE. Otherwise the HDR2 block runs, and then both
 * curves are required: its gamut matrix and tone gain work on linear light.
 */
enum {
	VD1_OP_FM, VD1_OP_EOTF, VD1_OP_CTM, VD1_OP_MULT, VD1_OP_LUT, VD1_OP_INV, VD1_OP_COUNT
};

#define VD1_PIPE_LUT_SIZE	1024
#define VD1_GAMUT_MAX		4095	/* larger was never put to the hardware */
#define VD1_GAIN_MAX		4095	/* the largest gain in the vendor's tables of this scale */

/* S31.32 sign-magnitude as a gamut coefficient, 256 = 1.0, times 2^shift */
static int meson_vd1_coef(u64 v, unsigned int shift, int *coef)
{
	u64 m = v & ~BIT_ULL(63);

	if (m >= 17ULL << 32)
		return -ERANGE;
	m = DIV_ROUND_CLOSEST_ULL(m << shift, BIT_ULL(24));
	if (m > VD1_GAMUT_MAX)
		return -ERANGE;
	*coef = v & BIT_ULL(63) ? -(int)m : (int)m;

	return 0;
}

/* The client's tone curve at x, 2^24 = 1.0, result likewise */
static u32 meson_vd1_lut_at(const struct drm_color_lut32 *lut, u32 x)
{
	u64 pos = (u64)x * (VD1_PIPE_LUT_SIZE - 1);
	u32 i = pos >> 24, frac = pos & GENMASK(23, 0);
	s64 y;

	if (i >= VD1_PIPE_LUT_SIZE - 1)
		y = lut[VD1_PIPE_LUT_SIZE - 1].red;
	else
		y = lut[i].red + ((((s64)lut[i + 1].red - lut[i].red) * frac) >> 24);

	return DIV_ROUND_CLOSEST_ULL((u64)y << 24, U32_MAX);
}

static int meson_vd1_pipe_fill(struct meson_vd1_pipe *pipe,
			       struct drm_colorop_state **op, bool is_rgb)
{
	const struct drm_color_lut32 *lut = NULL;
	const u16 *inv = hdr2_oetf_sdr;
	u64 gain = 64;
	unsigned int i, shift = 0;
	int ret;

	memset(pipe, 0, sizeof(*pipe));
	if (!is_rgb) {
		if (op[VD1_OP_FM]->bypass)
			return -EINVAL;
		pipe->fm = op[VD1_OP_FM]->fixed_matrix_type;
	}
	pipe->on = 1;

	for (i = VD1_OP_EOTF; i < VD1_OP_COUNT; i++)
		if (!op[i]->bypass)
			pipe->hdr2 = 1;
	if (!pipe->hdr2)
		return 0;
	if (op[VD1_OP_EOTF]->bypass || op[VD1_OP_INV]->bypass)
		return -EINVAL;

	switch (op[VD1_OP_EOTF]->curve_1d_type) {
	case DRM_COLOROP_1D_CURVE_PQ_125_EOTF:
		pipe->eotf = hdr2_eotf_pq;
		gain *= 125;
		break;
	case DRM_COLOROP_1D_CURVE_GAMMA22:
		pipe->eotf = hdr2_eotf_gamma22;
		break;
	case DRM_COLOROP_1D_CURVE_SRGB_EOTF:
		pipe->eotf = hdr2_eotf_srgb;
		break;
	default:
		return -EINVAL;
	}

	if (!op[VD1_OP_MULT]->bypass) {
		u64 m = op[VD1_OP_MULT]->multiplier;

		/* negative (the sign bit) or too large for the gain below */
		if (m >= 1024ULL << 32)
			return -EINVAL;
		gain = DIV_ROUND_CLOSEST_ULL(gain * (m >> 16), BIT_ULL(16));
	}
	/* what the gain table cannot hold goes into the gamut matrix before it */
	while (gain > VD1_GAIN_MAX) {
		gain = DIV_ROUND_CLOSEST_ULL(gain, 2);
		shift++;
	}
	pipe->gain = gain;

	if (op[VD1_OP_CTM]->bypass || !op[VD1_OP_CTM]->data) {
		for (i = 0; i < 3; i++)
			pipe->gamut[i * 4] = 256 << shift;
		if (256 << shift > VD1_GAMUT_MAX)
			return -EINVAL;
	} else {
		const struct drm_color_ctm_3x4 *ctm = op[VD1_OP_CTM]->data->data;

		for (i = 0; i < 12; i++) {
			if (i % 4 == 3) {
				if (ctm->matrix[i] & ~BIT_ULL(63))
					return -EINVAL;
				continue;
			}
			ret = meson_vd1_coef(ctm->matrix[i], shift, &pipe->gamut[i / 4 * 3 + i % 4]);
			if (ret)
				return -EINVAL;
		}
	}

	if (op[VD1_OP_INV]->curve_1d_type == DRM_COLOROP_1D_CURVE_SRGB_INV_EOTF)
		inv = hdr2_oetf_srgb;
	if (!op[VD1_OP_LUT]->bypass && op[VD1_OP_LUT]->data) {
		lut = op[VD1_OP_LUT]->data->data;
		/* the hardware has one table for the three channels */
		for (i = 0; i < VD1_PIPE_LUT_SIZE; i++)
			if (lut[i].red != lut[i].green || lut[i].red != lut[i].blue)
				return -EINVAL;
	}
	for (i = 0; i < HDR2_OETF_LUT_SIZE; i++)
		pipe->oetf[i] = lut ? hdr2_curve_at(inv, meson_vd1_lut_at(lut, hdr2_axis(i))) : inv[i];

	return 0;
}

static int meson_hdr2_pipe_check_common(struct drm_plane *plane,
					struct drm_atomic_commit *state,
					struct meson_vd1_pipe *pipe,
					bool is_rgb)
{
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_colorop_state *op[VD1_OP_COUNT] = {};
	struct drm_colorop *colorop;
	unsigned int i = is_rgb ? VD1_OP_EOTF : VD1_OP_FM;

	/*
	 * The pipeline outlives the client that set it. A client without the
	 * capability does not know of it, so its first new picture ends it.
	 */
	if (new->color_pipeline && !state->plane_color_pipeline && !state->duplicated &&
	    new->fb != old->fb)
		drm_atomic_set_colorop_for_plane(new, NULL);

	if (!new->color_pipeline) {
		memset(pipe, 0, sizeof(*pipe));
		return 0;
	}
	if (!new->fb || (is_rgb ? new->fb->format->is_yuv : !new->fb->format->is_yuv))
		return -EINVAL;

	for (colorop = new->color_pipeline; colorop && i < VD1_OP_COUNT; colorop = colorop->next) {
		op[i] = drm_atomic_get_colorop_state(state, colorop);
		if (IS_ERR(op[i]))
			return PTR_ERR(op[i]);
		i++;
	}
	if (WARN_ON(i != VD1_OP_COUNT))
		return -EINVAL;

	return meson_vd1_pipe_fill(pipe, op, is_rgb);
}

int meson_hdr2_pipe_check(struct drm_plane *plane,
			  struct drm_atomic_commit *state,
			  struct meson_vd1_pipe *pipe)
{
	return meson_hdr2_pipe_check_common(plane, state, pipe, false);
}

int meson_hdr2_pipe_check_rgb(struct drm_plane *plane,
			      struct drm_atomic_commit *state,
			      struct meson_vd1_pipe *pipe)
{
	return meson_hdr2_pipe_check_common(plane, state, pipe, true);
}

static int meson_vd1_pipe_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct meson_overlay_state *mos = to_meson_overlay_state(new);

	return meson_hdr2_pipe_check(plane, state, &mos->pipe);
}

static const struct drm_colorop_funcs meson_vd1_colorop_funcs = {
	.destroy = drm_colorop_destroy,
};

static int meson_hdr2_pipe_create_common(struct drm_plane *plane,
					 const char *name, bool is_rgb)
{
	struct drm_device *dev = plane->dev;
	struct drm_prop_enum_list list = { .name = name };
	struct drm_colorop *op[VD1_OP_COUNT] = {};
	int start = is_rgb ? VD1_OP_EOTF : VD1_OP_FM;
	int i, ret;

	for (i = start; i < VD1_OP_COUNT; i++) {
		op[i] = kzalloc_obj(*op[i]);
		if (!op[i]) {
			ret = -ENOMEM;
			goto err;
		}
		switch (i) {
		case VD1_OP_FM:
			ret = drm_plane_colorop_fixed_matrix_init(dev, op[i], plane, &meson_vd1_colorop_funcs,
								  BIT(DRM_COLOROP_FM_COUNT) - 1,
								  DRM_COLOROP_FLAG_ALLOW_BYPASS);
			break;
		case VD1_OP_EOTF:
			ret = drm_plane_colorop_curve_1d_init(dev, op[i], plane, &meson_vd1_colorop_funcs,
							      BIT(DRM_COLOROP_1D_CURVE_PQ_125_EOTF) |
							      BIT(DRM_COLOROP_1D_CURVE_GAMMA22) |
							      BIT(DRM_COLOROP_1D_CURVE_SRGB_EOTF),
							      DRM_COLOROP_FLAG_ALLOW_BYPASS);
			break;
		case VD1_OP_CTM:
			ret = drm_plane_colorop_ctm_3x4_init(dev, op[i], plane, &meson_vd1_colorop_funcs,
							     DRM_COLOROP_FLAG_ALLOW_BYPASS);
			break;
		case VD1_OP_MULT:
			ret = drm_plane_colorop_mult_init(dev, op[i], plane, &meson_vd1_colorop_funcs,
							  DRM_COLOROP_FLAG_ALLOW_BYPASS);
			break;
		case VD1_OP_LUT:
			ret = drm_plane_colorop_curve_1d_lut_init(dev, op[i], plane, &meson_vd1_colorop_funcs,
								  VD1_PIPE_LUT_SIZE,
								  DRM_COLOROP_LUT1D_INTERPOLATION_LINEAR,
								  DRM_COLOROP_FLAG_ALLOW_BYPASS);
			break;
		default:
			ret = drm_plane_colorop_curve_1d_init(dev, op[i], plane, &meson_vd1_colorop_funcs,
							      BIT(DRM_COLOROP_1D_CURVE_GAMMA22_INV) |
							      BIT(DRM_COLOROP_1D_CURVE_SRGB_INV_EOTF),
							      DRM_COLOROP_FLAG_ALLOW_BYPASS);
			break;
		}
		if (ret) {
			/* may be on the device's list already, which then frees it */
			op[i] = NULL;
			goto err;
		}
		if (i > start)
			drm_colorop_set_next_property(op[i - 1], op[i]);
	}
	list.type = op[start]->base.id;
	ret = drm_plane_create_color_pipeline_property(plane, &list, 1);
	if (!ret)
		return 0;
err:
	for (i = start; i < VD1_OP_COUNT; i++)
		if (op[i])
			drm_colorop_destroy(op[i]);

	return ret;
}

int meson_hdr2_pipe_create(struct drm_plane *plane, const char *name)
{
	return meson_hdr2_pipe_create_common(plane, name, false);
}

int meson_hdr2_pipe_create_rgb(struct drm_plane *plane, const char *name)
{
	return meson_hdr2_pipe_create_common(plane, name, true);
}

/* entries 0..98 are 1600 (25 * 64: 1.0 is the last entry's 64) */
static const u16 hdr2_ootf_tail[HDR2_OOTF_LUT_SIZE - 99] = {
	1532, 1440, 1287, 1165, 1065, 982, 911, 850, 798, 752, 675, 613,
	563, 520, 484, 454, 427, 403, 364, 332, 306, 283, 265, 248, 234,
	221, 199, 182, 167, 154, 144, 134, 126, 119, 113, 107, 102, 97,
	93, 89, 86, 82, 79, 77, 74, 72, 69, 67, 65, 64,
};

/*
 * BT.2020 -> BT.709 in integer mode, 256 = 1.0 (vendor table ncl_2020_709_8bit).
 * The vendor gives G12A/G12B a 2048 = 1.0 table, which is 8 times too bright on
 * G12B: its integer mode takes 256 too.
 */
static const int hdr2_gamut_2020_709[9] = {425, -150, -18, -31, 290, -2, -4, -25, 286};

static void meson_hdr2_w(struct meson_drm *priv, unsigned int reg, u32 val)
{
	writel_relaxed(val, priv->io_base + _REG(reg));
}

static u32 hdr2_ootf(unsigned int i)
{
	return i < 99 ? 1600 : hdr2_ootf_tail[i - 99];
}

/* pipe: the colour pipeline's tables, or NULL for the vendor's HDR10 to SDR ones */
static void meson_hdr2_load_luts_at(struct meson_drm *priv, unsigned int delta,
				    const struct meson_vd1_pipe *pipe)
{
	const u32 *eotf = pipe ? pipe->eotf : hdr2_eotf_pq;
	const u16 *oetf = pipe ? pipe->oetf : hdr2_oetf_sdr;
	unsigned int i;

	meson_hdr2_w(priv, VD1_HDR2_EOTF_LUT_ADDR_PORT + delta, 0);
	for (i = 0; i < HDR2_EOTF_LUT_SIZE; i++)
		meson_hdr2_w(priv, VD1_HDR2_EOTF_LUT_DATA_PORT + delta, eotf[i]);

	/* the two 149-entry tables: two entries per word, then the last alone */
	meson_hdr2_w(priv, VD1_HDR2_OGAIN_LUT_ADDR_PORT + delta, 0);
	for (i = 0; i < HDR2_OOTF_LUT_SIZE / 2; i++)
		meson_hdr2_w(priv, VD1_HDR2_OGAIN_LUT_DATA_PORT + delta,
			     pipe ? pipe->gain << 16 | pipe->gain :
				    hdr2_ootf(i * 2 + 1) << 16 | hdr2_ootf(i * 2));
	meson_hdr2_w(priv, VD1_HDR2_OGAIN_LUT_DATA_PORT + delta,
		     pipe ? pipe->gain : hdr2_ootf(HDR2_OOTF_LUT_SIZE - 1));

	meson_hdr2_w(priv, VD1_HDR2_OETF_LUT_ADDR_PORT + delta, 0);
	for (i = 0; i < HDR2_OETF_LUT_SIZE / 2; i++)
		meson_hdr2_w(priv, VD1_HDR2_OETF_LUT_DATA_PORT + delta,
			     (u32)oetf[i * 2 + 1] << 16 | oetf[i * 2]);
	meson_hdr2_w(priv, VD1_HDR2_OETF_LUT_DATA_PORT + delta,
		     oetf[HDR2_OETF_LUT_SIZE - 1]);
}

/* The gamut matrix and the adaptive scaler around the OOTF, HDR_SDR on parts before TM2 */
static void meson_hdr2_set_gamut_at(struct meson_drm *priv, unsigned int delta,
				    const int c[9])
{
	meson_hdr2_w(priv, VD1_HDR2_GMUT_CTRL + delta, 0);	/* integer mode */
	meson_hdr2_w(priv, VD1_HDR2_GMUT_COEF0 + delta, (c[1] & 0xffff) << 16 | (c[0] & 0xffff));
	meson_hdr2_w(priv, VD1_HDR2_GMUT_COEF1 + delta, (c[3] & 0xffff) << 16 | (c[2] & 0xffff));
	meson_hdr2_w(priv, VD1_HDR2_GMUT_COEF2 + delta, (c[5] & 0xffff) << 16 | (c[4] & 0xffff));
	meson_hdr2_w(priv, VD1_HDR2_GMUT_COEF3 + delta, (c[7] & 0xffff) << 16 | (c[6] & 0xffff));
	meson_hdr2_w(priv, VD1_HDR2_GMUT_COEF4 + delta, c[8] & 0xffff);

	meson_hdr2_w(priv, VD1_HDR2_CGAIN_COEF0 + delta, 627 << 18 | 186 << 2);
	meson_hdr2_w(priv, VD1_HDR2_CGAIN_COEF1 + delta, 0x1000 << 16 | 63 << 2);
	meson_hdr2_w(priv, VD1_HDR2_ADPS_CTRL + delta, 1);	/* the gain follows the largest of R, G, B */
	/* x shift 9 and gain shift 5: the EOTF output is half scale and the OOTF's 1.0 is 64 */
	meson_hdr2_w(priv, VD1_HDR2_ADPS_ALPHA1 + delta, 9 << 24 | 5 << 20 | 10 << 16 | 1024);
	meson_hdr2_w(priv, VD1_HDR2_ADPS_ALPHA0 + delta, 1024 << 16 | 1024);
	meson_hdr2_w(priv, VD1_HDR2_ADPS_BETA0 + delta, 0);
	meson_hdr2_w(priv, VD1_HDR2_ADPS_BETA1 + delta, 0);
	meson_hdr2_w(priv, VD1_HDR2_ADPS_BETA2 + delta, 0);
	meson_hdr2_w(priv, VD1_HDR2_ADPS_COEF0 + delta, 1024 << 16 | 1024);
	meson_hdr2_w(priv, VD1_HDR2_ADPS_COEF1 + delta, 1024);
}

/*
 * #13 fix: frame-dependent HDR2 input size, stashed by
 * meson_overlay_atomic_update() (src_w/h are only known at plane-commit
 * time) and consumed by meson_overlay_pq_flush() at the next vsync -- see
 * that function's comment for the full deferral story.
 */
static u32 meson_overlay_pq_hdr2_in_w, meson_overlay_pq_hdr2_in_h;

/* VD1's colour pipeline, stashed and read under the DRM device's event_lock */
static struct meson_vd1_pipe meson_overlay_pipe;
/* the pipeline's tables differ from those in the hardware, or the parameter's do */
static bool meson_overlay_pipe_reload;

/* VD2's colour pipeline, stashed under event_lock and flushed alongside VD1 */
static struct meson_vd1_pipe meson_overlay2_pipe;
static bool meson_overlay2_pipe_reload;
static u32 meson_overlay2_hdr2_in_w, meson_overlay2_hdr2_in_h;

void meson_overlay2_hdr2_set_pipe(struct meson_drm *priv,
				  const struct meson_vd1_pipe *pipe,
				  u32 in_w, u32 in_h)
{
	unsigned long flags;

	spin_lock_irqsave(&priv->drm->event_lock, flags);
	if (!pipe) {
		memset(&meson_overlay2_pipe, 0, sizeof(meson_overlay2_pipe));
		meson_overlay2_hdr2_in_w = 0;
		meson_overlay2_hdr2_in_h = 0;
	} else {
		if (memcmp(&meson_overlay2_pipe, pipe, sizeof(*pipe))) {
			meson_overlay2_pipe = *pipe;
			meson_overlay2_pipe_reload = true;
		}
		meson_overlay2_hdr2_in_w = in_w;
		meson_overlay2_hdr2_in_h = in_h;
	}
	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static void meson_overlay2_hdr2_program(struct meson_drm *priv)
{
	const unsigned int delta = VD2_HDR2_CTRL - VD1_HDR2_CTRL;
	const struct meson_vd1_pipe *pipe = &meson_overlay2_pipe;
	const int *mtxi, *ipre;
	u32 ctrl = HDR2_CTRL_TOP_EN | HDR2_CTRL_IN_MTX_EN |
		   HDR2_CTRL_IN_MTX_VALID | HDR2_CTRL_OUT_MTX_VALID;

	if (!pipe->on) {
		/* Leave VPP_VD2_HDR_IN_SIZE alone: meson_g12a_crtc_vd2_scaler() owns it. */
		writel_relaxed(0, priv->io_base + _REG(VD2_HDR2_CTRL));
		writel_relaxed(0, priv->io_base + _REG(VD2_HDR2_CLK_GATE));
		return;
	}

	mtxi = hdr2_mtxi_fm[pipe->fm];
	ipre = meson_fm_is_full(pipe->fm) ? hdr2_ipre_full : hdr2_ipre_2020;

	writel_relaxed(HDR2_CLK_GATE_FORCE_ON, priv->io_base + _REG(VD2_HDR2_CLK_GATE));
	if (meson_overlay2_hdr2_in_w && meson_overlay2_hdr2_in_h)
		writel_relaxed((meson_overlay2_hdr2_in_h << 16) |
			       (meson_overlay2_hdr2_in_w & 0xffff),
			       priv->io_base + _REG(VPP_VD2_HDR_IN_SIZE));

	meson_hdr2_set_matrix(priv, VD2_HDR2_MATRIXI_COEF00_01,
			      VD2_HDR2_MATRIXI_PRE_OFFSET0_1, VD2_HDR2_MATRIXI_OFFSET0_1,
			      VD2_HDR2_MATRIXI_EN_CTRL, mtxi, ipre, hdr2_off_zero);
	meson_hdr2_set_matrix(priv, VD2_HDR2_MATRIXO_COEF00_01,
			      VD2_HDR2_MATRIXO_PRE_OFFSET0_1, VD2_HDR2_MATRIXO_OFFSET0_1,
			      VD2_HDR2_MATRIXO_EN_CTRL, hdr2_mtxo_rgb_yuv709,
			      hdr2_off_zero, hdr2_opost_709);

	if (pipe->hdr2) {
		if (meson_overlay2_pipe_reload ||
		    !(readl_relaxed(priv->io_base + _REG(VD2_HDR2_CTRL)) & HDR2_CTRL_EOTF_LUT_EN))
			meson_hdr2_load_luts_at(priv, delta, pipe);
		meson_overlay2_pipe_reload = false;
		meson_hdr2_set_gamut_at(priv, delta, pipe->gamut);
		ctrl |= HDR2_CTRL_EOTF_LUT_EN | HDR2_CTRL_OGAIN_LUT_EN |
			HDR2_CTRL_OETF_LUT_EN | HDR2_CTRL_GMUT_MODE(1);
	} else {
		ctrl |= HDR2_CTRL_ONLY_MAT;
	}

	writel_relaxed(ctrl, priv->io_base + _REG(VD2_HDR2_CTRL));
}

/* OSD1's RGB colour pipeline, stashed under event_lock and flushed at vsync */
static struct meson_vd1_pipe meson_osd1_pipe;
static bool meson_osd1_pipe_reload;

void meson_osd1_hdr2_set_pipe(struct meson_drm *priv,
			      const struct meson_vd1_pipe *pipe)
{
	unsigned long flags;

	spin_lock_irqsave(&priv->drm->event_lock, flags);
	if (!pipe) {
		memset(&meson_osd1_pipe, 0, sizeof(meson_osd1_pipe));
	} else if (memcmp(&meson_osd1_pipe, pipe, sizeof(*pipe))) {
		meson_osd1_pipe = *pipe;
		meson_osd1_pipe_reload = true;
	}
	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static void meson_osd1_hdr2_program(struct meson_drm *priv)
{
	const unsigned int delta = OSD1_HDR2_CTRL - VD1_HDR2_CTRL;
	const struct meson_vd1_pipe *pipe = &meson_osd1_pipe;
	u32 ctrl = HDR2_CTRL_TOP_EN | HDR2_CTRL_IN_MTX_EN |
		   HDR2_CTRL_IN_MTX_VALID | HDR2_CTRL_OUT_MTX_VALID |
		   HDR2_CTRL_EOTF_LUT_EN | HDR2_CTRL_OGAIN_LUT_EN |
		   HDR2_CTRL_OETF_LUT_EN | HDR2_CTRL_GMUT_MODE(1);

	if (!pipe->on || !pipe->hdr2) {
		if (readl_relaxed(priv->io_base + _REG(OSD1_HDR2_CTRL)) &
		    (HDR2_CTRL_TOP_EN | HDR2_CTRL_ONLY_MAT)) {
			writel_relaxed(0, priv->io_base + _REG(OSD1_HDR2_CTRL));
			writel_relaxed(0, priv->io_base + _REG(VD1_HDR2_CLK_GATE + delta));
		}
		return;
	}

	writel_relaxed(HDR2_CLK_GATE_FORCE_ON,
		       priv->io_base + _REG(VD1_HDR2_CLK_GATE + delta));

	/*
	 * OSD1 enters as RGB and VPP_WRAP_OSD1_MATRIX converts RGB->YUV709l
	 * downstream, so MATRIXI and MATRIXO both stay identity RGB->RGB.
	 */
	meson_hdr2_set_matrix(priv, VD1_HDR2_MATRIXI_COEF00_01 + delta,
			      VD1_HDR2_MATRIXI_PRE_OFFSET0_1 + delta,
			      VD1_HDR2_MATRIXI_OFFSET0_1 + delta,
			      VD1_HDR2_MATRIXI_EN_CTRL + delta,
			      hdr2_mtx_identity, hdr2_off_zero, hdr2_off_zero);
	meson_hdr2_set_matrix(priv, VD1_HDR2_MATRIXO_COEF00_01 + delta,
			      VD1_HDR2_MATRIXO_PRE_OFFSET0_1 + delta,
			      VD1_HDR2_MATRIXO_OFFSET0_1 + delta,
			      VD1_HDR2_MATRIXO_EN_CTRL + delta,
			      hdr2_mtx_identity, hdr2_off_zero, hdr2_off_zero);

	if (meson_osd1_pipe_reload ||
	    !(readl_relaxed(priv->io_base + _REG(OSD1_HDR2_CTRL)) & HDR2_CTRL_EOTF_LUT_EN))
		meson_hdr2_load_luts_at(priv, delta, pipe);
	meson_osd1_pipe_reload = false;
	meson_hdr2_set_gamut_at(priv, delta, pipe->gamut);

	writel_relaxed(ctrl, priv->io_base + _REG(OSD1_HDR2_CTRL));
}

static void meson_overlay_hdr2_program(struct meson_drm *priv, u32 in_w, u32 in_h)
{
	const struct meson_vd1_pipe *pipe = meson_overlay_pipe.on ? &meson_overlay_pipe : NULL;
	const int *mtxi = hdr2_mtx_identity, *mtxo = hdr2_mtx_identity;
	const int *ipre = hdr2_off_zero, *opost = hdr2_off_zero;
	u32 ctrl = HDR2_CTRL_TOP_EN | HDR2_CTRL_IN_MTX_EN |
		   HDR2_CTRL_IN_MTX_VALID | HDR2_CTRL_OUT_MTX_VALID;
	bool luts = false;

	if (pipe ? !pipe->hdr2 : hdr2_bypass <= 0) {
		/* disable: master enable off, input size 0 (VD1 bypasses HDR2), gate clk */
		writel_relaxed(0, priv->io_base + _REG(VD1_HDR2_CTRL));
		writel_relaxed(0, priv->io_base + _REG(VPP_VD1_HDR_IN_SIZE));
		writel_relaxed(0, priv->io_base + _REG(VD1_HDR2_CLK_GATE));
		return;
	}

	switch (pipe ? 0 : hdr2_bypass) {
	case 0:	/* the colour pipeline */
		luts = true;
		mtxi = hdr2_mtxi_fm[pipe->fm];
		ipre = meson_fm_is_full(pipe->fm) ? hdr2_ipre_full : hdr2_ipre_2020;
		mtxo = hdr2_mtxo_rgb_yuv709;
		opost = hdr2_opost_709;
		break;
	case 2:
		mtxo = hdr2_mtxo_cbcr_swap;
		break;
	case 5:
		if (!of_machine_is_compatible("amlogic,sm1") &&
		    !of_machine_is_compatible("amlogic,g12b"))
			break;
		luts = true;
		fallthrough;
	case 3:
		mtxi = hdr2_mtxi_yuv2020_rgb; ipre = hdr2_ipre_2020;
		mtxo = hdr2_mtxo_rgb_yuv709;  opost = hdr2_opost_709;
		break;
	case 4:
		mtxo = hdr2_mtxo_luma_half;   /* Y -> 0.5*Y (packing check) */
		break;
	default: /* 1: identity */
		break;
	}

	/* force the HDR2 clock on before touching the core */
	writel_relaxed(HDR2_CLK_GATE_FORCE_ON, priv->io_base + _REG(VD1_HDR2_CLK_GATE));

	/* HDR2 input size = (height << 16) | width -- gates the block into the VD1
	 * datapath (a zero size leaves VD1 bypassing HDR2). */
	writel_relaxed((in_h << 16) | (in_w & 0xffff),
		       priv->io_base + _REG(VPP_VD1_HDR_IN_SIZE));

	meson_hdr2_set_matrix(priv, VD1_HDR2_MATRIXI_COEF00_01,
			      VD1_HDR2_MATRIXI_PRE_OFFSET0_1, VD1_HDR2_MATRIXI_OFFSET0_1,
			      VD1_HDR2_MATRIXI_EN_CTRL, mtxi, ipre, hdr2_off_zero);
	meson_hdr2_set_matrix(priv, VD1_HDR2_MATRIXO_COEF00_01,
			      VD1_HDR2_MATRIXO_PRE_OFFSET0_1, VD1_HDR2_MATRIXO_OFFSET0_1,
			      VD1_HDR2_MATRIXO_EN_CTRL, mtxo, hdr2_off_zero, opost);

	if (luts) {
		/* the tables once: turning the block off, or a power loss, clears the bit */
		if (meson_overlay_pipe_reload ||
		    !(readl_relaxed(priv->io_base + _REG(VD1_HDR2_CTRL)) & HDR2_CTRL_EOTF_LUT_EN))
			meson_hdr2_load_luts_at(priv, 0, pipe);
		meson_overlay_pipe_reload = false;
		meson_hdr2_set_gamut_at(priv, 0, pipe ? pipe->gamut : hdr2_gamut_2020_709);
		ctrl |= HDR2_CTRL_EOTF_LUT_EN | HDR2_CTRL_OGAIN_LUT_EN |
			HDR2_CTRL_OETF_LUT_EN | HDR2_CTRL_GMUT_MODE(1);
	} else {
		ctrl |= HDR2_CTRL_ONLY_MAT;	/* LUTs bypassed */
	}

	writel_relaxed(ctrl, priv->io_base + _REG(VD1_HDR2_CTRL));
}

/* PQ-001: VADJ1 post-blend brightness + contrast. The upstream driver only
 * enables the minus-black-level bit; the brightness/contrast block itself is
 * never programmed. Expose brightness + contrast and wire them into the G12A+
 * VADJ1 register bank (this driver only runs on G12A/G12B/SM1; the legacy 0x1d4x
 * VADJ1 bank is inert on these SoCs).
 *
 * VPP_VADJ1_Y_2 (0x3282): bits[18:8] = brightness (11-bit signed, no halving),
 * bits[7:0] = contrast (NEUTRAL 0x80, range 0..255). VPP_VADJ1_MA_MB_2 (0x3283) +
 * MC_MD_2 (0x3284): the saturation 2x2 chroma matrix (hue=0 here: ma=md=chroma
 * gain, mb=mc=0; neutral 256 = 1.0). Block enable lives in VPP_VADJ1_MISC (0x3280)
 * bit 0. Validated on SM1 by dongle capture: brightness shifts mean-Y (123.7 ->
 * 183.3 at +400), contrast shifts luma std-dev (44.8 -> 50.3 / 23.8), saturation
 * scales captured chroma (143.5 neutral -> 75.7 at 0.5x / 155.8 at 1.5x). The
 * register map + the saturation gain clamp were pinned down with live devmem
 * before wiring. Applied from the overlay atomic_update path (engages while VD1 is
 * active -- bring-up scaffolding; post-blend PQ ultimately belongs in the CRTC path).
 */
static int pq_brightness;
module_param(pq_brightness, int, 0644);
MODULE_PARM_DESC(pq_brightness,
		 "VADJ1 post-blend brightness offset, signed ~-1024..1023 (0 = neutral)");

static int pq_contrast = 0x80;
module_param(pq_contrast, int, 0644);
MODULE_PARM_DESC(pq_contrast,
		 "VADJ1 post-blend contrast, 0..255 (0x80 = neutral)");

static int pq_saturation;
module_param(pq_saturation, int, 0644);
MODULE_PARM_DESC(pq_saturation,
		 "VADJ1 post-blend saturation, signed -128..127 (0 = neutral; chroma gain capped at 1.5x to avoid the HW overflow-to-black above that)");

/* VADJ2: second post-blend video-adjust stage (off on a G12A+ DSI output). */
static int pq2_brightness;
module_param(pq2_brightness, int, 0644);
MODULE_PARM_DESC(pq2_brightness,
		 "VADJ2 post-blend brightness offset, signed ~-1024..1023 (0 = neutral)");

static int pq2_contrast = 0x80;
module_param(pq2_contrast, int, 0644);
MODULE_PARM_DESC(pq2_contrast,
		 "VADJ2 post-blend contrast, 0..255 (0x80 = neutral)");

static int pq2_saturation;
module_param(pq2_saturation, int, 0644);
MODULE_PARM_DESC(pq2_saturation,
		 "VADJ2 post-blend saturation, signed -128..127 (0 = neutral; same 1.5x chroma-gain cap as VADJ1)");

/* VPP DNLP (64-point luma tone curve), default-off. */
static int pq_dnlp_gain;
module_param(pq_dnlp_gain, int, 0644);
MODULE_PARM_DESC(pq_dnlp_gain,
		 "VPP DNLP S-curve luma contrast gain -100..100 (0 = disabled)");

/* G12A/G12B/SM1 SRSHARP0 1x peaking & debanding, default-off. */
static int pq_sharpness;
module_param(pq_sharpness, int, 0644);
MODULE_PARM_DESC(pq_sharpness,
		 "SRSHARP0 1x peaking gain 0..127 (0 = disabled); G12A/G12B/SM1");

static bool pq_deband;
module_param(pq_deband, bool, 0644);
MODULE_PARM_DESC(pq_deband,
		 "SRSHARP0 1x debanding filter enable (0 = disabled); G12A/G12B/SM1");

static bool pq_osd_deband;
module_param(pq_osd_deband, bool, 0644);
MODULE_PARM_DESC(pq_osd_deband,
		 "OSD_DB_FLT scaled-OSD debanding filter enable (0 = disabled); G12A/G12B/SM1");

/* OSD1/2/3 dimming (constant colour fill) and colour key, default-off (-1). */
static int osd1_dimm_color = -1;
module_param(osd1_dimm_color, int, 0644);
MODULE_PARM_DESC(osd1_dimm_color,
		 "OSD1 dimming constant RGB fill 0x00RRGGBB (-1 = disabled)");

static int osd2_dimm_color = -1;
module_param(osd2_dimm_color, int, 0644);
MODULE_PARM_DESC(osd2_dimm_color,
		 "OSD2 dimming constant RGB fill 0x00RRGGBB (-1 = disabled)");

static int osd3_dimm_color = -1;
module_param(osd3_dimm_color, int, 0644);
MODULE_PARM_DESC(osd3_dimm_color,
		 "OSD3 dimming constant RGB fill 0x00RRGGBB (-1 = disabled; G12A+)");

static int osd1_color_key = -1;
module_param(osd1_color_key, int, 0644);
MODULE_PARM_DESC(osd1_color_key,
		 "OSD1 source colour key 0x00RRGGBB (-1 = disabled)");

static int osd2_color_key = -1;
module_param(osd2_color_key, int, 0644);
MODULE_PARM_DESC(osd2_color_key,
		 "OSD2 source colour key 0x00RRGGBB (-1 = disabled)");

static int osd3_color_key = -1;
module_param(osd3_color_key, int, 0644);
MODULE_PARM_DESC(osd3_color_key,
		 "OSD3 source colour key 0x00RRGGBB (-1 = disabled; G12A+)");

/* Black-level extension (dark-detail stretch), default-off. */
static int pq_blackext_start = -1;
module_param(pq_blackext_start, int, 0644);
MODULE_PARM_DESC(pq_blackext_start,
		 "Black-extension start threshold 0..255 (-1 = disabled)");

static int pq_blackext_slope;
module_param(pq_blackext_slope, int, 0644);
MODULE_PARM_DESC(pq_blackext_slope,
		 "Black-extension slope/gain 0..255");

/* Chroma coring (VPP_CCORING_CTRL 0x1da0 + VPP_VE_ENABLE_CTRL bit4), default-off. */
static int pq_ccoring_thr = -1;
module_param(pq_ccoring_thr, int, 0644);
MODULE_PARM_DESC(pq_ccoring_thr,
		 "Chroma-coring threshold 0..255 (-1 = disabled)");

static int pq_ccoring_slope;
module_param(pq_ccoring_slope, int, 0644);
MODULE_PARM_DESC(pq_ccoring_slope,
		 "Chroma-coring slope 0..15");

/* VPP_GAINOFF white-balance: per-channel RGB gain (GXL/GXM legacy bank). */
static int pq_wb_rgain = 1024;
module_param(pq_wb_rgain, int, 0644);
MODULE_PARM_DESC(pq_wb_rgain,
		 "White-balance R gain 0..2047 (1024 = unity); GXL/GXM");

static int pq_wb_ggain = 1024;
module_param(pq_wb_ggain, int, 0644);
MODULE_PARM_DESC(pq_wb_ggain,
		 "White-balance G gain 0..2047 (1024 = unity); GXL/GXM");

static int pq_wb_bgain = 1024;
module_param(pq_wb_bgain, int, 0644);
MODULE_PARM_DESC(pq_wb_bgain,
		 "White-balance B gain 0..2047 (1024 = unity); GXL/GXM");

/*
 * Atomic CRTC PQ state (Wave B1). Protected by priv->drm->event_lock when
 * updated from meson_crtc_atomic_flush() and read in meson_overlay_pq_flush().
 * Any non-default module_param acts as a debug override over the CRTC property.
 */
static struct meson_pq_state meson_pq_crtc = {
	.contrast = 0x80,
	.vadj2_contrast = 0x80,
	.blackext_start = -1,
	.ccoring_thr = -1,
	.wb_rgain = 1024,
	.wb_ggain = 1024,
	.wb_bgain = 1024,
	.osd_dimm_color = { -1, -1, -1 },
	.osd_color_key = { -1, -1, -1 },
};

#define MESON_PQ_EFF(param, def, prop) ((param) != (def) ? (param) : (prop))

void meson_pq_state_init(struct meson_pq_state *pq)
{
	memset(pq, 0, sizeof(*pq));
	pq->contrast = 0x80;
	pq->vadj2_contrast = 0x80;
	pq->blackext_start = -1;
	pq->ccoring_thr = -1;
	pq->wb_rgain = 1024;
	pq->wb_ggain = 1024;
	pq->wb_bgain = 1024;
	pq->osd_dimm_color[0] = -1;
	pq->osd_dimm_color[1] = -1;
	pq->osd_dimm_color[2] = -1;
	pq->osd_color_key[0] = -1;
	pq->osd_color_key[1] = -1;
	pq->osd_color_key[2] = -1;
}

void meson_overlay_pq_set_state(struct meson_drm *priv,
				const struct meson_pq_state *pq)
{
	unsigned long flags;

	spin_lock_irqsave(&priv->drm->event_lock, flags);
	meson_pq_crtc = *pq;
	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static void meson_overlay_vadj1_program(struct meson_drm *priv)
{
	bool g12a = meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A);
	int bri = clamp_t(int, MESON_PQ_EFF(pq_brightness, 0, meson_pq_crtc.brightness), -1024, 1023);
	u32 contrast = clamp_t(int, MESON_PQ_EFF(pq_contrast, 0x80, (int)meson_pq_crtc.contrast), 0, 255);
	int sat = clamp_t(int, MESON_PQ_EFF(pq_saturation, 0, meson_pq_crtc.saturation), -128, 127);
	/*
	 * Chroma gain ma = 256*(sat+128) >> 7 (256 = 1.0 at sat=0). Clamp to 384
	 * (~1.5x): the VADJ matrix-gain datapath overflows to black above that
	 * (RE 2026-06-07 devmem sweep on SM1). hue=0 -> md=ma, mb=mc=0.
	 */
	u32 ma = clamp_t(int, (256 * (sat + 128)) >> 7, 0, 384);
	bool neutral = (!bri && contrast == 0x80 && ma == 256);

	if (g12a) {
		/* G12A+ vadj1 _2 bank (0x328x), enable in VPP_VADJ1_MISC. */
		u32 misc = readl_relaxed(priv->io_base + _REG(VPP_VADJ1_MISC));

		/* Neutral (brightness 0, contrast at the 0x80 midpoint, saturation
		 * gain 1.0): write neutral values and drop our enable bit. RMW the
		 * MISC enable to preserve the register's other bits. */
		if (neutral) {
			writel_relaxed(0x80, priv->io_base + _REG(VPP_VADJ1_Y_2));
			writel_relaxed(256 << 16, priv->io_base + _REG(VPP_VADJ1_MA_MB_2));
			writel_relaxed(256, priv->io_base + _REG(VPP_VADJ1_MC_MD_2));
			writel_relaxed(misc & ~VPP_VADJ1_MISC_VADJ_EN,
				       priv->io_base + _REG(VPP_VADJ1_MISC));
			return;
		}

		/* bits[18:8] = brightness (11-bit, no halving), bits[7:0] = contrast */
		writel_relaxed(((bri & 0x7ff) << 8) | contrast,
			       priv->io_base + _REG(VPP_VADJ1_Y_2));
		/* saturation chroma matrix (hue=0): MA_MB = ma<<16 (mb=0), MC_MD = ma (md) */
		writel_relaxed((ma & 0x3ff) << 16, priv->io_base + _REG(VPP_VADJ1_MA_MB_2));
		writel_relaxed(ma & 0x3ff, priv->io_base + _REG(VPP_VADJ1_MC_MD_2));
		/*
		 * The minus-black bit is what meson_vpp_init() sets in VPP_VADJ_CTRL
		 * on GXL: without it contrast scales limited-range luma about 0, so
		 * any contrast other than 0x80 moves black off code 16.
		 */
		writel_relaxed(misc | VPP_VADJ1_MISC_VADJ_EN |
			       VPP_VADJ1_MISC_MINUS_BLACK_EN,
			       priv->io_base + _REG(VPP_VADJ1_MISC));
	} else {
		/*
		 * GXL/GXM legacy vadj1 bank (0x1d4x). Enable is VPP_VADJ_CTRL bit0
		 * (the pre-G12A path; VPP_VADJ1_MISC is inert here). The brightness
		 * field in VPP_VADJ1_Y is the narrower [17:8] 10-bit form, so halve
		 * the input (the >>1 the BSP applies on the pre-G12A path) to match
		 * the same physical range as the G12A _2 11-bit field. Contrast [7:0]
		 * and the MA_MB/MC_MD saturation matrix keep the same encoding.
		 * Preserve VPP_MINUS_BLACK_LVL_VADJ1_ENABLE (bit1) in the ctrl RMW.
		 */
		u32 ctrl = readl_relaxed(priv->io_base + _REG(VPP_VADJ_CTRL));

		if (neutral) {
			writel_relaxed(0x80, priv->io_base + _REG(VPP_VADJ1_Y));
			writel_relaxed(256 << 16, priv->io_base + _REG(VPP_VADJ1_MA_MB));
			writel_relaxed(256, priv->io_base + _REG(VPP_VADJ1_MC_MD));
			writel_relaxed(ctrl & ~VPP_VADJ1_EN,
				       priv->io_base + _REG(VPP_VADJ_CTRL));
			return;
		}

		/* bits[17:8] = brightness (10-bit, halved), bits[7:0] = contrast */
		writel_relaxed((((bri >> 1) & 0x3ff) << 8) | contrast,
			       priv->io_base + _REG(VPP_VADJ1_Y));
		writel_relaxed((ma & 0x3ff) << 16, priv->io_base + _REG(VPP_VADJ1_MA_MB));
		writel_relaxed(ma & 0x3ff, priv->io_base + _REG(VPP_VADJ1_MC_MD));
		writel_relaxed(ctrl | VPP_VADJ1_EN,
			       priv->io_base + _REG(VPP_VADJ_CTRL));
	}
}

/*
 * VADJ2: the second post-blend video-adjust stage. GXL/GXM legacy bank
 * (VPP_VADJ2_*, 0x1d44-46), enable VPP_VADJ_CTRL bit2 -- identical field
 * encoding to VADJ1 (brightness [17:8] halved, contrast [7:0], 2x2 chroma
 * MA_MB/MC_MD). A second independent stage lets userspace split adjustments
 * (e.g. coarse VADJ1 + fine VADJ2, or brightness on one stage and saturation
 * on the other).
 *
 * G12A+ has the bank at 0x32a0, with the enable and the minus-black bit in
 * VPP_VADJ2_MISC and VADJ1's field encoding. There it acts on the blended
 * picture, OSDs included, after POST2: on a DSI output that picture is RGB, so
 * the stage stays off.
 */
static void meson_overlay_vadj2_program(struct meson_drm *priv)
{
	int bri = clamp_t(int, MESON_PQ_EFF(pq2_brightness, 0, meson_pq_crtc.vadj2_brightness), -1024, 1023);
	u32 contrast = clamp_t(int, MESON_PQ_EFF(pq2_contrast, 0x80, (int)meson_pq_crtc.vadj2_contrast), 0, 255);
	int sat = clamp_t(int, MESON_PQ_EFF(pq2_saturation, 0, meson_pq_crtc.vadj2_saturation), -128, 127);
	u32 ma = clamp_t(int, (256 * (sat + 128)) >> 7, 0, 384);
	bool neutral = (!bri && contrast == 0x80 && ma == 256);
	u32 ctrl;

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		u32 misc = readl_relaxed(priv->io_base + _REG(VPP_VADJ2_MISC));

		if (neutral ||
		    priv->venc.current_mode == MESON_VENC_MODE_MIPI_DSI) {
			writel_relaxed(0x80, priv->io_base + _REG(VPP_VADJ2_Y_2));
			writel_relaxed(256 << 16,
				       priv->io_base + _REG(VPP_VADJ2_MA_MB_2));
			writel_relaxed(256, priv->io_base + _REG(VPP_VADJ2_MC_MD_2));
			writel_relaxed(misc & ~VPP_VADJ2_MISC_VADJ_EN,
				       priv->io_base + _REG(VPP_VADJ2_MISC));
			return;
		}

		writel_relaxed(((bri & 0x7ff) << 8) | contrast,
			       priv->io_base + _REG(VPP_VADJ2_Y_2));
		writel_relaxed((ma & 0x3ff) << 16,
			       priv->io_base + _REG(VPP_VADJ2_MA_MB_2));
		writel_relaxed(ma & 0x3ff, priv->io_base + _REG(VPP_VADJ2_MC_MD_2));
		writel_relaxed(misc | VPP_VADJ2_MISC_VADJ_EN |
			       VPP_VADJ2_MISC_MINUS_BLACK_EN,
			       priv->io_base + _REG(VPP_VADJ2_MISC));
		return;
	}

	ctrl = readl_relaxed(priv->io_base + _REG(VPP_VADJ_CTRL));

	if (neutral) {
		writel_relaxed(0x80, priv->io_base + _REG(VPP_VADJ2_Y));
		writel_relaxed(256 << 16, priv->io_base + _REG(VPP_VADJ2_MA_MB));
		writel_relaxed(256, priv->io_base + _REG(VPP_VADJ2_MC_MD));
		writel_relaxed(ctrl & ~VPP_VADJ2_EN,
			       priv->io_base + _REG(VPP_VADJ_CTRL));
		return;
	}

	/* bits[17:8] = brightness (10-bit, halved like VADJ1); bits[7:0] = contrast */
	writel_relaxed((((bri >> 1) & 0x3ff) << 8) | contrast,
		       priv->io_base + _REG(VPP_VADJ2_Y));
	writel_relaxed((ma & 0x3ff) << 16, priv->io_base + _REG(VPP_VADJ2_MA_MB));
	writel_relaxed(ma & 0x3ff, priv->io_base + _REG(VPP_VADJ2_MC_MD));
	writel_relaxed(ctrl | VPP_VADJ2_EN,
		       priv->io_base + _REG(VPP_VADJ_CTRL));
}

/*
 * Black-level extension: stretches dark detail below a threshold for more
 * shadow contrast. VPP_BLACKEXT_CTRL packs start[31:24] + slope[23:16]; the
 * block enable is VPP_VE_ENABLE_CTRL bit3 (RMW to preserve the other VE-enable
 * bits, e.g. DNLP at bit2). Default-off (pq_blackext_start < 0) so it never
 * engages unless explicitly set. Silicon-backed on both GXL/GXM and
 * G12A/G12B/SM1 (verified live on S905D3-CC).
 */
static void meson_overlay_blackext_program(struct meson_drm *priv)
{
	int start = MESON_PQ_EFF(pq_blackext_start, -1, meson_pq_crtc.blackext_start);
	int slope = MESON_PQ_EFF(pq_blackext_slope, 0, (int)meson_pq_crtc.blackext_slope);
	u32 ve = readl_relaxed(priv->io_base + _REG(VPP_VE_ENABLE_CTRL));

	if (start < 0) {
		if (ve & VPP_VE_BEXT_EN)
			writel_relaxed(ve & ~VPP_VE_BEXT_EN,
				       priv->io_base + _REG(VPP_VE_ENABLE_CTRL));
		return;
	}

	writel_relaxed((clamp_t(int, start, 0, 255) << 24) |
		       (clamp_t(int, slope, 0, 255) << 16),
		       priv->io_base + _REG(VPP_BLACKEXT_CTRL));
	writel_relaxed(ve | VPP_VE_BEXT_EN,
		       priv->io_base + _REG(VPP_VE_ENABLE_CTRL));
}

/*
 * Chroma coring: suppresses low-amplitude chroma noise below a threshold.
 * VPP_CCORING_CTRL (0x1da0) packs threshold[15:8] + slope[3:0]; the block
 * enable is VPP_VE_ENABLE_CTRL bit4 (RMW to preserve other VE enables).
 * Default-off (pq_ccoring_thr < 0) so idle state emits zero MMIO writes.
 * Silicon-backed on both GXL/GXM and G12A/G12B/SM1 (verified live on S905D3-CC).
 */
static void meson_overlay_ccoring_program(struct meson_drm *priv)
{
	int thr = MESON_PQ_EFF(pq_ccoring_thr, -1, meson_pq_crtc.ccoring_thr);
	int slope = MESON_PQ_EFF(pq_ccoring_slope, 0, (int)meson_pq_crtc.ccoring_slope);
	u32 ve = readl_relaxed(priv->io_base + _REG(VPP_VE_ENABLE_CTRL));

	if (thr < 0) {
		if (ve & VPP_VE_CCOR_EN)
			writel_relaxed(ve & ~VPP_VE_CCOR_EN,
				       priv->io_base + _REG(VPP_VE_ENABLE_CTRL));
		return;
	}

	writel_relaxed((clamp_t(int, thr, 0, 255) << 8) |
		       clamp_t(int, slope, 0, 15),
		       priv->io_base + _REG(VPP_CCORING_CTRL));
	writel_relaxed(ve | VPP_VE_CCOR_EN,
		       priv->io_base + _REG(VPP_VE_ENABLE_CTRL));
}

static inline void meson_cm2_write(struct meson_drm *priv, u32 idx, u32 val)
{
	writel_relaxed(idx, priv->io_base + _REG(VPP_CHROMA_ADDR_PORT));
	writel_relaxed(val, priv->io_base + _REG(VPP_CHROMA_DATA_PORT));
}

static inline u32 meson_cm2_read(struct meson_drm *priv, u32 idx)
{
	writel_relaxed(idx, priv->io_base + _REG(VPP_CHROMA_ADDR_PORT));
	return readl_relaxed(priv->io_base + _REG(VPP_CHROMA_DATA_PORT));
}

/*
 * CM2 32-zone colour management via VPP_CHROMA_ADDR_PORT (0x1d70) /
 * VPP_CHROMA_DATA_PORT (0x1d71). Each of the 32 hue zones occupies a 5-word
 * (160-bit) RAM entry at 0x100 + zone*8 + 0..4 (all 5 words must be written
 * in order to commit the row). Control reg 0x208 enables CM2 via bit 0 on
 * G12A/G12B/SM1 and bit 1 on GXL/GXM. Driven by the 640-byte pq_cm2_lut CRTC
 * blob property; only writes hardware when the blob ID changes.
 */
static void meson_overlay_cm2_program(struct meson_drm *priv)
{
	static bool cm2_hw_init;
	static bool cm2_hw_en;
	static u32 cm2_last_id;
	static const struct { u32 idx; u32 val; } cm2_defaults[] = {
		{ 0x200, 0x00000000 },
		{ 0x201, 0x00000000 },
		{ 0x202, 0x00000000 },
		{ 0x203, 0x08000400 },
		{ 0x204, 0x00000090 },
		{ 0x205, 0x043701ff },
		{ 0x206, 0x00000000 },
		{ 0x207, 0x02000000 },
		{ 0x209, 0x00000000 },
		{ 0x20a, 0x00000000 },
		{ 0x20f, 0x00000000 },
		{ 0x21c, 0x03ff0000 },
		{ 0x21d, 0x03ff0000 },
		{ 0x21e, 0x03ff0000 },
		{ 0x21f, 0x00000000 },
	};
	bool g12a = meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A);
	u32 en_bit = g12a ? BIT(0) : BIT(1);
	unsigned int i, z, w;

	if (!meson_pq_crtc.cm2_enable) {
		if (cm2_hw_en) {
			u32 ctl = meson_cm2_read(priv, 0x208);

			meson_cm2_write(priv, 0x208, ctl & ~en_bit);
			cm2_hw_en = false;
			cm2_last_id = 0;
		}
		return;
	}

	if (cm2_hw_en && cm2_last_id == meson_pq_crtc.cm2_blob_id)
		return;

	if (!cm2_hw_init) {
		for (i = 0; i < ARRAY_SIZE(cm2_defaults); i++)
			meson_cm2_write(priv, cm2_defaults[i].idx,
					cm2_defaults[i].val);
		cm2_hw_init = true;
	}

	for (z = 0; z < MESON_CM2_ZONES; z++) {
		for (w = 0; w < MESON_CM2_WORDS; w++)
			meson_cm2_write(priv, 0x100 + z * 8 + w,
					meson_pq_crtc.cm2_coef[z][w]);
	}

	meson_cm2_write(priv, 0x208, 0x74 | en_bit);
	cm2_hw_en = true;
	cm2_last_id = meson_pq_crtc.cm2_blob_id;
}

/*
 * VPP DNLP: 64-point 8-bit luma tone curve packed 4 knots per register across
 * VPP_DNLP_CTRL_00..15 (0x1d81..0x1d90), enabled by VPP_VE_ENABLE_CTRL bit 2.
 * Works on both GXL/GXM and G12A/G12B/SM1 (verified live on SM1). Default-off
 * (pq_dnlp_gain == 0) so normal output is bit-identical.
 */
static void meson_overlay_dnlp_program(struct meson_drm *priv)
{
	int g = clamp_t(int, MESON_PQ_EFF(pq_dnlp_gain, 0, meson_pq_crtc.dnlp_gain), -100, 100);
	u32 ve = readl_relaxed(priv->io_base + _REG(VPP_VE_ENABLE_CTRL));
	int i;

	if (!g) {
		if (ve & VPP_VE_DNLP_EN)
			writel_relaxed(ve & ~VPP_VE_DNLP_EN,
				       priv->io_base + _REG(VPP_VE_ENABLE_CTRL));
		return;
	}

	for (i = 0; i < 16; i++) {
		u32 word = 0;
		int j;

		for (j = 0; j < 4; j++) {
			int k = i * 4 + j;
			int x = k * 4;
			int d = x - 128;
			s64 delta = (s64)g * 45 * d * (16384 - (s64)d * d);
			int y = clamp_t(int, x + (int)div_s64(delta, 10000LL * 16384LL),
					0, 255);

			word |= (u32)y << (j * 8);
		}
		writel_relaxed(word,
			       priv->io_base + _REG(VPP_DNLP_CTRL_00 + i));
	}

	writel_relaxed(ve | VPP_VE_DNLP_EN,
		       priv->io_base + _REG(VPP_VE_ENABLE_CTRL));
}

/*
 * G12A/G12B/SM1 SRSHARP0: 1x peaking (SRSHARP0_PK_FINALGAIN_HP_BP 0x3e22) and
 * debanding (SRSHARP0_DB_FLT_CTRL 0x3e77). SRSHARP0_SHARP_SR2_CTRL (0x3e57)
 * must be set to 0x0018100d (1x bypass) or the reset default doubles the
 * picture horizontally (verified live on SM1). Default-off so normal output is
 * completely bypassed (VPP_SRSHARP0_CTRL = 0).
 */
static void meson_overlay_srsharp0_program(struct meson_drm *priv)
{
	u32 gain = clamp_t(int, MESON_PQ_EFF(pq_sharpness, 0, (int)meson_pq_crtc.sharpness), 0, 127);
	bool deband = pq_deband || meson_pq_crtc.deband;

	if (!meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		return;

	if (!gain && !deband) {
		if (readl_relaxed(priv->io_base + _REG(VPP_SRSHARP0_CTRL)) &
		    (VPP_SRSHARP0_EN | VPP_SRSHARP0_SHARP_EN))
			writel_relaxed(0, priv->io_base + _REG(VPP_SRSHARP0_CTRL));
		return;
	}

	writel_relaxed(VPP_SRSHARP0_EN | VPP_SRSHARP0_SHARP_EN,
		       priv->io_base + _REG(VPP_SRSHARP0_CTRL));
	writel_relaxed(SRSHARP0_SR2_CTRL_1X,
		       priv->io_base + _REG(SRSHARP0_SHARP_SR2_CTRL));
	writel_relaxed((gain << 8) | gain,
		       priv->io_base + _REG(SRSHARP0_PK_FINALGAIN_HP_BP));
	writel_bits_relaxed(BIT(0), gain ? BIT(0) : 0,
			    priv->io_base + _REG(SRSHARP0_PK_NR_ENABLE));
	writel_relaxed(deband ? SRSHARP0_DB_FLT_ON : SRSHARP0_DB_FLT_OFF,
		       priv->io_base + _REG(SRSHARP0_DB_FLT_CTRL));
}

static void meson_overlay_osd_dimm_one(struct meson_drm *priv,
				       unsigned int reg, int color)
{
	if (color < 0) {
		if (readl_relaxed(priv->io_base + _REG(reg)) & VIU_OSD_DIMM_EN)
			writel_relaxed(0, priv->io_base + _REG(reg));
		return;
	}

	u32 r = (color >> 16) & 0xff;
	u32 g = (color >> 8) & 0xff;
	u32 b = color & 0xff;
	u32 val = VIU_OSD_DIMM_EN | (r << 22) | (g << 12) | (b << 2);

	writel_relaxed(val, priv->io_base + _REG(reg));
}

static void meson_overlay_osd_dimm_program(struct meson_drm *priv)
{
	meson_overlay_osd_dimm_one(priv, VIU_OSD1_DIMM_CTRL,
				   MESON_PQ_EFF(osd1_dimm_color, -1, meson_pq_crtc.osd_dimm_color[0]));
	meson_overlay_osd_dimm_one(priv, VIU_OSD2_DIMM_CTRL,
				   MESON_PQ_EFF(osd2_dimm_color, -1, meson_pq_crtc.osd_dimm_color[1]));
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		meson_overlay_osd_dimm_one(priv, VIU_OSD3_DIMM_CTRL,
					   MESON_PQ_EFF(osd3_dimm_color, -1, meson_pq_crtc.osd_dimm_color[2]));
}

static void meson_overlay_osd_colorkey_one(struct meson_drm *priv,
					   unsigned int tcolor_reg,
					   unsigned int blk0_reg, int color)
{
	if (color < 0) {
		if (readl_relaxed(priv->io_base + _REG(blk0_reg)) &
		    VIU_OSD_BLK0_TCOLOR_EN)
			writel_bits_relaxed(VIU_OSD_BLK0_TCOLOR_EN, 0,
					    priv->io_base + _REG(blk0_reg));
		return;
	}

	u32 r = (color >> 16) & 0xff;
	u32 g = (color >> 8) & 0xff;
	u32 b = color & 0xff;

	writel_relaxed((r << 24) | (g << 16) | (b << 8) | 0xff,
		       priv->io_base + _REG(tcolor_reg));
	writel_bits_relaxed(VIU_OSD_BLK0_TCOLOR_EN, VIU_OSD_BLK0_TCOLOR_EN,
			    priv->io_base + _REG(blk0_reg));
}

void meson_overlay_osd_colorkey_flush(struct meson_drm *priv)
{
	meson_overlay_osd_colorkey_one(priv, VIU_OSD1_TCOLOR_AG0,
				       VIU_OSD1_BLK0_CFG_W0,
				       MESON_PQ_EFF(osd1_color_key, -1, meson_pq_crtc.osd_color_key[0]));
	meson_overlay_osd_colorkey_one(priv, VIU_OSD2_TCOLOR_AG0,
				       VIU_OSD2_BLK0_CFG_W0,
				       MESON_PQ_EFF(osd2_color_key, -1, meson_pq_crtc.osd_color_key[1]));
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		meson_overlay_osd_colorkey_one(priv, VIU_OSD3_TCOLOR_AG0,
					       VIU_OSD3_BLK0_CFG_W0,
					       MESON_PQ_EFF(osd3_color_key, -1, meson_pq_crtc.osd_color_key[2]));
}

/*
 * VPP_GAINOFF white-balance: per-channel RGB gain on the post-blend RGB.
 * CTRL0 packs en[31] + r_gain[26:16] + g_gain[10:0]; CTRL1 b_gain[26:16] +
 * r_post_offset[10:0]; CTRL2-4 hold the g/b post-offset and r/g/b pre-offset,
 * all left 0 -- we expose only the gains. Gains are 11-bit, 1024 = unity; the
 * block is enabled (bit31) only when a gain is non-unity, otherwise bypassed.
 * Silicon-backed on both GXL/GXM and G12A/G12B/SM1 (verified live on S905D3-CC).
 */
static void meson_overlay_wb_program(struct meson_drm *priv)
{
	u32 rg = clamp_t(int, MESON_PQ_EFF(pq_wb_rgain, 1024, (int)meson_pq_crtc.wb_rgain), 0, 2047);
	u32 gg = clamp_t(int, MESON_PQ_EFF(pq_wb_ggain, 1024, (int)meson_pq_crtc.wb_ggain), 0, 2047);
	u32 bg = clamp_t(int, MESON_PQ_EFF(pq_wb_bgain, 1024, (int)meson_pq_crtc.wb_bgain), 0, 2047);
	bool en = (rg != 1024 || gg != 1024 || bg != 1024);

	if (!en) {
		if (readl_relaxed(priv->io_base + _REG(VPP_GAINOFF_CTRL0)) & BIT(31))
			writel_relaxed(((rg & 0x7ff) << 16) | (gg & 0x7ff),
				       priv->io_base + _REG(VPP_GAINOFF_CTRL0));
		return;
	}

	writel_relaxed(BIT(31) | ((rg & 0x7ff) << 16) | (gg & 0x7ff),
		       priv->io_base + _REG(VPP_GAINOFF_CTRL0));
	writel_relaxed((bg & 0x7ff) << 16,
		       priv->io_base + _REG(VPP_GAINOFF_CTRL1));
	writel_relaxed(0, priv->io_base + _REG(VPP_GAINOFF_CTRL2));
	writel_relaxed(0, priv->io_base + _REG(VPP_GAINOFF_CTRL3));
	writel_relaxed(0, priv->io_base + _REG(VPP_GAINOFF_CTRL4));
}

/*
 * #13 fix: single deferred-flush point for every post-blend PQ/HDR2 block in
 * this file. Previously each ran synchronously from
 * meson_overlay_atomic_update() (direct MMIO in the commit tail) -- the same
 * "not RDMA/vsync-deferred" defect class as the colour-management finding in
 * meson_crtc.c (#8). Register writes here are cheap RMWs against small
 * fixed blocks (no per-frame buffer geometry), so calling this
 * unconditionally once per vsync is the same write volume the old
 * per-VD1-commit call site already produced -- just correctly timed.
 *
 * Called from meson_crtc.c's per-vsync commit-tail UNCONDITIONALLY --
 * deliberately NOT gated on vd1_enabled/vd1_commit, because the post-blend
 * stages must keep working on an OSD-only desktop (on SM1 that is VADJ2: VADJ1
 * leaves an OSD picture unchanged there)
 * (only the HDR2 call inside is VD1-specific, and it already self-gates via
 * hdr2_bypass<=0). This is what makes the pq_* and hdr2_bypass sysfs
 * writes take effect with no video plane active -- previously nothing in this file's
 * call graph ran at all in that case, since this file is only the VD1
 * plane's ops.
 *
 * Residual gap: a compositor that is fully idle (no commit of ANY kind, not
 * even OSD) still won't see a sysfs write applied until the next commit
 * happens to occur. Forcing an immediate out-of-band flush from the sysfs
 * .set path would need a stored `struct meson_drm *` singleton plus a way
 * to kick a vsync/commit with nothing pending -- flagged, not implemented.
 */
static void meson_overlay_osd_deband_program(struct meson_drm *priv)
{
	bool en = pq_osd_deband || meson_pq_crtc.osd_deband;

	if (!meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		return;

	writel_bits_relaxed(OSD_DB_FLT_EN_MASK,
			    en ? OSD_DB_FLT_EN_MASK : 0,
			    priv->io_base + _REG(OSD_DB_FLT_CTRL));
}

void meson_overlay_pq_flush(struct meson_drm *priv)
{
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		meson_overlay_hdr2_program(priv, meson_overlay_pq_hdr2_in_w,
					   meson_overlay_pq_hdr2_in_h);
		meson_overlay2_hdr2_program(priv);
		meson_osd1_hdr2_program(priv);
	}
	meson_overlay_vadj1_program(priv);
	meson_overlay_vadj2_program(priv);
	meson_overlay_blackext_program(priv);
	meson_overlay_ccoring_program(priv);
	meson_overlay_cm2_program(priv);
	meson_overlay_dnlp_program(priv);
	meson_overlay_srsharp0_program(priv);
	meson_overlay_osd_deband_program(priv);
	meson_overlay_osd_dimm_program(priv);
	meson_overlay_wb_program(priv);
}

static void meson_overlay_atomic_update(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct meson_overlay *meson_overlay = to_meson_overlay(plane);
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state,
									   plane);
	const struct meson_vd1_pipe *pipe = &to_meson_overlay_state(new_state)->pipe;
	struct drm_framebuffer *fb = new_state->fb;
	struct meson_drm *priv = meson_overlay->priv;
	struct drm_gem_dma_object *gem;
	unsigned long flags;
	bool interlace_mode;

	DRM_DEBUG_DRIVER("\n");

	interlace_mode = new_state->crtc->mode.flags & DRM_MODE_FLAG_INTERLACE;

	/* Phase 2 stage 2: stash zpos for the VPP post-blend port assignment */
	priv->viu.vd1_zpos = new_state->zpos;
	/* COLOR_ENCODING / COLOR_RANGE, for the VD1 matrix (meson_crtc.c) */
	priv->viu.vd1_csc = new_state->color_encoding * 2 + new_state->color_range;
	/* the pipeline's matrix instead: in the HDR2 block, which hands on BT.709 limited, or here */
	if (pipe->on)
		priv->viu.vd1_csc = meson_fm_to_csc(pipe->hdr2 ? DRM_COLOROP_FM_YCBCR709_LIMITED_RGB :
								 pipe->fm);

	spin_lock_irqsave(&priv->drm->event_lock, flags);

	if (memcmp(&meson_overlay_pipe, pipe, sizeof(*pipe))) {
		meson_overlay_pipe = *pipe;
		meson_overlay_pipe_reload = true;
	}

	if ((fb->modifier & DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) ==
			    DRM_FORMAT_MOD_AMLOGIC_FBC(0, 0)) {
		priv->viu.vd1_afbc = true;

		priv->viu.vd1_afbc_mode = AFBC_MIF_URGENT(3) |
					  AFBC_HOLD_LINE_NUM(8) |
					  AFBC_BURST_LEN(2);

		if (fb->modifier & DRM_FORMAT_MOD_AMLOGIC_FBC(0,
						AMLOGIC_FBC_OPTION_MEM_SAVING))
			priv->viu.vd1_afbc_mode |= AFBC_BLK_MEM_MODE;

		if ((fb->modifier & __fourcc_mod_amlogic_layout_mask) ==
				AMLOGIC_FBC_LAYOUT_SCATTER)
			priv->viu.vd1_afbc_mode |= AFBC_SCATTER_MODE;

		priv->viu.vd1_afbc_en = 0x1600 | AFBC_DEC_ENABLE;

		priv->viu.vd1_afbc_conv_ctrl = AFBC_CONV_LBUF_LEN(256);

		priv->viu.vd1_afbc_dec_def_color = AFBC_DEF_COLOR_Y(1023);

		/* 420: horizontal / 2, vertical / 4 */
		priv->viu.vd1_afbc_vd_cfmt_ctrl = AFBC_HORZ_RPT_PIXEL0 |
						  AFBC_HORZ_Y_C_RATIO(1) |
						  AFBC_HORZ_FMT_EN |
						  AFBC_VERT_RPT_LINE0 |
						  AFBC_VERT_INITIAL_PHASE(12) |
						  AFBC_VERT_PHASE_STEP(8) |
						  AFBC_VERT_FMT_EN;

		switch (fb->format->format) {
		/* AFBC Only formats */
		case DRM_FORMAT_YUV420_10BIT:
			priv->viu.vd1_afbc_mode |=
				AFBC_COMPBITS_YUV(AFBC_COMPBITS_10BIT);
			priv->viu.vd1_afbc_dec_def_color |=
					AFBC_DEF_COLOR_U(512) |
					AFBC_DEF_COLOR_V(512);
			break;
		case DRM_FORMAT_YUV420_8BIT:
			priv->viu.vd1_afbc_dec_def_color |=
					AFBC_DEF_COLOR_U(128) |
					AFBC_DEF_COLOR_V(128);
			break;
		}

		priv->viu.vd1_if0_gen_reg = 0;
		priv->viu.vd1_if0_canvas0 = 0;
		priv->viu.viu_vd1_fmt_ctrl = 0;
	} else {
		priv->viu.vd1_afbc = false;

		priv->viu.vd1_if0_gen_reg = VD_URGENT_CHROMA |
					    VD_URGENT_LUMA |
					    VD_HOLD_LINES(9) |
					    VD_CHRO_RPT_LASTL_CTRL |
					    VD_ENABLE;
	}

	/* Setup scaler params */
	meson_overlay_setup_scaler_params(priv, plane, interlace_mode);

	priv->viu.vd1_if0_repeat_loop = 0;
	priv->viu.vd1_if0_luma0_rpt_pat = interlace_mode ? 8 : 0;
	priv->viu.vd1_if0_chroma0_rpt_pat = interlace_mode ? 8 : 0;
	priv->viu.vd1_range_map_y = 0;
	priv->viu.vd1_range_map_cb = 0;
	priv->viu.vd1_range_map_cr = 0;

	/* Default values for RGB888/YUV444 */
	priv->viu.vd1_if0_gen_reg2 = 0;
	priv->viu.viu_vd1_fmt_ctrl = 0;

	/* None will match for AFBC Only formats */
	switch (fb->format->format) {
	case DRM_FORMAT_RGB888:
		priv->viu.vd1_if0_gen_reg |= VD_DEMUX_MODE_RGB |
					     VD_BYTES_PER_PIXEL(2) |
					     VD_LITTLE_ENDIAN;
		priv->viu.vd1_if0_canvas0 =
					CANVAS_ADDR2(priv->canvas_id_vd1_0) |
					CANVAS_ADDR1(priv->canvas_id_vd1_0) |
					CANVAS_ADDR0(priv->canvas_id_vd1_0);
		break;
	case DRM_FORMAT_YUYV:
		priv->viu.vd1_if0_gen_reg |= VD_BYTES_PER_PIXEL(1);
		priv->viu.vd1_if0_canvas0 =
					CANVAS_ADDR2(priv->canvas_id_vd1_0) |
					CANVAS_ADDR1(priv->canvas_id_vd1_0) |
					CANVAS_ADDR0(priv->canvas_id_vd1_0);
		priv->viu.viu_vd1_fmt_ctrl = VD_HORZ_Y_C_RATIO(1) | /* /2 */
					     VD_HORZ_FMT_EN |
					     VD_VERT_RPT_LINE0 |
					     VD_VERT_INITIAL_PHASE(12) |
					     VD_VERT_PHASE_STEP(16) | /* /2 */
					     VD_VERT_FMT_EN;
		break;
	case DRM_FORMAT_NV12:
	case DRM_FORMAT_NV21:
		priv->viu.vd1_if0_gen_reg |= VD_SEPARATE_EN;
		priv->viu.vd1_if0_canvas0 =
					CANVAS_ADDR2(priv->canvas_id_vd1_1) |
					CANVAS_ADDR1(priv->canvas_id_vd1_1) |
					CANVAS_ADDR0(priv->canvas_id_vd1_0);
		if (fb->format->format == DRM_FORMAT_NV12)
			priv->viu.vd1_if0_gen_reg2 = VD_COLOR_MAP(1);
		else
			priv->viu.vd1_if0_gen_reg2 = VD_COLOR_MAP(2);
		priv->viu.viu_vd1_fmt_ctrl = VD_HORZ_Y_C_RATIO(1) | /* /2 */
					     VD_HORZ_FMT_EN |
					     VD_VERT_RPT_LINE0 |
					     VD_VERT_INITIAL_PHASE(12) |
					     VD_VERT_PHASE_STEP(8) | /* /4 */
					     VD_VERT_FMT_EN;
		break;
	case DRM_FORMAT_YUV444:
	case DRM_FORMAT_YUV422:
	case DRM_FORMAT_YUV420:
	case DRM_FORMAT_YUV411:
	case DRM_FORMAT_YUV410:
		priv->viu.vd1_if0_gen_reg |= VD_SEPARATE_EN;
		priv->viu.vd1_if0_canvas0 =
					CANVAS_ADDR2(priv->canvas_id_vd1_2) |
					CANVAS_ADDR1(priv->canvas_id_vd1_1) |
					CANVAS_ADDR0(priv->canvas_id_vd1_0);
		switch (fb->format->format) {
		case DRM_FORMAT_YUV422:
			priv->viu.viu_vd1_fmt_ctrl =
					VD_HORZ_Y_C_RATIO(1) | /* /2 */
					VD_HORZ_FMT_EN |
					VD_VERT_RPT_LINE0 |
					VD_VERT_INITIAL_PHASE(12) |
					VD_VERT_PHASE_STEP(16) | /* /2 */
					VD_VERT_FMT_EN;
			break;
		case DRM_FORMAT_YUV420:
			priv->viu.viu_vd1_fmt_ctrl =
					VD_HORZ_Y_C_RATIO(1) | /* /2 */
					VD_HORZ_FMT_EN |
					VD_VERT_RPT_LINE0 |
					VD_VERT_INITIAL_PHASE(12) |
					VD_VERT_PHASE_STEP(8) | /* /4 */
					VD_VERT_FMT_EN;
			break;
		case DRM_FORMAT_YUV411:
			priv->viu.viu_vd1_fmt_ctrl =
					VD_HORZ_Y_C_RATIO(2) | /* /4 */
					VD_HORZ_FMT_EN |
					VD_VERT_RPT_LINE0 |
					VD_VERT_INITIAL_PHASE(12) |
					VD_VERT_PHASE_STEP(16) | /* /2 */
					VD_VERT_FMT_EN;
			break;
		case DRM_FORMAT_YUV410:
			priv->viu.viu_vd1_fmt_ctrl =
					VD_HORZ_Y_C_RATIO(2) | /* /4 */
					VD_HORZ_FMT_EN |
					VD_VERT_RPT_LINE0 |
					VD_VERT_INITIAL_PHASE(12) |
					VD_VERT_PHASE_STEP(8) | /* /4 */
					VD_VERT_FMT_EN;
			break;
		}
		break;
	}

	/*
	 * Phase 3: interlaced field input -- override the VFORMATTER vertical
	 * init-phase per field (top=0xe, bottom=0xa). Progressive keeps the
	 * chroma-siting default (0xc) the format switch just set, so the common
	 * case is byte-identical (no regression).
	 */
	if (to_meson_overlay_state(new_state)->field != MESON_FIELD_PROGRESSIVE &&
	    (priv->viu.viu_vd1_fmt_ctrl & VD_VERT_FMT_EN)) {
		u32 ph = (to_meson_overlay_state(new_state)->field ==
			  MESON_FIELD_TOP) ? 0xe : 0xa;

		priv->viu.viu_vd1_fmt_ctrl &= ~VD_VERT_INITIAL_PHASE(0xf);
		priv->viu.viu_vd1_fmt_ctrl |= VD_VERT_INITIAL_PHASE(ph);
	}

	/* Update Canvas with buffer address */
	priv->viu.vd1_planes = fb->format->num_planes;

	switch (priv->viu.vd1_planes) {
	case 3:
		gem = drm_fb_dma_get_gem_obj(fb, 2);
		priv->viu.vd1_addr2 = gem->dma_addr + fb->offsets[2];
		priv->viu.vd1_stride2 = fb->pitches[2];
		priv->viu.vd1_height2 =
			drm_format_info_plane_height(fb->format,
						fb->height, 2);
		DRM_DEBUG("plane 2 addr 0x%x stride %d height %d\n",
			 priv->viu.vd1_addr2,
			 priv->viu.vd1_stride2,
			 priv->viu.vd1_height2);
		fallthrough;
	case 2:
		gem = drm_fb_dma_get_gem_obj(fb, 1);
		priv->viu.vd1_addr1 = gem->dma_addr + fb->offsets[1];
		priv->viu.vd1_stride1 = fb->pitches[1];
		priv->viu.vd1_height1 =
			drm_format_info_plane_height(fb->format,
						fb->height, 1);
		DRM_DEBUG("plane 1 addr 0x%x stride %d height %d\n",
			 priv->viu.vd1_addr1,
			 priv->viu.vd1_stride1,
			 priv->viu.vd1_height1);
		fallthrough;
	case 1:
		gem = drm_fb_dma_get_gem_obj(fb, 0);
		priv->viu.vd1_addr0 = gem->dma_addr + fb->offsets[0];
		priv->viu.vd1_stride0 = fb->pitches[0];
		priv->viu.vd1_height0 =
			drm_format_info_plane_height(fb->format,
						     fb->height, 0);
		DRM_DEBUG("plane 0 addr 0x%x stride %d height %d\n",
			 priv->viu.vd1_addr0,
			 priv->viu.vd1_stride0,
			 priv->viu.vd1_height0);
	}

	if (priv->viu.vd1_afbc) {
		dma_addr_t fbc_header;

		if (priv->viu.vd1_afbc_mode & AFBC_SCATTER_MODE) {
			/*
			 * Scatter mode STILL needs the body base address. The
			 * BSP (video_hw.c set_layer_display_canvas) writes BOTH
			 * AFBC_HEAD_BADDR=compHeadAddr>>4 and
			 * AFBC_BODY_BADDR=compBodyAddr>>4 for every compressed
			 * frame -- no scatter exception. Zeroing body_addr made
			 * the AFBC decoder fetch body superblocks from address 0
			 * -> garbage on SM1 (10-bit AMSA, confirmed by HDMI
			 * loopback-dongle capture 2026-06-12, 7.64 dB).
			 *
			 * Layout: [body @ offsets[0]][header @ +body_size].
			 * body_size from the frame WIDTH (the FB pitch is 0 for
			 * AFBC); 4096 B/superblock, 3072 for 8-bit mem-saving.
			 */
			unsigned long block_size =
				(priv->viu.vd1_afbc_mode & AFBC_BLK_MEM_MODE) ?
					3072 : 4096;
			unsigned long body_size =
				(ALIGN(fb->width, 64) / 64) *
				(ALIGN(priv->viu.vd1_height0, 32) / 32) *
				block_size;

			priv->viu.vd1_afbc_body_addr = priv->viu.vd1_addr0 >> 4;
			priv->viu.vd1_afbc_head_addr =
				(priv->viu.vd1_addr0 + body_size) >> 4;
		} else {
			/* Default mode is 4k per superblock */
			unsigned long block_size = 4096;
			unsigned long body_size;

			/* 8bit mem saving mode is 3072bytes per superblock */
			if (priv->viu.vd1_afbc_mode & AFBC_BLK_MEM_MODE)
				block_size = 3072;

			body_size = (ALIGN(priv->viu.vd1_stride0, 64) / 64) *
				    (ALIGN(priv->viu.vd1_height0, 32) / 32) *
				    block_size;

			priv->viu.vd1_afbc_body_addr = priv->viu.vd1_addr0 >> 4;
			/* Header is after body content */
			priv->viu.vd1_afbc_head_addr = (priv->viu.vd1_addr0 +
							body_size) >> 4;
		}

		/*
		 * Decoder FBC-output (am21c) fix.
		 *
		 * This branch only runs for AMLOGIC_FBC-modifier FBs, so it is
		 * already modifier-gated.  For a use_mmu decode (G12A+/SM1) the
		 * compress HEADER is NOT in the vb2 buffer -- the decoder wrote it
		 * to a SEPARATE per-slot buffer mmu_header_paddr[slot]
		 * (codec_hevc.c:1657-1658) and registered the {body base -> header}
		 * association via meson_overlay_fbc_set_header().  The BODY is
		 * contiguous at the vb2 base (vd1_addr0).  So if the registry has a
		 * header for this body base, point the AFBC scatter HEAD at it and
		 * keep the body at the vb2 base; this supersedes the (wrong) head =
		 * vb2_base + body_size computation above.  If NOT registered (e.g.
		 * a non-decoder FBC FB, or a decode path that didn't register),
		 * fall back to the computed head -- do not crash.
		 */
		fbc_header = meson_overlay_fbc_get_header(priv->viu.vd1_addr0);
		if (fbc_header) {
			priv->viu.vd1_afbc_body_addr = priv->viu.vd1_addr0 >> 4;
			priv->viu.vd1_afbc_head_addr = fbc_header >> 4;
		} else {
			DRM_DEBUG("AFBC body 0x%x: no registered compress header, using computed head 0x%x\n",
				  priv->viu.vd1_addr0,
				  priv->viu.vd1_afbc_head_addr);
		}
	}

	priv->viu.vd1_enabled = true;

	spin_unlock_irqrestore(&priv->drm->event_lock, flags);

	/*
	 * #13 fix: do NOT fire the PQ/HDR2 register writes here anymore. This
	 * runs from atomic_update (commit tail) against live MMIO -- a write
	 * here can land mid-raster (tearing) whenever a sysfs pq_* or
	 * hdr2_bypass write races an in-flight VD1 buffer flip, and it never
	 * ran at all on an OSD-only desktop (no VD1 commit ever reaches this
	 * function), so those sysfs params were permanently dead in that case.
	 * Stash only the frame-dependent HDR2 input size (src_w/h are only
	 * known at plane-commit time); the actual register programming is
	 * deferred to meson_overlay_pq_flush() below -- see its comment for
	 * what still needs to be wired up in meson_crtc.c.
	 */
	meson_overlay_pq_hdr2_in_w = new_state->src_w >> 16;
	meson_overlay_pq_hdr2_in_h = new_state->src_h >> 16;

	DRM_DEBUG_DRIVER("\n");
}

static void meson_overlay_atomic_disable(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct meson_overlay *meson_overlay = to_meson_overlay(plane);
	struct meson_drm *priv = meson_overlay->priv;
	unsigned long flags;

	DRM_DEBUG_DRIVER("\n");

	priv->viu.vd1_enabled = false;

	spin_lock_irqsave(&priv->drm->event_lock, flags);
	memset(&meson_overlay_pipe, 0, sizeof(meson_overlay_pipe));
	meson_overlay_pipe_reload = true;
	spin_unlock_irqrestore(&priv->drm->event_lock, flags);

	/*
	 * Disable VD1 only. VD2 is an independent plane (meson_overlay2.c) and
	 * owns its own teardown -- do not clear VD2_BLEND_SRC_CTRL / VD2 IF0
	 * here, or disabling VD1 would also kill an active VD2.
	 */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		writel_relaxed(0, priv->io_base + _REG(VD1_BLEND_SRC_CTRL));
		writel_relaxed(0, priv->io_base + _REG(VD1_IF0_GEN_REG + 0x17b0));
	} else
		writel_bits_relaxed(VPP_VD1_POSTBLEND | VPP_VD1_PREBLEND, 0,
				    priv->io_base + _REG(VPP_MISC));

}

static const struct drm_plane_helper_funcs meson_overlay_helper_funcs = {
	.atomic_check	= meson_overlay_atomic_check,
	.atomic_disable	= meson_overlay_atomic_disable,
	.atomic_update	= meson_overlay_atomic_update,
};

static bool meson_overlay_format_mod_supported(struct drm_plane *plane,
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

		/* The video AFBC decoder (VD1_AFBCD0) is G12A+; pre-G12A SoCs have no
		 * video FBC decoder and their meson-vdec outputs linear NV12, so gate
		 * the AMLOGIC_FBC modifiers off -- they were advertised but unusable on
		 * GXL/GXM (the IN_FORMATS list is filtered by this callback). */
		if (!meson_vpu_is_compatible(to_meson_overlay(plane)->priv,
					     VPU_COMPATIBLE_G12A))
			return false;

		if (format != DRM_FORMAT_YUV420_8BIT &&
		    format != DRM_FORMAT_YUV420_10BIT) {
			DRM_DEBUG_KMS("%llx invalid format 0x%08x\n",
				      modifier, format);
			return false;
		}

		if (layout != AMLOGIC_FBC_LAYOUT_BASIC &&
		    layout != AMLOGIC_FBC_LAYOUT_SCATTER) {
			DRM_DEBUG_KMS("%llx invalid layout %x\n",
				      modifier, layout);
			return false;
		}

		if (options &&
		    options != AMLOGIC_FBC_OPTION_MEM_SAVING) {
			DRM_DEBUG_KMS("%llx invalid layout %x\n",
				      modifier, layout);
			return false;
		}

		return true;
	}

	DRM_DEBUG_KMS("invalid modifier %llx for format 0x%08x\n",
		      modifier, format);

	return false;
}

static const struct drm_prop_enum_list meson_overlay_field_enum[] = {
	{ MESON_FIELD_PROGRESSIVE, "progressive" },
	{ MESON_FIELD_TOP,         "top-field" },
	{ MESON_FIELD_BOTTOM,      "bottom-field" },
};

/* Custom plane-state lifecycle: carry meson_overlay_state.field through atomic */
static struct drm_plane_state *
meson_overlay_create_state(struct drm_plane *plane)
{
	struct meson_overlay_state *mos;

	mos = kzalloc(sizeof(*mos), GFP_KERNEL);
	if (!mos)
		return ERR_PTR(-ENOMEM);
	__drm_atomic_helper_plane_state_init(&mos->base, plane);
	/* mos->field = MESON_FIELD_PROGRESSIVE (kzalloc) */
	return &mos->base;
}

static struct drm_plane_state *
meson_overlay_duplicate_state(struct drm_plane *plane)
{
	struct meson_overlay_state *mos;

	if (WARN_ON(!plane->state))
		return NULL;

	mos = kzalloc(sizeof(*mos), GFP_KERNEL);
	if (!mos)
		return NULL;
	__drm_atomic_helper_plane_duplicate_state(plane, &mos->base);
	mos->field = to_meson_overlay_state(plane->state)->field;
	mos->pipe = to_meson_overlay_state(plane->state)->pipe;
	return &mos->base;
}

static void meson_overlay_destroy_state(struct drm_plane *plane,
					struct drm_plane_state *state)
{
	__drm_atomic_helper_plane_destroy_state(state);
	kfree(to_meson_overlay_state(state));
}

static int meson_overlay_set_property(struct drm_plane *plane,
				      struct drm_plane_state *state,
				      struct drm_property *property,
				      uint64_t val)
{
	struct meson_overlay *mo = to_meson_overlay(plane);

	if (property == mo->field_prop) {
		to_meson_overlay_state(state)->field = val;
		return 0;
	}
	return -EINVAL;
}

static int meson_overlay_get_property(struct drm_plane *plane,
				      const struct drm_plane_state *state,
				      struct drm_property *property,
				      uint64_t *val)
{
	struct meson_overlay *mo = to_meson_overlay(plane);

	if (property == mo->field_prop) {
		*val = to_meson_overlay_state(state)->field;
		return 0;
	}
	return -EINVAL;
}

static const struct drm_plane_funcs meson_overlay_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.atomic_create_state	= meson_overlay_create_state,
	.atomic_duplicate_state = meson_overlay_duplicate_state,
	.atomic_destroy_state	= meson_overlay_destroy_state,
	.atomic_set_property	= meson_overlay_set_property,
	.atomic_get_property	= meson_overlay_get_property,
	.format_mod_supported   = meson_overlay_format_mod_supported,
};

static const uint32_t supported_drm_formats[] = {
	DRM_FORMAT_YUYV,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_YUV444,
	DRM_FORMAT_YUV422,
	DRM_FORMAT_YUV420,
	DRM_FORMAT_YUV411,
	DRM_FORMAT_YUV410,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_YUV420_8BIT, /* Amlogic FBC Only */
	DRM_FORMAT_YUV420_10BIT, /* Amlogic FBC Only */
};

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

int meson_overlay_create(struct meson_drm *priv)
{
	struct meson_overlay *meson_overlay;
	struct drm_plane *plane;

	DRM_DEBUG_DRIVER("\n");

	meson_overlay = devm_kzalloc_obj(priv->drm->dev, *meson_overlay);
	if (!meson_overlay)
		return -ENOMEM;

	meson_overlay->priv = priv;
	plane = &meson_overlay->base;

	drm_universal_plane_init(priv->drm, plane, 0xFF,
				 &meson_overlay_funcs,
				 supported_drm_formats,
				 ARRAY_SIZE(supported_drm_formats),
				 format_modifiers,
				 DRM_PLANE_TYPE_OVERLAY, "meson_overlay_plane");

	drm_plane_helper_add(plane, &meson_overlay_helper_funcs);

	/* VD1 video plane. On G12A+ the VPP post-blend ports are reassignable,
	 * so zpos is mutable [0,3] (default 0 = bottom, video below OSD). GXL has
	 * a fixed post-blend stack -> keep zpos immutable. */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		drm_plane_create_zpos_property(plane, 0, 0, 4);
	else
		drm_plane_create_zpos_immutable_property(plane, 0);

	/*
	 * The post-blend takes video as BT.709 limited range (measured through
	 * VDIN writeback on SM1); on G12A+ the VD1 matrix converts any other
	 * source into it. Pre-G12A: no matrix programmed, so 709 limited only.
	 */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		drm_plane_create_color_properties(plane,
						  BIT(DRM_COLOR_YCBCR_BT601) |
						  BIT(DRM_COLOR_YCBCR_BT709) |
						  BIT(DRM_COLOR_YCBCR_BT2020),
						  BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
						  BIT(DRM_COLOR_YCBCR_FULL_RANGE),
						  DRM_COLOR_YCBCR_BT709,
						  DRM_COLOR_YCBCR_LIMITED_RANGE);
	else
		drm_plane_create_color_properties(plane, BIT(DRM_COLOR_YCBCR_BT709),
						  BIT(DRM_COLOR_YCBCR_LIMITED_RANGE),
						  DRM_COLOR_YCBCR_BT709,
						  DRM_COLOR_YCBCR_LIMITED_RANGE);

	/* without it the plane has the properties above, as before */
	if ((of_machine_is_compatible("amlogic,sm1") || of_machine_is_compatible("amlogic,g12b")) &&
	    meson_hdr2_pipe_create(plane, "VD1 HDR2"))
		drm_warn(priv->drm, "VD1: no colour pipeline\n");

	/* Phase 3: interlaced field input mode (VFORMATTER vertical phase).
	 * Default "progressive" is a no-op; opt-in only. Generic VD1 register,
	 * so available on all SoCs. */
	meson_overlay->field_prop = drm_property_create_enum(priv->drm, 0,
				"field", meson_overlay_field_enum,
				ARRAY_SIZE(meson_overlay_field_enum));
	if (meson_overlay->field_prop)
		drm_object_attach_property(&plane->base,
					   meson_overlay->field_prop,
					   MESON_FIELD_PROGRESSIVE);

	priv->overlay_plane = plane;

	DRM_DEBUG_DRIVER("\n");

	return 0;
}
