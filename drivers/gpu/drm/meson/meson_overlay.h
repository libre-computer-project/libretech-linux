/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 */

#ifndef __MESON_OVERLAY_H
#define __MESON_OVERLAY_H

#include <drm/drm_color_mgmt.h>

#include "meson_drv.h"

struct drm_atomic_commit;
struct drm_framebuffer;
struct drm_plane;

#define HDR2_EOTF_LUT_SIZE	143
#define HDR2_OETF_LUT_SIZE	149
#define HDR2_OOTF_LUT_SIZE	149

/*
 * VD1/VD2 COLOR_PIPELINE state, checked and turned into what the hardware takes
 * (meson_hdr2_pipe_check()).
 */
struct meson_vd1_pipe {
	u32 on;				/* a client chose the pipeline */
	u32 hdr2;			/* the HDR2 block runs; otherwise matrix-only */
	u32 fm;				/* enum drm_colorop_fixed_matrix_type */
	u32 gain;			/* 64 = 1.0, every OOTF entry */
	const u32 *eotf;		/* HDR2_EOTF_LUT_SIZE entries */
	int gamut[9];			/* 256 = 1.0 */
	u16 oetf[HDR2_OETF_LUT_SIZE];
};

int meson_hdr2_pipe_create(struct drm_plane *plane, const char *name);
int meson_hdr2_pipe_create_rgb(struct drm_plane *plane, const char *name);
int meson_hdr2_pipe_check(struct drm_plane *plane,
			  struct drm_atomic_commit *state,
			  struct meson_vd1_pipe *pipe);
int meson_hdr2_pipe_check_rgb(struct drm_plane *plane,
			      struct drm_atomic_commit *state,
			      struct meson_vd1_pipe *pipe);
void meson_overlay2_hdr2_set_pipe(struct meson_drm *priv,
				  const struct meson_vd1_pipe *pipe,
				  u32 in_w, u32 in_h);
void meson_osd1_hdr2_set_pipe(struct meson_drm *priv,
			      const struct meson_vd1_pipe *pipe);

int meson_overlay_create(struct meson_drm *priv);

/* One 3x3 matrix of an HDR2 block, 1.0 = 1024; VD2 on A9 uses it too */
void meson_hdr2_set_matrix(struct meson_drm *priv, unsigned int coef0_reg,
			   unsigned int preoff_reg, unsigned int postoff_reg,
			   unsigned int en_reg, const int c[9],
			   const int preoff[3], const int postoff[3]);

/* BT.601 or BT.709 into full range RGB, for meson_hdr2_set_matrix() */
void meson_hdr2_get_yuv_to_rgb(enum drm_color_encoding encoding,
			       enum drm_color_range range,
			       const int **coef, const int **preoff);

/* A linear fb's planes against their canvas entries' fields; VD2 uses it too */
int meson_overlay_check_canvas(struct drm_plane *plane,
			       const struct drm_framebuffer *fb,
			       const char *name);

/* The vertical scaler's initial phase and repeat/skip field; VD2's scaler uses it too */
void meson_overlay_get_vertical_phase(unsigned int ratio_y, int *phase,
				      int *repeat, bool interlace);

/*
 * #13 fix: deferred flush of the post-blend PQ/HDR2 register blocks
 * (VADJ1/VADJ2/black-extension/white-balance + G12A+ HDR2). Must be called
 * unconditionally from the per-vsync commit-tail in meson_crtc.c -- see the
 * definition in meson_overlay.c for the full rationale.
 */
/*
 * Atomic CRTC PQ/OSD property state (Wave B1): supersedes sysfs module_params
 * for userspace KMS callers (module_params remain as debug overrides when
 * non-default).
 */
#define MESON_CM2_ZONES			32
#define MESON_CM2_WORDS			5
#define MESON_CM2_LUT_BYTES		(MESON_CM2_ZONES * MESON_CM2_WORDS * sizeof(u32))

struct meson_pq_state {
	s32 brightness;
	u32 contrast;
	s32 saturation;
	s32 vadj2_brightness;
	u32 vadj2_contrast;
	s32 vadj2_saturation;
	s32 dnlp_gain;
	u32 sharpness;
	bool deband;
	bool osd_deband;
	s32 blackext_start;
	u32 blackext_slope;
	s32 ccoring_thr;
	u32 ccoring_slope;
	u32 wb_rgain;
	u32 wb_ggain;
	u32 wb_bgain;
	s32 osd_dimm_color[3];
	s32 osd_color_key[3];
	bool cm2_enable;
	u32 cm2_blob_id;
	u32 cm2_coef[MESON_CM2_ZONES][MESON_CM2_WORDS];
};

/* Per-SoC writeback-tap visibility bits for the immutable pq_wb_visible_mask prop */
#define MESON_PQ_WB_VADJ1		BIT(0)
#define MESON_PQ_WB_VADJ2		BIT(1)
#define MESON_PQ_WB_DNLP		BIT(2)
#define MESON_PQ_WB_SRSHARP0		BIT(3)
#define MESON_PQ_WB_OSD_DEBAND		BIT(4)
#define MESON_PQ_WB_BLACKEXT		BIT(5)
#define MESON_PQ_WB_GAINOFF		BIT(6)
#define MESON_PQ_WB_OSD_DIMM_KEY	BIT(7)
#define MESON_PQ_WB_CCORING		BIT(8)
#define MESON_PQ_WB_CM2			BIT(9)

void meson_pq_state_init(struct meson_pq_state *pq);
void meson_overlay_pq_set_state(struct meson_drm *priv,
				const struct meson_pq_state *pq);

void meson_overlay_pq_flush(struct meson_drm *priv);
void meson_overlay_osd_colorkey_flush(struct meson_drm *priv);

/*
 * FBC-output compress-header registry setter.
 *   Called by meson-vdec (=m) -- which exports nothing to us and only
 * includes this prototype via an extern at its call site (it must NOT include
 * meson-DRM private headers) -- to hand the VD1 AFBC display the per-frame
 * am21c compress-header phys addr (mmu_header_paddr[slot], codec_hevc.c:1657-
 * 1658) keyed by the contiguous body base (the vb2 capture-buffer dma_addr).
 * Defined + EXPORT_SYMBOL_GPL'd in meson_overlay.c.  header_paddr==0 clears.
 */
void meson_overlay_fbc_set_header(dma_addr_t body_base, dma_addr_t header_paddr);

/* Getter for the compress-header registry, exported so meson_overlay2.c's
 * VD2 AFBC path can consult it too. See
 * the definition in meson_overlay.c for the full lookup semantics. */
dma_addr_t meson_overlay_fbc_get_header(dma_addr_t body_base);

#endif /* __MESON_OVERLAY_H */
