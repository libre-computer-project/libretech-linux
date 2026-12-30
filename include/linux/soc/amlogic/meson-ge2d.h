/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2025 Libre Computer
 * GE2D's in-kernel job, for a twod in-kernel client (include/drm/twod.h)
 */
#ifndef __SOC_MESON_GE2D_H
#define __SOC_MESON_GE2D_H

#include <linux/types.h>

/* Pixel formats of an in-kernel GE2D job, named and laid out as the DRM fourccs */
enum meson_ge2d_fmt {
	GE2D_FMT_XRGB8888,	/* memory {B,G,R,X} */
	GE2D_FMT_ARGB8888,	/* memory {B,G,R,A} */
	GE2D_FMT_RGB888,	/* memory {B,G,R} */
	GE2D_FMT_BGR888,	/* memory {R,G,B} */
	GE2D_FMT_RGB565,	/* 16-bit RGB565 */
	GE2D_FMT_UYVY,		/* packed YUV422, memory {Cb,Y0,Cr,Y1} */
	GE2D_FMT_NV12,		/* Semi-planar YUV420: Y + UV */
	GE2D_FMT_NV21,		/* Semi-planar YUV420: Y + VU */
	GE2D_FMT_XBGR8888,	/* memory {R,G,B,X} */
	GE2D_FMT_ABGR8888,	/* memory {R,G,B,A} */
	GE2D_FMT_YUYV,		/* packed YUV422, memory {Y0,Cb,Y1,Cr}; not on GXL, AXG */
};

/*
 * GE2D's surface slots in a twod job: each port's memory planes (a port has
 * at most two) and SRC2. A single-buffer two-plane format leaves the _UV
 * slot empty and finds its chroma at an offset in the first.
 */
enum ge2d_surf_slot {
	GE2D_SURF_SRC1,
	GE2D_SURF_SRC1_UV,
	GE2D_SURF_SRC2,
	GE2D_SURF_DST,
	GE2D_SURF_DST_UV,
};

/**
 * struct meson_ge2d_job - the state of an in-kernel GE2D blit/convert job
 * @src_w:	source width in pixels
 * @src_h:	source height in pixels
 * @src_stride:	source stride in bytes (Y plane; UV plane uses same stride)
 * @src_fmt:	source pixel format
 * @dst_w:	destination width in pixels
 * @dst_h:	destination height in pixels
 * @dst_stride:	destination stride in bytes (Y plane; UV plane uses same stride)
 * @dst_fmt:	destination pixel format
 *
 * A twod in-kernel client's job carries this as its state, and its buffers
 * as surfaces: GE2D_SURF_SRC1 and GE2D_SURF_DST, and for NV12/NV21 the
 * chroma plane in GE2D_SURF_SRC1_UV / GE2D_SURF_DST_UV (height h/2, the same
 * stride). An empty chroma slot programs address 0.
 */
struct meson_ge2d_job {
	u32 src_x, src_y;
	u32 src_w, src_h, src_stride, src_buf_h;
	enum meson_ge2d_fmt src_fmt;

	u32 dst_x, dst_y;
	u32 dst_w, dst_h, dst_stride, dst_buf_h;
	enum meson_ge2d_fmt dst_fmt;

	u32 csc_mode;			/* DRM_TWOD_CSC_* (0 = BT.601 limited) */
	u32 round_mode;			/* 0 = truncate, 1 = round */
	s16 csc_coef[9];
	s16 csc_pre[3];
	u16 csc_post[3];
};

#endif
