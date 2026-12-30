/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MESON_DI_H_
#define _MESON_DI_H_

#include <linux/types.h>

struct clk;
struct device;
struct meson_canvas;
struct twod_engine;
struct twod_job;
struct vb2_v4l2_buffer;

#define MESON_DI_NAME		"amlogic,di"
#define MESON_DI_V4L2_NAME	"meson-di"
#define MESON_DI_MIN_WIDTH	64U
#define MESON_DI_MIN_HEIGHT	32U
#define MESON_DI_MAX_WIDTH	4096U
#define MESON_DI_MAX_HEIGHT	2160U

struct meson_di_hwjob {
	dma_addr_t src_dma;
	dma_addr_t dst_dma;
	u32 width;
	u32 height;
	u32 src_stride;
	u32 dst_stride;
	u32 src_fourcc;
	u32 dst_fourcc;

	/* In-kernel V4L2 M2M client fields (unused by DRM twod path) */
	bool v4l2_job;
	void *v4l2_ctx;
	struct twod_job *tj;
	struct vb2_v4l2_buffer *src_buf;
	struct vb2_v4l2_buffer *dst_buf;
};

struct meson_di {
	struct device *dev;
	void __iomem *base;
	struct clk *clkb_tmp;
	struct clk *clkb;
	struct meson_canvas *canvas;
	u8 canvas_ids[4];	/* 0=src_y, 1=src_uv, 2=dst_y, 3=dst_uv */
	int post_irq;
	struct twod_engine *eng;
};

#endif /* _MESON_DI_H_ */
