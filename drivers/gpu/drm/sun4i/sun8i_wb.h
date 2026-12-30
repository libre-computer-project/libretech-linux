/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2026 Libre Computer
 *
 * Allwinner DE2 Display Engine Writeback
 *
 * The DE2 writeback module captures the blended output of a mixer pipeline
 * and writes it to a DMA buffer.  On H3/H5 (sun8iw7) the WB registers sit
 * at DE_BASE + 0x010000, which is outside the mixer's own MMIO window
 * (mixer0 = DE_BASE + 0x100000).  We map the WB region separately through
 * a second "reg" resource on the mixer DTS node.
 *
 * Register layout reverse-engineered from the Allwinner BSP v2x
 * lowlevel_v2x/de_wb_type.h and de_wb.c (GPLv2).
 */

#ifndef _SUN8I_WB_H_
#define _SUN8I_WB_H_

#include <linux/mutex.h>
#include <drm/drm_writeback.h>

struct sun8i_mixer;

/* --- Register offsets within the WB block (0x000 .. 0x2FC) ------------- */

#define SUN8I_WB_GCTRL_REG		0x000
#define SUN8I_WB_GCTRL_START		BIT(0)
#define SUN8I_WB_GCTRL_SOFT_RESET	BIT(4)
#define SUN8I_WB_GCTRL_SELF_TIMING	BIT(5)
#define SUN8I_WB_GCTRL_IN_PORT_SEL(p)	(((p) & 0x3) << 16)
#define SUN8I_WB_GCTRL_AUTO_GATE	BIT(28)
#define SUN8I_WB_GCTRL_CLK_GATE	BIT(29)

#define SUN8I_WB_SIZE_REG		0x004
#define SUN8I_WB_CROP_COORD_REG	0x008
#define SUN8I_WB_CROP_SIZE_REG		0x00c

#define SUN8I_WB_ADDR_A0_REG		0x010
#define SUN8I_WB_ADDR_A1_REG		0x014
#define SUN8I_WB_ADDR_A2_REG		0x018
#define SUN8I_WB_ADDR_AH_REG		0x01c
#define SUN8I_WB_ADDR_B0_REG		0x020
#define SUN8I_WB_ADDR_B1_REG		0x024
#define SUN8I_WB_ADDR_B2_REG		0x028
#define SUN8I_WB_ADDR_BH_REG		0x02c

#define SUN8I_WB_PITCH0_REG		0x030
#define SUN8I_WB_PITCH1_REG		0x034

#define SUN8I_WB_ADDR_SWITCH_REG	0x040
#define SUN8I_WB_FMT_REG		0x044

#define SUN8I_WB_INT_REG		0x048
#define SUN8I_WB_INT_EN			BIT(0)

#define SUN8I_WB_STATUS_REG		0x04c
#define SUN8I_WB_STATUS_IRQ		BIT(0)
#define SUN8I_WB_STATUS_FINISH		BIT(4)
#define SUN8I_WB_STATUS_OVERFLOW	BIT(5)
#define SUN8I_WB_STATUS_TIMEOUT		BIT(6)
#define SUN8I_WB_STATUS_BUSY		BIT(8)
#define SUN8I_WB_STATUS_CLEAR		(SUN8I_WB_STATUS_IRQ | \
					 SUN8I_WB_STATUS_FINISH | \
					 SUN8I_WB_STATUS_OVERFLOW | \
					 SUN8I_WB_STATUS_TIMEOUT)

#define SUN8I_WB_BYPASS_REG		0x054
#define SUN8I_WB_BYPASS_CSC_EN		BIT(0)
#define SUN8I_WB_BYPASS_CS_EN		BIT(1)
#define SUN8I_WB_BYPASS_FS_EN		BIT(2)

#define SUN8I_WB_CS_HORZ_REG		0x070
#define SUN8I_WB_CS_VERT_REG		0x074

#define SUN8I_WB_FS_INSIZE_REG		0x080
#define SUN8I_WB_FS_OUTSIZE_REG	0x084
#define SUN8I_WB_FS_HSTEP_REG		0x088
#define SUN8I_WB_FS_VSTEP_REG		0x08c

/* CSC coefficient registers (RGB->YUV) */
#define SUN8I_WB_CSC_COEFF(row, col)	(0x100 + (row) * 0x10 + (col) * 4)
#define SUN8I_WB_CSC_CONST(row)		(0x10c + (row) * 0x10)

/* Scaler coefficient registers */
#define SUN8I_WB_Y_HCOEFF(i)		(0x200 + (i) * 4)
#define SUN8I_WB_C_HCOEFF(i)		(0x280 + (i) * 4)

/* WB output format values (written to FMT register) */
#define SUN8I_WB_FMT_RGB888		0x0
#define SUN8I_WB_FMT_BGR888		0x1
#define SUN8I_WB_FMT_ARGB8888		0x4
#define SUN8I_WB_FMT_ABGR8888		0x5
#define SUN8I_WB_FMT_BGRA8888		0x6
#define SUN8I_WB_FMT_RGBA8888		0x7
#define SUN8I_WB_FMT_YUV420_P		0x8
#define SUN8I_WB_FMT_YUV420_SP_UVUV	0xc
#define SUN8I_WB_FMT_YUV420_SP_VUVU	0xd

/* Limits from BSP */
#define SUN8I_WB_MIN_WIDTH		8
#define SUN8I_WB_MIN_HEIGHT		4
#define SUN8I_WB_MAX_WIDTH		4096
#define SUN8I_WB_MAX_HEIGHT		4096

/* --- Writeback connector state ----------------------------------------- */

/*
 * A capture asked for outside DRM (sun8i_wb_ext_queue()): NV12 into a
 * physically contiguous buffer, completed by @done from the vblank interrupt.
 * @src_width x @src_height is the mixer's output (the CRTC's mode); the
 * block's scalers take it to @width x @height, at most the source in each
 * direction and at most 2048 wide.
 */
struct sun8i_wb_ext_job {
	struct list_head		list;
	dma_addr_t			y, uv;
	u32				width, height, pitch;
	u32				src_width, src_height;
	u32				crop_x, crop_y, crop_w, crop_h;
	void				(*done)(void *ctx, int status);
	void				*ctx;
};

struct sun8i_wb {
	struct drm_writeback_connector	wb_connector;
	struct sun8i_mixer		*mixer;
	void __iomem			*regs;
	/* A capture this driver started and has not completed (vblank reads it) */
	atomic_t			active;
	/*
	 * External captures (a V4L2 node): queued jobs and the one the block is
	 * writing. They and DRM writeback jobs take turns: a DRM job is refused
	 * while external ones are queued or running.
	 */
	spinlock_t			ext_lock;
	struct list_head		ext_jobs;
	struct sun8i_wb_ext_job		*ext_cur;
	/*
	 * The CRTC the mixer feeds, and whether external captures hold a
	 * vblank reference on it: completion runs from its vblank interrupt,
	 * which DRM turns off when no one holds one.
	 */
	struct drm_crtc			*ext_crtc;
	bool				ext_vblank;
	void				(*ext_gone)(void *ctx);
	void				*ext_gone_ctx;
	/* told at each CRTC enable and disable (sun8i_wb_crtc_changed()); ext_changed_lock */
	struct mutex			ext_changed_lock;
	void				(*ext_changed)(void *ctx, bool on, u32 width, u32 height);
	void				*ext_changed_ctx;
};

int sun8i_wb_init(struct drm_device *drm, struct sun8i_mixer *mixer,
		  void __iomem *wb_regs);

/* Called from vblank IRQ to signal writeback completion */
void sun8i_wb_finish(struct sun8i_wb *wb);

/* The writeback block for a capture node outside DRM (sun8i_wb_v4l2.c) */
struct sun8i_wb *sun8i_wb_ext_get(void);
struct device *sun8i_wb_ext_device(struct sun8i_wb *wb);
int sun8i_wb_ext_mode(struct sun8i_wb *wb, u32 *width, u32 *height);
int sun8i_wb_ext_queue(struct sun8i_wb *wb, struct sun8i_wb_ext_job *job);
int sun8i_wb_ext_cancel(struct sun8i_wb *wb, void (*done)(void *ctx, int status));
void sun8i_wb_ext_set_gone(struct sun8i_wb *wb, void (*gone)(void *ctx), void *ctx);
void sun8i_wb_ext_set_changed(struct sun8i_wb *wb,
			      void (*changed)(void *ctx, bool on, u32 width, u32 height),
			      void *ctx);

/* From the mixer's crtc_changed: the CRTC came up at @width x @height (@on) or went off */
void sun8i_wb_crtc_changed(struct sun8i_wb *wb, bool on, u32 width, u32 height);

#endif /* _SUN8I_WB_H_ */
