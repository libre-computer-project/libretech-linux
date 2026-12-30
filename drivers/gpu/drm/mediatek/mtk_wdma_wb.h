/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek DISP_WDMA writeback, for a capture node outside DRM
 *
 * The cross-system tap (MT8188: the vdosys1 HDMI CRTC into vdosys0's WDMA0)
 * as mtk_disp_wdma.c drives it for a client that is not the DRM master
 * (mtk_wdma_wb_v4l2.c): XRGB8888 captures of settled frames, consecutive ones
 * for jobs queued ahead, completed from the stream's mid-frame timer.
 *
 * Copyright (C) 2026 Libre Computer
 */

#ifndef _MTK_WDMA_WB_H_
#define _MTK_WDMA_WB_H_

#include <linux/list.h>
#include <linux/types.h>

struct device;
struct drm_crtc;

/*
 * One XRGB8888 capture, @width x @height with rows @width * 4 bytes apart.
 * @addr is the picture in the engine's DMA space and @vaddr the CPU's view of
 * it. The engine writes the frame mtk_wdma_wb_client_head() bytes early, so
 * those bytes in front of @addr must be mapped, in one page, and @vhead is the
 * CPU's view of them. They are the last bytes of the picture before, which the
 * CPU copies there through its @vaddr and cleans to DRAM. The job is the
 * tap's from the queue call until @done, which runs once, from any context: 0
 * when the frame is in place.
 */
struct mtk_wdma_wb_client_job {
	dma_addr_t	addr;
	void		*vaddr;
	void		*vhead;
	u32		width, height;
	void		(*done)(void *ctx, int status);
	void		*ctx;
	struct list_head link;		/* the tap's */
};

struct device *mtk_wdma_wb_client_get(struct drm_crtc **crtc);
struct device *mtk_wdma_wb_client_drm_dev(struct drm_crtc *crtc);
int mtk_wdma_wb_client_mode(struct drm_crtc *crtc, u32 *width, u32 *height);
unsigned int mtk_wdma_wb_client_head(struct drm_crtc *crtc);
int mtk_wdma_wb_client_queue(struct device *dev, struct drm_crtc *crtc,
			     struct mtk_wdma_wb_client_job *job);
void mtk_wdma_wb_client_cancel(struct device *dev, struct drm_crtc *crtc);

#endif /* _MTK_WDMA_WB_H_ */
