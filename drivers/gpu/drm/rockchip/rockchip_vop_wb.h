/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Rockchip VOP writeback, for a capture node outside DRM
 *
 * The VOP_BIG writeback block (RK3399) as rockchip_drm_vop.c drives it for a
 * client that is not the DRM master (rockchip_vop_wb_v4l2.c): NV12 captures of
 * the blended output into buffers mapped in the display's IOMMU domain, queued
 * one after another, completed from the frame-start interrupt.
 *
 * Copyright (C) 2026 Libre Computer
 */

#ifndef _ROCKCHIP_VOP_WB_H_
#define _ROCKCHIP_VOP_WB_H_

#include <drm/drm_mm.h>
#include <linux/list.h>
#include <linux/scatterlist.h>
#include <linux/types.h>

struct drm_device;
struct vop;

/*
 * One NV12 capture. @y and @uv are addresses in the display's IOMMU domain
 * (rockchip_drm_iova_map()). The block writes rows back to back, so the luma
 * pitch is @width and the chroma plane is @width x @height / 2. @src_width x
 * @src_height is the mode the size was chosen for, and @gen the mode's
 * generation (rockchip_vop_wb_mode()): a job for another mode is refused,
 * since the block writes the mode's full height whatever the buffer holds.
 * @done runs once, from the frame-start interrupt or from the caller of
 * rockchip_vop_wb_cancel(): 0 when the frame is written.
 */
struct rockchip_vop_wb_job {
	struct list_head	list;
	dma_addr_t		y, uv;
	u32			width, height;
	u32			src_width, src_height;
	u32			gen;
	void			(*done)(void *ctx, int status);
	void			*ctx;
};

struct vop *rockchip_vop_wb_get(void);
struct drm_device *rockchip_vop_wb_drm(struct vop *vop);
int rockchip_vop_wb_mode(struct vop *vop, u32 *width, u32 *height, u32 *gen);
bool rockchip_vop_wb_size_ok(struct vop *vop, u32 width, u32 height,
			     u32 src_width, u32 src_height);
int rockchip_vop_wb_queue(struct vop *vop, struct rockchip_vop_wb_job *job);
void rockchip_vop_wb_cancel(struct vop *vop);
void rockchip_vop_wb_set_gone(struct vop *vop, void (*gone)(void *ctx), void *ctx);
void rockchip_vop_wb_set_changed(struct vop *vop,
				 void (*changed)(void *ctx, bool on, u32 width, u32 height),
				 void *ctx);

/* A buffer mapped for the display (in its IOMMU domain when it has one) */
struct rockchip_drm_iova {
	struct drm_mm_node	mm;
	dma_addr_t		addr;
	size_t			size;
};

int rockchip_drm_iova_map(struct drm_device *drm, struct sg_table *sgt,
			  size_t min_size, struct rockchip_drm_iova *iova);
void rockchip_drm_iova_unmap(struct drm_device *drm, struct rockchip_drm_iova *iova);

#endif /* _ROCKCHIP_VOP_WB_H_ */
