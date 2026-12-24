// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2017 Rockchip Electronics Co., Ltd.
 * Author: Jacob Chen <jacob-chen@iotwrt.com>
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/fcntl.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include <media/v4l2-common.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-sg.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "rga.h"

/*
 * The RGA MMU entries for the first @size bytes of a plane. The engine
 * touches only those; an imported buffer may be larger (a video decoder's
 * frame carries its motion vectors after the planes), and its remaining
 * pages are not mapped.
 */
static ssize_t fill_descriptors(struct rga_dma_desc *desc, size_t max_desc,
				struct sg_table *sgt, size_t size)
{
	struct sg_dma_page_iter iter;
	struct rga_dma_desc *tmp = desc;
	size_t n_desc = 0, pages = DIV_ROUND_UP(size, PAGE_SIZE);
	dma_addr_t addr;

	if (pages > max_desc)
		return -EINVAL;

	for_each_sgtable_dma_page(sgt, &iter, 0) {
		if (n_desc == pages)
			break;
		addr = sg_page_iter_dma_address(&iter);
		tmp->addr = lower_32_bits(addr);
		tmp++;
		n_desc++;
	}

	/* A buffer smaller than the plane. */
	if (n_desc < pages)
		return -EINVAL;

	return n_desc;
}

/* The MMU entries a buffer of the frame's format needs, plane by plane. */
static size_t rga_frame_descriptors(const struct rga_frame *f)
{
	size_t n_desc = 0;
	int i;

	for (i = 0; i < f->pix.num_planes; i++)
		n_desc += DIV_ROUND_UP(f->pix.plane_fmt[i].sizeimage, PAGE_SIZE);

	return n_desc;
}

static int
rga_queue_setup(struct vb2_queue *vq,
		unsigned int *nbuffers, unsigned int *nplanes,
		unsigned int sizes[], struct device *alloc_devs[])
{
	struct rga_ctx *ctx = vb2_get_drv_priv(vq);
	struct rga_frame *f = rga_get_frame(ctx, vq->type);
	const struct v4l2_pix_format_mplane *pix_fmt;
	int i;

	if (IS_ERR(f))
		return PTR_ERR(f);

	pix_fmt = &f->pix;

	if (*nplanes) {
		if (*nplanes != pix_fmt->num_planes)
			return -EINVAL;

		for (i = 0; i < pix_fmt->num_planes; i++)
			if (sizes[i] < pix_fmt->plane_fmt[i].sizeimage)
				return -EINVAL;

		return 0;
	}

	*nplanes = pix_fmt->num_planes;

	for (i = 0; i < pix_fmt->num_planes; i++)
		sizes[i] = pix_fmt->plane_fmt[i].sizeimage;

	return 0;
}

/*
 * A buffer surface's pin:
 *  the RGA MMU table the engine walks and the planes' memory it
 * maps, one dma-buf reference per plane (exported by the get_dmabuf memop for
 * MMAP, the imported one for DMABUF), so a job a dead engine leaks keeps
 * both after vb2 takes the buffer back.
 */
struct rga_buf_pin {
	struct device *dev;		/* the table's, referenced */
	struct rga_dma_desc *desc;
	dma_addr_t desc_pa;
	size_t desc_size;
	struct dma_buf *dbuf[VIDEO_MAX_PLANES];
};

/* Process context (the core's work, or buf_init's unwind) */
static void rga_buf_unpin(void *data)
{
	struct rga_buf_pin *pin = data;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pin->dbuf); i++)
		if (pin->dbuf[i])
			dma_buf_put(pin->dbuf[i]);
	if (pin->desc)
		dma_free_coherent(pin->dev, pin->desc_size, pin->desc, pin->desc_pa);
	put_device(pin->dev);
	kfree(pin);
}

static int rga_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct rga_vb_buffer *rbuf = vb_to_rga(vbuf);
	struct rga_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct rockchip_rga *rga = ctx->rga;
	struct rga_frame *f = rga_get_frame(ctx, vb->vb2_queue->type);
	struct rga_buf_pin *pin;
	size_t n_desc = 0;
	unsigned int i;

	if (IS_ERR(f))
		return PTR_ERR(f);

	if (!rga_has_internal_iommu(rga))
		return 0;

	n_desc = rga_frame_descriptors(f);

	pin = kzalloc(sizeof(*pin), GFP_KERNEL);
	if (!pin)
		return -ENOMEM;
	pin->dev = get_device(rga->dev);

	rbuf->n_desc = n_desc;
	pin->desc_size = rbuf->n_desc * sizeof(*rbuf->dma_desc);
	pin->desc = dma_alloc_coherent(rga->dev, pin->desc_size, &pin->desc_pa,
				       GFP_KERNEL);
	if (!pin->desc)
		goto fail;
	rbuf->dma_desc = pin->desc;
	rbuf->dma_desc_pa = pin->desc_pa;

	for (i = 0; i < vb->num_planes; i++) {
		if (vb->memory == VB2_MEMORY_DMABUF) {
			pin->dbuf[i] = vb->planes[i].dbuf;
			get_dma_buf(pin->dbuf[i]);
		} else {
			pin->dbuf[i] = vb->vb2_queue->mem_ops->get_dmabuf(vb,
						vb->planes[i].mem_priv, O_RDWR);
			if (!pin->dbuf[i])
				goto fail;
		}
	}

	if (!rga_on_twod(rga))
		return 0;

	/* the buffer's surface for the core: the engine reaches it through its MMU table */
	rbuf->surf = twod_surface_create(rga->eng, rbuf->dma_desc_pa,
					 vb2_plane_size(vb, 0), rga_buf_unpin, pin,
					 GFP_KERNEL);
	if (!rbuf->surf)
		goto fail;

	return 0;

fail:
	rbuf->dma_desc = NULL;
	rga_buf_unpin(pin);
	return -ENOMEM;
}

static int get_plane_offset(struct rga_frame *f,
			    const struct v4l2_format_info *info,
			    int plane)
{
	u32 stride = f->pix.plane_fmt[0].bytesperline;

	if (plane == 0)
		return 0;
	if (plane == 1)
		return stride * f->pix.height;
	if (plane == 2)
		return stride * f->pix.height +
		       (stride * f->pix.height / info->hdiv / info->vdiv);

	return -EINVAL;
}

static int rga_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct rga_vb_buffer *rbuf = vb_to_rga(vbuf);
	struct rga_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct rga_frame *f = rga_get_frame(ctx, vb->vb2_queue->type);
	ssize_t n_desc = 0;
	size_t curr_desc = 0;
	int i;
	const struct v4l2_format_info *info;
	/*
	 * Zeroed, not left to the stack. The loops below fill one entry per memory
	 * plane the buffer carries and then one per component beyond that, so a
	 * packed-YUV layout -- one memory plane, two components: NV12, NV21, NV16 --
	 * never assigns dma_addrs[2], and rbuf->dma_addrs.v_addr was whatever the
	 * stack held. That value goes to RGA_DST_CR_BASE_ADDR in
	 * rga_cmd_set_dst_info() (rga-hw.c), an index into the buffer's MMU table
	 * the block translates and, for a destination, writes: an uninitialised
	 * address in a table the engine was never given the length of (rga-mmu.h).
	 */
	dma_addr_t dma_addrs[VIDEO_MAX_PLANES] = { };

	if (IS_ERR(f))
		return PTR_ERR(f);

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		if (vbuf->field == V4L2_FIELD_ANY)
			vbuf->field = V4L2_FIELD_NONE;
		if (vbuf->field != V4L2_FIELD_NONE)
			return -EINVAL;
	}

	for (i = 0; i < vb->num_planes; i++) {
		vb2_set_plane_payload(vb, i, f->pix.plane_fmt[i].sizeimage);

		if (rga_has_internal_iommu(ctx->rga)) {
			/* Create local MMU table for RGA */
			n_desc = fill_descriptors(&rbuf->dma_desc[curr_desc],
						  rbuf->n_desc - curr_desc,
						  vb2_dma_sg_plane_desc(vb, i),
						  f->pix.plane_fmt[i].sizeimage);
			if (n_desc < 0) {
				v4l2_err(&ctx->rga->v4l2_dev,
					 "Failed to map video buffer to RGA\n");
				return n_desc;
			}
			dma_addrs[i] = curr_desc << PAGE_SHIFT;
			curr_desc += n_desc;
		} else {
			dma_addrs[i] = vb2_dma_contig_plane_dma_addr(vb, i);
		}
	}

	/* Fill the remaining planes */
	info = v4l2_format_info(f->pix.pixelformat);
	for (i = info->mem_planes; i < info->comp_planes; i++)
		dma_addrs[i] = dma_addrs[0] + get_plane_offset(f, info, i);

	rbuf->dma_addrs.y_addr = dma_addrs[0];
	rbuf->dma_addrs.u_addr = dma_addrs[1];
	rbuf->dma_addrs.v_addr = dma_addrs[2];

	return 0;
}

static void rga_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct rga_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void rga_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct rga_vb_buffer *rbuf = vb_to_rga(vbuf);
	struct rga_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct rockchip_rga *rga = ctx->rga;

	if (!rga_has_internal_iommu(rga))
		return;

	/*
	 * The buffer is back, but after a failed reset a job the dead engine
	 * may still run can hold the surface: its pin frees the MMU table and
	 * drops the planes' memory when the surface's last reference goes.
	 */
	twod_surface_put(rbuf->surf);
	rbuf->surf = NULL;
	rbuf->dma_desc = NULL;
}

static void rga_buf_return_buffers(struct vb2_queue *q,
				   enum vb2_buffer_state state)
{
	struct rga_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int rga_buf_prepare_streaming(struct vb2_queue *q)
{
	struct rga_ctx *ctx = vb2_get_drv_priv(q);
	const struct rga_hw *hw = ctx->rga->hw;
	int ret;

	/* It's safe to check the streaming state of the other queue,
	 * as the streamon ioctl's can't race due to the lock set in
	 * the queue_init function.
	 */
	if ((V4L2_TYPE_IS_OUTPUT(q->type) &&
	     vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx))) ||
	    (V4L2_TYPE_IS_CAPTURE(q->type) &&
	     vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)))) {
		/*
		 * As the other side is already streaming,
		 * check that the max scaling factor isn't exceeded.
		 */
		ret = rga_check_scaling(hw, &ctx->in.crop, &ctx->out.crop,
					ctx->rotate);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int rga_buf_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct rga_ctx *ctx = vb2_get_drv_priv(q);
	struct rockchip_rga *rga = ctx->rga;
	int ret;

	ret = pm_runtime_resume_and_get(rga->dev);
	if (ret < 0) {
		rga_buf_return_buffers(q, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	rga_ctx_start(ctx);

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->osequence = 0;
	else
		ctx->csequence = 0;

	return 0;
}

static void rga_buf_stop_streaming(struct vb2_queue *q)
{
	struct rga_ctx *ctx = vb2_get_drv_priv(q);
	struct rockchip_rga *rga = ctx->rga;

	/* the buffers its jobs on the engine carry come back first */
	rga_ctx_drain(ctx);
	rga_buf_return_buffers(q, VB2_BUF_STATE_ERROR);
	pm_runtime_put(rga->dev);
}

const struct vb2_ops rga_qops = {
	.queue_setup = rga_queue_setup,
	.buf_init = rga_buf_init,
	.buf_prepare = rga_buf_prepare,
	.buf_queue = rga_buf_queue,
	.buf_cleanup = rga_buf_cleanup,
	.prepare_streaming = rga_buf_prepare_streaming,
	.start_streaming = rga_buf_start_streaming,
	.stop_streaming = rga_buf_stop_streaming,
};
