// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) Rockchip Electronics Co., Ltd.
 * Author: Jacob Chen <jacob-chen@iotwrt.com>
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/timer.h>

#include <linux/platform_device.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-sg.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>
#include <soc/rockchip/pm_domains.h>

#include <drm/drm_fourcc.h>
#include <uapi/drm/twod_drm.h>
#include "rga-mmu.h"
#include "rga.h"

static int debug;
module_param(debug, int, 0644);

/*
 * A job's buffers back to vb2 (any context: the job's end hook, or
 * device_run for a job that never reached the engine). A context's jobs
 * end in order, so its capture sequence numbers do.
 */
static void rga_buffers_done(struct rga_ctx *ctx, struct vb2_v4l2_buffer *src,
			     struct vb2_v4l2_buffer *dst, int status)
{
	enum vb2_buffer_state state = status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE;

	v4l2_m2m_buf_copy_metadata(src, dst);

	dst->sequence = ctx->csequence++;

	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);
}

/*
 * Ordered deferred submit worker: drains jobs that device_run()
 * could not submit immediately (-EAGAIN on a full queue, or frames queued behind
 * one). Drops submit_lock around the blocking twod_job_submit() while keeping
 * submit_in_flight true so later device_run() calls stay in order behind it.
 */
static void rga_submit_work(struct work_struct *work)
{
	struct rga_ctx *ctx = container_of(work, struct rga_ctx, submit_work);
	struct rockchip_rga *rga = ctx->rga;

	mutex_lock(&ctx->submit_lock);
	while (!list_empty(&ctx->submit_list)) {
		struct rga_hwjob *hw = list_first_entry(&ctx->submit_list,
							struct rga_hwjob,
							submit_node);
		struct twod_job *tj = hw->tj;
		struct vb2_v4l2_buffer *src = hw->src;
		struct vb2_v4l2_buffer *dst = hw->dst;
		bool finish_at_end = hw->finish_at_end;
		int ret;

		list_del_init(&hw->submit_node);
		if (ctx->stopping) {
			mutex_unlock(&ctx->submit_lock);
			rga_buffers_done(ctx, src, dst, -ECANCELED);
			if (finish_at_end)
				v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
			twod_job_put(tj);
			mutex_lock(&ctx->submit_lock);
			continue;
		}
		ctx->submit_in_flight = true;
		mutex_unlock(&ctx->submit_lock);

		ret = twod_job_submit(tj);

		mutex_lock(&ctx->submit_lock);
		ctx->submit_in_flight = false;
		if (!ret) {
			twod_job_put(ctx->last_job);
			ctx->last_job = tj;
			continue;
		}
		mutex_unlock(&ctx->submit_lock);
		rga_buffers_done(ctx, src, dst, ret);
		if (finish_at_end)
			v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
		twod_job_put(tj);
		mutex_lock(&ctx->submit_lock);
	}
	mutex_unlock(&ctx->submit_lock);
}

/* The core's end hook: atomic context, under the fence lock */
static void rga_job_done(struct twod_job *tj, int status)
{
	struct rga_hwjob *hw = twod_job_priv(tj);

	rga_buffers_done(hw->ctx, hw->src, hw->dst, status);
	if (hw->finish_at_end)
		v4l2_m2m_job_finish(hw->ctx->rga->m2m_dev, hw->ctx->fh.m2m_ctx);
}

/*
 * The state device_run puts on its jobs: a snapshot of the context's
 * parameters, taken again only after a handler wrote them (cmdbuf_dirty,
 * under ctrl_lock where the controls change them).
 */
static int rga_ctx_state(struct rga_ctx *ctx)
{
	struct rockchip_rga *rga = ctx->rga;
	struct twod_state *state;
	struct rga_params params;
	unsigned long flags;

	spin_lock_irqsave(&rga->ctrl_lock, flags);
	if (ctx->state && !ctx->cmdbuf_dirty) {
		spin_unlock_irqrestore(&rga->ctrl_lock, flags);
		return 0;
	}
	ctx->cmdbuf_dirty = false;
	params.in = ctx->in;
	params.out = ctx->out;
	params.op = ctx->op;
	params.hflip = ctx->hflip;
	params.vflip = ctx->vflip;
	params.rotate = ctx->rotate;
	params.fill_color = ctx->fill_color;
	params.alpha = ctx->alpha;
	spin_unlock_irqrestore(&rga->ctrl_lock, flags);

	state = twod_state_create(rga->eng, &params, sizeof(params), GFP_KERNEL);
	if (IS_ERR(state)) {
		/* the next job tries again */
		spin_lock_irqsave(&rga->ctrl_lock, flags);
		ctx->cmdbuf_dirty = true;
		spin_unlock_irqrestore(&rga->ctrl_lock, flags);
		return PTR_ERR(state);
	}
	twod_state_put(ctx->state);
	ctx->state = state;
	return 0;
}

/*
 * One job on the twod core: the next buffer of each queue, taken off the
 * m2m queues and carried by the job; the context's state (a snapshot of its
 * parameters); the two buffers' surfaces and plane addresses. It goes on
 * the context's queue, which queues it on the engine without waiting for
 * it (the engine chains queued jobs). When the m2m job finishes depends on
 * where device_run runs:
 *
 *  - in m2m's own worker, at once: m2m's next run is queued on this worker
 *    and runs as soon as this returns, so jobs queue on the engine and
 *    chain (m2m runs one job at a time; none would form if it waited);
 *  - in the application's QBUF, at the job's end (the end hook, on the
 *    interrupt's CPU): finished here, m2m would run the next device_run
 *    in the next QBUF, on the application's thread; held to the end, the
 *    next QBUF only queues and m2m's worker runs the next device_run.
 *
 * The buffers come back from the job's end hook.
 */
static void rga_twod_device_run(struct rga_ctx *ctx)
{
	struct rockchip_rga *rga = ctx->rga;
	struct vb2_v4l2_buffer *src, *dst;
	struct rga_vb_buffer *rsrc, *rdst;
	struct rga_hwjob *hw;
	struct twod_job *tj;
	bool in_worker;
	int ret;

	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	src->sequence = ctx->osequence++;

	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	rsrc = vb_to_rga(src);
	rdst = vb_to_rga(dst);

	/*
	 * The device is going away, so take no job -- and do not strand the two
	 * buffers this run already took off the m2m queues: hand them back the way a
	 * failed job's go back, in the error state, and finish the m2m job so its
	 * submitter is woken rather than left waiting on a completion the removal is
	 * about to make impossible (B272). rga_remove() sets this before the core's
	 * drain, so a completion the drain signals -- which queues this very work
	 * item -- cannot reach the engine through here.
	 */
	if (rga->going) {
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	ret = rga_ctx_state(ctx);
	if (ret)
		goto refuse;
	tj = twod_job_alloc(ctx->queue, sizeof(*hw), GFP_KERNEL);
	if (!tj) {
		ret = -ENOMEM;
		goto refuse;
	}
	twod_job_set_state(tj, ctx->state);
	twod_job_set_surface(tj, RGA_SURF_SRC, rsrc->surf);
	twod_job_set_surface(tj, RGA_SURF_DST, rdst->surf);
	hw = twod_job_priv(tj);
	hw->ctx = ctx;
	hw->tj = tj;
	INIT_LIST_HEAD(&hw->submit_node);
	hw->src = src;
	hw->dst = dst;
	hw->src_addrs = rsrc->dma_addrs;
	hw->dst_addrs = rdst->dma_addrs;
	tj->client = ctx;
	tj->done = rga_job_done;

	/*
	 * Non-blocking direct submit when no earlier frame is deferred.
	 *  On -EAGAIN (all queue credits in use) or while
	 * submit_work holds earlier frames, defer to submit_work in order.
	 */
	in_worker = current->flags & PF_WQ_WORKER;
	hw->finish_at_end = !in_worker;	/* before the submit: the job can end at once */
	mutex_lock(&ctx->submit_lock);
	if (ctx->stopping) {
		mutex_unlock(&ctx->submit_lock);
		twod_job_put(tj);
		ret = -ECANCELED;
		goto refuse;
	}
	if (!list_empty(&ctx->submit_list) || ctx->submit_in_flight) {
		list_add_tail(&hw->submit_node, &ctx->submit_list);
		schedule_work(&ctx->submit_work);
		mutex_unlock(&ctx->submit_lock);
		if (in_worker)
			v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}
	ret = twod_job_submit_nowait(tj);
	if (ret == -EAGAIN) {
		list_add_tail(&hw->submit_node, &ctx->submit_list);
		schedule_work(&ctx->submit_work);
		mutex_unlock(&ctx->submit_lock);
		if (in_worker)
			v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}
	if (!ret) {
		twod_job_put(ctx->last_job);
		ctx->last_job = tj;
	}
	mutex_unlock(&ctx->submit_lock);
	if (ret) {
		/* the hook is not called: nothing reached the engine */
		twod_job_put(tj);
		rga_buffers_done(ctx, src, dst, ret);
		v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}
	if (in_worker)
		v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
	return;

refuse:
	rga_buffers_done(ctx, src, dst, ret);
	v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
}

void rga_ctx_start(struct rga_ctx *ctx)
{
	mutex_lock(&ctx->submit_lock);
	ctx->stopping = false;
	mutex_unlock(&ctx->submit_lock);
}

/*
 * The context's stop (the first queue streaming off, or release): stop and
 * flush any deferred submits first, then wait for its jobs on the engine,
 * which hold buffers vb2 is about to reclaim. A context's jobs end in order,
 * so its last one is the last to end; m2m has already waited for its running
 * job, whose finish follows its submit. A context off the twod core has no
 * deferred submits or last job.
 */
void rga_ctx_drain(struct rga_ctx *ctx)
{
	struct dma_fence *fence = NULL;

	mutex_lock(&ctx->submit_lock);
	ctx->stopping = true;
	mutex_unlock(&ctx->submit_lock);
	flush_work(&ctx->submit_work);

	mutex_lock(&ctx->submit_lock);
	if (ctx->last_job)
		fence = dma_fence_get(ctx->last_job->fence);
	mutex_unlock(&ctx->submit_lock);
	if (fence) {
		dma_fence_wait(fence, false);
		dma_fence_put(fence);
	}
}

static void device_run(void *prv)
{
	struct rga_ctx *ctx = prv;
	struct rockchip_rga *rga = ctx->rga;
	struct vb2_v4l2_buffer *src, *dst;
	unsigned long flags;

	if (rga_on_twod(rga)) {
		rga_twod_device_run(ctx);
		return;
	}

	spin_lock_irqsave(&rga->ctrl_lock, flags);
	if (ctx->cmdbuf_dirty) {
		ctx->cmdbuf_dirty = false;
		rga->hw->setup_cmdbuf(ctx);
	}
	spin_unlock_irqrestore(&rga->ctrl_lock, flags);

	rga->curr = ctx;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	src->sequence = ctx->osequence++;

	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	rga->hw->start(rga, vb_to_rga(src), vb_to_rga(dst));
}

static irqreturn_t rga_isr(int irq, void *prv)
{
	struct rockchip_rga *rga = prv;

	if (rga_on_twod(rga)) {
		unsigned int finished;
		int err_status = 0;

		/* The chain ended: done, or faulted (rga_hw_chain_irq() masks IRQ) */
		if (rga->hw->chain_irq(rga, &finished, &err_status)) {
			if (err_status)
				twod_engine_chain_error(rga->eng, finished,
							err_status);
			else
				twod_engine_chain_done(rga->eng, finished);
		}
		return IRQ_HANDLED;
	}

	if (rga->hw->handle_irq(rga)) {
		struct vb2_v4l2_buffer *src, *dst;
		struct rga_ctx *ctx = rga->curr;

		WARN_ON(!ctx);

		rga->curr = NULL;

		src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		WARN_ON(!src);
		WARN_ON(!dst);

		v4l2_m2m_buf_copy_metadata(src, dst);

		dst->sequence = ctx->csequence++;

		v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
		v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
	}

	return IRQ_HANDLED;
}

/*
 * The backend of an engine on the twod core,
 *  in the atomic-chain class: each queued
 * job's command built at its index in the command buffer (memory only),
 * the chain started with one kick; reset pulses the block's resets.
 */
/*
 * The table the block is about to walk, against the rectangle it is about to
 * walk it with. The RGA MMU is given a base and the enable bits and no length
 * (rga_cmd_set_src_addr(), rga_cmd_set_src1_addr(), rga_cmd_set_dst_addr() in
 * rga-hw.c; rga-hw.h defines no length register), so the engine chooses its own
 * table entry from the byte offset of the walk -- and what it reads there is
 * used as a page address, which for the destination is where the block writes.
 * The crop bound in vidioc_s_selection() keeps the caller from choosing an
 * offset that wraps, but the numbers the engine uses come from this job's
 * snapshot of the parameters, so the bound that has to hold for the job is
 * checked here, where both the rectangle and the buffer's table are in hand.
 */
static u32 rga_drm_fourcc_to_v4l2(u32 drm_fourcc, u32 *min_bpp_bytes)
{
	switch (drm_fourcc) {
	case DRM_FORMAT_XRGB8888:
		*min_bpp_bytes = 4;
		return V4L2_PIX_FMT_XBGR32;
	case DRM_FORMAT_ARGB8888:
		*min_bpp_bytes = 4;
		return V4L2_PIX_FMT_ABGR32;
	case DRM_FORMAT_RGB888:
		*min_bpp_bytes = 3;
		return V4L2_PIX_FMT_BGR24;
	case DRM_FORMAT_BGR888:
		*min_bpp_bytes = 3;
		return V4L2_PIX_FMT_RGB24;
	case DRM_FORMAT_RGB565:
		*min_bpp_bytes = 2;
		return V4L2_PIX_FMT_RGB565;
	case DRM_FORMAT_NV12:
		*min_bpp_bytes = 1;
		return V4L2_PIX_FMT_NV12;
	case DRM_FORMAT_NV21:
		*min_bpp_bytes = 1;
		return V4L2_PIX_FMT_NV21;
	case DRM_FORMAT_NV16:
		*min_bpp_bytes = 1;
		return V4L2_PIX_FMT_NV16;
	case DRM_FORMAT_NV61:
		*min_bpp_bytes = 1;
		return V4L2_PIX_FMT_NV61;
	case DRM_FORMAT_YUV420:
		*min_bpp_bytes = 1;
		return V4L2_PIX_FMT_YUV420;
	case DRM_FORMAT_YVU420:
		*min_bpp_bytes = 1;
		return V4L2_PIX_FMT_YVU420;
	default:
		return 0;
	}
}

static int rga_drm_fill_frame(struct rockchip_rga *rga,
			      struct rga_frame *frm,
			      struct rga_addrs *addrs,
			      dma_addr_t dma, size_t surf_size,
			      u32 drm_fourcc, u32 x, u32 y, u32 w, u32 h,
			      u32 stride, u32 buf_h)
{
	u32 v4l2_fcc, bpp_bytes = 0;
	const struct v4l2_format_info *info;
	struct rga_mmu_walk end;
	u64 full_w, full_h, y_bytes, u_rel = 0, v_rel = 0, total_bytes;

	if (w < rga->hw->min_width || w > rga->hw->max_width ||
	    h < rga->hw->min_height || h > rga->hw->max_height)
		return -EINVAL;
	full_w = (u64)x + w;
	full_h = buf_h ? (u64)buf_h : ((u64)y + h);
	if (full_w > rga->hw->max_width || full_h < (u64)y + h ||
	    full_h > rga->hw->max_height)
		return -EINVAL;
	if (stride & (rga->hw->stride_alignment - 1))
		return -EINVAL;

	v4l2_fcc = rga_drm_fourcc_to_v4l2(drm_fourcc, &bpp_bytes);
	if (!v4l2_fcc)
		return -EINVAL;
	info = v4l2_format_info(v4l2_fcc);
	if (!info)
		return -EINVAL;
	if ((info->hdiv > 1 && ((x % info->hdiv) || (w % info->hdiv))) ||
	    (info->vdiv > 1 && ((y % info->vdiv) || (h % info->vdiv) ||
				(full_h % info->vdiv))))
		return -EINVAL;
	if ((u64)stride < full_w * bpp_bytes)
		return -EINVAL;

	y_bytes = (u64)stride * full_h;
	if (info->comp_planes > 1) {
		/*
		 * A chroma row is stride / rga_info_chroma_xdiv() bytes, the row
		 * rga_get_corner_addrs() walks: a whole stride for interleaved
		 * CbCr, not stride / hdiv, which sized NV12's plane at half what
		 * the engine reads and writes.
		 */
		u64 uv_plane = (u64)(stride / rga_info_chroma_xdiv(info)) *
			       (full_h / info->vdiv);

		u_rel = y_bytes;
		if (info->comp_planes >= 3) {
			v_rel = y_bytes + uv_plane;
			total_bytes = y_bytes + 2 * uv_plane;
		} else {
			v_rel = y_bytes;
			total_bytes = y_bytes + uv_plane;
		}
	} else {
		total_bytes = y_bytes;
	}

	if (!total_bytes || total_bytes > surf_size)
		return -EINVAL;
	if (upper_32_bits(dma + total_bytes - 1))
		return -EINVAL;

	if (!rga_mmu_walk_inside_table(0, u_rel, v_rel, stride,
				       (u32)full_w, (u32)full_h,
				       rga_info_chroma_xdiv(info), info->vdiv,
				       rga_info_pixel_bytes(info),
				       x, y, w, h, surf_size, &end))
		return -EINVAL;

	memset(frm, 0, sizeof(*frm));
	frm->pix.pixelformat = v4l2_fcc;
	frm->pix.width = (u32)full_w;
	frm->pix.height = (u32)full_h;
	frm->pix.field = V4L2_FIELD_NONE;
	frm->pix.colorspace = V4L2_COLORSPACE_DEFAULT;
	frm->pix.quantization = V4L2_QUANTIZATION_DEFAULT;
	frm->pix.num_planes = 1;
	frm->pix.plane_fmt[0].bytesperline = stride;
	frm->pix.plane_fmt[0].sizeimage = (u32)total_bytes;
	frm->crop.left = x;
	frm->crop.top = y;
	frm->crop.width = w;
	frm->crop.height = h;

	addrs->y_addr = dma;
	addrs->u_addr = dma + u_rel;
	addrs->v_addr = dma + v_rel;
	return 0;
}

static int rga_be_validate_drm(struct rockchip_rga *rga, struct twod_job *tj)
{
	struct rga_hwjob *hw = twod_job_priv(tj);
	struct drm_twod_blit_params_v2 bp = {};
	struct rga_ctx tmp_ctx = { .rga = rga };
	u32 want_in, want_out;
	int ret;

	if (!tj->state || !tj->surf[0] || !tj->surf[1])
		return -EINVAL;
	if (tj->state->size == sizeof(struct drm_twod_blit_params)) {
		const struct drm_twod_blit_params *v1 =
			twod_state_params(tj->state);

		if (v1->magic != DRM_TWOD_STATE_BLIT_MAGIC || v1->flags)
			return -EINVAL;
		bp.src_fourcc = v1->src_fourcc;
		bp.dst_fourcc = v1->dst_fourcc;
		bp.src_w = v1->src_w;
		bp.src_h = v1->src_h;
		bp.src_stride = v1->src_stride;
		bp.dst_w = v1->dst_w;
		bp.dst_h = v1->dst_h;
		bp.dst_stride = v1->dst_stride;
	} else if (tj->state->size == sizeof(bp)) {
		memcpy(&bp, twod_state_params(tj->state), sizeof(bp));
		if (bp.magic != DRM_TWOD_STATE_BLIT2_MAGIC || bp.flags)
			return -EINVAL;
	} else {
		return -EINVAL;
	}

	memset(&hw->drm_p, 0, sizeof(hw->drm_p));
	hw->drm_p.alpha = 255;

	ret = rga_drm_fill_frame(rga, &hw->drm_p.in, &hw->src_addrs,
				 twod_job_dma(tj, 0), tj->surf[0]->size,
				 bp.src_fourcc, bp.src_x, bp.src_y,
				 bp.src_w, bp.src_h, bp.src_stride,
				 bp.src_buf_h);
	if (ret)
		return ret;

	ret = rga_drm_fill_frame(rga, &hw->drm_p.out, &hw->dst_addrs,
				 twod_job_dma(tj, 1), tj->surf[1]->size,
				 bp.dst_fourcc, bp.dst_x, bp.dst_y,
				 bp.dst_w, bp.dst_h, bp.dst_stride,
				 bp.dst_buf_h);
	if (ret)
		return ret;

	want_in = hw->drm_p.in.pix.pixelformat;
	want_out = hw->drm_p.out.pix.pixelformat;
	tmp_ctx.in = hw->drm_p.in;
	tmp_ctx.out = hw->drm_p.out;
	hw->drm_p.in.fmt = rga->hw->adjust_and_map_format(&tmp_ctx,
							  &hw->drm_p.in.pix, true);
	tmp_ctx.in = hw->drm_p.in;
	hw->drm_p.out.fmt = rga->hw->adjust_and_map_format(&tmp_ctx,
							   &hw->drm_p.out.pix, false);
	if (!hw->drm_p.in.fmt || !hw->drm_p.out.fmt ||
	    hw->drm_p.in.pix.pixelformat != want_in ||
	    hw->drm_p.out.pix.pixelformat != want_out)
		return -EINVAL;

	return 0;
}

static int rga_be_validate(struct twod_engine *eng, struct twod_job *tj)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);
	struct rga_hwjob *hw = twod_job_priv(tj);
	const struct rga_params *p;
	struct rga_vb_buffer *rsrc, *rdst;
	const struct v4l2_format_info *src_info, *dst_info;
	struct rga_mmu_walk end;

	if (tj->from_drm)
		return rga_be_validate_drm(rga, tj);

	if (!tj->state || !tj->surf[RGA_SURF_SRC] || !tj->surf[RGA_SURF_DST])
		return -EINVAL;

	if (!hw->src || !hw->dst)
		return -EINVAL;

	p = twod_state_params(tj->state);
	if (!p->in.pix.pixelformat || !p->out.pix.pixelformat)
		return -EINVAL;

	rsrc = vb_to_rga(hw->src);
	rdst = vb_to_rga(hw->dst);

	/*
	 * The format, from the same source the buffer's plane offsets are computed
	 * with (get_plane_offset() in rga-buf.c), so this bound and the table the
	 * buffers were built with cannot disagree about where a chroma plane
	 * starts; the walk inside each plane in the units the corner addresses use
	 * (rga_info_chroma_xdiv(), rga_info_pixel_bytes()).
	 */
	src_info = v4l2_format_info(p->in.pix.pixelformat);
	dst_info = v4l2_format_info(p->out.pix.pixelformat);
	if (!src_info || !dst_info)
		return -EINVAL;

	if (!rga_mmu_walk_inside_table(hw->src_addrs.y_addr, hw->src_addrs.u_addr,
				       hw->src_addrs.v_addr,
				       p->in.pix.plane_fmt[0].bytesperline,
				       p->in.pix.width, p->in.pix.height,
				       rga_info_chroma_xdiv(src_info), src_info->vdiv,
				       rga_info_pixel_bytes(src_info),
				       p->in.crop.left, p->in.crop.top,
				       p->in.crop.width, p->in.crop.height,
				       (u64)rsrc->n_desc << PAGE_SHIFT, &end)) {
		dev_err_ratelimited(rga->dev,
				    "src crop %ux%u at (%d,%d) of a %ux%u %p4cc frame reaches Y%llu U%llu V%llu of a %zu-entry MMU table -- refused\n",
				    p->in.crop.width, p->in.crop.height,
				    p->in.crop.left, p->in.crop.top,
				    p->in.pix.width, p->in.pix.height,
				    &p->in.pix.pixelformat, end.y_off, end.u_off,
				    end.v_off, rsrc->n_desc);
		return -EINVAL;
	}

	if (!rga_mmu_walk_inside_table(hw->dst_addrs.y_addr, hw->dst_addrs.u_addr,
				       hw->dst_addrs.v_addr,
				       p->out.pix.plane_fmt[0].bytesperline,
				       p->out.pix.width, p->out.pix.height,
				       rga_info_chroma_xdiv(dst_info), dst_info->vdiv,
				       rga_info_pixel_bytes(dst_info),
				       p->out.crop.left, p->out.crop.top,
				       p->out.crop.width, p->out.crop.height,
				       (u64)rdst->n_desc << PAGE_SHIFT, &end)) {
		dev_err_ratelimited(rga->dev,
				    "dst crop %ux%u at (%d,%d) of a %ux%u %p4cc frame reaches Y%llu U%llu V%llu of a %zu-entry MMU table -- refused\n",
				    p->out.crop.width, p->out.crop.height,
				    p->out.crop.left, p->out.crop.top,
				    p->out.pix.width, p->out.pix.height,
				    &p->out.pix.pixelformat, end.y_off, end.u_off,
				    end.v_off, rdst->n_desc);
		return -EINVAL;
	}

	return 0;
}

static void rga_be_precommit_at(struct twod_engine *eng, struct twod_job *tj,
				unsigned int idx)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);
	struct rga_hwjob *hw = twod_job_priv(tj);

	if (tj->from_drm) {
		rga->hw->build(rga, idx, &hw->drm_p,
			       0, &hw->src_addrs, 0, &hw->dst_addrs);
		return;
	}

	rga->hw->build(rga, idx, twod_state_params(tj->state),
		       twod_job_dma(tj, RGA_SURF_SRC), &hw->src_addrs,
		       twod_job_dma(tj, RGA_SURF_DST), &hw->dst_addrs);
}

static void rga_be_kick_chain(struct twod_engine *eng, unsigned int n)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);

	rga->hw->kick_chain(rga, n);
}

static unsigned int rga_be_chain_progress(struct twod_engine *eng)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);

	return rga->hw->chain_progress(rga);
}

/*
 * The CRU lines alone, which are never the answer by themselves: two callers ask
 * the block whether it came down -- the core's reset hook below, whose answer
 * decides whether a fresh chain gets kicked, and remove, which is about to free
 * what the engine reads (rga_engine_stopped()).
 *
 * B277: the pulse lands only behind the PMU's bus-idle handshake. A CRU reset of a
 * master with AXI transactions in flight is what B263's silent boots died on: the
 * console stopped at the "chain timeout ... -- reset" line itself, and on this line
 * too.
 * Requesting idle first makes the NIU stop forwarding and drain what
 * is outstanding, so the reset meets a quiet bus.
 *
 * While the request is held the RGA's slave path is closed too, so nothing may read
 * its registers in that window: the interrupt is masked across it (rga_isr reads
 * RGA_INT), and the stop-proof read comes only after the release. When the bus will
 * not idle, the pulse is withheld and the caller gets the error: a dead engine
 * waits for rebind, and a wedged interconnect takes the machine. When there is no
 * handshake to make (-EOPNOTSUPP: not a Rockchip domain, or one with no idle
 * request), the lines are pulsed as before.
 *
 * On linux-6.18.y-lc the handshake alone did not stop the hang (7 of 9 boots died
 * against 7 of 15 without it). What ended it was rga_be_reset()'s protected soft
 * reset, which reaches this path only when the soft reset fails. It is kept
 * because the alternative, a pulse with no regard for the bus, is the one B263's
 * boots died on.
 *
 * Process context only: disable_irq() waits for a running handler, and the
 * handshake takes the PMU's mutex.
 */
static int rga_reset_lines(struct rockchip_rga *rga)
{
	unsigned int i;
	bool handshake;
	int ret;

	disable_irq(rga->irq);

	ret = rockchip_pmu_idle_request(rga->dev, true);
	handshake = ret != -EOPNOTSUPP;
	if (handshake && ret) {
		dev_err(rga->dev,
			"bus did not go idle (%d): reset withheld, engine is dead until rebind\n",
			ret);
		/* A request left asserted closes the bus path: put it back. */
		goto release;
	}

	for (i = 0; i < ARRAY_SIZE(rga->rst); i++) {
		reset_control_assert(rga->rst[i]);
		udelay(1);
		reset_control_deassert(rga->rst[i]);
	}
	ret = 0;
	if (!handshake)
		goto unmask;

release:
	if (rockchip_pmu_idle_request(rga->dev, false)) {
		/*
		 * The path stays closed, so a register read would hang the CPU that
		 * makes it: leave the interrupt masked, since rga_isr reads RGA_INT.
		 */
		dev_err(rga->dev,
			"bus did not leave idle: registers unreachable, interrupt left masked, engine is dead\n");
		rga->bus_closed = true;
		return -EIO;
	}
unmask:
	enable_irq(rga->irq);
	return ret;
}

/*
 * The stop proof, asked of the block itself, for a caller that cannot afford the
 * answer being wrong: RGA_CMD_BASE still carries the physical address of the
 * command buffer, so while the block says it is running it is a bus master reading
 * a page that may be about to go back to the allocator, or about to be rewritten
 * for a fresh chain. The clocks have to be up to read a register, so this takes a
 * runtime-PM reference of its own.
 *
 * Returns true when the engine is confirmed not running. When it cannot confirm
 * -- it cannot wake the block, or three resets do not clear the running bit -- it
 * returns false: a page leaked on one remove path is a visible bug, a page freed
 * under a running master is corruption.
 */
static bool rga_engine_stopped(struct rockchip_rga *rga)
{
	unsigned int tries = 0;
	int ret;

	/* B277: with the bus path left closed, the read below would hang this CPU. */
	if (rga->bus_closed) {
		v4l2_err(&rga->v4l2_dev,
			 "bus path closed by a failed idle release: cannot confirm the engine stopped\n");
		return false;
	}

	ret = pm_runtime_resume_and_get(rga->dev);
	if (ret < 0) {
		v4l2_warn(&rga->v4l2_dev,
			  "cannot wake the engine to confirm it stopped (%d)\n", ret);
		return false;
	}

	while (rga->hw->running(rga)) {
		if (tries == 3) {
			v4l2_err(&rga->v4l2_dev,
				 "engine still reports running after %u resets\n", tries);
			pm_runtime_put_sync(rga->dev);
			return false;
		}
		if (rga_reset_lines(rga)) {
			/* Withheld or unreleased: no further register read is safe to trust. */
			pm_runtime_put_sync(rga->dev);
			return false;
		}
		udelay(10);
		tries++;
	}

	pm_runtime_put_sync(rga->dev);
	return true;
}

/*
 * The core's reset hook, and the answer is a decision rather than a formality:
 * twod_chain_timeout() kicks a fresh chain the moment this returns 0, and a block
 * that still asserts SW_RGA_STA is a bus master still walking the command buffer.
 * So stop it, then ask, and say -EIO when the block will not come down: the core
 * then calls twod_engine_dead(), which holds the jobs' memory and tells the user
 * the engine is dead until rebind, instead of restarting into a running block.
 * Sleepable by contract -- every ops->reset call site is the watchdog's work or
 * twod_engine_shutdown(), both process context with no lock held.
 */
static int rga_be_reset(struct twod_engine *eng)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);
	int ret;

	/*
	 * Hold one runtime-PM reference across the stop-proof read, and give it back
	 * with _noidle (B274): rga_engine_stopped() drops its own with
	 * pm_runtime_put_sync(), and dropping the LAST one would idle-suspend the
	 * device in the middle of a teardown that only asked whether it is quiet.
	 */
	ret = pm_runtime_resume_and_get(rga->dev);
	if (ret < 0)
		return ret;

	/*
	 * The block's own protected soft reset first, as the BSP recovers a timed-out
	 * job (rga3/rga_job.c): it waits for the block's outstanding transactions,
	 * which a CRU pulse does not. Only a block it cannot stop goes on to the CRU
	 * lines, behind the bus-idle handshake.
	 */
	disable_irq(rga->irq);
	if (rga->hw->soft_reset(rga) && !rga->hw->running(rga)) {
		enable_irq(rga->irq);
		pm_runtime_put_noidle(rga->dev);
		return 0;
	}
	enable_irq(rga->irq);
	dev_err(rga->dev, "protected soft reset did not stop the engine: pulsing the CRU lines\n");

	/* A withheld or unreleased reset is -EIO, with no register read after it. */
	ret = rga_reset_lines(rga) ? -EIO : (rga_engine_stopped(rga) ? 0 : -EIO);

	pm_runtime_put_noidle(rga->dev);
	return ret;
}

/*
 * Mask the engine's interrupt and wait for a handler already in flight.
 * After the core's shutdown clears ops, an IRQ-side end that read them would
 * dereference NULL, and this module's text goes when the device's removal
 * returns. disable_irq() both masks and waits, which synchronize_irq() alone
 * does not: it waits for the running handler while new ones keep starting.
 */
static void rga_be_quiesce(struct twod_engine *eng)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);

	disable_irq(rga->irq);
}

/* The chain depth and caps come from the engine's rga_hw, copied in at probe */
static const struct twod_backend_ops rga_backend = {
	.job_priv_size = sizeof(struct rga_hwjob),
	/*
	 * Below RK3399's cpu-sleep exit latency (370 us), which otherwise
	 * delays the end of a long chain: measured on 6.18, 256x256 at 4
	 * queued read 126.2 us a job with the idle states on, 95.6 with
	 * them off.
	 */
	.busy_latency_us = 100,
	.validate = rga_be_validate,
	.precommit_at = rga_be_precommit_at,
	.kick_chain = rga_be_kick_chain,
	.chain_progress = rga_be_chain_progress,
	.reset = rga_be_reset,
	.quiesce = rga_be_quiesce,
};

static int rga3_be_validate(struct twod_engine *eng, struct twod_job *tj)
{
	struct rga_hwjob *hw = twod_job_priv(tj);

	if (!hw->ctx)
		return -EOPNOTSUPP;
	return 0;
}

static int rga3_be_precommit(struct twod_engine *eng, struct twod_job *tj)
{
	return 0;
}

static void rga3_be_commit(struct twod_engine *eng, struct twod_job *tj)
{
}

static void rga3_be_kick(struct twod_engine *eng, struct twod_job *tj)
{
}

static int rga3_be_reset(struct twod_engine *eng)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);
	int ret;

	ret = pm_runtime_resume_and_get(rga->dev);
	if (ret < 0)
		return ret;
	ret = (rga->hw->soft_reset && rga->hw->soft_reset(rga)) ? 0 : -ETIMEDOUT;
	pm_runtime_put_noidle(rga->dev);
	return ret;
}

/* RGA3 IRQ is IRQF_SHARED with IOMMU: synchronize without disable_irq() */
static void rga3_be_quiesce(struct twod_engine *eng)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);

	synchronize_irq(rga->irq);
}

static const struct twod_backend_ops rga3_backend = {
	.job_priv_size = sizeof(struct rga_hwjob),
	.validate = rga3_be_validate,
	.precommit = rga3_be_precommit,
	.commit = rga3_be_commit,
	.kick = rga3_be_kick,
	.reset = rga3_be_reset,
	.quiesce = rga3_be_quiesce,
};

static const struct v4l2_m2m_ops rga_m2m_ops = {
	.device_run = device_run,
};

static int
queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct rga_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &rga_qops;
	if (rga_has_internal_iommu(ctx->rga))
		src_vq->mem_ops = &vb2_dma_sg_memops;
	else
		src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->gfp_flags = __GFP_DMA32;
	src_vq->buf_struct_size = sizeof(struct rga_vb_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->rga->mutex;
	src_vq->dev = ctx->rga->v4l2_dev.dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &rga_qops;
	if (rga_has_internal_iommu(ctx->rga))
		dst_vq->mem_ops = &vb2_dma_sg_memops;
	else
		dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->gfp_flags = __GFP_DMA32;
	dst_vq->buf_struct_size = sizeof(struct rga_vb_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->rga->mutex;
	dst_vq->dev = ctx->rga->v4l2_dev.dev;
	/*
	 * The destination is written by the hardware alone; a client that only
	 * reads it with the CPU may skip the clean vb2 runs at queue time
	 * (V4L2_BUF_FLAG_NO_CACHE_CLEAN). The invalidate at done stays.
	 */
	dst_vq->allow_cache_hints = 1;

	return vb2_queue_init(dst_vq);
}

static int rga_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct rga_ctx *ctx = container_of(ctrl->handler, struct rga_ctx,
					   ctrl_handler);
	const struct rga_hw *hw = ctx->rga->hw;
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&ctx->rga->ctrl_lock, flags);
	switch (ctrl->id) {
	case V4L2_CID_HFLIP:
		ctx->hflip = ctrl->val;
		break;
	case V4L2_CID_VFLIP:
		ctx->vflip = ctrl->val;
		break;
	case V4L2_CID_ROTATE:
		if (vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)) &&
		    vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx))) {
			ret = rga_check_scaling(hw, &ctx->in.crop,
						&ctx->out.crop, ctrl->val);
			if (ret < 0)
				goto s_ctrl_done;
		}
		ctx->rotate = ctrl->val;
		break;
	case V4L2_CID_BG_COLOR:
		ctx->fill_color = ctrl->val;
		break;
	case V4L2_CID_ALPHA_COMPONENT:
		ctx->alpha = ctrl->val;
		break;
	}
	ctx->cmdbuf_dirty = true;

s_ctrl_done:
	spin_unlock_irqrestore(&ctx->rga->ctrl_lock, flags);
	return ret;
}

static const struct v4l2_ctrl_ops rga_ctrl_ops = {
	.s_ctrl = rga_s_ctrl,
};

static int rga_setup_ctrls(struct rga_ctx *ctx)
{
	struct rockchip_rga *rga = ctx->rga;

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, 5);

	if (rga->hw->features & RGA_FEATURE_FLIP) {
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &rga_ctrl_ops,
				  V4L2_CID_HFLIP, 0, 1, 1, 0);

		v4l2_ctrl_new_std(&ctx->ctrl_handler, &rga_ctrl_ops,
				  V4L2_CID_VFLIP, 0, 1, 1, 0);
	}

	if (rga->hw->features & RGA_FEATURE_ROTATE)
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &rga_ctrl_ops,
				  V4L2_CID_ROTATE, 0, 270, 90, 0);

	if (rga->hw->features & RGA_FEATURE_BG_COLOR)
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &rga_ctrl_ops,
				  V4L2_CID_BG_COLOR, 0, 0xffffffff, 1, 0);

	/*
	 * V4L2_CID_ALPHA_COMPONENT is registered HERE, by b559900e0fd03
	 * ("media: rockchip: rga: implement global alpha blending").  That
	 * commit's message says the control "was already registered but its
	 * value was never read"; that is wrong -- its own diff adds this call
	 * and bumps the handler hint from 4 to 5.  The message is immutable,
	 * so the correction lives here.
	 *
	 * The default of 255 is what keeps blending off unless userspace asks
	 * for it: rga-hw.c gates the whole ALPHA_CTRL0/1 block on
	 * ctx->alpha < 255, and ctx is kzalloc()'d (alpha 0), so the no-op
	 * default only holds because rga_open() runs
	 * v4l2_ctrl_handler_setup() afterwards and pushes 255 into ctx->alpha.
	 */
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &rga_ctrl_ops,
			  V4L2_CID_ALPHA_COMPONENT, 0, 255, 1, 255);

	if (ctx->ctrl_handler.error) {
		int err = ctx->ctrl_handler.error;

		v4l2_err(&rga->v4l2_dev, "%s failed\n", __func__);
		v4l2_ctrl_handler_free(&ctx->ctrl_handler);
		return err;
	}

	return 0;
}

static bool check_scaling_factor(const struct rga_hw *hw, u32 src_size,
				 u32 dst_size)
{
	if (src_size < dst_size)
		return src_size * hw->max_scaling_factor >= dst_size;
	else
		return dst_size * hw->max_scaling_factor >= src_size;
}

int rga_check_scaling(const struct rga_hw *hw, const struct v4l2_rect *crop_in,
		      const struct v4l2_rect *crop_out, u32 rotate)
{
	u32 scaled_width;
	u32 scaled_height;

	if (rotate == 90 || rotate == 270) {
		scaled_width = crop_out->height;
		scaled_height = crop_out->width;
	} else {
		scaled_width = crop_out->width;
		scaled_height = crop_out->height;
	}

	if (!check_scaling_factor(hw, crop_in->width, scaled_width))
		return -EINVAL;

	if (!check_scaling_factor(hw, crop_in->height, scaled_height))
		return -EINVAL;

	return 0;
}

struct rga_frame *rga_get_frame(struct rga_ctx *ctx, enum v4l2_buf_type type)
{
	if (V4L2_TYPE_IS_OUTPUT(type))
		return &ctx->in;
	if (V4L2_TYPE_IS_CAPTURE(type))
		return &ctx->out;
	return ERR_PTR(-EINVAL);
}

static int rga_open(struct file *file)
{
	struct rockchip_rga *rga = video_drvdata(file);
	struct rga_ctx *ctx = NULL;
	int ret = 0;
	u32 def_width = clamp(DEFAULT_WIDTH, rga->hw->min_width, rga->hw->max_width);
	u32 def_height = clamp(DEFAULT_HEIGHT, rga->hw->min_height, rga->hw->max_height);
	struct rga_frame def_frame = {
		.crop.left = 0,
		.crop.top = 0,
		.crop.width = def_width,
		.crop.height = def_height,
	};

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	mutex_init(&ctx->submit_lock);
	INIT_LIST_HEAD(&ctx->submit_list);
	INIT_WORK(&ctx->submit_work, rga_submit_work);

	if (rga_on_twod(rga)) {
		/* the context's queue: up to 4 of its jobs on the engine at once */
		ctx->queue = twod_queue_create(rga->eng, "rockchip-rga-v4l2", 4);
		if (IS_ERR(ctx->queue)) {
			ret = PTR_ERR(ctx->queue);
			goto rel_ctx;
		}
	} else {
		/* Create CMD buffer */
		ctx->cmdbuf_virt = dma_alloc_attrs(rga->dev, rga->hw->cmdbuf_size,
						   &ctx->cmdbuf_phy, GFP_KERNEL,
						   DMA_ATTR_WRITE_COMBINE);
		if (!ctx->cmdbuf_virt) {
			ret = -ENOMEM;
			goto rel_ctx;
		}
	}
	ctx->cmdbuf_dirty = true;

	ctx->rga = rga;
	/* Set default formats */
	ctx->in = def_frame;
	ctx->out = def_frame;

	ctx->in.fmt = rga->hw->adjust_and_map_format(ctx, &ctx->in.pix, true);
	v4l2_fill_pixfmt_mp_aligned(&ctx->in.pix, ctx->in.pix.pixelformat,
				    def_width, def_height, rga->hw->stride_alignment);
	ctx->out.fmt =
		rga->hw->adjust_and_map_format(ctx, &ctx->out.pix, false);
	v4l2_fill_pixfmt_mp_aligned(&ctx->out.pix, ctx->out.pix.pixelformat,
				    def_width, def_height, rga->hw->stride_alignment);

	if (mutex_lock_interruptible(&rga->mutex)) {
		ret = -ERESTARTSYS;
		goto rel_cmdbuf;
	}
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(rga->m2m_dev, ctx, &queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto unlock_mutex;
	}
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	v4l2_fh_add(&ctx->fh, file);

	rga_setup_ctrls(ctx);

	/* Write the default values to the ctx struct */
	v4l2_ctrl_handler_setup(&ctx->ctrl_handler);

	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	mutex_unlock(&rga->mutex);

	return 0;

unlock_mutex:
	mutex_unlock(&rga->mutex);
rel_cmdbuf:
	if (rga_on_twod(rga))
		twod_queue_destroy(ctx->queue);
	else
		dma_free_attrs(rga->dev, rga->hw->cmdbuf_size, ctx->cmdbuf_virt,
			       ctx->cmdbuf_phy, DMA_ATTR_WRITE_COMBINE);
rel_ctx:
	kfree(ctx);
	return ret;
}

static int rga_release(struct file *file)
{
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	struct rockchip_rga *rga = ctx->rga;

	mutex_lock(&rga->mutex);

	/* waits for the context's running job to end ... */
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	if (rga_on_twod(rga)) {
		rga_ctx_drain(ctx);
		/* ... and this for its credit, so no job of it is left on the engine */
		twod_queue_destroy(ctx->queue);
		if (ctx->last_job)
			twod_job_put(ctx->last_job);
		twod_state_put(ctx->state);
	}

	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);

	if (!rga_on_twod(rga))
		dma_free_attrs(rga->dev, rga->hw->cmdbuf_size, ctx->cmdbuf_virt,
			       ctx->cmdbuf_phy, DMA_ATTR_WRITE_COMBINE);

	kfree(ctx);

	mutex_unlock(&rga->mutex);

	return 0;
}

static const struct v4l2_file_operations rga_fops = {
	.owner = THIS_MODULE,
	.open = rga_open,
	.release = rga_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int
vidioc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct rockchip_rga *rga = video_drvdata(file);

	strscpy(cap->driver, RGA_NAME, sizeof(cap->driver));
	strscpy(cap->card, rga->hw->card_type, sizeof(cap->card));
	strscpy(cap->bus_info, "platform:rga", sizeof(cap->bus_info));

	return 0;
}

static int vidioc_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct rockchip_rga *rga = video_drvdata(file);
	int ret;

	ret = rga->hw->enum_format(f);
	if (ret != 0)
		return ret;

	if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return 0;

	/* allow changing the quantization and xfer func for YUV formats */
	if (v4l2_is_format_yuv(v4l2_format_info(f->pixelformat)))
		f->flags |= V4L2_FMT_FLAG_CSC_QUANTIZATION |
			    V4L2_FMT_FLAG_CSC_YCBCR_ENC;

	return 0;
}

static int vidioc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_fmt = &f->fmt.pix_mp;
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	struct rga_frame *frm;

	frm = rga_get_frame(ctx, f->type);
	if (IS_ERR(frm))
		return PTR_ERR(frm);

	*pix_fmt = frm->pix;
	pix_fmt->field = V4L2_FIELD_NONE;

	return 0;
}

static int vidioc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_fmt = &f->fmt.pix_mp;
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	const struct rga_hw *hw = ctx->rga->hw;
	struct v4l2_frmsize_stepwise frmsize = {
		.min_width = hw->min_width,
		.max_width = hw->max_width,
		.min_height = hw->min_height,
		.max_height = hw->max_height,
		.step_width = 1,
		.step_height = 1,
	};

	if (v4l2_is_format_yuv(v4l2_format_info(pix_fmt->pixelformat))) {
		frmsize.step_width = 2;
		frmsize.step_height = 2;
	}

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		const struct rga_frame *frm;

		frm = rga_get_frame(ctx, f->type);
		if (IS_ERR(frm))
			return PTR_ERR(frm);

		if (!(pix_fmt->flags & V4L2_PIX_FMT_FLAG_SET_CSC)) {
			pix_fmt->quantization = frm->pix.quantization;
			pix_fmt->ycbcr_enc = frm->pix.ycbcr_enc;
		}
		/* disallow values not announced in vidioc_enum_fmt */
		pix_fmt->colorspace = frm->pix.colorspace;
		pix_fmt->xfer_func = frm->pix.xfer_func;
	}

	hw->adjust_and_map_format(ctx, pix_fmt, V4L2_TYPE_IS_OUTPUT(f->type));

	v4l2_apply_frmsize_constraints(&pix_fmt->width, &pix_fmt->height, &frmsize);
	v4l2_fill_pixfmt_mp_aligned(pix_fmt, pix_fmt->pixelformat,
				    pix_fmt->width, pix_fmt->height, hw->stride_alignment);
	pix_fmt->field = V4L2_FIELD_NONE;

	return 0;
}

static int vidioc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_fmt = &f->fmt.pix_mp;
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	struct rockchip_rga *rga = ctx->rga;
	struct vb2_queue *vq;
	struct rga_frame *frm;
	int ret = 0;
	int i;

	/* Adjust all values accordingly to the hardware capabilities
	 * and chosen format.
	 */
	ret = vidioc_try_fmt(file, priv, f);
	if (ret)
		return ret;
	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq)) {
		v4l2_err(&rga->v4l2_dev, "queue (%d) bust\n", f->type);
		return -EBUSY;
	}
	frm = rga_get_frame(ctx, f->type);
	if (IS_ERR(frm))
		return PTR_ERR(frm);
	frm->fmt = rga->hw->adjust_and_map_format(ctx, pix_fmt,
						  V4L2_TYPE_IS_OUTPUT(f->type));

	/*
	 * Copy colorimetry from output to capture as required by the
	 * v4l2-compliance tests
	 */
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->out.pix.colorspace = pix_fmt->colorspace;
		ctx->out.pix.ycbcr_enc = pix_fmt->ycbcr_enc;
		ctx->out.pix.quantization = pix_fmt->quantization;
		ctx->out.pix.xfer_func = pix_fmt->xfer_func;
	}

	/* Reset crop settings */
	frm->crop.left = 0;
	frm->crop.top = 0;
	frm->crop.width = pix_fmt->width;
	frm->crop.height = pix_fmt->height;

	frm->pix = *pix_fmt;
	ctx->cmdbuf_dirty = true;

	/*
	 * The capture now carries the new source's colorimetry: let the
	 * engine answer it against that source, as TRY_FMT on the capture
	 * would (an RGA2 RGB -> YUV conversion is BT.601 whatever the
	 * source's colorspace implies).
	 */
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		rga->hw->adjust_and_map_format(ctx, &ctx->out.pix, false);

	v4l2_dbg(debug, 1, &rga->v4l2_dev,
		 "[%s] fmt - %p4cc %dx%d (stride %d)\n",
		  V4L2_TYPE_IS_OUTPUT(f->type) ? "OUTPUT" : "CAPTURE",
		  &pix_fmt->pixelformat, pix_fmt->width, pix_fmt->height,
		  pix_fmt->plane_fmt[0].bytesperline);

	for (i = 0; i < pix_fmt->num_planes; i++) {
		v4l2_dbg(debug, 1, &rga->v4l2_dev,
			 "plane[%d]: size %d, bytesperline %d\n",
			 i, pix_fmt->plane_fmt[i].sizeimage,
			 pix_fmt->plane_fmt[i].bytesperline);
	}

	return 0;
}

static int vidioc_g_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	struct rga_frame *f;
	bool use_frame = false;

	f = rga_get_frame(ctx, s->type);
	if (IS_ERR(f))
		return PTR_ERR(f);

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		if (!V4L2_TYPE_IS_CAPTURE(s->type))
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		if (!V4L2_TYPE_IS_OUTPUT(s->type))
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_COMPOSE:
		if (!V4L2_TYPE_IS_CAPTURE(s->type))
			return -EINVAL;
		use_frame = true;
		break;
	case V4L2_SEL_TGT_CROP:
		if (!V4L2_TYPE_IS_OUTPUT(s->type))
			return -EINVAL;
		use_frame = true;
		break;
	default:
		return -EINVAL;
	}

	if (use_frame) {
		s->r = f->crop;
	} else {
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = f->pix.width;
		s->r.height = f->pix.height;
	}

	return 0;
}

static int vidioc_s_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	struct rockchip_rga *rga = ctx->rga;
	struct rga_frame *f;
	unsigned long flags;

	f = rga_get_frame(ctx, s->type);
	if (IS_ERR(f))
		return PTR_ERR(f);

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
		/*
		 * COMPOSE target is only valid for capture buffer type, return
		 * error for output buffer type
		 */
		if (!V4L2_TYPE_IS_CAPTURE(s->type))
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_CROP:
		/*
		 * CROP target is only valid for output buffer type, return
		 * error for capture buffer type
		 */
		if (!V4L2_TYPE_IS_OUTPUT(s->type))
			return -EINVAL;
		break;
	/*
	 * bound and default crop/compose targets are invalid targets to
	 * try/set
	 */
	default:
		return -EINVAL;
	}

	if (s->r.top < 0 || s->r.left < 0) {
		v4l2_dbg(debug, 1, &rga->v4l2_dev,
			 "doesn't support negative values for top & left.\n");
		return -EINVAL;
	}

	/*
	 * The corner, checked on the side that cannot wrap. s->r.left is __s32 and
	 * s->r.width __u32, so `left + width` -- the shape this test used -- is
	 * computed in unsigned *after* the sign check above: left = 1 with
	 * width = 0xFFFFFFFF sums to 0, is not greater than the frame, passes every
	 * bound here (the hardware's min_width bounds only below), and the corner it
	 * describes is what the block's MMU is then indexed with. Each buffer gets
	 * its own page table sized to its own sizeimage (rga_frame_descriptors() in
	 * rga-buf.c), and the RGA MMU is given no table length --
	 * rga_cmd_set_src_addr(), rga_cmd_set_src1_addr() and rga_cmd_set_dst_addr()
	 * in rga-hw.c program the base and the enable bits only -- so an entry past
	 * the end of the table is read as a page address, and an offset the caller
	 * chose becomes the address the destination is written to.
	 *
	 * So the frame's own dimension is the only subtrahend, the caller's offset
	 * is compared against it before anything is added, and a selection with no
	 * columns or no lines is refused here rather than left to the width - 1
	 * arithmetic it would feed downstream.
	 */
	if (s->r.width < rga->hw->min_width || s->r.height < rga->hw->min_height ||
	    (__u32)s->r.left >= f->pix.width ||
	    s->r.width > f->pix.width - (__u32)s->r.left ||
	    (__u32)s->r.top >= f->pix.height ||
	    s->r.height > f->pix.height - (__u32)s->r.top) {
		v4l2_info(&rga->v4l2_dev,
			  "crop %ux%u at (%d,%d) is not inside a %ux%u frame -- refused\n",
			  s->r.width, s->r.height, s->r.left, s->r.top,
			  f->pix.width, f->pix.height);
		return -EINVAL;
	}

	if (vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)) &&
	    vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx))) {
		int ret = 0;

		if (V4L2_TYPE_IS_OUTPUT(s->type))
			ret = rga_check_scaling(rga->hw, &s->r, &ctx->out.crop,
						ctx->rotate);
		else
			ret = rga_check_scaling(rga->hw, &ctx->in.crop, &s->r,
						ctx->rotate);

		if (ret < 0)
			return ret;
	}

	/* under ctrl_lock: device_run may snapshot the parameters meanwhile */
	spin_lock_irqsave(&rga->ctrl_lock, flags);
	f->crop = s->r;
	ctx->cmdbuf_dirty = true;
	spin_unlock_irqrestore(&rga->ctrl_lock, flags);

	return 0;
}

static const struct v4l2_ioctl_ops rga_ioctl_ops = {
	.vidioc_querycap = vidioc_querycap,

	.vidioc_enum_fmt_vid_cap = vidioc_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = vidioc_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = vidioc_s_fmt,

	.vidioc_enum_fmt_vid_out = vidioc_enum_fmt,
	.vidioc_g_fmt_vid_out_mplane = vidioc_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = vidioc_try_fmt,
	.vidioc_s_fmt_vid_out_mplane = vidioc_s_fmt,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_g_selection = vidioc_g_selection,
	.vidioc_s_selection = vidioc_s_selection,
};

/*
 * The container that embeds struct v4l2_device is not devm-managed, and may not be.
 *
 * devres_release_all() frees it at detach -- device_unbind_cleanup -> release_nodes
 * -> kfree, which is the free stack a KASAN report of this defect printed verbatim,
 * called from unbind_store() -- while a process that opened /dev/video0 before the
 * unbind still holds the file. Its later close() reads vdev->v4l2_dev->mdev
 * (drivers/media/v4l2-core/v4l2-dev.c:466, inlined v4l2_device_supports_requests at
 * include/media/v4l2-device.h:252) out of that freed memory: slab-use-after-free,
 * read of 8 bytes 136 into a freed kmalloc-512, by the holder's own close(2).
 *
 * video_unregister_device() does not wait for open file handles: it clears
 * V4L2_FL_REGISTERED, wakes pollers and puts only the core's own reference, so
 * devm's cleanup runs whether or not the fd is still open. The video_device, on the
 * other hand, is refcounted per open (v4l2_open does video_get()), and its release
 * callback runs when the last one closes -- which is where this container belongs.
 * The core endorses exactly that: v4l2_device_release() documents that a driver with
 * no v4l2_device release callback "might free the v4l2_dev instance in the
 * video_device release callback below".
 */
static void rga_video_device_release(struct video_device *vfd)
{
	struct rockchip_rga *rga = video_get_drvdata(vfd);

	if (rga) {
		/*
		 * The m2m device goes here too, for the same reason as the container and with the same
		 * witness: v4l2_m2m_ctx_init() hangs the context off rga->m2m_dev at open (rga.c:734), and
		 * the fd's close calls v4l2_m2m_ctx_release() on it (rga.c:764) -- so the last close walks
		 * the context lists inside an object that v4l2_m2m_release() used to kfree from rga_remove(),
		 * entered before any fd had to be closed. KASAN saw it as a write of 4 bytes inside
		 * _raw_spin_lock_irqsave, taking a lock in freed memory: allocated by
		 * v4l2_m2m_init+0x6c/0x270 [v4l2_mem2mem], freed by v4l2_m2m_release+0x18/0x38.
		 *
		 * The core's own refcounting puts this call in the right place: v4l2_open() takes a
		 * video_get() per fd and v4l2_release() puts it only after fops->release has run, so by the
		 * time this function is entered every context's v4l2_m2m_ctx_release() is behind us -- which
		 * is exactly what rga_remove() could not arrange, since video_unregister_device() does not
		 * wait for open file handles.
		 */
		v4l2_m2m_release(rga->m2m_dev);
		rga->m2m_dev = NULL;
		v4l2_device_unregister(&rga->v4l2_dev);
	}
	video_device_release(vfd);
	kfree(rga);
}

static const struct video_device rga_videodev = {
	.name = "rockchip-rga",
	.fops = &rga_fops,
	.ioctl_ops = &rga_ioctl_ops,
	.minor = -1,
	.release = rga_video_device_release,
	.vfl_dir = VFL_DIR_M2M,
	.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING,
};

static int rga_parse_dt(struct rockchip_rga *rga)
{
	struct reset_control *core_rst, *axi_rst, *ahb_rst;
	int ret;

	core_rst = devm_reset_control_get(rga->dev, "core");
	if (IS_ERR(core_rst)) {
		dev_err(rga->dev, "failed to get core reset controller\n");
		return PTR_ERR(core_rst);
	}

	axi_rst = devm_reset_control_get(rga->dev, "axi");
	if (IS_ERR(axi_rst)) {
		dev_err(rga->dev, "failed to get axi reset controller\n");
		return PTR_ERR(axi_rst);
	}

	ahb_rst = devm_reset_control_get(rga->dev, "ahb");
	if (IS_ERR(ahb_rst)) {
		dev_err(rga->dev, "failed to get ahb reset controller\n");
		return PTR_ERR(ahb_rst);
	}

	reset_control_assert(core_rst);
	udelay(1);
	reset_control_deassert(core_rst);

	reset_control_assert(axi_rst);
	udelay(1);
	reset_control_deassert(axi_rst);

	reset_control_assert(ahb_rst);
	udelay(1);
	reset_control_deassert(ahb_rst);

	rga->rst[0] = core_rst;
	rga->rst[1] = axi_rst;
	rga->rst[2] = ahb_rst;

	ret = devm_clk_bulk_get_all(rga->dev, &rga->clks);
	if (ret < 0) {
		dev_err(rga->dev, "failed to get clocks\n");
		return ret;
	}
	rga->num_clks = ret;

	return 0;
}

/*
 * Some SoCs, like RK3588 have multiple identical RGA3 cores, but the
 * kernel is currently missing support for multi-core handling. Exposing
 * separate devices for each core to userspace is bad, since that does
 * not allow scheduling tasks properly (and creates ABI). With this workaround
 * the driver will only probe for the first core and early exit for the other
 * cores. Once the driver gains multi-core support, the same technique
 * for detecting the main core can be used to cluster all cores together.
 */
static int rga_disable_multicore(struct device *dev)
{
	struct device_node *node = NULL;
	const char *compatible;
	bool is_main_core;
	int ret;

	/* Intentionally ignores the fallback strings */
	ret = of_property_read_string(dev->of_node, "compatible", &compatible);
	if (ret)
		return ret;

	/* The first compatible and available node found is considered the main core */
	do {
		node = of_find_compatible_node(node, NULL, compatible);
		if (of_device_is_available(node))
			break;
	} while (node);

	if (!node)
		return -EINVAL;

	is_main_core = (dev->of_node == node);

	of_node_put(node);

	if (!is_main_core) {
		dev_info(dev, "missing multi-core support, ignoring this instance\n");
		return -ENODEV;
	}

	return 0;
}

static int rga_probe(struct platform_device *pdev)
{
	struct rockchip_rga *rga;
	struct video_device *vfd;
	int ret = 0;
	int irq;

	if (!pdev->dev.of_node)
		return -ENODEV;

	ret = rga_disable_multicore(&pdev->dev);
	if (ret)
		return ret;

	/*
	 * Not devm_kzalloc_obj(), unlike the rest of this probe: the v4l2 core
	 * dereferences rga->v4l2_dev.mdev from v4l2_release() on the last close(), and an
	 * unbind does not wait for open file handles -- devres frees the container at detach,
	 * so the close comes back to freed memory. KASAN named it exactly: a read of 8 bytes
	 * 136 into a freed 512-byte kmalloc-512 region, in the inlined
	 * v4l2_device_supports_requests() at include/media/v4l2-device.h:252. It is freed by
	 * rga_video_device_release() instead, once the last fd has gone.
	 */
	rga = kzalloc(sizeof(*rga), GFP_KERNEL);
	if (!rga)
		return -ENOMEM;

	rga->hw = of_device_get_match_data(&pdev->dev);
	if (!rga->hw)
		return dev_err_probe(&pdev->dev, -ENODEV, "failed to get match data\n");

	rga->dev = &pdev->dev;
	spin_lock_init(&rga->ctrl_lock);
	mutex_init(&rga->mutex);

	ret = rga_parse_dt(rga);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "Unable to parse OF data\n");
		goto err_put_clk;
	}

	pm_runtime_enable(rga->dev);

	if (rga_on_twod(rga)) {
		struct twod_caps caps = {
			.dispatch_class = TWOD_DISPATCH_ATOMIC_CHAIN,
			.mem_class = TWOD_MEM_ENGINE_MMU,
			.min_width = rga->hw->min_width,
			.min_height = rga->hw->min_height,
			.max_width = rga->hw->max_width,
			.max_height = rga->hw->max_height,
			.quantum_us = 1000,
			.max_rects = rga->hw->chain_depth,
		};

		/* the core owns the job on the engine: slot, runtime PM, watchdog, end */
		rga->be = rga_backend;
		rga->be.caps = &caps;
		rga->be.chain_depth = rga->hw->chain_depth;
		rga->eng = devm_twod_engine_create(&pdev->dev, RGA_NAME, &rga->be, rga);
		rga->be.caps = NULL;
		if (IS_ERR(rga->eng)) {
			ret = PTR_ERR(rga->eng);
			goto err_put_clk;
		}
	} else {
		struct twod_caps caps = {
			.dispatch_class = TWOD_DISPATCH_ATOMIC_SLOT,
			.mem_class = TWOD_MEM_IOMMU,
			.min_width = rga->hw->min_width,
			.min_height = rga->hw->min_height,
			.max_width = rga->hw->max_width,
			.max_height = rga->hw->max_height,
			.quantum_us = 1000,
			.max_rects = 1,
		};

		rga->be = rga3_backend;
		rga->be.caps = &caps;
		rga->eng = devm_twod_engine_create(&pdev->dev, rga->hw->card_type,
						   &rga->be, rga);
		rga->be.caps = NULL;
		if (IS_ERR(rga->eng)) {
			ret = PTR_ERR(rga->eng);
			goto err_put_clk;
		}
	}

	rga->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rga->regs)) {
		ret = PTR_ERR(rga->regs);
		goto err_put_clk;
	}

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto err_put_clk;
	}
	rga->irq = irq;

	ret = devm_request_irq(rga->dev, irq, rga_isr,
			       rga_has_internal_iommu(rga) ? 0 : IRQF_SHARED,
			       dev_name(rga->dev), rga);
	if (ret < 0) {
		dev_err(rga->dev, "failed to request irq\n");
		goto err_put_clk;
	}

	ret = dma_set_mask_and_coherent(rga->dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(rga->dev, "32-bit DMA not supported");
		goto err_put_clk;
	}

	/*
	 * The engine is given a page table, one MMU entry per page
	 * (fill_descriptors()), or behind an external IOMMU a base address;
	 * never a segment, so no segment is too long for it. Without this the
	 * DMA core assumes the 64 KiB default, and DMA-API debug reports every
	 * larger plane.
	 */
	dma_set_max_seg_size(rga->dev, UINT_MAX);

	ret = v4l2_device_register(&pdev->dev, &rga->v4l2_dev);
	if (ret)
		goto err_put_clk;
	vfd = video_device_alloc();
	if (!vfd) {
		v4l2_err(&rga->v4l2_dev, "Failed to allocate video device\n");
		ret = -ENOMEM;
		goto unreg_v4l2_dev;
	}
	*vfd = rga_videodev;
	vfd->lock = &rga->mutex;
	vfd->v4l2_dev = &rga->v4l2_dev;

	video_set_drvdata(vfd, rga);
	rga->vfd = vfd;

	platform_set_drvdata(pdev, rga);
	rga->m2m_dev = v4l2_m2m_init(&rga_m2m_ops);
	if (IS_ERR(rga->m2m_dev)) {
		v4l2_err(&rga->v4l2_dev, "Failed to init mem2mem device\n");
		ret = PTR_ERR(rga->m2m_dev);
		goto rel_vdev;
	}

	ret = pm_runtime_resume_and_get(rga->dev);
	if (ret < 0)
		goto rel_m2m;

	rga->hw->get_version(rga);

	v4l2_info(&rga->v4l2_dev, "HW Version: 0x%02x.%02x\n",
		  rga->version.major, rga->version.minor);

	pm_runtime_put(rga->dev);

	if (rga_on_twod(rga)) {
		/* the engine's command buffer: a page, the chain's commands */
		rga->cmdbuf_virt = dma_alloc_attrs(rga->dev, PAGE_SIZE,
						   &rga->cmdbuf_phy, GFP_KERNEL,
						   DMA_ATTR_WRITE_COMBINE);
		if (!rga->cmdbuf_virt) {
			ret = -ENOMEM;
			goto rel_m2m;
		}
	}

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_err(&rga->v4l2_dev, "Failed to register video device\n");
		goto free_dma;
	}

	if (rga->eng) {
		twod_engine_add_client(rga->eng, "drm");
		twod_engine_publish(rga->eng);
	}

	v4l2_info(&rga->v4l2_dev, "Registered %s as /dev/%s\n",
		  vfd->name, video_device_node_name(vfd));

	return 0;

free_dma:
	if (rga_on_twod(rga))
		dma_free_attrs(rga->dev, PAGE_SIZE, rga->cmdbuf_virt,
			       rga->cmdbuf_phy, DMA_ATTR_WRITE_COMBINE);
rel_m2m:
	v4l2_m2m_release(rga->m2m_dev);
rel_vdev:
	video_device_release(vfd);
unreg_v4l2_dev:
	v4l2_device_unregister(&rga->v4l2_dev);
err_put_clk:
	pm_runtime_disable(rga->dev);
	kfree(rga);

	return ret;
}

static void rga_remove(struct platform_device *pdev)
{
	struct rockchip_rga *rga = platform_get_drvdata(pdev);

	v4l2_info(&rga->v4l2_dev, "Removing\n");

	if (rga_on_twod(rga)) {
		/*
		 * Stop the core's watchdog before the command buffer and the
		 * interrupt go, so no timeout fires on a freed engine.
		 * (video_unregister_device() used to sit at the top of this function;
		 * it is the last thing remove() does now, at the bottom, for the
		 * reason given there.)
		 */
		/*
		 * Set before the drain, not after it: the ends signal fences, and a
		 * done hook calls v4l2_m2m_job_finish(), which queues device_run work
		 * again -- round 36 on the 6.18 line measured that worker submitting
		 * into an engine remove() had already freed.
		 */
		rga->going = true;

		twod_engine_shutdown(rga->eng);

		/*
		 * The framework's stopper, and it belongs on THIS side of the drain,
		 * which is the opposite of where it reads naturally:
		 * v4l2_m2m_suspend() waits for the context whose job is TRANS_RUNNING,
		 * and on a stalled chain only the drain's ends clear that flag. After
		 * the drain nothing is running, so it returns at once and leaves
		 * QUEUE_PAUSED set, which v4l2_m2m_try_run() honours before it calls
		 * device_run -- that is what makes a late caller impossible rather than
		 * merely refused.
		 */
		v4l2_m2m_suspend(rga->m2m_dev);

		/*
		 * Between the core's shutdown and the free: the block must be proved
		 * to have stopped, because RGA_CMD_BASE still points at this page and
		 * the device reads it. The drain's reset is not that proof: it touches
		 * no MMIO when it finds nothing on the engine. An unconfirmed stop
		 * leaks the page instead (rga_engine_stopped()). The outer reference
		 * keeps the inner put from idle-suspending the device (B274).
		 */
		if (pm_runtime_resume_and_get(rga->dev) == 0) {
			bool stopped = rga_engine_stopped(rga);

			pm_runtime_put_noidle(rga->dev);
			if (stopped)
				dma_free_attrs(rga->dev, PAGE_SIZE, rga->cmdbuf_virt,
					       rga->cmdbuf_phy, DMA_ATTR_WRITE_COMBINE);
			else
				v4l2_err(&rga->v4l2_dev,
					 "the command buffer is left allocated\n");
		} else {
			v4l2_warn(&rga->v4l2_dev,
				  "cannot wake the engine to confirm it stopped before freeing the command buffer: the page is left allocated\n");
		}
	} else if (rga->eng) {
		twod_engine_shutdown(rga->eng);
	}
	devm_free_irq(rga->dev, rga->irq, rga);

	pm_runtime_disable(rga->dev);

	/*
	 * Last, and not before any use of rga above: this is what lets the core drop
	 * the video_device, and once the last open file handle has gone, the release
	 * callback frees the container this function is still reading. Its former
	 * companion v4l2_device_unregister() moved into that callback with it, so that
	 * the v4l2_dev the core dereferences on close() stays valid until close() is
	 * done. See rga_video_device_release().
	 */
	video_unregister_device(rga->vfd);
}

static int rga_runtime_suspend(struct device *dev)
{
	struct rockchip_rga *rga = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(rga->num_clks, rga->clks);

	return 0;
}

static int rga_runtime_resume(struct device *dev)
{
	struct rockchip_rga *rga = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(rga->num_clks, rga->clks);
}

static const struct dev_pm_ops rga_pm = {
	RUNTIME_PM_OPS(rga_runtime_suspend, rga_runtime_resume, NULL)
};

static const struct of_device_id rockchip_rga_match[] = {
	{
		.compatible = "rockchip,rk3288-rga",
		.data = &rga2_hw,
	},
	{
		.compatible = "rockchip,rk3399-rga",
		.data = &rga2_hw,
	},
	{
		.compatible = "rockchip,rk3588-rga3",
		.data = &rga3_hw,
	},
	{},
};

MODULE_DEVICE_TABLE(of, rockchip_rga_match);

static struct platform_driver rga_pdrv = {
	.probe = rga_probe,
	.remove = rga_remove,
	.driver = {
		.name = RGA_NAME,
		.pm = pm_ptr(&rga_pm),
		.of_match_table = rockchip_rga_match,
	},
};

module_platform_driver(rga_pdrv);

MODULE_AUTHOR("Jacob Chen <jacob-chen@iotwrt.com>");
MODULE_DESCRIPTION("Rockchip Raster 2d Graphic Acceleration Unit");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
