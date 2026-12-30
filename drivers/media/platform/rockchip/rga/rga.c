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
#include <media/videobuf2-v4l2.h>
#include <soc/rockchip/pm_domains.h>

#include <drm/drm_fourcc.h>
#include <uapi/drm/twod_drm.h>
#include "rga-hw.h"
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

	v4l2_m2m_buf_copy_metadata(src, dst, true);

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
 * One job: the next buffer of each queue, taken off the m2m queues and
 * carried by the job; a state snapshotting the context's parameters (under
 * ctrl_lock, where the controls change them); the two buffers' surfaces and
 * plane offsets. It goes on the context's queue, which queues it on the
 * engine without waiting for it (the engine chains queued jobs). When the
 * m2m job finishes depends on where device_run runs:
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
static void device_run(void *prv)
{
	struct rga_ctx *ctx = prv;
	struct rockchip_rga *rga = ctx->rga;
	struct vb2_v4l2_buffer *src, *dst;
	struct rga_vb_buffer *rsrc, *rdst;
	struct rga_params params;
	struct rga_hwjob *hw;
	struct twod_job *tj;
	unsigned long flags;
	bool in_worker;
	int gen, ret;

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
	 * about to make impossible. rga_remove() sets this before the core's drain,
	 * so a completion the drain signals -- which queues this very work item --
	 * cannot reach the engine through here.
	 */
	if (rga->going) {
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(rga->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	/*
	 * The state is reused while no handler has written the parameters
	 * since it was taken; a write after the snapshot bumps the
	 * generation again, so the next job takes a new one.
	 */
	gen = atomic_read_acquire(&ctx->p_gen);
	if (!ctx->state || gen != ctx->state_gen) {
		struct twod_state *state;

		spin_lock_irqsave(&rga->ctrl_lock, flags);
		params = ctx->p;
		spin_unlock_irqrestore(&rga->ctrl_lock, flags);
		state = twod_state_create(rga->eng, &params, sizeof(params), GFP_KERNEL);
		if (IS_ERR(state)) {
			ret = PTR_ERR(state);
			goto refuse;
		}
		twod_state_put(ctx->state);
		ctx->state = state;
		ctx->state_gen = gen;
	}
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
	hw->src_off = rsrc->offset;
	hw->dst_off = rdst->offset;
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
 * job, whose finish follows its submit.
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

static irqreturn_t rga_isr(int irq, void *prv)
{
	struct rockchip_rga *rga = prv;
	unsigned int cur;
	int intr;

	intr = rga_read(rga, RGA_INT) & 0xf;

	rga_mod(rga, RGA_INT, intr << 4, 0xf << 4);

	/*
	 * B261 / D1 (R2-RM-7): an error or MMU fault ends the chain here.
	 * Mask all RGA interrupts immediately to prevent a faulting block from
	 * raising an interrupt storm (on slot7, RCU stalled for 190 s), then
	 * hand recovery to twod_core's process-context reset worker so
	 * rga_be_reset() (which runs rga_hw_soft_reset() + CRU fallback) never
	 * busy-waits in hard IRQ. The command the block was on is the failing
	 * one, so it does not count as finished.
	 */
	if (intr & (RGA_INT_ERROR_FLAG | RGA_INT_MMU_FLAG)) {
		cur = rga_hw_chain_progress(rga);
		rga_write(rga, RGA_INT, 0);
		dev_err_ratelimited(rga->dev, "%s interrupt after %u commands: scheduling reset\n",
				    intr & RGA_INT_ERROR_FLAG ? "bus error" : "MMU fault", cur);
		twod_engine_chain_error(rga->eng, cur ? cur - 1 : 0,
					(intr & RGA_INT_MMU_FLAG) ? -EFAULT : -EIO);
		return IRQ_HANDLED;
	}

	/* ALL_CMD_DONE: the chain ended; STATUS1 says how many commands finished */
	if (intr & RGA_INT_ALL_CMD_DONE_FLAG)
		twod_engine_chain_done(rga->eng, rga_hw_chain_progress(rga));

	return IRQ_HANDLED;
}

/*
 * The backend, in the
 * atomic-chain class: each queued job's command built at its index in the
 * command buffer (memory only), the chain started with one kick; reset
 * pulses the block's resets.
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
static struct rga_fmt *rga_fmt_find(u32 pixelformat, u32 type);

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

static int rga_drm_fill_frame(struct rga_frame *frm,
			      struct rga_addr_offset *off,
			      dma_addr_t dma, size_t surf_size,
			      u32 drm_fourcc, u32 x, u32 y, u32 w, u32 h,
			      u32 stride, u32 buf_h, u32 v4l2_type)
{
	u32 v4l2_fcc, bpp_bytes = 0;
	struct rga_fmt *fmt;
	struct rga_mmu_walk end;
	u64 full_w, full_h, y_bytes, u_rel = 0, v_rel = 0, total_bytes;

	if (w < MIN_WIDTH || w > MAX_WIDTH || h < MIN_HEIGHT || h > MAX_HEIGHT)
		return -EINVAL;
	full_w = (u64)x + w;
	full_h = buf_h ? (u64)buf_h : ((u64)y + h);
	if (full_w > MAX_WIDTH || full_h < (u64)y + h || full_h > MAX_HEIGHT)
		return -EINVAL;
	if (stride & 3)
		return -EINVAL;

	v4l2_fcc = rga_drm_fourcc_to_v4l2(drm_fourcc, &bpp_bytes);
	if (!v4l2_fcc)
		return -EINVAL;
	fmt = rga_fmt_find(v4l2_fcc, v4l2_type);
	if (!fmt)
		return -EINVAL;
	/* full_h is at most MAX_HEIGHT here: 32-bit division, which 32-bit ARM links */
	if ((fmt->x_div > 1 && ((x % fmt->x_div) || (w % fmt->x_div))) ||
	    (fmt->y_div > 1 && ((y % fmt->y_div) || (h % fmt->y_div) ||
				((u32)full_h % fmt->y_div))))
		return -EINVAL;
	if ((u64)stride < full_w * bpp_bytes)
		return -EINVAL;

	y_bytes = (u64)stride * full_h;
	if (fmt->uv_factor > 1) {
		u64 uv_plane = (u64)(stride / fmt->x_div) * ((u32)full_h / fmt->y_div);

		u_rel = y_bytes;
		if (fmt->x_div == 2) {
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
				       fmt->x_div, fmt->y_div,
				       rga_luma_pixel_width(fmt),
				       x, y, w, h, surf_size, &end))
		return -EINVAL;

	memset(frm, 0, sizeof(*frm));
	frm->width = (u32)full_w;
	frm->height = (u32)full_h;
	frm->stride = stride;
	frm->size = (u32)total_bytes;
	frm->fmt = fmt;
	frm->crop.left = x;
	frm->crop.top = y;
	frm->crop.width = w;
	frm->crop.height = h;
	frm->colorspace = V4L2_COLORSPACE_DEFAULT;
	frm->quantization = V4L2_QUANTIZATION_DEFAULT;

	off->y_off = (unsigned int)dma;
	off->u_off = (unsigned int)(dma + u_rel);
	off->v_off = (unsigned int)(dma + v_rel);
	return 0;
}

static int rga_be_validate_drm(struct twod_job *tj)
{
	struct rga_hwjob *hw = twod_job_priv(tj);
	struct drm_twod_blit_params_v2 bp = {};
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

	ret = rga_drm_fill_frame(&hw->drm_p.in, &hw->src_off,
				 twod_job_dma(tj, 0), tj->surf[0]->size,
				 bp.src_fourcc, bp.src_x, bp.src_y,
				 bp.src_w, bp.src_h, bp.src_stride,
				 bp.src_buf_h,
				 V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	return rga_drm_fill_frame(&hw->drm_p.out, &hw->dst_off,
				  twod_job_dma(tj, 1), tj->surf[1]->size,
				  bp.dst_fourcc, bp.dst_x, bp.dst_y,
				  bp.dst_w, bp.dst_h, bp.dst_stride,
				  bp.dst_buf_h,
				  V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
}

static int rga_be_validate(struct twod_engine *eng, struct twod_job *tj)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);
	struct rga_hwjob *hw = twod_job_priv(tj);
	const struct rga_params *p;
	struct rga_vb_buffer *rsrc, *rdst;
	struct rga_mmu_walk end;

	if (tj->from_drm)
		return rga_be_validate_drm(tj);

	if (!tj->state || !tj->surf[RGA_SURF_SRC] || !tj->surf[RGA_SURF_DST])
		return -EINVAL;

	if (!hw->src || !hw->dst)
		return -EINVAL;

	p = twod_state_params(tj->state);
	if (!p->in.fmt || !p->out.fmt)
		return -EINVAL;

	rsrc = vb_to_rga(hw->src);
	rdst = vb_to_rga(hw->dst);

	if (!rga_mmu_walk_inside_table(hw->src_off.y_off, hw->src_off.u_off,
				       hw->src_off.v_off, p->in.stride,
				       p->in.width, p->in.height,
				       p->in.fmt->x_div, p->in.fmt->y_div,
				       rga_luma_pixel_width(p->in.fmt),
				       p->in.crop.left, p->in.crop.top,
				       p->in.crop.width, p->in.crop.height,
				       (u64)rsrc->n_desc << PAGE_SHIFT, &end)) {
		dev_err_ratelimited(rga->dev,
				    "src crop %ux%u at (%d,%d) of a %ux%u %p4cc frame reaches Y%llu U%llu V%llu of a %zu-entry MMU table -- refused\n",
				    p->in.crop.width, p->in.crop.height,
				    p->in.crop.left, p->in.crop.top,
				    p->in.width, p->in.height,
				    &p->in.fmt->fourcc, end.y_off, end.u_off,
				    end.v_off, rsrc->n_desc);
		return -EINVAL;
	}

	if (!rga_mmu_walk_inside_table(hw->dst_off.y_off, hw->dst_off.u_off,
				       hw->dst_off.v_off, p->out.stride,
				       p->out.width, p->out.height,
				       p->out.fmt->x_div, p->out.fmt->y_div,
				       rga_luma_pixel_width(p->out.fmt),
				       p->out.crop.left, p->out.crop.top,
				       p->out.crop.width, p->out.crop.height,
				       (u64)rdst->n_desc << PAGE_SHIFT, &end)) {
		dev_err_ratelimited(rga->dev,
				    "dst crop %ux%u at (%d,%d) of a %ux%u %p4cc frame reaches Y%llu U%llu V%llu of a %zu-entry MMU table -- refused\n",
				    p->out.crop.width, p->out.crop.height,
				    p->out.crop.left, p->out.crop.top,
				    p->out.width, p->out.height,
				    &p->out.fmt->fourcc, end.y_off, end.u_off,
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
		rga_hw_build(rga, idx, &hw->drm_p,
			     0, &hw->src_off, 0, &hw->dst_off);
		return;
	}

	rga_hw_build(rga, idx, twod_state_params(tj->state),
		     twod_job_dma(tj, RGA_SURF_SRC), &hw->src_off,
		     twod_job_dma(tj, RGA_SURF_DST), &hw->dst_off);
}

static void rga_be_kick_chain(struct twod_engine *eng, unsigned int n)
{
	rga_hw_kick_chain(twod_engine_priv(eng), n);
}

static unsigned int rga_be_chain_progress(struct twod_engine *eng)
{
	return rga_hw_chain_progress(twod_engine_priv(eng));
}

/*
 * The CRU lines alone, which are never the answer by themselves: two callers ask
 * the block whether it came down -- the core's reset hook below, whose answer
 * decides whether a fresh chain gets kicked, and remove, which is about to free
 * what the engine reads (rga_engine_stopped()).
 *
 * B277: the pulse lands only behind the PMU's bus-idle handshake. A CRU reset of a
 * master with AXI transactions in flight is what B263's silent boots died on: on
 * slot7 the console stopped at the "chain timeout ... -- reset" line itself, and the
 * kernel answered SysRq neither then nor after, while the same boot had answered it
 * 22 s earlier. Requesting idle first makes the NIU stop forwarding and drain what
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
 * Unproven: the handshake did not stop the hang. Its efficacy run, with this as
 * the only reset path, died on 7 of 9 boots against 7 of 15 without it (Fisher
 * two-sided p = 0.21). Some boots died with the idle request failing and the
 * release failing after it. What ended the hang was rga_be_reset()'s protected
 * soft reset, which recovered every timeout in the 16 boots run on it since. This
 * path did not execute in those boots: the reset hook reaches it only when the
 * soft reset fails, and remove only when the block still reports running. A
 * candidate that sent refusing chains here ran it 40 times in 3 boots, with no
 * withheld reset, no failed release and no death, but one boot then stormed on
 * bus errors. It is kept because the alternative, a pulse with no regard for the
 * bus, is the one B263's boots died on.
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

static bool rga_engine_stopped(struct rockchip_rga *rga);

/*
 * The core's reset hook, and the answer is a decision rather than a formality:
 * twod_chain_timeout() kicks a fresh chain the moment this returns 0, and a block
 * that still asserts SW_RGA_STA is a bus master still walking the command buffer's
 * MMU tables -- RGA_CMD_BASE points at that page. Reporting stopped without asking
 * is what let one wedged chain become a boot full of "chain timeout after 0
 * finished" (the count is in the chaindrain card, per boot), and left the power
 * domain unable to idle afterwards: the PMU's idle status never rises while a
 * master inside the domain is running (pm-domains.c rockchip_pmu_domain_is_idle,
 * the poll that prints "failed to set idle on domain 'rga'").
 *
 * So pulse the lines, then ask, and say -EIO when the block will not come down:
 * the core then calls twod_engine_dead(), which holds the jobs' memory and tells
 * the user the engine is dead until rebind, instead of restarting into a running
 * block. Sleepable by contract -- every ops->reset call site is the watchdog's
 * work or twod_engine_shutdown(), both process context with no lock held.
 */
static int rga_be_reset(struct twod_engine *eng)
{
	struct rockchip_rga *rga = twod_engine_priv(eng);
	int ret;

	/*
	 * Hold one runtime-PM reference across the stop-proof read, and give it back
	 * with _noidle (B274). rga_engine_stopped() takes a reference of its own and
	 * drops it with pm_runtime_put_sync(), and dropping the LAST one asks the PM
	 * core to idle-suspend the device -- a question nobody is asking here. The
	 * teardown wants to know whether the block is quiet, not to put its power
	 * domain to sleep while the device is being unbound, and a block that is not
	 * quiet is still asserting as a bus master, which is the condition that keeps a
	 * domain from idling. With this reference held the inner drop lands on 1 and no
	 * idle is ever induced, so that wait leaves the teardown path entirely.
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
	if (rga_hw_soft_reset(rga) &&
	    !(rga_read(rga, RGA_STATUS1) & RGA_STATUS1_SW_RGA_STA)) {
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

static const struct twod_caps rga_caps = {
	.dispatch_class = TWOD_DISPATCH_ATOMIC_CHAIN,
	.mem_class = TWOD_MEM_ENGINE_MMU,
	.min_width = MIN_WIDTH,
	.min_height = MIN_HEIGHT,
	.max_width = MAX_WIDTH,
	.max_height = MAX_HEIGHT,
	.quantum_us = 1000,
	.max_rects = RGA_CHAIN_DEPTH,
};

static const struct twod_backend_ops rga_backend = {
	.caps = &rga_caps,
	.job_priv_size = sizeof(struct rga_hwjob),
	.chain_depth = RGA_CHAIN_DEPTH,
	/*
	 * Below RK3399's cpu-sleep exit latency (370 us), which otherwise
	 * delays the end of a long chain: measured, 256x256 at 4 queued
	 * read 126.2 us a job with the idle states on, 95.6 with them off.
	 */
	.busy_latency_us = 100,
	.validate = rga_be_validate,
	.precommit_at = rga_be_precommit_at,
	.kick_chain = rga_be_kick_chain,
	.chain_progress = rga_be_chain_progress,
	.reset = rga_be_reset,
	.quiesce = rga_be_quiesce,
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
	src_vq->mem_ops = &vb2_dma_sg_memops;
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
	dst_vq->mem_ops = &vb2_dma_sg_memops;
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
	unsigned long flags;

	spin_lock_irqsave(&ctx->rga->ctrl_lock, flags);
	switch (ctrl->id) {
	case V4L2_CID_HFLIP:
		ctx->p.hflip = ctrl->val;
		break;
	case V4L2_CID_VFLIP:
		ctx->p.vflip = ctrl->val;
		break;
	case V4L2_CID_ROTATE:
		ctx->p.rotate = ctrl->val;
		break;
	case V4L2_CID_BG_COLOR:
		ctx->p.fill_color = ctrl->val;
		break;
	case V4L2_CID_ALPHA_COMPONENT:
		ctx->p.alpha = ctrl->val;
		break;
	}
	rga_params_changed(ctx);
	spin_unlock_irqrestore(&ctx->rga->ctrl_lock, flags);
	return 0;
}

static const struct v4l2_ctrl_ops rga_ctrl_ops = {
	.s_ctrl = rga_s_ctrl,
};

static int rga_setup_ctrls(struct rga_ctx *ctx)
{
	struct rockchip_rga *rga = ctx->rga;

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, 5);

	v4l2_ctrl_new_std(&ctx->ctrl_handler, &rga_ctrl_ops,
			  V4L2_CID_HFLIP, 0, 1, 1, 0);

	v4l2_ctrl_new_std(&ctx->ctrl_handler, &rga_ctrl_ops,
			  V4L2_CID_VFLIP, 0, 1, 1, 0);

	v4l2_ctrl_new_std(&ctx->ctrl_handler, &rga_ctrl_ops,
			  V4L2_CID_ROTATE, 0, 270, 90, 0);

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
	 * ctx->p.alpha < 255, and ctx is kzalloc()'d (alpha 0), so the no-op
	 * default only holds because rga_open() runs
	 * v4l2_ctrl_handler_setup() afterwards and pushes 255 into ctx->p.alpha.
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

static struct rga_fmt formats[] = {
	{
		.fourcc = V4L2_PIX_FMT_ARGB32,
		.color_swap = RGA_COLOR_ALPHA_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR8888,
		.depth = 32,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_ABGR32,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR8888,
		.depth = 32,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_XBGR32,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_XBGR8888,
		.depth = 32,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_RGB24,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_RGB888,
		.depth = 24,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_BGR24,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_RGB888,
		.depth = 24,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
	},
	/*
	 * The 16-bit ARGB formats are not symmetric. With the same format and
	 * swap the engine WRITES A,R,G,B (ARGB444 / ARGB555) but READS R,G,B,A
	 * (RGBA444 / RGBA555), and no source swap value reads A,R,G,B (all eight
	 * measured on the RK3328). So each fourcc is offered on one queue only.
	 */
	{
		.fourcc = V4L2_PIX_FMT_ARGB444,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR4444,
		.depth = 16,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
		.dir = RGA_FMT_DST,
	},
	{
		.fourcc = V4L2_PIX_FMT_ARGB555,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR1555,
		.depth = 16,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
		.dir = RGA_FMT_DST,
	},
	{
		.fourcc = V4L2_PIX_FMT_RGBA444,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR4444,
		.depth = 16,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
		.dir = RGA_FMT_SRC,
	},
	{
		.fourcc = V4L2_PIX_FMT_RGBA555,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR1555,
		.depth = 16,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
		.dir = RGA_FMT_SRC,
	},
	{
		.fourcc = V4L2_PIX_FMT_RGB565,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_BGR565,
		.depth = 16,
		.uv_factor = 1,
		.y_div = 1,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV21,
		.color_swap = RGA_COLOR_UV_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420SP,
		.depth = 12,
		.uv_factor = 4,
		.y_div = 2,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV61,
		.color_swap = RGA_COLOR_UV_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV422SP,
		.depth = 16,
		.uv_factor = 2,
		.y_div = 1,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420SP,
		.depth = 12,
		.uv_factor = 4,
		.y_div = 2,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV12M,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420SP,
		.depth = 12,
		.uv_factor = 4,
		.y_div = 2,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV422SP,
		.depth = 16,
		.uv_factor = 2,
		.y_div = 1,
		.x_div = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV420,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420P,
		.depth = 12,
		.uv_factor = 4,
		.y_div = 2,
		.x_div = 2,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV422P,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV422P,
		.depth = 16,
		.uv_factor = 2,
		.y_div = 1,
		.x_div = 2,
	},
	{
		.fourcc = V4L2_PIX_FMT_YVU420,
		.color_swap = RGA_COLOR_UV_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420P,
		.depth = 12,
		.uv_factor = 4,
		.y_div = 2,
		.x_div = 2,
	},
};

#define NUM_FORMATS ARRAY_SIZE(formats)

static bool rga_fmt_dir_ok(const struct rga_fmt *fmt, u32 type)
{
	return !fmt->dir ||
	       (fmt->dir & (V4L2_TYPE_IS_OUTPUT(type) ? RGA_FMT_SRC : RGA_FMT_DST));
}

static struct rga_fmt *rga_fmt_find(u32 pixelformat, u32 type)
{
	unsigned int i;

	for (i = 0; i < NUM_FORMATS; i++) {
		if (formats[i].fourcc == pixelformat &&
		    rga_fmt_dir_ok(&formats[i], type))
			return &formats[i];
	}
	return NULL;
}

static struct rga_frame def_frame = {
	.width = DEFAULT_WIDTH,
	.height = DEFAULT_HEIGHT,
	.colorspace = V4L2_COLORSPACE_DEFAULT,
	.crop.left = 0,
	.crop.top = 0,
	.crop.width = DEFAULT_WIDTH,
	.crop.height = DEFAULT_HEIGHT,
	.fmt = &formats[0],
};

struct rga_frame *rga_get_frame(struct rga_ctx *ctx, enum v4l2_buf_type type)
{
	if (V4L2_TYPE_IS_OUTPUT(type))
		return &ctx->p.in;
	if (V4L2_TYPE_IS_CAPTURE(type))
		return &ctx->p.out;
	return ERR_PTR(-EINVAL);
}

/*
 * RGA2's RGA_SRC_VIR_INFO / RGA_DST_VIR_INFO vir_stride fields count in 4-byte
 * words (stride >> 2), so bytesperline must be 4-byte aligned (and for single-
 * plane planar YUV420/422 where chroma stride is y_stride / hdiv, aligned so
 * chroma stride is 4-byte aligned too -- matching upstream 7.4's
 * v4l2_fill_pixfmt_mp_aligned(..., 4), K99).
 */
static void rga_fill_pixfmt_mp(struct v4l2_pix_format_mplane *pixfmt,
			       u32 pixelformat, u32 width, u32 height)
{
	const struct v4l2_format_info *info;
	unsigned int i, align;

	v4l2_fill_pixfmt_mp(pixfmt, pixelformat, width, height);
	info = v4l2_format_info(pixelformat);
	if (!info)
		return;

	if (info->mem_planes == 1) {
		struct v4l2_plane_pix_format *plane = &pixfmt->plane_fmt[0];
		u32 bpl;

		align = 4;
		if (info->comp_planes > 1)
			align *= DIV_ROUND_UP(info->hdiv * info->bpp[0],
					      info->bpp[1]);
		bpl = ALIGN(plane->bytesperline, align);
		plane->bytesperline = bpl;
		plane->sizeimage = bpl * height;
		for (i = 1; i < info->comp_planes; i++) {
			u32 c_bpl = (bpl * info->bpp[i]) /
				    (info->hdiv * info->bpp[0]);
			u32 c_h = DIV_ROUND_UP(height, info->vdiv);

			plane->sizeimage += c_bpl * c_h;
		}
	} else {
		for (i = 0; i < info->comp_planes; i++) {
			struct v4l2_plane_pix_format *plane = &pixfmt->plane_fmt[i];
			u32 p_h = i ? DIV_ROUND_UP(height, info->vdiv) : height;

			plane->bytesperline = ALIGN(plane->bytesperline, 4);
			plane->sizeimage = plane->bytesperline * p_h;
		}
	}
}

static int rga_open(struct file *file)
{
	struct rockchip_rga *rga = video_drvdata(file);
	struct rga_ctx *ctx = NULL;
	int ret = 0;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->rga = rga;
	mutex_init(&ctx->submit_lock);
	INIT_LIST_HEAD(&ctx->submit_list);
	INIT_WORK(&ctx->submit_work, rga_submit_work);
	/* the context's queue: up to 4 of its jobs on the engine at once */
	ctx->queue = twod_queue_create(rga->eng, "rockchip-rga-v4l2", 4);
	if (IS_ERR(ctx->queue)) {
		ret = PTR_ERR(ctx->queue);
		kfree(ctx);
		return ret;
	}
	/* Set default formats */
	ctx->p.in = def_frame;
	ctx->p.out = def_frame;

	rga_fill_pixfmt_mp(&ctx->p.in.pix,
			   ctx->p.in.fmt->fourcc, ctx->p.out.width, ctx->p.out.height);
	rga_fill_pixfmt_mp(&ctx->p.out.pix,
			   ctx->p.out.fmt->fourcc, ctx->p.out.width, ctx->p.out.height);

	if (mutex_lock_interruptible(&rga->mutex)) {
		twod_queue_destroy(ctx->queue);
		kfree(ctx);
		return -ERESTARTSYS;
	}
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(rga->m2m_dev, ctx, &queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&rga->mutex);
		twod_queue_destroy(ctx->queue);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	v4l2_fh_add(&ctx->fh, file);

	rga_setup_ctrls(ctx);

	/* Write the default values to the ctx struct */
	v4l2_ctrl_handler_setup(&ctx->ctrl_handler);

	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	mutex_unlock(&rga->mutex);

	return 0;
}

static int rga_release(struct file *file)
{
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	struct rockchip_rga *rga = ctx->rga;

	mutex_lock(&rga->mutex);

	/* waits for the context's running job to end ... */
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	rga_ctx_drain(ctx);
	/* ... and this for its credit, so no job of it is left on the engine */
	twod_queue_destroy(ctx->queue);
	if (ctx->last_job)
		twod_job_put(ctx->last_job);
	twod_state_put(ctx->state);

	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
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
	strscpy(cap->driver, RGA_NAME, sizeof(cap->driver));
	strscpy(cap->card, "rockchip-rga", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:rga", sizeof(cap->bus_info));

	return 0;
}

static int vidioc_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct rga_fmt *fmt = NULL;
	unsigned int i, n = 0;

	for (i = 0; i < NUM_FORMATS; i++) {
		if (!rga_fmt_dir_ok(&formats[i], f->type))
			continue;
		if (n++ == f->index) {
			fmt = &formats[i];
			break;
		}
	}
	if (!fmt)
		return -EINVAL;
	f->pixelformat = fmt->fourcc;

	/* RGB -> YUV output can be limited or full range: let the client pick */
	if (V4L2_TYPE_IS_CAPTURE(f->type) && RGA_COLOR_FMT_IS_YUV(fmt->hw_format))
		f->flags |= V4L2_FMT_FLAG_CSC_QUANTIZATION;

	return 0;
}

static int vidioc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_fmt = &f->fmt.pix_mp;
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	struct vb2_queue *vq;
	struct rga_frame *frm;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (!vq)
		return -EINVAL;
	frm = rga_get_frame(ctx, f->type);
	if (IS_ERR(frm))
		return PTR_ERR(frm);

	rga_fill_pixfmt_mp(pix_fmt, frm->fmt->fourcc, frm->width, frm->height);

	pix_fmt->field = V4L2_FIELD_NONE;
	pix_fmt->colorspace = frm->colorspace;
	pix_fmt->quantization = frm->quantization;
	pix_fmt->ycbcr_enc = frm->pix.ycbcr_enc;
	pix_fmt->xfer_func = frm->pix.xfer_func;

	return 0;
}

static int vidioc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_fmt = &f->fmt.pix_mp;
	struct rga_fmt *fmt;

	fmt = rga_fmt_find(pix_fmt->pixelformat, f->type);
	if (!fmt)
		fmt = &formats[0];

	pix_fmt->width = clamp(pix_fmt->width,
			       (u32)MIN_WIDTH, (u32)MAX_WIDTH);
	pix_fmt->height = clamp(pix_fmt->height,
				(u32)MIN_HEIGHT, (u32)MAX_HEIGHT);

	rga_fill_pixfmt_mp(pix_fmt, fmt->fourcc, pix_fmt->width, pix_fmt->height);
	pix_fmt->field = V4L2_FIELD_NONE;

	/*
	 * A YUV capture format is limited range unless the client asks for full
	 * range (V4L2_PIX_FMT_FLAG_SET_CSC); rga_cmd_set_trans_info() programs
	 * the destination CSC to match.  Everything else keeps the default.
	 */
	if (V4L2_TYPE_IS_CAPTURE(f->type) && RGA_COLOR_FMT_IS_YUV(fmt->hw_format)) {
		struct rga_ctx *ctx = file_to_rga_ctx(file);

		if (RGA_COLOR_FMT_IS_YUV(ctx->p.in.fmt->hw_format))
			/* YUV -> YUV converts no colour: the source's range comes through */
			pix_fmt->quantization = ctx->p.in.quantization == V4L2_QUANTIZATION_FULL_RANGE ?
						V4L2_QUANTIZATION_FULL_RANGE : V4L2_QUANTIZATION_LIM_RANGE;
		else if (!(pix_fmt->flags & V4L2_PIX_FMT_FLAG_SET_CSC) ||
			 pix_fmt->quantization != V4L2_QUANTIZATION_FULL_RANGE)
			pix_fmt->quantization = V4L2_QUANTIZATION_LIM_RANGE;
		/*
		 * RGB -> YUV is always BT.601: see rga_cmd_set_trans_info().  The
		 * encoding says so too, so a SET_CSC request for BT.709 / BT.2020
		 * (or a colorspace whose default encoding is one) is not granted.
		 */
		if (RGA_COLOR_FMT_IS_RGB(ctx->p.in.fmt->hw_format)) {
			if (pix_fmt->colorspace == V4L2_COLORSPACE_REC709)
				pix_fmt->colorspace = V4L2_COLORSPACE_SMPTE170M;
			pix_fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
		}
	} else if (V4L2_TYPE_IS_OUTPUT(f->type) && RGA_COLOR_FMT_IS_YUV(fmt->hw_format)) {
		/*
		 * A YUV source is decoded in the range it is labelled with, except
		 * full-range BT.709, which the engine cannot decode: that is
		 * answered limited (rga_cmd_set_trans_info()).
		 */
		if (pix_fmt->quantization != V4L2_QUANTIZATION_FULL_RANGE ||
		    pix_fmt->colorspace == V4L2_COLORSPACE_REC709)
			pix_fmt->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	} else if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		/* An RGB source's colorimetry is the client's to state. */
		pix_fmt->flags &= ~V4L2_PIX_FMT_FLAG_SET_CSC;
	} else {
		struct rga_ctx *ctx = file_to_rga_ctx(file);

		/*
		 * An RGB capture carries the source's colorimetry: an RGB source
		 * passes through unconverted, and a YUV source keeps its primaries
		 * and transfer function but is written as full-range RGB.
		 */
		pix_fmt->colorspace = ctx->p.in.colorspace;
		pix_fmt->xfer_func = ctx->p.in.pix.xfer_func;
		pix_fmt->ycbcr_enc = ctx->p.in.pix.ycbcr_enc;
		pix_fmt->quantization = RGA_COLOR_FMT_IS_RGB(ctx->p.in.fmt->hw_format) ?
					ctx->p.in.quantization : V4L2_QUANTIZATION_DEFAULT;
		pix_fmt->flags &= ~V4L2_PIX_FMT_FLAG_SET_CSC;
	}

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
	frm->width = pix_fmt->width;
	frm->height = pix_fmt->height;
	frm->size = 0;
	for (i = 0; i < pix_fmt->num_planes; i++)
		frm->size += pix_fmt->plane_fmt[i].sizeimage;
	frm->fmt = rga_fmt_find(pix_fmt->pixelformat, f->type);
	frm->stride = pix_fmt->plane_fmt[0].bytesperline;
	frm->colorspace = pix_fmt->colorspace;
	frm->quantization = pix_fmt->quantization;

	/* Reset crop settings */
	frm->crop.left = 0;
	frm->crop.top = 0;
	frm->crop.width = frm->width;
	frm->crop.height = frm->height;

	frm->pix = *pix_fmt;

	/*
	 * An RGB source set after a YUV capture format: the conversion will be
	 * BT.601 (rga_cmd_set_trans_info()), so the capture says so.
	 */
	if (V4L2_TYPE_IS_OUTPUT(f->type) && RGA_COLOR_FMT_IS_RGB(frm->fmt->hw_format) &&
	    RGA_COLOR_FMT_IS_YUV(ctx->p.out.fmt->hw_format)) {
		if (ctx->p.out.colorspace == V4L2_COLORSPACE_REC709) {
			ctx->p.out.colorspace = V4L2_COLORSPACE_SMPTE170M;
			ctx->p.out.pix.colorspace = V4L2_COLORSPACE_SMPTE170M;
		}
		ctx->p.out.pix.ycbcr_enc = V4L2_YCBCR_ENC_601;
	}
	/* A YUV source set after a YUV capture format: its range comes through. */
	if (V4L2_TYPE_IS_OUTPUT(f->type) && RGA_COLOR_FMT_IS_YUV(frm->fmt->hw_format) &&
	    RGA_COLOR_FMT_IS_YUV(ctx->p.out.fmt->hw_format)) {
		ctx->p.out.quantization = frm->quantization;
		ctx->p.out.pix.quantization = frm->quantization;
	}
	/* Any source set before an RGB capture: the capture follows it, as TRY_FMT answers. */
	if (V4L2_TYPE_IS_OUTPUT(f->type) && RGA_COLOR_FMT_IS_RGB(ctx->p.out.fmt->hw_format)) {
		u32 quant = RGA_COLOR_FMT_IS_RGB(frm->fmt->hw_format) ?
			    frm->quantization : V4L2_QUANTIZATION_DEFAULT;

		ctx->p.out.colorspace = frm->colorspace;
		ctx->p.out.quantization = quant;
		ctx->p.out.pix.colorspace = frm->colorspace;
		ctx->p.out.pix.quantization = quant;
		ctx->p.out.pix.ycbcr_enc = pix_fmt->ycbcr_enc;
		ctx->p.out.pix.xfer_func = pix_fmt->xfer_func;
	}

	v4l2_dbg(debug, 1, &rga->v4l2_dev,
		 "[%s] fmt - %p4cc %dx%d (stride %d, sizeimage %d)\n",
		  V4L2_TYPE_IS_OUTPUT(f->type) ? "OUTPUT" : "CAPTURE",
		  &frm->fmt->fourcc, frm->width, frm->height,
		  frm->stride, frm->size);

	for (i = 0; i < pix_fmt->num_planes; i++) {
		v4l2_dbg(debug, 1, &rga->v4l2_dev,
			 "plane[%d]: size %d, bytesperline %d\n",
			 i, pix_fmt->plane_fmt[i].sizeimage,
			 pix_fmt->plane_fmt[i].bytesperline);
	}

	rga_params_changed(ctx);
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
		s->r.width = f->width;
		s->r.height = f->height;
	}

	return 0;
}

static int vidioc_s_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct rga_ctx *ctx = file_to_rga_ctx(file);
	struct rockchip_rga *rga = ctx->rga;
	struct rga_frame *f;
	int ret = 0;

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
	 * bound here (MIN_WIDTH bounds only below), and the corner it describes is
	 * what the block's MMU is then indexed with. Each buffer gets its own page
	 * table sized to its own sizeimage (rga_frame_descriptors() in rga-buf.c),
	 * and the RGA MMU is given no table length -- rga_cmd_set_src_addr(),
	 * rga_cmd_set_src1_addr() and rga_cmd_set_dst_addr() in rga-hw.c program the
	 * base and the enable bits only -- so an entry past the end of the table is
	 * read as a page address, and an offset the caller chose becomes the address
	 * the destination is written to.
	 *
	 * So the frame's own dimension is the only subtrahend, the caller's offset
	 * is compared against it before anything is added, and a selection with no
	 * columns or no lines is refused here rather than left to the width - 1
	 * arithmetic it would feed downstream.
	 */
	if (s->r.width < MIN_WIDTH || s->r.height < MIN_HEIGHT ||
	    (__u32)s->r.left >= f->width ||
	    s->r.width > f->width - (__u32)s->r.left ||
	    (__u32)s->r.top >= f->height ||
	    s->r.height > f->height - (__u32)s->r.top) {
		v4l2_info(&rga->v4l2_dev,
			  "crop %ux%u at (%d,%d) is not inside a %ux%u frame -- refused\n",
			  s->r.width, s->r.height, s->r.left, s->r.top,
			  f->width, f->height);
		return -EINVAL;
	}

	f->crop = s->r;
	rga_params_changed(ctx);

	return ret;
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

static int rga_probe(struct platform_device *pdev)
{
	struct rockchip_rga *rga;
	struct video_device *vfd;
	int ret = 0;
	int irq;

	if (!pdev->dev.of_node)
		return -ENODEV;

	rga = kzalloc(sizeof(*rga), GFP_KERNEL);
	if (!rga)
		return -ENOMEM;

	rga->dev = &pdev->dev;
	spin_lock_init(&rga->ctrl_lock);
	mutex_init(&rga->mutex);

	ret = rga_parse_dt(rga);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "Unable to parse OF data\n");
		goto err_put_clk;
	}

	pm_runtime_enable(rga->dev);

	/* the core owns the job on the engine: slot, runtime PM, watchdog, end */
	rga->eng = devm_twod_engine_create(&pdev->dev, RGA_NAME, &rga_backend, rga);
	if (IS_ERR(rga->eng)) {
		ret = PTR_ERR(rga->eng);
		goto err_put_clk;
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

	ret = devm_request_irq(rga->dev, irq, rga_isr, 0,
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
	 * (fill_descriptors()), never a segment, so no segment is too long for
	 * it. Without this the DMA core assumes the 64 KiB default, and DMA-API
	 * debug reports every larger plane.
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

	rga->version.major = (rga_read(rga, RGA_VERSION_INFO) >> 24) & 0xFF;
	rga->version.minor = (rga_read(rga, RGA_VERSION_INFO) >> 20) & 0x0F;

	v4l2_info(&rga->v4l2_dev, "HW Version: 0x%02x.%02x\n",
		  rga->version.major, rga->version.minor);

	pm_runtime_put(rga->dev);

	/* Create CMD buffer */
	rga->cmdbuf_virt = dma_alloc_attrs(rga->dev, PAGE_SIZE,
					   &rga->cmdbuf_phy, GFP_KERNEL,
					   DMA_ATTR_WRITE_COMBINE);
	if (!rga->cmdbuf_virt) {
		ret = -ENOMEM;
		goto rel_m2m;
	}

	def_frame.stride = (def_frame.width * def_frame.fmt->depth) >> 3;
	def_frame.size = def_frame.stride * def_frame.height;

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_err(&rga->v4l2_dev, "Failed to register video device\n");
		goto free_dma;
	}

	twod_engine_add_client(rga->eng, "drm");
	twod_engine_publish(rga->eng);

	v4l2_info(&rga->v4l2_dev, "Registered %s as /dev/%s\n",
		  vfd->name, video_device_node_name(vfd));

	return 0;

free_dma:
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

/*
 * The stop proof, asked of the block itself, for the one caller that cannot
 * afford the answer being wrong: RGA_CMD_BASE still carries the physical address
 * of the command buffer (rga_hw_kick_chain, rga-hw.c:482), so while the block
 * says it is running it is a bus master reading a page dma_free_attrs() is about
 * to hand back to the allocator. The core's shutdown drain resets, and the
 * watchdog's hook now asks as this does, but neither is guaranteed to have run:
 * the drain returns without touching MMIO when it finds nothing on the engine, and
 * the hook runs only when the watchdog fired. A block left running by anything the
 * core did not watch is still this caller's to prove stopped. The clocks have to be
 * up to read a register -- the last runtime reference
 * went with the busy period, and pm_runtime_disable() is still ahead of us -- so
 * this takes one of its own, the same shape probe() uses to read RGA_VERSION_INFO.
 *
 * Returns true when the engine is confirmed not running and the caller may free.
 * When it cannot confirm -- it cannot wake the block, or three resets do not
 * clear the running bit -- it returns false and the caller leaves the page
 * allocated: a page leaked on one remove path is a visible bug, a page freed
 * under a running master is corruption. Probe's error path needs no guard,
 * because it frees the buffer it allocated before any device could submit, and
 * RGA_CMD_BASE is written only by a kick.
 */
static bool rga_engine_stopped(struct rockchip_rga *rga)
{
	unsigned int status, tries = 0;
	int ret;

	/* B277: with the bus path left closed, the read below would hang this CPU. */
	if (rga->bus_closed) {
		v4l2_err(&rga->v4l2_dev,
			 "bus path closed by a failed idle release: cannot confirm the engine stopped, the command buffer is left allocated\n");
		return false;
	}

	ret = pm_runtime_resume_and_get(rga->dev);
	if (ret < 0) {
		v4l2_warn(&rga->v4l2_dev,
			 "cannot wake the engine to confirm it stopped (%d): the command buffer is left allocated\n",
			 ret);
		return false;
	}

	for (;;) {
		status = rga_read(rga, RGA_STATUS1);
		if (!(status & RGA_STATUS1_SW_RGA_STA))
			break;
		if (tries == 3) {
			v4l2_err(&rga->v4l2_dev,
				 "engine still reports running (RGA_STATUS1=0x%08x) after %u resets: the command buffer is left allocated\n",
				 status, tries);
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

static void rga_remove(struct platform_device *pdev)
{
	struct rockchip_rga *rga = platform_get_drvdata(pdev);

	v4l2_info(&rga->v4l2_dev, "Removing\n");

	/*
	 * Stop the core's watchdog before the command buffer and the
	 * interrupt go, so no timeout fires on a freed engine.
	 * (video_unregister_device() used to sit here; it is the last thing
	 * remove() does now, at the bottom, for the reason given there.)
	 */
	/*
	 * The client's run work is stopped before the drain, not after it: the ends
	 * below signal fences, and a done hook calls v4l2_m2m_job_finish(), which
	 * queues device_run work again -- round 36 measured that worker submitting
	 * into an engine remove() had already freed. going is the net for the window
	 * that remains until the framework's pause takes over, and it is read in
	 * device_run before anything of the engine is touched.
	 */
	rga->going = true;

	twod_engine_shutdown(rga->eng);

	/*
	 * The framework's stopper -- and it belongs on THIS side of the drain, which
	 * is the opposite of where it reads naturally. v4l2_m2m_suspend() waits for
	 * the context whose job is TRANS_RUNNING, and on a stalled chain only the
	 * drain's ends clear that flag: called before the drain it would wait on a
	 * block that is precisely not finishing, the unbind_never_returned shape this
	 * card already carries at B261. After the drain nothing is running, so it
	 * returns at once and leaves QUEUE_PAUSED set, which v4l2_m2m_try_run()
	 * honours before it calls device_run -- that is what makes a late caller
	 * impossible rather than merely refused. A driver cannot flush the run work
	 * itself: struct v4l2_m2m_dev is internal to v4l2-mem2mem.c.
	 */
	v4l2_m2m_suspend(rga->m2m_dev);

	/*
	 * Between the core's shutdown and the free: the block must be proved to have
	 * stopped, because RGA_CMD_BASE still points at this page and the device reads
	 * it. See rga_engine_stopped() for why the reset the drain already did is not
	 * the proof, and why an unconfirmed stop leaks the page instead.
	 */
	/*
	 * Same hold as rga_be_reset(): this second stop-proof read must not be the one
	 * that induces an idle-suspend (B274). The answer only decides whether the
	 * command buffer's page is safe to hand back, and nothing here wants the domain
	 * asleep -- pm_runtime_disable() is still a few lines ahead of us.
	 */
	if (pm_runtime_resume_and_get(rga->dev) == 0) {
		bool stopped = rga_engine_stopped(rga);

		pm_runtime_put_noidle(rga->dev);
		if (stopped)
			dma_free_attrs(rga->dev, PAGE_SIZE, rga->cmdbuf_virt,
				       rga->cmdbuf_phy, DMA_ATTR_WRITE_COMBINE);
	} else {
		v4l2_warn(&rga->v4l2_dev,
			 "cannot wake the engine to confirm it stopped before freeing the command buffer: the page is left allocated\n");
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

static int __maybe_unused rga_runtime_suspend(struct device *dev)
{
	struct rockchip_rga *rga = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(rga->num_clks, rga->clks);

	return 0;
}

static int __maybe_unused rga_runtime_resume(struct device *dev)
{
	struct rockchip_rga *rga = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(rga->num_clks, rga->clks);
}

/*
 * System sleep: the 2D core drains the
 * engine and powers it down before genpd takes the domain. Without this the
 * core went on starting chains under the suspend and its watchdog read
 * RGA_STATUS1 with PD_RGA off (RK3568, s2idle: a synchronous external abort
 * in rga_hw_chain_progress()).
 *
 * The m2m device is not paused. v4l2_m2m_suspend() waits for the running m2m
 * job, and one started in the application's QBUF runs until the hardware ends
 * it (device_run()), behind every frame queued before it: up to the whole
 * queue. A device_run in the meantime touches no register, and the core holds
 * what it submits until the resume.
 */
static int rga_suspend(struct device *dev)
{
	struct rockchip_rga *rga = dev_get_drvdata(dev);

	return twod_engine_suspend(rga->eng);
}

static int rga_resume(struct device *dev)
{
	struct rockchip_rga *rga = dev_get_drvdata(dev);

	return twod_engine_resume(rga->eng);
}

static const struct dev_pm_ops rga_pm = {
	SYSTEM_SLEEP_PM_OPS(rga_suspend, rga_resume)
	SET_RUNTIME_PM_OPS(rga_runtime_suspend,
			   rga_runtime_resume, NULL)
};

static const struct of_device_id rockchip_rga_match[] = {
	{
		.compatible = "rockchip,rk3288-rga",
	},
	{
		.compatible = "rockchip,rk3399-rga",
	},
	{},
};

MODULE_DEVICE_TABLE(of, rockchip_rga_match);

static struct platform_driver rga_pdrv = {
	.probe = rga_probe,
	.remove = rga_remove,
	.driver = {
		.name = RGA_NAME,
		.pm = &rga_pm,
		.of_match_table = rockchip_rga_match,
	},
};

module_platform_driver(rga_pdrv);

MODULE_AUTHOR("Jacob Chen <jacob-chen@iotwrt.com>");
MODULE_DESCRIPTION("Rockchip Raster 2d Graphic Acceleration Unit");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
