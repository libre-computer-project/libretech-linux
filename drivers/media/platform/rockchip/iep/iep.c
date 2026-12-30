// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rockchip Image Enhancement Processor (IEP) driver
 *
 * Copyright (C) 2020 Alex Bee <knaerzche@gmail.com>
 *
 * Based on Allwinner sun8i deinterlacer with scaler driver
 *  Copyright (C) 2019 Jernej Skrabec <jernej.skrabec@siol.net>
 *
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-dma-contig.h>
#include <linux/videodev2.h>

#include <drm/drm_fourcc.h>
#include <uapi/drm/twod_drm.h>
#include "iep-regs.h"
#include "iep.h"

static struct iep_fmt formats[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.color_swap = IEP_YUV_SWP_SP_UV,
		.hw_format = IEP_COLOR_FMT_YUV420,
		.depth = 12,
		.uv_factor = 4,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV21,
		.color_swap = IEP_YUV_SWP_SP_VU,
		.hw_format = IEP_COLOR_FMT_YUV420,
		.depth = 12,
		.uv_factor = 4,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.color_swap = IEP_YUV_SWP_SP_UV,
		.hw_format = IEP_COLOR_FMT_YUV422,
		.depth = 16,
		.uv_factor = 2,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV61,
		.color_swap = IEP_YUV_SWP_SP_VU,
		.hw_format = IEP_COLOR_FMT_YUV422,
		.depth = 16,
		.uv_factor = 2,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV420,
		.color_swap = IEP_YUV_SWP_P,
		.hw_format = IEP_COLOR_FMT_YUV420,
		.depth = 12,
		.uv_factor = 4,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV422P,
		.color_swap = IEP_YUV_SWP_P,
		.hw_format = IEP_COLOR_FMT_YUV422,
		.depth = 16,
		.uv_factor = 2,
	},
};

static struct iep_fmt *iep_fmt_find(struct v4l2_pix_format *pix_fmt)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(formats); i++) {
		if (formats[i].fourcc == pix_fmt->pixelformat)
			return &formats[i];
	}

	return NULL;
}

static bool iep_check_pix_format(u32 pixelformat)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(formats); i++)
		if (formats[i].fourcc == pixelformat)
			return true;

	return false;
}

static struct vb2_v4l2_buffer *iep_m2m_next_dst_buf(struct iep_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	/* application has set a dst sequence: take it as start point */
	if (ctx->dst_sequence == 0 && dst_buf->sequence > 0)
		ctx->dst_sequence = dst_buf->sequence;

	dst_buf->sequence = ctx->dst_sequence++;

	return dst_buf;
}

static void iep_hwjob_finish_bufs(struct iep_hwjob *hw, int status)
{
	struct iep_ctx *ctx = hw->ctx;
	enum vb2_buffer_state state =
		status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE;

	if (hw->dst0) {
		v4l2_m2m_buf_done(hw->dst0, state);
		hw->dst0 = NULL;
	}

	if (hw->dst1) {
		if (hw->drain && !status)
			hw->dst1->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_buf_done(hw->dst1, state);
		hw->dst1 = NULL;
	}

	if (hw->prev_src) {
		v4l2_m2m_buf_done(hw->prev_src, state);
		hw->prev_src = NULL;
	}

	if (hw->src) {
		if (status || hw->drain) {
			v4l2_m2m_buf_done(hw->src, state);
		} else {
			ctx->prev_src_buf = hw->src;
		}
		hw->src = NULL;
	}
}

static bool iep_frm_fmt_equal(const struct iep_frm_fmt *a,
			      const struct iep_frm_fmt *b)
{
	return a->hw_fmt == b->hw_fmt &&
	       a->pix.width == b->pix.width &&
	       a->pix.height == b->pix.height;
}

static void iep_setup_formats(struct rockchip_iep *iep,
			      const struct iep_frm_fmt *src_fmt,
			      const struct iep_frm_fmt *dst_fmt)
{
	if (iep->fmt_valid &&
	    iep_frm_fmt_equal(&iep->hw_src_fmt, src_fmt) &&
	    iep_frm_fmt_equal(&iep->hw_dst_fmt, dst_fmt))
		return;

	/* setup src dimensions */
	iep_write(iep, IEP_SRC_IMG_SIZE,
		  IEP_IMG_SIZE(src_fmt->pix.width, src_fmt->pix.height));

	/* setup dst dimensions */
	iep_write(iep, IEP_DST_IMG_SIZE,
		  IEP_IMG_SIZE(dst_fmt->pix.width, dst_fmt->pix.height));

	/* setup virtual width */
	iep_write(iep, IEP_VIR_IMG_WIDTH,
		  IEP_VIR_WIDTH(src_fmt->pix.width, dst_fmt->pix.width));

	/* setup src format */
	iep_shadow_mod(iep, IEP_CONFIG1, IEP_RAW_CONFIG1,
		       IEP_SRC_FMT_MASK | IEP_SRC_FMT_SWP_MASK(src_fmt->hw_fmt->hw_format),
		       IEP_SRC_FMT(src_fmt->hw_fmt->hw_format,
				   src_fmt->hw_fmt->color_swap));
	/* setup dst format */
	iep_shadow_mod(iep, IEP_CONFIG1, IEP_RAW_CONFIG1,
		       IEP_DST_FMT_MASK | IEP_DST_FMT_SWP_MASK(dst_fmt->hw_fmt->hw_format),
		       IEP_DST_FMT(dst_fmt->hw_fmt->hw_format,
				   dst_fmt->hw_fmt->color_swap));

	iep->hw_src_fmt = *src_fmt;
	iep->hw_dst_fmt = *dst_fmt;
	iep->fmt_valid = true;
}

static void iep_dein_init(struct rockchip_iep *iep)
{
	unsigned int i;

	/* values taken from BSP driver */
	iep_shadow_mod(iep, IEP_CONFIG0, IEP_RAW_CONFIG0,
		       (IEP_DEIN_EDGE_INTPOL_SMTH_EN |
		       IEP_DEIN_EDGE_INTPOL_RADIUS_MASK |
		       IEP_DEIN_HIGH_FREQ_EN |
		       IEP_DEIN_HIGH_FREQ_MASK),
		       (IEP_DEIN_EDGE_INTPOL_SMTH_EN |
		       IEP_DEIN_EDGE_INTPOL_RADIUS(3) |
		       IEP_DEIN_HIGH_FREQ_EN |
		       IEP_DEIN_HIGH_FREQ(64)));

	for (i = 0; i < ARRAY_SIZE(default_dein_motion_tbl); i++)
		iep_write(iep, default_dein_motion_tbl[i][0],
			  default_dein_motion_tbl[i][1]);
}

static void iep_init(struct rockchip_iep *iep)
{
	iep_write(iep, IEP_CONFIG0,
		  IEP_DEIN_MODE(IEP_DEIN_MODE_BYPASS) // |
		  //IEP_YUV_ENHNC_EN
	);

	/* TODO: B/S/C/H works
	 *  only in 1-frame-out modes
	iep_write(iep, IEP_ENH_YUV_CNFG_0,
		  YUV_BRIGHTNESS(0) |
		  YUV_CONTRAST(128) |
		  YUV_SATURATION(128));

	iep_write(iep, IEP_ENH_YUV_CNFG_1,
		  YUV_COS_HUE(255) |
		  YUV_SIN_HUE(255));

	iep_write(iep, IEP_ENH_YUV_CNFG_2,
		  YUV_VIDEO_MODE(VIDEO_MODE_NORMAL_VIDEO));

	*/

	/* reset frame counter */
	iep_write(iep, IEP_FRM_CNT, 0);
}

/* The core's end hook: atomic context, under the fence lock */
static void iep_job_done(struct twod_job *tj, int status)
{
	struct iep_hwjob *hw = twod_job_priv(tj);
	struct iep_ctx *ctx = hw->ctx;

	iep_hwjob_finish_bufs(hw, status);
	ctx->field_bff = ctx->field_order_bff;
	v4l2_m2m_job_finish(ctx->iep->m2m_dev, ctx->fh.m2m_ctx);
}

/*
 * Ordered deferred submit worker: drains jobs that
 * iep_device_run() could not submit immediately (-EAGAIN on a full queue).
 */
static void iep_submit_work(struct work_struct *work)
{
	struct iep_ctx *ctx = container_of(work, struct iep_ctx, submit_work);
	struct rockchip_iep *iep = ctx->iep;

	mutex_lock(&ctx->submit_lock);
	while (!list_empty(&ctx->submit_list)) {
		struct iep_hwjob *hw = list_first_entry(&ctx->submit_list,
							struct iep_hwjob,
							submit_node);
		struct twod_job *tj = hw->tj;
		int ret;

		list_del_init(&hw->submit_node);
		if (ctx->stopping) {
			mutex_unlock(&ctx->submit_lock);
			iep_hwjob_finish_bufs(hw, -ECANCELED);
			v4l2_m2m_job_finish(iep->m2m_dev, ctx->fh.m2m_ctx);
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
		iep_hwjob_finish_bufs(hw, ret);
		v4l2_m2m_job_finish(iep->m2m_dev, ctx->fh.m2m_ctx);
		twod_job_put(tj);
		mutex_lock(&ctx->submit_lock);
	}
	mutex_unlock(&ctx->submit_lock);
}

static void iep_device_run(void *priv)
{
	struct iep_ctx *ctx = priv;
	struct rockchip_iep *iep = ctx->iep;
	struct vb2_v4l2_buffer *src, *dst0 = NULL, *dst1;
	struct twod_job *tj;
	struct iep_hwjob *hw;
	unsigned int dein_mode;
	bool drain = false;
	int ret;

	if (ctx->draining && !v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) &&
	    ctx->prev_src_buf) {
		drain = true;
		src = ctx->prev_src_buf;
		ctx->prev_src_buf = NULL;
		ctx->draining = false;
		/* Emit the second field of the last held frame */
		dein_mode = ctx->field_bff ? IEP_DEIN_MODE_I2O1T : IEP_DEIN_MODE_I2O1B;
	} else {
		src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		if (ctx->prev_src_buf)
			dein_mode = IEP_DEIN_MODE_I4O2;
		else
			dein_mode = ctx->field_bff ? IEP_DEIN_MODE_I2O1B : IEP_DEIN_MODE_I2O1T;
	}

	if (IEP_DEIN_OUT_MODE_FRAMES(dein_mode) == IEP_DEIN_OUT_FRAMES_2) {
		dst0 = iep_m2m_next_dst_buf(ctx);
		v4l2_m2m_buf_copy_metadata(ctx->prev_src_buf, dst0, true);
		dst0 = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	}

	dst1 = iep_m2m_next_dst_buf(ctx);
	v4l2_m2m_buf_copy_metadata(src, dst1, true);
	dst1 = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (iep->going) {
		if (dst0)
			v4l2_m2m_buf_done(dst0, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(dst1, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(iep->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	tj = twod_job_alloc(ctx->queue, sizeof(*hw), GFP_KERNEL);
	if (!tj) {
		if (dst0)
			v4l2_m2m_buf_done(dst0, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(dst1, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(iep->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	hw = twod_job_priv(tj);
	hw->ctx = ctx;
	hw->tj = tj;
	INIT_LIST_HEAD(&hw->submit_node);
	hw->src = src;
	hw->prev_src = ctx->prev_src_buf;
	ctx->prev_src_buf = NULL;
	hw->dst0 = dst0;
	hw->dst1 = dst1;
	hw->src_dma = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	hw->prev_src_dma = hw->prev_src ?
		vb2_dma_contig_plane_dma_addr(&hw->prev_src->vb2_buf, 0) :
		hw->src_dma;
	hw->dst0_dma = dst0 ?
		vb2_dma_contig_plane_dma_addr(&dst0->vb2_buf, 0) : 0;
	hw->dst1_dma = vb2_dma_contig_plane_dma_addr(&dst1->vb2_buf, 0);
	hw->src_fmt = ctx->src_fmt;
	hw->dst_fmt = ctx->dst_fmt;
	hw->dein_mode = dein_mode;
	hw->field_bff = ctx->field_bff;
	hw->drain = drain;

	tj->client = ctx;
	tj->done = iep_job_done;

	mutex_lock(&ctx->submit_lock);
	if (ctx->stopping) {
		mutex_unlock(&ctx->submit_lock);
		iep_hwjob_finish_bufs(hw, -ECANCELED);
		v4l2_m2m_job_finish(iep->m2m_dev, ctx->fh.m2m_ctx);
		twod_job_put(tj);
		return;
	}
	if (!list_empty(&ctx->submit_list) || ctx->submit_in_flight) {
		list_add_tail(&hw->submit_node, &ctx->submit_list);
		schedule_work(&ctx->submit_work);
		mutex_unlock(&ctx->submit_lock);
		return;
	}
	ret = twod_job_submit_nowait(tj);
	if (ret == -EAGAIN) {
		list_add_tail(&hw->submit_node, &ctx->submit_list);
		schedule_work(&ctx->submit_work);
		mutex_unlock(&ctx->submit_lock);
		return;
	}
	if (!ret) {
		twod_job_put(ctx->last_job);
		ctx->last_job = tj;
	}
	mutex_unlock(&ctx->submit_lock);
	if (ret) {
		iep_hwjob_finish_bufs(hw, ret);
		v4l2_m2m_job_finish(iep->m2m_dev, ctx->fh.m2m_ctx);
		twod_job_put(tj);
	}
}

static int iep_job_ready(void *priv)
{
	struct iep_ctx *ctx = priv;

	if (ctx->draining && !v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) &&
	    ctx->prev_src_buf)
		return v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) >= 1;

	return v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) >= 2 &&
	       v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) >= 1;
}

static void iep_job_abort(void *priv)
{
	struct iep_ctx *ctx = priv;

	/* Will cancel the transaction in the next interrupt handler */
	ctx->job_abort = true;
}

static const struct v4l2_m2m_ops iep_m2m_ops = {
	.device_run	= iep_device_run,
	.job_ready	= iep_job_ready,
	.job_abort	= iep_job_abort,
};

static int iep_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct iep_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix_fmt;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		pix_fmt = &ctx->src_fmt.pix;
	else
		pix_fmt = &ctx->dst_fmt.pix;

	if (*nplanes) {
		if (sizes[0] < pix_fmt->sizeimage)
			return -EINVAL;
	} else {
		sizes[0] = pix_fmt->sizeimage;
		*nplanes = 1;
	}

	return 0;
}

static int iep_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct iep_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix_fmt;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		pix_fmt = &ctx->src_fmt.pix;
	else
		pix_fmt = &ctx->dst_fmt.pix;

	if (vb2_plane_size(vb, 0) < pix_fmt->sizeimage)
		return -EINVAL;

	/* set bytesused for capture buffers */
	if (!V4L2_TYPE_IS_OUTPUT(vq->type))
		vb2_set_plane_payload(vb, 0, pix_fmt->sizeimage);

	return 0;
}

static void iep_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct iep_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void iep_queue_cleanup(struct vb2_queue *vq, u32 state)
{
	struct iep_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	do {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		if (vbuf)
			v4l2_m2m_buf_done(vbuf, state);
	} while (vbuf);

	if (V4L2_TYPE_IS_OUTPUT(vq->type) && ctx->prev_src_buf) {
		v4l2_m2m_buf_done(ctx->prev_src_buf, state);
		ctx->prev_src_buf = NULL;
	}
}

static void iep_ctx_drain(struct iep_ctx *ctx)
{
	struct twod_job *last;

	mutex_lock(&ctx->submit_lock);
	ctx->stopping = true;
	mutex_unlock(&ctx->submit_lock);

	flush_work(&ctx->submit_work);

	mutex_lock(&ctx->submit_lock);
	last = ctx->last_job;
	ctx->last_job = NULL;
	mutex_unlock(&ctx->submit_lock);

	if (last) {
		dma_fence_wait(last->fence, false);
		twod_job_put(last);
	}
}

static int iep_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct iep_ctx *ctx = vb2_get_drv_priv(vq);

	mutex_lock(&ctx->submit_lock);
	ctx->stopping = false;
	mutex_unlock(&ctx->submit_lock);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->field_order_bff =
			ctx->src_fmt.pix.field == V4L2_FIELD_INTERLACED_BT;
		ctx->field_bff = ctx->field_order_bff;

		ctx->src_sequence = 0;
		ctx->dst_sequence = 0;

		ctx->prev_src_buf = NULL;
		ctx->job_abort = false;
		ctx->draining = false;
	}

	return 0;
}

static void iep_stop_streaming(struct vb2_queue *vq)
{
	struct iep_ctx *ctx = vb2_get_drv_priv(vq);

	ctx->draining = false;
	iep_ctx_drain(ctx);
	iep_queue_cleanup(vq, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops iep_qops = {
	.queue_setup		= iep_queue_setup,
	.buf_prepare		= iep_buf_prepare,
	.buf_queue		= iep_buf_queue,
	.start_streaming	= iep_start_streaming,
	.stop_streaming		= iep_stop_streaming,
};

static int iep_queue_init(void *priv, struct vb2_queue *src_vq,
			  struct vb2_queue *dst_vq)
{
	struct iep_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->dma_attrs = DMA_ATTR_ALLOC_SINGLE_PAGES |
			    DMA_ATTR_NO_KERNEL_MAPPING;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->min_queued_buffers = 1;
	src_vq->ops = &iep_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->iep->mutex;
	src_vq->dev = ctx->iep->v4l2_dev.dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->dma_attrs = DMA_ATTR_ALLOC_SINGLE_PAGES |
			    DMA_ATTR_NO_KERNEL_MAPPING;
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->min_queued_buffers = 2;
	dst_vq->ops = &iep_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->iep->mutex;
	dst_vq->dev = ctx->iep->v4l2_dev.dev;

	ret = vb2_queue_init(dst_vq);
	if (ret)
		return ret;

	return 0;
}

static void iep_prepare_format(struct v4l2_pix_format *pix_fmt)
{
	unsigned int height = pix_fmt->height;
	unsigned int width = pix_fmt->width;
	unsigned int sizeimage, bytesperline;

	struct iep_fmt *hw_fmt = iep_fmt_find(pix_fmt);

	if (!hw_fmt) {
		hw_fmt = &formats[0];
		pix_fmt->pixelformat = hw_fmt->fourcc;
	}

	width = ALIGN(clamp(width, IEP_MIN_WIDTH,
			    IEP_MAX_WIDTH), 16);
	height = ALIGN(clamp(height, IEP_MIN_HEIGHT,
			     IEP_MAX_HEIGHT), 16);

	bytesperline = FMT_IS_YUV(hw_fmt->hw_format)
		       ? width : (width * hw_fmt->depth) >> 3;

	sizeimage = height * (width * hw_fmt->depth) >> 3;

	pix_fmt->width = width;
	pix_fmt->height = height;
	pix_fmt->bytesperline = bytesperline;
	pix_fmt->sizeimage = sizeimage;
}

static int iep_open(struct file *file)
{
	struct rockchip_iep *iep = video_drvdata(file);
	struct iep_ctx *ctx = NULL;

	int ret;

	if (mutex_lock_interruptible(&iep->mutex))
		return -ERESTARTSYS;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		mutex_unlock(&iep->mutex);
		return -ENOMEM;
	}

	/* default output format */
	ctx->src_fmt.pix.pixelformat = formats[0].fourcc;
	ctx->src_fmt.pix.field = V4L2_FIELD_INTERLACED;
	ctx->src_fmt.pix.width = IEP_DEFAULT_WIDTH;
	ctx->src_fmt.pix.height = IEP_DEFAULT_HEIGHT;
	iep_prepare_format(&ctx->src_fmt.pix);
	ctx->src_fmt.hw_fmt = &formats[0];
	ctx->src_fmt.y_stride = IEP_Y_STRIDE(ctx->src_fmt.pix.width, ctx->src_fmt.pix.height);
	ctx->src_fmt.uv_stride = IEP_UV_STRIDE(ctx->src_fmt.pix.width, ctx->src_fmt.pix.height,
					       ctx->src_fmt.hw_fmt->uv_factor);

	/* default capture format */
	ctx->dst_fmt.pix.pixelformat = formats[0].fourcc;
	ctx->dst_fmt.pix.field = V4L2_FIELD_NONE;
	ctx->dst_fmt.pix.width = IEP_DEFAULT_WIDTH;
	ctx->dst_fmt.pix.height = IEP_DEFAULT_HEIGHT;
	iep_prepare_format(&ctx->dst_fmt.pix);
	ctx->dst_fmt.hw_fmt = &formats[0];
	ctx->dst_fmt.y_stride = IEP_Y_STRIDE(ctx->dst_fmt.pix.width, ctx->dst_fmt.pix.height);
	ctx->dst_fmt.uv_stride = IEP_UV_STRIDE(ctx->dst_fmt.pix.width, ctx->dst_fmt.pix.height,
					       ctx->dst_fmt.hw_fmt->uv_factor);
	/* ensure fmts are written to HW */
	ctx->fmt_changed = true;

	mutex_init(&ctx->submit_lock);
	INIT_LIST_HEAD(&ctx->submit_list);
	INIT_WORK(&ctx->submit_work, iep_submit_work);

	ctx->queue = twod_queue_create(iep->eng, IEP_NAME, 4);
	if (IS_ERR(ctx->queue)) {
		ret = PTR_ERR(ctx->queue);
		goto err_free;
	}

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->iep = iep;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(iep->m2m_dev, ctx,
					    &iep_queue_init);

	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_queue;
	}

	v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, true);
	v4l2_fh_add(&ctx->fh, file);

	mutex_unlock(&iep->mutex);

	return 0;

err_queue:
	twod_queue_destroy(ctx->queue);
err_free:
	mutex_destroy(&ctx->submit_lock);
	kfree(ctx);
	mutex_unlock(&iep->mutex);

	return ret;
}

static int iep_release(struct file *file)
{
	struct rockchip_iep *iep = video_drvdata(file);
	struct iep_ctx *ctx = container_of(file->private_data,
						   struct iep_ctx, fh);

	iep_ctx_drain(ctx);

	mutex_lock(&iep->mutex);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	twod_queue_destroy(ctx->queue);
	mutex_destroy(&ctx->submit_lock);
	kfree(ctx);

	mutex_unlock(&iep->mutex);
	return 0;
}

static const struct v4l2_file_operations iep_fops = {
	.owner		= THIS_MODULE,
	.open		= iep_open,
	.release	= iep_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static int iep_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, IEP_NAME, sizeof(cap->driver));
	strscpy(cap->card, IEP_NAME, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info),
		 "platform:%s", IEP_NAME);

	return 0;
}

static int iep_enum_fmt(struct file *file, void *priv,
			struct v4l2_fmtdesc *f)
{
	struct iep_fmt *fmt;

	if (f->index < ARRAY_SIZE(formats)) {
		fmt = &formats[f->index];
		f->pixelformat = fmt->fourcc;

		return 0;
	}

	return -EINVAL;
}

static int iep_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	if (!iep_check_pix_format(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;

	fsize->stepwise.min_width = IEP_MIN_WIDTH;
	fsize->stepwise.max_width = IEP_MAX_WIDTH;
	fsize->stepwise.step_width = 16;

	fsize->stepwise.min_height = IEP_MIN_HEIGHT;
	fsize->stepwise.max_height = IEP_MAX_HEIGHT;
	fsize->stepwise.step_height = 16;

	return 0;
}

static inline struct iep_ctx *iep_file2ctx(struct file *file)
{
	return container_of(file->private_data, struct iep_ctx, fh);
}

static int iep_g_fmt_vid_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct iep_ctx *ctx = iep_file2ctx(file);

	f->fmt.pix = ctx->dst_fmt.pix;

	return 0;
}

static int iep_g_fmt_vid_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct iep_ctx *ctx = iep_file2ctx(file);

	f->fmt.pix = ctx->src_fmt.pix;

	return 0;
}

static int iep_try_fmt_vid_cap(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	f->fmt.pix.field = V4L2_FIELD_NONE;
	iep_prepare_format(&f->fmt.pix);

	return 0;
}

static int iep_try_fmt_vid_out(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	if (f->fmt.pix.field != V4L2_FIELD_INTERLACED_TB &&
	    f->fmt.pix.field != V4L2_FIELD_INTERLACED_BT &&
	    f->fmt.pix.field != V4L2_FIELD_INTERLACED)
		f->fmt.pix.field = V4L2_FIELD_INTERLACED;

	iep_prepare_format(&f->fmt.pix);

	return 0;
}

static int iep_s_fmt_vid_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct iep_ctx *ctx = iep_file2ctx(file);
	struct vb2_queue *vq;

	int ret;

	ret = iep_try_fmt_vid_out(file, priv, f);
	if (ret)
		return ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	ctx->src_fmt.pix = f->fmt.pix;
	ctx->src_fmt.hw_fmt = iep_fmt_find(&f->fmt.pix);
	ctx->src_fmt.y_stride = IEP_Y_STRIDE(f->fmt.pix.width, f->fmt.pix.height);
	ctx->src_fmt.uv_stride = IEP_UV_STRIDE(f->fmt.pix.width, f->fmt.pix.height,
					       ctx->src_fmt.hw_fmt->uv_factor);

	/* Propagate colorspace information to capture. */
	ctx->dst_fmt.pix.colorspace = f->fmt.pix.colorspace;
	ctx->dst_fmt.pix.xfer_func = f->fmt.pix.xfer_func;
	ctx->dst_fmt.pix.ycbcr_enc = f->fmt.pix.ycbcr_enc;
	ctx->dst_fmt.pix.quantization = f->fmt.pix.quantization;

	/* scaling is not supported */
	ctx->dst_fmt.pix.width = f->fmt.pix.width;
	ctx->dst_fmt.pix.height = f->fmt.pix.height;
	ctx->dst_fmt.y_stride = IEP_Y_STRIDE(f->fmt.pix.width, f->fmt.pix.height);
	ctx->dst_fmt.uv_stride = IEP_UV_STRIDE(f->fmt.pix.width, f->fmt.pix.height,
					       ctx->dst_fmt.hw_fmt->uv_factor);

	ctx->fmt_changed = true;

	return 0;
}

static int iep_s_fmt_vid_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct iep_ctx *ctx = iep_file2ctx(file);
	struct vb2_queue *vq;
	int ret;

	ret = iep_try_fmt_vid_cap(file, priv, f);
	if (ret)
		return ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	/* scaling is not supported */
	f->fmt.pix.width = ctx->src_fmt.pix.width;
	f->fmt.pix.height = ctx->src_fmt.pix.height;

	ctx->dst_fmt.pix = f->fmt.pix;
	ctx->dst_fmt.hw_fmt = iep_fmt_find(&f->fmt.pix);

	ctx->dst_fmt.y_stride = IEP_Y_STRIDE(f->fmt.pix.width, f->fmt.pix.height);
	ctx->dst_fmt.uv_stride = IEP_UV_STRIDE(f->fmt.pix.width, f->fmt.pix.height,
					       ctx->dst_fmt.hw_fmt->uv_factor);

	ctx->fmt_changed = true;

	return 0;
}

static int iep_decoder_cmd(struct file *file, void *fh,
			   struct v4l2_decoder_cmd *dc)
{
	struct iep_ctx *ctx = iep_file2ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, fh, dc);
	if (ret < 0)
		return ret;

	switch (dc->cmd) {
	case V4L2_DEC_CMD_STOP:
		if (ctx->prev_src_buf ||
		    v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) ||
		    v4l2_m2m_get_curr_priv(ctx->iep->m2m_dev) == ctx) {
			ctx->draining = true;
			v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
		} else {
			v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		}
		break;
	case V4L2_DEC_CMD_START:
		ctx->draining = false;
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ioctl_ops iep_ioctl_ops = {
	.vidioc_querycap		= iep_querycap,

	.vidioc_enum_framesizes		= iep_enum_framesizes,

	.vidioc_enum_fmt_vid_cap	= iep_enum_fmt,
	.vidioc_g_fmt_vid_cap		= iep_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap		= iep_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap		= iep_s_fmt_vid_cap,

	.vidioc_enum_fmt_vid_out	= iep_enum_fmt,
	.vidioc_g_fmt_vid_out		= iep_g_fmt_vid_out,
	.vidioc_try_fmt_vid_out		= iep_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out		= iep_s_fmt_vid_out,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_try_decoder_cmd		= v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd		= iep_decoder_cmd,
};

static const struct video_device iep_video_device = {
	.name		= IEP_NAME,
	.vfl_dir	= VFL_DIR_M2M,
	.fops		= &iep_fops,
	.ioctl_ops	= &iep_ioctl_ops,
	.minor		= -1,
	.release	= video_device_release_empty,
	.device_caps	= V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
};

static int iep_parse_dt(struct rockchip_iep *iep)
{
	int ret = 0;

	iep->axi_clk = devm_clk_get(iep->dev, "axi");
	if (IS_ERR(iep->axi_clk)) {
		dev_err(iep->dev, "failed to get aclk clock\n");
		return PTR_ERR(iep->axi_clk);
	}

	iep->ahb_clk = devm_clk_get(iep->dev, "ahb");
	if (IS_ERR(iep->ahb_clk)) {
		dev_err(iep->dev, "failed to get hclk clock\n");
		return PTR_ERR(iep->ahb_clk);
	}

	ret = clk_set_rate(iep->axi_clk, 300000000);

	if (ret)
		dev_err(iep->dev, "failed to set axi clock rate to 300 MHz\n");

	return ret;
}

static u32 iep_drm_fourcc_to_v4l2(u32 drm_fourcc)
{
	switch (drm_fourcc) {
	case DRM_FORMAT_NV12:
		return V4L2_PIX_FMT_NV12;
	case DRM_FORMAT_NV21:
		return V4L2_PIX_FMT_NV21;
	case DRM_FORMAT_NV16:
		return V4L2_PIX_FMT_NV16;
	case DRM_FORMAT_NV61:
		return V4L2_PIX_FMT_NV61;
	case DRM_FORMAT_YUV420:
		return V4L2_PIX_FMT_YUV420;
	case DRM_FORMAT_YUV422:
		return V4L2_PIX_FMT_YUV422P;
	default:
		return 0;
	}
}

static int iep_drm_fill_fmt(struct iep_frm_fmt *frm, u32 drm_fourcc,
			    u32 w, u32 h, u32 stride, size_t surf_size)
{
	struct v4l2_pix_format pix = { 0 };
	struct iep_fmt *hw_fmt;
	u32 v4l2_fcc;
	u64 total_bytes;

	if (w < IEP_MIN_WIDTH || w > IEP_MAX_WIDTH ||
	    h < IEP_MIN_HEIGHT || h > IEP_MAX_HEIGHT)
		return -EINVAL;
	if ((w & 15) || (h & 15) || stride != w)
		return -EINVAL;

	v4l2_fcc = iep_drm_fourcc_to_v4l2(drm_fourcc);
	if (!v4l2_fcc)
		return -EINVAL;

	pix.pixelformat = v4l2_fcc;
	hw_fmt = iep_fmt_find(&pix);
	if (!hw_fmt)
		return -EINVAL;

	total_bytes = ((u64)w * h * hw_fmt->depth) >> 3;
	if (!total_bytes || total_bytes > surf_size)
		return -EINVAL;

	pix.width = w;
	pix.height = h;
	pix.bytesperline = w;
	pix.sizeimage = (u32)total_bytes;

	frm->hw_fmt = hw_fmt;
	frm->pix = pix;
	frm->y_stride = w * h;
	frm->uv_stride = frm->y_stride + frm->y_stride / hw_fmt->uv_factor;
	return 0;
}

static int iep_be_validate_drm(struct twod_job *tj)
{
	struct iep_hwjob *hw = twod_job_priv(tj);
	const struct drm_twod_blit_params *bp;
	int ret;

	if (!tj->state || !tj->surf[0] || !tj->surf[1])
		return -EINVAL;
	if (tj->state->size != sizeof(*bp))
		return -EINVAL;

	bp = twod_state_params(tj->state);
	if (bp->magic != DRM_TWOD_STATE_BLIT_MAGIC || bp->flags)
		return -EINVAL;
	if (bp->src_w != bp->dst_w || bp->src_h != bp->dst_h)
		return -EINVAL;

	ret = iep_drm_fill_fmt(&hw->src_fmt, bp->src_fourcc,
			       bp->src_w, bp->src_h, bp->src_stride,
			       tj->surf[0]->size);
	if (ret)
		return ret;

	ret = iep_drm_fill_fmt(&hw->dst_fmt, bp->dst_fourcc,
			       bp->dst_w, bp->dst_h, bp->dst_stride,
			       tj->surf[1]->size);
	if (ret)
		return ret;

	hw->dein_mode = IEP_DEIN_MODE_BYPASS;
	hw->field_bff = false;
	hw->src_dma = twod_job_dma(tj, 0);
	hw->prev_src_dma = hw->src_dma;
	hw->dst0_dma = twod_job_dma(tj, 1);
	hw->dst1_dma = hw->dst0_dma;
	return 0;
}

static int iep_be_validate(struct twod_engine *eng, struct twod_job *tj)
{
	struct iep_hwjob *hw = twod_job_priv(tj);

	if (tj->from_drm)
		return iep_be_validate_drm(tj);

	if (!hw->ctx || !hw->src_fmt.hw_fmt || !hw->dst_fmt.hw_fmt)
		return -EOPNOTSUPP;

	return 0;
}

static int iep_be_precommit(struct twod_engine *eng, struct twod_job *tj)
{
	return 0;
}

static void iep_be_commit(struct twod_engine *eng, struct twod_job *tj)
{
	struct rockchip_iep *iep = twod_engine_priv(eng);
	struct iep_hwjob *hw = twod_job_priv(tj);
	dma_addr_t addr;

	iep_setup_formats(iep, &hw->src_fmt, &hw->dst_fmt);

	iep_shadow_mod(iep, IEP_CONFIG0, IEP_RAW_CONFIG0,
		       IEP_DEIN_MODE_MASK, IEP_DEIN_MODE(hw->dein_mode));

	/* sync RAW_xxx registers with actual used */
	iep_write(iep, IEP_CONFIG_DONE, 1);

	/* setup src buff(s)/addresses */
	addr = hw->src_dma;
	iep_write(iep, IEP_DEIN_IN_IMG0_Y(hw->field_bff), addr);
	iep_write(iep, IEP_DEIN_IN_IMG0_CBCR(hw->field_bff),
		  addr + hw->src_fmt.y_stride);
	iep_write(iep, IEP_DEIN_IN_IMG0_CR(hw->field_bff),
		  addr + hw->src_fmt.uv_stride);

	if (IEP_DEIN_IN_MODE_FIELDS(hw->dein_mode) == IEP_DEIN_IN_FIELDS_4)
		addr = hw->prev_src_dma;

	iep_write(iep, IEP_DEIN_IN_IMG1_Y(hw->field_bff), addr);
	iep_write(iep, IEP_DEIN_IN_IMG1_CBCR(hw->field_bff),
		  addr + hw->src_fmt.y_stride);
	iep_write(iep, IEP_DEIN_IN_IMG1_CR(hw->field_bff),
		  addr + hw->src_fmt.uv_stride);

	/* setup dst buff(s)/addresses */
	addr = (IEP_DEIN_OUT_MODE_FRAMES(hw->dein_mode) == IEP_DEIN_OUT_FRAMES_2) ?
		hw->dst0_dma : hw->dst1_dma;
	iep_write(iep, IEP_DEIN_OUT_IMG0_Y(hw->field_bff), addr);
	iep_write(iep, IEP_DEIN_OUT_IMG0_CBCR(hw->field_bff),
		  addr + hw->dst_fmt.y_stride);
	iep_write(iep, IEP_DEIN_OUT_IMG0_CR(hw->field_bff),
		  addr + hw->dst_fmt.uv_stride);

	addr = hw->dst1_dma;
	iep_write(iep, IEP_DEIN_OUT_IMG1_Y(hw->field_bff), addr);
	iep_write(iep, IEP_DEIN_OUT_IMG1_CBCR(hw->field_bff),
		  addr + hw->dst_fmt.y_stride);
	iep_write(iep, IEP_DEIN_OUT_IMG1_CR(hw->field_bff),
		  addr + hw->dst_fmt.uv_stride);
}

static void iep_be_kick(struct twod_engine *eng, struct twod_job *tj)
{
	struct rockchip_iep *iep = twod_engine_priv(eng);

	iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_EN, IEP_INT_FRAME_DONE_EN);
	iep_write(iep, IEP_FRM_START, 1);
}

static int iep_be_retire(struct twod_engine *eng)
{
	struct rockchip_iep *iep = twod_engine_priv(eng);
	u32 irq_st = iep_read(iep, IEP_INT);
	u32 hw_st = iep_read(iep, IEP_STATUS);

	if (irq_st & IEP_INT_FRAME_DONE) {
		iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_EN, 0);
		iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_CLR,
			IEP_INT_FRAME_DONE_CLR);
		return 1;
	}

	if (hw_st == 0)
		return -EIO;

	return 0;
}

static int iep_be_reset(struct twod_engine *eng)
{
	struct rockchip_iep *iep = twod_engine_priv(eng);
	u32 val;
	int ret;

	iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_EN, 0);
	iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_CLR, IEP_INT_FRAME_DONE_CLR);

	iep_write(iep, IEP_SRST, 1);
	udelay(10);

	ret = readl_poll_timeout(iep->regs + IEP_STATUS, val, val == 0,
				 100, IEP_TIMEOUT);
	if (ret) {
		dev_err(iep->dev, "IEP reset timeout: status=0x%x\n", val);
		return ret;
	}

	iep_init(iep);
	iep_dein_init(iep);
	iep->fmt_valid = false;

	return 0;
}

/*
 * IRQ is shared with the IOMMU: mask at the engine (never disable_irq())
 * and synchronize_irq() so no handler enters twod_core after shutdown.
 */
static void iep_be_quiesce(struct twod_engine *eng)
{
	struct rockchip_iep *iep = twod_engine_priv(eng);

	if (pm_runtime_resume_and_get(iep->dev) == 0) {
		iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_EN, 0);
		iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_CLR,
			IEP_INT_FRAME_DONE_CLR);
		pm_runtime_put_noidle(iep->dev);
	}
	synchronize_irq(iep->irq);
}

static const struct twod_caps iep_caps = {
	.dispatch_class = TWOD_DISPATCH_ATOMIC_SLOT,
	.mem_class = TWOD_MEM_IOMMU,
	.min_width = IEP_MIN_WIDTH,
	.min_height = IEP_MIN_HEIGHT,
	.max_width = IEP_MAX_WIDTH,
	.max_height = IEP_MAX_HEIGHT,
	.quantum_us = 1000,
	.max_rects = 1,
};

static const struct twod_backend_ops iep_backend = {
	.caps = &iep_caps,
	.job_priv_size = sizeof(struct iep_hwjob),
	.validate = iep_be_validate,
	.precommit = iep_be_precommit,
	.commit = iep_be_commit,
	.kick = iep_be_kick,
	.retire = iep_be_retire,
	.reset = iep_be_reset,
	.quiesce = iep_be_quiesce,
};

static irqreturn_t iep_isr(int irq, void *prv)
{
	struct rockchip_iep *iep = prv;
	u32 val;

	/*
	 * The irq is shared with the iommu. If the runtime-pm state of the
	 * iep-device is disabled or the interrupt status doesn't match the
	 * expected mask the irq has been targeted to the iommu.
	 */
	if (!pm_runtime_active(iep->dev) ||
	    !(iep_read(iep, IEP_INT) & IEP_INT_MASK))
		return IRQ_NONE;

	/* disable interrupt - will be re-enabled at next iep_be_kick */
	iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_EN, 0);
	iep_mod(iep, IEP_INT, IEP_INT_FRAME_DONE_CLR, IEP_INT_FRAME_DONE_CLR);

	/* wait for all status regs to show "idle" (atomic: hardirq context) */
	if (readl_poll_timeout_atomic(iep->regs + IEP_STATUS, val,
				      val == 0, 10, 500)) {
		dev_err_ratelimited(iep->dev,
				    "Failed to wait for job to finish: status: 0x%x\n",
				    val);
		return IRQ_HANDLED;
	}

	twod_engine_job_done(iep->eng);

	return IRQ_HANDLED;
}

static int iep_probe(struct platform_device *pdev)
{
	struct rockchip_iep *iep;
	struct video_device *vfd;
	struct resource *res;
	int ret = 0;
	int irq;

	if (!pdev->dev.of_node)
		return -ENODEV;

	iep = devm_kzalloc(&pdev->dev, sizeof(*iep), GFP_KERNEL);
	if (!iep)
		return -ENOMEM;

	platform_set_drvdata(pdev, iep);
	iep->dev = &pdev->dev;
	iep->vfd = iep_video_device;

	ret = iep_parse_dt(iep);
	if (ret)
		dev_err(&pdev->dev, "Unable to parse OF data\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);

	iep->regs = devm_ioremap_resource(iep->dev, res);
	if (IS_ERR(iep->regs))
		return PTR_ERR(iep->regs);

	ret = dma_set_coherent_mask(&pdev->dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(&pdev->dev, "Could not set DMA coherent mask.\n");
		return ret;
	}

	vb2_dma_contig_set_max_seg_size(&pdev->dev, DMA_BIT_MASK(32));

	pm_runtime_set_autosuspend_delay(iep->dev, 100);
	pm_runtime_use_autosuspend(iep->dev);
	pm_runtime_enable(iep->dev);

	iep->eng = devm_twod_engine_create(&pdev->dev, IEP_NAME, &iep_backend, iep);
	if (IS_ERR(iep->eng)) {
		ret = PTR_ERR(iep->eng);
		goto err_put_clk;
	}

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto err_put_clk;
	}
	iep->irq = irq;

	/*
	 * IRQ is shared with IOMMU: do not call twod_engine_set_irq(),
	 * because disable_irq() across reset would mask the IOMMU IRQ.
	 */
	ret = devm_request_irq(iep->dev, irq, iep_isr, IRQF_SHARED,
			       dev_name(iep->dev), iep);
	if (ret < 0) {
		dev_err(iep->dev, "failed to request irq\n");
		goto err_put_clk;
	}

	mutex_init(&iep->mutex);

	ret = v4l2_device_register(&pdev->dev, &iep->v4l2_dev);
	if (ret) {
		dev_err(iep->dev, "Failed to register V4L2 device\n");
		goto err_put_clk;
	}

	vfd = &iep->vfd;
	vfd->lock = &iep->mutex;
	vfd->v4l2_dev = &iep->v4l2_dev;

	snprintf(vfd->name, sizeof(vfd->name), "%s",
		 iep_video_device.name);

	video_set_drvdata(vfd, iep);

	iep->m2m_dev = v4l2_m2m_init(&iep_m2m_ops);
	if (IS_ERR(iep->m2m_dev)) {
		v4l2_err(&iep->v4l2_dev,
			 "Failed to initialize V4L2 M2M device\n");
		ret = PTR_ERR(iep->m2m_dev);
		goto err_v4l2;
	}

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, 0);
	if (ret) {
		v4l2_err(&iep->v4l2_dev, "Failed to register video device\n");
		goto err_m2m;
	}

	twod_engine_add_client(iep->eng, "drm");
	twod_engine_publish(iep->eng);

	v4l2_info(&iep->v4l2_dev,
		  "Device %s registered as /dev/video%d\n", vfd->name, vfd->num);

	return 0;

err_m2m:
	v4l2_m2m_release(iep->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&iep->v4l2_dev);
err_put_clk:
	pm_runtime_dont_use_autosuspend(iep->dev);
	pm_runtime_disable(iep->dev);

	return ret;
}

static void iep_remove(struct platform_device *pdev)
{
	struct rockchip_iep *iep = platform_get_drvdata(pdev);

	iep->going = true;
	twod_engine_shutdown(iep->eng);
	v4l2_m2m_suspend(iep->m2m_dev);

	pm_runtime_dont_use_autosuspend(iep->dev);
	pm_runtime_disable(iep->dev);

	v4l2_m2m_release(iep->m2m_dev);
	video_unregister_device(&iep->vfd);
	v4l2_device_unregister(&iep->v4l2_dev);
}

static int __maybe_unused iep_runtime_suspend(struct device *dev)
{
	struct rockchip_iep *iep = dev_get_drvdata(dev);

	iep->fmt_valid = false;
	clk_disable_unprepare(iep->ahb_clk);
	clk_disable_unprepare(iep->axi_clk);

	return 0;
}

static int __maybe_unused iep_runtime_resume(struct device *dev)
{
	struct rockchip_iep *iep;
	int ret = 0;

	iep = dev_get_drvdata(dev);

	ret = clk_prepare_enable(iep->axi_clk);
	if (ret) {
		dev_err(iep->dev, "Cannot enable axi clock: %d\n", ret);
		return ret;
	}

	ret = clk_prepare_enable(iep->ahb_clk);
	if (ret) {
		dev_err(iep->dev, "Cannot enable ahb clock: %d\n", ret);
		goto err_disable_axi_clk;
	}

	iep_init(iep);
	iep_dein_init(iep);
	iep->fmt_valid = false;

	return ret;

err_disable_axi_clk:
	clk_disable_unprepare(iep->axi_clk);
	return ret;
}

/*
 * System sleep: pm_runtime_force_suspend()
 * alone powered the block down with the 2D core still starting jobs on it.
 * Now the m2m device pauses, the core drains the engine and powers it down.
 */
static int __maybe_unused iep_suspend(struct device *dev)
{
	struct rockchip_iep *iep = dev_get_drvdata(dev);
	int ret;

	v4l2_m2m_suspend(iep->m2m_dev);
	ret = twod_engine_suspend(iep->eng);
	if (ret)
		v4l2_m2m_resume(iep->m2m_dev);
	return ret;
}

static int __maybe_unused iep_resume(struct device *dev)
{
	struct rockchip_iep *iep = dev_get_drvdata(dev);
	int ret;

	ret = twod_engine_resume(iep->eng);
	v4l2_m2m_resume(iep->m2m_dev);
	return ret;
}

static const struct dev_pm_ops iep_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(iep_suspend, iep_resume)
	SET_RUNTIME_PM_OPS(iep_runtime_suspend,
			   iep_runtime_resume, NULL)
};

static const struct of_device_id rockchip_iep_match[] = {
	{
		.compatible = "rockchip,rk3228-iep",
	},
	{},
};

MODULE_DEVICE_TABLE(of, rockchip_iep_match);

static struct platform_driver iep_pdrv = {
	.probe = iep_probe,
	.remove = iep_remove,
	.driver = {
		.name = IEP_NAME,
		.pm = &iep_pm_ops,
		.of_match_table = rockchip_iep_match,
	},
};

module_platform_driver(iep_pdrv);

MODULE_AUTHOR("Alex Bee <knaerzche@gmail.com>");
MODULE_DESCRIPTION("Rockchip Image Enhancement Processor");
MODULE_LICENSE("GPL v2");
