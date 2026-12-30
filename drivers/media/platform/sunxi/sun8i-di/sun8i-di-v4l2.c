// SPDX-License-Identifier: GPL-2.0
/*
 * Allwinner sun8i deinterlacer with scaler driver -- the V4L2 mem2mem half.
 *
 * Copyright (C) 2019 Jernej Skrabec <jernej.skrabec@siol.net>
 *
 * Based on vim2m driver.
 *
 * The client the user sees: formats, the vb2 queues, the ioctl and m2m ops,
 * the file operations and the video node, registered from an auxiliary driver
 * bound to the engine's client device. It writes no register -- a job is
 * submitted to the block through the 2D core, and the engine's interrupt, its
 * power-on state and its clocks and reset are in sun8i-di-hw.c.
 */

#include <linux/auxiliary_bus.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>

#include "sun8i-di.h"
#include "sun8i-di-priv.h"

static u32 deinterlace_out_formats[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_NV21,
	V4L2_PIX_FMT_NV16,
	V4L2_PIX_FMT_NV61,
	V4L2_PIX_FMT_NV12_32L32,
};

static u32 deinterlace_cap_formats[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_NV21,
	V4L2_PIX_FMT_NV16,
	V4L2_PIX_FMT_NV61,
};

static u32 deinterlace_cap_fourcc(u32 src_fcc)
{
	if (src_fcc == V4L2_PIX_FMT_NV12_32L32)
		return V4L2_PIX_FMT_NV12;
	return src_fcc;
}

static int deinterlace_job_ready(void *priv)
{
	struct deinterlace_ctx *ctx = priv;
	unsigned int need_dst =
		READ_ONCE(ctx->mode) == DEINTERLACE_CTRL_MODE_WEAVE ? 1 : 2;

	return v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) >= 1 &&
	       v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) >= need_dst;
}

static inline struct deinterlace_ctx *deinterlace_file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct deinterlace_ctx, fh);
}

static bool deinterlace_check_format(u32 pixelformat)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(deinterlace_out_formats); i++)
		if (deinterlace_out_formats[i] == pixelformat)
			return true;

	return false;
}

static void deinterlace_prepare_format(struct v4l2_pix_format *pix_fmt)
{
	unsigned int height = pix_fmt->height;
	unsigned int width = pix_fmt->width;
	unsigned int bytesperline;
	unsigned int sizeimage;

	width = round_down(clamp(width, DEINTERLACE_MIN_WIDTH,
				 DEINTERLACE_MAX_WIDTH), 4);
	height = clamp(height, DEINTERLACE_MIN_HEIGHT,
		       DEINTERLACE_MAX_HEIGHT);

	if (pix_fmt->pixelformat == V4L2_PIX_FMT_NV12_32L32) {
		bytesperline = ALIGN(width, 32);
		sizeimage = bytesperline * ALIGN(height, 32) +
			    bytesperline * ALIGN(height, 64) / 2;
	} else {
		bytesperline = ALIGN(width, 4);
		/* luma */
		sizeimage = bytesperline * height;
		/* chroma: full height for YUV422 (NV16/NV61), half for YUV420 (NV12/NV21) */
		if (deinterlace_is_yuv422(pix_fmt->pixelformat))
			sizeimage += bytesperline * height;
		else
			sizeimage += bytesperline * height / 2;
	}

	pix_fmt->width = width;
	pix_fmt->height = height;
	pix_fmt->bytesperline = bytesperline;
	pix_fmt->sizeimage = sizeimage;
}

static int deinterlace_querycap(struct file *file, void *priv,
				struct v4l2_capability *cap)
{
	strscpy(cap->driver, DEINTERLACE_NAME, sizeof(cap->driver));
	strscpy(cap->card, DEINTERLACE_NAME, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info),
		 "platform:%s", DEINTERLACE_NAME);

	return 0;
}

static int deinterlace_enum_fmt_vid_cap(struct file *file, void *priv,
					struct v4l2_fmtdesc *f)
{
	if (f->index < ARRAY_SIZE(deinterlace_cap_formats)) {
		f->pixelformat = deinterlace_cap_formats[f->index];

		return 0;
	}

	return -EINVAL;
}

static int deinterlace_enum_fmt_vid_out(struct file *file, void *priv,
					struct v4l2_fmtdesc *f)
{
	if (f->index < ARRAY_SIZE(deinterlace_out_formats)) {
		f->pixelformat = deinterlace_out_formats[f->index];

		return 0;
	}

	return -EINVAL;
}

static int deinterlace_enum_framesizes(struct file *file, void *priv,
				       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	if (!deinterlace_check_format(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = DEINTERLACE_MIN_WIDTH;
	fsize->stepwise.min_height = DEINTERLACE_MIN_HEIGHT;
	fsize->stepwise.max_width = DEINTERLACE_MAX_WIDTH;
	fsize->stepwise.max_height = DEINTERLACE_MAX_HEIGHT;
	fsize->stepwise.step_width = 4;
	fsize->stepwise.step_height = 1;

	return 0;
}

static int deinterlace_g_fmt_vid_cap(struct file *file, void *priv,
				     struct v4l2_format *f)
{
	struct deinterlace_ctx *ctx = deinterlace_file2ctx(file);

	f->fmt.pix = ctx->dst_fmt;

	return 0;
}

static int deinterlace_g_fmt_vid_out(struct file *file, void *priv,
				     struct v4l2_format *f)
{
	struct deinterlace_ctx *ctx = deinterlace_file2ctx(file);

	f->fmt.pix = ctx->src_fmt;

	return 0;
}

static int deinterlace_try_fmt_vid_cap(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct deinterlace_ctx *ctx = deinterlace_file2ctx(file);

	/*
	 * The capture fourcc is not the caller's to pick. The block writes one
	 * UV-combined layout whose chroma order and chroma height are what the
	 * output format carries, so a capture fourcc that differs from the
	 * output's is not a different packing but a wrong picture: measured on
	 * an ALL-H3-CC H2+ at all 16 source x capture pairs, the matched pairs
	 * score 99.00 dB with max error 0 and every mixed pair lands at
	 * 6.81-10.13 dB on the failing component with max error 159-240, in
	 * both directions and at both 640x480 and 1920x1080. Refuse it by
	 * adjustment: TRY_FMT and S_FMT hand back the fourcc the queue can
	 * actually hold, the output's, and the caller learns it from the
	 * returned format.
	 */
	f->fmt.pix.pixelformat = deinterlace_cap_fourcc(ctx->src_fmt.pixelformat);

	if (f->fmt.pix.field != V4L2_FIELD_NONE)
		f->fmt.pix.field = V4L2_FIELD_NONE;

	deinterlace_prepare_format(&f->fmt.pix);

	return 0;
}

static int deinterlace_try_fmt_vid_out(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	if (!deinterlace_check_format(f->fmt.pix.pixelformat))
		f->fmt.pix.pixelformat = deinterlace_out_formats[0];

	if (f->fmt.pix.field != V4L2_FIELD_INTERLACED_TB &&
	    f->fmt.pix.field != V4L2_FIELD_INTERLACED_BT &&
	    f->fmt.pix.field != V4L2_FIELD_INTERLACED)
		f->fmt.pix.field = V4L2_FIELD_INTERLACED;

	deinterlace_prepare_format(&f->fmt.pix);

	return 0;
}

static int deinterlace_s_fmt_vid_cap(struct file *file, void *priv,
				     struct v4l2_format *f)
{
	struct deinterlace_ctx *ctx = deinterlace_file2ctx(file);
	struct vb2_queue *vq;
	int ret;

	ret = deinterlace_try_fmt_vid_cap(file, priv, f);
	if (ret)
		return ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	ctx->dst_fmt = f->fmt.pix;

	return 0;
}

static int deinterlace_s_fmt_vid_out(struct file *file, void *priv,
				     struct v4l2_format *f)
{
	struct deinterlace_ctx *ctx = deinterlace_file2ctx(file);
	struct v4l2_pix_format derived;
	struct vb2_queue *vq;
	int ret;

	ret = deinterlace_try_fmt_vid_out(file, priv, f);
	if (ret)
		return ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	/*
	 * The format below is derived from this one, so this ioctl writes through
	 * to the queue it is not addressed to -- and that queue may already own
	 * buffers. deinterlace_buf_prepare() compares a buffer against the format
	 * in force at QBUF time and is never called again for a buffer that is
	 * already in the queue, while deinterlace_prog_build() takes the write
	 * geometry -- chroma height, and WB_ADDR1 as stride * height -- from this
	 * same struct at run time. Growing the capture's sizeimage under a queued
	 * buffer therefore lets the next job write chroma past the end of a buffer
	 * that was allocated for the fourcc it no longer has.
	 *
	 * Ask that queue the way deinterlace_s_fmt_vid_cap() asks its own. The
	 * check is done on a copy, and before anything is written, so a refusal
	 * leaves src_fmt and dst_fmt describing the one pair they described before
	 * the call -- an application that wants a different capture fourcc releases
	 * the capture queue first, which is the order V4L2 asks for anyway. A call
	 * that only propagates colorspace, or re-asks the format the capture
	 * already has, changes no extents and is still accepted with buffers up.
	 */
	derived = ctx->dst_fmt;
	derived.pixelformat = deinterlace_cap_fourcc(f->fmt.pix.pixelformat);
	deinterlace_prepare_format(&derived);
	if ((derived.pixelformat != ctx->dst_fmt.pixelformat ||
	     derived.sizeimage != ctx->dst_fmt.sizeimage) &&
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
					V4L2_BUF_TYPE_VIDEO_CAPTURE)))
		return -EBUSY;

	ctx->src_fmt = f->fmt.pix;

	/*
	 * The capture format is derived from the output's, so keep it derived:
	 * an application that set CAPTURE before OUTPUT still ends up with the
	 * one pair the block can write. deinterlace_prepare_format() recomputes
	 * the geometry the fourcc decides and leaves the capture's own
	 * dimensions and colorspace fields alone.
	 */
	ctx->dst_fmt.pixelformat = ctx->src_fmt.pixelformat;
	deinterlace_prepare_format(&ctx->dst_fmt);

	/* Propagate colorspace information to capture. */
	ctx->dst_fmt.colorspace = f->fmt.pix.colorspace;
	ctx->dst_fmt.xfer_func = f->fmt.pix.xfer_func;
	ctx->dst_fmt.ycbcr_enc = f->fmt.pix.ycbcr_enc;
	ctx->dst_fmt.quantization = f->fmt.pix.quantization;

	return 0;
}

static const struct v4l2_ioctl_ops deinterlace_ioctl_ops = {
	.vidioc_querycap		= deinterlace_querycap,

	.vidioc_enum_framesizes		= deinterlace_enum_framesizes,

	.vidioc_enum_fmt_vid_cap	= deinterlace_enum_fmt_vid_cap,
	.vidioc_g_fmt_vid_cap		= deinterlace_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap		= deinterlace_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap		= deinterlace_s_fmt_vid_cap,

	.vidioc_enum_fmt_vid_out	= deinterlace_enum_fmt_vid_out,
	.vidioc_g_fmt_vid_out		= deinterlace_g_fmt_vid_out,
	.vidioc_try_fmt_vid_out		= deinterlace_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out		= deinterlace_s_fmt_vid_out,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/*
 * V4L2_CID_DEINTERLACING_MODE: the menu index is the position in this table,
 * its value the DEINTERLACE_CTRL_MODE_* bits the field is programmed with.
 * Motion adaptive -- the mode the driver always used -- stays the default, so a
 * client that never sets the control gets what every earlier kernel gave it.
 * Bob builds the missing lines from the kept field alone; weave writes the
 * source frame as it is. The block's fourth value (MODE_TEMPORAL2) is left out
 * until what it does is known (see sun8i-di.h).
 */
static const char * const deinterlace_mode_menu[] = {
	"Motion Adaptive",
	"Bob",
	"Weave",
	NULL,
};

static const u32 deinterlace_mode_bits[] = {
	DEINTERLACE_CTRL_MODE_MIXED,
	DEINTERLACE_CTRL_MODE_BOB,
	DEINTERLACE_CTRL_MODE_WEAVE,
};

static int deinterlace_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct deinterlace_ctx *ctx = container_of(ctrl->handler,
						   struct deinterlace_ctx, hdl);

	switch (ctrl->id) {
	case V4L2_CID_DEINTERLACING_MODE:
		ctx->mode = deinterlace_mode_bits[ctrl->val];
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_ctrl_ops deinterlace_ctrl_ops = {
	.s_ctrl = deinterlace_s_ctrl,
};

static int deinterlace_ctrls_init(struct deinterlace_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;

	v4l2_ctrl_handler_init(hdl, 1);
	v4l2_ctrl_new_std_menu_items(hdl, &deinterlace_ctrl_ops,
				     V4L2_CID_DEINTERLACING_MODE,
				     ARRAY_SIZE(deinterlace_mode_bits) - 1, 0, 0,
				     deinterlace_mode_menu);
	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ctx->mode = deinterlace_mode_bits[0];
	ctx->fh.ctrl_handler = hdl;

	return 0;
}

static int deinterlace_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
				   unsigned int *nplanes, unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct deinterlace_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix_fmt;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		pix_fmt = &ctx->src_fmt;
	else
		pix_fmt = &ctx->dst_fmt;

	if (*nplanes) {
		if (sizes[0] < pix_fmt->sizeimage)
			return -EINVAL;
	} else {
		sizes[0] = pix_fmt->sizeimage;
		*nplanes = 1;
	}

	return 0;
}

static int deinterlace_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct deinterlace_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix_fmt;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		pix_fmt = &ctx->src_fmt;
	else
		pix_fmt = &ctx->dst_fmt;

	if (vb2_plane_size(vb, 0) < pix_fmt->sizeimage)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, pix_fmt->sizeimage);

	return 0;
}

static void deinterlace_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct deinterlace_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void deinterlace_queue_cleanup(struct vb2_queue *vq, u32 state)
{
	struct deinterlace_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	do {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		if (vbuf)
			v4l2_m2m_buf_done(vbuf, state);
	} while (vbuf);

	if (V4L2_TYPE_IS_OUTPUT(vq->type) && ctx->prev) {
		v4l2_m2m_buf_done(ctx->prev, state);
		ctx->prev = NULL;
	}
}

static int deinterlace_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct deinterlace_ctx *ctx = vb2_get_drv_priv(vq);
	struct device *dev = ctx->dev->dev;
	int ret;

	/*
	 * Refused before anything is taken from the device. An fd opened before the
	 * unbind outlives the node's registration, and this is the only door left into
	 * pm_runtime and the coherent scratch: start here after the block is gone and the
	 * matching free in stop_streaming arrives even further from a live device (X56).
	 */
	if (!ctx->dev->bound)
		return -ENODEV;

	mutex_lock(&ctx->submit_lock);
	ctx->stopping = false;
	mutex_unlock(&ctx->submit_lock);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0) {
			dev_err(dev, "Failed to enable module\n");

			goto err_runtime_get;
		}

		ctx->first_field =
			ctx->src_fmt.field == V4L2_FIELD_INTERLACED_BT;

		ctx->prev = NULL;
		ctx->batch_src = NULL;
		atomic_set(&ctx->batch_remaining, 0);
		ctx->batch_status = 0;
		ctx->batch_hold_prev = false;

		ctx->flag1_buf = dma_alloc_coherent(dev, FLAG_SIZE,
						    &ctx->flag1_buf_dma,
						    GFP_KERNEL);
		if (!ctx->flag1_buf) {
			ret = -ENOMEM;

			goto err_no_mem1;
		}

		ctx->flag2_buf = dma_alloc_coherent(dev, FLAG_SIZE,
						    &ctx->flag2_buf_dma,
						    GFP_KERNEL);
		if (!ctx->flag2_buf) {
			ret = -ENOMEM;

			goto err_no_mem2;
		}
	}

	return 0;

err_no_mem2:
	dma_free_coherent(dev, FLAG_SIZE, ctx->flag1_buf,
			  ctx->flag1_buf_dma);
err_no_mem1:
	pm_runtime_put(dev);
err_runtime_get:
	deinterlace_queue_cleanup(vq, VB2_BUF_STATE_QUEUED);

	return ret;
}

static void deinterlace_stop_streaming(struct vb2_queue *vq)
{
	struct deinterlace_ctx *ctx = vb2_get_drv_priv(vq);

	mutex_lock(&ctx->submit_lock);
	ctx->stopping = true;
	mutex_unlock(&ctx->submit_lock);
	flush_work(&ctx->submit_work);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		struct device *dev = ctx->dev->dev;

		/*
		 * v4l2-mem2mem waited out this context's running job before
		 * calling here; let a watchdog that has fired finish ending it
		 * first, so its end hook cannot hand back a buffer this loop is
		 * about to reclaim. Only a flush: another context's job on the
		 * engine keeps its watchdog armed.
		 */
		twod_engine_flush(ctx->dev->eng);

		/*
		 * A failed reset leaves the engine dead and not proven
		 * stopped, with this context's job on the core's leaked list:
		 * the block may still write the two motion-flag pages that job
		 * was programmed with. The core keeps the job's own buffers
		 * pinned; the scratch is this driver's, so it is kept the same
		 * way -- until reboot -- instead of being handed back to an
		 * allocator that will give it to someone else (finding K5).
		 */
		if (twod_queue_leaked(ctx->queue)) {
			dev_warn(dev, "a job of this context is leaked on a dead engine: %u B of motion-flag scratch kept until reboot\n",
				 (unsigned int)(2 * FLAG_SIZE));
		} else {
			dma_free_coherent(dev, FLAG_SIZE, ctx->flag1_buf,
					  ctx->flag1_buf_dma);
			dma_free_coherent(dev, FLAG_SIZE, ctx->flag2_buf,
					  ctx->flag2_buf_dma);
		}
		ctx->flag1_buf = NULL;
		ctx->flag2_buf = NULL;

		pm_runtime_put(dev);
	}

	deinterlace_queue_cleanup(vq, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops deinterlace_qops = {
	.queue_setup		= deinterlace_queue_setup,
	.buf_prepare		= deinterlace_buf_prepare,
	.buf_queue		= deinterlace_buf_queue,
	.start_streaming	= deinterlace_start_streaming,
	.stop_streaming		= deinterlace_stop_streaming,
};

static int deinterlace_queue_init(void *priv, struct vb2_queue *src_vq,
				  struct vb2_queue *dst_vq)
{
	struct deinterlace_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->min_queued_buffers = 1;
	src_vq->ops = &deinterlace_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = ctx->dev->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->min_queued_buffers = 1;
	dst_vq->ops = &deinterlace_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;

	ret = vb2_queue_init(dst_vq);
	if (ret)
		return ret;

	return 0;
}

/*
 * The last reference to the client's state. The bind's went at the auxiliary
 * driver's remove and the open files' go with their closes, so this runs after
 * the engine's module is gone and touches only what the client owns: the m2m
 * device (v4l2_m2m_init()'s, ours to free), the block's lent pointer, and the
 * engine reference. The video device is not freed here: an open file holds its
 * last put, and .release = video_device_release frees it when that goes.
 */
static void deinterlace_v4l2_free(struct kref *ref)
{
	struct di_v4l2 *v4l2 = container_of(ref, struct di_v4l2, ref);

	v4l2_m2m_release(v4l2->m2m_dev);
	twod_engine_put(v4l2->eng);
	kfree(v4l2);
}

static void deinterlace_submit_work(struct work_struct *work);

static int deinterlace_open(struct file *file)
{
	struct di_v4l2 *dev = video_drvdata(file);
	struct deinterlace_ctx *ctx = NULL;
	int ret;

	if (!dev->bound)
		return -ENODEV;	/* the engine's module unbound; the node is going */
	/*
	 * One reference for the file: it holds the client's state, and through it
	 * the engine, for as long as the close has not run -- which may be after
	 * the backend's module is gone.
	 */
	kref_get(&dev->ref);

	if (mutex_lock_interruptible(&dev->dev_mutex)) {
		kref_put(&dev->ref, deinterlace_v4l2_free);
		return -ERESTARTSYS;
	}

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		mutex_unlock(&dev->dev_mutex);
		kref_put(&dev->ref, deinterlace_v4l2_free);
		return -ENOMEM;
	}
	/* initialised here so the release's list_del_init() is safe on every path,
	 * including an open that fails before the context is on the list */
	INIT_LIST_HEAD(&ctx->link);
	mutex_init(&ctx->submit_lock);
	INIT_LIST_HEAD(&ctx->submit_list);
	INIT_WORK(&ctx->submit_work, deinterlace_submit_work);

	/* default output format */
	ctx->src_fmt.pixelformat = deinterlace_out_formats[0];
	ctx->src_fmt.field = V4L2_FIELD_INTERLACED;
	ctx->src_fmt.width = 640;
	ctx->src_fmt.height = 480;
	deinterlace_prepare_format(&ctx->src_fmt);

	/* default capture format */
	ctx->dst_fmt.pixelformat = deinterlace_cap_formats[0];
	ctx->dst_fmt.field = V4L2_FIELD_NONE;
	ctx->dst_fmt.width = 640;
	ctx->dst_fmt.height = 480;
	deinterlace_prepare_format(&ctx->dst_fmt);

	/*
	 * The context's queue on the engine: v4l2-mem2mem runs one of the
	 * context's jobs at a time, so two credits never make a submit wait.
	 */
	ctx->queue = twod_queue_create(dev->eng, DEINTERLACE_NAME "-m2m", 2);
	if (IS_ERR(ctx->queue)) {
		ret = PTR_ERR(ctx->queue);
		ctx->queue = NULL;
		goto err_free;
	}

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->dev = dev;

	ret = deinterlace_ctrls_init(ctx);
	if (ret)
		goto err_free;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx,
					    &deinterlace_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_ctrl_handler_free(&ctx->hdl);
		goto err_free;
	}

	v4l2_fh_add(&ctx->fh, file);

	/* on the list only once it is fully live, so the unbind never sees a context
	 * whose queues do not exist yet (deinterlace_v4l2_remove()) */
	list_add_tail(&ctx->link, &dev->ctxs);

	mutex_unlock(&dev->dev_mutex);

	return 0;

err_free:
	twod_queue_destroy(ctx->queue);
	kfree(ctx);
	mutex_unlock(&dev->dev_mutex);
	kref_put(&dev->ref, deinterlace_v4l2_free);

	return ret;
}

/*
 * deinterlace_ctx_put_device_state() -- give back everything a context still reaches
 * in the platform device, while that device is still bound.
 *
 * Called from the auxiliary driver's remove(), which the engine's shutdown runs inside the
 * platform driver's remove() (see deinterlace_remove()): this is the last moment at which
 * the block's DMA configuration and runtime PM are live for this context. Releasing the m2m
 * context here is what makes the deferred close harmless: v4l2_m2m_ctx_release() stops
 * streaming -- which is where deinterlace_stop_streaming() frees the two coherent scratch
 * pages and drops the PM reference -- and frees the vb2 buffers, all of it addressed to
 * ctx->dev->dev while that device is still driven by this driver. A close that arrives after
 * the unbind would do the same freeing through a device that is gone: on H3 the block sits
 * behind a 1 GiB mbus range, so the address translation it needs lives in the DMA map that
 * the unbind takes away, and the free hands back the wrong page and prints nothing (X56).
 *
 * Idempotent by the m2m_ctx pointer: the close must not run the release a second time, so
 * clearing it here is the whole signal.
 */
static void deinterlace_ctx_put_device_state(struct deinterlace_ctx *ctx)
{
	if (!ctx->fh.m2m_ctx)
		return;

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	ctx->fh.m2m_ctx = NULL;
}

static int deinterlace_release(struct file *file)
{
	struct di_v4l2 *dev = video_drvdata(file);
	struct deinterlace_ctx *ctx = deinterlace_file2ctx(file);

	mutex_lock(&dev->dev_mutex);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	/*
	 * Conditional, and that condition is the fix: if the unbind got here first (see
	 * deinterlace_v4l2_remove()), the context's hold on the platform device is already
	 * gone and releasing it again would free through a device that is no longer bound.
	 */
	if (ctx->fh.m2m_ctx) {
		v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
		ctx->fh.m2m_ctx = NULL;
	}
	mutex_lock(&ctx->submit_lock);
	ctx->stopping = true;
	mutex_unlock(&ctx->submit_lock);
	flush_work(&ctx->submit_work);
	list_del_init(&ctx->link);
	v4l2_ctrl_handler_free(&ctx->hdl);
	/* the release waited out the context's jobs; the queue's destroy waits
	 * for any that still holds a credit, and a job whose interrupt was lost
	 * is ended by the core's watchdog, so this does not hang */
	twod_queue_destroy(ctx->queue);

	kfree(ctx);

	mutex_unlock(&dev->dev_mutex);
	/* the file's reference: this may be the last one, and may be the first
	 * thing to run after the engine's module was unloaded -- which is why
	 * nothing above this line reaches through the backend's state */
	kref_put(&dev->ref, deinterlace_v4l2_free);

	return 0;
}

static const struct v4l2_file_operations deinterlace_fops = {
	.owner		= THIS_MODULE,
	.open		= deinterlace_open,
	.release	= deinterlace_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static const struct video_device deinterlace_video_device = {
	.name		= DEINTERLACE_NAME,
	.vfl_dir	= VFL_DIR_M2M,
	.fops		= &deinterlace_fops,
	.ioctl_ops	= &deinterlace_ioctl_ops,
	.minor		= -1,
	.release	= video_device_release,
	.device_caps	= V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
};

/*
 * Complete one core job of the current frame batch (K102): return its capture
 * buffer with its status, and when the last job of the batch finishes, return
 * or rotate the source/history buffer and finish the m2m job.
 */
static void deinterlace_job_finish_one(struct deinterlace_ctx *ctx,
				       struct vb2_v4l2_buffer *dst, int status)
{
	v4l2_m2m_buf_done(dst, status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	if (status && !ctx->batch_status)
		ctx->batch_status = status;

	if (atomic_dec_and_test(&ctx->batch_remaining)) {
		enum vb2_buffer_state bstate = ctx->batch_status ?
					       VB2_BUF_STATE_ERROR :
					       VB2_BUF_STATE_DONE;
		struct vb2_v4l2_buffer *src = ctx->batch_src;

		ctx->batch_src = NULL;
		if (ctx->batch_hold_prev) {
			if (ctx->prev)
				v4l2_m2m_buf_done(ctx->prev, bstate);
			ctx->prev = src;
		} else if (src) {
			v4l2_m2m_buf_done(src, bstate);
		}
		v4l2_m2m_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx);
	}
}

/*
 * The job ended (the core's fence callback: atomic context, under the fence
 * lock), completed by the interrupt or failed by the core's watchdog after it
 * reset the engine.
 */
static void deinterlace_job_done(struct twod_job *job, int status)
{
	struct deinterlace_hwjob *hw = twod_job_priv(job);
	struct deinterlace_ctx *ctx = hw->ctx;
	int err = status ? status : (hw->wb_error ? -EIO : 0);

	if (status == -ETIMEDOUT)
		dev_err(ctx->dev->dev, "deinterlace job timeout -- engine reset\n");

	deinterlace_job_finish_one(ctx, hw->dst, err);
}

static void deinterlace_submit_work(struct work_struct *work)
{
	struct deinterlace_ctx *ctx = container_of(work, struct deinterlace_ctx,
						   submit_work);

	mutex_lock(&ctx->submit_lock);
	while (!list_empty(&ctx->submit_list)) {
		struct deinterlace_hwjob *hw = list_first_entry(&ctx->submit_list,
								struct deinterlace_hwjob,
								submit_node);
		struct twod_job *job = hw->tj;
		struct vb2_v4l2_buffer *dst = hw->dst;
		int ret;

		list_del_init(&hw->submit_node);
		if (ctx->stopping) {
			mutex_unlock(&ctx->submit_lock);
			twod_job_put(job);
			deinterlace_job_finish_one(ctx, dst, -ECANCELED);
			mutex_lock(&ctx->submit_lock);
			continue;
		}
		ctx->submit_in_flight = true;
		mutex_unlock(&ctx->submit_lock);

		ret = twod_job_submit(job);
		twod_job_put(job);

		mutex_lock(&ctx->submit_lock);
		ctx->submit_in_flight = false;
		if (ret) {
			mutex_unlock(&ctx->submit_lock);
			deinterlace_job_finish_one(ctx, dst, ret);
			mutex_lock(&ctx->submit_lock);
		}
	}
	mutex_unlock(&ctx->submit_lock);
}

static void deinterlace_submit_one(struct deinterlace_ctx *ctx,
				   struct twod_job *job)
{
	struct deinterlace_hwjob *hw = twod_job_priv(job);
	struct vb2_v4l2_buffer *dst = hw->dst;
	int ret;

	mutex_lock(&ctx->submit_lock);
	if (ctx->stopping) {
		mutex_unlock(&ctx->submit_lock);
		twod_job_put(job);
		deinterlace_job_finish_one(ctx, dst, -ECANCELED);
		return;
	}
	if (!list_empty(&ctx->submit_list) || ctx->submit_in_flight) {
		list_add_tail(&hw->submit_node, &ctx->submit_list);
		schedule_work(&ctx->submit_work);
		mutex_unlock(&ctx->submit_lock);
		return;
	}
	ret = twod_job_submit_nowait(job);
	if (ret == -EAGAIN) {
		list_add_tail(&hw->submit_node, &ctx->submit_list);
		schedule_work(&ctx->submit_work);
		mutex_unlock(&ctx->submit_lock);
		return;
	}
	mutex_unlock(&ctx->submit_lock);
	twod_job_put(job);

	if (ret)
		deinterlace_job_finish_one(ctx, dst, ret);
}

static void deinterlace_device_run(void *priv)
{
	struct deinterlace_ctx *ctx = priv;
	u32 mode = READ_ONCE(ctx->mode);
	unsigned int n_jobs = mode == DEINTERLACE_CTRL_MODE_WEAVE ? 1 : 2;
	bool hold_prev = mode == DEINTERLACE_CTRL_MODE_MIXED;
	struct vb2_v4l2_buffer *src, *dst[2] = { NULL, NULL };
	unsigned int i;

	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	for (i = 0; i < n_jobs; i++)
		dst[i] = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (!src || !dst[0] || (n_jobs == 2 && !dst[1])) {
		for (i = 0; i < n_jobs; i++)
			if (dst[i])
				v4l2_m2m_buf_done(dst[i], VB2_BUF_STATE_ERROR);
		if (src)
			v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	/* Bob and weave hold no history: release any prev held from an earlier MIXED frame */
	if (!hold_prev && ctx->prev) {
		v4l2_m2m_buf_done(ctx->prev, VB2_BUF_STATE_DONE);
		ctx->prev = NULL;
	}

	ctx->batch_src = src;
	ctx->batch_status = 0;
	ctx->batch_hold_prev = hold_prev;
	atomic_set(&ctx->batch_remaining, n_jobs);

	for (i = 0; i < n_jobs; i++) {
		struct deinterlace_hwjob *hw;
		struct twod_job *job;

		job = twod_job_alloc(ctx->queue, sizeof(*hw), GFP_KERNEL);
		if (!job) {
			dev_err(ctx->dev->dev, "No job for the deinterlacer\n");
			deinterlace_job_finish_one(ctx, dst[i], -ENOMEM);
			continue;
		}

		hw = twod_job_priv(job);
		hw->ctx = ctx;
		hw->tj = job;
		INIT_LIST_HEAD(&hw->submit_node);
		hw->src = src;
		hw->prev = hold_prev ? ctx->prev : NULL;
		hw->dst = dst[i];
		hw->mode = mode;
		hw->field = i == 0 ? ctx->first_field : !ctx->first_field;
		job->done = deinterlace_job_done;
		job->client = ctx;
		job->timeout_ms = 500;

		deinterlace_submit_one(ctx, job);
	}
}

static const struct v4l2_m2m_ops deinterlace_m2m_ops = {
	.device_run	= deinterlace_device_run,
	.job_ready	= deinterlace_job_ready,
};

/*
 * The node, registered by an auxiliary driver bound to the client device the
 * hardware half adds for it -- the arrangement meson-ge2d's V4L2 device has
 * (drivers/media/platform/amlogic/meson-ge2d/ge2d-v4l2.c). What the user sees is
 * unchanged by the move: the node's name is still DEINTERLACE_NAME, its QUERYCAP
 * driver, card and bus_info still come from deinterlace_querycap(), it is still
 * numbered from the same base, and its sysfs parent is still the DI platform
 * device, now set as the video device's dev_parent.
 *
 * The v4l2_device is registered with no device of its own because
 * v4l2_device_register() and _unregister() write the drvdata of the device they
 * are given, and the platform device's drvdata is the engine's state, which has
 * to outlive this module: unloading it takes the node away, not the block. So
 * the name is set here, in the form the platform device would have given it, and
 * the video device is allocated rather than embedded -- the memory of a registered
 * node belongs to the module that registered it, and what an open file holds is
 * this module's kref (deinterlace_open()), not the backend's state.
 */
static int deinterlace_v4l2_probe(struct auxiliary_device *adev,
				  const struct auxiliary_device_id *id)
{
	struct twod_engine *eng = twod_client_engine(adev);
	struct deinterlace_dev *blk = twod_engine_priv(eng);
	struct di_v4l2 *dev;
	struct video_device *vfd;
	int ret;

	/*
	 * The client's own state, none of it in the backend's devm group: an open
	 * file outlives the backend's remove, and its close runs
	 * deinterlace_release(), which reaches every piece of this.
	 */
	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;
	kref_init(&dev->ref);
	dev->bound = true;
	mutex_init(&dev->dev_mutex);
	INIT_LIST_HEAD(&dev->ctxs);
	/*
	 * The bind's engine reference. A file opened from here keeps the count
	 * above zero, so the engine -- the core's object -- stays alive for as
	 * long as any context is open, and the backend's module is pinned for as long
	 * as the engine is held, so that module cannot be removed underneath a client
	 * that still holds it.
	 */
	dev->eng = twod_engine_get(eng);
	if (!dev->eng) {
		kfree(dev);
		return -ENODEV;		/* the engine is shutting down */
	}
	dev->dev = blk->dev;		/* the platform device, for messages and DMA */

	snprintf(dev->v4l2_dev.name, sizeof(dev->v4l2_dev.name), "%s %s",
		 dev_driver_string(dev->dev), dev_name(dev->dev));
	ret = v4l2_device_register(NULL, &dev->v4l2_dev);
	if (ret) {
		dev_err(dev->dev, "Failed to register V4L2 device\n");

		goto err_eng;
	}

	vfd = video_device_alloc();
	if (!vfd) {
		v4l2_err(&dev->v4l2_dev, "Failed to allocate video device\n");
		ret = -ENOMEM;

		goto err_v4l2;
	}

	*vfd = deinterlace_video_device;
	vfd->lock = &dev->dev_mutex;
	vfd->v4l2_dev = &dev->v4l2_dev;
	/* the node stays under the block's platform device, as it was when the
	 * engine's own probe registered it */
	vfd->dev_parent = dev->dev;

	video_set_drvdata(vfd, dev);
	dev->vfd = vfd;

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, 0);
	if (ret) {
		v4l2_err(&dev->v4l2_dev, "Failed to register video device\n");
		dev->vfd = NULL;

		goto err_vfd;
	}

	v4l2_info(&dev->v4l2_dev,
		  "Device registered as /dev/video%d\n", vfd->num);

	dev->m2m_dev = v4l2_m2m_init(&deinterlace_m2m_ops);
	if (IS_ERR(dev->m2m_dev)) {
		v4l2_err(&dev->v4l2_dev,
			 "Failed to initialize V4L2 M2M device\n");
		ret = PTR_ERR(dev->m2m_dev);

		goto err_video;
	}

	auxiliary_set_drvdata(adev, dev);

	return 0;

err_video:
	/* the node was registered, so this drops the driver's reference to it, and
	 * with .release = video_device_release that is what frees the video device;
	 * no file can have been opened yet, so nothing else holds it */
	video_unregister_device(vfd);
	dev->vfd = NULL;

	goto err_v4l2;
err_vfd:
	/* registration failed: the device was never added, so it is released here */
	video_device_release(vfd);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
err_eng:
	twod_engine_put(dev->eng);
	kfree(dev);

	return ret;
}

static void deinterlace_v4l2_remove(struct auxiliary_device *adev)
{
	struct di_v4l2 *dev = auxiliary_get_drvdata(adev);
	struct deinterlace_ctx *ctx;

	dev->bound = false;
	video_unregister_device(dev->vfd);

	/* The node is gone, so no ioctl can enter except one already in flight, and
	 * those are serialised against this same lock. Release every context still
	 * open while the platform device is still bound (X56). */
	mutex_lock(&dev->dev_mutex);
	list_for_each_entry(ctx, &dev->ctxs, link)
		deinterlace_ctx_put_device_state(ctx);
	mutex_unlock(&dev->dev_mutex);

	v4l2_device_unregister(&dev->v4l2_dev);
	kref_put(&dev->ref, deinterlace_v4l2_free);
}

static const struct auxiliary_device_id deinterlace_v4l2_ids[] = {
	{ .name = "twod_core.sun8i_di_v4l2" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, deinterlace_v4l2_ids);

/*
 * System sleep: this device is a child of
 * the deinterlacer's platform device, so it suspends first; pausing the m2m
 * device here means no device_run is mid-submit when the core drains the
 * engine.
 */
static int deinterlace_v4l2_suspend(struct device *device)
{
	struct di_v4l2 *dev = dev_get_drvdata(device);

	v4l2_m2m_suspend(dev->m2m_dev);
	return 0;
}

static int deinterlace_v4l2_resume(struct device *device)
{
	struct di_v4l2 *dev = dev_get_drvdata(device);

	v4l2_m2m_resume(dev->m2m_dev);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(deinterlace_v4l2_pm, deinterlace_v4l2_suspend,
				deinterlace_v4l2_resume);

static struct auxiliary_driver deinterlace_v4l2_driver = {
	.probe = deinterlace_v4l2_probe,
	.remove = deinterlace_v4l2_remove,
	.id_table = deinterlace_v4l2_ids,
	.driver = {
		.pm = pm_sleep_ptr(&deinterlace_v4l2_pm),
	},
};
module_auxiliary_driver(deinterlace_v4l2_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Jernej Skrabec <jernej.skrabec@siol.net>");
MODULE_DESCRIPTION("Allwinner Deinterlace V4L2 mem2mem device, a twod client");
