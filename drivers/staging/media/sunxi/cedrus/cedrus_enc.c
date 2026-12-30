// SPDX-License-Identifier: GPL-2.0
/*
 * Cedrus VPU driver - H.264 encoder V4L2 M2M interface
 *
 * Copyright (C) 2026 Libre Computer Project
 *
 * This file implements the V4L2 M2M stateful encoder interface for the
 * Allwinner H3/H5 Video Engine AVC encoder subengine. It creates a
 * second video device node separate from the existing stateless decoder.
 *
 * The encoder and decoder share the same VE hardware block and cannot
 * run concurrently. A VE mutex in cedrus_dev serializes access.
 *
 * Queue layout (encoder convention -- opposite of decoder):
 *   OUTPUT queue:  raw frames, NV12 or packed 32-bit RGB
 *                  (V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_XBGR32: a display's
 *                  XRGB8888 scanout, converted to Y'CbCr by the ISP)
 *   CAPTURE queue: H.264 elementary stream (V4L2_PIX_FMT_H264), or on the
 *                  stateful node baseline JPEG (V4L2_PIX_FMT_JPEG) from
 *                  NV12 (cedrus_jpeg_enc.c)
 */

#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-enc-cbr.h>
#include <media/v4l2-event.h>
#include <media/v4l2-h264-enc.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "cedrus.h"
#include "cedrus_enc.h"
#include "cedrus_h264_enc.h"
#include "cedrus_hw.h"
#include "cedrus_jpeg_enc.h"
#include "cedrus_regs.h"

#define CEDRUS_ENC_NAME		"cedrus-enc"

#define CEDRUS_ENC_MIN_WIDTH	64U
#define CEDRUS_ENC_MIN_HEIGHT	64U
#define CEDRUS_ENC_MAX_WIDTH	1920U
#define CEDRUS_ENC_MAX_HEIGHT	1088U

#define CEDRUS_ENC_DEFAULT_WIDTH	640U
#define CEDRUS_ENC_DEFAULT_HEIGHT	480U

/* Bitstream buffer sizing: see cedrus_enc_prepare_dst_format() */
#define CEDRUS_ENC_MIN_BS_SIZE		SZ_128K
#define CEDRUS_ENC_MB_MAX_BYTES		400U
#define CEDRUS_ENC_HDR_BYTES		SZ_64K

#define CEDRUS_ENC_DEFAULT_QP		26
#define CEDRUS_ENC_DEFAULT_GOP		16
#define CEDRUS_ENC_DEFAULT_BITRATE	4000000

/* The QP range the stateful node offers, kept for the stateless one */
#define CEDRUS_ENC_QP_MIN		1
#define CEDRUS_ENC_QP_MAX		47

/*
 * The one chroma_qp_index_offset the engine has been measured with: the
 * PARA1 field is 3 bits wide and only 4 has a decoded stream behind it.
 */
#define CEDRUS_ENC_CHROMA_QP_OFFSET	4

/* Reference slots the stateless node allocates at most */
#define CEDRUS_ENC_SL_MAX_REFS		4

/*
 * Which interface the encoder node offers, read at each open: the stateful
 * one (the driver writes the headers and keeps the GOP), or the V4L2
 * stateless H.264 encode interface (the client sends SPS/PPS/encode
 * parameters in a Request per frame; the V4L2 H.264 encode core writes the
 * headers through the engine's VLE).
 */
static bool h264_enc_stateless;
module_param(h264_enc_stateless, bool, 0644);
MODULE_PARM_DESC(h264_enc_stateless,
		 "Encoder node opens as the stateless H.264 encode interface");

/* ------------------------------------------------------------------ */
/* Encoder context helpers                                             */
/* ------------------------------------------------------------------ */

struct cedrus_enc_ctx {
	struct v4l2_fh			fh;
	struct cedrus_dev		*dev;

	struct v4l2_pix_format		src_fmt;	/* NV12 or XBGR32 raw */
	struct v4l2_pix_format		dst_fmt;	/* H.264 ES */

	struct v4l2_ctrl_handler	ctrl_handler;

	/*
	 * Encoder parameters (from V4L2 controls). QP, its bounds, the
	 * I-period and force-key-frame take effect at the next frame;
	 * profile, level and entropy mode are fixed while streaming.
	 */
	unsigned int			gop_size;
	unsigned int			qp;
	unsigned int			min_qp;
	unsigned int			max_qp;
	unsigned int			profile;
	unsigned int			level;
	bool				cabac;
	bool				force_key_frame;
	/*
	 * Frame-level rate control (FRAME_RC_ENABLE, constant bitrate): each
	 * frame's QP comes from v4l2-enc-cbr, from bitrate and timeperframe,
	 * and its coded size goes back to it. Off, every frame takes I_FRAME_QP.
	 */
	bool				rc_enable;
	u32				bitrate;
	bool				rc_running;
	struct v4l2_enc_cbr		cbr;
	/* JPEG quality, 1..100; read at each frame */
	unsigned int			jpeg_quality;
	/* Streaming JPEG (the CAPTURE format at stream on) */
	bool				jpeg;

	struct v4l2_ctrl		*ctrl_profile;
	struct v4l2_ctrl		*ctrl_level;
	struct v4l2_ctrl		*ctrl_entropy;

	/* Encoder hardware state */
	struct cedrus_h264_enc_ctx	hw;

	unsigned int			sequence;

	/* Opened as the stateless interface (h264_enc_stateless) */
	bool				stateless;
	struct v4l2_h264_enc		sl;
	/* the OUTPUT queue's frame interval, for the SPS VUI timing */
	struct v4l2_fract		timeperframe;
};

static inline struct cedrus_enc_ctx *fh_to_enc_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct cedrus_enc_ctx, fh);
}

static inline struct cedrus_enc_ctx *file_to_enc_ctx(struct file *file)
{
	return fh_to_enc_ctx(file->private_data);
}

/* ------------------------------------------------------------------ */
/* Format helpers                                                      */
/* ------------------------------------------------------------------ */

static void cedrus_enc_prepare_src_format(struct v4l2_pix_format *f)
{
	unsigned int width, height, bytesperline, sizeimage;

	width = clamp(f->width, CEDRUS_ENC_MIN_WIDTH, CEDRUS_ENC_MAX_WIDTH);
	height = clamp(f->height, CEDRUS_ENC_MIN_HEIGHT, CEDRUS_ENC_MAX_HEIGHT);

	/*
	 * Keep the visible size (even, for 4:2:0) and pad only the buffer: the
	 * engine codes whole macroblocks, so it reads up to the next 16 lines
	 * of luma and 8 of chroma, and the SPS crops back to this size. An
	 * aligned width/height here (1080 -> 1088) fails GStreamer's caps
	 * negotiation.
	 */
	width = ALIGN(width, 2);
	height = ALIGN(height, 2);

	if (f->pixelformat == V4L2_PIX_FMT_XBGR32 ||
	    f->pixelformat == V4L2_PIX_FMT_RGBX32) {
		/* packed 32-bit RGB, one plane, whole macroblocks a row */
		bytesperline = ALIGN(width, 16) * 4;
		sizeimage = bytesperline * ALIGN(height, 16);
	} else {
		if (f->pixelformat != V4L2_PIX_FMT_NV21)
			f->pixelformat = V4L2_PIX_FMT_NV12;
		bytesperline = ALIGN(width, 16);
		sizeimage = bytesperline * ALIGN(height, 16) * 3 / 2;
	}
	f->width = width;
	f->height = height;
	f->bytesperline = bytesperline;
	f->sizeimage = sizeimage;
	f->field = V4L2_FIELD_NONE;
	/*
	 * NV12/NV21 are coded as they are, so keep the colorimetry the
	 * application describes; forcing Rec.709 here made GStreamer convert
	 * BT.601 sources before encoding. RGB is the display's sRGB.
	 */
	if (f->pixelformat == V4L2_PIX_FMT_XBGR32 ||
	    f->pixelformat == V4L2_PIX_FMT_RGBX32) {
		f->colorspace = V4L2_COLORSPACE_SRGB;
		f->xfer_func = V4L2_XFER_FUNC_SRGB;
		f->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		f->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	} else if (f->colorspace == V4L2_COLORSPACE_DEFAULT) {
		f->colorspace = V4L2_COLORSPACE_REC709;
	}
}

static void cedrus_enc_copy_colorimetry(struct v4l2_pix_format *dst,
					const struct v4l2_pix_format *src)
{
	dst->colorspace = src->colorspace;
	dst->xfer_func = src->xfer_func;
	dst->ycbcr_enc = src->ycbcr_enc;
	dst->quantization = src->quantization;
	/*
	 * The ISP converts RGB to Y'CbCr with the BT.601 matrix in limited
	 * range (measured on the H5 against both matrices and ranges), so
	 * that is what the stream carries.
	 */
	if (src->pixelformat == V4L2_PIX_FMT_XBGR32 ||
	    src->pixelformat == V4L2_PIX_FMT_RGBX32) {
		dst->ycbcr_enc = V4L2_YCBCR_ENC_601;
		dst->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	}
	/* A JPEG file's Y'CbCr is JFIF's: BT.601, full range */
	if (dst->pixelformat == V4L2_PIX_FMT_JPEG) {
		dst->colorspace = V4L2_COLORSPACE_JPEG;
		dst->xfer_func = V4L2_XFER_FUNC_SRGB;
		dst->ycbcr_enc = V4L2_YCBCR_ENC_601;
		dst->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	}
}

static void cedrus_enc_prepare_dst_format(struct v4l2_pix_format *f,
					  unsigned int width,
					  unsigned int height)
{
	/*
	 * One coded frame must fit: a macroblock costs at most about 3200 bits
	 * (H.264 MaxMbBits order for 4:2:0 8-bit, just above raw PCM), plus
	 * room for SPS/PPS/slice headers. A smaller request is raised, a larger
	 * one kept.
	 */
	u32 bound = DIV_ROUND_UP(width, 16) * DIV_ROUND_UP(height, 16) *
		    CEDRUS_ENC_MB_MAX_BYTES + CEDRUS_ENC_HDR_BYTES;

	if (f->pixelformat != V4L2_PIX_FMT_JPEG)
		f->pixelformat = V4L2_PIX_FMT_H264;
	f->width = width;
	f->height = height;
	f->bytesperline = 0;
	f->sizeimage = max3(f->sizeimage, bound, CEDRUS_ENC_MIN_BS_SIZE);
	f->field = V4L2_FIELD_NONE;
}

/* ------------------------------------------------------------------ */
/* V4L2 ioctl ops                                                      */
/* ------------------------------------------------------------------ */

static int cedrus_enc_querycap(struct file *file, void *priv,
			       struct v4l2_capability *cap)
{
	strscpy(cap->driver, CEDRUS_ENC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Cedrus H.264 Encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info),
		 "platform:%s", CEDRUS_ENC_NAME);

	return 0;
}

/*
 * JPEG takes NV12 only: the ISP's RGB conversion is limited range, and a
 * JPEG file is full range.
 */
static bool cedrus_enc_is_jpeg(const struct cedrus_enc_ctx *ctx)
{
	return ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_JPEG;
}

static int cedrus_enc_enum_fmt_out(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	static const u32 fmts[] = {
		V4L2_PIX_FMT_NV12,
		V4L2_PIX_FMT_NV21,
		V4L2_PIX_FMT_XBGR32,
		V4L2_PIX_FMT_RGBX32,
	};
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);

	if (f->index >= (cedrus_enc_is_jpeg(ctx) ? 1 : ARRAY_SIZE(fmts)))
		return -EINVAL;

	f->pixelformat = fmts[f->index];
	return 0;
}

static int cedrus_enc_enum_fmt_cap(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	static const u32 fmts[] = { V4L2_PIX_FMT_H264, V4L2_PIX_FMT_JPEG };
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);

	/* The stateless interface is H.264 only */
	if (f->index >= (ctx->stateless ? 1 : ARRAY_SIZE(fmts)))
		return -EINVAL;

	f->pixelformat = fmts[f->index];
	return 0;
}

static int cedrus_enc_g_fmt_out(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);

	f->fmt.pix = ctx->src_fmt;
	return 0;
}

static int cedrus_enc_g_fmt_cap(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);

	f->fmt.pix = ctx->dst_fmt;
	return 0;
}

static void cedrus_enc_prepare_src_format_ctx(struct cedrus_enc_ctx *ctx,
					      struct v4l2_pix_format *f)
{
	if (cedrus_enc_is_jpeg(ctx))
		f->pixelformat = V4L2_PIX_FMT_NV12;
	cedrus_enc_prepare_src_format(f);
}

static int cedrus_enc_try_fmt_out(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	cedrus_enc_prepare_src_format_ctx(file_to_enc_ctx(file), &f->fmt.pix);
	return 0;
}

static int cedrus_enc_try_fmt_cap(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);

	if (ctx->stateless)
		f->fmt.pix.pixelformat = V4L2_PIX_FMT_H264;
	cedrus_enc_prepare_dst_format(&f->fmt.pix,
				      ctx->src_fmt.width,
				      ctx->src_fmt.height);
	cedrus_enc_copy_colorimetry(&f->fmt.pix, &ctx->src_fmt);
	return 0;
}

static int cedrus_enc_s_fmt_out(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);
	struct vb2_queue *vq;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	cedrus_enc_prepare_src_format_ctx(ctx, &f->fmt.pix);
	ctx->src_fmt = f->fmt.pix;

	/* Propagate resolution to capture format */
	cedrus_enc_prepare_dst_format(&ctx->dst_fmt,
				      ctx->src_fmt.width,
				      ctx->src_fmt.height);
	cedrus_enc_copy_colorimetry(&ctx->dst_fmt, &ctx->src_fmt);

	return 0;
}

static int cedrus_enc_s_fmt_cap(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);
	struct vb2_queue *vq;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	if (ctx->stateless)
		f->fmt.pix.pixelformat = V4L2_PIX_FMT_H264;
	cedrus_enc_prepare_dst_format(&f->fmt.pix,
				      ctx->src_fmt.width,
				      ctx->src_fmt.height);
	cedrus_enc_copy_colorimetry(&f->fmt.pix, &ctx->src_fmt);
	ctx->dst_fmt = f->fmt.pix;

	/* JPEG takes NV12: an RGB source set earlier becomes NV12 */
	if (cedrus_enc_is_jpeg(ctx) &&
	    ctx->src_fmt.pixelformat != V4L2_PIX_FMT_NV12 &&
	    !vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)))
		cedrus_enc_prepare_src_format_ctx(ctx, &ctx->src_fmt);

	return 0;
}

static int cedrus_enc_enum_framesizes(struct file *file, void *priv,
				      struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	if (fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
	    fsize->pixel_format != V4L2_PIX_FMT_NV21 &&
	    fsize->pixel_format != V4L2_PIX_FMT_XBGR32 &&
	    fsize->pixel_format != V4L2_PIX_FMT_RGBX32 &&
	    fsize->pixel_format != V4L2_PIX_FMT_H264 &&
	    fsize->pixel_format != V4L2_PIX_FMT_JPEG)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = CEDRUS_ENC_MIN_WIDTH;
	fsize->stepwise.max_width = CEDRUS_ENC_MAX_WIDTH;
	/* Any even size: the buffer is padded to whole MBs, the SPS crops */
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = CEDRUS_ENC_MIN_HEIGHT;
	fsize->stepwise.max_height = CEDRUS_ENC_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;

	return 0;
}

/*
 * The OUTPUT frame interval. Nothing in the engine uses it; the stateless
 * node's SPS carries it as VUI timing.
 */
static int cedrus_enc_g_parm(struct file *file, void *priv,
			     struct v4l2_streamparm *a)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;

	a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.output.timeperframe = ctx->timeperframe;
	return 0;
}

static int cedrus_enc_s_parm(struct file *file, void *priv,
			     struct v4l2_streamparm *a)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);
	struct v4l2_fract *tpf = &a->parm.output.timeperframe;

	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;

	if (!tpf->numerator || !tpf->denominator) {
		tpf->numerator = 1;
		tpf->denominator = 30;
	}
	ctx->timeperframe = *tpf;
	a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	return 0;
}

static int cedrus_enc_encoder_cmd(struct file *file, void *priv,
				  struct v4l2_encoder_cmd *cmd)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);

	return v4l2_m2m_ioctl_encoder_cmd(file, &ctx->fh, cmd);
}

static int cedrus_enc_try_encoder_cmd(struct file *file, void *priv,
				      struct v4l2_encoder_cmd *cmd)
{
	return v4l2_m2m_ioctl_try_encoder_cmd(file, priv, cmd);
}

static int cedrus_enc_subscribe_event(struct v4l2_fh *fh,
				      const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ioctl_ops cedrus_enc_ioctl_ops = {
	.vidioc_querycap		= cedrus_enc_querycap,

	.vidioc_enum_fmt_vid_out	= cedrus_enc_enum_fmt_out,
	.vidioc_g_fmt_vid_out		= cedrus_enc_g_fmt_out,
	.vidioc_try_fmt_vid_out		= cedrus_enc_try_fmt_out,
	.vidioc_s_fmt_vid_out		= cedrus_enc_s_fmt_out,

	.vidioc_enum_fmt_vid_cap	= cedrus_enc_enum_fmt_cap,
	.vidioc_g_fmt_vid_cap		= cedrus_enc_g_fmt_cap,
	.vidioc_try_fmt_vid_cap		= cedrus_enc_try_fmt_cap,
	.vidioc_s_fmt_vid_cap		= cedrus_enc_s_fmt_cap,

	.vidioc_enum_framesizes		= cedrus_enc_enum_framesizes,

	.vidioc_g_parm			= cedrus_enc_g_parm,
	.vidioc_s_parm			= cedrus_enc_s_parm,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_encoder_cmd		= cedrus_enc_encoder_cmd,
	.vidioc_try_encoder_cmd		= cedrus_enc_try_encoder_cmd,

	.vidioc_subscribe_event		= cedrus_enc_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* ------------------------------------------------------------------ */
/* VB2 queue operations                                                */
/* ------------------------------------------------------------------ */

static int cedrus_enc_queue_setup(struct vb2_queue *vq, unsigned int *nbufs,
				  unsigned int *nplanes, unsigned int sizes[],
				  struct device *alloc_devs[])
{
	struct cedrus_enc_ctx *ctx = vb2_get_drv_priv(vq);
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

static int cedrus_enc_buf_prepare(struct vb2_buffer *vb)
{
	struct cedrus_enc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format *pix_fmt;

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		pix_fmt = &ctx->src_fmt;
	else
		pix_fmt = &ctx->dst_fmt;

	if (vb2_plane_size(vb, 0) < pix_fmt->sizeimage)
		return -EINVAL;

	return 0;
}

static void cedrus_enc_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct cedrus_enc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	/* A capture buffer queued after the drain completed carries LAST */
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static const struct v4l2_event cedrus_enc_eos_event = {
	.type = V4L2_EVENT_EOS,
};

static void cedrus_enc_return_bufs(struct vb2_queue *vq,
				   enum vb2_buffer_state state)
{
	struct cedrus_enc_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
			if (!vbuf)
				return;
			/* A Request that never ran completes with its buffer */
			if (ctx->stateless)
				v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req,
							   &ctx->ctrl_handler);
		} else {
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
			if (!vbuf)
				return;
		}
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int cedrus_enc_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static void cedrus_enc_buf_request_complete(struct vb2_buffer *vb)
{
	struct cedrus_enc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_handler);
}

/*
 * level_idc for a V4L2 level, raised to the lowest level whose MaxFS
 * (H.264 Table A-1, in macroblocks) holds the picture: a level below
 * that would make the SPS claim a stream the picture size breaks.
 * Level 1b is coded as 1.1 (Baseline's constraint_set3 form is not used).
 */
static unsigned int cedrus_enc_level_idc(unsigned int level,
					 unsigned int frame_mbs)
{
	static const struct {
		u8 idc;
		u16 max_fs;
	} table[] = {
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_0] = { 10, 99 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_1B]  = { 11, 396 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_1] = { 11, 396 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_2] = { 12, 396 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_3] = { 13, 396 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_0] = { 20, 396 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_1] = { 21, 792 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_2] = { 22, 1620 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = { 30, 1620 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = { 31, 3600 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = { 32, 5120 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = { 40, 8192 },
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = { 41, 8192 },
	};
	unsigned int i = min_t(unsigned int, level, ARRAY_SIZE(table) - 1);

	while (i < ARRAY_SIZE(table) - 1 && table[i].max_fs < frame_mbs)
		i++;

	return table[i].idc;
}

/* ------------------------------------------------------------------ */
/* Stateless interface: the V4L2 H.264 encode core                     */
/* ------------------------------------------------------------------ */

/*
 * The core writes AUD, SPS, PPS and the slice header through these: every
 * bit goes into the VLE with put_bits, so the slice data the engine codes
 * after them continues at whatever bit the header ended on, and the engine's
 * own emulation prevention covers the RBSP. Start codes and NAL unit
 * headers (bits_raw) go in with it turned off.
 */
static int cedrus_enc_sl_put(struct v4l2_h264_enc_rbsp *rbsp, u32 value,
			     unsigned char bits_count, bool raw)
{
	struct cedrus_enc_ctx *ctx = rbsp->private_data;
	struct cedrus_dev *dev = ctx->dev;
	unsigned int left = bits_count;
	unsigned int chunk;

	if (bits_count > 32)
		return -EINVAL;

	if (raw)
		cedrus_h264_enc_emulation_prevention(dev, false);

	/* One put_bits carries at most 31 bits: write 16 at a time */
	while (left) {
		chunk = min(left, 16u);
		cedrus_h264_enc_put_bits(dev, (value >> (left - chunk)) &
					 GENMASK(chunk - 1, 0), chunk);
		left -= chunk;
	}

	if (raw)
		cedrus_h264_enc_emulation_prevention(dev, true);

	rbsp->bits_count += bits_count;
	rbsp->bit_offset = (rbsp->bit_offset + bits_count) % 8;

	return 0;
}

static int cedrus_enc_sl_bits_raw(struct v4l2_h264_enc_rbsp *rbsp, u32 value,
				  unsigned char bits_count)
{
	return cedrus_enc_sl_put(rbsp, value, bits_count, true);
}

static int cedrus_enc_sl_bits(struct v4l2_h264_enc_rbsp *rbsp, u32 value,
			      unsigned char bits_count)
{
	return cedrus_enc_sl_put(rbsp, value, bits_count, false);
}

static const struct v4l2_h264_enc_rbsp_ops cedrus_enc_sl_rbsp_ops = {
	.bits_raw	= cedrus_enc_sl_bits_raw,
	.bits		= cedrus_enc_sl_bits,
};

/*
 * The core writes every header field the request asks for; what has to
 * be rewritten is only what the engine does not code:
 *
 *  - Baseline or Main, 4:2:0 8-bit frames: no 8x8 transform, weighted
 *    prediction, scaling matrices, slice groups or B slices;
 *  - one reference in list 0 (the engine has one reference picture), so
 *    no active-count above 1 and no list modification;
 *  - no register is known for cabac_init_idc, the deblocking mode or its
 *    offsets, or constrained intra prediction: the engine codes as the
 *    stateful node's headers say (0, on, 0, 0, off), so they are rewritten
 *    to that;
 *  - chroma_qp_index_offset 4 (CEDRUS_ENC_CHROMA_QP_OFFSET);
 *  - QPs within the stateful node's range.
 *
 * The core returns the rewritten values to userspace through the controls.
 */
static int cedrus_enc_sl_state_constrain(struct v4l2_h264_enc *enc,
					 struct v4l2_h264_enc_state *state)
{
	struct v4l2_ctrl_h264_sps *sps = &state->sps;
	struct v4l2_ctrl_h264_pps *pps = &state->pps;
	struct v4l2_ctrl_h264_encode_params *encode = &state->encode;

	/* SPS */

	if (sps->profile_idc != 66 && sps->profile_idc != 77) {
		sps->profile_idc =
			pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE ?
			77 : 66;
		sps->constraint_set_flags &= V4L2_H264_SPS_CONSTRAINT_SET3_FLAG;
	}

	if (V4L2_H264_SPS_HAS_CHROMA_FORMAT(sps)) {
		sps->chroma_format_idc = 1;
		sps->flags &= ~V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE;
		sps->bit_depth_luma_minus8 = 0;
		sps->bit_depth_chroma_minus8 = 0;
		sps->flags &= ~V4L2_H264_SPS_FLAG_QPPRIME_Y_ZERO_TRANSFORM_BYPASS;
	}

	/* The core computes POC types 0 and 2 */
	if (sps->pic_order_cnt_type == 1)
		sps->pic_order_cnt_type = 2;

	if (!sps->max_num_ref_frames)
		sps->max_num_ref_frames = 1;
	else if (sps->max_num_ref_frames > CEDRUS_ENC_SL_MAX_REFS)
		sps->max_num_ref_frames = CEDRUS_ENC_SL_MAX_REFS;

	sps->flags &= ~(V4L2_H264_SPS_FLAG_GAPS_IN_FRAME_NUM_VALUE_ALLOWED |
			V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD);
	sps->flags |= V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY;

	/* PPS */

	/* Baseline has no CABAC. */
	if (sps->profile_idc == 66)
		pps->flags &= ~V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;

	pps->flags &= ~(V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT |
			V4L2_H264_PPS_FLAG_WEIGHTED_PRED |
			V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT |
			V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE |
			V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT |
			V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED);

	pps->num_slice_groups_minus1 = 0;
	pps->num_ref_idx_l0_default_active_minus1 = 0;
	pps->num_ref_idx_l1_default_active_minus1 = 0;
	pps->weighted_bipred_idc = 0;
	pps->chroma_qp_index_offset = CEDRUS_ENC_CHROMA_QP_OFFSET;
	pps->second_chroma_qp_index_offset = CEDRUS_ENC_CHROMA_QP_OFFSET;

	/* Encode */

	encode->pic_parameter_set_id = pps->pic_parameter_set_id;
	encode->colour_plane_id = 0;

	if (encode->flags & V4L2_H264_ENCODE_FLAG_NUM_REF_IDX_ACTIVE_OVERRIDE) {
		encode->flags &= ~V4L2_H264_ENCODE_FLAG_NUM_REF_IDX_ACTIVE_OVERRIDE;
		encode->num_ref_idx_l0_active_minus1 = 0;
		encode->num_ref_idx_l1_active_minus1 = 0;
	}

	encode->flags &= ~(V4L2_H264_ENCODE_FLAG_FIELD_PIC |
			   V4L2_H264_ENCODE_FLAG_BOTTOM_FIELD |
			   V4L2_H264_ENCODE_FLAG_LONG_TERM_REFERENCE);

	encode->cabac_init_idc = 0;
	encode->disable_deblocking_filter_idc = 0;
	encode->slice_alpha_c0_offset_div2 = 0;
	encode->slice_beta_offset_div2 = 0;

	/* QP */

	state->qp_min = clamp(state->qp_min, CEDRUS_ENC_QP_MIN,
			      CEDRUS_ENC_QP_MAX);
	state->qp_max = clamp(state->qp_max, state->qp_min,
			      CEDRUS_ENC_QP_MAX);
	state->qp_i = clamp(state->qp_i, state->qp_min, state->qp_max);
	state->qp_p = clamp(state->qp_p, state->qp_min, state->qp_max);

	return 0;
}

static int cedrus_enc_sl_rec_buffer_alloc(struct v4l2_h264_enc *enc,
					  struct v4l2_h264_enc_rec_buffer *buffer)
{
	struct cedrus_enc_ctx *ctx = enc->private_data;
	struct cedrus_h264_enc_ref_buf *r;
	int ret;

	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	ret = cedrus_h264_enc_ref_buf_alloc(ctx->dev, &ctx->hw, r);
	if (ret) {
		kfree(r);
		return ret;
	}

	buffer->private_data = r;

	return 0;
}

static int cedrus_enc_sl_rec_buffer_free(struct v4l2_h264_enc *enc,
					 struct v4l2_h264_enc_rec_buffer *buffer)
{
	struct cedrus_enc_ctx *ctx = enc->private_data;
	struct cedrus_h264_enc_ref_buf *r = buffer->private_data;

	if (!r)
		return -EINVAL;

	cedrus_h264_enc_ref_buf_free(ctx->dev, r);
	kfree(r);
	buffer->private_data = NULL;

	return 0;
}

static const struct v4l2_h264_enc_ops cedrus_enc_sl_ops = {
	.state_constrain	= cedrus_enc_sl_state_constrain,
	.rec_buffer_alloc	= cedrus_enc_sl_rec_buffer_alloc,
	.rec_buffer_free	= cedrus_enc_sl_rec_buffer_free,
};

static int cedrus_enc_sl_start(struct cedrus_enc_ctx *ctx)
{
	struct v4l2_h264_enc *enc = &ctx->sl;

	/* The core sizes nothing: ctx->hw's width and height are set */
	enc->ops = &cedrus_enc_sl_ops;
	enc->rbsp_ops = &cedrus_enc_sl_rbsp_ops;
	enc->private_data = ctx;
	enc->format = &ctx->dst_fmt;
	enc->timeperframe = &ctx->timeperframe;
	enc->ctrl_handler = &ctx->ctrl_handler;
	enc->ref_slots_count_init = 1;
	enc->flags = V4L2_H264_ENC_FLAG_INTER_PRED;

	return v4l2_h264_enc_init(enc);
}

static int cedrus_enc_start_streaming(struct vb2_queue *vq,
				      unsigned int count)
{
	struct cedrus_enc_ctx *ctx = vb2_get_drv_priv(vq);
	struct cedrus_dev *dev = ctx->dev;
	int ret;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);

	if (!V4L2_TYPE_IS_OUTPUT(vq->type))
		return 0;

	ctx->jpeg = cedrus_enc_is_jpeg(ctx);
	if (ctx->jpeg && ctx->src_fmt.pixelformat != V4L2_PIX_FMT_NV12) {
		ret = -EINVAL;
		goto err_bufs;
	}

	ret = pm_runtime_resume_and_get(dev->dev);
	if (ret < 0)
		goto err_bufs;

	/* Stream-fixed parameters: the SPS/PPS carry them */
	ctx->hw.width = ctx->src_fmt.width;
	ctx->hw.height = ctx->src_fmt.height;
	ctx->hw.qp = clamp(ctx->qp, ctx->min_qp, ctx->max_qp);
	ctx->hw.gop_size = ctx->gop_size;
	ctx->hw.cabac = ctx->cabac;
	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_NV21:
		ctx->hw.input_fmt = VE_ISP_INPUT_FMT_NV21;
		break;
	case V4L2_PIX_FMT_XBGR32:
		ctx->hw.input_fmt = VE_ISP_INPUT_FMT_BGRX8888;
		break;
	case V4L2_PIX_FMT_RGBX32:
		ctx->hw.input_fmt = VE_ISP_INPUT_FMT_RGBX8888;
		break;
	case V4L2_PIX_FMT_NV12:
	default:
		ctx->hw.input_fmt = VE_ISP_INPUT_FMT_NV12;
		break;
	}

	switch (ctx->profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		ctx->hw.profile_idc = 77;
		break;
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
	default:
		ctx->hw.profile_idc = 66;
		/* Baseline mandates CAVLC */
		ctx->hw.cabac = false;
		break;
	}

	ctx->hw.level_idc = cedrus_enc_level_idc(ctx->level,
			DIV_ROUND_UP(ctx->hw.width, 16) *
			DIV_ROUND_UP(ctx->hw.height, 16));
	ctx->hw.stateless = ctx->stateless;

	ret = cedrus_h264_enc_start(dev, &ctx->hw);
	if (ret)
		goto err_pm;

	if (ctx->stateless) {
		ret = cedrus_enc_sl_start(ctx);
		if (ret)
			goto err_stop;
	} else {
		v4l2_ctrl_grab(ctx->ctrl_profile, true);
		v4l2_ctrl_grab(ctx->ctrl_level, true);
		v4l2_ctrl_grab(ctx->ctrl_entropy, true);
		/* I frames 2 QP below P frames, as the H.264 encode core's CBR */
		v4l2_enc_cbr_reset(&ctx->cbr, 2);
		ctx->rc_running = false;
	}

	ctx->sequence = 0;

	return 0;

err_stop:
	cedrus_h264_enc_stop(dev, &ctx->hw);
	memset(&ctx->hw, 0, sizeof(ctx->hw));
err_pm:
	pm_runtime_put(dev->dev);
err_bufs:
	cedrus_enc_return_bufs(vq, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void cedrus_enc_stop_streaming(struct vb2_queue *vq)
{
	struct cedrus_enc_ctx *ctx = vb2_get_drv_priv(vq);
	struct cedrus_dev *dev = ctx->dev;

	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);
	if (V4L2_TYPE_IS_OUTPUT(vq->type) &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &cedrus_enc_eos_event);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		/*
		 * The m2m core has waited for this context's job, so the
		 * engine no longer uses these buffers. Touch no register:
		 * the VE may be running a decoder job.
		 */
		if (ctx->stateless)
			v4l2_h264_enc_exit(&ctx->sl);
		cedrus_h264_enc_stop(dev, &ctx->hw);
		memset(&ctx->hw, 0, sizeof(ctx->hw));

		if (!ctx->stateless) {
			v4l2_ctrl_grab(ctx->ctrl_profile, false);
			v4l2_ctrl_grab(ctx->ctrl_level, false);
			v4l2_ctrl_grab(ctx->ctrl_entropy, false);
		}

		pm_runtime_put(dev->dev);
	}

	cedrus_enc_return_bufs(vq, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops cedrus_enc_vb2_ops = {
	.queue_setup		= cedrus_enc_queue_setup,
	.buf_prepare		= cedrus_enc_buf_prepare,
	.buf_queue		= cedrus_enc_buf_queue,
	.buf_out_validate	= cedrus_enc_buf_out_validate,
	.buf_request_complete	= cedrus_enc_buf_request_complete,
	.start_streaming	= cedrus_enc_start_streaming,
	.stop_streaming		= cedrus_enc_stop_streaming,
	.wait_prepare		= vb2_ops_wait_prepare,
	.wait_finish		= vb2_ops_wait_finish,
};

/* ------------------------------------------------------------------ */
/* M2M job                                                             */
/* ------------------------------------------------------------------ */

static void cedrus_enc_job_fail(struct cedrus_enc_ctx *ctx)
{
	struct vb2_v4l2_buffer *src_buf, *dst_buf;

	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (src_buf)
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
	if (dst_buf)
		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
	v4l2_m2m_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx);
}

/*
 * The stateless node's frame: apply the Request's controls, let the core
 * pick the frame's parameters and write its headers into the VLE, then
 * program the engine from the core's state. Does not trigger.
 */
static int cedrus_enc_sl_setup(struct cedrus_enc_ctx *ctx,
			       struct vb2_v4l2_buffer *src_buf,
			       struct vb2_v4l2_buffer *dst_buf,
			       dma_addr_t src_luma, dma_addr_t src_chroma,
			       dma_addr_t dst_addr, size_t dst_size)
{
	struct cedrus_dev *dev = ctx->dev;
	struct v4l2_h264_enc *enc = &ctx->sl;
	const struct v4l2_h264_enc_state *state = &enc->state_active;
	const struct v4l2_ctrl_h264_pps *pps = &state->pps;
	const struct v4l2_ctrl_h264_encode_params *encode = &state->encode;
	const struct v4l2_h264_enc_ref *ref = &enc->ref;
	struct cedrus_h264_enc_frame frame;
	int ret;

	v4l2_ctrl_request_setup(src_buf->vb2_buf.req_obj.req,
				&ctx->ctrl_handler);

	/* The core's header bits go into the VLE: it must be set up first */
	cedrus_h264_enc_vle_begin(dev, dst_addr, dst_size);

	ret = v4l2_h264_enc_step(enc, dst_buf);
	if (ret)
		return ret;

	frame.intra = encode->slice_type == V4L2_H264_SLICE_TYPE_I;
	frame.cabac = pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;
	frame.qp = 26 + pps->pic_init_qp_minus26 + encode->slice_qp_delta;
	frame.chroma_qp_offset = pps->chroma_qp_index_offset;
	frame.rec = ref->buffer_current.private_data;
	if (WARN_ON(!frame.rec))
		return -EINVAL;

	if (frame.intra) {
		frame.ref = frame.rec;
	} else {
		if (!ref->l0_active_count)
			return -EINVAL;
		frame.ref = ref->buffers[ref->l0[0].index].private_data;
		if (WARN_ON(!frame.ref))
			return -EINVAL;
	}

	cedrus_h264_enc_program(dev, &ctx->hw, &frame, src_luma, src_chroma);

	return 0;
}

/*
 * Called through cedrus_m2m_device_run(): the decoder and encoder share
 * m2m_dev, so no other VE job is running.
 */
void cedrus_enc_device_run(void *priv)
{
	struct cedrus_enc_ctx *ctx = priv;
	struct cedrus_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	dma_addr_t src_luma, src_chroma;
	dma_addr_t dst_addr;
	size_t dst_size;
	int ret;

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src_buf || !dst_buf) {
		v4l2_err(&dev->v4l2_dev, "enc: missing src or dst buffer\n");
		cedrus_enc_job_fail(ctx);
		return;
	}

	if (ctx->stateless) {
		src_luma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
		src_chroma = src_luma +
			     ctx->src_fmt.bytesperline * ctx->src_fmt.height;
		dst_addr = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
		dst_size = vb2_plane_size(&dst_buf->vb2_buf, 0);

		ret = cedrus_enc_sl_setup(ctx, src_buf, dst_buf, src_luma,
					  src_chroma, dst_addr, dst_size);
		/*
		 * The core has written back what it adapted; the Request
		 * completes here, as the decoder's does: the completion path
		 * runs in hard interrupt context, where the handler lock
		 * cannot be taken.
		 */
		v4l2_ctrl_request_complete(src_buf->vb2_buf.req_obj.req,
					   &ctx->ctrl_handler);
		if (ret) {
			v4l2_err(&dev->v4l2_dev, "enc: stateless setup failed: %d\n",
				 ret);
			cedrus_h264_enc_disable(dev);
			cedrus_enc_job_fail(ctx);
			return;
		}

		schedule_delayed_work(&dev->enc_watchdog_work,
				      msecs_to_jiffies(2000));
		cedrus_h264_enc_trigger(dev);
		return;
	}

	if (ctx->jpeg) {
		src_luma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
		src_chroma = src_luma +
			     ctx->src_fmt.bytesperline * ctx->src_fmt.height;
		dst_addr = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
		/* EOI goes after the scan: keep 2 bytes out of the VLE's reach */
		dst_size = vb2_plane_size(&dst_buf->vb2_buf, 0) - 2;

		cedrus_jpeg_enc_setup(dev, &ctx->hw, ctx->jpeg_quality,
				      src_luma, src_chroma, dst_addr, dst_size);
		schedule_delayed_work(&dev->enc_watchdog_work,
				      msecs_to_jiffies(2000));
		cedrus_jpeg_enc_trigger(dev);
		return;
	}

	/* Per-frame parameters */
	ctx->hw.qp = clamp(ctx->qp, ctx->min_qp, ctx->max_qp);
	if (ctx->hw.gop_size != ctx->gop_size) {
		/* A shorter period than the frames already coded starts a new GOP */
		ctx->hw.gop_size = ctx->gop_size;
		if (ctx->hw.p_count >= ctx->hw.gop_size)
			ctx->hw.p_count = 0;
	}
	if (ctx->force_key_frame) {
		ctx->hw.p_count = 0;
		ctx->force_key_frame = false;
	}

	/* Setup codes an IDR when p_count is 0 */
	ctx->rc_running = false;
	if (ctx->rc_enable && ctx->bitrate &&
	    !v4l2_enc_cbr_begin(&ctx->cbr, ctx->bitrate, &ctx->timeperframe,
				DIV_ROUND_UP(ctx->hw.width, 16) *
				DIV_ROUND_UP(ctx->hw.height, 16) * 256,
				ctx->hw.p_count == 0, ctx->min_qp,
				ctx->max_qp)) {
		ctx->hw.qp = clamp(v4l2_enc_cbr_qp(&ctx->cbr),
				   (int)ctx->min_qp, (int)ctx->max_qp);
		ctx->rc_running = true;
	}

	/*
	 * NV12: the luma plane, then chroma at bytesperline x visible height.
	 * XBGR32 is one plane; the ISP reads only the first address.
	 */
	src_luma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	src_chroma = src_luma +
		     ctx->src_fmt.bytesperline * ctx->src_fmt.height;

	dst_addr = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	dst_size = vb2_plane_size(&dst_buf->vb2_buf, 0);

	/*
	 * Every state change for this frame happens in setup, before the
	 * trigger; the completion path may run as soon as the trigger lands.
	 */
	ret = cedrus_h264_enc_setup(dev, &ctx->hw, src_luma, src_chroma,
				    dst_addr, dst_size);
	if (ret) {
		v4l2_err(&dev->v4l2_dev, "enc: setup failed: %d\n", ret);
		cedrus_h264_enc_disable(dev);
		cedrus_enc_job_fail(ctx);
		return;
	}

	schedule_delayed_work(&dev->enc_watchdog_work,
			      msecs_to_jiffies(2000));

	cedrus_h264_enc_trigger(dev);
}

/*
 * Encoder job completion: from cedrus_irq() when the running job is an
 * encoder context, or from the encoder watchdog.
 */
void cedrus_enc_irq_done(struct cedrus_dev *dev, enum cedrus_irq_status status)
{
	struct cedrus_enc_ctx *ctx;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	enum vb2_buffer_state state;
	unsigned int encoded_len = 0;
	void *priv;

	priv = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	if (!priv || !cedrus_priv_is_enc(dev, priv))
		return;
	ctx = priv;

	cedrus_h264_enc_irq_clear(dev);

	/*
	 * Read the coded length while the encoder is still selected: with
	 * VE_MODE off the AVC block reads back 0.
	 */
	if (status == CEDRUS_IRQ_OK && ctx->jpeg) {
		dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
		if (dst_buf)
			encoded_len = cedrus_jpeg_enc_finish(dev,
					vb2_plane_vaddr(&dst_buf->vb2_buf, 0),
					vb2_plane_size(&dst_buf->vb2_buf, 0));
		if (!encoded_len)
			status = CEDRUS_IRQ_ERROR;
	} else if (status == CEDRUS_IRQ_OK) {
		encoded_len = cedrus_h264_enc_get_length(dev, &ctx->hw);
	}

	/* The coded size goes back to the rate control (a failed frame's too) */
	if (ctx->rc_running) {
		v4l2_enc_cbr_end(&ctx->cbr, (u64)encoded_len * 8,
				 &ctx->timeperframe, ctx->min_qp, ctx->max_qp);
		ctx->rc_running = false;
	}

	/* Leave the encoder off for whichever job runs next */
	cedrus_h264_enc_disable(dev);

	if (status == CEDRUS_IRQ_OK) {
		state = VB2_BUF_STATE_DONE;
	} else {
		/*
		 * The decoder never sees this frame, but the reconstruction
		 * may have changed: restart from an IDR so P frames do not
		 * reference a picture the decoder does not have.
		 */
		ctx->hw.p_count = 0;
		state = VB2_BUF_STATE_ERROR;
	}

	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (src_buf && dst_buf) {
		/* TIMESTAMP_COPY: clients match an output to its input by it */
		v4l2_m2m_buf_copy_metadata(src_buf, dst_buf, false);
		dst_buf->sequence = ctx->sequence;
		src_buf->sequence = ctx->sequence;

		if (state == VB2_BUF_STATE_DONE) {
			vb2_set_plane_payload(&dst_buf->vb2_buf, 0,
					      encoded_len);
			if (ctx->stateless) {
				/*
				 * The core sets the frame-type flag and moves
				 * the reconstruction into its DPB.
				 */
				if (v4l2_h264_enc_complete(&ctx->sl, dst_buf))
					state = VB2_BUF_STATE_ERROR;
			} else if (ctx->jpeg) {
				dst_buf->flags |= V4L2_BUF_FLAG_KEYFRAME;
			} else {
				dst_buf->flags |= ctx->hw.last_idr ?
						  V4L2_BUF_FLAG_KEYFRAME :
						  V4L2_BUF_FLAG_PFRAME;
			}
		}

		/* The source buffer the stop command was queued behind */
		if (v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src_buf)) {
			dst_buf->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_event_queue_fh(&ctx->fh, &cedrus_enc_eos_event);
			v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		}

		v4l2_m2m_buf_done(src_buf, state);
		v4l2_m2m_buf_done(dst_buf, state);
		ctx->sequence++;
	} else {
		if (src_buf)
			v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
		if (dst_buf)
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
	}

	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
}

/* Encoder watchdog */
void cedrus_enc_watchdog(struct work_struct *work)
{
	struct cedrus_dev *dev;
	void *priv;

	dev = container_of(to_delayed_work(work),
			   struct cedrus_dev, enc_watchdog_work);

	priv = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	/* A decoder job now on the shared queue is not this watchdog's */
	if (!priv || !cedrus_priv_is_enc(dev, priv))
		return;

	v4l2_err(&dev->v4l2_dev, "enc: frame processing timed out!\n");
	/*
	 * The engine's state at the timeout, before the reset clears it: which
	 * engine is selected, whether the VLE took the header bits, and what
	 * the AVC status says.
	 */
	v4l2_err(&dev->v4l2_dev,
		 "enc: MODE=%08x VER=%08x PICINFO=%08x PARAM=%08x QP=%08x CTRL=%08x TRIG=%08x STATUS=%08x\n",
		 cedrus_read(dev, VE_MODE), cedrus_read(dev, VE_VERSION),
		 cedrus_read(dev, VE_AVC_ENC_PICINFO), cedrus_read(dev, VE_AVC_PARAM),
		 cedrus_read(dev, VE_AVC_QP), cedrus_read(dev, VE_AVC_CTRL),
		 cedrus_read(dev, VE_AVC_TRIGGER), cedrus_read(dev, VE_AVC_STATUS));
	v4l2_err(&dev->v4l2_dev,
		 "enc: VLE ADDR=%08x END=%08x OFFSET=%08x MAX=%08x LENGTH=%08x ISP SIZE=%08x CTRL=%08x\n",
		 cedrus_read(dev, VE_AVC_VLE_ADDR), cedrus_read(dev, VE_AVC_VLE_END),
		 cedrus_read(dev, VE_AVC_VLE_OFFSET), cedrus_read(dev, VE_AVC_VLE_MAX),
		 cedrus_read(dev, VE_AVC_VLE_LENGTH), cedrus_read(dev, VE_ISP_INPUT_SIZE),
		 cedrus_read(dev, VE_ISP_CTRL));
	cedrus_hw_reset(dev);

	cedrus_enc_irq_done(dev, CEDRUS_IRQ_ERROR);
}

/* ------------------------------------------------------------------ */
/* V4L2 controls                                                       */
/* ------------------------------------------------------------------ */

static int cedrus_enc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct cedrus_enc_ctx *ctx =
		container_of(ctrl->handler, struct cedrus_enc_ctx,
			     ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_H264_I_PERIOD:
		ctx->gop_size = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		ctx->profile = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		ctx->level = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE:
		ctx->cabac = (ctrl->val == V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
		ctx->min_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
		ctx->max_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		ctx->qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		ctx->rc_enable = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		/* CBR is the one mode offered */
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_key_frame = true;
		break;
	case V4L2_CID_JPEG_COMPRESSION_QUALITY:
		ctx->jpeg_quality = ctrl->val;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops cedrus_enc_ctrl_ops = {
	.s_ctrl = cedrus_enc_s_ctrl,
};

static int cedrus_enc_init_ctrls(struct cedrus_enc_ctx *ctx)
{
	struct v4l2_ctrl_handler *handler = &ctx->ctrl_handler;

	v4l2_ctrl_handler_init(handler, 13);

	v4l2_ctrl_new_std(handler, NULL,
			  V4L2_CID_MIN_BUFFERS_FOR_OUTPUT,
			  1, 1, 1, 1);

	/*
	 * GOP size (I-frame period). The period is the driver's own count
	 * (p_count): no register holds it, and frame_num is that count modulo
	 * max_frame_num (16, which H.264 lets wrap; POC type 2 follows it). So
	 * a long period is only a longer run of P frames; a client that wants
	 * an IDR when its content needs one (FORCE_KEY_FRAME) asks for one.
	 */
	v4l2_ctrl_new_std(handler, &cedrus_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_I_PERIOD,
			  1, 65535, 1, CEDRUS_ENC_DEFAULT_GOP);

	/*
	 * Constant QP by default: I_FRAME_QP applies to every frame, clamped
	 * to [MIN_QP, MAX_QP]. With FRAME_RC_ENABLE, frame-level constant
	 * bitrate: BITRATE over timeperframe (S_PARM) picks each frame's QP
	 * within [MIN_QP, MAX_QP].
	 */
	v4l2_ctrl_new_std(handler, &cedrus_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
			  1, 47, 1, CEDRUS_ENC_DEFAULT_QP);

	v4l2_ctrl_new_std(handler, &cedrus_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 0);
	v4l2_ctrl_new_std_menu(handler, &cedrus_enc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR,
			       ~BIT(V4L2_MPEG_VIDEO_BITRATE_MODE_CBR),
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	v4l2_ctrl_new_std(handler, &cedrus_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE,
			  10000, 40000000, 1, CEDRUS_ENC_DEFAULT_BITRATE);

	v4l2_ctrl_new_std(handler, &cedrus_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
			  1, 47, 1, 1);

	v4l2_ctrl_new_std(handler, &cedrus_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
			  1, 47, 1, 47);

	/* Profile: Baseline or Main */
	ctx->ctrl_profile =
		v4l2_ctrl_new_std_menu(handler, &cedrus_enc_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
				       V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
				       ~(BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
					 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN)),
				       V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE);

	/*
	 * Level: every level up to 4.1 is accepted (GStreamer 1.22 offers
	 * min..max and fails to negotiate if one is refused); start_streaming
	 * raises it to the lowest level whose frame size fits the picture.
	 */
	ctx->ctrl_level =
		v4l2_ctrl_new_std_menu(handler, &cedrus_enc_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_H264_LEVEL,
				       V4L2_MPEG_VIDEO_H264_LEVEL_4_1,
				       0,
				       V4L2_MPEG_VIDEO_H264_LEVEL_4_0);

	/* Entropy mode: CAVLC or CABAC */
	ctx->ctrl_entropy =
		v4l2_ctrl_new_std_menu(handler, &cedrus_enc_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
				       V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC,
				       0,
				       V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CAVLC);

	/* Force key frame */
	v4l2_ctrl_new_std(handler, &cedrus_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
			  0, 0, 0, 0);

	/* JPEG: the IJG scaling of the Annex K quantization tables */
	v4l2_ctrl_new_std(handler, &cedrus_enc_ctrl_ops,
			  V4L2_CID_JPEG_COMPRESSION_QUALITY,
			  1, 100, 1, CEDRUS_JPEG_ENC_DEFAULT_QUALITY);

	if (handler->error)
		return handler->error;

	return 0;
}

/*
 * The stateless node's controls: what the V4L2 H.264 encode core reads from
 * the handler (v4l2-h264-enc.c state_prepare*(), rbsp_update()). Constant
 * QP, CBR and CQ rate control; VBR is not offered (the core's VBR needs
 * BITRATE_PEAK, and no encoder here is gated on it).
 */
static int cedrus_enc_init_ctrls_sl(struct cedrus_enc_ctx *ctx)
{
	struct v4l2_ctrl_handler *handler = &ctx->ctrl_handler;
	static const struct v4l2_ctrl_config compound[] = {
		{ .id = V4L2_CID_STATELESS_H264_SPS },
		{ .id = V4L2_CID_STATELESS_H264_PPS },
		{ .id = V4L2_CID_STATELESS_H264_ENCODE_PARAMS },
	};
	unsigned int i;

	v4l2_ctrl_handler_init(handler, 16);

	for (i = 0; i < ARRAY_SIZE(compound); i++)
		v4l2_ctrl_new_custom(handler, &compound[i], NULL);

	v4l2_ctrl_new_std_menu(handler, NULL,
			       V4L2_CID_STATELESS_H264_START_CODE,
			       V4L2_STATELESS_H264_START_CODE_ANNEX_B,
			       ~BIT(V4L2_STATELESS_H264_START_CODE_ANNEX_B),
			       V4L2_STATELESS_H264_START_CODE_ANNEX_B);

	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_MPEG_VIDEO_AU_DELIMITER,
			  0, 1, 1, 0);
	v4l2_ctrl_new_std(handler, NULL,
			  V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 0, 1, 1, 1);

	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE,
			  0, 1, 1, 0);
	v4l2_ctrl_new_std_menu(handler, NULL, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CQ,
			       BIT(V4L2_MPEG_VIDEO_BITRATE_MODE_VBR),
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_MPEG_VIDEO_BITRATE,
			  10000, 40000000, 1, 4000000);
	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY,
			  0, 100, 1, 50);

	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
			  CEDRUS_ENC_QP_MIN, CEDRUS_ENC_QP_MAX, 1,
			  CEDRUS_ENC_QP_MIN);
	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
			  CEDRUS_ENC_QP_MIN, CEDRUS_ENC_QP_MAX, 1,
			  CEDRUS_ENC_QP_MAX);
	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
			  CEDRUS_ENC_QP_MIN, CEDRUS_ENC_QP_MAX, 1,
			  CEDRUS_ENC_DEFAULT_QP);
	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
			  CEDRUS_ENC_QP_MIN, CEDRUS_ENC_QP_MAX, 1,
			  CEDRUS_ENC_DEFAULT_QP);

	return handler->error;
}

/* ------------------------------------------------------------------ */
/* Queue init helper                                                   */
/* ------------------------------------------------------------------ */

static int cedrus_enc_queue_init(void *priv, struct vb2_queue *src_vq,
				 struct vb2_queue *dst_vq)
{
	struct cedrus_enc_ctx *ctx = priv;
	int ret;

	/* OUTPUT queue: NV12 raw frames */
	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	/* v4l2_m2m_buf_queue() links each buffer through struct v4l2_m2m_buffer's list */
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &cedrus_enc_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = ctx->dev->dev;
	/* The stateless node takes a frame's parameters in a Request */
	src_vq->supports_requests = ctx->stateless;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	/* CAPTURE queue: H.264 bitstream */
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &cedrus_enc_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;

	return vb2_queue_init(dst_vq);
}

/* ------------------------------------------------------------------ */
/* File operations                                                     */
/* ------------------------------------------------------------------ */

static int cedrus_enc_open(struct file *file)
{
	struct cedrus_dev *dev = video_drvdata(file);
	struct cedrus_enc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;

	/* Set default formats */
	ctx->src_fmt.width = CEDRUS_ENC_DEFAULT_WIDTH;
	ctx->src_fmt.height = CEDRUS_ENC_DEFAULT_HEIGHT;
	cedrus_enc_prepare_src_format(&ctx->src_fmt);
	cedrus_enc_prepare_dst_format(&ctx->dst_fmt,
				      ctx->src_fmt.width,
				      ctx->src_fmt.height);

	/* Set default encoding parameters */
	ctx->qp = CEDRUS_ENC_DEFAULT_QP;
	ctx->gop_size = CEDRUS_ENC_DEFAULT_GOP;
	ctx->profile = V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE;
	ctx->level = V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
	ctx->cabac = false;
	ctx->min_qp = 1;
	ctx->max_qp = 47;
	ctx->jpeg_quality = CEDRUS_JPEG_ENC_DEFAULT_QUALITY;
	/* BITRATE's default: setting a control to its default calls no s_ctrl */
	ctx->bitrate = CEDRUS_ENC_DEFAULT_BITRATE;
	ctx->timeperframe = (struct v4l2_fract){ 1, 30 };
	ctx->stateless = READ_ONCE(h264_enc_stateless);

	/* Initialize controls */
	if (ctx->stateless)
		ret = cedrus_enc_init_ctrls_sl(ctx);
	else
		ret = cedrus_enc_init_ctrls(ctx);
	if (ret)
		goto err_free;

	/* Initialize V4L2 file handle */
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->fh.ctrl_handler = &ctx->ctrl_handler;

	/*
	 * M2M context on the decoder's queue: cedrus_m2m_device_run() tells
	 * the two apart by the fh, which must come first in both structs.
	 */
	BUILD_BUG_ON(offsetof(struct cedrus_enc_ctx, fh) != 0);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx,
					     cedrus_enc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}

	v4l2_fh_add(&ctx->fh, file);

	return 0;

err_fh:
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
err_free:
	kfree(ctx);
	return ret;
}

static int cedrus_enc_release(struct file *file)
{
	struct cedrus_enc_ctx *ctx = file_to_enc_ctx(file);

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations cedrus_enc_fops = {
	.owner		= THIS_MODULE,
	.open		= cedrus_enc_open,
	.release	= cedrus_enc_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* ------------------------------------------------------------------ */
/* Registration                                                        */
/* ------------------------------------------------------------------ */

int cedrus_enc_register(struct cedrus_dev *dev)
{
	struct video_device *vfd;
	int ret;

	/* The node's contexts go on dev->m2m_dev: probe creates it first */
	vfd = &dev->enc_vfd;
	memset(vfd, 0, sizeof(*vfd));
	strscpy(vfd->name, CEDRUS_ENC_NAME, sizeof(vfd->name));
	vfd->fops = &cedrus_enc_fops;
	vfd->ioctl_ops = &cedrus_enc_ioctl_ops;
	vfd->release = video_device_release_empty;
	vfd->v4l2_dev = &dev->v4l2_dev;
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	vfd->lock = &dev->dev_mutex;
	vfd->minor = -1;

	video_set_drvdata(vfd, dev);

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_err(&dev->v4l2_dev,
			 "Failed to register encoder video device: %d\n", ret);
		return ret;
	}
	dev->enc_registered = true;

	v4l2_info(&dev->v4l2_dev,
		  "Encoder registered as /dev/video%d\n", vfd->num);

	return 0;
}

void cedrus_enc_unregister(struct cedrus_dev *dev)
{
	if (dev->enc_registered) {
		video_unregister_device(&dev->enc_vfd);
		dev->enc_registered = false;
	}
}
