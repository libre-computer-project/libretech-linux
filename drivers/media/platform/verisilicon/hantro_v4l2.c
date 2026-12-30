// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU codec driver
 *
 * Copyright (C) 2018 Collabora, Ltd.
 * Copyright (C) 2018 Rockchip Electronics Co., Ltd.
 *	Alpha Lin <Alpha.Lin@rock-chips.com>
 *	Jeffy Chen <jeffy.chen@rock-chips.com>
 *
 * Copyright 2018 Google LLC.
 *	Tomasz Figa <tfiga@chromium.org>
 *
 * Based on s5p-mfc driver by Samsung Electronics Co., Ltd.
 * Copyright (C) 2010-2011 Samsung Electronics Co., Ltd.
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>

#include "hantro.h"
#include "hantro_hw.h"
#include "hantro_v4l2.h"

#define  HANTRO_DEFAULT_BIT_DEPTH 8

static int hantro_set_fmt_out(struct hantro_ctx *ctx,
			      struct v4l2_pix_format_mplane *pix_mp,
			      bool need_postproc);
static int hantro_set_fmt_cap(struct hantro_ctx *ctx,
			      struct v4l2_pix_format_mplane *pix_mp);

static const struct hantro_fmt *
hantro_get_formats(const struct hantro_ctx *ctx, unsigned int *num_fmts, bool need_postproc)
{
	const struct hantro_fmt *formats;

	if (need_postproc) {
		*num_fmts = 0;
		return NULL;
	}

	if (ctx->is_encoder) {
		formats = ctx->dev->variant->enc_fmts;
		*num_fmts = ctx->dev->variant->num_enc_fmts;
	} else {
		formats = ctx->dev->variant->dec_fmts;
		*num_fmts = ctx->dev->variant->num_dec_fmts;
	}

	return formats;
}

static const struct hantro_fmt *
hantro_get_postproc_formats(const struct hantro_ctx *ctx,
			    unsigned int *num_fmts)
{
	struct hantro_dev *vpu = ctx->dev;

	if (ctx->is_encoder || !vpu->variant->postproc_fmts ||
	    (ctx->field_pictures && vpu->variant->postproc_ops &&
	     vpu->variant->postproc_ops->frames_only)) {
		*num_fmts = 0;
		return NULL;
	}

	*num_fmts = ctx->dev->variant->num_postproc_fmts;
	return ctx->dev->variant->postproc_fmts;
}

int hantro_get_format_depth(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_P010:
	case V4L2_PIX_FMT_P010_4L4:
	case V4L2_PIX_FMT_NV15:
	case V4L2_PIX_FMT_NV15_4L4:
		return 10;
	default:
		return 8;
	}
}

static bool
hantro_check_depth_match(const struct hantro_fmt *fmt, int bit_depth)
{
	int fmt_depth;

	if (!fmt->match_depth && !fmt->postprocessed)
		return true;

	/* 0 means default depth, which is 8 */
	if (!bit_depth)
		bit_depth = HANTRO_DEFAULT_BIT_DEPTH;

	fmt_depth = hantro_get_format_depth(fmt->fourcc);

	/*
	 * Allow only downconversion for postproc formats for now.
	 * It may be possible to relax that on some HW.
	 */
	if (!fmt->match_depth)
		return fmt_depth <= bit_depth;

	return fmt_depth == bit_depth;
}

/*
 * Whether an encoder's raw format is one only the H.264 encoder reads: RGB
 * (only it programs the RGB-to-YUV conversion) and NV12 in one buffer (only
 * it points the chroma input past the luma).  JPEG and VP8 program the first
 * plane alone.
 */
static bool hantro_enc_fmt_h264_only(const struct hantro_fmt *fmt)
{
	return fmt->enc_fmt == ROCKCHIP_VPU_ENC_FMT_RGB888 ||
	       fmt->fourcc == V4L2_PIX_FMT_NV12;
}

/*
 * A decoder raw format tied to one coded format is offered only with it.  An
 * encoder raw format only the H.264 encoder reads is offered only while the
 * coded format is H.264, so ENUM_FMT and TRY_FMT do not hand a client a
 * format that start_streaming would then refuse.
 */
static bool
hantro_fmt_available(const struct hantro_ctx *ctx, const struct hantro_fmt *fmt)
{
	if (ctx->is_encoder)
		return fmt->codec_mode != HANTRO_MODE_NONE ||
		       !hantro_enc_fmt_h264_only(fmt) || !ctx->vpu_dst_fmt ||
		       ctx->vpu_dst_fmt->codec_mode == HANTRO_MODE_H264_ENC;
	if (!fmt->dec_src_fourcc)
		return true;

	return ctx->vpu_src_fmt &&
	       ctx->vpu_src_fmt->fourcc == fmt->dec_src_fourcc;
}

/* The bit of hantro_variant.codec for a mode, 0 for a mode that is no codec */
static unsigned int hantro_mode_codec(enum hantro_codec_mode mode)
{
	switch (mode) {
	case HANTRO_MODE_JPEG_ENC:
		return HANTRO_JPEG_ENCODER;
	case HANTRO_MODE_H264_ENC:
	case HANTRO_MODE_H264_SL_ENC:
		return HANTRO_H264_ENCODER;
	case HANTRO_MODE_VP8_ENC:
		return HANTRO_VP8_ENCODER;
	case HANTRO_MODE_H264_DEC:
		return HANTRO_H264_DECODER;
	case HANTRO_MODE_MPEG2_DEC:
		return HANTRO_MPEG2_DECODER;
	case HANTRO_MODE_VP8_DEC:
		return HANTRO_VP8_DECODER;
	case HANTRO_MODE_HEVC_DEC:
		return HANTRO_HEVC_DECODER;
	case HANTRO_MODE_VP9_DEC:
		return HANTRO_VP9_DECODER;
	case HANTRO_MODE_AV1_DEC:
		return HANTRO_AV1_DECODER;
	case HANTRO_MODE_JPEG_DEC:
		return HANTRO_JPEG_DECODER;
	case HANTRO_MODE_MPEG4_DEC:
		return HANTRO_MPEG4_DECODER;
	default:
		return 0;
	}
}

/*
 * Variants share format tables, so a table can have a coded format that this
 * variant has no codec for. It is not offered, not even with
 * V4L2_FMTDESC_FLAG_ENUM_ALL.
 */
static bool hantro_fmt_has_codec(const struct hantro_ctx *ctx,
				 const struct hantro_fmt *fmt)
{
	return fmt->codec_mode == HANTRO_MODE_NONE ||
	       ctx->dev->variant->codec & hantro_mode_codec(fmt->codec_mode);
}

static const struct hantro_fmt *
hantro_find_format(const struct hantro_ctx *ctx, u32 fourcc)
{
	const struct hantro_fmt *formats;
	unsigned int i, num_fmts;

	formats = hantro_get_formats(ctx, &num_fmts, HANTRO_AUTO_POSTPROC);
	for (i = 0; i < num_fmts; i++)
		if (formats[i].fourcc == fourcc &&
		    hantro_fmt_has_codec(ctx, &formats[i]) &&
		    hantro_fmt_available(ctx, &formats[i]))
			return &formats[i];

	formats = hantro_get_postproc_formats(ctx, &num_fmts);
	for (i = 0; i < num_fmts; i++)
		if (formats[i].fourcc == fourcc)
			return &formats[i];
	return NULL;
}

static int
hantro_set_reference_frames_format(struct hantro_ctx *ctx)
{
	const struct hantro_fmt *fmt;
	int dst_bit_depth = hantro_get_format_depth(ctx->vpu_dst_fmt->fourcc);

	fmt = hantro_get_default_fmt(ctx, false, dst_bit_depth, HANTRO_AUTO_POSTPROC);
	if (!fmt)
		return -EINVAL;

	ctx->ref_fmt.width = ctx->src_fmt.width;
	ctx->ref_fmt.height = ctx->src_fmt.height;

	v4l2_apply_frmsize_constraints(&ctx->ref_fmt.width, &ctx->ref_fmt.height, &fmt->frmsize);
	return v4l2_fill_pixfmt_mp(&ctx->ref_fmt, fmt->fourcc,
				   ctx->ref_fmt.width, ctx->ref_fmt.height);
}

const struct hantro_fmt *
hantro_get_default_fmt(const struct hantro_ctx *ctx, bool bitstream,
		       int bit_depth, bool need_postproc)
{
	const struct hantro_fmt *formats;
	unsigned int i, num_fmts;

	formats = hantro_get_formats(ctx, &num_fmts, need_postproc);
	for (i = 0; i < num_fmts; i++) {
		if (bitstream == (formats[i].codec_mode !=
				  HANTRO_MODE_NONE) &&
		    hantro_fmt_has_codec(ctx, &formats[i]) &&
		    hantro_check_depth_match(&formats[i], bit_depth) &&
		    !formats[i].dec_src_fourcc)
			return &formats[i];
	}

	formats = hantro_get_postproc_formats(ctx, &num_fmts);
	for (i = 0; i < num_fmts; i++) {
		if (bitstream == (formats[i].codec_mode !=
				  HANTRO_MODE_NONE) &&
		    hantro_check_depth_match(&formats[i], bit_depth))
			return &formats[i];
	}

	return NULL;
}

static int vidioc_querycap(struct file *file, void *priv,
			   struct v4l2_capability *cap)
{
	struct hantro_dev *vpu = video_drvdata(file);
	struct video_device *vdev = video_devdata(file);

	strscpy(cap->driver, vpu->dev->driver->name, sizeof(cap->driver));
	strscpy(cap->card, vdev->name, sizeof(cap->card));
	return 0;
}

static bool hantro_is_jpeg_dec(const struct hantro_ctx *ctx)
{
	return !ctx->is_encoder && ctx->vpu_src_fmt &&
	       ctx->vpu_src_fmt->codec_mode == HANTRO_MODE_JPEG_DEC;
}

static int vidioc_enum_framesizes(struct file *file, void *priv,
				  struct v4l2_frmsizeenum *fsize)
{
	struct hantro_ctx *ctx = file_to_ctx(file);
	const struct hantro_fmt *fmt;

	fmt = hantro_find_format(ctx, fsize->pixel_format);
	if (!fmt) {
		vpu_debug(0, "unsupported bitstream format (%08x)\n",
			  fsize->pixel_format);
		return -EINVAL;
	}

	/* For non-coded formats check if postprocessing scaling is possible */
	if (fmt->codec_mode == HANTRO_MODE_NONE) {
		if (hantro_needs_postproc(ctx, fmt))
			return hanto_postproc_enum_framesizes(ctx, fsize);
		else
			return -ENOTTY;
	} else if (fsize->index != 0) {
		vpu_debug(0, "invalid frame size index (expected 0, got %d)\n",
			  fsize->index);
		return -EINVAL;
	}

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise = fmt->frmsize;
	/*
	 * A picture of any size: S_FMT rounds it up to whole macroblocks, and
	 * the rest is cropped away (G_SELECTION).
	 */
	if (fmt->codec_mode == HANTRO_MODE_JPEG_DEC) {
		fsize->stepwise.step_width = 1;
		fsize->stepwise.step_height = 1;
	}

	return 0;
}

static int vidioc_enum_frameintervals(struct file *file, void *priv,
				      struct v4l2_frmivalenum *fival)
{
	struct v4l2_frmsizeenum fsize = { 0 };
	unsigned int width = fival->width;
	unsigned int height = fival->height;
	int ret;

	if (fival->index > 0)
		return -EINVAL;

	/* First check that the provided format and dimensions are valid. */
	fsize.pixel_format = fival->pixel_format;
	ret = vidioc_enum_framesizes(file, priv, &fsize);
	if (ret)
		return ret;

	if (width < fsize.stepwise.min_width ||
	    width > fsize.stepwise.max_width ||
	    height < fsize.stepwise.min_height ||
	    height > fsize.stepwise.max_height)
		return -EINVAL;

	/* Any possible frame interval is acceptable. */
	fival->type = V4L2_FRMIVAL_TYPE_CONTINUOUS;
	fival->stepwise.min.numerator = 1;
	fival->stepwise.min.denominator = USHRT_MAX;
	fival->stepwise.max.numerator = USHRT_MAX;
	fival->stepwise.max.denominator = 1;
	fival->stepwise.step.numerator = 1;
	fival->stepwise.step.denominator = 1;

	return 0;
}

static int vidioc_enum_fmt(struct file *file, void *priv,
			   struct v4l2_fmtdesc *f, bool capture)

{
	struct hantro_ctx *ctx = file_to_ctx(file);
	const struct hantro_fmt *fmt, *formats;
	unsigned int num_fmts, i, j = 0;
	bool skip_mode_none, enum_all_formats;
	u32 index = f->index & ~V4L2_FMTDESC_FLAG_ENUM_ALL;
	bool need_postproc = ctx->need_postproc;

	/*
	 * If the V4L2_FMTDESC_FLAG_ENUM_ALL flag is set, we want to enumerate all
	 * hardware supported pixel formats
	 */
	enum_all_formats = !!(f->index & V4L2_FMTDESC_FLAG_ENUM_ALL);
	f->index = index;

	if (enum_all_formats)
		need_postproc = HANTRO_AUTO_POSTPROC;

	/*
	 * When dealing with an encoder:
	 *  - on the capture side we want to filter out all MODE_NONE formats.
	 *  - on the output side we want to filter out all formats that are
	 *    not MODE_NONE.
	 * When dealing with a decoder:
	 *  - on the capture side we want to filter out all formats that are
	 *    not MODE_NONE.
	 *  - on the output side we want to filter out all MODE_NONE formats.
	 */
	skip_mode_none = capture == ctx->is_encoder;

	formats = hantro_get_formats(ctx, &num_fmts, need_postproc);
	for (i = 0; i < num_fmts; i++) {
		bool mode_none = formats[i].codec_mode == HANTRO_MODE_NONE;
		fmt = &formats[i];

		if (skip_mode_none == mode_none)
			continue;
		if (!hantro_fmt_has_codec(ctx, fmt))
			continue;
		if (!hantro_check_depth_match(fmt, ctx->bit_depth) && !enum_all_formats)
			continue;
		if (!hantro_fmt_available(ctx, fmt) && !enum_all_formats)
			continue;
		if (j == index) {
			f->pixelformat = fmt->fourcc;
			return 0;
		}
		++j;
	}

	/*
	 * Enumerate post-processed formats. As per the specification,
	 * we enumerated these formats after natively decoded formats
	 * as a hint for applications on what's the preferred fomat.
	 */
	if (!capture)
		return -EINVAL;
	formats = hantro_get_postproc_formats(ctx, &num_fmts);
	for (i = 0; i < num_fmts; i++) {
		fmt = &formats[i];

		if (!hantro_check_depth_match(fmt, ctx->bit_depth) && !enum_all_formats)
			continue;
		if (j == index) {
			f->pixelformat = fmt->fourcc;
			return 0;
		}
		++j;
	}

	return -EINVAL;
}

static int vidioc_enum_fmt_vid_cap(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	return vidioc_enum_fmt(file, priv, f, true);
}

static int vidioc_enum_fmt_vid_out(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	return vidioc_enum_fmt(file, priv, f, false);
}

static int vidioc_g_fmt_out_mplane(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct hantro_ctx *ctx = file_to_ctx(file);

	vpu_debug(4, "f->type = %d\n", f->type);

	*pix_mp = ctx->src_fmt;

	return 0;
}

static int vidioc_g_fmt_cap_mplane(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct hantro_ctx *ctx = file_to_ctx(file);

	vpu_debug(4, "f->type = %d\n", f->type);

	*pix_mp = ctx->dst_fmt;

	/*
	 * An encoder that converts RGB input itself makes full-range YUV by
	 * one of two matrices (rockchip_vpu2_hw_h264_enc.c,
	 * h264_enc_rgb_conversion()), and says so in its SPS. Report the coded
	 * stream as it is, whatever the program set on the raw format.
	 */
	if (ctx->is_encoder &&
	    ctx->vpu_src_fmt->enc_fmt == ROCKCHIP_VPU_ENC_FMT_RGB888) {
		pix_mp->ycbcr_enc = hantro_enc_rgb_709(&ctx->src_fmt) ?
				    V4L2_YCBCR_ENC_709 : V4L2_YCBCR_ENC_601;
		pix_mp->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	}

	return 0;
}

static int hantro_try_fmt(const struct hantro_ctx *ctx,
			  struct v4l2_pix_format_mplane *pix_mp,
			  enum v4l2_buf_type type)
{
	const struct hantro_fmt *fmt;
	const struct hantro_fmt *vpu_fmt;
	bool capture = V4L2_TYPE_IS_CAPTURE(type);
	bool coded;

	coded = capture == ctx->is_encoder;

	vpu_debug(4, "trying format %p4cc\n", &pix_mp->pixelformat);

	fmt = hantro_find_format(ctx, pix_mp->pixelformat);
	/* The raw formats are for the one queue, the coded ones for the other. */
	if (!fmt || coded != (fmt->codec_mode != HANTRO_MODE_NONE)) {
		fmt = hantro_get_default_fmt(ctx, coded, HANTRO_DEFAULT_BIT_DEPTH, HANTRO_AUTO_POSTPROC);
		pix_mp->pixelformat = fmt->fourcc;
	}

	if (coded) {
		pix_mp->num_planes = 1;
		vpu_fmt = fmt;
	} else if (ctx->is_encoder) {
		vpu_fmt = hantro_find_format(ctx, ctx->dst_fmt.pixelformat);
	} else {
		/*
		 * Width/height on the CAPTURE end of a decoder are ignored and
		 * replaced by the OUTPUT ones.
		 */
		pix_mp->width = ctx->src_fmt.width;
		pix_mp->height = ctx->src_fmt.height;
		vpu_fmt = fmt;
	}

	pix_mp->field = V4L2_FIELD_NONE;

	v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height,
				       &vpu_fmt->frmsize);

	if (!coded) {
		/* Fill remaining fields */
		v4l2_fill_pixfmt_mp(pix_mp, fmt->fourcc, pix_mp->width,
				    pix_mp->height);
		if (ctx->vpu_src_fmt->fourcc == V4L2_PIX_FMT_H264_SLICE &&
		    !hantro_needs_postproc(ctx, fmt))
			pix_mp->plane_fmt[0].sizeimage +=
				hantro_h264_mv_size(pix_mp->width,
						    pix_mp->height);
		else if (ctx->vpu_src_fmt->fourcc == V4L2_PIX_FMT_VP9_FRAME &&
			 !hantro_needs_postproc(ctx, fmt))
			pix_mp->plane_fmt[0].sizeimage +=
				hantro_vp9_mv_size(pix_mp->width,
						   pix_mp->height);
		else if (ctx->vpu_src_fmt->fourcc == V4L2_PIX_FMT_HEVC_SLICE &&
			 !hantro_needs_postproc(ctx, fmt))
			pix_mp->plane_fmt[0].sizeimage +=
				hantro_hevc_mv_size(pix_mp->width,
						    pix_mp->height);
		else if (ctx->vpu_src_fmt->fourcc == V4L2_PIX_FMT_AV1_FRAME &&
			 !hantro_needs_postproc(ctx, fmt))
			pix_mp->plane_fmt[0].sizeimage +=
				hantro_av1_mv_size(pix_mp->width,
						   pix_mp->height);
	} else if (!pix_mp->plane_fmt[0].sizeimage) {
		/*
		 * For coded formats the application can specify
		 * sizeimage. If the application passes a zero sizeimage,
		 * let's default to the maximum frame size.
		 */
		pix_mp->plane_fmt[0].sizeimage = fmt->header_size +
			pix_mp->width * pix_mp->height * fmt->max_depth;
	}

	return 0;
}

static int vidioc_try_fmt_cap_mplane(struct file *file, void *priv,
				     struct v4l2_format *f)
{
	return hantro_try_fmt(file_to_ctx(file), &f->fmt.pix_mp, f->type);
}

static int vidioc_try_fmt_out_mplane(struct file *file, void *priv,
				     struct v4l2_format *f)
{
	return hantro_try_fmt(file_to_ctx(file), &f->fmt.pix_mp, f->type);
}

static void
hantro_reset_fmt(struct v4l2_pix_format_mplane *fmt,
		 const struct hantro_fmt *vpu_fmt)
{
	memset(fmt, 0, sizeof(*fmt));

	fmt->pixelformat = vpu_fmt->fourcc;
	fmt->field = V4L2_FIELD_NONE;

	if (fmt->pixelformat == V4L2_PIX_FMT_JPEG) {
		fmt->colorspace = V4L2_COLORSPACE_JPEG;
		fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(fmt->colorspace);
		fmt->quantization =
			V4L2_MAP_QUANTIZATION_DEFAULT(false, fmt->colorspace,
						      fmt->ycbcr_enc);
		fmt->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(fmt->colorspace);
	} else {
		fmt->colorspace = V4L2_COLORSPACE_DEFAULT;
		fmt->ycbcr_enc = V4L2_XFER_FUNC_DEFAULT;
		fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
		fmt->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	}
}

static void
hantro_reset_encoded_fmt(struct hantro_ctx *ctx)
{
	const struct hantro_fmt *vpu_fmt;
	struct v4l2_pix_format_mplane fmt;

	vpu_fmt = hantro_get_default_fmt(ctx, true, HANTRO_DEFAULT_BIT_DEPTH, HANTRO_AUTO_POSTPROC);
	if (!vpu_fmt)
		return;

	hantro_reset_fmt(&fmt, vpu_fmt);
	fmt.width = vpu_fmt->frmsize.min_width;
	fmt.height = vpu_fmt->frmsize.min_height;
	if (ctx->is_encoder)
		hantro_set_fmt_cap(ctx, &fmt);
	else
		hantro_set_fmt_out(ctx, &fmt, HANTRO_AUTO_POSTPROC);
}

int
hantro_reset_raw_fmt(struct hantro_ctx *ctx, int bit_depth, bool need_postproc)
{
	const struct hantro_fmt *raw_vpu_fmt, *old_vpu_src_fmt;
	struct v4l2_pix_format_mplane raw_fmt, *encoded_fmt;
	int ret;

	raw_vpu_fmt = hantro_get_default_fmt(ctx, false, bit_depth, need_postproc);
	if (!raw_vpu_fmt)
		return -EINVAL;

	old_vpu_src_fmt = ctx->vpu_src_fmt;

	if (ctx->is_encoder) {
		encoded_fmt = &ctx->dst_fmt;
		ctx->vpu_src_fmt = raw_vpu_fmt;
	} else {
		encoded_fmt = &ctx->src_fmt;
	}

	hantro_reset_fmt(&raw_fmt, raw_vpu_fmt);
	raw_fmt.width = encoded_fmt->width;
	raw_fmt.height = encoded_fmt->height;
	if (ctx->is_encoder)
		ret = hantro_set_fmt_out(ctx, &raw_fmt, need_postproc);
	else
		ret = hantro_set_fmt_cap(ctx, &raw_fmt);

	if (!ret) {
		ctx->bit_depth = bit_depth;
		ctx->need_postproc = need_postproc;
	} else if (ctx->is_encoder) {
		/*
		 * The raw format was NOT reset -- ctx->src_fmt still describes
		 * whatever the application set. Put ctx->vpu_src_fmt back so it
		 * keeps describing the same thing.
		 *
		 * hantro_set_fmt_out() returns -EBUSY for an encoder once the
		 * OUTPUT queue has buffers, which is exactly what happens when
		 * an application re-sets the (unchanged) CAPTURE format after
		 * REQBUFS -- v4l2-ctl does this on every streaming run. Leaving
		 * the assignment above committed then desynchronises the two:
		 * ctx->src_fmt says NV12M (2 planes) while ctx->vpu_src_fmt is
		 * the default YUV420M, so the encoder programs
		 * VEPU_REG_IN_IMG_CTRL_FMT = YUV420P and the hardware goes
		 * looking for a third plane in VEPU_REG_ADDR_IN_PLANE_2, which
		 * the 2-plane path never wrote. It reads IOVA 0 and the VPU
		 * IOMMU faults:
		 *   rk_iommu ff650800.iommu: Page fault at 0x280 of type read
		 * followed by a watchdog timeout, a stuck stall request and an
		 * IRQ storm that takes the whole block down.
		 */
		ctx->vpu_src_fmt = old_vpu_src_fmt;
	}

	return ret;
}

static void
hantro_reset_timeperframe(struct hantro_ctx *ctx)
{
	struct v4l2_fract *timeperframe = &ctx->src_timeperframe;
	struct v4l2_fract *timeperframe_propagate = &ctx->dst_timeperframe;

	timeperframe->numerator = 1;
	timeperframe->denominator = 25;

	*timeperframe_propagate = *timeperframe;
}

void hantro_reset_fmts(struct hantro_ctx *ctx)
{
	hantro_reset_encoded_fmt(ctx);
	hantro_reset_raw_fmt(ctx, HANTRO_DEFAULT_BIT_DEPTH, HANTRO_AUTO_POSTPROC);
	hantro_reset_timeperframe(ctx);
}

static void
hantro_update_requires_request(struct hantro_ctx *ctx, u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_JPEG:
		ctx->fh.m2m_ctx->out_q_ctx.q.requires_requests = false;
		break;
	case V4L2_PIX_FMT_MPEG2_SLICE:
	case V4L2_PIX_FMT_MPEG1_SLICE:
	case V4L2_PIX_FMT_MPEG4_SLICE:
	case V4L2_PIX_FMT_VP8_FRAME:
	case V4L2_PIX_FMT_H264_SLICE:
	case V4L2_PIX_FMT_HEVC_SLICE:
	case V4L2_PIX_FMT_VP9_FRAME:
		ctx->fh.m2m_ctx->out_q_ctx.q.requires_requests = true;
		break;
	default:
		break;
	}
}

static void
hantro_update_requires_hold_capture_buf(struct hantro_ctx *ctx, u32 fourcc)
{
	struct vb2_queue *vq;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
			     V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	switch (fourcc) {
	case V4L2_PIX_FMT_JPEG:
	case V4L2_PIX_FMT_MPEG4_SLICE:	/* interlaced VOPs are frame pictures */
	case V4L2_PIX_FMT_MPEG1_SLICE:	/* MPEG-1 has frame pictures only */
	case V4L2_PIX_FMT_VP8_FRAME:
	case V4L2_PIX_FMT_HEVC_SLICE:
	case V4L2_PIX_FMT_VP9_FRAME:
		vq->subsystem_flags &= ~(VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF);
		break;
	case V4L2_PIX_FMT_H264_SLICE:
	case V4L2_PIX_FMT_MPEG2_SLICE:
		/*
		 * Field-coded MPEG-2 (every ISO 13818-4 main-profile vector but
		 * one) is two requests into ONE capture buffer, and the G1 already
		 * decodes a field picture into its frame buffer (PIC_FIELDMODE_E /
		 * PIC_TOPFIELD_E in hantro_g1_mpeg2_dec.c); without the hold flag
		 * the request-API clients refuse the second field.
		 */
		vq->subsystem_flags |= VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
		break;
	default:
		break;
	}
}

static int hantro_set_fmt_out(struct hantro_ctx *ctx,
			      struct v4l2_pix_format_mplane *pix_mp,
			      bool need_postproc)
{
	u32 req_width = pix_mp->width, req_height = pix_mp->height;
	struct vb2_queue *vq;
	int ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
			     V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	ret = hantro_try_fmt(ctx, pix_mp, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	if (!ctx->is_encoder) {
		/*
		 * In order to support dynamic resolution change,
		 * the decoder admits a resolution change, as long
		 * as the pixelformat remains.
		 */
		if (vb2_is_streaming(vq) && pix_mp->pixelformat != ctx->src_fmt.pixelformat) {
			return -EBUSY;
		}
	} else {
		/*
		 * The encoder doesn't admit a format change if
		 * there are OUTPUT buffers allocated.
		 */
		if (vb2_is_busy(vq))
			return -EBUSY;
	}

	ctx->vpu_src_fmt = hantro_find_format(ctx, pix_mp->pixelformat);
	ctx->src_fmt = *pix_mp;

	ctx->visible_width = pix_mp->width;
	ctx->visible_height = pix_mp->height;
	if (round_up(req_width, MB_DIM) == pix_mp->width &&
	    round_up(req_height, MB_DIM) == pix_mp->height) {
		ctx->visible_width = req_width;
		ctx->visible_height = req_height;
	}

	/*
	 * An encoder's OUTPUT is rounded up to whole macroblocks (1920x1080
	 * becomes 1920x1088). The visible size the encoder writes (the JPEG
	 * frame header, the overfill registers) is ctx->dst_fmt's, which
	 * vidioc_s_selection() sets as the OUTPUT crop. Make the requested size
	 * the default crop, as s_selection would take it, so that a client that
	 * never sets a crop gets the frame it asked for and not 8 rows of
	 * padding.
	 */
	if (ctx->is_encoder) {
		if (req_width && req_height &&
		    round_up(req_width, MB_DIM) == pix_mp->width &&
		    round_up(req_height, MB_DIM) == pix_mp->height) {
			ctx->dst_fmt.width = round_up(req_width, 4);
			ctx->dst_fmt.height = req_height;
		} else {
			ctx->dst_fmt.width = pix_mp->width;
			ctx->dst_fmt.height = pix_mp->height;
		}
	}

	/*
	 * Current raw format might have become invalid with newly
	 * selected codec, so reset it to default just to be safe and
	 * keep internal driver state sane. User is mandated to set
	 * the raw format again after we return, so we don't need
	 * anything smarter.
	 * Note that hantro_reset_raw_fmt() also propagates size
	 * changes to the raw format.
	 */
	if (!ctx->is_encoder)
		hantro_reset_raw_fmt(ctx,
				     hantro_get_format_depth(pix_mp->pixelformat),
				     need_postproc);

	/* Colorimetry information are always propagated. */
	ctx->dst_fmt.colorspace = pix_mp->colorspace;
	ctx->dst_fmt.ycbcr_enc = pix_mp->ycbcr_enc;
	ctx->dst_fmt.xfer_func = pix_mp->xfer_func;
	ctx->dst_fmt.quantization = pix_mp->quantization;

	hantro_update_requires_request(ctx, pix_mp->pixelformat);
	hantro_update_requires_hold_capture_buf(ctx, pix_mp->pixelformat);

	vpu_debug(0, "OUTPUT codec mode: %d\n", ctx->vpu_src_fmt->codec_mode);
	vpu_debug(0, "fmt - w: %d, h: %d\n",
		  pix_mp->width, pix_mp->height);
	return 0;
}

static int hantro_set_fmt_cap(struct hantro_ctx *ctx,
			      struct v4l2_pix_format_mplane *pix_mp)
{
	u32 req_width = pix_mp->width, req_height = pix_mp->height;
	int ret;

	if (ctx->is_encoder) {
		struct vb2_queue *peer_vq;

		/*
		 * Since format change on the CAPTURE queue will reset
		 * the OUTPUT queue, we can't allow doing so
		 * when the OUTPUT queue has buffers allocated.
		 */
		peer_vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
					  V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		if (vb2_is_busy(peer_vq) &&
		    (pix_mp->pixelformat != ctx->dst_fmt.pixelformat ||
		     pix_mp->height != ctx->dst_fmt.height ||
		     pix_mp->width != ctx->dst_fmt.width))
			return -EBUSY;
	}

	ret = hantro_try_fmt(ctx, pix_mp, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		return ret;

	ctx->vpu_dst_fmt = hantro_find_format(ctx, pix_mp->pixelformat);
	ctx->dst_fmt = *pix_mp;
	/*
	 * The stateless H.264 encoder takes each frame's SPS, PPS and
	 * ENCODE_PARAMS from a request, so its OUTPUT queue requires one: a
	 * stateful client is refused at QBUF (-EBADR) instead of getting every
	 * job back as an error buffer. JPEG and VP8 on the same node stay
	 * stateful.
	 */
	if (ctx->is_encoder)
		ctx->fh.m2m_ctx->out_q_ctx.q.requires_requests =
			ctx->h264_sl_enc &&
			pix_mp->pixelformat == V4L2_PIX_FMT_H264;
	/*
	 * An encoder's CAPTURE is rounded up to whole macroblocks too. Keep the
	 * requested size as the visible size, so the raw format reset below
	 * (and so hantro_set_fmt_out()) takes it as the default crop whichever
	 * of the two formats the client sets last.
	 */
	if (ctx->is_encoder && req_width && req_height &&
	    round_up(req_width, MB_DIM) == pix_mp->width &&
	    round_up(req_height, MB_DIM) == pix_mp->height) {
		ctx->dst_fmt.width = req_width;
		ctx->dst_fmt.height = req_height;
	}
	ret = hantro_set_reference_frames_format(ctx);
	if (ret)
		return ret;

	/*
	 * Current raw format might have become invalid with newly
	 * selected codec, so reset it to default just to be safe and
	 * keep internal driver state sane. User is mandated to set
	 * the raw format again after we return, so we don't need
	 * anything smarter.
	 * Note that hantro_reset_raw_fmt() also propagates size
	 * changes to the raw format.
	 */
	if (ctx->is_encoder)
		hantro_reset_raw_fmt(ctx, HANTRO_DEFAULT_BIT_DEPTH, HANTRO_AUTO_POSTPROC);

	/* Colorimetry information are always propagated. */
	ctx->src_fmt.colorspace = pix_mp->colorspace;
	ctx->src_fmt.ycbcr_enc = pix_mp->ycbcr_enc;
	ctx->src_fmt.xfer_func = pix_mp->xfer_func;
	ctx->src_fmt.quantization = pix_mp->quantization;

	vpu_debug(0, "CAPTURE codec mode: %d\n", ctx->vpu_dst_fmt->codec_mode);
	vpu_debug(0, "fmt - w: %d, h: %d\n",
		  pix_mp->width, pix_mp->height);

	hantro_update_requires_request(ctx, pix_mp->pixelformat);

	return 0;
}

static int
vidioc_s_fmt_out_mplane(struct file *file, void *priv, struct v4l2_format *f)
{
	return hantro_set_fmt_out(file_to_ctx(file), &f->fmt.pix_mp, HANTRO_AUTO_POSTPROC);
}

static int
vidioc_s_fmt_cap_mplane(struct file *file, void *priv, struct v4l2_format *f)
{
	return hantro_set_fmt_cap(file_to_ctx(file), &f->fmt.pix_mp);
}

static int vidioc_g_selection(struct file *file, void *priv,
			      struct v4l2_selection *sel)
{
	struct hantro_ctx *ctx = file_to_ctx(file);

	if (hantro_is_jpeg_dec(ctx)) {
		if (sel->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
			return -EINVAL;

		sel->r.top = 0;
		sel->r.left = 0;
		switch (sel->target) {
		case V4L2_SEL_TGT_CROP_BOUNDS:
		case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		case V4L2_SEL_TGT_COMPOSE_PADDED:
			sel->r.width = ctx->dst_fmt.width;
			sel->r.height = ctx->dst_fmt.height;
			return 0;
		case V4L2_SEL_TGT_CROP:
		case V4L2_SEL_TGT_CROP_DEFAULT:
		case V4L2_SEL_TGT_COMPOSE:
		case V4L2_SEL_TGT_COMPOSE_DEFAULT:
			sel->r.width = ctx->visible_width;
			sel->r.height = ctx->visible_height;
			return 0;
		default:
			return -EINVAL;
		}
	}

	/* Crop only supported on source. */
	if (!ctx->is_encoder || sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = ctx->src_fmt.width;
		sel->r.height = ctx->src_fmt.height;
		break;
	case V4L2_SEL_TGT_CROP:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = ctx->dst_fmt.width;
		sel->r.height = ctx->dst_fmt.height;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int vidioc_s_selection(struct file *file, void *priv,
			      struct v4l2_selection *sel)
{
	struct hantro_ctx *ctx = file_to_ctx(file);
	struct v4l2_rect *rect = &sel->r;
	struct vb2_queue *vq;

	/* Crop only supported on source. */
	if (sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	/* Change not allowed if the queue is streaming. */
	vq = v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
	if (vb2_is_streaming(vq))
		return -EBUSY;

	if (sel->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	/*
	 * We do not support offsets, and we can crop only inside
	 * right-most or bottom-most macroblocks.
	 */
	if (rect->left != 0 || rect->top != 0 ||
	    round_up(rect->width, MB_DIM) != ctx->src_fmt.width ||
	    round_up(rect->height, MB_DIM) != ctx->src_fmt.height) {
		/* Default to full frame for incorrect settings. */
		rect->left = 0;
		rect->top = 0;
		rect->width = ctx->src_fmt.width;
		rect->height = ctx->src_fmt.height;
	} else {
		/* We support widths aligned to 4 pixels and arbitrary heights. */
		rect->width = round_up(rect->width, 4);
	}

	ctx->dst_fmt.width = rect->width;
	ctx->dst_fmt.height = rect->height;

	return 0;
}

static int vidioc_g_parm(struct file *file, void *priv,
			 struct v4l2_streamparm *parm)
{
	struct hantro_ctx *ctx = file_to_ctx(file);
	struct v4l2_fract *timeperframe;

	if (V4L2_TYPE_IS_OUTPUT(parm->type)) {
		timeperframe = &ctx->src_timeperframe;
		parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
		parm->parm.output.timeperframe = *timeperframe;
	} else {
		timeperframe = &ctx->dst_timeperframe;
		parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
		parm->parm.capture.timeperframe = *timeperframe;
	}

	return 0;
}

static int vidioc_s_parm(struct file *file, void *priv,
			 struct v4l2_streamparm *parm)
{
	struct hantro_ctx *ctx = file_to_ctx(file);
	struct v4l2_fract *timeperframe_propagate;
	struct v4l2_fract *timeperframe_ctx;
	struct v4l2_fract *timeperframe;

	if (V4L2_TYPE_IS_OUTPUT(parm->type)) {
		parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
		timeperframe = &parm->parm.output.timeperframe;
		timeperframe_ctx = &ctx->src_timeperframe;
		timeperframe_propagate = &ctx->dst_timeperframe;
	} else {
		parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
		timeperframe = &parm->parm.capture.timeperframe;
		timeperframe_ctx = &ctx->dst_timeperframe;
		timeperframe_propagate = NULL;
	}

	*timeperframe_ctx = *timeperframe;

	/* Propagate from source to destination. */
	if (timeperframe_propagate)
		*timeperframe_propagate = *timeperframe;

	return 0;
}

static const struct v4l2_event hantro_eos_event = {
	.type = V4L2_EVENT_EOS
};

static int vidioc_encoder_cmd(struct file *file, void *priv,
			      struct v4l2_encoder_cmd *ec)
{
	struct hantro_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret < 0)
		return ret;

	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return 0;

	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (ret < 0)
		return ret;

	if (ec->cmd == V4L2_ENC_CMD_STOP &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &hantro_eos_event);

	if (ec->cmd == V4L2_ENC_CMD_START)
		vb2_clear_last_buffer_dequeued(&ctx->fh.m2m_ctx->cap_q_ctx.q);

	return 0;
}

/*
 * The JPEG decoder takes whole pictures and no requests: its OUTPUT queue is
 * drained like a stateful decoder's, with STOP.
 */
static int vidioc_try_decoder_cmd(struct file *file, void *priv,
				  struct v4l2_decoder_cmd *dc)
{
	if (hantro_is_jpeg_dec(file_to_ctx(file)))
		return v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);

	return v4l2_m2m_ioctl_stateless_try_decoder_cmd(file, priv, dc);
}

static int vidioc_decoder_cmd(struct file *file, void *priv,
			      struct v4l2_decoder_cmd *dc)
{
	struct hantro_ctx *ctx = file_to_ctx(file);
	int ret;

	if (!hantro_is_jpeg_dec(ctx))
		return v4l2_m2m_ioctl_stateless_decoder_cmd(file, priv, dc);

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);
	if (ret < 0)
		return ret;

	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return 0;

	ret = v4l2_m2m_ioctl_decoder_cmd(file, priv, dc);
	if (ret < 0)
		return ret;

	if (dc->cmd == V4L2_DEC_CMD_STOP &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &hantro_eos_event);

	if (dc->cmd == V4L2_DEC_CMD_START)
		vb2_clear_last_buffer_dequeued(&ctx->fh.m2m_ctx->cap_q_ctx.q);

	return 0;
}

static int vidioc_subscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *sub)
{
	struct hantro_ctx *ctx = container_of(fh, struct hantro_ctx, fh);

	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		if (ctx->is_encoder ||
		    !(ctx->dev->variant->codec & HANTRO_JPEG_DECODER))
			return -EINVAL;
		return v4l2_src_change_event_subscribe(fh, sub);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

const struct v4l2_ioctl_ops hantro_ioctl_ops = {
	.vidioc_querycap = vidioc_querycap,
	.vidioc_enum_framesizes = vidioc_enum_framesizes,
	.vidioc_enum_frameintervals = vidioc_enum_frameintervals,

	.vidioc_try_fmt_vid_cap_mplane = vidioc_try_fmt_cap_mplane,
	.vidioc_try_fmt_vid_out_mplane = vidioc_try_fmt_out_mplane,
	.vidioc_s_fmt_vid_out_mplane = vidioc_s_fmt_out_mplane,
	.vidioc_s_fmt_vid_cap_mplane = vidioc_s_fmt_cap_mplane,
	.vidioc_g_fmt_vid_out_mplane = vidioc_g_fmt_out_mplane,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_g_fmt_cap_mplane,
	.vidioc_enum_fmt_vid_out = vidioc_enum_fmt_vid_out,
	.vidioc_enum_fmt_vid_cap = vidioc_enum_fmt_vid_cap,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_remove_bufs = v4l2_m2m_ioctl_remove_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_subscribe_event = vidioc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_g_selection = vidioc_g_selection,
	.vidioc_s_selection = vidioc_s_selection,
	.vidioc_g_parm = vidioc_g_parm,
	.vidioc_s_parm = vidioc_s_parm,

	.vidioc_decoder_cmd = vidioc_decoder_cmd,
	.vidioc_try_decoder_cmd = vidioc_try_decoder_cmd,

	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = vidioc_encoder_cmd,
};

static int
hantro_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
		   unsigned int *num_planes, unsigned int sizes[],
		   struct device *alloc_devs[])
{
	struct hantro_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pixfmt;
	int i;

	switch (vq->type) {
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		pixfmt = &ctx->dst_fmt;
		break;
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		pixfmt = &ctx->src_fmt;
		break;
	default:
		vpu_err("invalid queue type: %d\n", vq->type);
		return -EINVAL;
	}

	if (*num_planes) {
		if (*num_planes != pixfmt->num_planes)
			return -EINVAL;
		for (i = 0; i < pixfmt->num_planes; ++i)
			if (sizes[i] < pixfmt->plane_fmt[i].sizeimage)
				return -EINVAL;
		return 0;
	}

	*num_planes = pixfmt->num_planes;
	for (i = 0; i < pixfmt->num_planes; ++i)
		sizes[i] = pixfmt->plane_fmt[i].sizeimage;
	return 0;
}

static int
hantro_buf_plane_check(struct vb2_buffer *vb,
		       struct v4l2_pix_format_mplane *pixfmt)
{
	unsigned int sz;
	int i;

	for (i = 0; i < pixfmt->num_planes; ++i) {
		sz = pixfmt->plane_fmt[i].sizeimage;
		vpu_debug(4, "plane %d size: %ld, sizeimage: %u\n",
			  i, vb2_plane_size(vb, i), sz);
		if (vb2_plane_size(vb, i) < sz) {
			vpu_err("plane %d is too small for output\n", i);
			return -EINVAL;
		}
	}
	return 0;
}

static int hantro_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct hantro_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix_fmt;
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		pix_fmt = &ctx->src_fmt;
	else
		pix_fmt = &ctx->dst_fmt;
	ret = hantro_buf_plane_check(vb, pix_fmt);
	if (ret)
		return ret;
	/*
	 * Buffer's bytesused must be written by driver for CAPTURE buffers.
	 * (for OUTPUT buffers, if userspace passes 0 bytesused, v4l2-core sets
	 * it to buffer length).
	 */
	if (V4L2_TYPE_IS_CAPTURE(vq->type)) {
		if (ctx->is_encoder)
			vb2_set_plane_payload(vb, 0, 0);
		else
			vb2_set_plane_payload(vb, 0, pix_fmt->plane_fmt[0].sizeimage);
	}

	return 0;
}

/*
 * The first picture queued while CAPTURE has no buffers sets the CAPTURE format
 * and the visible size, and a source change event tells the client so. Once
 * CAPTURE has buffers the client has chosen its format: a picture that does not
 * fit it is an error when it is decoded.
 */
static void hantro_parse_first_picture(struct hantro_ctx *ctx,
				       struct vb2_buffer *vb)
{
	static const struct v4l2_event source_change = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	const struct hantro_codec_ops *ops =
		&ctx->dev->variant->codec_ops[HANTRO_MODE_JPEG_DEC];
	struct v4l2_pix_format_mplane pix_mp = ctx->dst_fmt;
	u32 width, height, fourcc, coded_width, coded_height;

	if (ctx->source_change_sent || !ops->parse_header ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return;

	if (ops->parse_header(vb, &width, &height, &fourcc) < 0)
		return;

	coded_width = width;
	coded_height = height;
	v4l2_apply_frmsize_constraints(&coded_width, &coded_height,
				       &ctx->vpu_src_fmt->frmsize);
	if (coded_width < width || coded_height < height)
		return;

	ctx->src_fmt.width = coded_width;
	ctx->src_fmt.height = coded_height;
	pix_mp.pixelformat = fourcc;
	if (hantro_set_fmt_cap(ctx, &pix_mp) < 0)
		return;

	ctx->visible_width = width;
	ctx->visible_height = height;
	ctx->source_change_sent = true;
	v4l2_event_queue_fh(&ctx->fh, &source_change);
}

static void hantro_buf_queue(struct vb2_buffer *vb)
{
	struct hantro_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) &&
	    vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		unsigned int i;

		for (i = 0; i < vb->num_planes; i++)
			vb2_set_plane_payload(vb, i, 0);

		vbuf->field = V4L2_FIELD_NONE;
		vbuf->sequence = ctx->sequence_cap++;

		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &hantro_eos_event);
		return;
	}

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) && hantro_is_jpeg_dec(ctx))
		hantro_parse_first_picture(ctx, vb);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static bool hantro_vq_is_coded(struct vb2_queue *q)
{
	struct hantro_ctx *ctx = vb2_get_drv_priv(q);

	return ctx->is_encoder != V4L2_TYPE_IS_OUTPUT(q->type);
}

/*
 * Give the buffers back after a failed start. They stay queued in vb2, and so
 * do their requests: the controls must not be completed here, or the request
 * could not be set up once a later start succeeds.
 */
static void hantro_requeue_bufs(struct vb2_queue *q)
{
	struct hantro_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
	}
}

static int hantro_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct hantro_ctx *ctx = vb2_get_drv_priv(q);
	int ret = 0;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->sequence_out = 0;
		ctx->source_change_sent = false;
	} else {
		ctx->sequence_cap = 0;
	}

	if (hantro_vq_is_coded(q)) {
		const struct hantro_variant *variant = ctx->dev->variant;
		enum hantro_codec_mode codec_mode;

		if (V4L2_TYPE_IS_OUTPUT(q->type))
			codec_mode = ctx->vpu_src_fmt->codec_mode;
		else
			codec_mode = ctx->vpu_dst_fmt->codec_mode;

		vpu_debug(4, "Codec mode = %d\n", codec_mode);
		/*
		 * hantro_fmt_available() keeps an H.264-only raw format from
		 * being chosen with another codec; this catches a raw format
		 * set before the coded format was changed.
		 */
		if (ctx->is_encoder && codec_mode != HANTRO_MODE_H264_ENC &&
		    hantro_enc_fmt_h264_only(ctx->vpu_src_fmt)) {
			ret = -EINVAL;
			goto err_requeue;
		}
		/*
		 * The format table names one H.264 encoder mode; a context opened
		 * with hantro.h264_enc_stateless runs the stateless one instead.
		 */
		if (ctx->h264_sl_enc && codec_mode == HANTRO_MODE_H264_ENC)
			codec_mode = HANTRO_MODE_H264_SL_ENC;
		/*
		 * The last guard. A table of operations can end before a mode
		 * the variant has no codec for, so ask for the codec first.
		 */
		if (!(variant->codec & hantro_mode_codec(codec_mode)) ||
		    !variant->codec_ops[codec_mode].run) {
			vpu_err("no codec for mode %d\n", codec_mode);
			ret = -EINVAL;
			goto err_requeue;
		}
		ctx->codec_ops = &variant->codec_ops[codec_mode];
		if (ctx->codec_ops->init) {
			ret = ctx->codec_ops->init(ctx);
			if (ret)
				goto err_requeue;
		}

		if (hantro_needs_postproc(ctx, ctx->vpu_dst_fmt)) {
			ret = hantro_postproc_init(ctx);
			if (ret)
				goto err_codec_exit;
		}
	} else if (ctx->codec_ops && ctx->codec_ops->reset_state) {
		/*
		 * The NON-coded queue -- for an encoder, the OUTPUT queue.
		 * codec_ops->init and ->exit fire only for the coded queue, so
		 * restarting just this one used to leave the codec's per-session
		 * sequencing state (frame_num, GOP position, reference-buffer
		 * index, rate-control accumulator) exactly as the previous run
		 * left it, and the first frame of the new session came out as a
		 * P-frame with no SPS/PPS, referencing the old session's
		 * reconstruction buffer.
		 *
		 * codec_ops is NULL if the coded queue has not started yet; that
		 * case needs nothing, because its .init will do this anyway.
		 */
		ctx->codec_ops->reset_state(ctx);
	}
	return ret;

err_codec_exit:
	if (ctx->codec_ops->exit)
		ctx->codec_ops->exit(ctx);
err_requeue:
	/* No codec is set up now, so nothing may be reset or released. */
	ctx->codec_ops = NULL;
	hantro_requeue_bufs(q);
	return ret;
}

static void
hantro_return_bufs(struct vb2_queue *q,
		   struct vb2_v4l2_buffer *(*buf_remove)(struct v4l2_m2m_ctx *))
{
	struct hantro_ctx *ctx = vb2_get_drv_priv(q);

	for (;;) {
		struct vb2_v4l2_buffer *vbuf;

		vbuf = buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req,
					   &ctx->ctrl_handler);
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static void hantro_stop_streaming(struct vb2_queue *q)
{
	struct hantro_ctx *ctx = vb2_get_drv_priv(q);

	if (hantro_vq_is_coded(q)) {
		hantro_postproc_free(ctx);
		if (ctx->codec_ops && ctx->codec_ops->exit)
			ctx->codec_ops->exit(ctx);
	}

	/*
	 * The mem2mem framework calls v4l2_m2m_cancel_job before
	 * .stop_streaming, so there isn't any job running and
	 * it is safe to return all the buffers.
	 */
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		hantro_return_bufs(q, v4l2_m2m_src_buf_remove);
	else
		hantro_return_bufs(q, v4l2_m2m_dst_buf_remove);

	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);

	if (V4L2_TYPE_IS_OUTPUT(q->type) &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &hantro_eos_event);
}

static void hantro_buf_request_complete(struct vb2_buffer *vb)
{
	struct hantro_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_handler);
}

static int hantro_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

const struct vb2_ops hantro_queue_ops = {
	.queue_setup = hantro_queue_setup,
	.buf_prepare = hantro_buf_prepare,
	.buf_queue = hantro_buf_queue,
	.buf_out_validate = hantro_buf_out_validate,
	.buf_request_complete = hantro_buf_request_complete,
	.start_streaming = hantro_start_streaming,
	.stop_streaming = hantro_stop_streaming,
};
