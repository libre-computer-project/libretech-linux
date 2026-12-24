// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Ping-Hsun Wu <ping-hsun.wu@mediatek.com>
 */

#include <linux/math64.h>
#include <media/v4l2-common.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>
#include "mtk-mdp3-core.h"
#include "mtk-mdp3-regs.h"
#include "mtk-mdp3-m2m.h"

static bool mdp_fmt_usable(const struct mtk_mdp_driver_data *mdp_data,
			   const struct mdp_format *fmt, u32 flag)
{
	if (!(fmt->flags & flag))
		return false;
	if ((fmt->flags & MDP_FMT_FLAG_10BIT) && !mdp_data->mdp_cfg->wrot_support_10bit)
		return false;
	return !(mdp_data->mdp_cfg->scp_path_only && (fmt->flags & MDP_FMT_FLAG_KD_ONLY));
}

static const struct mdp_format *mdp_find_fmt(const struct mtk_mdp_driver_data *mdp_data,
					     u32 pixelformat, u32 type)
{
	u32 i, flag;

	flag = V4L2_TYPE_IS_OUTPUT(type) ? MDP_FMT_FLAG_OUTPUT :
					MDP_FMT_FLAG_CAPTURE;
	for (i = 0; i < mdp_data->format_len; ++i) {
		if (!mdp_fmt_usable(mdp_data, &mdp_data->format[i], flag))
			continue;
		if (mdp_data->format[i].pixelformat == pixelformat)
			return &mdp_data->format[i];
	}
	return NULL;
}

static const struct mdp_format *mdp_find_fmt_by_index(const struct mtk_mdp_driver_data *mdp_data,
						      u32 index, u32 type)
{
	u32 i, flag, num = 0;

	flag = V4L2_TYPE_IS_OUTPUT(type) ? MDP_FMT_FLAG_OUTPUT :
					MDP_FMT_FLAG_CAPTURE;
	for (i = 0; i < mdp_data->format_len; ++i) {
		if (!mdp_fmt_usable(mdp_data, &mdp_data->format[i], flag))
			continue;
		if (index == num)
			return &mdp_data->format[i];
		num++;
	}
	return NULL;
}

enum mdp_ycbcr_profile mdp_map_ycbcr_prof_mplane(struct v4l2_format *f,
						 u32 mdp_color)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;

	if (MDP_COLOR_IS_RGB(mdp_color))
		return MDP_YCBCR_PROFILE_FULL_BT601;

	switch (pix_mp->colorspace) {
	case V4L2_COLORSPACE_JPEG:
		return MDP_YCBCR_PROFILE_JPEG;
	case V4L2_COLORSPACE_REC709:
	case V4L2_COLORSPACE_DCI_P3:
		if (pix_mp->quantization == V4L2_QUANTIZATION_FULL_RANGE)
			return MDP_YCBCR_PROFILE_FULL_BT709;
		return MDP_YCBCR_PROFILE_BT709;
	case V4L2_COLORSPACE_BT2020:
		if (pix_mp->quantization == V4L2_QUANTIZATION_FULL_RANGE)
			return MDP_YCBCR_PROFILE_FULL_BT2020;
		return MDP_YCBCR_PROFILE_BT2020;
	default:
		if (pix_mp->quantization == V4L2_QUANTIZATION_FULL_RANGE)
			return MDP_YCBCR_PROFILE_FULL_BT601;
		return MDP_YCBCR_PROFILE_BT601;
	}
}

static void mdp_bound_align_image(u32 *w, u32 *h,
				  struct v4l2_frmsize_stepwise *s,
				  unsigned int salign)
{
	unsigned int org_w, org_h;

	org_w = *w;
	org_h = *h;
	v4l_bound_align_image(w, s->min_width, s->max_width, s->step_width,
			      h, s->min_height, s->max_height, s->step_height,
			      salign);

	s->min_width = org_w;
	s->min_height = org_h;
	v4l2_apply_frmsize_constraints(w, h, s);
}

/*
 * Rounding direction for mdp_clamp_align(). The V4L2 selection flags choose it
 * and nothing else: GE expands the rectangle, so a start rounds down and an end
 * rounds up; LE shrinks it, so a start rounds up and an end rounds down; both
 * together ask for exactly this edge; neither rounds to the nearest aligned
 * value.
 */
#define MDP_ROUND_EXACT		2
#define MDP_ROUND_UP		1
#define MDP_ROUND_NEAREST	0
#define MDP_ROUND_DOWN		(-1)

static int mdp_clamp_align(s32 *x, int min, int max, unsigned int align,
			   int dir)
{
	unsigned int mask;

	if (min < 0 || max < 0)
		return -ERANGE;

	/* Bits that must be zero to be aligned */
	mask = ~((1 << align) - 1);

	min = (min + ~mask) & mask;
	max = max & mask;
	if ((unsigned int)min > (unsigned int)max)
		return -ERANGE;

	if (dir == MDP_ROUND_EXACT) {
		/* Both flags set: the caller wants this edge exactly, and an
		 * edge outside the frame or off the grid is not that edge.
		 * Refuse it, never move it. */
		if (*x < (s32)min || *x > (s32)max || (*x & (s32)~mask))
			return -ERANGE;
		return 0;
	}

	/* Round the caller's edge the way the flags ask ... */
	if (align) {
		if (dir < 0)
			*x = *x & (s32)mask;
		else if (dir > 0)
			*x = (*x + (1 << align) - 1) & (s32)mask;
		else
			*x = (*x + (1 << (align - 1))) & (s32)mask;
	}
	/* ... and then keep it inside the FRAME. The bound is the frame, never
	 * the caller's own value: videodev2.h says that with GE or LE set and a
	 * rectangle bigger than the maximum, "driver adjusts it to the
	 * boundary size". Replacing min or max with *x -- what this function
	 * used to do -- is K79 and K80: a CAPTURE compose reached past the end
	 * of the capture buffer and an OUTPUT crop past the end of the source,
	 * both into whatever else shares the M4U domain. */
	*x = clamp_t(s32, *x, (s32)min, (s32)max);
	return 0;
}

int mdp_enum_fmt_mplane(struct mdp_dev *mdp, struct v4l2_fmtdesc *f)
{
	const struct mdp_format *fmt;

	fmt = mdp_find_fmt_by_index(mdp->mdp_data, f->index, f->type);
	if (!fmt)
		return -EINVAL;

	f->pixelformat = fmt->pixelformat;
	return 0;
}

const struct mdp_format *mdp_try_fmt_mplane(struct mdp_dev *mdp,
					    struct v4l2_format *f,
					    struct mdp_frameparam *param,
					    u32 ctx_id)
{
	struct device *dev = &mdp->pdev->dev;
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	const struct mdp_format *fmt;
	const struct mdp_pix_limit *pix_limit;
	struct v4l2_frmsize_stepwise s;
	u32 org_w, org_h;
	unsigned int i;

	fmt = mdp_find_fmt(mdp->mdp_data, pix_mp->pixelformat, f->type);
	if (!fmt) {
		fmt = mdp_find_fmt_by_index(mdp->mdp_data, 0, f->type);
		if (!fmt) {
			dev_dbg(dev, "%d: pixelformat %c%c%c%c invalid", ctx_id,
				(pix_mp->pixelformat & 0xff),
				(pix_mp->pixelformat >>  8) & 0xff,
				(pix_mp->pixelformat >> 16) & 0xff,
				(pix_mp->pixelformat >> 24) & 0xff);
			return NULL;
		}
	}

	pix_mp->field = V4L2_FIELD_NONE;
	pix_mp->flags = 0;
	pix_mp->pixelformat = fmt->pixelformat;
	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		pix_mp->colorspace = param->colorspace;
		pix_mp->xfer_func = param->xfer_func;
		pix_mp->ycbcr_enc = param->ycbcr_enc;
		pix_mp->quantization = param->quant;
	}

	pix_limit = V4L2_TYPE_IS_OUTPUT(f->type) ? &param->limit->out_limit :
						&param->limit->cap_limit;
	s.min_width = pix_limit->wmin;
	s.max_width = pix_limit->wmax;
	if (V4L2_TYPE_IS_OUTPUT(f->type) && mdp->mdp_data->mdp_cfg->scp_src_wmax_444) {
		u32 wmax = mdp->mdp_data->mdp_cfg->scp_src_wmax_444 >>
			   (MDP_COLOR_GET_H_SUBSAMPLE(fmt->mdp_color) +
			    MDP_COLOR_GET_V_SUBSAMPLE(fmt->mdp_color));

		s.max_width = min(s.max_width, wmax);
	}
	s.step_width = fmt->walign;
	s.min_height = pix_limit->hmin;
	s.max_height = pix_limit->hmax;
	s.step_height = fmt->halign;
	org_w = pix_mp->width;
	org_h = pix_mp->height;

	mdp_bound_align_image(&pix_mp->width, &pix_mp->height, &s, fmt->salign);
	if (org_w != pix_mp->width || org_h != pix_mp->height)
		dev_dbg(dev, "%d: size change: %ux%u to %ux%u", ctx_id,
			org_w, org_h, pix_mp->width, pix_mp->height);

	if (pix_mp->num_planes && pix_mp->num_planes != fmt->num_planes)
		dev_dbg(dev, "%d num of planes change: %u to %u", ctx_id,
			pix_mp->num_planes, fmt->num_planes);
	pix_mp->num_planes = fmt->num_planes;

	for (i = 0; i < pix_mp->num_planes; ++i) {
		u32 min_bpl = (pix_mp->width * fmt->row_depth[i]) >> 3;
		u32 max_bpl = (pix_limit->wmax * fmt->row_depth[i]) >> 3;
		u32 bpl = pix_mp->plane_fmt[i].bytesperline;
		u32 min_si, max_si;
		u32 si = pix_mp->plane_fmt[i].sizeimage;
		u64 di;

		bpl = clamp(bpl, min_bpl, max_bpl);
		pix_mp->plane_fmt[i].bytesperline = bpl;

		di = (u64)bpl * pix_mp->height * fmt->depth[i];
		min_si = (u32)div_u64(di, fmt->row_depth[i]);
		di = (u64)bpl * s.max_height * fmt->depth[i];
		max_si = (u32)div_u64(di, fmt->row_depth[i]);

		si = clamp(si, min_si, max_si);
		pix_mp->plane_fmt[i].sizeimage = si;

		dev_dbg(dev, "%d: p%u, bpl:%u [%u, %u], sizeimage:%u [%u, %u]",
			ctx_id, i, bpl, min_bpl, max_bpl, si, min_si, max_si);
	}

	return fmt;
}

static int mdp_clamp_start(s32 *x, int min, int max, unsigned int align,
			   u32 flags)
{
	if ((flags & (V4L2_SEL_FLAG_GE | V4L2_SEL_FLAG_LE)) ==
	    (V4L2_SEL_FLAG_GE | V4L2_SEL_FLAG_LE))
		return mdp_clamp_align(x, min, max, align, MDP_ROUND_EXACT);
	if (flags & V4L2_SEL_FLAG_GE)
		return mdp_clamp_align(x, min, max, align, MDP_ROUND_DOWN);
	if (flags & V4L2_SEL_FLAG_LE)
		return mdp_clamp_align(x, min, max, align, MDP_ROUND_UP);
	return mdp_clamp_align(x, min, max, align, MDP_ROUND_NEAREST);
}

static int mdp_clamp_end(s32 *x, int min, int max, unsigned int align,
			 u32 flags)
{
	if ((flags & (V4L2_SEL_FLAG_GE | V4L2_SEL_FLAG_LE)) ==
	    (V4L2_SEL_FLAG_GE | V4L2_SEL_FLAG_LE))
		return mdp_clamp_align(x, min, max, align, MDP_ROUND_EXACT);
	if (flags & V4L2_SEL_FLAG_GE)
		return mdp_clamp_align(x, min, max, align, MDP_ROUND_UP);
	if (flags & V4L2_SEL_FLAG_LE)
		return mdp_clamp_align(x, min, max, align, MDP_ROUND_DOWN);
	return mdp_clamp_align(x, min, max, align, MDP_ROUND_NEAREST);
}

/*
 * mdp_compose_within_capture: does a COMPOSE rectangle, written at its own
 * (left,top) inside the capture buffer, land inside that buffer? The edges come
 * off mdp_try_crop(), which has already aligned them to the format's
 * subsampling, so the per-plane shifts below are exact. u64 throughout: a u32
 * product here is what wrapped and aimed the write elsewhere (K79).
 */
int mdp_compose_within_capture(const struct mdp_frame *frame,
			       const struct v4l2_rect *r)
{
	enum mdp_color c = frame->mdp_fmt->mdp_color;
	u32 w = frame->format.fmt.pix_mp.width;
	u32 h = frame->format.fmt.pix_mp.height;
	unsigned int i;

	if (!r->width || !r->height)
		return -EINVAL;

	for (i = 0; i < MDP_COLOR_GET_PLANE_COUNT(c); ++i) {
		u32 hsub = i ? MDP_COLOR_GET_H_SUBSAMPLE(c) : 0;
		u32 vsub = i ? MDP_COLOR_GET_V_SUBSAMPLE(c) : 0;

		if ((u64)((u32)r->left >> hsub) + (r->width >> hsub) >
		    (u64)(w >> hsub))
			return -EINVAL;
		if ((u64)((u32)r->top >> vsub) + (r->height >> vsub) >
		    (u64)(h >> vsub))
			return -EINVAL;
	}
	return 0;
}

int mdp_try_crop(struct mdp_m2m_ctx *ctx, struct v4l2_rect *r,
		 const struct v4l2_selection *s, struct mdp_frame *frame)
{
	struct device *dev = &ctx->mdp_dev->pdev->dev;
	s32 left, top, right, bottom;
	u32 framew, frameh, walign, halign;
	int ret;

	dev_dbg(dev, "%d target:%d, set:(%d,%d)/%ux%u", ctx->id,
		s->target, s->r.left, s->r.top, s->r.width, s->r.height);

	left = s->r.left;
	top = s->r.top;
	right = s->r.left + s->r.width;
	bottom = s->r.top + s->r.height;
	framew = frame->format.fmt.pix_mp.width;
	frameh = frame->format.fmt.pix_mp.height;

	if (mdp_target_is_crop(s->target)) {
		walign = 1;
		halign = 1;
	} else {
		walign = frame->mdp_fmt->walign;
		halign = frame->mdp_fmt->halign;
	}

	dev_dbg(dev, "%d align:%u,%u, bound:%ux%u", ctx->id,
		walign, halign, framew, frameh);

	ret = mdp_clamp_start(&left, 0, right, walign, s->flags);
	if (ret)
		return ret;
	ret = mdp_clamp_start(&top, 0, bottom, halign, s->flags);
	if (ret)
		return ret;
	ret = mdp_clamp_end(&right, left, framew, walign, s->flags);
	if (ret)
		return ret;
	ret = mdp_clamp_end(&bottom, top, frameh, halign, s->flags);
	if (ret)
		return ret;

	/*
	 * A selection with no extent is not a rectangle: it used to reach the
	 * firmware and to divide by zero in mdp_check_scaling_ratio() (K82).
	 */
	if (right <= left || bottom <= top) {
		dev_dbg(dev, "%d empty selection: (%d,%d)-(%d,%d)", ctx->id,
			left, top, right, bottom);
		return -EINVAL;
	}

	r->left = left;
	r->top = top;
	r->width = right - left;
	r->height = bottom - top;

	/* A compose is written INTO the capture buffer, so bounding the edges to
	 * the frame is only half the check: the rectangle placed at (left,top)
	 * has to fit the capture format. Refusing it here is what keeps a
	 * placement the job path would have to drop out of the context (K79). */
	if (!mdp_target_is_crop(s->target) &&
	    mdp_compose_within_capture(frame, r)) {
		dev_dbg(dev, "%d compose (%d,%d)/%ux%u outside the capture format",
			ctx->id, r->left, r->top, r->width, r->height);
		return -EINVAL;
	}

	dev_dbg(dev, "%d crop:(%d,%d)/%ux%u", ctx->id,
		r->left, r->top, r->width, r->height);
	return 0;
}

int mdp_check_scaling_ratio(const struct v4l2_rect *crop,
			    const struct v4l2_rect *compose, s32 rotation,
	const struct mdp_limit *limit)
{
	u32 crop_w, crop_h, comp_w, comp_h;

	crop_w = crop->width;
	crop_h = crop->height;
	if (90 == rotation || 270 == rotation) {
		comp_w = compose->height;
		comp_h = compose->width;
	} else {
		comp_w = compose->width;
		comp_h = compose->height;
	}

	/* Zero is not a rectangle and every line below divides by one of these
	 * (K82). mdp_try_crop() refuses one at S_SELECTION time; this is the
	 * same answer for the frame defaults and for the in-kernel entry, which
	 * takes the caller's crop as given. */
	if (!crop_w || !crop_h || !comp_w || !comp_h)
		return -EINVAL;

	if ((crop_w / comp_w) > limit->h_scale_down_max ||
	    (crop_h / comp_h) > limit->v_scale_down_max ||
	    (comp_w / crop_w) > limit->h_scale_up_max ||
	    (comp_h / crop_h) > limit->v_scale_up_max)
		return -ERANGE;
	return 0;
}

int mdp_check_scp_scale_width(const struct mdp_platform_config *cfg,
			      u32 src_color, const struct v4l2_rect *crop,
			      const struct v4l2_rect *compose, s32 rotation)
{
	u32 comp_w, comp_h, wmax;

	if (!cfg->scp_src_wmax_444)
		return 0;

	if (rotation == 90 || rotation == 270) {
		comp_w = compose->height;
		comp_h = compose->width;
	} else {
		comp_w = compose->width;
		comp_h = compose->height;
	}
	if (comp_w == crop->width && comp_h == crop->height)
		return 0;

	wmax = (cfg->scp_src_wmax_444 >>
		(MDP_COLOR_GET_H_SUBSAMPLE(src_color) +
		 MDP_COLOR_GET_V_SUBSAMPLE(src_color))) - cfg->scp_scale_src_margin;
	if (comp_h < crop->height)
		wmax = min(wmax, cfg->scp_vdown_src_wmax);

	if (crop->width > wmax || comp_w > cfg->scp_scale_dst_wmax)
		return -ERANGE;
	return 0;
}

bool mdp_check_pp_enable(struct mdp_dev *mdp, struct mdp_frame *frame)
{
	u32 s, r1, r2;

	if (!mdp || !frame)
		return false;

	if (!mdp->mdp_data->pp_criteria)
		return false;

	s = mdp->mdp_data->pp_criteria->width *
		mdp->mdp_data->pp_criteria->height;
	r1 = frame->crop.c.width * frame->crop.c.height;
	r2 = frame->compose.width * frame->compose.height;

	return (r1 >= s || r2 >= s);
}

/* Stride that is accepted by MDP HW */
static u32 mdp_fmt_get_stride(const struct mdp_format *fmt,
			      u32 bytesperline, unsigned int plane)
{
	enum mdp_color c = fmt->mdp_color;
	u32 stride;

	stride = (bytesperline * MDP_COLOR_BITS_PER_PIXEL(c))
		/ fmt->row_depth[0];
	if (plane == 0)
		return stride;
	if (plane < MDP_COLOR_GET_PLANE_COUNT(c)) {
		if (MDP_COLOR_IS_BLOCK_MODE(c))
			stride = stride / 2;
		return stride;
	}
	return 0;
}

/* Stride that is accepted by MDP HW of format with contiguous planes */
static u32 mdp_fmt_get_stride_contig(const struct mdp_format *fmt,
				     u32 pix_stride, unsigned int plane)
{
	enum mdp_color c = fmt->mdp_color;
	u32 stride = pix_stride;

	if (plane == 0)
		return stride;
	if (plane < MDP_COLOR_GET_PLANE_COUNT(c)) {
		stride = stride >> MDP_COLOR_GET_H_SUBSAMPLE(c);
		if (MDP_COLOR_IS_UV_COPLANE(c) && !MDP_COLOR_IS_BLOCK_MODE(c))
			stride = stride * 2;
		return stride;
	}
	return 0;
}

/* Plane size that is accepted by MDP HW */
static u32 mdp_fmt_get_plane_size(const struct mdp_format *fmt,
				  u32 stride, u32 height, unsigned int plane)
{
	enum mdp_color c = fmt->mdp_color;
	u32 bytesperline;

	bytesperline = (stride * fmt->row_depth[0])
		/ MDP_COLOR_BITS_PER_PIXEL(c);
	if (plane == 0)
		return bytesperline * height;
	if (plane < MDP_COLOR_GET_PLANE_COUNT(c)) {
		height = height >> MDP_COLOR_GET_V_SUBSAMPLE(c);
		if (MDP_COLOR_IS_BLOCK_MODE(c))
			bytesperline = bytesperline * 2;
		return bytesperline * height;
	}
	return 0;
}

/*
 * Tiled (block-mode) formats such as MM21 store the frame as a grid of
 * 16xN tiles, so the plane height handed to the SCP/VPU MDP must be a whole
 * number of tile rows -- i.e. rounded up to the format's vertical alignment
 * (fmt->halign, log2). A non-tile-aligned source height (e.g. a 720-line
 * display height for a 32-line MM21 tile) is an invalid 22.5-tile-row frame
 * that the VPU MDP rejects with state=234 / -EINVAL (decoder KI-001). Linear
 * formats use halign=1 and are returned unchanged.
 */
static u32 mdp_block_aligned_height(const struct mdp_format *fmt, u32 height)
{
	if (MDP_COLOR_IS_BLOCK_MODE(fmt->mdp_color))
		return ALIGN(height, 1 << fmt->halign);
	return height;
}

/* @iova: the dma address of each of the frame's memory planes */
static void mdp_prepare_buffer(struct img_image_buffer *b,
			       struct mdp_frame *frame, const dma_addr_t *iova)
{
	struct v4l2_pix_format_mplane *pix_mp = &frame->format.fmt.pix_mp;
	u32 height = mdp_block_aligned_height(frame->mdp_fmt, pix_mp->height);
	unsigned int i;

	b->format.colorformat = frame->mdp_fmt->mdp_color;
	b->format.ycbcr_prof = frame->ycbcr_prof;
	for (i = 0; i < pix_mp->num_planes; ++i) {
		u32 stride = mdp_fmt_get_stride(frame->mdp_fmt,
			pix_mp->plane_fmt[i].bytesperline, i);

		b->format.plane_fmt[i].stride = stride;
		b->format.plane_fmt[i].size =
			mdp_fmt_get_plane_size(frame->mdp_fmt, stride,
					       height, i);
		b->iova[i] = iova[i];
	}
	for (; i < MDP_COLOR_GET_PLANE_COUNT(b->format.colorformat); ++i) {
		u32 stride = mdp_fmt_get_stride_contig(frame->mdp_fmt,
			b->format.plane_fmt[0].stride, i);

		b->format.plane_fmt[i].stride = stride;
		b->format.plane_fmt[i].size =
			mdp_fmt_get_plane_size(frame->mdp_fmt, stride,
					       height, i);
		b->iova[i] = b->iova[i - 1] + b->format.plane_fmt[i - 1].size;
	}
	b->usage = frame->usage;
}

static void mdp_vb_planes(struct vb2_buffer *vb, dma_addr_t *iova)
{
	unsigned int i;

	for (i = 0; i < vb->num_planes && i < IMG_MAX_PLANES; i++)
		iova[i] = vb2_dma_contig_plane_dma_addr(vb, i);
}

void mdp_set_src_config_iova(struct img_input *in, struct mdp_frame *frame,
			     const dma_addr_t *iova)
{
	in->buffer.format.width = frame->format.fmt.pix_mp.width;
	in->buffer.format.height =
		mdp_block_aligned_height(frame->mdp_fmt,
					 frame->format.fmt.pix_mp.height);
	mdp_prepare_buffer(&in->buffer, frame, iova);
}

void mdp_set_src_config(struct img_input *in,
			struct mdp_frame *frame, struct vb2_buffer *vb)
{
	dma_addr_t iova[IMG_MAX_PLANES] = {};

	mdp_vb_planes(vb, iova);
	mdp_set_src_config_iova(in, frame, iova);
}

static u32 mdp_to_fixed(u32 *r, struct v4l2_fract *f)
{
	u32 q;

	if (f->denominator == 0) {
		*r = 0;
		return 0;
	}

	q = f->numerator / f->denominator;
	*r = div_u64(((u64)f->numerator - q * f->denominator) <<
		     IMG_SUBPIXEL_SHIFT, f->denominator);
	return q;
}

static void mdp_set_src_crop(struct img_crop *c, struct mdp_crop *crop)
{
	c->left = crop->c.left
		+ mdp_to_fixed(&c->left_subpix, &crop->left_subpix);
	c->top = crop->c.top
		+ mdp_to_fixed(&c->top_subpix, &crop->top_subpix);
	c->width = crop->c.width
		+ mdp_to_fixed(&c->width_subpix, &crop->width_subpix);
	c->height = crop->c.height
		+ mdp_to_fixed(&c->height_subpix, &crop->height_subpix);
}

static void mdp_set_orientation(struct img_output *out,
				s32 rotation, bool hflip, bool vflip)
{
	u8 flip = 0;

	if (hflip)
		flip ^= 1;
	if (vflip) {
		/*
		 * A vertical flip is equivalent to
		 * a 180-degree rotation with a horizontal flip
		 */
		rotation += 180;
		flip ^= 1;
	}

	out->rotation = rotation % 360;
	if (flip != 0)
		out->flags |= IMG_CTRL_FLAG_HFLIP;
	else
		out->flags &= ~IMG_CTRL_FLAG_HFLIP;
}

/* One composed plane's write geometry, in bytes, derived from the placement the
 * client asked for: see mdp_apply_compose_offset(). */
struct mdp_compose_bias {
	u64		stride;		/* the plane's pitch */
	u64		row_ofst;	/* (top >> vsub) * stride */
	u64		col_ofst;	/* (left >> hsub) * bytes per column */
	u64		row_bytes;	/* (width >> hsub) * bytes per column */
	u64		extent;		/* first written byte to the last, exclusive */
};

/*
 * Bias each output plane's iova by the COMPOSE placement offset (left,top), so a
 * client that set a sub-region V4L2_SEL_TGT_COMPOSE on the CAPTURE queue gets the
 * (scaled) result written at (left,top) inside the destination buffer rather than
 * at the buffer origin. Without this, mdp_set_dst_config only honoured the compose
 * SIZE (out->buffer.format.width/height = compose.width/height); the left/top
 * placement was silently dropped for every client (the N3 bug -- it was never a
 * REQBUFS-vs-CREATE_BUFS divergence, both lost placement identically). The WROT
 * (mt8195) / WDMA (mt8183) base address comes from out->buffer.iova[], with the
 * SCP/kernel-direct config computing a frame-origin-relative VIDO/WDMA offset on
 * top, so biasing the base places the whole write region without disturbing the
 * per-tile offsets. The destination stride stays the full buffer pitch
 * (mdp_prepare_buffer derives it from frame->format), so compose.width-wide rows
 * land at the right pitch.
 *
 * Per-plane byte offset = (top >> vsub) * stride + (left >> hsub) * bytes_per_col:
 *   plane 0      : vsub=hsub=0, bytes_per_col = row_depth[0]/8 (NV12=1, RGB24=3,
 *                  YUYV=2, ARGB=4 ...).
 *   chroma plane : vsub/hsub from the colour format; an interleaved UV co-plane
 *                  (NV12/NV16) packs both samples per chroma column = 2 bytes,
 *                  a separate U/V plane (I420/YV12) = 1 byte.
 * For a full-frame compose (left==top==0, every existing validated op) the offset
 * is 0, so all current paths are byte-identical.
 *
 * The placement is checked before it is applied, twice: geometrically against
 * the capture format (the same mdp_compose_within_capture() the client meets at
 * S_SELECTION time), and in bytes against the mapping each plane actually lands
 * in. A plane the queue allocated is bounded by its own length; a plane
 * mdp_prepare_buffer() chained inside plane 0 is bounded by plane 0's length. A
 * plane that reports no length is checked geometrically only, as
 * mdp_buffer_planes_contig() already declines to trust an absent length.
 */
static void mdp_compose_bias(const struct mdp_format *fmt, enum mdp_color c,
			     const struct img_image_buffer *b,
			     const struct v4l2_rect *compose, unsigned int i,
			     struct mdp_compose_bias *g)
{
	u32 vsub = i ? MDP_COLOR_GET_V_SUBSAMPLE(c) : 0;
	u32 hsub = i ? MDP_COLOR_GET_H_SUBSAMPLE(c) : 0;
	u64 rows = (u64)compose->height >> vsub;

	g->stride = b->format.plane_fmt[i].stride;
	g->row_ofst = ((u64)compose->top >> vsub) * g->stride;
	g->col_ofst = ((u64)compose->left >> hsub) *
		      (i ? (MDP_COLOR_IS_UV_COPLANE(c) ? 2 : 1) :
			   fmt->row_depth[0] / 8);
	g->row_bytes = ((u64)compose->width >> hsub) *
		       (i ? (MDP_COLOR_IS_UV_COPLANE(c) ? 2 : 1) :
			  fmt->row_depth[0] / 8);
	/* The last row is the far edge of the write: (rows-1) pitches in, then
	 * that row's own bytes. No plane count, no height rounding guess-work --
	 * this is the range WROT/WDMA will actually touch. u64 end to end: a u32
	 * product here is what wrapped the IOVA and aimed the write anywhere in
	 * MDP's M4U domain (K79). */
	g->extent = rows ? (rows - 1) * g->stride + g->row_bytes : 0;
}

static int mdp_apply_compose_offset(struct img_image_buffer *b,
				    struct mdp_frame *frame,
				    const u32 *plane_len)
{
	const struct mdp_format *fmt = frame->mdp_fmt;
	enum mdp_color c = fmt->mdp_color;
	unsigned int nplanes = MDP_COLOR_GET_PLANE_COUNT(c);
	unsigned int num_planes = frame->format.fmt.pix_mp.num_planes;
	unsigned int i;

	if (!frame->compose_set)
		return 0;
	if (mdp_compose_within_capture(frame, &frame->compose))
		return -EINVAL;
	if (!frame->compose.left && !frame->compose.top)
		return 0;

	/* Every plane is checked before any of them is biased, so a placement
	 * that does not fit the destination refuses the job instead of leaving
	 * the buffer half-biased. */
	if (plane_len) {
		for (i = 0; i < nplanes && i < IMG_MAX_PLANES; ++i) {
			struct mdp_compose_bias g;
			u64 base = 0;
			u32 len;

			mdp_compose_bias(fmt, c, b, &frame->compose, i, &g);
			/* one composed row, placed at its column, stays inside
			 * the pitch it is written at */
			if (g.col_ofst + g.row_bytes > g.stride)
				return -EINVAL;
			if (i < num_planes) {
				len = plane_len[i];
			} else {
				/* contiguous plane, chained inside plane 0 */
				len = plane_len[0];
				base = (u64)b->iova[i] - (u64)b->iova[0];
			}
			if (!len)
				continue;
			if (base + g.row_ofst + g.col_ofst + g.extent > (u64)len)
				return -EINVAL;
		}
	}

	for (i = 0; i < nplanes && i < IMG_MAX_PLANES; ++i) {
		struct mdp_compose_bias g;

		mdp_compose_bias(fmt, c, b, &frame->compose, i, &g);
		b->iova[i] += (dma_addr_t)(g.row_ofst + g.col_ofst);
	}
	return 0;
}

int mdp_set_dst_config_iova(struct img_output *out, struct mdp_frame *frame,
			    const dma_addr_t *iova, const u32 *plane_len)
{
	int ret;

	out->buffer.format.width = frame->compose.width;
	out->buffer.format.height = frame->compose.height;
	mdp_prepare_buffer(&out->buffer, frame, iova);
	ret = mdp_apply_compose_offset(&out->buffer, frame, plane_len);
	if (ret)
		return ret;
	mdp_set_src_crop(&out->crop, &frame->crop);
	mdp_set_orientation(out, frame->rotation, frame->hflip, frame->vflip);
	return 0;
}

int mdp_set_dst_config(struct img_output *out,
		       struct mdp_frame *frame, struct vb2_buffer *vb)
{
	dma_addr_t iova[IMG_MAX_PLANES] = {};
	u32 plane_len[IMG_MAX_PLANES] = {};
	unsigned int i;

	mdp_vb_planes(vb, iova);
	for (i = 0; i < vb->num_planes && i < IMG_MAX_PLANES; i++)
		plane_len[i] = vb->planes[i].length;
	return mdp_set_dst_config_iova(out, frame, iova, plane_len);
}

int mdp_frameparam_init(struct mdp_dev *mdp, struct mdp_frameparam *param)
{
	struct mdp_frame *frame;

	if (!param)
		return -EINVAL;

	INIT_LIST_HEAD(&param->list);
	param->limit = mdp->mdp_data->def_limit;
	param->type = MDP_STREAM_TYPE_BITBLT;

	frame = &param->output;
	frame->format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	frame->mdp_fmt = mdp_try_fmt_mplane(mdp, &frame->format, param, 0);
	frame->ycbcr_prof =
		mdp_map_ycbcr_prof_mplane(&frame->format,
					  frame->mdp_fmt->mdp_color);
	frame->usage = MDP_BUFFER_USAGE_HW_READ;

	param->num_captures = 1;
	frame = &param->captures[0];
	frame->format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	frame->mdp_fmt = mdp_try_fmt_mplane(mdp, &frame->format, param, 0);
	frame->ycbcr_prof =
		mdp_map_ycbcr_prof_mplane(&frame->format,
					  frame->mdp_fmt->mdp_color);
	frame->usage = MDP_BUFFER_USAGE_MDP;
	frame->crop.c.width = param->output.format.fmt.pix_mp.width;
	frame->crop.c.height = param->output.format.fmt.pix_mp.height;
	frame->compose.width = frame->format.fmt.pix_mp.width;
	frame->compose.height = frame->format.fmt.pix_mp.height;
	/* No client S_SELECTION yet: S_FMT defaults crop/compose to the full
	 * frame rather than keeping this minimum-format default (see
	 * mdp_default_or_keep_rect / KI-009).
	 */
	frame->crop_set = 0;
	frame->compose_set = 0;

	return 0;
}
