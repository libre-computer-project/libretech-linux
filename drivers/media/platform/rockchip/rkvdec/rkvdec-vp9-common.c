// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip video decoder VP9 common functions
 *
 * Copyright (C) 2019 Collabora, Ltd.
 *	Boris Brezillon <boris.brezillon@collabora.com>
 * Copyright (C) 2021 Collabora, Ltd.
 *	Andrzej Pietrasiewicz <andrzej.p@collabora.com>
 *
 * Copyright (C) 2016 Rockchip Electronics Co., Ltd.
 *	Alpha Lin <Alpha.Lin@rock-chips.com>
 */
#include <linux/v4l2-common.h>
#include <media/v4l2-h264.h>
#include <media/v4l2-mem2mem.h>

#include "rkvdec.h"
#include "rkvdec-vp9-common.h"

void write_coeff_plane(const u8 coef[6][6][3], u8 *coeff_plane)
{
	unsigned int idx = 0, byte_count = 0;
	int k, m, n;
	u8 p;

	for (k = 0; k < 6; k++) {
		for (m = 0; m < 6; m++) {
			for (n = 0; n < 3; n++) {
				p = coef[k][m][n];
				coeff_plane[idx++] = p;
				byte_count++;
				if (byte_count == 27) {
					idx += 5;
					byte_count = 0;
				}
			}
		}
	}
}

/*
 * The profiles are those that the decoder's menu control offers. The bit depth
 * and the subsampling follow from the profile (validate_vp9_frame()), but for
 * profile 2, which may have 12 bit.
 */
bool rkvdec_vp9_profile_supported(struct rkvdec_ctx *ctx,
				  const struct v4l2_ctrl_vp9_frame *frame)
{
	const struct rkvdec_ctrls *ctrls = ctx->coded_fmt_desc->ctrls;
	unsigned int i;

	if (frame->bit_depth > 10)
		return false;

	/* v4l2_ctrl_find() would take the lock that try_ctrl() is called with */
	for (i = 0; i < ctrls->num_ctrls; i++) {
		const struct v4l2_ctrl_config *cfg = &ctrls->ctrls[i].cfg;

		if (cfg->id == V4L2_CID_MPEG_VIDEO_VP9_PROFILE)
			return frame->profile <= cfg->max &&
			       !(cfg->menu_skip_mask & BIT_ULL(frame->profile));
	}

	return false;
}

/*
 * The RK3328, the RK3399 and the RK3568 decode the inter frames of a picture
 * under 64 pixels in either dimension wrong without reporting an error, and
 * so does Rockchip's MPP on the RK3328. No format is larger than frmsize.
 */
bool rkvdec_vp9_frame_supported(struct rkvdec_ctx *ctx,
				const struct v4l2_ctrl_vp9_frame *frame)
{
	const struct rkvdec_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	u32 width = frame->frame_width_minus_1 + 1;
	u32 height = frame->frame_height_minus_1 + 1;

	return width >= desc->min_picture && height >= desc->min_picture &&
	       width <= desc->frmsize.max_width &&
	       height <= desc->frmsize.max_height &&
	       rkvdec_vp9_profile_supported(ctx, frame);
}

struct rkvdec_decoded_buffer *
get_ref_buf_vp9(struct rkvdec_ctx *ctx, struct vb2_v4l2_buffer *dst, u64 timestamp)
{
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_queue *cap_q = &m2m_ctx->cap_q_ctx.q;
	struct vb2_buffer *buf;

	/*
	 * If a ref is unused or invalid, address of current destination
	 * buffer is returned.
	 */
	buf = vb2_find_buffer(cap_q, timestamp);
	if (!buf)
		buf = &dst->vb2_buf;

	return vb2_to_rkvdec_decoded_buf(buf);
}

void update_dec_buf_info(struct rkvdec_ctx *ctx,
			 struct rkvdec_decoded_buffer *buf,
			 const struct v4l2_ctrl_vp9_frame *dec_params)
{
	const struct v4l2_pix_format_mplane *fmt = &ctx->decoded_fmt.fmt.pix_mp;

	buf->vp9.width = dec_params->frame_width_minus_1 + 1;
	buf->vp9.height = dec_params->frame_height_minus_1 + 1;
	buf->vp9.bit_depth = dec_params->bit_depth;
	/* as config_registers() programs the output strides */
	buf->vp9.pitch = round_up(fmt->width * dec_params->bit_depth, 512) / 8;
	buf->vp9.aligned_height = round_up(fmt->height, 64);
}
