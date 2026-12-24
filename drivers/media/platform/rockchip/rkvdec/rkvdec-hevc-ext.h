/* SPDX-License-Identifier: GPL-2.0 */
#ifndef RKVDEC_HEVC_EXT_H_
#define RKVDEC_HEVC_EXT_H_

#include <linux/types.h>
#include <media/v4l2-ctrls.h>

struct rkvdec_hevc_ext_params {
	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	const struct v4l2_ctrl_hevc_decode_params *decode_params;
	const struct v4l2_ctrl_hevc_slice_params *slices;
	u32 num_slices;
};

int rkvdec_hevc_strip_header_ext(u8 *dst, u32 cap, const u8 *src, u32 len,
				 const struct rkvdec_hevc_ext_params *e);

#endif
