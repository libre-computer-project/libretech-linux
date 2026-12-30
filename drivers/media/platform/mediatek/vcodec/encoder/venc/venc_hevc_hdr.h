/* SPDX-License-Identifier: GPL-2.0 */
/*
 * HEVC VPS/SPS/PPS writer for the MT8195 open-SCP HEVC encoder. The VENC
 * hardware writes each slice header and slice data; these three parameter
 * sets are written by the driver, with the values the slice headers the
 * hardware writes assume (CTB 32, minimum CB 16, POC LSB 8 bits, one
 * short-term RPS of one previous picture, temporal MVP, SAO, cu_qp_delta).
 */
#ifndef _VENC_HEVC_HDR_H_
#define _VENC_HEVC_HDR_H_

struct venc_hevc_hdr_params {
	unsigned int width;		/* visible width, pixels */
	unsigned int height;		/* visible height, pixels */
	unsigned int level_idc;		/* general_level_idc, 30 * level */
	unsigned int tier;		/* general_tier_flag: 0 Main, 1 High */
	unsigned int bit_depth;		/* 8 (Main) or 10 (Main 10), luma and chroma */
	unsigned int fps;		/* frames per second */
	unsigned int video_format;	/* VUI video_format */
	unsigned int full_range;	/* VUI video_full_range_flag */
	unsigned int colour_primaries;
	unsigned int transfer_characteristics;
	unsigned int matrix_coefficients;
};

/* the smallest general_level_idc whose MaxLumaPs holds width x height,
 * or @req when that is larger */
unsigned int venc_hevc_level_for_size(unsigned int width, unsigned int height, unsigned int req);

/* writes start code + VPS, SPS and PPS NAL units into buf; returns the
 * byte count, or -1 when cap is too small */
int venc_hevc_write_headers(const struct venc_hevc_hdr_params *p, unsigned char *buf, unsigned int cap);

#endif
