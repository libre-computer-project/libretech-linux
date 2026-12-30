// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU codec driver
 *
 * Copyright (C) 2018 Rockchip Electronics Co., Ltd.
 *	Jeffy Chen <jeffy.chen@rock-chips.com>
 */

#include <linux/clk.h>

#include "hantro.h"
#include "hantro_jpeg.h"
#include "hantro_g1_regs.h"
#include "hantro_h1_regs.h"
#include "rockchip_vpu2_regs.h"
#include "rockchip_vpu981_regs.h"

#define RK3066_ACLK_MAX_FREQ (300 * 1000 * 1000)
#define RK3288_ACLK_MAX_FREQ (400 * 1000 * 1000)

#define ROCKCHIP_VPU981_MIN_SIZE 64

/*
 * Supported formats.
 */

/*
 * The VEPU2 codes wrong motion vectors in pictures up to 112 wide, and at 128
 * the stream still depends on the picture that the block coded before. From
 * 144 on, both are right, at each height from 96. A JPEG has no such limit.
 */
#define ROCKCHIP_VPU_ENC_INTER_MIN_WIDTH	144

#define ROCKCHIP_VPU_ENC_FMTS						\
	{								\
		.fourcc = V4L2_PIX_FMT_YUV420M,				\
		.codec_mode = HANTRO_MODE_NONE,				\
		.enc_fmt = ROCKCHIP_VPU_ENC_FMT_YUV420P,		\
	},								\
	{								\
		.fourcc = V4L2_PIX_FMT_NV12M,				\
		.codec_mode = HANTRO_MODE_NONE,				\
		.enc_fmt = ROCKCHIP_VPU_ENC_FMT_YUV420SP,		\
	},								\
	{								\
		.fourcc = V4L2_PIX_FMT_YUYV,				\
		.codec_mode = HANTRO_MODE_NONE,				\
		.enc_fmt = ROCKCHIP_VPU_ENC_FMT_YUYV422,		\
	},								\
	{								\
		.fourcc = V4L2_PIX_FMT_UYVY,				\
		.codec_mode = HANTRO_MODE_NONE,				\
		.enc_fmt = ROCKCHIP_VPU_ENC_FMT_UYVY422,		\
	},								\
	{								\
		.fourcc = V4L2_PIX_FMT_JPEG,				\
		.codec_mode = HANTRO_MODE_JPEG_ENC,			\
		.max_depth = 2,						\
		.header_size = JPEG_HEADER_SIZE,			\
		.frmsize = {						\
			.min_width = 96,				\
			.max_width = 8192,				\
			.step_width = MB_DIM,				\
			.min_height = 32,				\
			.max_height = 8192,				\
			.step_height = MB_DIM,				\
		},							\
	},								\
	{								\
		.fourcc = V4L2_PIX_FMT_H264,				\
		.codec_mode = HANTRO_MODE_H264_ENC,			\
		.max_depth = 2,						\
		.frmsize = {						\
			.min_width = ROCKCHIP_VPU_ENC_INTER_MIN_WIDTH,	\
			.max_width = FMT_FHD_WIDTH,			\
			.step_width = MB_DIM,				\
			.min_height = 96,				\
			.max_height = FMT_FHD_HEIGHT,			\
			.step_height = MB_DIM,				\
		},							\
	}

static const struct hantro_fmt rockchip_vpu_enc_fmts[] = {
	ROCKCHIP_VPU_ENC_FMTS,
};

/*
 * The VEPU2 of the RK3399 and of the RK3328 also encodes VP8 (key and inter
 * frames), as Rockchip MPP's one VEPU2 VP8 HAL does for both. VP8 is offered
 * on those two variants alone: the table above is shared with variants
 * whose codec ops have no VP8 encoder.
 */
static const struct hantro_fmt rockchip_vpu2_vp8_enc_fmts[] = {
	ROCKCHIP_VPU_ENC_FMTS,
	/*
	 * 32-bit RGB as a display scans it out (DRM XRGB8888 and ARGB8888:
	 * B, G, R, X/A in memory), for the H.264 encoder alone, which converts
	 * it to YUV in hardware: a framebuffer encodes as it is, imported.
	 */
	{
		.fourcc = V4L2_PIX_FMT_XBGR32,
		.codec_mode = HANTRO_MODE_NONE,
		.enc_fmt = ROCKCHIP_VPU_ENC_FMT_RGB888,
	},
	{
		.fourcc = V4L2_PIX_FMT_ABGR32,
		.codec_mode = HANTRO_MODE_NONE,
		.enc_fmt = ROCKCHIP_VPU_ENC_FMT_RGB888,
	},
	/*
	 * NV12 in one buffer, the chroma right after the luma rows: how a
	 * display writeback node lays out a frame, imported as it is. The H.264
	 * encoder alone points its chroma input there.
	 */
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.enc_fmt = ROCKCHIP_VPU_ENC_FMT_YUV420SP,
	},
	{
		.fourcc = V4L2_PIX_FMT_VP8,
		.codec_mode = HANTRO_MODE_VP8_ENC,
		.max_depth = 2,
		.frmsize = {
			.min_width = ROCKCHIP_VPU_ENC_INTER_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = 96,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

static const struct hantro_fmt rockchip_vpu1_postproc_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_YUYV,
		.codec_mode = HANTRO_MODE_NONE,
		.postprocessed = true,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

static const struct hantro_fmt rockchip_vpu981_postproc_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.postprocessed = true,
		.frmsize = {
			.min_width = ROCKCHIP_VPU981_MIN_SIZE,
			.max_width = FMT_4K_WIDTH,
			.step_width = MB_DIM,
			.min_height = ROCKCHIP_VPU981_MIN_SIZE,
			.max_height = FMT_4K_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_NV15,
		.codec_mode = HANTRO_MODE_NONE,
		.match_depth = true,
		.postprocessed = true,
		.frmsize = {
			.min_width = ROCKCHIP_VPU981_MIN_SIZE,
			.max_width = FMT_4K_WIDTH,
			.step_width = MB_DIM,
			.min_height = ROCKCHIP_VPU981_MIN_SIZE,
			.max_height = FMT_4K_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.codec_mode = HANTRO_MODE_NONE,
		.match_depth = true,
		.postprocessed = true,
		.frmsize = {
			.min_width = ROCKCHIP_VPU981_MIN_SIZE,
			.max_width = FMT_4K_WIDTH,
			.step_width = MB_DIM,
			.min_height = ROCKCHIP_VPU981_MIN_SIZE,
			.max_height = FMT_4K_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

static const struct hantro_fmt rk3066_vpu_dec_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.codec_mode = HANTRO_MODE_H264_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG2_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_VP8_FRAME,
		.codec_mode = HANTRO_MODE_VP8_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

static const struct hantro_fmt rk3288_vpu_dec_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_4K_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_4K_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.codec_mode = HANTRO_MODE_H264_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_4K_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_4K_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG2_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_VP8_FRAME,
		.codec_mode = HANTRO_MODE_VP8_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_UHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_UHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

static const struct hantro_fmt rockchip_vdpu2_dec_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.codec_mode = HANTRO_MODE_H264_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG2_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_VP8_FRAME,
		.codec_mode = HANTRO_MODE_VP8_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_UHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_UHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

/*
 * The JPEG decoder's picture size, in macroblocks, is 9 bits wide and 8 bits
 * high (VDPU_JPEG_MB_WIDTH, VDPU_JPEG_MB_HEIGHT): 255 rows, and 510 columns so
 * that 4:1:1's even width in macroblocks still fits.
 */
#define RK3328_JPEG_MAX_WIDTH	(510 * MB_DIM)
#define RK3328_JPEG_MAX_HEIGHT	(255 * MB_DIM)

/* _step_w: the MCU width rounded up to whole macroblocks (32 for 4:1:1) */
#define RK3328_JPEG_RAW_FMT(_fourcc, _step_w)			\
	{							\
		.fourcc = _fourcc,				\
		.codec_mode = HANTRO_MODE_NONE,			\
		.dec_src_fourcc = V4L2_PIX_FMT_JPEG,		\
		.frmsize = {					\
			.min_width = FMT_MIN_WIDTH,		\
			.max_width = RK3328_JPEG_MAX_WIDTH,	\
			.step_width = _step_w,			\
			.min_height = FMT_MIN_HEIGHT,		\
			.max_height = RK3328_JPEG_MAX_HEIGHT,	\
			.step_height = MB_DIM,			\
		},						\
	}

/*
 * The VDPU2 formats plus baseline JPEG decode, validated on the RK3328. The
 * JPEG decoder writes the picture's own sampling: NV12 for 4:2:0, and the
 * formats below (offered only with a JPEG OUTPUT format) for the others.
 */
static const struct hantro_fmt rk3328_vpu_dec_fmts[] = {
	{
		/*
		 * A decoder's CAPTURE size is the OUTPUT size clamped to this raw
		 * format's frmsize, so it must cover the largest coded format: the
		 * JPEG decoder's. The coded entries below still bound H.264,
		 * MPEG-2 and VP8 at 1080p on OUTPUT.
		 */
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = RK3328_JPEG_MAX_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = RK3328_JPEG_MAX_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_NV16, MB_DIM),
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_NV24, MB_DIM),
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_NV40, MB_DIM),
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_NV11, 2 * MB_DIM),
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_GREY, MB_DIM),
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.codec_mode = HANTRO_MODE_H264_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG2_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		/* the MPEG-2 decoder in its MPEG-1 mode (rockchip_vpu2_hw_mpeg2_dec.c) */
		.fourcc = V4L2_PIX_FMT_MPEG1_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG4_SLICE,
		.codec_mode = HANTRO_MODE_MPEG4_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		/*
		 * The RK3328's VPU2 decodes VP8 up to 1080p (datasheet: "VP8, up to
		 * 1080P @ 60fps"). Beyond 1920x1088 it returns the same wrong frame
		 * for every frame instead of failing, so do not offer more.
		 */
		.fourcc = V4L2_PIX_FMT_VP8_FRAME,
		.codec_mode = HANTRO_MODE_VP8_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_JPEG,
		.codec_mode = HANTRO_MODE_JPEG_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = RK3328_JPEG_MAX_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = RK3328_JPEG_MAX_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

/*
 * rockchip_vdpu2_dec_fmts plus MPEG-1, MPEG-4/H.263, and baseline JPEG decode,
 * with the raw formats and the size limit of rk3328_vpu_dec_fmts, whose
 * decoder is of the same kind.
 */
static const struct hantro_fmt rk3568_vpu_dec_fmts[] = {
	{
		/* must cover the largest coded format, see rk3328_vpu_dec_fmts */
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = RK3328_JPEG_MAX_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = RK3328_JPEG_MAX_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_NV16, MB_DIM),
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_NV24, MB_DIM),
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_NV40, MB_DIM),
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_NV11, 2 * MB_DIM),
	RK3328_JPEG_RAW_FMT(V4L2_PIX_FMT_GREY, MB_DIM),
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.codec_mode = HANTRO_MODE_H264_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG2_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		/* the MPEG-2 decoder in its MPEG-1 mode (rockchip_vpu2_hw_mpeg2_dec.c) */
		.fourcc = V4L2_PIX_FMT_MPEG1_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG4_SLICE,
		.codec_mode = HANTRO_MODE_MPEG4_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		/*
		 * Not FMT_UHD as in rockchip_vdpu2_dec_fmts. There the 1080p
		 * limit of NV12 made rockchip_vpu2_vp8_dec_run() refuse every
		 * larger frame; with the NV12 limit above it would run them.
		 */
		.fourcc = V4L2_PIX_FMT_VP8_FRAME,
		.codec_mode = HANTRO_MODE_VP8_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_JPEG,
		.codec_mode = HANTRO_MODE_JPEG_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = RK3328_JPEG_MAX_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = RK3328_JPEG_MAX_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

static const struct hantro_fmt rk3399_vpu_dec_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_MPEG2_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		/* the MPEG-2 decoder in its MPEG-1 mode (rockchip_vpu2_hw_mpeg2_dec.c) */
		.fourcc = V4L2_PIX_FMT_MPEG1_SLICE,
		.codec_mode = HANTRO_MODE_MPEG2_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_FHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_FHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_VP8_FRAME,
		.codec_mode = HANTRO_MODE_VP8_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = FMT_UHD_WIDTH,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = FMT_UHD_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

static const struct hantro_fmt rockchip_vpu981_dec_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12_4L4,
		.codec_mode = HANTRO_MODE_NONE,
		.match_depth = true,
		.frmsize = {
			.min_width = ROCKCHIP_VPU981_MIN_SIZE,
			.max_width = FMT_4K_WIDTH,
			.step_width = MB_DIM,
			.min_height = ROCKCHIP_VPU981_MIN_SIZE,
			.max_height = FMT_4K_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_NV15_4L4,
		.codec_mode = HANTRO_MODE_NONE,
		.match_depth = true,
		.frmsize = {
			.min_width = ROCKCHIP_VPU981_MIN_SIZE,
			.max_width = FMT_4K_WIDTH,
			.step_width = MB_DIM,
			.min_height = ROCKCHIP_VPU981_MIN_SIZE,
			.max_height = FMT_4K_HEIGHT,
			.step_height = MB_DIM,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_AV1_FRAME,
		.codec_mode = HANTRO_MODE_AV1_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = ROCKCHIP_VPU981_MIN_SIZE,
			.max_width = FMT_4K_WIDTH,
			.step_width = MB_DIM,
			.min_height = ROCKCHIP_VPU981_MIN_SIZE,
			.max_height = FMT_4K_HEIGHT,
			.step_height = MB_DIM,
		},
	},
};

static irqreturn_t rockchip_vpu1_vepu_irq(int irq, void *dev_id)
{
	struct hantro_dev *vpu = dev_id;
	enum vb2_buffer_state state;
	u32 status;

	status = vepu_read(vpu, H1_REG_INTERRUPT);
	state = (status & H1_REG_INTERRUPT_FRAME_RDY) ?
		VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;

	vepu_write(vpu, 0, H1_REG_INTERRUPT);
	vepu_write(vpu, 0, H1_REG_AXI_CTRL);

	hantro_irq_done(vpu, state);

	return IRQ_HANDLED;
}

static irqreturn_t rockchip_vpu2_vdpu_irq(int irq, void *dev_id)
{
	struct hantro_dev *vpu = dev_id;
	enum vb2_buffer_state state;
	u32 status;

	/*
	 * DEC_IRQ is set for every interrupt the decoder raises, a timeout,
	 * a bus error or a stream error included: only DEC_RDY_INT is a
	 * picture the decoder finished. A picture it gave up on was handed
	 * back as DONE, half written, and everything predicted from it came
	 * out as garbage with nothing in the log.
	 *
	 * The decoders are no longer started with their timeout enabled: on
	 * the RK3399 a DDR rate switch idles the VCODEC NIU for the retrain
	 * (BL31 stalls, rather than errors, a master inside the switch), and
	 * the decoder's own timeout fired inside that stall and abandoned the
	 * picture -- status 0x2001, 14 times in 5 passes of switches every
	 * 150 ms, never with the rate held. A decode that really hangs is
	 * still caught by hantro_watchdog().
	 */
	status = vdpu_read(vpu, VDPU_REG_INTERRUPT);
	state = (status & VDPU_REG_INTERRUPT_DEC_RDY_INT) &&
		!(status & (VDPU_REG_INTERRUPT_DEC_TIMEOUT |
			    VDPU_REG_INTERRUPT_DEC_ERROR_INT |
			    VDPU_REG_INTERRUPT_DEC_BUS_INT)) ?
		VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;
	if (state == VB2_BUF_STATE_ERROR)
		dev_warn_ratelimited(vpu->dev,
				     "decoder interrupt status %#x: picture not decoded%s%s%s\n",
				     status,
				     status & VDPU_REG_INTERRUPT_DEC_TIMEOUT ? " (timeout)" : "",
				     status & VDPU_REG_INTERRUPT_DEC_BUS_INT ? " (bus error)" : "",
				     status & VDPU_REG_INTERRUPT_DEC_ERROR_INT ? " (stream error)" : "");

	vdpu_write(vpu, 0, VDPU_REG_INTERRUPT);
	vdpu_write(vpu, 0, VDPU_REG_AXI_CTRL);

	hantro_irq_done(vpu, state);

	return IRQ_HANDLED;
}

static irqreturn_t rockchip_vpu2_vepu_irq(int irq, void *dev_id)
{
	struct hantro_dev *vpu = dev_id;
	enum vb2_buffer_state state;
	u32 status;

	/*
	 * A frame is encoded only when FRAME_READY is set with none of the
	 * timeout, bus-error or buffer-full status bits: a frame the encoder
	 * gave up on must not reach userspace as a good one.
	 */
	status = vepu_read(vpu, VEPU_REG_INTERRUPT);
	state = (status & VEPU_REG_INTERRUPT_FRAME_READY) &&
		!(status & (VEPU_REG_INTERRUPT_TIMEOUT |
			    VEPU_REG_INTERRUPT_BUS_ERROR |
			    VEPU_REG_INTERRUPT_BUFFER_FULL)) ?
		VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;
	if (state == VB2_BUF_STATE_ERROR)
		dev_warn_ratelimited(vpu->dev,
				     "encoder interrupt status %#x: frame not encoded%s%s%s\n",
				     status,
				     status & VEPU_REG_INTERRUPT_TIMEOUT ? " (timeout)" : "",
				     status & VEPU_REG_INTERRUPT_BUS_ERROR ? " (bus error)" : "",
				     status & VEPU_REG_INTERRUPT_BUFFER_FULL ? " (buffer full)" : "");

	vepu_write(vpu, 0, VEPU_REG_INTERRUPT);
	vepu_write(vpu, 0, VEPU_REG_AXI_CTRL);

	hantro_irq_done(vpu, state);

	return IRQ_HANDLED;
}

static irqreturn_t rk3588_vpu981_irq(int irq, void *dev_id)
{
	struct hantro_dev *vpu = dev_id;
	enum vb2_buffer_state state;
	u32 status;

	status = vdpu_read(vpu, AV1_REG_INTERRUPT);
	state = (status & AV1_REG_INTERRUPT_DEC_RDY_INT) ?
		VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;

	vdpu_write(vpu, 0, AV1_REG_INTERRUPT);
	vdpu_write(vpu, AV1_REG_CONFIG_DEC_CLK_GATE_E, AV1_REG_CONFIG);

	hantro_irq_done(vpu, state);

	return IRQ_HANDLED;
}

static int rk3036_vpu_hw_init(struct hantro_dev *vpu)
{
	/* Bump ACLK to max. possible freq. to improve performance. */
	clk_set_rate(vpu->clocks[0].clk, RK3066_ACLK_MAX_FREQ);
	return 0;
}

static int rk3066_vpu_hw_init(struct hantro_dev *vpu)
{
	/* Bump ACLKs to max. possible freq. to improve performance. */
	clk_set_rate(vpu->clocks[0].clk, RK3066_ACLK_MAX_FREQ);
	clk_set_rate(vpu->clocks[2].clk, RK3066_ACLK_MAX_FREQ);
	return 0;
}

static int rockchip_vpu_hw_init(struct hantro_dev *vpu)
{
	/* Bump ACLK to max. possible freq. to improve performance. */
	clk_set_rate(vpu->clocks[0].clk, RK3288_ACLK_MAX_FREQ);
	return 0;
}

static void rk3066_vpu_dec_reset(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;

	vdpu_write(vpu, G1_REG_INTERRUPT_DEC_IRQ_DIS, G1_REG_INTERRUPT);
	vdpu_write(vpu, G1_REG_CONFIG_DEC_CLK_GATE_E, G1_REG_CONFIG);
}

static void rockchip_vpu1_enc_reset(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;

	vepu_write(vpu, H1_REG_INTERRUPT_DIS_BIT, H1_REG_INTERRUPT);
	vepu_write(vpu, 0, H1_REG_ENC_CTRL);
	vepu_write(vpu, 0, H1_REG_AXI_CTRL);
}

static void rockchip_vpu2_dec_reset(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;

	vdpu_write(vpu, VDPU_REG_INTERRUPT_DEC_IRQ_DIS, VDPU_REG_INTERRUPT);
	vdpu_write(vpu, 0, VDPU_REG_EN_FLAGS);
	vdpu_write(vpu, 1, VDPU_REG_SOFT_RESET);
}

static void rockchip_vpu2_enc_reset(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;

	vepu_write(vpu, VEPU_REG_INTERRUPT_DIS_BIT, VEPU_REG_INTERRUPT);
	vepu_write(vpu, 0, VEPU_REG_ENCODE_START);
	vepu_write(vpu, 0, VEPU_REG_AXI_CTRL);
}

/*
 * Supported codec ops.
 */
static const struct hantro_codec_ops rk3036_vpu_codec_ops[] = {
	[HANTRO_MODE_H264_DEC] = {
		.run = hantro_g1_h264_dec_run,
		.reset = hantro_g1_reset,
		.init = hantro_h264_dec_init,
		.exit = hantro_h264_dec_exit,
	},
	[HANTRO_MODE_MPEG2_DEC] = {
		.run = hantro_g1_mpeg2_dec_run,
		.reset = hantro_g1_reset,
		.init = hantro_mpeg2_dec_init,
		.exit = hantro_mpeg2_dec_exit,
	},
	[HANTRO_MODE_VP8_DEC] = {
		.run = hantro_g1_vp8_dec_run,
		.reset = hantro_g1_reset,
		.init = hantro_vp8_dec_init,
		.exit = hantro_vp8_dec_exit,
	},
};

static const struct hantro_codec_ops rk3066_vpu_codec_ops[] = {
	[HANTRO_MODE_JPEG_ENC] = {
		.run = hantro_h1_jpeg_enc_run,
		.reset = rockchip_vpu1_enc_reset,
		.done = hantro_h1_jpeg_enc_done,
	},
	[HANTRO_MODE_H264_DEC] = {
		.run = hantro_g1_h264_dec_run,
		.reset = rk3066_vpu_dec_reset,
		.init = hantro_h264_dec_init,
		.exit = hantro_h264_dec_exit,
	},
	[HANTRO_MODE_MPEG2_DEC] = {
		.run = hantro_g1_mpeg2_dec_run,
		.reset = rk3066_vpu_dec_reset,
		.init = hantro_mpeg2_dec_init,
		.exit = hantro_mpeg2_dec_exit,
	},
	[HANTRO_MODE_VP8_DEC] = {
		.run = hantro_g1_vp8_dec_run,
		.reset = rk3066_vpu_dec_reset,
		.init = hantro_vp8_dec_init,
		.exit = hantro_vp8_dec_exit,
	},
};

static const struct hantro_codec_ops rk3288_vpu_codec_ops[] = {
	[HANTRO_MODE_JPEG_ENC] = {
		.run = hantro_h1_jpeg_enc_run,
		.reset = rockchip_vpu1_enc_reset,
		.done = hantro_h1_jpeg_enc_done,
	},
	[HANTRO_MODE_H264_DEC] = {
		.run = hantro_g1_h264_dec_run,
		.reset = hantro_g1_reset,
		.init = hantro_h264_dec_init,
		.exit = hantro_h264_dec_exit,
	},
	[HANTRO_MODE_MPEG2_DEC] = {
		.run = hantro_g1_mpeg2_dec_run,
		.reset = hantro_g1_reset,
		.init = hantro_mpeg2_dec_init,
		.exit = hantro_mpeg2_dec_exit,
	},
	[HANTRO_MODE_VP8_DEC] = {
		.run = hantro_g1_vp8_dec_run,
		.reset = hantro_g1_reset,
		.init = hantro_vp8_dec_init,
		.exit = hantro_vp8_dec_exit,
	},
};

static const struct hantro_codec_ops rk3399_vpu_codec_ops[] = {
	[HANTRO_MODE_JPEG_ENC] = {
		.run = rockchip_vpu2_jpeg_enc_run,
		.reset = rockchip_vpu2_enc_reset,
		.done = rockchip_vpu2_jpeg_enc_done,
	},
	[HANTRO_MODE_H264_ENC] = {
		.run = rockchip_vpu2_h264_enc_run,
		.reset = rockchip_vpu2_enc_reset,
		.done = rockchip_vpu2_h264_enc_done,
		.init = rockchip_vpu2_h264_enc_init,
		.exit = rockchip_vpu2_h264_enc_exit,
		.reset_state = rockchip_vpu2_h264_enc_reset_state,
	},
	[HANTRO_MODE_VP8_ENC] = {
		.run = rockchip_vpu2_vp8_enc_run,
		.reset = rockchip_vpu2_enc_reset,
		.done = rockchip_vpu2_vp8_enc_done,
		.init = rockchip_vpu2_vp8_enc_init,
		.exit = rockchip_vpu2_vp8_enc_exit,
		.reset_state = rockchip_vpu2_vp8_enc_reset_state,
	},
	/*
	 * Only the two variants with HANTRO_H264_ENCODER (rk3399_vpu, rk3328_vepu)
	 * can select this mode, and both use this table.
	 */
	[HANTRO_MODE_H264_SL_ENC] = {
		.run = rockchip_vpu2_h264_sl_enc_run,
		.reset = rockchip_vpu2_enc_reset,
		.done = rockchip_vpu2_h264_sl_enc_done,
		.init = rockchip_vpu2_h264_sl_enc_init,
		.exit = rockchip_vpu2_h264_sl_enc_exit,
	},
	[HANTRO_MODE_H264_DEC] = {
		.run = rockchip_vpu2_h264_dec_run,
		.reset = rockchip_vpu2_dec_reset,
		.init = hantro_h264_dec_init,
		.exit = hantro_h264_dec_exit,
	},
	[HANTRO_MODE_MPEG2_DEC] = {
		.run = rockchip_vpu2_mpeg2_dec_run,
		.reset = rockchip_vpu2_dec_reset,
		.init = hantro_mpeg2_dec_init,
		.exit = hantro_mpeg2_dec_exit,
	},
	[HANTRO_MODE_VP8_DEC] = {
		.run = rockchip_vpu2_vp8_dec_run,
		.reset = rockchip_vpu2_dec_reset,
		.init = hantro_vp8_dec_init,
		.exit = hantro_vp8_dec_exit,
	},
	[HANTRO_MODE_JPEG_DEC] = {
		.run = rockchip_vpu2_jpeg_dec_run,
		.reset = rockchip_vpu2_dec_reset,
		.init = rockchip_vpu2_jpeg_dec_init,
		.exit = rockchip_vpu2_jpeg_dec_exit,
		.parse_header = rockchip_vpu2_jpeg_dec_parse_header,
	},
	[HANTRO_MODE_MPEG4_DEC] = {
		.run = rockchip_vpu2_mpeg4_dec_run,
		.reset = rockchip_vpu2_dec_reset,
		.init = hantro_mpeg4_dec_init,
		.exit = hantro_mpeg4_dec_exit,
	},
};

static const struct hantro_codec_ops rk3568_vepu_codec_ops[] = {
	[HANTRO_MODE_JPEG_ENC] = {
		.run = rockchip_vpu2_jpeg_enc_run,
		.reset = rockchip_vpu2_enc_reset,
		.done = rockchip_vpu2_jpeg_enc_done,
	},
};

static const struct hantro_codec_ops rk3588_vpu981_codec_ops[] = {
	[HANTRO_MODE_AV1_DEC] = {
		.run = rockchip_vpu981_av1_dec_run,
		.init = rockchip_vpu981_av1_dec_init,
		.exit = rockchip_vpu981_av1_dec_exit,
		.done = rockchip_vpu981_av1_dec_done,
	},
};
/*
 * VPU variant.
 */

static const struct hantro_irq rockchip_vdpu1_irqs[] = {
	{ "vdpu", hantro_g1_irq },
};

static const struct hantro_irq rockchip_vpu1_irqs[] = {
	{ "vepu", rockchip_vpu1_vepu_irq },
	{ "vdpu", hantro_g1_irq },
};

static const struct hantro_irq rockchip_vdpu2_irqs[] = {
	{ "vdpu", rockchip_vpu2_vdpu_irq },
};

static const struct hantro_irq rockchip_vpu2_irqs[] = {
	{ "vepu", rockchip_vpu2_vepu_irq },
	{ "vdpu", rockchip_vpu2_vdpu_irq },
};

static const struct hantro_irq rk3568_vepu_irqs[] = {
	{ "vepu", rockchip_vpu2_vepu_irq },
};

static const char * const rk3066_vpu_clk_names[] = {
	"aclk_vdpu", "hclk_vdpu",
	"aclk_vepu", "hclk_vepu"
};

static const struct hantro_irq rk3588_vpu981_irqs[] = {
	{ "vdpu", rk3588_vpu981_irq },
};

static const char * const rockchip_vpu_clk_names[] = {
	"aclk", "hclk"
};

static const char * const rk3588_vpu981_vpu_clk_names[] = {
	"aclk", "hclk",
};

/* VDPU1/VEPU1 */

const struct hantro_variant rk3036_vpu_variant = {
	.dec_offset = 0x400,
	.dec_fmts = rk3066_vpu_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rk3066_vpu_dec_fmts),
	.postproc_fmts = rockchip_vpu1_postproc_fmts,
	.num_postproc_fmts = ARRAY_SIZE(rockchip_vpu1_postproc_fmts),
	.postproc_ops = &hantro_g1_postproc_ops,
	.codec = HANTRO_MPEG2_DECODER | HANTRO_VP8_DECODER |
		 HANTRO_H264_DECODER,
	.codec_ops = rk3036_vpu_codec_ops,
	.irqs = rockchip_vdpu1_irqs,
	.num_irqs = ARRAY_SIZE(rockchip_vdpu1_irqs),
	.init = rk3036_vpu_hw_init,
	.clk_names = rockchip_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rockchip_vpu_clk_names)
};

/*
 * Despite this variant has separate clocks for decoder and encoder,
 * it's still required to enable all four of them for either decoding
 * or encoding and we can't split it in separate g1/h1 variants.
 */
const struct hantro_variant rk3066_vpu_variant = {
	.enc_offset = 0x0,
	.enc_fmts = rockchip_vpu_enc_fmts,
	.num_enc_fmts = ARRAY_SIZE(rockchip_vpu_enc_fmts),
	.dec_offset = 0x400,
	.dec_fmts = rk3066_vpu_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rk3066_vpu_dec_fmts),
	.postproc_fmts = rockchip_vpu1_postproc_fmts,
	.num_postproc_fmts = ARRAY_SIZE(rockchip_vpu1_postproc_fmts),
	.postproc_ops = &hantro_g1_postproc_ops,
	.codec = HANTRO_JPEG_ENCODER | HANTRO_MPEG2_DECODER |
		 HANTRO_VP8_DECODER | HANTRO_H264_DECODER,
	.codec_ops = rk3066_vpu_codec_ops,
	.irqs = rockchip_vpu1_irqs,
	.num_irqs = ARRAY_SIZE(rockchip_vpu1_irqs),
	.init = rk3066_vpu_hw_init,
	.clk_names = rk3066_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rk3066_vpu_clk_names)
};

const struct hantro_variant rk3288_vpu_variant = {
	.enc_offset = 0x0,
	.enc_fmts = rockchip_vpu_enc_fmts,
	.num_enc_fmts = ARRAY_SIZE(rockchip_vpu_enc_fmts),
	.dec_offset = 0x400,
	.dec_fmts = rk3288_vpu_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rk3288_vpu_dec_fmts),
	.postproc_fmts = rockchip_vpu1_postproc_fmts,
	.num_postproc_fmts = ARRAY_SIZE(rockchip_vpu1_postproc_fmts),
	.postproc_ops = &hantro_g1_postproc_ops,
	.codec = HANTRO_JPEG_ENCODER | HANTRO_MPEG2_DECODER |
		 HANTRO_VP8_DECODER | HANTRO_H264_DECODER,
	.codec_ops = rk3288_vpu_codec_ops,
	.irqs = rockchip_vpu1_irqs,
	.num_irqs = ARRAY_SIZE(rockchip_vpu1_irqs),
	.init = rockchip_vpu_hw_init,
	.clk_names = rockchip_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rockchip_vpu_clk_names)
};

/* VDPU2/VEPU2 */

const struct hantro_variant rk3328_vpu_variant = {
	.dec_offset = 0x400,
	.dec_fmts = rk3328_vpu_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rk3328_vpu_dec_fmts),
	.codec = HANTRO_MPEG2_DECODER | HANTRO_VP8_DECODER |
		 HANTRO_H264_DECODER | HANTRO_JPEG_DECODER |
		 HANTRO_MPEG4_DECODER,
	.codec_ops = rk3399_vpu_codec_ops,
	.irqs = rockchip_vdpu2_irqs,
	.num_irqs = ARRAY_SIZE(rockchip_vdpu2_irqs),
	.init = rockchip_vpu_hw_init,
	.clk_names = rockchip_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rockchip_vpu_clk_names),
};

/*
 * H.264 decoding explicitly disabled in RK3399.
 * This ensures userspace applications use the Rockchip VDEC core,
 * which has better performance.
 */
const struct hantro_variant rk3399_vpu_variant = {
	.enc_offset = 0x0,
	.enc_fmts = rockchip_vpu2_vp8_enc_fmts,
	.num_enc_fmts = ARRAY_SIZE(rockchip_vpu2_vp8_enc_fmts),
	.dec_offset = 0x400,
	.dec_fmts = rk3399_vpu_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rk3399_vpu_dec_fmts),
	/* Same YUYV output and limits as the VPU1 post-processor */
	.postproc_fmts = rockchip_vpu1_postproc_fmts,
	.num_postproc_fmts = ARRAY_SIZE(rockchip_vpu1_postproc_fmts),
	.postproc_ops = &rockchip_vpu2_postproc_ops,
	.codec = HANTRO_JPEG_ENCODER | HANTRO_H264_ENCODER |
		 HANTRO_VP8_ENCODER |
		 HANTRO_MPEG2_DECODER | HANTRO_VP8_DECODER,
	.codec_ops = rk3399_vpu_codec_ops,
	.irqs = rockchip_vpu2_irqs,
	.num_irqs = ARRAY_SIZE(rockchip_vpu2_irqs),
	.init = rockchip_vpu_hw_init,
	.clk_names = rockchip_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rockchip_vpu_clk_names)
};

/*
 * The RK3328's VEPU2 does not answer on the bus -- the access stalls the CPU --
 * while the encoder core clock, sclk_venc_core, is gated.
 */
static const char * const rk3328_vepu_clk_names[] = {
	"aclk", "hclk", "core"
};

/*
 * The RK3328's standalone VEPU2 ("H264 ENC" at 0xff340000, in PD_RKVENC): the
 * encoder half the RK3399's VPU has, as its own block.
 */
const struct hantro_variant rk3328_vepu_variant = {
	.enc_offset = 0x0,
	.enc_fmts = rockchip_vpu2_vp8_enc_fmts,
	.num_enc_fmts = ARRAY_SIZE(rockchip_vpu2_vp8_enc_fmts),
	.codec = HANTRO_JPEG_ENCODER | HANTRO_H264_ENCODER |
		 HANTRO_VP8_ENCODER,
	.codec_ops = rk3399_vpu_codec_ops,
	.irqs = rk3568_vepu_irqs,
	.num_irqs = ARRAY_SIZE(rk3568_vepu_irqs),
	.init = rockchip_vpu_hw_init,
	.clk_names = rk3328_vepu_clk_names,
	.num_clocks = ARRAY_SIZE(rk3328_vepu_clk_names)
};

const struct hantro_variant rk3568_vepu_variant = {
	.enc_offset = 0x0,
	.enc_fmts = rockchip_vpu_enc_fmts,
	.num_enc_fmts = ARRAY_SIZE(rockchip_vpu_enc_fmts),
	.codec = HANTRO_JPEG_ENCODER,
	.codec_ops = rk3568_vepu_codec_ops,
	.irqs = rk3568_vepu_irqs,
	.num_irqs = ARRAY_SIZE(rk3568_vepu_irqs),
	.init = rockchip_vpu_hw_init,
	.clk_names = rockchip_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rockchip_vpu_clk_names)
};

const struct hantro_variant rk3568_vpu_variant = {
	.dec_offset = 0x400,
	.dec_fmts = rk3568_vpu_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rk3568_vpu_dec_fmts),
	.codec = HANTRO_MPEG2_DECODER | HANTRO_VP8_DECODER |
		 HANTRO_H264_DECODER | HANTRO_JPEG_DECODER |
		 HANTRO_MPEG4_DECODER,
	.codec_ops = rk3399_vpu_codec_ops,
	.irqs = rockchip_vdpu2_irqs,
	.num_irqs = ARRAY_SIZE(rockchip_vdpu2_irqs),
	.init = rockchip_vpu_hw_init,
	.clk_names = rockchip_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rockchip_vpu_clk_names)
};

/*
 * The RK3588's node falls back to rockchip,rk3568-vpu. Its JPEG decode has not
 * been tested, so it is not offered there.
 */
const struct hantro_variant rk3588_vpu121_variant = {
	.dec_offset = 0x400,
	.dec_fmts = rockchip_vdpu2_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rockchip_vdpu2_dec_fmts),
	.codec = HANTRO_MPEG2_DECODER |
		 HANTRO_VP8_DECODER | HANTRO_H264_DECODER,
	.codec_ops = rk3399_vpu_codec_ops,
	.irqs = rockchip_vdpu2_irqs,
	.num_irqs = ARRAY_SIZE(rockchip_vdpu2_irqs),
	.init = rockchip_vpu_hw_init,
	.clk_names = rockchip_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rockchip_vpu_clk_names)
};

const struct hantro_variant px30_vpu_variant = {
	.enc_offset = 0x0,
	.enc_fmts = rockchip_vpu_enc_fmts,
	.num_enc_fmts = ARRAY_SIZE(rockchip_vpu_enc_fmts),
	.dec_offset = 0x400,
	.dec_fmts = rockchip_vdpu2_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rockchip_vdpu2_dec_fmts),
	.codec = HANTRO_JPEG_ENCODER | HANTRO_MPEG2_DECODER |
		 HANTRO_VP8_DECODER | HANTRO_H264_DECODER,
	.codec_ops = rk3399_vpu_codec_ops,
	.irqs = rockchip_vpu2_irqs,
	.num_irqs = ARRAY_SIZE(rockchip_vpu2_irqs),
	.init = rk3036_vpu_hw_init,
	.clk_names = rockchip_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rockchip_vpu_clk_names)
};

const struct hantro_variant rk3588_vpu981_variant = {
	.dec_offset = 0x0,
	.dec_fmts = rockchip_vpu981_dec_fmts,
	.num_dec_fmts = ARRAY_SIZE(rockchip_vpu981_dec_fmts),
	.postproc_fmts = rockchip_vpu981_postproc_fmts,
	.num_postproc_fmts = ARRAY_SIZE(rockchip_vpu981_postproc_fmts),
	.postproc_ops = &rockchip_vpu981_postproc_ops,
	.codec = HANTRO_AV1_DECODER,
	.codec_ops = rk3588_vpu981_codec_ops,
	.irqs = rk3588_vpu981_irqs,
	.num_irqs = ARRAY_SIZE(rk3588_vpu981_irqs),
	.clk_names = rk3588_vpu981_vpu_clk_names,
	.num_clocks = ARRAY_SIZE(rk3588_vpu981_vpu_clk_names)
};
