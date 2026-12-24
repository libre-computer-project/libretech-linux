/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The engine data MediaTek's tile scheduler (mdp_tile_core.c,
 * mdp_tile_comp.c, mdp_tile_scaler.c, from the AIoT BSP mtk-v6.6) reads,
 * in the BSP's layout, and the enum mdp_color decoders it uses. Only the
 * MT8186 kernel-direct config (mtk-mdp3-kd8186.c) drives the scheduler.
 * The header stands alone (no V4L2 includes), so the same sources also
 * build on the host, where the config is checked against saved SCP ones.
 */
#ifndef __MTK_MDP3_ALG_H__
#define __MTK_MDP3_ALG_H__

#ifdef __KERNEL__
#include <linux/compiler.h>	/* unlikely */
#include <linux/minmax.h>	/* min in mdp_tile_comp.c */
#include <linux/string.h>	/* memset in mdp_tile_core.c */
#endif
#include "mdp_tile_scaler.h"
#include "mtk-mdp3-type.h"

/* enum mdp_color fields (mtk-mdp3-regs.h layout) */
#ifndef MDP_COLOR_IS_BLOCK_MODE
#define MDP_COLOR_IS_COMPRESS(c)	((0x20000000 & (c)) >> 29)
#define MDP_COLOR_IS_10BIT_PACKED(c)	((0x08000000 & (c)) >> 27)
#define MDP_COLOR_IS_INTERLACED(c)	((0x01000000 & (c)) >> 24)
#define MDP_COLOR_IS_BLOCK_MODE(c)	((0x00800000 & (c)) >> 23)
#define MDP_COLOR_GET_H_SUBSAMPLE(c)	((0x00180000 & (c)) >> 19)
#define MDP_COLOR_GET_V_SUBSAMPLE(c)	((0x00040000 & (c)) >> 18)
#define MDP_COLOR_GET_GROUP(c)		((0x000000c0 & (c)) >>  6)
#define MDP_COLOR_GET_UNIQUE_ID(c)	((0x0000001f & (c)) >>  0)
#define MDP_COLOR_IS_RGB(c)		(MDP_COLOR_GET_GROUP(c) == 0)
#define MDP_COLOR_IS_YUV(c)		(MDP_COLOR_GET_GROUP(c) == 1)
#endif
#ifndef MDP_COLOR_IS_AFBC
#define MDP_COLOR_IS_AFBC(c)		(((0x60000000 & (c)) >> 29) == 1)
#define MDP_COLOR_IS_HYFBC(c)		(((0x60000000 & (c)) >> 29) == 2)
#endif
#ifndef MDP_COLOR_IS_YUV420
#define MDP_COLOR_IS_YUV422(c)		(MDP_COLOR_GET_H_SUBSAMPLE(c) && \
					 !MDP_COLOR_GET_V_SUBSAMPLE(c))
#define MDP_COLOR_IS_YUV420(c)		(MDP_COLOR_GET_H_SUBSAMPLE(c) && \
					 MDP_COLOR_GET_V_SUBSAMPLE(c))
#endif
#ifndef MDP_COLOR_IS_ALPHA
#define MDP_COLOR_IS_ALPHA(c)		(MDP_COLOR_GET_UNIQUE_ID(c) == 2 || \
					 MDP_COLOR_GET_UNIQUE_ID(c) == 3)
#define MDP_COLOR_IS_ARGB(c)		(MDP_COLOR_IS_ALPHA(c))
#define MDP_COLOR_IS_AFBC_ARGB(c)	(MDP_COLOR_IS_AFBC(c) && MDP_COLOR_IS_ARGB(c))
#define MDP_COLOR_IS_AFBC_YUV(c)	(MDP_COLOR_IS_AFBC(c) && MDP_COLOR_IS_YUV(c))
#endif

/* tile_data_wrot.rotate: quarter turns */
enum { ROT_0 = 0, ROT_90 = 1, ROT_180 = 2, ROT_270 = 3 };

#define MDP_ALG_MAX_PATH_NODES	27
#define MDP_ALG_MAX_TILE_NUM	32

struct img_rect {
	u32 left;
	u32 top;
	u32 width;
	u32 height;
} __packed;

struct mdp_alg_path_node {
	u8 id;
	struct mdp_alg_path_node *prev[2];
};

struct mdp_alg_path_tp {
	struct mdp_alg_path_node nodes[MDP_ALG_MAX_PATH_NODES];
	u8 tile_engines[MDP_ALG_MAX_PATH_NODES];
	u8 tile_engine_cnt;
};

struct tile_data_rdma {
	u32 src_fmt;		/* enum mdp_color */
	u32 blk_shift_w;
	u32 blk_shift_h;
	struct img_rect crop;
	u32 max_width;
	u8 align_x;
	u16 read_rotate;
};

struct tile_data_split {
	u32 src_fmt;
	u32 crop_offset_x;
	u32 crop_offset_y;
	u32 crop_width;
	u32 crop_height;
};

struct tile_data_rsz {
	bool use_121filter;
	u32 coeff_step_x;
	u32 coeff_step_y;
	u32 precision_x;
	u32 precision_y;
	struct img_crop crop;
	bool hor_scale;
	enum scaler_algo hor_algo;
	bool ver_scale;
	enum scaler_algo ver_algo;
	s32 c42_out_frame_w;
	s32 c24_in_frame_w;
	s32 prz_out_tile_w;
	s32 prz_back_xs;
	s32 prz_back_xe;
	bool ver_first;
	bool ver_cubic_trunc;
	u32 max_width;
	bool crop_aal_tile_loss;
};

struct tile_data_tdshp {
	bool relay_mode;
	u32 max_width;
};

struct tile_data_wrot {
	u32 dest_fmt;		/* enum mdp_color */
	u32 rotate;
	bool flip;
	bool alpha;
	bool racing;
	u8 racing_h;
	bool enable_x_crop;
	bool enable_y_crop;
	bool yuv_pending;
	struct img_rect crop;
	u32 max_width;
	u8 align_x;
	u8 align_y;
	bool first_x_pad;
	bool first_y_pad;
};

union mdl_alg_tile_data {
	struct tile_data_rdma rdma;
	struct tile_data_split split;
	struct tile_data_rsz rsz;
	struct tile_data_tdshp tdshp;
	struct tile_data_wrot wrot;
};

#endif
