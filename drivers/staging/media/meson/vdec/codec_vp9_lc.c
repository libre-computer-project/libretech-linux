// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 Libre Computer Project
 *
 * Amlogic VDEC_HEVC stateless VP9 decoder (V4L2_PIX_FMT_VP9_FRAME).
 * Drives the flat 16 KiB custom AMRISC firmware lc_<soc>_vp9.bin.
 */

#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "vdec.h"
#include "vdec_helpers.h"
#include "hevc_regs.h"
#include "dos_regs.h"
#include "codec_hevc_common.h"
#include "codec_vp9_probs.h"

#define LC_VP9_CMD_IDLE			0x00
#define LC_VP9_CMD_DECODE		0x01
#define LC_VP9_CMD_DONE			0x02
#define LC_VP9_CMD_PING			0x50

/* Extra VP9 DOS MMIO registers: (0x3000 + CR) * 4 */
#define HEVC_PARSER_MEM_WR_ADDR		0xc4b4	/* CR 0x012d */
#define HEVC_PARSER_MEM_RW_DATA		0xc4b8	/* CR 0x012e */
#define VP9_CONTROL			0xc500	/* CR 0x0140 */
#define VP9_CONTROL_DEFAULT		0x00605401
#define VP9_QUANT_WR			0xc518	/* CR 0x0146 */
#define VP9_DECODING_INFO		0xc53c	/* CR 0x014f */

/* HEVC_DBLK_CFGB bits (matches codec_vp9.c) */
#define DBLK_CFGB_VP9_MODE		BIT(0)
#define DBLK_CFGB_PIPELINE_MODE		BIT(4)
#define DBLK_CFGB_UNCOMP_WRITE		BIT(9)
#define DBLK_CFGB_SM1_DW_FIFO_THRES	((0x3 << 14) | (0x3 << 12) | (0x3 << 10))
#define DBLK_CFGB_G12A_STRENGTH		(0x54 << 8)
#define DBLK_CFGB_GXL			0x40400001
#define DBLK_CFG3_SM1_LEFT_STORAGE	0x404010

#define MPRED_CTRL3_VP9_DEFAULT		0x24122412
#define MCRCC_CTL1_RESET		0x2
#define MCRCC_CTL1_DISABLE		0x0
#define MCRCC_CTL1_ENABLE_PROGRESSIVE	0xff0

#define VP9_SAO_CTRL1_ENDIAN_MASK	0xffff
#define SAO_CTRL1_BYTE_SWAP_NV12	0xff0
#define SAO_CTRL1_LINE_ALIGN_64		(2 << 14)
#define SAO_CTRL1_DISABLE_CM		BIT(0)

#define IPP_AXIIF_ENDIAN_NV12		0xf
#define IPP_AXIIF_LINE_ALIGN_64		(2 << 8)
#define IPP_AXIIF_CLEAR_MASK		0x30f
#define IPP_AXIIF_UV_SWAP		BIT(12)

#define PARSER_INT_CTL_INIT_MASK	0x7fffffff
#define PARSER_INT_CTL_DEFAULT		((3 << 29) | BIT(24) | BIT(22) | \
					 BIT(7) | BIT(4) | BIT(0))
#define SHIFT_CTRL_VP9_DEFAULT		(BIT(10) | BIT(9) | (3 << 6) | \
					 BIT(5) | BIT(2) | BIT(1) | BIT(0))
#define PARSER_IF_CTL_DEFAULT		(BIT(5) | BIT(2) | BIT(0))

#define VP9_FB_RESET3_MASK		(BIT(3) | BIT(4) | BIT(8) | BIT(10) | \
					 BIT(11) | BIT(12) | BIT(13) | BIT(14) | \
					 BIT(15) | BIT(17) | BIT(18) | BIT(19) | \
					 BIT(24) | BIT(26))

#define VP9_REQ_ADAPT_PROB		0xfd
#define VP9_PROB_SET_SIZE		0x1000
#define VP9_CUR_PROB_OFFSET		0x4000
#define VP9_ADAPT_PROB_SIZE		0xf80
#define VP9_MV_MEM_UNIT			0x240
#define VP9_STREAM_PAD			SZ_16K

/* Workspace sub-regions (3 MiB contiguous DMA buffer) */
#define LC_VP9_WS_SIZE			(3 * SZ_1M)
#define LC_VP9_IPP_OFF			0x000000	/* 256 KiB */
#define LC_VP9_SAO_UP_OFF		0x040000	/* 64 KiB */
#define LC_VP9_DBLK_PARA_OFF		0x050000	/* 512 KiB */
#define LC_VP9_DBLK_DATA_OFF		0x0d0000	/* 512 KiB */
#define LC_VP9_MPRED_ABV_OFF		0x150000	/* 256 KiB */
#define LC_VP9_PROB_OFF			0x190000	/* 20 KiB */
#define LC_VP9_COUNT_OFF		0x198000	/* 12 KiB */
#define LC_VP9_SEG_MAP_OFF		0x1a0000	/* 256 KiB (up to 8K) */

/*
 * Motion vectors: a picture reads those of the picture decoded just before it
 * and writes its own, so two slots in turn are enough.
 */
#define LC_VP9_MV_SLOTS			2

static bool vp9_lc_ping;
module_param(vp9_lc_ping, bool, 0644);
MODULE_PARM_DESC(vp9_lc_ping,
		 "Send LC_VP9_CMD_PING (0x50) instead of DECODE for M1 IMEM+MBOX1 test");

static bool vp9_lc_dbg;
module_param(vp9_lc_dbg, bool, 0644);
MODULE_PARM_DESC(vp9_lc_dbg,
		 "Log per-frame VP9 stateless decode parameters");

struct vp9_lc_buf_meta {
	u32 width;
	u32 height;
	bool valid;
};

struct codec_vp9_lc {
	void		*ws_vaddr;
	dma_addr_t	 ws_paddr;

	void		*mv_pool_vaddr;
	dma_addr_t	 mv_pool_paddr;
	u32		 mv_slot_size;

	void		*bounce_vaddr;
	dma_addr_t	 bounce_paddr;
	u32		 bounce_size;

	/* Per-session VP9 state carried across frames */
	u8		 ctx_inited;	/* bitmask of initialized frame_context_idx 0..3 */
	bool		 prev_valid;
	bool		 prev_key_frame;
	bool		 prev_intra_only;
	bool		 prev_show_frame;
	bool		 prev_seg_written;
	u32		 prev_width;
	u32		 prev_height;
	u32		 prev_mv_slot;

	/* Current in-flight frame state (for ISR probability adaptation) */
	bool		 cur_key_frame;
	bool		 cur_intra_only;
	bool		 cur_show_frame;
	bool		 cur_seg_update_map;
	u32		 cur_width;
	u32		 cur_height;
	u32		 cur_mv_slot;

	/* Track decoded dimensions per CAPTURE vb2 buffer index for ref scaling */
	struct vp9_lc_buf_meta buf_meta[VIDEO_MAX_FRAME];
};

static int codec_vp9_lc_ensure_mv_pool(struct amvdec_session *sess,
				       struct codec_vp9_lc *vp9,
				       u32 pic_w_sb, u32 pic_h_sb)
{
	struct amvdec_core *core = sess->core;
	u32 slot_sz = ALIGN(pic_w_sb * pic_h_sb * VP9_MV_MEM_UNIT, SZ_4K);
	void *new_vaddr;
	dma_addr_t new_paddr;

	if (vp9->mv_pool_vaddr && vp9->mv_slot_size >= slot_sz)
		return 0;

	/* The picture grew: the previous picture's vectors are not used, no copy */
	new_vaddr = dma_alloc_coherent(core->dev, slot_sz * LC_VP9_MV_SLOTS,
				       &new_paddr, GFP_KERNEL);
	if (!new_vaddr)
		return -ENOMEM;

	if (vp9->mv_pool_vaddr)
		dma_free_coherent(core->dev, vp9->mv_slot_size * LC_VP9_MV_SLOTS,
				  vp9->mv_pool_vaddr, vp9->mv_pool_paddr);

	vp9->mv_pool_vaddr = new_vaddr;
	vp9->mv_pool_paddr = new_paddr;
	vp9->mv_slot_size = slot_sz;
	return 0;
}

static void codec_vp9_lc_write_loop_filter(struct amvdec_core *core,
					   const struct v4l2_ctrl_vp9_frame *f)
{
	const struct v4l2_vp9_loop_filter *lf = &f->lf;
	const struct v4l2_vp9_segmentation *seg = &f->seg;
	u8 lim[64], mblim[64];
	u8 lvl[8][4][2];
	int sharpness = lf->sharpness & 7;
	int base_lvl = lf->level & 0x3f;
	int scale = 1 << (base_lvl >> 5);
	bool delta_en = !!(lf->flags & V4L2_VP9_LOOP_FILTER_FLAG_DELTA_ENABLED);
	bool seg_en = !!(seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED);
	bool seg_abs = !!(seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE);
	int i, seg_id, ref, mode;

	for (i = 0; i < 64; i++) {
		int block_inside_limit = i >> ((sharpness > 0) + (sharpness > 4));

		if (sharpness > 0 && block_inside_limit > (9 - sharpness))
			block_inside_limit = 9 - sharpness;
		if (block_inside_limit < 1)
			block_inside_limit = 1;
		lim[i] = block_inside_limit;
		mblim[i] = 2 * (i + 2) + block_inside_limit;
	}

	for (i = 0; i < 32; i++) {
		u32 thr = (((u32)(lim[i * 2 + 1] & 0x3f) << 8) | mblim[i * 2 + 1]) << 16 |
			  (((u32)(lim[i * 2] & 0x3f) << 8) | mblim[i * 2]);

		amvdec_write_dos(core, HEVC_DBLK_CFG9, thr);
	}

	for (seg_id = 0; seg_id < 8; seg_id++) {
		int lvl_seg = base_lvl;

		if (seg_en && (seg->feature_enabled[seg_id] &
			       V4L2_VP9_SEGMENT_FEATURE_ENABLED(V4L2_VP9_SEG_LVL_ALT_L))) {
			int data = seg->feature_data[seg_id][V4L2_VP9_SEG_LVL_ALT_L];

			lvl_seg = clamp_t(int, seg_abs ? data : base_lvl + data, 0, 63);
		}

		if (!delta_en) {
			memset(lvl[seg_id], lvl_seg, sizeof(lvl[seg_id]));
		} else {
			lvl[seg_id][0][0] = clamp_t(int, lvl_seg + lf->ref_deltas[0] * scale, 0, 63);
			lvl[seg_id][0][1] = lvl[seg_id][0][0];
			for (ref = 1; ref < 4; ref++) {
				for (mode = 0; mode < 2; mode++) {
					int v = lvl_seg +
						lf->ref_deltas[ref] * scale +
						lf->mode_deltas[mode] * scale;

					lvl[seg_id][ref][mode] = clamp_t(int, v, 0, 63);
				}
			}
		}
	}

	for (i = 0; i < 16; i++) {
		u32 val = ((u32)(lvl[i >> 1][3][i & 1] & 0x3f) << 24) |
			  ((u32)(lvl[i >> 1][2][i & 1] & 0x3f) << 16) |
			  ((u32)(lvl[i >> 1][1][i & 1] & 0x3f) << 8) |
			  (lvl[i >> 1][0][i & 1] & 0x3f);

		if (!base_lvl)
			val = 0;
		amvdec_write_dos(core, HEVC_DBLK_CFGA, val);
	}
}

static void codec_vp9_lc_write_quant_and_seg(struct amvdec_core *core,
					     const struct v4l2_ctrl_vp9_frame *f)
{
	const struct v4l2_vp9_quantization *q = &f->quant;
	const struct v4l2_vp9_segmentation *seg = &f->seg;
	bool seg_en = !!(seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED);
	bool seg_abs = !!(seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE);
	int y_dc = clamp_t(int, (int)q->base_q_idx + q->delta_q_y_dc, 0, 255);
	int uv_dc = clamp_t(int, (int)q->base_q_idx + q->delta_q_uv_dc, 0, 255);
	int uv_ac = clamp_t(int, (int)q->base_q_idx + q->delta_q_uv_ac, 0, 255);
	u32 seg_id;

	/* Base Y and UV quantizers (stock 0x018a..0x01ac) */
	amvdec_write_dos(core, VP9_QUANT_WR,
			 ((u32)q->base_q_idx << 8) | (u32)y_dc);
	amvdec_write_dos(core, VP9_QUANT_WR,
			 BIT(16) | ((u32)uv_ac << 8) | (u32)uv_dc);

	if (!seg_en) {
		/* Clear all 8 segment feature entries (stock 0x08dd..0x08e9) */
		for (seg_id = 0; seg_id < 8; seg_id++)
			amvdec_write_dos(core, VP9_QUANT_WR,
					 BIT(31) | (seg_id << 22));
		return;
	}

	/*
	 * Segmentation tree & pred probs in parser mem 4605..4607 (stock 0x06e6..0x0712).
	 * Always program when seg_en is set because DOS_SW_RESET3 resets the parser
	 * before every frame.
	 */
	{
		u32 w0 = ((u32)seg->tree_probs[0] << 24) |
			 ((u32)seg->tree_probs[1] << 16) |
			 ((u32)seg->tree_probs[2] << 8) |
			 (u32)seg->tree_probs[3];
		u32 w1 = ((u32)seg->tree_probs[4] << 24) |
			 ((u32)seg->tree_probs[5] << 16) |
			 ((u32)seg->tree_probs[6] << 8);
		u32 w2 = (seg->flags & V4L2_VP9_SEGMENTATION_FLAG_TEMPORAL_UPDATE) ?
			 (((u32)seg->pred_probs[0] << 24) |
			  ((u32)seg->pred_probs[1] << 16) |
			  ((u32)seg->pred_probs[2] << 8)) :
			 0xffffff00U;

		amvdec_write_dos(core, HEVC_PARSER_MEM_WR_ADDR, 4605);
		amvdec_write_dos(core, HEVC_PARSER_MEM_RW_DATA, w0);
		amvdec_write_dos(core, HEVC_PARSER_MEM_RW_DATA, w1);
		amvdec_write_dos(core, HEVC_PARSER_MEM_WR_ADDR, 4607);
		amvdec_write_dos(core, HEVC_PARSER_MEM_RW_DATA, w2);
	}

	/* Per-segment features + Q tables (stock 0x071d..0x0780) */
	for (seg_id = 0; seg_id < 8; seg_id++) {
		u8 mask = seg->feature_enabled[seg_id];
		u32 feat = BIT(31) | (seg_id << 22);
		int seg_q = q->base_q_idx;
		int sy_dc, suv_dc, suv_ac;

		if (mask & V4L2_VP9_SEGMENT_FEATURE_ENABLED(V4L2_VP9_SEG_LVL_ALT_L)) {
			int lv = seg->feature_data[seg_id][V4L2_VP9_SEG_LVL_ALT_L];
			u32 sign = lv < 0 ? 1 : 0;
			u32 mag = (u32)(lv < 0 ? -lv : lv) & 0x3f;

			feat |= BIT(11) | (sign << 10) | (mag << 4);
		}
		if (mask & V4L2_VP9_SEGMENT_FEATURE_ENABLED(V4L2_VP9_SEG_LVL_REF_FRAME)) {
			u32 rv = (u32)seg->feature_data[seg_id][V4L2_VP9_SEG_LVL_REF_FRAME] & 3;

			feat |= BIT(3) | (rv << 1);
		}
		if (mask & V4L2_VP9_SEGMENT_FEATURE_ENABLED(V4L2_VP9_SEG_LVL_SKIP))
			feat |= BIT(0);

		amvdec_write_dos(core, VP9_QUANT_WR, feat);

		if (mask & V4L2_VP9_SEGMENT_FEATURE_ENABLED(V4L2_VP9_SEG_LVL_ALT_Q)) {
			int dq = seg->feature_data[seg_id][V4L2_VP9_SEG_LVL_ALT_Q];

			seg_q = clamp_t(int, seg_abs ? dq : (int)q->base_q_idx + dq, 0, 255);
		}
		sy_dc = clamp_t(int, seg_q + q->delta_q_y_dc, 0, 255);
		suv_dc = clamp_t(int, seg_q + q->delta_q_uv_dc, 0, 255);
		suv_ac = clamp_t(int, seg_q + q->delta_q_uv_ac, 0, 255);

		amvdec_write_dos(core, VP9_QUANT_WR,
				 (seg_id << 17) | ((u32)seg_q << 8) | (u32)sy_dc);
		amvdec_write_dos(core, VP9_QUANT_WR,
				 (seg_id << 17) | BIT(16) | ((u32)suv_ac << 8) | (u32)suv_dc);
	}
}

static void codec_vp9_lc_write_decoding_info(struct amvdec_core *core,
					     const struct v4l2_ctrl_vp9_frame *f,
					     bool is_key, bool is_intra,
					     bool lossless)
{
	u32 info = 0;
	u32 last_s = !!(f->ref_frame_sign_bias & V4L2_VP9_SIGN_BIAS_LAST);
	u32 gold_s = !!(f->ref_frame_sign_bias & V4L2_VP9_SIGN_BIAS_GOLDEN);
	u32 alt_s = !!(f->ref_frame_sign_bias & V4L2_VP9_SIGN_BIAS_ALT);
	u32 seg_flags = f->seg.flags;

	if (!is_intra) {
		u32 comp_code;

		if (last_s == gold_s)
			comp_code = 39;
		else if (last_s == alt_s)
			comp_code = 54;
		else
			comp_code = 57;

		info |= (comp_code & 0x3f);
		info |= (last_s << 6) | (gold_s << 7) | (alt_s << 8);
		info |= ((u32)(f->interpolation_filter & 7) << 16);
		if (f->flags & V4L2_VP9_FRAME_FLAG_ALLOW_HIGH_PREC_MV)
			info |= BIT(19);
	}

	if (f->profile != 0)
		info |= BIT(9);
	if (is_intra)
		info |= BIT(15);
	else
		info |= BIT(20);
	info |= (lossless ? 3U : 2U) << 21;
	if (seg_flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED)
		info |= BIT(23);
	if (seg_flags & V4L2_VP9_SEGMENTATION_FLAG_UPDATE_MAP)
		info |= BIT(24);
	if (seg_flags & V4L2_VP9_SEGMENTATION_FLAG_TEMPORAL_UPDATE)
		info |= BIT(25);
	if (seg_flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE)
		info |= BIT(26);
	if (is_key)
		info |= BIT(27);

	amvdec_write_dos(core, VP9_DECODING_INFO, info);
}

/*
 * Luma plane size of a frame of @width x @height inside a CAPTURE buffer.
 *
 * vdec_try_fmt() clamps the CAPTURE format to the codec's min_width /
 * min_height, and single-plane NV12 userspace locates chroma at
 * bytesperline * height of THAT format. A frame below the minimum (VP9
 * 8x8 .. 64x32 against a 64x64 floor) must use the same clamped geometry,
 * or chroma is written ALIGN(h, 32) lines in -- 32 lines early -- and
 * userspace reads zero padding as chroma. Frames at or above the floor
 * keep their own per-frame size, which inter-frame resize relies on.
 */
static u32 codec_vp9_lc_luma_size(struct amvdec_session *sess,
				  u32 width, u32 height)
{
	width = max(width, sess->fmt_out->min_width);
	height = max(height, sess->fmt_out->min_height);
	return ALIGN(width, 64) * ALIGN(height, 32);
}

static void codec_vp9_lc_program_output(struct amvdec_session *sess,
					struct vb2_buffer *dst_vb,
					u32 width, u32 height)
{
	struct amvdec_core *core = sess->core;
	u32 y_size = codec_vp9_lc_luma_size(sess, width, height);
	u32 uv_size = y_size / 2;
	dma_addr_t y_addr, uv_addr;
	u32 val;

	amvdec_nv12_addr(dst_vb, y_size, &y_addr, &uv_addr);

	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, HEVC_SAO_Y_START_ADDR, 0xffffffff);

	amvdec_write_dos(core, HEVC_SAO_Y_START_ADDR, y_addr);
	amvdec_write_dos(core, HEVC_SAO_Y_LENGTH, y_size);
	amvdec_write_dos(core, HEVC_SAO_C_START_ADDR, uv_addr);
	amvdec_write_dos(core, HEVC_SAO_C_LENGTH, uv_size);
	amvdec_write_dos(core, HEVC_SAO_Y_WPTR, y_addr);
	amvdec_write_dos(core, HEVC_SAO_C_WPTR, uv_addr);

	if (core->platform->revision >= VDEC_REVISION_SM1)
		val = DBLK_CFGB_SM1_DW_FIFO_THRES | DBLK_CFGB_VP9_MODE |
		      DBLK_CFGB_UNCOMP_WRITE |
		      (width >= 1280 ? DBLK_CFGB_PIPELINE_MODE : 0);
	else if (core->platform->revision >= VDEC_REVISION_G12A)
		val = DBLK_CFGB_G12A_STRENGTH | DBLK_CFGB_VP9_MODE |
		      DBLK_CFGB_UNCOMP_WRITE |
		      (width >= 1280 ? DBLK_CFGB_PIPELINE_MODE : 0);
	else
		val = DBLK_CFGB_GXL;
	amvdec_write_dos(core, HEVC_DBLK_CFGB, val);

	val = amvdec_read_dos(core, HEVC_SAO_CTRL1) & ~VP9_SAO_CTRL1_ENDIAN_MASK;
	val |= SAO_CTRL1_LINE_ALIGN_64 | SAO_CTRL1_BYTE_SWAP_NV12 |
	       SAO_CTRL1_DISABLE_CM;
	if (core->platform->revision < VDEC_REVISION_G12A)
		val &= ~SAO_CTRL1_DW_DISABLE;
	amvdec_write_dos(core, HEVC_SAO_CTRL1, val);

	amvdec_write_dos(core, HEVC_SAO_CTRL5, 0);

	val = amvdec_read_dos(core, HEVCD_IPP_AXIIF_CONFIG);
	val &= ~(IPP_AXIIF_CLEAR_MASK | IPP_AXIIF_UV_SWAP);
	val |= IPP_AXIIF_ENDIAN_NV12 | IPP_AXIIF_LINE_ALIGN_64;
	if (codec_hevc_is_nv21(sess->pixfmt_cap))
		val |= IPP_AXIIF_UV_SWAP;
	amvdec_write_dos(core, HEVCD_IPP_AXIIF_CONFIG, val);
}

static void codec_vp9_lc_program_refs(struct amvdec_session *sess,
				      struct codec_vp9_lc *vp9,
				      const struct v4l2_ctrl_vp9_frame *f,
				      struct vb2_buffer *dst_vb,
				      u32 pic_w, u32 pic_h,
				      u32 pic_w_sb, u32 pic_h_sb,
				      bool is_intra)
{
	struct amvdec_core *core = sess->core;
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	const u64 ref_ts[3] = {
		f->last_frame_ts,
		f->golden_frame_ts,
		f->alt_frame_ts,
	};
	struct vb2_buffer *ref_vb[3] = { NULL, NULL, NULL };
	u32 ref_w[3] = { pic_w, pic_w, pic_w };
	u32 ref_h[3] = { pic_h, pic_h, pic_h };
	dma_addr_t mv_wr = vp9->mv_pool_paddr +
			   (dma_addr_t)vp9->cur_mv_slot * vp9->mv_slot_size;
	u32 scale = 0;
	int i;

	/* Pure 2-plane linear NV12 reference mode (no FBC / no MMU) */
	amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, BIT(31));
	amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL2, 0);

	/* Always program MPRED MV write pointer for current frame */
	amvdec_write_dos(core, HEVC_MPRED_CTRL3, MPRED_CTRL3_VP9_DEFAULT);
	amvdec_write_dos(core, HEVC_MPRED_ABV_START_ADDR,
			 vp9->ws_paddr + LC_VP9_MPRED_ABV_OFF);
	amvdec_write_dos(core, HEVC_MPRED_MV_WR_START_ADDR, mv_wr);
	amvdec_write_dos(core, HEVC_MPRED_MV_WPTR, mv_wr);

	if (is_intra) {
		amvdec_clear_dos_bits(core, HEVC_MPRED_CTRL4, BIT(6));
		amvdec_write_dos(core, HEVCD_MCRCC_CTL1, MCRCC_CTL1_RESET);
		amvdec_write_dos(core, HEVCD_MCRCC_CTL1, MCRCC_CTL1_DISABLE);
		return;
	}

	/* Resolve LAST, GOLDEN, ALTREF vb2 buffers & write ANC2AXI table */
	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR,
			 ANC2AXI_CONF_AUTO_INC);
	for (i = 0; i < 3; i++) {
		struct vb2_buffer *rvb = vb2_find_buffer(cap_vq, ref_ts[i]);
		dma_addr_t y_addr, uv_addr;
		u32 rw = pic_w, rh = pic_h, y_sz;

		if (!rvb)
			rvb = dst_vb;
		ref_vb[i] = rvb;
		if (rvb->index < VIDEO_MAX_FRAME && vp9->buf_meta[rvb->index].valid) {
			rw = vp9->buf_meta[rvb->index].width;
			rh = vp9->buf_meta[rvb->index].height;
		}
		ref_w[i] = rw;
		ref_h[i] = rh;

		y_sz = codec_vp9_lc_luma_size(sess, rw, rh);
		amvdec_nv12_addr(rvb, y_sz, &y_addr, &uv_addr);

		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA, y_addr >> 5);
		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA, uv_addr >> 5);
	}
	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 1);

	/* ANC_CANVAS index 0..2 and 16..18: slot i -> (id_uv<<16)|(id_uv<<8)|id_y */
	amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, 1);
	for (i = 0; i < 3; i++) {
		u32 y = i * 2, uv = y + 1;

		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR,
				 (uv << 16) | (uv << 8) | y);
	}
	amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, (16 << 8) | 1);
	for (i = 0; i < 3; i++) {
		u32 y = i * 2, uv = y + 1;

		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR,
				 (uv << 16) | (uv << 8) | y);
	}

	/* VP9D_MPP_REFINFO table */
	amvdec_write_dos(core, VP9D_MPP_REFINFO_TBL_ACCCONFIG, BIT(2));
	for (i = 0; i < 3; i++) {
		if (ref_w[i] != pic_w || ref_h[i] != pic_h)
			scale |= BIT(i);
		amvdec_write_dos(core, VP9D_MPP_REFINFO_DATA, ref_w[i]);
		amvdec_write_dos(core, VP9D_MPP_REFINFO_DATA, ref_h[i]);
		amvdec_write_dos(core, VP9D_MPP_REFINFO_DATA,
				 (ref_w[i] << 14) / pic_w);
		amvdec_write_dos(core, VP9D_MPP_REFINFO_DATA,
				 (ref_h[i] << 14) / pic_h);
		amvdec_write_dos(core, VP9D_MPP_REFINFO_DATA, 0);
	}
	amvdec_write_dos(core, VP9D_MPP_REF_SCALE_ENBL, scale);

	/* Collocated previous-frame MV read */
	{
		bool use_prev_mv = vp9->prev_valid &&
				   vp9->prev_width == pic_w &&
				   vp9->prev_height == pic_h &&
				   !vp9->prev_key_frame &&
				   !vp9->prev_intra_only &&
				   vp9->prev_show_frame &&
				   !(f->flags & V4L2_VP9_FRAME_FLAG_ERROR_RESILIENT);

		amvdec_clear_dos_bits(core, HEVC_MPRED_CTRL4, BIT(6));
		if (use_prev_mv) {
			dma_addr_t mv_rd = vp9->mv_pool_paddr +
					   (dma_addr_t)vp9->prev_mv_slot * vp9->mv_slot_size;
			u32 lcu_total = pic_w_sb * pic_h_sb;

			amvdec_write_dos_bits(core, HEVC_MPRED_CTRL4, BIT(6));
			amvdec_write_dos(core, HEVC_MPRED_MV_RD_START_ADDR, mv_rd);
			amvdec_write_dos(core, HEVC_MPRED_MV_RPTR, mv_rd);
			amvdec_write_dos(core, HEVC_MPRED_MV_RD_END_ADDR,
					 mv_rd + lcu_total * VP9_MV_MEM_UNIT);
		}
	}

	/* MCRCC cache for LAST + GOLDEN (or ALTREF if GOLDEN == LAST) */
	amvdec_write_dos(core, HEVCD_MCRCC_CTL1, MCRCC_CTL1_RESET);
	{
		u32 c_last = 0x0100;
		u32 c_second = (ref_vb[1] != ref_vb[0]) ? 0x0302 :
			       (ref_vb[2] != ref_vb[0]) ? 0x0504 : 0x0100;

		amvdec_write_dos(core, HEVCD_MCRCC_CTL2, c_last | (c_last << 16));
		amvdec_write_dos(core, HEVCD_MCRCC_CTL3, c_second | (c_second << 16));
	}
	amvdec_write_dos(core, HEVCD_MCRCC_CTL1, MCRCC_CTL1_ENABLE_PROGRESSIVE);
}

static int codec_vp9_lc_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_vp9_lc *vp9;

	vp9 = kzalloc(sizeof(*vp9), GFP_KERNEL);
	if (!vp9)
		return -ENOMEM;

	vp9->ws_vaddr = dma_alloc_coherent(core->dev, LC_VP9_WS_SIZE,
					   &vp9->ws_paddr, GFP_KERNEL);
	if (!vp9->ws_vaddr) {
		kfree(vp9);
		return -ENOMEM;
	}

	sess->priv = vp9;
	sess->frame_based = true;

	/* Park firmware idle until first frame_queue() resets + kicks it */
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_0, LC_VP9_CMD_IDLE);
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_CLR_REG, 1);
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 1);
	return 0;
}

static int codec_vp9_lc_stop(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_vp9_lc *vp9 = sess->priv;

	/* the source buffer the ISR did not get to complete */
	amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);

	if (!vp9)
		return 0;

	if (vp9->bounce_vaddr) {
		dma_free_coherent(core->dev, vp9->bounce_size,
				  vp9->bounce_vaddr, vp9->bounce_paddr);
		vp9->bounce_vaddr = NULL;
	}
	if (vp9->mv_pool_vaddr) {
		dma_free_coherent(core->dev,
				  vp9->mv_slot_size * LC_VP9_MV_SLOTS,
				  vp9->mv_pool_vaddr, vp9->mv_pool_paddr);
		vp9->mv_pool_vaddr = NULL;
	}
	if (vp9->ws_vaddr) {
		dma_free_coherent(core->dev, LC_VP9_WS_SIZE,
				  vp9->ws_vaddr, vp9->ws_paddr);
		vp9->ws_vaddr = NULL;
	}

	kfree(vp9);
	sess->priv = NULL;
	return 0;
}

static int codec_vp9_lc_frame_queue(struct amvdec_session *sess,
				    struct vb2_v4l2_buffer *src_vbuf)
{
	struct amvdec_core *core = sess->core;
	struct codec_vp9_lc *vp9 = sess->priv;
	struct vb2_buffer *src_vb = &src_vbuf->vb2_buf;
	struct vb2_v4l2_buffer *dst_vbuf = v4l2_m2m_next_dst_buf(sess->m2m_ctx);
	struct vb2_buffer *dst_vb = dst_vbuf ? &dst_vbuf->vb2_buf : NULL;
	struct v4l2_ctrl *ctrl_frame;
	const struct v4l2_ctrl_vp9_frame *f;
	dma_addr_t base, wk;
	u32 blen, payload, off, skip_bytes, wr;
	u32 pic_w, pic_h, pic_w_sb, pic_h_sb;
	bool is_key, is_intra, is_er, lossless, prob_init, seg_prev_valid;
	u32 flags_word, val, ctx, i;
	int ret;

	if (!vp9 || !dst_vb)
		return -EINVAL;

	/* Hold src_vbuf until ISR completes it + its Request */
	v4l2_m2m_src_buf_remove_by_buf(sess->m2m_ctx, src_vbuf);
	if (WARN_ON_ONCE(READ_ONCE(sess->held_src)))
		amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
	WRITE_ONCE(sess->held_src, src_vbuf);
	sess->src_req_held = true;

	if (vp9_lc_ping) {
		amvdec_write_dos(core, HEVC_ASSIST_MBOX1_CLR_REG, 1);
		amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 1);
		amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_0, LC_VP9_CMD_PING);
		amvdec_write_dos(core, HEVC_MPSR, 1);
		return 0;
	}

	ctrl_frame = v4l2_ctrl_find(&sess->ctrl_handler,
				    V4L2_CID_STATELESS_VP9_FRAME);
	if (!ctrl_frame) {
		dev_err(core->dev, "vp9 lc: missing V4L2_CID_STATELESS_VP9_FRAME\n");
		amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
		return -EINVAL;
	}
	f = ctrl_frame->p_cur.p;

	pic_w = f->frame_width_minus_1 + 1;
	pic_h = f->frame_height_minus_1 + 1;
	pic_w_sb = DIV_ROUND_UP(pic_w, 64);
	pic_h_sb = DIV_ROUND_UP(pic_h, 64);

	ret = codec_vp9_lc_ensure_mv_pool(sess, vp9, pic_w_sb, pic_h_sb);
	if (ret) {
		amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
		return ret;
	}

	is_key = !!(f->flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME);
	is_intra = is_key || !!(f->flags & V4L2_VP9_FRAME_FLAG_INTRA_ONLY);
	is_er = !!(f->flags & V4L2_VP9_FRAME_FLAG_ERROR_RESILIENT);
	lossless = (f->quant.base_q_idx == 0 &&
		    f->quant.delta_q_y_dc == 0 &&
		    f->quant.delta_q_uv_dc == 0 &&
		    f->quant.delta_q_uv_ac == 0);

	/*
	 * As v4l2_vp9_reset_frame_ctx(): only these frames reset contexts, and
	 * they then use context 0. An inter frame may carry the reset field too,
	 * without a meaning.
	 */
	ctx = f->frame_context_idx & 3;
	if (is_intra || is_er) {
		if (is_key || is_er ||
		    f->reset_frame_context == V4L2_VP9_RESET_FRAME_CTX_ALL)
			vp9->ctx_inited = 0;
		else if (f->reset_frame_context == V4L2_VP9_RESET_FRAME_CTX_SPEC)
			vp9->ctx_inited &= ~BIT(ctx);
		ctx = 0;
	}
	prob_init = !(vp9->ctx_inited & BIT(ctx));
	vp9->ctx_inited |= BIT(ctx);

	if (is_key || is_intra || is_er ||
	    !vp9->prev_valid || vp9->prev_width != pic_w ||
	    vp9->prev_height != pic_h)
		vp9->prev_seg_written = false;
	seg_prev_valid = vp9->prev_seg_written;

	vp9->cur_key_frame = is_key;
	vp9->cur_intra_only = is_intra;
	vp9->cur_show_frame = !!(f->flags & V4L2_VP9_FRAME_FLAG_SHOW_FRAME);
	vp9->cur_seg_update_map =
		!!(f->seg.flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED) &&
		!!(f->seg.flags & V4L2_VP9_SEGMENTATION_FLAG_UPDATE_MAP);
	vp9->cur_width = pic_w;
	vp9->cur_height = pic_h;
	vp9->cur_mv_slot = !vp9->prev_mv_slot;
	if (dst_vb->index < VIDEO_MAX_FRAME) {
		vp9->buf_meta[dst_vb->index].width = pic_w;
		vp9->buf_meta[dst_vb->index].height = pic_h;
		vp9->buf_meta[dst_vb->index].valid = true;
	}

	/* Prepare stream buffer: need VP9_STREAM_PAD zero bytes past payload */
	payload = vb2_get_plane_payload(src_vb, 0);
	blen = vb2_plane_size(src_vb, 0);
	base = vb2_dma_contig_plane_dma_addr(src_vb, 0);
	off = round_down(f->uncompressed_header_size, 8);
	skip_bytes = f->uncompressed_header_size & 7;

	if (payload + VP9_STREAM_PAD <= blen && vb2_plane_vaddr(src_vb, 0)) {
		u8 *d = vb2_plane_vaddr(src_vb, 0);

		memset(d + payload, 0, VP9_STREAM_PAD);
		wr = payload + VP9_STREAM_PAD;
		if (src_vb->memory == V4L2_MEMORY_DMABUF)
			dma_sync_single_for_device(core->dev, base, wr,
						   DMA_TO_DEVICE);
	} else {
		u32 need = ALIGN(payload + VP9_STREAM_PAD, SZ_4K);
		const u8 *d = vb2_plane_vaddr(src_vb, 0);

		if (need > vp9->bounce_size) {
			if (vp9->bounce_vaddr)
				dma_free_coherent(core->dev, vp9->bounce_size,
						  vp9->bounce_vaddr,
						  vp9->bounce_paddr);
			vp9->bounce_vaddr = dma_alloc_coherent(core->dev, need,
							       &vp9->bounce_paddr,
							       GFP_KERNEL);
			if (!vp9->bounce_vaddr) {
				vp9->bounce_size = 0;
				amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
				return -ENOMEM;
			}
			vp9->bounce_size = need;
		}
		memcpy(vp9->bounce_vaddr, d, payload);
		memset(vp9->bounce_vaddr + payload, 0, vp9->bounce_size - payload);
		base = vp9->bounce_paddr;
		blen = vp9->bounce_size;
		wr = payload + VP9_STREAM_PAD;
	}

	/* Reset HEVC sub-blocks (matches codec_vp9_fb_run, keeps IMEM intact) */
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 0);
	amvdec_write_dos(core, HEVC_MPSR, 0);
	amvdec_write_dos(core, HEVC_CPSR, 0);
	amvdec_write_dos(core, HEVC_STREAM_CONTROL, 0);
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos_bits(core, HEVC_SAO_MMU_RESET_CTRL,
				      HEVC_SAO_MMU_RESET_HOLD);
	amvdec_write_dos(core, DOS_SW_RESET3, VP9_FB_RESET3_MASK);
	amvdec_write_dos(core, DOS_SW_RESET3, 0);
	if (readl_poll_timeout(core->dos_base + HEVC_WRRSP_LMEM, val,
			       !(val & HEVC_WRRSP_LMEM_PENDING_MASK),
			       1, 100000))
		dev_warn(core->dev, "vp9 lc: LMEM writes pending 0x%x\n", val);
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_clear_dos_bits(core, HEVC_SAO_MMU_RESET_CTRL,
				      HEVC_SAO_MMU_RESET_HOLD);

	/* Program workspace addresses */
	wk = vp9->ws_paddr;
	amvdec_write_dos(core, HEVCD_IPP_LINEBUFF_BASE, wk + LC_VP9_IPP_OFF);
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, HEVC_DBLK_CFGE, wk + LC_VP9_DBLK_PARA_OFF);
	amvdec_write_dos(core, HEVC_DBLK_CFG4, wk + LC_VP9_DBLK_PARA_OFF);
	amvdec_write_dos(core, HEVC_DBLK_CFG5, wk + LC_VP9_DBLK_DATA_OFF);
	if (core->platform->revision >= VDEC_REVISION_SM1)
		amvdec_write_dos(core, HEVC_DBLK_CFG3, DBLK_CFG3_SM1_LEFT_STORAGE);
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_9, wk + LC_VP9_PROB_OFF);
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_A, wk + LC_VP9_COUNT_OFF);
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_B, wk + LC_VP9_SEG_MAP_OFF);

	/* Parser / shifter / CABAC / IPP init (matches codec_vp9_init_regs) */
	val = amvdec_read_dos(core, HEVC_PARSER_INT_CONTROL) &
	      PARSER_INT_CTL_INIT_MASK;
	val |= PARSER_INT_CTL_DEFAULT;
	amvdec_write_dos(core, HEVC_PARSER_INT_CONTROL, val);
	amvdec_write_dos_bits(core, HEVC_SHIFT_STATUS, BIT(0));
	amvdec_write_dos(core, HEVC_SHIFT_CONTROL, SHIFT_CTRL_VP9_DEFAULT);
	amvdec_write_dos(core, HEVC_CABAC_CONTROL,
			 BIT(0) | (is_intra ? BIT(1) : 0));
	amvdec_write_dos(core, HEVC_PARSER_CORE_CONTROL, BIT(0));
	amvdec_write_dos(core, HEVC_SHIFT_STARTCODE, 0x00000001);

	amvdec_write_dos(core, HEVC_PARSER_CMD_WRITE, BIT(16));
	for (i = 0; i < VDEC_HEVC_PARSER_CMD_LEN; i++)
		amvdec_write_dos(core, HEVC_PARSER_CMD_WRITE,
				 vdec_hevc_parser_cmd[i]);
	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_0, PARSER_CMD_SKIP_CFG_0);
	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_1, PARSER_CMD_SKIP_CFG_1);
	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_2, PARSER_CMD_SKIP_CFG_2);
	amvdec_write_dos(core, HEVC_PARSER_IF_CONTROL, PARSER_IF_CTL_DEFAULT);
	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, BIT(0));
	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, BIT(1));
	amvdec_write_dos(core, HEVC_PSCALE_CTRL, 0);

	/*
	 * Enable VP9 parser mode before programming VP9_QUANT_WR: DOS_SW_RESET3
	 * clears VP9_CONTROL, and the BIT(31) per-segment feature latches
	 * (SEG_LVL_SKIP / REF_FRAME / ALT_L) are gated off while VP9_CONTROL=0.
	 */
	amvdec_write_dos(core, VP9_CONTROL, VP9_CONTROL_DEFAULT);

	/* Uncompressed header HW registers */
	amvdec_write_dos(core, HEVC_PARSER_PICTURE_SIZE, (pic_h << 16) | pic_w);
	codec_vp9_lc_write_quant_and_seg(core, f);
	codec_vp9_lc_write_decoding_info(core, f, is_key, is_intra, lossless);
	codec_vp9_lc_program_refs(sess, vp9, f, dst_vb, pic_w, pic_h,
				  pic_w_sb, pic_h_sb, is_intra);
	codec_vp9_lc_program_output(sess, dst_vb, pic_w, pic_h);
	codec_vp9_lc_write_loop_filter(core, f);

	/* Direct DMA stream pointers */
	amvdec_write_dos(core, HEVC_STREAM_START_ADDR, base);
	amvdec_write_dos(core, HEVC_STREAM_END_ADDR, base + blen);
	amvdec_write_dos(core, HEVC_STREAM_RD_PTR, base + off);
	amvdec_write_dos(core, HEVC_STREAM_WR_PTR, round_down(base + wr, 8));
	amvdec_write_dos_bits(core, HEVC_STREAM_CONTROL, 7 << 4);
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos_bits(core, HEVC_STREAM_FIFO_CTL, BIT(29));
	amvdec_write_dos_bits(core, HEVC_STREAM_CONTROL, BIT(0));
	amvdec_write_dos(core, HEVC_SHIFT_BYTE_COUNT, 0);

	/* Pack compact per-frame params for lc_vp9.S */
	flags_word = (is_key ? BIT(0) : 0) |
		     (is_intra ? BIT(1) : 0) |
		     (prob_init ? BIT(2) : 0) |
		     ((f->flags & V4L2_VP9_FRAME_FLAG_REFRESH_FRAME_CTX) ? BIT(3) : 0) |
		     ((f->flags & V4L2_VP9_FRAME_FLAG_PARALLEL_DEC_MODE) ? BIT(4) : 0) |
		     (lossless ? BIT(5) : 0) |
		     ((f->seg.flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED) ? BIT(6) : 0) |
		     ((f->seg.flags & V4L2_VP9_SEGMENTATION_FLAG_UPDATE_MAP) ? BIT(7) : 0) |
		     ((f->seg.flags & V4L2_VP9_SEGMENTATION_FLAG_TEMPORAL_UPDATE) ? BIT(8) : 0) |
		     (seg_prev_valid ? BIT(9) : 0) |
		     ((f->flags & V4L2_VP9_FRAME_FLAG_ALLOW_HIGH_PREC_MV) ? BIT(10) : 0) |
		     (f->interpolation_filter == V4L2_VP9_INTERP_FILTER_SWITCHABLE ? BIT(11) : 0) |
		     (f->profile != 0 ? BIT(12) : 0) |
		     (f->bit_depth == 10 ? BIT(13) : 0) |
		     (ctx << 14) |
		     ((skip_bytes & 7) << 16) |
		     ((f->ref_frame_sign_bias & V4L2_VP9_SIGN_BIAS_ALT) ? BIT(19) : 0) |
		     ((f->ref_frame_sign_bias & V4L2_VP9_SIGN_BIAS_GOLDEN) ? BIT(20) : 0) |
		     ((f->ref_frame_sign_bias & V4L2_VP9_SIGN_BIAS_LAST) ? BIT(21) : 0);

	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_1, (pic_h << 16) | (pic_w & 0xffff));
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_2,
			 ((u32)(f->tile_rows_log2 & 0xff) << 24) |
			 ((u32)(f->tile_cols_log2 & 0xff) << 16) |
			 (f->compressed_header_size & 0xffff));
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_3, 0);
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_4, flags_word);
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_5,
			 (pic_h_sb << 16) | (pic_w_sb & 0xffff));
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_0, LC_VP9_CMD_DECODE);

	if (vp9_lc_dbg) {
		dev_info(core->dev,
			 "vp9 lc: %ux%u (%ux%u sb) key=%d intra=%d ctx=%u pinit=%d ref=%d tiles=%u/%u uncomp=%u comp=%u skip=%u pay=%u\n",
			 pic_w, pic_h, pic_w_sb, pic_h_sb, is_key, is_intra,
			 ctx, prob_init,
			 !!(f->flags & V4L2_VP9_FRAME_FLAG_REFRESH_FRAME_CTX),
			 f->tile_cols_log2, f->tile_rows_log2,
			 f->uncompressed_header_size, f->compressed_header_size,
			 skip_bytes, payload);
		if (f->seg.flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED)
			dev_info(core->dev,
				 "vp9 lc seg: flags=%#x prev=%d q=%u lf=%u fe=[%#x,%#x,%#x,%#x] tree=[%u,%u,%u,%u,%u,%u,%u] pred=[%u,%u,%u] info=%#x\n",
				 f->seg.flags, seg_prev_valid,
				 f->quant.base_q_idx, f->lf.level,
				 f->seg.feature_enabled[0], f->seg.feature_enabled[1],
				 f->seg.feature_enabled[2], f->seg.feature_enabled[3],
				 f->seg.tree_probs[0], f->seg.tree_probs[1],
				 f->seg.tree_probs[2], f->seg.tree_probs[3],
				 f->seg.tree_probs[4], f->seg.tree_probs[5],
				 f->seg.tree_probs[6],
				 f->seg.pred_probs[0], f->seg.pred_probs[1],
				 f->seg.pred_probs[2],
				 amvdec_read_dos(core, VP9_DECODING_INFO));
	}

	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_CLR_REG, 1);
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 1);
	dma_wmb();	/* the stream and the probabilities before the start */
	amvdec_write_dos(core, HEVC_MPSR, 1);
	return 0;
}

static irqreturn_t codec_vp9_lc_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_CLR_REG, 1);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t codec_vp9_lc_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_vp9_lc *vp9 = sess->priv;
	u32 status, prob_status, stage, sbs, sbs_all;
	bool damaged;
	struct vb2_v4l2_buffer *dst_vbuf, *src;

	if (!vp9)
		return IRQ_HANDLED;

	status = amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_0);
	prob_status = amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_3);
	stage = amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_6);
	sbs = amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_7);

	dev_dbg(core->dev,
		"vp9 lc: done status=%#x prob=%#x stage=%#x sbs=%u\n",
		status, prob_status, stage, sbs);

	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_0, LC_VP9_CMD_IDLE);
	dma_rmb();	/* the status before the counts it announces */

	sbs_all = DIV_ROUND_UP(vp9->cur_width, 64) *
		  DIV_ROUND_UP(vp9->cur_height, 64);
	damaged = !vp9_lc_ping && (status != LC_VP9_CMD_DONE || sbs < sbs_all);
	if (damaged)
		dev_warn_ratelimited(core->dev,
				     "vp9 lc: %u of %u blocks decoded, status %#x\n",
				     sbs, sbs_all, status);

	/* Backward probability adaptation (matches codec_vp9.c:3977-4000) */
	if ((prob_status & 0xff) == VP9_REQ_ADAPT_PROB) {
		u32 ctx_idx = (prob_status >> 8) & 3;
		u8 *prev_prob_b = (u8 *)vp9->ws_vaddr + LC_VP9_PROB_OFF +
				  ctx_idx * VP9_PROB_SET_SIZE;
		u8 *cur_prob_b = (u8 *)vp9->ws_vaddr + LC_VP9_PROB_OFF +
				 VP9_CUR_PROB_OFFSET;
		u8 *count_b = (u8 *)vp9->ws_vaddr + LC_VP9_COUNT_OFF;
		int prev_kf = vp9->prev_valid ? vp9->prev_key_frame : 1;

		meson_vp9_adapt_coef_probs(prev_kf,
					   vp9->cur_intra_only ? 1 : 0,
					   ctx_idx,
					   (unsigned int *)prev_prob_b,
					   (unsigned int *)cur_prob_b,
					   (unsigned int *)count_b);
		memcpy(prev_prob_b, cur_prob_b, VP9_ADAPT_PROB_SIZE);
		amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_3, 0);
	}

	/* Advance prev_frame tracking */
	vp9->prev_valid = true;
	vp9->prev_key_frame = vp9->cur_key_frame;
	vp9->prev_intra_only = vp9->cur_intra_only;
	vp9->prev_show_frame = vp9->cur_show_frame;
	if (vp9->cur_seg_update_map)
		vp9->prev_seg_written = true;
	vp9->prev_width = vp9->cur_width;
	vp9->prev_height = vp9->cur_height;
	vp9->prev_mv_slot = vp9->cur_mv_slot;

	/* Complete CAPTURE buffer, then OUTPUT buffer + Request */
	src = xchg(&sess->held_src, NULL);
	dst_vbuf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx);
	if (dst_vbuf) {
		u32 ysz = codec_vp9_lc_luma_size(sess, vp9->cur_width,
						 vp9->cur_height);

		if (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M) {
			vb2_set_plane_payload(&dst_vbuf->vb2_buf, 0,
					      min_t(unsigned long, ysz,
						    vb2_plane_size(&dst_vbuf->vb2_buf, 0)));
			vb2_set_plane_payload(&dst_vbuf->vb2_buf, 1,
					      min_t(unsigned long, ysz / 2,
						    vb2_plane_size(&dst_vbuf->vb2_buf, 1)));
		} else {
			vb2_set_plane_payload(&dst_vbuf->vb2_buf, 0,
					      min_t(unsigned long, ysz + ysz / 2,
						    vb2_plane_size(&dst_vbuf->vb2_buf, 0)));
		}
		if (src)
			v4l2_m2m_buf_copy_metadata(src, dst_vbuf, true);
		dst_vbuf->sequence = sess->sequence_cap++;
		dst_vbuf->field = V4L2_FIELD_NONE;
		if (damaged)
			amvdec_lose_picture(sess, dst_vbuf);
		v4l2_m2m_buf_done(dst_vbuf,
				  amvdec_picture_state(sess, dst_vbuf));
		sess->dst_delivered++;
	}

	amvdec_complete_src_req(sess, src, VB2_BUF_STATE_DONE);
	v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);
	return IRQ_HANDLED;
}

static struct amvdec_codec_ops codec_vp9_lc_ops = {
	.start = codec_vp9_lc_start,
	.stop = codec_vp9_lc_stop,
	.frame_queue = codec_vp9_lc_frame_queue,
	.isr = codec_vp9_lc_isr,
	.threaded_isr = codec_vp9_lc_threaded_isr,
};

static int __init codec_vp9_lc_init(void)
{
	return amvdec_register_codec(V4L2_PIX_FMT_VP9_FRAME, &codec_vp9_lc_ops);
}

static void __exit codec_vp9_lc_exit(void)
{
	amvdec_unregister_codec(V4L2_PIX_FMT_VP9_FRAME, &codec_vp9_lc_ops);
}

module_init(codec_vp9_lc_init);
module_exit(codec_vp9_lc_exit);

MODULE_DESCRIPTION("Amlogic VDEC_HEVC stateless VP9 codec driver (LC firmware)");
MODULE_AUTHOR("Libre Computer Project");
MODULE_LICENSE("GPL");
