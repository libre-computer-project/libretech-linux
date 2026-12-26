// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU codec driver
 *
 * Copyright (C) 2026 Libre Computer
 *
 * VP8 encoder for the VEPU2 (RK3399, RK3328): key frames and inter frames.
 *
 * A key frame opens every V4L2_CID_MPEG_VIDEO_GOP_SIZE frames (0: every
 * frame); the frames between are inter frames, predicted from the last
 * frame only, which each of them replaces. The quantizer index is set per
 * frame by a rate controller holding V4L2_CID_MPEG_VIDEO_BITRATE (at an
 * assumed 30 frames a second) within VPX_MIN_QP..VPX_MAX_QP, or, with
 * BITRATE_MODE CQ, fixed at VPX_I_FRAME_QP / VPX_P_FRAME_QP. Golden and altref
 * stay the key frame and are never searched, as in MPP, whose encoder has
 * one reference buffer. Every frame has one DCT partition, no segmentation,
 * a loop filter level from MPP's inter-frame table, MPP's loop filter
 * deltas, and token (and, on inter frames, MV) probabilities re-estimated
 * from the symbol counts of the frame before, signalled as updates to what
 * the decoder holds. Each CAPTURE buffer carries one raw VP8 frame, RFC 6386
 * section 9: no IVF framing.
 *
 * The block codes the per-macroblock part of the first partition and the
 * DCT partition; the frame header that opens the first partition is the
 * driver's. The driver bool-encodes that header, hands the encoder state
 * (value, bit count, range, the bytes of the unfinished 64-bit word) to the
 * block, which carries on in the same partition, and then writes the frame
 * tag and moves the DCT partition up behind the first one.
 *
 * Hardware programming follows Rockchip MPP, mpp/hal/vpu/vp8e/:
 * hal_vp8e_vepu2_v2.c vp8e_vpu_frame_start() for the registers and
 * hal_vp8e_base.c for the values (set_new_frame(), set_frame_header(),
 * set_frame_tag(), hal_vp8e_enc_strm_code(), hal_vp8e_init_qp_table(),
 * hal_vp8e_update_buffers()). Those files are Apache-2.0 only, so none of
 * their code is copied here: this file reimplements the register values and
 * the bitstream steps they describe. The constant tables are MPP's
 * hal_vp8e_table.c (Apache-2.0 OR MIT), taken under MIT in
 * rockchip_vpu2_vp8_enc_tables.h; the probability table layout is MPP's
 * hal_vp8e_entropy.c (same licence).
 */

#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/swab.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>

#include "hantro.h"
#include "hantro_hw.h"
#include "hantro_v4l2.h"
#include "rockchip_vpu2_regs.h"
#include "rockchip_vpu2_vp8_enc_tables.h"

/*
 * A key frame opens with the 3-byte frame tag and the 7-byte start code and
 * dimensions (RFC 6386 section 9.1); the first partition follows.
 */
#define VP8E_KF_TAG_BYTES	10
#define VP8E_KF_START_CODE	0x2a019d	/* 9d 01 2a in stream order */

/* An inter frame opens with the 3-byte frame tag alone */
#define VP8E_P_TAG_BYTES	3

/* First of the MV symbol counts, 11 per component (hal_vp8e_base.h:27) */
#define VP8E_PROB_CNT_MV	222

/*
 * prob_intra, the probability that an inter frame's macroblock is intra.
 * MPP never sets it, so it codes 0 (hal_vp8e_base.c:423): intra macroblocks
 * of inter frames cost about a byte each and inter ones nothing.
 */
#define VP8E_INTRA_PROB		0
#define VP8E_LAST_PROB		255	/* prob_last: every reference is last */
#define VP8E_GF_PROB		128	/* prob_gf, MPP's (hal_vp8e_entropy.c:205) */

/*
 * Frame tag version 1, as MPP's set_parameter() sets sps->profile
 * (hal_vp8e_base.c:1030): bilinear sub-pixel prediction. It only matters
 * once inter frames exist; the V4L2 VP8_PROFILE control says the same.
 */
#define VP8E_VERSION		1

/* first_part_size is a 19-bit field of the frame tag */
#define VP8E_MAX_FIRST_PART	(BIT(19) - 1)

#define VP8E_MAX_QP		127

/*
 * The first partition gets a tenth of the CAPTURE buffer and the DCT
 * partition the rest, the split hal_vp8e_enc_strm_code() makes
 * (hal_vp8e_base.c:1419). The driver's header goes at its start: about 40
 * literal bits and 1056 token-update flags, plus 8 bits for every updated
 * probability -- under 1.3 KB even if all 1056 were updated. This size
 * leaves the first partition room for that.
 */
#define VP8E_MIN_CAPTURE_SIZE	16384

/*
 * Aux buffer sizes, from MPP alloc_buffer() (hal_vp8e_base.c) at the largest
 * frame the format advertises (FHD):
 *  - probability table: 56 bytes of mode/MV/skip probabilities, then the DCT
 *    token probabilities in two tables of 8-byte lines, 48 and 96 lines
 *    (:1262, hal_vp8e_entropy.c:257-325);
 *  - probability counts: VP8_PROB_COUNT_BUF_SIZE, 244 16-bit counters
 *    (hal_vp8e_base.h:28);
 *  - size table: a 32-bit entry per row plus 4, 8-byte aligned (:1254);
 *    entries 0 and 1 are the first and the DCT partition's byte counts;
 *  - segment map: 4 bits per macroblock, 64-bit multiple (:1293);
 *  - MV output: 4 bytes per macroblock (:1273).
 */
#define VP8E_PROB_TBL_HDR	56
#define VP8E_PROB_TBL_SIZE	(VP8E_PROB_TBL_HDR + 8 * 48 + 8 * 96)
#define VP8E_PROB_CNT_SIZE	(244 * 2)
#define VP8E_MAX_MBS		(MB_WIDTH(FMT_FHD_WIDTH) * MB_HEIGHT(FMT_FHD_HEIGHT))
#define VP8E_SIZE_TBL_SIZE	ALIGN(4 * (FMT_FHD_HEIGHT + 4), 8)
#define VP8E_SEG_MAP_SIZE	((VP8E_MAX_MBS * 4 + 63) / 64 * 8)
#define VP8E_MV_OUT_SIZE	(VP8E_MAX_MBS * 4)
#define VP8E_REC_SIZE		(VP8E_MAX_MBS * MB_DIM * MB_DIM * 3 / 2)

/*
 * Mode-decision constants set_new_frame() programs when no test overrides
 * them (hal_vp8e_base.c:513-518, alloc_buffer() :1339): the 4-MV, 1-MV and
 * quarter-pixel MV penalties and the 8x4 split penalty.
 */
#define VP8E_DMV_PENALTY_4P	(64 / 2)
#define VP8E_DMV_PENALTY_1P	(60 / 2 * 32)
#define VP8E_DMV_PENALTY_QP	8
#define VP8E_SPLIT_PENALTY_8X4	0x3ff

#define VP8E_DEFAULT_QP		36
#define VP8E_DEFAULT_GOP	30

/*
 * Rate control. The driver has no frame rate from userspace (no S_PARM), so
 * the per-frame budget is the bit rate over 30 frames a second, as for the
 * H.264 encoder on this block.
 */
#define VP8E_RC_FPS		30

/*
 * First-frame model: a key frame costs about VP8E_RC_KEY_BITS_MB bits a
 * macroblock at an AC quantizer step of VP8E_RC_KEY_STEP, and the bits
 * scale as the inverse of the step; a key frame is worth about
 * VP8E_RC_KEY_P_RATIO inter frames at the same index. Measured on the
 * 640x480 natural clip at index 36 (step 40): key frames
 * 27303 B, inter frames 4672 B.
 */
#define VP8E_RC_KEY_BITS_MB	180
#define VP8E_RC_KEY_STEP	40
#define VP8E_RC_KEY_P_RATIO	6

/* Frame size limits for quarter-pixel MVs and split MVs (:478-499) */
#define VP8E_QPEL_MAX_MBS	8160
#define VP8E_SPLIT_MV_MAX_MBS	1584

/*
 * The bool encoder (RFC 6386 section 7), in the representation the block
 * resumes from: MPP's hal_vp8e_putbit.c keeps "bottom" with 24 bits pending
 * before the first byte goes out, then 8, and the block takes
 * VEPU_REG_VP8_BOOL_ENC_VALUE = bottom, BOOL_ENC_VALUE_BITS = 24 -
 * bits_left and BOOL_ENC_RANGE = range (hal_vp8e_base.c:569-571). A carry
 * out of bit 31 is added into the bytes already written. It writes
 * straight into the CAPTURE buffer, as MPP's bitbuf[1] writes into its
 * output buffer.
 */
struct vp8e_bool_enc {
	u8 *buf;
	u32 size;
	u32 pos;
	u32 bottom;
	u32 range;
	u32 bits_left;
	bool overflow;
};

static void vp8e_bool_init(struct vp8e_bool_enc *e, u8 *buf, u32 size)
{
	memset(e, 0, sizeof(*e));
	e->buf = buf;
	e->size = size;
	e->range = 255;
	e->bits_left = 24;
}

static void vp8e_put_bool(struct vp8e_bool_enc *e, u32 prob, bool bit)
{
	u32 split = 1 + (((e->range - 1) * prob) >> 8);

	if (bit) {
		e->bottom += split;
		e->range -= split;
	} else {
		e->range = split;
	}

	while (e->range < 128) {
		if (e->bottom & BIT(31)) {
			u32 i = e->pos;

			while (i && e->buf[i - 1] == 0xff)
				e->buf[--i] = 0;
			if (i)
				e->buf[i - 1]++;
		}
		e->range <<= 1;
		e->bottom <<= 1;
		if (!--e->bits_left) {
			if (e->pos < e->size)
				e->buf[e->pos++] = e->bottom >> 24;
			else
				e->overflow = true;
			e->bottom &= 0xffffff;
			e->bits_left = 8;
		}
	}
}

/* An n-bit literal, most significant bit first, at probability 1/2 */
static void vp8e_put_lit(struct vp8e_bool_enc *e, u32 val, int n)
{
	while (n--)
		vp8e_put_bool(e, 128, (val >> n) & 1);
}

/*
 * Loop filter level deltas MPP's set_filter() sets on every frame that
 * refreshes a reference, key frames included (hal_vp8e_base.c:103-111),
 * by reference frame (intra, last, golden, altref) and by mode (B_PRED,
 * ZEROMV, NEWMV, SPLITMV). The header and the block get the same values.
 */
static const s8 vp8e_lf_ref_delta[4] = { 2, 0, -2, -2 };
static const s8 vp8e_lf_mode_delta[4] = { 4, -2, 2, 4 };

/* A 7-bit two's complement register field (MPP mask_7b) */
#define VP8E_DELTA7(d)		((u32)(d) & 0x7f)

/*
 * The frame header, RFC 6386 sections 9.2-9.11 and 19.2, in the order MPP's
 * set_frame_header() writes it (hal_vp8e_base.c:335-431), for: no
 * segmentation, normal loop filter at lf_level with sharpness 0 and MPP's
 * deltas, one DCT partition, one quantizer index with no per-plane deltas,
 * and the token and MV probabilities in @enc. An inter frame refreshes the
 * last frame only and leaves golden and altref as they are. The
 * per-macroblock data that follows in the same partition is the block's.
 */
static void vp8e_write_header(struct vp8e_bool_enc *e,
			      struct hantro_vp8_enc_hw_ctx *enc, bool key,
			      u32 qp, u32 lf_level)
{
	int i, j, k, l;

	if (key) {
		vp8e_put_lit(e, 0, 1);	/* color_space */
		vp8e_put_lit(e, 0, 1);	/* clamping_type */
	}
	vp8e_put_lit(e, 0, 1);		/* segmentation_enabled */
	vp8e_put_lit(e, 0, 1);		/* filter_type: normal */
	vp8e_put_lit(e, lf_level, 6);	/* loop_filter_level */
	vp8e_put_lit(e, 0, 3);		/* sharpness_level */

	/*
	 * mb_lf_adjustments(), set_filter_level_delta() (hal_vp8e_base.c:
	 * 292-333): a key frame resets the decoder's deltas to 0 (:364-368),
	 * so the update is signalled and every non-zero delta sent. The
	 * deltas never change, so an inter frame, which keeps the decoder's,
	 * signals no update.
	 */
	vp8e_put_lit(e, 1, 1);		/* loop_filter_adj_enable */
	vp8e_put_lit(e, key, 1);	/* mode_ref_lf_delta_update */
	if (key) {
		for (i = 0; i < 4; i++) {
			s8 d = vp8e_lf_ref_delta[i];

			vp8e_put_lit(e, d != 0, 1);	/* ref_frame_delta_update_flag */
			if (d) {
				vp8e_put_lit(e, abs(d), 6);
				vp8e_put_lit(e, d < 0, 1);
			}
		}
		for (i = 0; i < 4; i++) {
			s8 d = vp8e_lf_mode_delta[i];

			vp8e_put_lit(e, d != 0, 1);	/* mb_mode_delta_update_flag */
			if (d) {
				vp8e_put_lit(e, abs(d), 6);
				vp8e_put_lit(e, d < 0, 1);
			}
		}
	}

	vp8e_put_lit(e, 0, 2);		/* log2_nbr_of_dct_partitions */
	vp8e_put_lit(e, qp, 7);		/* y_ac_qi */
	for (i = 0; i < 5; i++)		/* y_dc, y2_dc, y2_ac, uv_dc, uv_ac */
		vp8e_put_lit(e, 0, 1);	/* ..._delta_present */

	if (!key) {
		vp8e_put_lit(e, 0, 1);	/* refresh_golden_frame */
		vp8e_put_lit(e, 0, 1);	/* refresh_alternate_frame */
		vp8e_put_lit(e, 0, 2);	/* copy_buffer_to_golden: none */
		vp8e_put_lit(e, 0, 2);	/* copy_buffer_to_alternate: none */
		vp8e_put_lit(e, 0, 1);	/* sign_bias_golden */
		vp8e_put_lit(e, 0, 1);	/* sign_bias_alternate */
	}
	vp8e_put_lit(e, 1, 1);		/* refresh_entropy_probs */
	if (!key)
		vp8e_put_lit(e, 1, 1);	/* refresh_last */

	/*
	 * token_prob_update(), vp8e_calc_coeff_prob() (hal_vp8e_entropy.c:
	 * 375-400): a flag per probability, set with the new 8-bit value where
	 * the frame's probability differs from what the decoder holds
	 * (old_coeff_probs: the defaults on a key frame, which resets them).
	 */
	for (i = 0; i < 4; i++)
		for (j = 0; j < 8; j++)
			for (k = 0; k < 3; k++)
				for (l = 0; l < 11; l++) {
					u8 p = enc->coeff_probs[i][j][k][l];
					bool upd = p !=
						enc->old_coeff_probs[i][j][k][l];

					vp8e_put_bool(e,
						      vp8e_coeff_update_probs[i][j][k][l],
						      upd);
					if (upd)
						vp8e_put_lit(e, p, 8);
				}

	vp8e_put_lit(e, 1, 1);		/* mb_no_skip_coeff */
	vp8e_put_lit(e, vp8e_skip_false_prob[qp], 8);	/* prob_skip_false */

	if (key)
		return;

	vp8e_put_lit(e, VP8E_INTRA_PROB, 8);	/* prob_intra */
	vp8e_put_lit(e, VP8E_LAST_PROB, 8);	/* prob_last */
	vp8e_put_lit(e, VP8E_GF_PROB, 8);	/* prob_gf */
	vp8e_put_lit(e, 0, 1);		/* intra_16x16_prob_update_flag */
	vp8e_put_lit(e, 0, 1);		/* intra_chroma_prob_update_flag */

	/*
	 * mv_prob_update(), vp8e_calc_mv_prob() (hal_vp8e_entropy.c:402-423):
	 * a flag per probability, the new one as 7 bits where it changed (MV
	 * probabilities are even, the decoder reads x ? x << 1 : 1).
	 */
	for (i = 0; i < 2; i++)
		for (j = 0; j < 19; j++) {
			u8 p = enc->mv_probs[i][j];
			bool upd = p != enc->old_mv_probs[i][j];

			vp8e_put_bool(e, vp8e_mv_update_probs[i][j], upd);
			if (upd)
				vp8e_put_lit(e, p >> 1, 7);
		}
}

/*
 * Whether replacing probability old with new pays for its header update,
 * update_prob() (hal_vp8e_entropy.c:35-45): the bits saved on left zeros
 * and right ones, in 1/256 bit, against the update flag's cost plus fixed
 * bits.
 */
static bool vp8e_update_pays(u32 upd_prob, u32 left, u32 right, u32 old,
			     u32 new, s32 fixed)
{
	s32 u = fixed + ((vp8e_prob_cost[255 - upd_prob] -
			  vp8e_prob_cost[upd_prob]) >> 8);
	s32 s = ((s32)left * (vp8e_prob_cost[old] - vp8e_prob_cost[new]) +
		 (s32)right * (vp8e_prob_cost[255 - old] -
			       vp8e_prob_cost[255 - new])) >> 8;

	return s > u;
}

/*
 * A motion vector probability from the counts of its two branches,
 * calc_mvprob() (hal_vp8e_entropy.c:20-33): even, at least 1, the old one
 * when the node was never coded.
 */
static u32 vp8e_mv_prob(u32 left, u32 right, u32 old)
{
	u32 p;

	if (!(left + right))
		return old;
	p = (left * 255) / (left + right) & ~1u;
	return p ? p : 1;
}

static void vp8e_adapt_mv_node(struct hantro_vp8_enc_hw_ctx *enc, int i,
			       int n, u32 left, u32 right)
{
	u32 old = enc->old_mv_probs[i][n];
	u32 p = vp8e_mv_prob(left, right, old);

	if (vp8e_update_pays(vp8e_mv_update_probs[i][n], left, right, old, p, 6))
		enc->mv_probs[i][n] = p;
}

/*
 * The MV probabilities from the MV part of the counts, eleven per component
 * (row, then column), in the order vp8e_init_entropy() reads them
 * (hal_vp8e_entropy.c:144-201): is_short, sign, the short tree's two lowest
 * node pairs, which give their parent and the node above them, then the
 * other two and theirs, and the short tree's root from both halves. The
 * long-form bit probabilities are not re-estimated. The sign node takes its
 * right-hand count as MPP computes it, from the is_short total and the next
 * count.
 */
static void vp8e_adapt_mv(struct hantro_vp8_enc_hw_ctx *enc, const u16 *cnt)
{
	const u16 *c = cnt + VP8E_PROB_CNT_MV;
	int i, j;

	for (i = 0; i < 2; i++) {
		u32 left, right, type, b[2];

		left = c[0];
		right = c[1];
		vp8e_adapt_mv_node(enc, i, 0, left, right);	/* is_short */

		right += left;
		left = c[2];
		right -= left - c[3];
		vp8e_adapt_mv_node(enc, i, 1, left, right);	/* sign */
		c += 3;

		for (j = 0; j < 2; j++) {
			left = *c++;
			right = *c++;
			vp8e_adapt_mv_node(enc, i, 4 + j, left, right);
			b[j] = left + right;
		}
		vp8e_adapt_mv_node(enc, i, 3, b[0], b[1]);
		type = b[0] + b[1];

		for (j = 0; j < 2; j++) {
			left = *c++;
			right = *c++;
			vp8e_adapt_mv_node(enc, i, 7 + j, left, right);
			b[j] = left + right;
		}
		vp8e_adapt_mv_node(enc, i, 6, b[0], b[1]);
		vp8e_adapt_mv_node(enc, i, 2, type, b[0] + b[1]);
	}
}

/*
 * The token and MV probabilities for the next frame, vp8e_init_entropy()
 * (hal_vp8e_entropy.c:61-210). They start from what the decoder holds: the
 * defaults on a key frame, which resets them (:69-76), otherwise what the
 * last completed frame left. Then nodes 0 and 1 of bands 0..6 are
 * re-estimated from the symbol counts the block wrote into
 * VEPU_REG_ADDR_VP8_PROB_CNT while coding the previous frame (:103-139),
 * and on an inter frame the MV probabilities too, keeping each new
 * probability whose saving beats its update cost.
 *
 * Departures from MPP. MPP adapts whenever a frame came before; here
 * the counts are used only when that frame completed (@counts_valid), as
 * an aborted frame leaves them partial -- MPP's prev_frame_lost check (:91)
 * has the same purpose but nothing in MPP sets it. MPP also adapts the MV
 * probabilities on a key frame, which codes none, and keeps its copy of the
 * decoder's MV probabilities across a key frame (:79-80); here a key frame
 * leaves them at the defaults it resets the decoder to.
 */
static void vp8e_init_entropy(struct hantro_vp8_enc_hw_ctx *enc, bool key)
{
	const u16 *cnt = enc->prob_cnt.cpu;
	int i, j, k, l;

	if (key) {
		memcpy(enc->coeff_probs, vp8e_default_coeff_probs,
		       sizeof(enc->coeff_probs));
		memcpy(enc->mv_probs, vp8e_default_mv_probs,
		       sizeof(enc->mv_probs));
	} else {
		memcpy(enc->coeff_probs, enc->dec_coeff_probs,
		       sizeof(enc->coeff_probs));
		memcpy(enc->mv_probs, enc->dec_mv_probs, sizeof(enc->mv_probs));
	}
	memcpy(enc->old_coeff_probs, enc->coeff_probs,
	       sizeof(enc->old_coeff_probs));
	memcpy(enc->old_mv_probs, enc->mv_probs, sizeof(enc->old_mv_probs));

	if (!enc->frame_cnt || !enc->counts_valid)
		return;

	if (!key)
		vp8e_adapt_mv(enc, cnt);

	for (i = 0; i < 4; i++) {
		for (j = 0; j < 7; j++) {
			for (k = 0; k < 3; k++) {
				int idx = i * 7 * 3 + j * 3 + k + 2 * 4 * 7 * 3;
				int ii = vp8e_prob_cnt_offset[idx];
				u32 right = ii >= 0 ? cnt[ii] : 0;

				/* node 1, then node 0 */
				for (l = 2; l--;) {
					u32 old = enc->coeff_probs[i][j][k][l];
					u32 upd = vp8e_coeff_update_probs[i][j][k][l];
					u32 left, p;

					idx -= 4 * 7 * 3;
					ii = vp8e_prob_cnt_offset[idx];
					left = ii >= 0 ? cnt[ii] : 0;
					if (left + right)
						p = min((left * 256 + ((left + right) >> 1)) /
							(left + right), 255u);
					else
						p = old;

					if (vp8e_update_pays(upd, left, right, old, p, 8))
						enc->coeff_probs[i][j][k][l] = p;
					right += left;
				}
			}
		}
	}
}

/*
 * One quantiser plane, as hal_vp8e_init_qp_table() derives it from the
 * dequantisation step (hal_vp8e_base.c:1491-1494): quant is the reciprocal
 * 2^16 / step, zbin and round scale the step by MPP's per-index factors
 * (hal_vp8e_table.c q_zbin_factors_tbl: 64 for indices 0..3, 80 above;
 * q_rounding_factors_tbl: 56 for 0..7, 48 above).
 */
struct vp8e_quant {
	u32 quant;
	u32 zbin;
	u32 round;
	u32 dequant;
};

static void vp8e_quant(u32 qp, u32 step, struct vp8e_quant *q)
{
	u32 zbin_factor = qp < 4 ? 64 : 80;
	u32 round_factor = qp < 8 ? 56 : 48;

	q->quant = min(65536 / step, 0x3fffu);
	q->zbin = (zbin_factor * step + 64) >> 7;
	q->round = (round_factor * step) >> 7;
	q->dequant = step;
}

/*
 * Quantisers for every segment register set. The dequantisation steps are
 * RFC 6386 section 14.1's: Y2 DC twice the DC step, Y2 AC 155/100 of the AC
 * step and at least 8, chroma DC at most 132. Segmentation is off, so
 * segments 1..3 (sw0..sw26) carry segment 0's values, as MPP's
 * set_frame_params() gives every segment the frame's index (:39-42).
 */
static void vp8e_set_quant(struct hantro_dev *vpu, u32 qp, u32 lf_level)
{
	struct vp8e_quant y1dc, y1ac, y2dc, y2ac, chdc, chac;
	int i;

	vp8e_quant(qp, vp8e_dc_qlookup[qp], &y1dc);
	vp8e_quant(qp, vp8e_ac_qlookup[qp], &y1ac);
	vp8e_quant(qp, vp8e_dc_qlookup[qp] * 2, &y2dc);
	vp8e_quant(qp, max(vp8e_ac_qlookup[qp] * 155 / 100, 8), &y2ac);
	vp8e_quant(qp, min_t(u32, vp8e_dc_qlookup[qp], 132), &chdc);
	vp8e_quant(qp, vp8e_ac_qlookup[qp], &chac);

	/* Segment 0: sw100, sw65..sw69, sw70, sw71 */
	vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG0_RND_DC_Y1(y1dc.round) |
			   VEPU_REG_VP8_SEG0_ZBIN_DC_Y1(y1dc.zbin) |
			   VEPU_REG_VP8_SEG0_QUT_DC_Y1(y1dc.quant),
			   VEPU_REG_VP8_SEG0_QUANT_DC_Y1);
	vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG0_RND_AC_Y1(y1ac.round) |
			   VEPU_REG_VP8_SEG0_ZBIN_AC_Y1(y1ac.zbin) |
			   VEPU_REG_VP8_SEG0_QUT_AC_Y1(y1ac.quant),
			   VEPU_REG_VP8_SEG0_QUANT_AC_Y1);
	vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG0_RND_DC_Y2(y2dc.round) |
			   VEPU_REG_VP8_SEG0_ZBIN_DC_Y2(y2dc.zbin) |
			   VEPU_REG_VP8_SEG0_QUT_DC_Y2(y2dc.quant),
			   VEPU_REG_VP8_SEG0_QUANT_DC_Y2);
	vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG0_RND_AC_Y2(y2ac.round) |
			   VEPU_REG_VP8_SEG0_ZBIN_AC_Y2(y2ac.zbin) |
			   VEPU_REG_VP8_SEG0_QUT_AC_Y2(y2ac.quant),
			   VEPU_REG_VP8_SEG0_QUANT_AC_Y2);
	vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG0_RND_DC_CHR(chdc.round) |
			   VEPU_REG_VP8_SEG0_ZBIN_DC_CHR(chdc.zbin) |
			   VEPU_REG_VP8_SEG0_QUT_DC_CHR(chdc.quant),
			   VEPU_REG_VP8_SEG0_QUANT_DC_CHR);
	vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG0_RND_AC_CHR(chac.round) |
			   VEPU_REG_VP8_SEG0_ZBIN_AC_CHR(chac.zbin) |
			   VEPU_REG_VP8_SEG0_QUT_AC_CHR(chac.quant),
			   VEPU_REG_VP8_SEG0_QUANT_AC_CHR);
	/* mv_ref_idx (sw70) and ref2/segment enables (sw71) stay 0 */
	vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG0_DQUT_DC_Y2(y2dc.dequant) |
			   VEPU_REG_VP8_SEG0_DQUT_AC_Y1(y1ac.dequant) |
			   VEPU_REG_VP8_SEG0_DQUT_DC_Y1(y1dc.dequant),
			   VEPU_REG_VP8_SEG0_QUANT_DQUT);
	vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG0_DQUT_AC_CHR(chac.dequant) |
			   VEPU_REG_VP8_SEG0_DQUT_DC_CHR(chdc.dequant) |
			   VEPU_REG_VP8_SEG0_DQUT_AC_Y2(y2ac.dequant),
			   VEPU_REG_VP8_SEG0_QUANT_DQUT_1);

	/* Segments 1..3: sw0..sw26, nine registers each */
	for (i = 0; i < 3; i++) {
		vepu_write_relaxed(vpu, VEPU_REG_VP8_QUT_DC_Y2(y2dc.quant) |
				   VEPU_REG_VP8_QUT_DC_Y1(y1dc.quant),
				   VEPU_REG_VP8_QUT_1ST(i));
		vepu_write_relaxed(vpu, VEPU_REG_VP8_QUT_AC_Y1(y1ac.quant) |
				   VEPU_REG_VP8_QUT_DC_CHR(chdc.quant),
				   VEPU_REG_VP8_QUT_2ND(i));
		vepu_write_relaxed(vpu, VEPU_REG_VP8_QUT_AC_CHR(chac.quant) |
				   VEPU_REG_VP8_QUT_AC_Y2(y2ac.quant),
				   VEPU_REG_VP8_QUT_3RD(i));
		vepu_write_relaxed(vpu, VEPU_REG_VP8_QUT_ZB_DC_CHR(chdc.zbin) |
				   VEPU_REG_VP8_QUT_ZB_DC_Y2(y2dc.zbin) |
				   VEPU_REG_VP8_QUT_ZB_DC_Y1(y1dc.zbin),
				   VEPU_REG_VP8_QUT_4TH(i));
		vepu_write_relaxed(vpu, VEPU_REG_VP8_QUT_ZB_AC_CHR(chac.zbin) |
				   VEPU_REG_VP8_QUT_ZB_AC_Y2(y2ac.zbin) |
				   VEPU_REG_VP8_QUT_ZB_AC_Y1(y1ac.zbin),
				   VEPU_REG_VP8_QUT_5TH(i));
		vepu_write_relaxed(vpu, VEPU_REG_VP8_QUT_RND_DC_CHR(chdc.round) |
				   VEPU_REG_VP8_QUT_RND_DC_Y2(y2dc.round) |
				   VEPU_REG_VP8_QUT_RND_DC_Y1(y1dc.round),
				   VEPU_REG_VP8_QUT_6TH(i));
		vepu_write_relaxed(vpu, VEPU_REG_VP8_QUT_RND_AC_CHR(chac.round) |
				   VEPU_REG_VP8_QUT_RND_AC_Y2(y2ac.round) |
				   VEPU_REG_VP8_QUT_RND_AC_Y1(y1ac.round),
				   VEPU_REG_VP8_QUT_7TH(i));
		vepu_write_relaxed(vpu, VEPU_REG_VP8_SEG_FILTER_LEVEL(lf_level) |
				   VEPU_REG_VP8_DEQUT_DC_CHR(chdc.dequant) |
				   VEPU_REG_VP8_DEQUT_DC_Y2(y2dc.dequant) |
				   VEPU_REG_VP8_DEQUT_DC_Y1(y1dc.dequant),
				   VEPU_REG_VP8_QUT_8TH(i));
		vepu_write_relaxed(vpu, VEPU_REG_VP8_DEQUT_AC_CHR(chac.dequant) |
				   VEPU_REG_VP8_DEQUT_AC_Y2(y2ac.dequant) |
				   VEPU_REG_VP8_DEQUT_AC_Y1(y1ac.dequant),
				   VEPU_REG_VP8_QUT_9TH(i));
	}
}

/*
 * Intra mode penalties, after set_intra_pred_penalties() (hal_vp8e_base.c:
 * 204-223): the mode-tree costs scaled, in units of 1/256, by (qp + 4) / 2
 * (4x4) and 2 * qp + 64 (16x16). MPP scales the 4x4 costs by four times
 * that, 2 * qp + 8; on the test clip doubling it cost bytes and halving it
 * saved some, so the sub-block modes are made cheaper still. sw28..sw32
 * take the ten B_PRED sub-block modes two per register, sw33/sw34 the four
 * 16x16 modes.
 */
static void vp8e_set_intra_penalties(struct hantro_dev *vpu, u32 qp)
{
	u32 p4[ARRAY_SIZE(vp8e_intra4_mode_tree_penalty)];
	u32 p16[ARRAY_SIZE(vp8e_intra16_mode_tree_penalty)];
	int i;

	for (i = 0; i < ARRAY_SIZE(p4); i++)
		p4[i] = (vp8e_intra4_mode_tree_penalty[i] * (qp + 4)) >> 9;
	for (i = 0; i < ARRAY_SIZE(p16); i++)
		p16[i] = (vp8e_intra16_mode_tree_penalty[i] * (qp * 2 + 64)) >> 8;

	for (i = 0; i < 5; i++)
		vepu_write_relaxed(vpu,
				   VEPU_REG_VP8_INTRA_4X4_PENALTY_0(p4[2 * i]) |
				   VEPU_REG_VP8_INTRA_4x4_PENALTY_1(p4[2 * i + 1]),
				   VEPU_REG_VP8_INTRA_4X4_PENALTY(i));
	for (i = 0; i < 2; i++)
		vepu_write_relaxed(vpu,
				   VEPU_REG_VP8_INTRA_16X16_PENALTY_0(p16[2 * i]) |
				   VEPU_REG_VP8_INTRA_16X16_PENALTY_1(p16[2 * i + 1]),
				   VEPU_REG_VP8_INTRA_16X16_PENALTY(i));
}

static u32 vp8e_cost_bool(u32 prob, bool bit)
{
	return vp8e_prob_cost[bit ? 255 - prob : prob];
}

/*
 * Bits, in 1/256, of coding a non-negative MV component of v units of the
 * coded resolution at probabilities @p (RFC 6386 section 17.1),
 * vp8e_calc_cost_mv() (hal_vp8e_entropy.c:338-373): short values through
 * the 3-level short tree, long ones as bits 0..2, 9..4 and 3 (only above
 * 15), then the sign, which only a non-zero value carries.
 */
static u32 vp8e_mv_cost(u32 v, const u8 *p)
{
	const u8 *s = p + 2;
	u32 c;
	int i;

	if (v < 8) {
		c = vp8e_cost_bool(p[0], 0);
		c += vp8e_cost_bool(s[0], v >> 2 & 1);
		if (v < 4) {
			c += vp8e_cost_bool(s[1], v >> 1 & 1);
			c += vp8e_cost_bool(s[v < 2 ? 2 : 3], v & 1);
		} else {
			c += vp8e_cost_bool(s[4], v >> 1 & 1);
			c += vp8e_cost_bool(s[v < 6 ? 5 : 6], v & 1);
		}
		if (v)
			c += vp8e_cost_bool(p[1], 0);
		return c;
	}

	c = vp8e_cost_bool(p[0], 1);
	for (i = 0; i < 3; i++)
		c += vp8e_cost_bool(p[9 + i], v >> i & 1);
	for (i = 9; i > 3; i--)
		c += vp8e_cost_bool(p[9 + i], v >> i & 1);
	if (v > 15)
		c += vp8e_cost_bool(p[12], v >> 3 & 1);
	return c + vp8e_cost_bool(p[1], 0);
}

/*
 * sw120..sw183, the MV difference penalties, set_new_frame()
 * (hal_vp8e_base.c:530-537): integer pixel 2 * |mvd|; quarter pixel the
 * mean of the row and column bit costs at the frame's MV probabilities,
 * weighted by quantizer index and capped at 255. Entry 4j goes in the top
 * byte of register j.
 */
static void vp8e_set_mv_penalties(struct hantro_dev *vpu,
				  struct hantro_vp8_enc_hw_ctx *enc, u32 qp)
{
	u32 q[4];
	int i, j;

	for (i = 0; i < 32; i++) {
		for (j = 0; j < 4; j++) {
			u32 v = 4 * i + j;
			u32 y = vp8e_mv_cost(v, enc->mv_probs[0]);
			u32 x = vp8e_mv_cost(v, enc->mv_probs[1]);

			q[j] = min(((y + x + 1) / 2 * vp8e_mv_weight[qp]) >> 8, 255u);
		}

		vepu_write_relaxed(vpu,
				   VEPU_REG_DMV_PENALTY_TABLE_BIT(8 * i, 3) |
				   VEPU_REG_DMV_PENALTY_TABLE_BIT(8 * i + 2, 2) |
				   VEPU_REG_DMV_PENALTY_TABLE_BIT(8 * i + 4, 1) |
				   VEPU_REG_DMV_PENALTY_TABLE_BIT(8 * i + 6, 0),
				   VEPU_REG_DMV_PENALTY_TBL(i));
		vepu_write_relaxed(vpu,
				   VEPU_REG_DMV_Q_PIXEL_PENALTY_TABLE_BIT(q[0], 3) |
				   VEPU_REG_DMV_Q_PIXEL_PENALTY_TABLE_BIT(q[1], 2) |
				   VEPU_REG_DMV_Q_PIXEL_PENALTY_TABLE_BIT(q[2], 1) |
				   VEPU_REG_DMV_Q_PIXEL_PENALTY_TABLE_BIT(q[3], 0),
				   VEPU_REG_DMV_Q_PIXEL_PENALTY_TBL(i));
	}
}

/* Reverse each 8-byte group: the order the VEPU2 reads its tables in */
static void vp8e_swap_tbl(void *tbl, size_t bytes)
{
	u64 *p = tbl;
	size_t i;

	for (i = 0; i < bytes / 8; i++)
		p[i] = swab64(p[i]);
}

/*
 * The token probabilities of the probability table, after its 56-byte
 * head, in the layout vp8e_write_entropy_tables() writes
 * (hal_vp8e_entropy.c:302-324): first a 4-byte line per context with
 * probabilities 0..2, then an 8-byte line with 4..10 and 3 last. They are
 * the probabilities the header signals (@probs), written every frame: MPP
 * rewrites them whenever they differ from what the table holds
 * (update_coeff_prob_flag, :302), which leaves the same table.
 */
static void vp8e_fill_coeff_probs(u8 *tbl, u8 probs[4][8][3][11])
{
	u8 *t = tbl + VP8E_PROB_TBL_HDR;
	int i, j, k, l;

	for (i = 0; i < 4; i++)
		for (j = 0; j < 8; j++)
			for (k = 0; k < 3; k++) {
				for (l = 0; l < 3; l++)
					*t++ = probs[i][j][k][l];
				*t++ = 0;
			}

	for (i = 0; i < 4; i++)
		for (j = 0; j < 8; j++)
			for (k = 0; k < 3; k++) {
				for (l = 4; l < 11; l++)
					*t++ = probs[i][j][k][l];
				*t++ = probs[i][j][k][3];
			}

	vp8e_swap_tbl(tbl + VP8E_PROB_TBL_HDR,
		      VP8E_PROB_TBL_SIZE - VP8E_PROB_TBL_HDR);
}

/*
 * The 56-byte head of the probability table, hal_vp8e_entropy.c:257-299.
 * Byte 0 is the skip probability the header signals and the MV
 * probabilities are the frame's (on a key frame the defaults it resets
 * to). The intra and segment probabilities stay 0, as MPP never sets them;
 * from the second frame on vp8e_init_entropy() loads last 255, golden 128
 * and the inter-frame Y and UV mode probabilities (:203-208), and so does
 * this. On an inter frame these are the ones the header signals or leaves
 * the decoder at; a key frame codes its modes with fixed probabilities
 * (RFC 6386 section 11.2), so none of these reach its bitstream.
 */
static void vp8e_write_prob_head(struct hantro_vp8_enc_hw_ctx *enc, u32 qp)
{
	u8 (*mv)[19] = enc->mv_probs;		/* [0] y, [1] x */
	u64 head[VP8E_PROB_TBL_HDR / 8] = { 0 };
	u8 *t = (u8 *)head;
	int i;

	t[0] = vp8e_skip_false_prob[qp];
	t[1] = VP8E_INTRA_PROB;
	if (enc->frame_cnt) {
		t[2] = VP8E_LAST_PROB;
		t[3] = VP8E_GF_PROB;
		for (i = 0; i < ARRAY_SIZE(vp8e_y_mode_probs); i++)
			t[8 + i] = vp8e_y_mode_probs[i];
		for (i = 0; i < ARRAY_SIZE(vp8e_uv_mode_probs); i++)
			t[12 + i] = vp8e_uv_mode_probs[i];
	}
	t[16] = mv[1][0];		/* is_short */
	t[17] = mv[0][0];
	t[18] = mv[1][1];		/* sign */
	t[19] = mv[0][1];
	t[20] = mv[1][17];		/* long bits 8, 9 */
	t[21] = mv[1][18];
	t[22] = mv[0][17];
	t[23] = mv[0][18];
	for (i = 0; i < 8; i++) {	/* long bits 0..7 */
		t[24 + i] = mv[1][9 + i];
		t[32 + i] = mv[0][9 + i];
	}
	for (i = 0; i < 7; i++) {	/* short tree */
		t[40 + i] = mv[1][2 + i];
		t[48 + i] = mv[0][2 + i];
	}

	vp8e_swap_tbl(head, sizeof(head));
	memcpy(enc->prob_tbl.cpu, head, sizeof(head));
}

static void vp8e_set_src_img(struct hantro_dev *vpu, struct hantro_ctx *ctx,
			     struct vb2_buffer *src_buf)
{
	struct v4l2_pix_format_mplane *pix_fmt = &ctx->src_fmt;

	vepu_write_relaxed(vpu, vb2_dma_contig_plane_dma_addr(src_buf, 0),
			   VEPU_REG_ADDR_IN_PLANE_0);
	if (pix_fmt->num_planes > 1)
		vepu_write_relaxed(vpu, vb2_dma_contig_plane_dma_addr(src_buf, 1),
				   VEPU_REG_ADDR_IN_PLANE_1);
	if (pix_fmt->num_planes > 2)
		vepu_write_relaxed(vpu, vb2_dma_contig_plane_dma_addr(src_buf, 2),
				   VEPU_REG_ADDR_IN_PLANE_2);

	/* sw61 row_length: pixels per input row */
	vepu_write_relaxed(vpu, VEPU_REG_IN_IMG_CTRL_ROW_LEN(pix_fmt->width),
			   VEPU_REG_INPUT_LUMA_INFO);
}

/*
 * Reconstruction and reference: the frame is reconstructed into
 * rec_buf[rec_cur] and predicted from the other, the last frame the decoder
 * holds; both references (sw56/57, sw76/106) are that frame, as MPP sets
 * them with one reference (set_picbuf_ref(), hal_vp8e_base.c:747-752), and
 * the second is not enabled. A key frame reads neither, but its
 * reconstruction is the next frame's reference. The buffers alternate
 * where MPP reconstructs luma in place over its reference.
 */
static void vp8e_set_ref_rec(struct hantro_dev *vpu, struct hantro_ctx *ctx)
{
	struct hantro_vp8_enc_hw_ctx *enc = &ctx->vp8_enc;
	u32 luma_size = ALIGN(ctx->src_fmt.width, MB_DIM) *
			ALIGN(ctx->src_fmt.height, MB_DIM);
	dma_addr_t ref = enc->rec_buf[enc->rec_cur ^ 1].dma;
	dma_addr_t rec = enc->rec_buf[enc->rec_cur].dma;

	vepu_write_relaxed(vpu, ref, VEPU_REG_ADDR_REF_LUMA);		/* sw56 */
	vepu_write_relaxed(vpu, ref + luma_size, VEPU_REG_ADDR_REF_CHROMA);	/* sw57 */
	vepu_write_relaxed(vpu, ref, VEPU_REG_ADDR_VP8_REF_LUMA2);	/* sw76 */
	vepu_write_relaxed(vpu, ref + luma_size, VEPU_REG_ADDR_VP8_REF_CHROMA2);	/* sw106 */
	vepu_write_relaxed(vpu, rec, VEPU_REG_ADDR_REC_LUMA);		/* sw63 */
	vepu_write_relaxed(vpu, rec + luma_size, VEPU_REG_ADDR_REC_CHROMA);	/* sw64 */
}

static s32 vp8e_ctrl(struct hantro_ctx *ctx, u32 id, s32 def)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrl_handler, id);

	return ctrl ? v4l2_ctrl_g_ctrl(ctrl) : def;
}

/* The quantizer index in [lo, hi] whose AC step is nearest @step */
static u32 vp8e_q_for_step(u64 step, u32 lo, u32 hi)
{
	u32 q = lo;

	while (q < hi && vp8e_ac_qlookup[q + 1] <= step)
		q++;
	if (q < hi && vp8e_ac_qlookup[q + 1] - step < step - vp8e_ac_qlookup[q])
		q++;
	return q;
}

/*
 * The first rate-controlled frame's index, a key frame's: its share of a
 * GOP's bits (one key frame and gop - 1 inter frames, the key frame worth
 * VP8E_RC_KEY_P_RATIO of them) turned into an AC step by the model above.
 */
static u32 vp8e_rc_first_q(struct hantro_vp8_enc_hw_ctx *enc, u32 mbs)
{
	u64 budget = enc->rc_bitrate / VP8E_RC_FPS;
	u64 key_bits = budget;
	u64 step;

	if (enc->rc_gop > 1)
		key_bits = div_u64(budget * enc->rc_gop * VP8E_RC_KEY_P_RATIO,
				   enc->rc_gop - 1 + VP8E_RC_KEY_P_RATIO);
	if (!key_bits)
		return enc->rc_max_q;

	step = div64_u64((u64)VP8E_RC_KEY_STEP * VP8E_RC_KEY_BITS_MB * mbs,
			 key_bits);
	return vp8e_q_for_step(step, enc->rc_min_q, enc->rc_max_q);
}

/*
 * Score a completed rate-controlled frame of @bits, after the H.264
 * encoder's controller on this block (rockchip_vpu2_h264_enc_done()).
 * Every frame enters the balance of bits spent over bits budgeted, bounded
 * to one window (the GOP, 8 to 30 frames) either way. Only an inter frame
 * moves the index: a key frame is several inter frames' worth and is paid
 * back through the balance. The inter frame's target is the per-frame
 * budget less the balance spread over the window; outside 8/9..9/8 of it
 * the AC step is scaled by bits / target (at most halved or doubled), as
 * a frame's bits go roughly as the inverse of the step, and the index
 * moves at least one.
 */
static void vp8e_rc_update(struct hantro_vp8_enc_hw_ctx *enc, u32 bytes)
{
	s64 budget = enc->rc_bitrate / VP8E_RC_FPS;
	s64 window = clamp_t(s32, enc->rc_gop, 8, VP8E_RC_FPS);
	s64 bits = (s64)bytes * 8;
	s64 target;
	u64 step, cur = vp8e_ac_qlookup[enc->qp];
	u32 q = enc->qp;

	enc->rc_balance = clamp_t(s64, enc->rc_balance + bits - budget,
				  -budget * window, budget * window);
	if (enc->key)
		return;

	target = budget - div64_s64(enc->rc_balance, window);
	target = max_t(s64, target, budget / 8);
	if (target <= 0)
		return;

	if (bits * 8 > target * 9) {
		step = min_t(u64, div64_u64(cur * bits, target), 2 * cur);
		q = vp8e_q_for_step(step, enc->rc_min_q, enc->rc_max_q);
		if (q <= enc->qp)
			q = min(enc->qp + 1, enc->rc_max_q);
	} else if (bits * 9 < target * 8) {
		step = max_t(u64, div64_u64(cur * bits, target), cur / 2);
		q = vp8e_q_for_step(step, enc->rc_min_q, enc->rc_max_q);
		if (q >= enc->qp && enc->qp > enc->rc_min_q)
			q = enc->qp - 1;
	}
	enc->rc_q = clamp(q, enc->rc_min_q, enc->rc_max_q);
}

int rockchip_vpu2_vp8_enc_run(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_vp8_enc_hw_ctx *enc = &ctx->vp8_enc;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct vp8e_bool_enc be;
	dma_addr_t dst_dma;
	u32 size, qp, lf_level, mbs, start, word, ffb, p1_end, dct_end, tag_bytes;
	u32 msb = 0, lsb = 0, split;
	s32 gop;
	bool key, cbr;
	u8 rem[7];
	u32 reg;
	u8 *dst;
	int i;

	src_buf = hantro_get_src_buf(ctx);
	dst_buf = hantro_get_dst_buf(ctx);
	dst = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
	size = vb2_plane_size(&dst_buf->vb2_buf, 0);

	/*
	 * The driver writes the frame header and assembles the frame with the
	 * CPU, so the CAPTURE buffer needs a kernel mapping (a DMABUF import
	 * has none) and room for the partition split. Refused before
	 * hantro_start_prepare_run(), like the H.264 encoder's check.
	 */
	if (!dst || size < VP8E_MIN_CAPTURE_SIZE) {
		vpu_err("VP8 CAPTURE buffer unusable: vaddr=%p size=%u (needs a CPU mapping and >= %d bytes)\n",
			dst, size, VP8E_MIN_CAPTURE_SIZE);
		return -ENOMEM;
	}

	hantro_start_prepare_run(ctx);

	/*
	 * Frame type: a key frame opens the stream, every GOP (0: every frame)
	 * and follows a reset; @gop_counter and @ref_valid advance in done(),
	 * which runs only for a frame that completed, so a frame the hardware
	 * lost is not in the stream and the next one predicts from the last
	 * frame that is.
	 */
	gop = vp8e_ctrl(ctx, V4L2_CID_MPEG_VIDEO_GOP_SIZE, VP8E_DEFAULT_GOP);
	key = gop <= 0 || !enc->gop_counter || !enc->ref_valid;
	enc->key = key;

	/*
	 * Quantizer index. In CQ mode it is I_FRAME_QP or P_FRAME_QP. Any
	 * other BITRATE_MODE runs the rate controller (an average-rate loop
	 * on BITRATE, as for H.264), which starts from an estimate at stream
	 * start and whenever the mode changes. What done() scores the frame
	 * against -- mode, target, GOP, index bounds -- is latched here, as
	 * the controls may change before the frame completes.
	 */
	cbr = vp8e_ctrl(ctx, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			V4L2_MPEG_VIDEO_BITRATE_MODE_CBR) !=
	      V4L2_MPEG_VIDEO_BITRATE_MODE_CQ;
	if (cbr != enc->rc_cbr) {
		enc->rc_cbr = cbr;
		enc->rc_active = false;
	}
	if (cbr) {
		u32 lo = vp8e_ctrl(ctx, V4L2_CID_MPEG_VIDEO_VPX_MIN_QP, 0);
		u32 hi = vp8e_ctrl(ctx, V4L2_CID_MPEG_VIDEO_VPX_MAX_QP,
				   VP8E_MAX_QP);

		enc->rc_min_q = min_t(u32, lo, VP8E_MAX_QP);
		enc->rc_max_q = clamp_t(u32, hi, enc->rc_min_q, VP8E_MAX_QP);
		enc->rc_bitrate = vp8e_ctrl(ctx, V4L2_CID_MPEG_VIDEO_BITRATE, 0);
		enc->rc_gop = gop;
		if (!enc->rc_active) {
			enc->rc_q = vp8e_rc_first_q(enc,
					MB_WIDTH(ctx->src_fmt.width) *
					MB_HEIGHT(ctx->src_fmt.height));
			enc->rc_balance = 0;
			enc->rc_active = true;
		}
		qp = clamp(enc->rc_q, enc->rc_min_q, enc->rc_max_q);
	} else {
		qp = vp8e_ctrl(ctx, key ? V4L2_CID_MPEG_VIDEO_VPX_I_FRAME_QP :
					  V4L2_CID_MPEG_VIDEO_VPX_P_FRAME_QP,
			       VP8E_DEFAULT_QP);
	}
	qp = min_t(u32, qp, VP8E_MAX_QP);
	enc->qp = qp;

	/*
	 * Loop filter level: the level MPP's inter-frame table gives the
	 * frame's index (set_filter(), hal_vp8e_base.c:64-68), 12 at index 36,
	 * in the header and to the block alike. The header's level is what
	 * the decoder filters at, and the block's is what its reconstruction
	 * -- the next frame's reference -- is filtered at, so they must agree
	 * or the encoder's reference drifts from the decoder's. MPP gives a
	 * key frame its formula at a fixed index 36 in the header, 26, which
	 * over-smooths a finely quantised frame, and the formula at the
	 * frame's index to the block (:54-62); the two agree only at index 36.
	 */
	lf_level = vp8e_inter_level[qp];

	/*
	 * CAPTURE layout while the block runs, hal_vp8e_enc_strm_code()
	 * (hal_vp8e_base.c:1400-1438): the tag bytes (10 on a key frame, 3 on
	 * an inter frame), the first partition from there to p1_end (a tenth
	 * of the buffer, 8-byte aligned), the DCT partition from p1_end to the
	 * end. The header goes in after the tag; the block continues the
	 * partition after it.
	 */
	tag_bytes = key ? VP8E_KF_TAG_BYTES : VP8E_P_TAG_BYTES;
	enc->tag_bytes = tag_bytes;
	p1_end = ALIGN_DOWN(tag_bytes + size / 10, 8);
	dct_end = ALIGN_DOWN(size, 8);

	/*
	 * MPP's set_code_frame() order (hal_vp8e_base.c:602-614): the token
	 * probabilities from the previous frame's counts, the header that
	 * signals them, then -- set_new_frame() :595 -- the counts cleared for
	 * this frame, and the table written (vp8e_write_entropy_tables()).
	 * The header written here and the table the block reads both come from
	 * enc->coeff_probs, so the stream signals what the block codes with.
	 */
	vp8e_init_entropy(enc, key);
	enc->counts_valid = false;

	vp8e_bool_init(&be, dst + tag_bytes, p1_end - tag_bytes - 8);
	vp8e_write_header(&be, enc, key, qp, lf_level);
	if (be.overflow) {
		vpu_err("VP8 frame header overflowed the %u-byte first partition\n",
			p1_end - tag_bytes);
		hantro_abort_prepare_run(ctx);
		return -EINVAL;
	}

	/*
	 * The stream address has an 8-byte grain, so the block starts at the
	 * 64-bit word holding the first free byte and is given that word's
	 * bytes so far (STR_HDR_REM, the first 4 then the next 3, big-endian)
	 * and the bit to start at (STREAM_START_OFFSET), set_new_frame()
	 * (hal_vp8e_base.c:442-476). Bytes of that word before the header are
	 * tag bytes, which done() writes over.
	 */
	start = tag_bytes + be.pos;
	word = ALIGN_DOWN(start, 8);
	ffb = (start - word) * 8;
	for (i = 0; i < ARRAY_SIZE(rem); i++) {
		u32 off = word + i;

		rem[i] = off >= tag_bytes && off < start ? dst[off] : 0;
	}
	if (ffb) {
		msb = (u32)rem[0] << 24 | rem[1] << 16 | rem[2] << 8 | rem[3];
		if (ffb > 32)
			lsb = (u32)rem[4] << 24 | rem[5] << 16 | rem[6] << 8;
	}

	enc->hdr_bytes = be.pos;
	enc->hw_skip = ffb / 8;
	enc->dct_offset = p1_end;
	enc->dct_end = dct_end;

	mbs = MB_WIDTH(ctx->src_fmt.width) * MB_HEIGHT(ctx->src_fmt.height);

	/*
	 * MPP writes the whole register file every frame, everything it does
	 * not set as 0 (vp8e_vpu_frame_start() starts from a zeroed copy,
	 * hal_vp8e_vepu2_v2.c:44). Do the same, so nothing an H.264 or JPEG
	 * job left behind leaks into this one, and select VP8 mode before the
	 * mode-dependent registers are written.
	 */
	for (i = 0; i < VEPU2_VP8_NUM_REGS; i++)
		vepu_write_relaxed(vpu, 0, i * 4);
	vepu_write_relaxed(vpu, VEPU_REG_ENCODE_FORMAT_VP8,
			   VEPU_REG_ENCODE_START);

	vp8e_set_src_img(vpu, ctx, &src_buf->vb2_buf);

	/*
	 * sw60: overfill to the macroblock grid (set_parameter(),
	 * hal_vp8e_base.c:1109-1117), the skip penalty (set_new_frame() :520,
	 * 0 below index 100) and the first free bit of the stream word.
	 */
	reg = VEPU_REG_STREAM_START_OFFSET(ffb) |
	      VEPU_REG_SKIP_MACROBLOCK_PENALTY(qp >= 100 ? 3 * qp / 4 : 0) |
	      VEPU_REG_IN_IMG_CTRL_OVRFLR_D4((ctx->src_fmt.width -
					      ctx->dst_fmt.width) / 4) |
	      VEPU_REG_IN_IMG_CTRL_OVRFLB(ctx->src_fmt.height -
					  ctx->dst_fmt.height);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_OVER_FILL_STRM_OFFSET);

	/* sw74: input format, and write the partition size table */
	vepu_write_relaxed(vpu,
			   VEPU_REG_IN_IMG_CTRL_FMT(ctx->vpu_src_fmt->enc_fmt) |
			   VEPU_REG_SIZE_TABLE_PRESENT,
			   VEPU_REG_ENC_CTRL1);

	/*
	 * sw59: MPP sets cabac_enable for VP8 (set_new_frame() :489), turns
	 * quarter-pixel MVs off above 8160 macroblocks (:478-487) and writes
	 * filter_type 0 into the deblocking field (:581).
	 */
	reg = VEPU_REG_ENTROPY_CODING_MODE | VEPU_REG_DEBLOCKING_FILTER_MODE(0);
	if (mbs > VP8E_QPEL_MAX_MBS)
		reg |= VEPU_REG_DISABLE_QUARTER_PIXEL_MV;
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL0);

	/*
	 * sw75: intra 16x16 favor qp * 1024 / 128 (:222), inter favor
	 * max(0, 2 * qp - 40) (:502-511; MPP never sets intra_prob, so its
	 * other branch is not taken).
	 */
	vepu_write_relaxed(vpu, VEPU_REG_INTRA16X16_MODE(qp * 1024 / 128) |
			   VEPU_REG_INTER_MODE(qp > 20 ? 2 * qp - 40 : 0),
			   VEPU_REG_INTRA_INTER_MODE);

	/* sw99: MV penalties, split MVs below 1584 macroblocks (:491-499) */
	reg = VEPU_REG_1MV_PENALTY(VP8E_DMV_PENALTY_1P) |
	      VEPU_REG_QMV_PENALTY(VP8E_DMV_PENALTY_QP) |
	      VEPU_REG_4MV_PENALTY(VP8E_DMV_PENALTY_4P);
	if (mbs <= VP8E_SPLIT_MV_MAX_MBS)
		reg |= VEPU_REG_SPLIT_MV_MODE_EN;
	vepu_write_relaxed(vpu, reg, VEPU_REG_MV_PENALTY);

	/*
	 * sw107/sw102: split penalties (set_new_frame() :523-528). The 8x4 one
	 * is a constant, the 16x8, 8x8 and 4x4 ones scale MPP's
	 * vp8_split_penalty_tbl; the zero-MV favor stays 0.
	 */
	split = vp8e_split_penalty[qp];
	vepu_write_relaxed(vpu,
			   VEPU_REG_MV_PENALTY_16X8_8X16(min(split / 2, 1023u)) |
			   VEPU_REG_MV_PENALTY_8X8(min((2 * split + 40) / 4, 1023u)) |
			   VEPU_REG_MV_PENALTY_8X4_4X8(VP8E_SPLIT_PENALTY_8X4),
			   VEPU_REG_ENC_CTRL4);
	vepu_write_relaxed(vpu,
			   VEPU_REG_PENALTY_4X4MV(min((8 * split + 500) / 16, 511u)),
			   VEPU_REG_MVC_RELATE);

	vp8e_set_quant(vpu, qp, lf_level);
	vp8e_set_intra_penalties(vpu, qp);

	/*
	 * sw40/sw42/sw43: the loop filter deltas the header signals
	 * (hal_vp8e_vepu2_v2.c:256-263); sw40's inter bit cost stays 0.
	 */
	vepu_write_relaxed(vpu,
			   VEPU_REG_VP8_LF_MODE_DELTA_BPRED(VP8E_DELTA7(vp8e_lf_mode_delta[0])) |
			   VEPU_REG_VP8_LF_REF_DELTA_INTRA_MB(VP8E_DELTA7(vp8e_lf_ref_delta[0])),
			   VEPU_REG_VP8_CONTROL);
	vepu_write_relaxed(vpu,
			   VEPU_REG_VP8_LF_REF_DELTA_ALT_REF(VP8E_DELTA7(vp8e_lf_ref_delta[3])) |
			   VEPU_REG_VP8_LF_REF_DELTA_LAST_REF(VP8E_DELTA7(vp8e_lf_ref_delta[1])) |
			   VEPU_REG_VP8_LF_REF_DELTA_GOLDEN(VP8E_DELTA7(vp8e_lf_ref_delta[2])),
			   VEPU_REG_VP8_LOOP_FILTER_REF_DELTA);
	vepu_write_relaxed(vpu,
			   VEPU_REG_VP8_LF_MODE_DELTA_SPLITMV(VP8E_DELTA7(vp8e_lf_mode_delta[3])) |
			   VEPU_REG_VP8_LF_MODE_DELTA_ZEROMV(VP8E_DELTA7(vp8e_lf_mode_delta[1])) |
			   VEPU_REG_VP8_LF_MODE_DELTA_NEWMV(VP8E_DELTA7(vp8e_lf_mode_delta[2])),
			   VEPU_REG_VP8_LOOP_FILTER_MODE_DELTA);

	/*
	 * sw72/sw73: the bool encoder state, the loop filter and one DCT
	 * partition; golden penalty max(0, 5 * qp / 4 - 10) (:522).
	 */
	vepu_write_relaxed(vpu, be.bottom, VEPU_REG_VP8_BOOL_ENC_VALUE);
	reg = VEPU_REG_VP8_ZERO_MV_PENALTY_FOR_REF2(5 * qp / 4 > 10 ?
						    5 * qp / 4 - 10 : 0) |
	      VEPU_REG_VP8_FILTER_SHARPNESS(0) |
	      VEPU_REG_VP8_FILTER_LEVEL(lf_level) |
	      VEPU_REG_VP8_DCT_PARTITION_CNT(0) |
	      VEPU_REG_VP8_BOOL_ENC_VALUE_BITS(24 - be.bits_left) |
	      VEPU_REG_VP8_BOOL_ENC_RANGE(be.range);
	vepu_write_relaxed(vpu, reg, VEPU_REG_VP8_ENC_CTRL2);

	/* sw51/sw52/sw53/sw77: stream word, its bytes so far and the limit */
	dst_dma = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	vepu_write_relaxed(vpu, dst_dma + word, VEPU_REG_ADDR_OUTPUT_STREAM);
	vepu_write_relaxed(vpu, msb, VEPU_REG_STR_HDR_REM_MSB);
	vepu_write_relaxed(vpu, lsb, VEPU_REG_STR_HDR_REM_LSB);
	/*
	 * The limit counts 64-bit words, rounded down to 8 of them, of the DCT
	 * partition's space (set_new_frame() :442-443 on the size
	 * hal_vp8e_enc_strm_code() set at :1435).
	 */
	vepu_write_relaxed(vpu, ((dct_end - p1_end) / 8) & ~7u,
			   VEPU_REG_STR_BUF_LIMIT);

	/* sw44/sw45: DCT partitions; the second is unused and gets no room */
	vepu_write_relaxed(vpu, dst_dma + p1_end, VEPU_REG_ADDR_VP8_DCT_PART(0));
	vepu_write_relaxed(vpu, dst_dma + dct_end, VEPU_REG_ADDR_VP8_DCT_PART(1));

	/* Aux buffers: sw78 size table, sw81, sw108, sw27, sw80 */
	memset(enc->size_tbl.cpu, 0, enc->size_tbl.size);
	memset(enc->prob_cnt.cpu, 0, enc->prob_cnt.size);
	vp8e_write_prob_head(enc, qp);
	vp8e_fill_coeff_probs(enc->prob_tbl.cpu, enc->coeff_probs);
	vepu_write_relaxed(vpu, enc->size_tbl.dma, VEPU_REG_ADDR_OUTPUT_CTRL);
	vepu_write_relaxed(vpu, enc->prob_tbl.dma, VEPU_REG_ADDR_VP8_PROB_TBL);
	vepu_write_relaxed(vpu, enc->prob_cnt.dma, VEPU_REG_ADDR_VP8_PROB_CNT);
	vepu_write_relaxed(vpu, enc->segment_map.dma, VEPU_REG_ADDR_VP8_SEG_MAP);
	vepu_write_relaxed(vpu, enc->mv_out.dma, VEPU_REG_ADDR_MV_OUT);

	vp8e_set_ref_rec(vpu, ctx);

	/* sw46, sw82, sw83: no forced-intra area and no ROI (alloc_buffer() :1343-1348) */
	reg = VEPU_REG_INTRA_AREA_TOP(0xff) | VEPU_REG_INTRA_AREA_BOTTOM(0xff) |
	      VEPU_REG_INTRA_AREA_LEFT(0xff) | VEPU_REG_INTRA_AREA_RIGHT(0xff);
	vepu_write_relaxed(vpu, reg, VEPU_REG_INTRA_AREA_CTRL);
	reg = VEPU_REG_ROI1_TOP_MB(0xff) | VEPU_REG_ROI1_BOTTOM_MB(0xff) |
	      VEPU_REG_ROI1_LEFT_MB(0xff) | VEPU_REG_ROI1_RIGHT_MB(0xff);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ROI1);
	reg = VEPU_REG_ROI2_TOP_MB(0xff) | VEPU_REG_ROI2_BOTTOM_MB(0xff) |
	      VEPU_REG_ROI2_LEFT_MB(0xff) | VEPU_REG_ROI2_RIGHT_MB(0xff);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ROI2);

	vp8e_set_mv_penalties(vpu, enc, qp);

	/* sw54: AXI burst 16 (0x1000, hal_vp8e_vepu2_v2.c:50) */
	vepu_write_relaxed(vpu, VEPU_REG_AXI_CTRL_BURST_LEN(16), VEPU_REG_AXI_CTRL);

	/* sw105: every swap for YUV input (0xfc000000, :52-58) */
	vepu_write(vpu, VEPU_REG_OUTPUT_SWAP32 | VEPU_REG_OUTPUT_SWAP16 |
		   VEPU_REG_OUTPUT_SWAP8 | VEPU_REG_INPUT_SWAP8 |
		   VEPU_REG_INPUT_SWAP16 | VEPU_REG_INPUT_SWAP32,
		   VEPU_REG_DATA_ENDIAN);

	/*
	 * sw109: as the H.264 encoder programs it on this block -- clock
	 * gating, no timeout interrupt (MPP sets one; on the RK3399 it fires
	 * inside DDR rate switches, see rockchip_vpu2_hw_h264_enc.c), no MV
	 * write; the reconstruction is written (vp8e_set_ref_rec()).
	 */
	vepu_write_relaxed(vpu, VEPU_REG_CLK_GATING_EN, VEPU_REG_INTERRUPT);

	/* sw103: picture_type 1 is intra, 0 inter (set_new_frame() :573-576) */
	reg = VEPU_REG_MB_WIDTH(MB_WIDTH(ctx->src_fmt.width)) |
	      VEPU_REG_MB_HEIGHT(MB_HEIGHT(ctx->src_fmt.height)) |
	      (key ? VEPU_REG_FRAME_TYPE_INTRA : VEPU_REG_FRAME_TYPE_INTER) |
	      VEPU_REG_ENCODE_FORMAT_VP8 |
	      VEPU_REG_ENCODE_ENABLE;

	/* MPP counts every frame it starts (hal_vp8e_vepu2_wait_v2() :475) */
	enc->frame_cnt++;

	hantro_end_prepare_run(ctx);
	vepu_write(vpu, reg, VEPU_REG_ENCODE_START);

	return 0;
}

/*
 * Assemble the frame, hal_vp8e_update_buffers() and set_frame_tag()
 * (hal_vp8e_base.c:1533-1571, 861-913): the size table holds the first
 * partition's byte count from the stream word the block started at
 * (entry 0) and the DCT partition's (entry 1). The first partition is the
 * driver's header bytes plus the block's, less the bytes of the word it
 * rewrote; the frame tag carries its size; the DCT partition moves down to
 * follow it.
 */
void rockchip_vpu2_vp8_enc_done(struct hantro_ctx *ctx)
{
	struct hantro_vp8_enc_hw_ctx *enc = &ctx->vp8_enc;
	struct vb2_v4l2_buffer *dst_buf = hantro_get_dst_buf(ctx);
	const u32 *part = enc->size_tbl.cpu;
	u8 *dst = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
	u32 first, dct, tag, w, h, tag_bytes = enc->tag_bytes;
	s32 gop;

	dst_buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			    V4L2_BUF_FLAG_BFRAME);

	first = part[0];
	dct = part[1];
	if (first < enc->hw_skip ||
	    dct > enc->dct_end - enc->dct_offset) {
		vpu_err("VP8 partition sizes out of range: first %u (skip %u) dct %u (room %u)\n",
			first, enc->hw_skip, dct, enc->dct_end - enc->dct_offset);
		goto lost;
	}
	first = enc->hdr_bytes + first - enc->hw_skip;
	if (tag_bytes + first > enc->dct_offset ||
	    first > VP8E_MAX_FIRST_PART) {
		vpu_err("VP8 first partition (%u bytes) overran its %u bytes\n",
			first, enc->dct_offset - tag_bytes);
		goto lost;
	}

	/* Frame tag: frame type (0 key), version, show_frame, first_part_size */
	tag = first << 5 | 1 << 4 | VP8E_VERSION << 1 | !enc->key;
	dst[0] = tag;
	dst[1] = tag >> 8;
	dst[2] = tag >> 16;

	if (enc->key) {
		dst[3] = VP8E_KF_START_CODE & 0xff;
		dst[4] = (VP8E_KF_START_CODE >> 8) & 0xff;
		dst[5] = VP8E_KF_START_CODE >> 16;

		/*
		 * The visible size, scaling 0. MPP writes the macroblock-
		 * aligned size here (set_parameter() :1020-1021); RFC 6386
		 * section 9.2 wants the frame's, which a decoder crops the
		 * macroblocks to.
		 */
		w = ctx->dst_fmt.width & 0x3fff;
		h = ctx->dst_fmt.height & 0x3fff;
		dst[6] = w;
		dst[7] = w >> 8;
		dst[8] = h;
		dst[9] = h >> 8;
	}

	memmove(dst + tag_bytes + first, dst + enc->dct_offset, dct);

	vb2_set_plane_payload(&dst_buf->vb2_buf, 0, tag_bytes + first + dct);
	dst_buf->flags |= enc->key ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;

	/*
	 * The frame is in the stream: the decoder now holds its probabilities
	 * and its reconstruction is the next frame's reference. The block's
	 * symbol counts are complete, so the next frame adapts to them.
	 */
	memcpy(enc->dec_coeff_probs, enc->coeff_probs,
	       sizeof(enc->dec_coeff_probs));
	memcpy(enc->dec_mv_probs, enc->mv_probs, sizeof(enc->dec_mv_probs));
	enc->rec_cur ^= 1;
	enc->ref_valid = true;
	enc->counts_valid = true;

	gop = vp8e_ctrl(ctx, V4L2_CID_MPEG_VIDEO_GOP_SIZE, VP8E_DEFAULT_GOP);
	if (enc->key)
		enc->gop_counter = 0;
	if (gop <= 0 || ++enc->gop_counter >= gop)
		enc->gop_counter = 0;

	if (enc->rc_cbr)
		vp8e_rc_update(enc, tag_bytes + first + dct);
	return;

lost:
	/*
	 * An empty buffer: the decoder never sees this frame, so what it holds
	 * is unchanged, but the reference this frame was predicted from is
	 * still the one in the stream. Only the counts are lost. A frame that
	 * did not fit is too big for its index: the controller steps up by a
	 * doubling of the AC step.
	 */
	vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
	if (enc->rc_cbr)
		enc->rc_q = vp8e_q_for_step(2 * vp8e_ac_qlookup[enc->qp],
					    enc->rc_min_q, enc->rc_max_q);
}

/*
 * Back to the start of a stream when the OUTPUT queue restarts (see
 * rockchip_vpu2_h264_enc_reset_state() for why that is not init): the next
 * frame is a key frame and codes with the defaults, as MPP's first frame
 * does.
 */
void rockchip_vpu2_vp8_enc_reset_state(struct hantro_ctx *ctx)
{
	ctx->vp8_enc.frame_cnt = 0;
	ctx->vp8_enc.gop_counter = 0;
	ctx->vp8_enc.ref_valid = false;
	ctx->vp8_enc.counts_valid = false;
	ctx->vp8_enc.rc_active = false;
}

static int vp8e_alloc(struct hantro_dev *vpu, struct hantro_aux_buf *buf,
		      size_t size)
{
	buf->cpu = dma_alloc_coherent(vpu->dev, size, &buf->dma, GFP_KERNEL);
	if (!buf->cpu)
		return -ENOMEM;
	buf->size = size;
	memset(buf->cpu, 0, size);
	return 0;
}

static void vp8e_free(struct hantro_dev *vpu, struct hantro_aux_buf *buf)
{
	if (buf->cpu)
		dma_free_coherent(vpu->dev, buf->size, buf->cpu, buf->dma);
	buf->cpu = NULL;
}

void rockchip_vpu2_vp8_enc_exit(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_vp8_enc_hw_ctx *enc = &ctx->vp8_enc;

	vp8e_free(vpu, &enc->rec_buf[1]);
	vp8e_free(vpu, &enc->rec_buf[0]);
	vp8e_free(vpu, &enc->mv_out);
	vp8e_free(vpu, &enc->segment_map);
	vp8e_free(vpu, &enc->size_tbl);
	vp8e_free(vpu, &enc->prob_cnt);
	vp8e_free(vpu, &enc->prob_tbl);
}

int rockchip_vpu2_vp8_enc_init(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_vp8_enc_hw_ctx *enc = &ctx->vp8_enc;

	memset(enc, 0, sizeof(*enc));

	if (vp8e_alloc(vpu, &enc->prob_tbl, VP8E_PROB_TBL_SIZE) ||
	    vp8e_alloc(vpu, &enc->prob_cnt, VP8E_PROB_CNT_SIZE) ||
	    vp8e_alloc(vpu, &enc->size_tbl, VP8E_SIZE_TBL_SIZE) ||
	    vp8e_alloc(vpu, &enc->segment_map, VP8E_SEG_MAP_SIZE) ||
	    vp8e_alloc(vpu, &enc->mv_out, VP8E_MV_OUT_SIZE) ||
	    vp8e_alloc(vpu, &enc->rec_buf[0], VP8E_REC_SIZE) ||
	    vp8e_alloc(vpu, &enc->rec_buf[1], VP8E_REC_SIZE)) {
		rockchip_vpu2_vp8_enc_exit(ctx);
		return -ENOMEM;
	}

	return 0;
}
