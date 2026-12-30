// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip Video Decoder HEVC backend: slice segment header extension strip.
 *
 * The RKVDEC parses slice segment headers itself and cannot step over a
 * slice_segment_header_extension (H.265 7.3.6.1). Rockchip MPP
 * (hal_h265d_rkv.c, update_stream_buffer()) rewrites the stream before the
 * decode: in each slice segment it replaces the extension, from the
 * slice_segment_header_extension_length field to the end of the header's
 * byte_alignment(), with a fresh byte_alignment(), and gives the hardware a
 * PPS with slice_segment_header_extension_present_flag cleared.
 *
 * The V4L2 controls do not place the extension, so each slice segment header
 * is parsed here up to it, from the bitstream and the SPS, PPS, decode and
 * slice parameter controls. The two reference picture set sections are
 * skipped by their sizes in the slice parameters, which the backend already
 * hands the hardware as bit offsets.
 */

#include <linux/log2.h>
#include <linux/string.h>
#include <media/v4l2-ctrls.h>

#include "rkvdec-hevc-ext.h"

enum {
	HEVC_SLICE_B = 0,
	HEVC_SLICE_P = 1,
	HEVC_SLICE_I = 2,
};

#define HEVC_NAL_IDR_W_RADL	19
#define HEVC_NAL_IDR_N_LP	20
#define HEVC_NAL_BLA_W_LP	16
#define HEVC_NAL_RSV_IRAP_23	23
#define HEVC_NAL_SLICE_MAX	21	/* 22..31 are reserved VCL types */

/* An RBSP bit reader over the escaped NAL bytes, keeping raw positions. */
struct hevc_br {
	const u8 *p;
	u32 len;
	u32 pos;	/* raw byte of the next bit */
	u32 bit;	/* next bit in that byte, 0 = MSB */
	u32 zeros;	/* zero bytes just before pos */
	bool err;
};

static u32 br_bit(struct hevc_br *b)
{
	u32 v;

	if (b->err)
		return 0;
	if (!b->bit && b->zeros >= 2 && b->pos < b->len && b->p[b->pos] == 3) {
		b->pos++;
		b->zeros = 0;
	}
	if (b->pos >= b->len) {
		b->err = true;
		return 0;
	}
	v = (b->p[b->pos] >> (7 - b->bit)) & 1;
	if (++b->bit == 8) {
		b->zeros = b->p[b->pos] ? 0 : b->zeros + 1;
		b->bit = 0;
		b->pos++;
	}
	return v;
}

static u32 br_bits(struct hevc_br *b, u32 n)
{
	u32 v = 0;

	while (n--)
		v = (v << 1) | br_bit(b);
	return v;
}

static void br_skip(struct hevc_br *b, u32 n)
{
	while (n-- && !b->err)
		br_bit(b);
}

static u32 br_ue(struct hevc_br *b)
{
	u32 lz = 0;

	while (!br_bit(b)) {
		if (b->err || ++lz > 31) {
			b->err = true;
			return 0;
		}
	}
	return (lz ? br_bits(b, lz) : 0) + (1U << lz) - 1;
}

static s32 br_se(struct hevc_br *b)
{
	u32 k = br_ue(b);

	return (k & 1) ? (s32)((k + 1) / 2) : -(s32)(k / 2);
}

static void skip_pred_weight_table(struct hevc_br *b, bool chroma,
				   u32 n_l0, u32 n_l1, bool is_b)
{
	u32 list, i, j, n;
	u8 lw[16], cw[16];

	br_ue(b);			/* luma_log2_weight_denom */
	if (chroma)
		br_se(b);		/* delta_chroma_log2_weight_denom */

	for (list = 0; list < (is_b ? 2 : 1); list++) {
		n = list ? n_l1 : n_l0;
		for (i = 0; i < n; i++)
			lw[i] = br_bit(b);
		for (i = 0; i < n; i++)
			cw[i] = chroma ? br_bit(b) : 0;
		for (i = 0; i < n; i++) {
			if (lw[i]) {
				br_se(b);	/* delta_luma_weight */
				br_se(b);	/* luma_offset */
			}
			if (cw[i]) {
				for (j = 0; j < 2; j++) {
					br_se(b);	/* delta_chroma_weight */
					br_se(b);	/* delta_chroma_offset */
				}
			}
		}
	}
}

/*
 * Parse one slice segment header, the NAL header excluded, up to its
 * extension. On success *start is the raw bit position of
 * slice_segment_header_extension_length and *end the raw byte position of
 * the slice data, both from @p.
 */
static int find_header_ext(const u8 *p, u32 len, u32 nal_type,
			   const struct rkvdec_hevc_ext_params *e,
			   const struct v4l2_ctrl_hevc_slice_params *sl,
			   u32 *start, u32 *end)
{
	const struct v4l2_ctrl_hevc_sps *sps = e->sps;
	const struct v4l2_ctrl_hevc_pps *pps = e->pps;
	u64 sf = sps->flags, pf = pps->flags;
	struct hevc_br b = { .p = p, .len = len };
	u32 ctb_log2, ctbs, slice_type = HEVC_SLICE_I, i, n;
	u32 n_l0 = pps->num_ref_idx_l0_default_active_minus1 + 1;
	u32 n_l1 = pps->num_ref_idx_l1_default_active_minus1 + 1;
	u32 chroma = (sf & V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE) ?
		     0 : sps->chroma_format_idc;
	u32 total_curr = e->decode_params->num_poc_st_curr_before +
			 e->decode_params->num_poc_st_curr_after +
			 e->decode_params->num_poc_lt_curr;
	bool first, dependent = false, tmvp = false, sao_l = false, sao_c = false;
	bool dbk_off = !!(pf & V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER);

	first = br_bit(&b);
	if (nal_type >= HEVC_NAL_BLA_W_LP && nal_type <= HEVC_NAL_RSV_IRAP_23)
		br_bit(&b);		/* no_output_of_prior_pics_flag */
	br_ue(&b);			/* slice_pic_parameter_set_id */
	if (!first) {
		if (pf & V4L2_HEVC_PPS_FLAG_DEPENDENT_SLICE_SEGMENT_ENABLED)
			dependent = br_bit(&b);
		ctb_log2 = sps->log2_min_luma_coding_block_size_minus3 + 3 +
			   sps->log2_diff_max_min_luma_coding_block_size;
		ctbs = DIV_ROUND_UP(sps->pic_width_in_luma_samples,
				    1U << ctb_log2) *
		       DIV_ROUND_UP(sps->pic_height_in_luma_samples,
				    1U << ctb_log2);
		br_skip(&b, order_base_2(ctbs));	/* slice_segment_address */
	}

	if (!dependent) {
		br_skip(&b, pps->num_extra_slice_header_bits);
		slice_type = br_ue(&b);
		if (pf & V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT)
			br_bit(&b);		/* pic_output_flag */
		if (sf & V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE)
			br_skip(&b, 2);		/* colour_plane_id */
		if (nal_type != HEVC_NAL_IDR_W_RADL &&
		    nal_type != HEVC_NAL_IDR_N_LP) {
			br_skip(&b, sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
			if (!br_bit(&b))	/* short_term_ref_pic_set_sps_flag */
				br_skip(&b, sl->short_term_ref_pic_set_size);
			else if (sps->num_short_term_ref_pic_sets > 1)
				br_skip(&b, order_base_2(sps->num_short_term_ref_pic_sets));
			if (sf & V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT)
				br_skip(&b, sl->long_term_ref_pic_set_size);
			if (sf & V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED)
				tmvp = br_bit(&b);
		}
		if (sf & V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET) {
			sao_l = br_bit(&b);
			if (chroma)
				sao_c = br_bit(&b);
		}
		if (slice_type == HEVC_SLICE_P || slice_type == HEVC_SLICE_B) {
			bool is_b = slice_type == HEVC_SLICE_B, col_l0 = true;

			if (br_bit(&b)) {	/* num_ref_idx_active_override_flag */
				n_l0 = br_ue(&b) + 1;
				if (is_b)
					n_l1 = br_ue(&b) + 1;
			}
			if (n_l0 > 16 || n_l1 > 16)
				return -EINVAL;
			if ((pf & V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT) &&
			    total_curr > 1) {
				n = order_base_2(total_curr);
				if (br_bit(&b))
					br_skip(&b, n * n_l0);
				if (is_b && br_bit(&b))
					br_skip(&b, n * n_l1);
			}
			if (is_b)
				br_bit(&b);	/* mvd_l1_zero_flag */
			if (pf & V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT)
				br_bit(&b);	/* cabac_init_flag */
			if (tmvp) {
				if (is_b)
					col_l0 = br_bit(&b);
				if ((col_l0 && n_l0 > 1) || (!col_l0 && n_l1 > 1))
					br_ue(&b);	/* collocated_ref_idx */
			}
			if (((pf & V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED) && !is_b) ||
			    ((pf & V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED) && is_b))
				skip_pred_weight_table(&b, chroma, n_l0, n_l1, is_b);
			br_ue(&b);	/* five_minus_max_num_merge_cand */
		}
		br_se(&b);		/* slice_qp_delta */
		if (pf & V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT) {
			br_se(&b);
			br_se(&b);
		}
		if ((pf & V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED) &&
		    br_bit(&b)) {	/* deblocking_filter_override_flag */
			dbk_off = br_bit(&b);
			if (!dbk_off) {
				br_se(&b);
				br_se(&b);
			}
		}
		if ((pf & V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED) &&
		    (sao_l || sao_c || !dbk_off))
			br_bit(&b);
	}

	if (pf & (V4L2_HEVC_PPS_FLAG_TILES_ENABLED |
		  V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED)) {
		n = br_ue(&b);		/* num_entry_point_offsets */
		if (n) {
			u32 bits = br_ue(&b) + 1;

			if (bits > 32)
				return -EINVAL;
			for (i = 0; i < n && !b.err; i++)
				br_skip(&b, bits);
		}
	}

	*start = b.pos * 8 + b.bit;
	n = br_ue(&b);			/* slice_segment_header_extension_length */
	br_skip(&b, n * 8);
	if (!br_bit(&b))		/* alignment_bit_equal_to_one */
		return -EINVAL;
	while (b.bit && !b.err)
		if (br_bit(&b))
			return -EINVAL;
	if (b.err)
		return -EINVAL;
	*end = b.pos;
	return 0;
}

/*
 * Copy @len bytes of Annex B stream from @src to @dst (@cap bytes), with each
 * slice segment header extension replaced by a byte_alignment(). Returns the
 * length written, or a negative error if a header did not parse or the result
 * would not fit (the caller then decodes the stream as it came).
 */
int rkvdec_hevc_strip_header_ext(u8 *dst, u32 cap, const u8 *src, u32 len,
				 const struct rkvdec_hevc_ext_params *e)
{
	u32 in = 0, out = 0, i = 0, slice = 0;

	if (!e->num_slices)
		return -EINVAL;

	while (i + 3 <= len) {
		u32 nal, next, nal_type, start, end, sbyte, sbit;
		const struct v4l2_ctrl_hevc_slice_params *sl;
		u8 v;
		int ret;

		if (src[i] || src[i + 1] || src[i + 2] != 1) {
			i++;
			continue;
		}
		nal = i + 3;
		for (next = nal; next + 3 <= len; next++)
			if (!src[next] && !src[next + 1] && src[next + 2] == 1)
				break;
		if (next + 3 > len)
			next = len;
		i = next;
		if (nal + 2 >= next)
			continue;
		nal_type = (src[nal] >> 1) & 0x3f;
		if (nal_type > HEVC_NAL_SLICE_MAX)
			continue;

		sl = &e->slices[slice < e->num_slices ? slice : e->num_slices - 1];
		slice++;
		ret = find_header_ext(src + nal + 2, next - nal - 2, nal_type,
				      e, sl, &start, &end);
		if (ret)
			return ret;

		/* Everything up to the byte holding the extension's first bit. */
		sbyte = nal + 2 + start / 8;
		sbit = start % 8;
		if (out + (sbyte - in) + 2 > cap)
			return -ENOSPC;
		memcpy(dst + out, src + in, sbyte - in);
		out += sbyte - in;

		/* That byte ends the header with a fresh byte_alignment(). */
		v = sbit ? (src[sbyte] & (0xff00 >> sbit)) | (0x80 >> sbit) : 0x80;
		if (out >= 2 && !dst[out - 1] && !dst[out - 2] && v <= 3)
			dst[out++] = 3;	/* emulation_prevention_three_byte */
		dst[out++] = v;
		in = nal + 2 + end;
	}

	if (out + (len - in) > cap)
		return -ENOSPC;
	memcpy(dst + out, src + in, len - in);
	return out + len - in;
}
