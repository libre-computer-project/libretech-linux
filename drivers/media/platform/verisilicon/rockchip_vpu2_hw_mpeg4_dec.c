// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU2 MPEG-4 Part 2 decoder backend for Rockchip SoCs
 *
 * Copyright (C) 2026 Libre Computer Project
 *
 * Decodes one VOP per request (dec_mode 1), driven by the
 * V4L2_CID_STATELESS_MPEG4_* controls of our kernel's MPEG-4 uAPI.
 *
 * Register layout: Rockchip MPP mpp/hal/vpu/mpg4d/hal_m4vd_vdpu2_reg.h.
 * Register values: the same tree's hal_m4vd_vdpu2.c
 * (vdpu2_mpg4d_gen_regs() and vdpu2_mpg4d_setup_regs_by_syntax()), the
 * vendor userspace driver for this block. Each field below names the MPP
 * field it programs.
 *
 * Pictures with the short video header are baseline H.263 and use the
 * block's H.263 mode (dec_mode 2), programmed as MPP's
 * mpp/hal/vpu/h263d/hal_h263d_vdpu2.c does.
 *
 * Not supported, because MPP's HAL programs nothing for them and so no
 * register for them is known: S-VOPs (GMC / sprites), data partitioning
 * and reversible VLC. hantro_try_ctrl() refuses those streams.
 */

#include <linux/bitfield.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <media/v4l2-mem2mem.h>
#include "hantro.h"
#include "hantro_hw.h"

#define VDPU_SWREG(nr)			((nr) * 4)

#define VDPU_REG_QTABLE_BASE		VDPU_SWREG(61)	/* reg61_qtable_base */
#define VDPU_REG_DIR_MV_BASE		VDPU_SWREG(62)	/* reg62_directmv_base */
#define VDPU_REG_DEC_OUT_BASE		VDPU_SWREG(63)	/* reg63_cur_pic_base */
#define VDPU_REG_RLC_VLC_BASE		VDPU_SWREG(64)	/* reg64_input_stream_base */
#define VDPU_REG_REFER0_BASE		VDPU_SWREG(131)	/* forward reference */
#define VDPU_REG_REFER2_BASE		VDPU_SWREG(134)	/* backward reference */
#define VDPU_REG_REFER3_BASE		VDPU_SWREG(135)	/* backward reference */
#define VDPU_REG_REFER1_BASE		VDPU_SWREG(148)	/* forward reference */

/* SWREG(50) reg50_dec_ctrl */
#define VDPU_REG_FILTERING_DIS(v)	((v) ? BIT(8) : 0)	/* sw_dblk_flt_dis */

/* SWREG(51) reg51_stream_info */
#define VDPU_REG_INIT_QP(v)		FIELD_PREP(GENMASK(30, 25), (v))	/* sw_qp_init_val */
#define VDPU_REG_STREAM_LEN(v)		FIELD_PREP(GENMASK(23, 0), (v))	/* sw_stream_len */

/* SWREG(52) reg52_error_concealment */
#define VDPU_REG_APF_THRESHOLD(v)	FIELD_PREP(GENMASK(30, 17), (v))	/* sw_adv_pref_thrd */

/* SWREG(53) reg53_dec_mode */
#define VDPU_REG_DEC_MODE_MPEG4		1
#define VDPU_REG_DEC_MODE_H263		2

/* vop_time_increment_resolution of a short header picture, as MPP sets it */
#define H263_TIME_INCR_RESOLUTION	30000

/* SWREG(54) reg54_endian */
#define VDPU_REG_DEC_STRENDIAN_E	BIT(5)	/* sw_dec_strendian_e */
#define VDPU_REG_DEC_STRSWAP32_E	BIT(4)	/* sw_dec_strswap32_e */
#define VDPU_REG_DEC_OUTSWAP32_E	BIT(3)	/* sw_dec_out_wordsp */
#define VDPU_REG_DEC_INSWAP32_E		BIT(2)	/* sw_dec_in_wordsp */
#define VDPU_REG_DEC_OUT_ENDIAN		BIT(1)	/* sw_dec_out_endian */
#define VDPU_REG_DEC_IN_ENDIAN		BIT(0)	/* sw_dec_in_endian */

/* SWREG(56) reg56_axi_ctrl */
#define VDPU_REG_DEC_MAX_BURST(v)	FIELD_PREP(GENMASK(20, 16), (v))	/* sw_dec_max_burlen */

/* SWREG(57) reg57_enable_ctrl */
#define VDPU_REG_PIC_CODE_SEL		BIT(17)	/* sw_curpic_code_sel: interlaced */
#define VDPU_REG_PIC_TYPE_SEL1		BIT(15)	/* sw_pic_type_sel1: B */
#define VDPU_REG_PIC_TYPE_SEL0		BIT(14)	/* sw_pic_type_sel0: P or B */
#define VDPU_REG_DMMV_WR_E		BIT(10)	/* sw_dmmv_wr_en: store direct MVs */
#define VDPU_REG_DEC_CLK_GATE_E		BIT(4)	/* sw_dec_clkgate_en */
#define VDPU_REG_DEC_E			BIT(0)	/* sw_dec_st_work */

/* SWREG(59) reg59: prediction filter taps, 10-bit signed */
#define VDPU_REG_PFLT_SET0_TAP0(v)	FIELD_PREP(GENMASK(31, 22), (v) & 0x3ff)
#define VDPU_REG_PFLT_SET0_TAP1(v)	FIELD_PREP(GENMASK(21, 12), (v) & 0x3ff)
#define VDPU_REG_PFLT_SET0_TAP2(v)	FIELD_PREP(GENMASK(11, 2), (v) & 0x3ff)

/* SWREG(120) reg120 */
#define VDPU_REG_PIC_MB_WIDTH(v)	FIELD_PREP(GENMASK(31, 23), (v))	/* sw_pic_mb_width */
#define VDPU_REG_PIC_MB_HEIGHT_P(v)	FIELD_PREP(GENMASK(18, 11), (v))	/* sw_pic_mb_hight_p */
#define VDPU_REG_TOPFIELDFIRST_E	BIT(5)	/* sw_topfieldfirst_e */

/* SWREG(122) reg122 */
#define VDPU_REG_STRM_START_BIT(v)	FIELD_PREP(GENMASK(31, 26), (v))	/* sw_stream_start_word */
#define VDPU_REG_SYNC_MARKERS_E		BIT(25)	/* sw_sync_markers_en */
#define VDPU_REG_QUANT_TYPE_1_E		BIT(24)	/* sw_quant_type_1_en: MPEG quant */
#define VDPU_REG_INTRADC_VLC_THR(v)	FIELD_PREP(GENMASK(18, 16), (v))	/* sw_intradc_vlc_thr */
#define VDPU_REG_VOP_TIME_INCR(v)	FIELD_PREP(GENMASK(15, 0), (v))	/* sw_vop_time_incr */

/* SWREG(136) reg136 */
#define VDPU_REG_ALT_SCAN_FLAG_E	BIT(19)	/* sw_alt_scan_flag_e */
#define VDPU_REG_FCODE_FWD_HOR(v)	FIELD_PREP(GENMASK(18, 15), (v))	/* sw_hrz_bit_of_fwd_mv */
#define VDPU_REG_FCODE_FWD_VER(v)	FIELD_PREP(GENMASK(14, 11), (v))	/* sw_vrz_bit_of_fwd_mv */
#define VDPU_REG_FCODE_BWD_HOR(v)	FIELD_PREP(GENMASK(10, 7), (v))	/* sw_hrz_bit_of_bwd_mv */
#define VDPU_REG_FCODE_BWD_VER(v)	FIELD_PREP(GENMASK(6, 3), (v))	/* sw_vrz_bit_of_bwd_mv */
#define VDPU_REG_QUARTER_SAMPLE		BIT(2)	/* sw_fwd_mv_y_resolution */
#define VDPU_REG_ROUNDING		BIT(1)	/* sw_rounding */
#define VDPU_REG_PREV_PIC_TYPE(v)	((v) & BIT(0))	/* sw_prev_pic_type */

/* SWREG(137..139): B-VOP direct mode TRB/TRD ratios, Q27 */
#define VDPU_REG_TRB_PER_TRD(v)		FIELD_PREP(GENMASK(26, 0), (v))

/* SWREG(153) reg153 */
#define VDPU_REG_PRED_BC_TAP_0_3(v)	FIELD_PREP(GENMASK(31, 22), (v) & 0x3ff)

/* vdpu2_mpg4d_setup_regs_by_syntax(), case MPEG4_B_VOP */
static void rockchip_vpu2_mpeg4_dec_set_direct(struct hantro_dev *vpu,
					       const struct v4l2_ctrl_mpeg4_picture *pic)
{
	u64 trb = pic->trb, trd = pic->trd;

	vdpu_write_relaxed(vpu, VDPU_REG_TRB_PER_TRD(div64_u64((trb << 27) + (trd - 1), trd)),
			   VDPU_SWREG(137));
	vdpu_write_relaxed(vpu, VDPU_REG_TRB_PER_TRD(div64_u64(((2 * trb - 1) << 27) +
							       2 * (trd - 1), 2 * trd - 1)),
			   VDPU_SWREG(138));
	vdpu_write_relaxed(vpu, VDPU_REG_TRB_PER_TRD(div64_u64(((2 * trb + 1) << 27) +
							       2 * trd, 2 * trd + 1)),
			   VDPU_SWREG(139));
}

/*
 * Video packets this block decodes wrong are mended in a copy of the stream
 * (hantro_mpeg4_dec_fix_packets()): empty packets in a B-VOP are cut out,
 * and when the picture has a power-of-two number of macroblocks each
 * packet's macroblock_number is widened by one bit. The copy keeps the
 * bytes before the first packet header, so the header offsets hold. A
 * widened packet grows by at most one byte and is at least three, so the
 * copy is sized at half again the payload. Without a kernel mapping, or if
 * the copy buffer cannot be had, the stream is decoded as it is.
 */
static void rockchip_vpu2_mpeg4_dec_fix(struct hantro_ctx *ctx,
					struct vb2_v4l2_buffer *src_buf,
					const struct v4l2_ctrl_mpeg4_picture *pic,
					unsigned int mb_count, bool strip_empty,
					bool widen, dma_addr_t *src, u32 *payload)
{
	struct hantro_mpeg4_dec_hw_ctx *m4 = &ctx->mpeg4_dec;
	struct hantro_dev *vpu = ctx->dev;
	const u8 *vaddr = vb2_plane_vaddr(&src_buf->vb2_buf, 0);
	size_t need = (size_t)*payload + *payload / 2 + 16;
	size_t n;

	if (!vaddr)
		return;
	if (m4->strm.size < need) {
		size_t size = max_t(size_t, need,
				    ctx->src_fmt.plane_fmt[0].sizeimage);
		dma_addr_t dma;
		void *cpu = dma_alloc_coherent(vpu->dev, size, &dma, GFP_KERNEL);

		if (!cpu)
			return;
		if (m4->strm.cpu)
			dma_free_coherent(vpu->dev, m4->strm.size, m4->strm.cpu,
					  m4->strm.dma);
		m4->strm.cpu = cpu;
		m4->strm.dma = dma;
		m4->strm.size = size;
	}
	n = hantro_mpeg4_dec_fix_packets(m4->strm.cpu, m4->strm.size, vaddr,
					 *payload,
					 DIV_ROUND_UP(pic->vop_header_size_bits, 8),
					 mb_count, strip_empty, widen);
	if (!n)
		return;
	*src = m4->strm.dma;
	*payload = n;
}

int rockchip_vpu2_mpeg4_dec_run(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_mpeg4_dec_hw_ctx *m4 = &ctx->mpeg4_dec;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	const struct v4l2_ctrl_mpeg4_sequence *seq;
	const struct v4l2_ctrl_mpeg4_picture *pic;
	const struct v4l2_ctrl_mpeg4_quantisation *quant;
	dma_addr_t cur, fwd, bwd, src;
	u32 payload, skip, reg;
	unsigned int mb_count;
	bool b_vop, p_vop, h263, widen;

	src_buf = hantro_get_src_buf(ctx);
	dst_buf = hantro_get_dst_buf(ctx);

	hantro_start_prepare_run(ctx);

	seq = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_MPEG4_SEQUENCE);
	pic = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_MPEG4_PICTURE);
	quant = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_MPEG4_QUANTISATION);

	b_vop = pic->vop_coding_type == V4L2_MPEG4_VOP_CODING_TYPE_B;
	p_vop = pic->vop_coding_type == V4L2_MPEG4_VOP_CODING_TYPE_P;
	h263 = seq->flags & V4L2_MPEG4_SEQ_FLAG_SHORT_VIDEO_HEADER;

	/*
	 * The buffer starts at the vop_start_code and the macroblock data at
	 * vop_header_size_bits. The stream base must be 64-bit aligned, so
	 * skip whole 8-byte words and give the rest as a start bit.
	 */
	payload = vb2_get_plane_payload(&src_buf->vb2_buf, 0);
	skip = (pic->vop_header_size_bits >> 3) & ~7u;
	if (skip >= payload ||
	    MB_WIDTH(seq->video_object_layer_width) != MB_WIDTH(ctx->dst_fmt.width) ||
	    MB_HEIGHT(seq->video_object_layer_height) != MB_HEIGHT(ctx->dst_fmt.height) ||
	    (b_vop && (h263 || !pic->trb || pic->trb >= pic->trd))) {
		hantro_abort_prepare_run(ctx);
		return -EINVAL;
	}

	src = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	mb_count = MB_WIDTH(seq->video_object_layer_width) *
		   MB_HEIGHT(seq->video_object_layer_height);
	widen = !h263 && mb_count > 1 && is_power_of_2(mb_count);
	if ((b_vop || widen) && !(seq->flags & V4L2_MPEG4_SEQ_FLAG_RESYNC_MARKER_DISABLE))
		rockchip_vpu2_mpeg4_dec_fix(ctx, src_buf, pic, mb_count, b_vop, widen,
					    &src, &payload);

	/* gen_regs(): the fixed configuration */
	vdpu_write_relaxed(vpu, VDPU_REG_FILTERING_DIS(1), VDPU_SWREG(50));
	vdpu_write_relaxed(vpu, VDPU_REG_INIT_QP(pic->vop_quant) |
			   VDPU_REG_STREAM_LEN(payload - skip), VDPU_SWREG(51));
	vdpu_write_relaxed(vpu, VDPU_REG_APF_THRESHOLD(1), VDPU_SWREG(52));
	vdpu_write_relaxed(vpu, h263 ? VDPU_REG_DEC_MODE_H263 : VDPU_REG_DEC_MODE_MPEG4,
			   VDPU_SWREG(53));
	vdpu_write_relaxed(vpu, VDPU_REG_DEC_STRENDIAN_E | VDPU_REG_DEC_STRSWAP32_E |
			   VDPU_REG_DEC_OUTSWAP32_E | VDPU_REG_DEC_INSWAP32_E |
			   VDPU_REG_DEC_OUT_ENDIAN | VDPU_REG_DEC_IN_ENDIAN,
			   VDPU_SWREG(54));
	vdpu_write_relaxed(vpu, VDPU_REG_DEC_MAX_BURST(16), VDPU_SWREG(56));
	vdpu_write_relaxed(vpu, VDPU_REG_PFLT_SET0_TAP0(-1) |
			   VDPU_REG_PFLT_SET0_TAP1(3) |
			   VDPU_REG_PFLT_SET0_TAP2(-6), VDPU_SWREG(59));
	vdpu_write_relaxed(vpu, VDPU_REG_PRED_BC_TAP_0_3(20), VDPU_SWREG(153));

	/*
	 * MPP also sets sw_timeout_sts_en; it stays clear here, as for every
	 * VDPU2 codec in this driver (see rockchip_vpu2_vdpu_irq()).
	 */
	reg = VDPU_REG_DEC_CLK_GATE_E;
	if (b_vop)
		reg |= VDPU_REG_PIC_TYPE_SEL1 | VDPU_REG_PIC_TYPE_SEL0;
	else if (p_vop)
		reg |= VDPU_REG_PIC_TYPE_SEL0 | (h263 ? 0 : VDPU_REG_DMMV_WR_E);
	if (seq->flags & V4L2_MPEG4_SEQ_FLAG_INTERLACED)
		reg |= VDPU_REG_PIC_CODE_SEL;
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(57));

	reg = VDPU_REG_PIC_MB_WIDTH(MB_WIDTH(ctx->dst_fmt.width)) |
	      VDPU_REG_PIC_MB_HEIGHT_P(MB_HEIGHT(ctx->dst_fmt.height));
	if ((seq->flags & V4L2_MPEG4_SEQ_FLAG_INTERLACED) &&
	    (pic->flags & V4L2_MPEG4_PIC_FLAG_TOP_FIELD_FIRST))
		reg |= VDPU_REG_TOPFIELDFIRST_E;
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(120));

	reg = VDPU_REG_STRM_START_BIT(pic->vop_header_size_bits & 0x3f) |
	      VDPU_REG_SYNC_MARKERS_E |
	      VDPU_REG_VOP_TIME_INCR(h263 ? H263_TIME_INCR_RESOLUTION :
				     seq->vop_time_increment_resolution);
	if (!h263)
		reg |= VDPU_REG_INTRADC_VLC_THR(pic->intra_dc_vlc_thr);
	if (!h263 && (seq->flags & V4L2_MPEG4_SEQ_FLAG_QUANT_TYPE))
		reg |= VDPU_REG_QUANT_TYPE_1_E;
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(122));

	/*
	 * MPP programs only sw_alt_scan_flag_e, not reg120's sw_alt_scan_e
	 * ("According to C Model, just sw_alt_scan_flag_e is set").
	 */
	reg = 0;
	if (!h263 && (pic->flags & V4L2_MPEG4_PIC_FLAG_ALTERNATE_VERTICAL_SCAN))
		reg |= VDPU_REG_ALT_SCAN_FLAG_E;
	if (!h263 && (seq->flags & V4L2_MPEG4_SEQ_FLAG_QUARTER_SAMPLE))
		reg |= VDPU_REG_QUARTER_SAMPLE;
	if (h263) {
		/* baseline H.263: one MV range, no rounding control */
		reg |= VDPU_REG_FCODE_FWD_HOR(1) | VDPU_REG_FCODE_FWD_VER(1);
	} else if (b_vop) {
		/* B-VOPs have no rounding type; MPP clears it */
		reg |= VDPU_REG_FCODE_FWD_HOR(pic->vop_fcode_forward) |
		       VDPU_REG_FCODE_FWD_VER(pic->vop_fcode_forward) |
		       VDPU_REG_FCODE_BWD_HOR(pic->vop_fcode_backward) |
		       VDPU_REG_FCODE_BWD_VER(pic->vop_fcode_backward) |
		       VDPU_REG_PREV_PIC_TYPE(pic->backward_ref_vop_coding_type);
	} else {
		reg |= VDPU_REG_FCODE_FWD_HOR(p_vop ? pic->vop_fcode_forward : 1) |
		       VDPU_REG_FCODE_FWD_VER(p_vop ? pic->vop_fcode_forward : 1);
		if (pic->flags & V4L2_MPEG4_PIC_FLAG_ROUNDING_TYPE)
			reg |= VDPU_REG_ROUNDING;
	}
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(136));

	if (b_vop)
		rockchip_vpu2_mpeg4_dec_set_direct(vpu, pic);

	hantro_mpeg4_dec_copy_qtable(m4->qtable.cpu, quant);
	vdpu_write_relaxed(vpu, m4->qtable.dma, VDPU_REG_QTABLE_BASE);
	vdpu_write_relaxed(vpu, m4->mv.dma, VDPU_REG_DIR_MV_BASE);

	vdpu_write_relaxed(vpu, src + skip, VDPU_REG_RLC_VLC_BASE);

	cur = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	vdpu_write_relaxed(vpu, cur, VDPU_REG_DEC_OUT_BASE);

	/* A missing reference decodes from the current buffer, as in MPP. */
	fwd = (b_vop || p_vop) ? hantro_get_ref(ctx, pic->forward_ref_ts) : 0;
	bwd = b_vop ? hantro_get_ref(ctx, pic->backward_ref_ts) : 0;
	if (!fwd)
		fwd = cur;
	if (!bwd)
		bwd = cur;
	vdpu_write_relaxed(vpu, fwd, VDPU_REG_REFER0_BASE);
	vdpu_write_relaxed(vpu, fwd, VDPU_REG_REFER1_BASE);
	vdpu_write_relaxed(vpu, bwd, VDPU_REG_REFER2_BASE);
	vdpu_write_relaxed(vpu, bwd, VDPU_REG_REFER3_BASE);

	/* Kick the watchdog and start decoding */
	hantro_end_prepare_run(ctx);

	reg = vdpu_read(vpu, VDPU_SWREG(57)) | VDPU_REG_DEC_E;
	vdpu_write(vpu, reg, VDPU_SWREG(57));

	return 0;
}
