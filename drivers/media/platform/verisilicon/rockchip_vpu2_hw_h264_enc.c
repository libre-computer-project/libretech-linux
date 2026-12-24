// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU codec driver
 *
 * Copyright (C) 2024 Libre Computer
 *
 * H.264 encoder support for VEPU2 (Hantro H1-compatible encoder).
 *
 * The VEPU2 hardware supports H.264 Baseline and Main profile encoding.
 * It handles transform, quantization, entropy coding (CAVLC/CABAC),
 * intra prediction, inter prediction with 1 reference frame,
 * and in-loop deblocking filter.
 *
 * This is a stateful encoder -- the driver manages reference frame
 * buffers and frame numbering internally. Userspace submits raw
 * YUV frames and receives H.264 elementary stream output (byte stream
 * format with Annex B start codes).
 *
 * The encoder generates slice NALUs only. SPS and PPS NALUs are
 * prepended by the driver at stream start and at each IDR frame.
 * Userspace receives a complete H.264 byte stream (Annex B format).
 *
 * Profile support:
 *  - Baseline: CAVLC entropy coding, no CABAC, no B-frames
 *  - Main: CABAC entropy coding, in-loop deblocking, no B-frames
 *
 * V4L2 controls wired:
 *  - V4L2_CID_MPEG_VIDEO_H264_PROFILE: Baseline or Main
 *  - V4L2_CID_MPEG_VIDEO_H264_LEVEL: 1.0 to 4.1
 *  - V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP: QP for I-frames (0-51)
 *  - V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP: QP for P-frames (0-51)
 *  - V4L2_CID_MPEG_VIDEO_GOP_SIZE: IDR interval (0=all-intra)
 *  - V4L2_CID_MPEG_VIDEO_BITRATE: Target bitrate for CBR rate control
 *  - V4L2_CID_MPEG_VIDEO_BITRATE_MODE: CBR or CQ (constant quality / CQP)
 *
 * Rate control:
 *  - CQ mode: fixed QP per frame, no checkpoints, no QP adaptation.
 *  - CBR mode (the default): the driver sets each frame's QP between
 *    frames, from each P-frame's bits against its budget less the bits
 *    overspent so far (done()). The rate it holds is bitrate / 30 fps a
 *    frame; at QP 51 a frame cannot be made smaller, so a target under
 *    what QP 51 gives is not reached.
 *
 * The block's own in-frame (checkpoint) rate control stays off in every
 * mode: see the QP_VAL write in set_params().
 *
 * Selecting the mode is what BITRATE_MODE is for. Before it existed the choice
 * was made by `bitrate > 0`, and BITRATE is registered with .min = 10000, so
 * that test could never be false and the CQP path was unreachable dead code.
 *
 * Limitations:
 *  - Single reference frame (no B-frames)
 *  - Baseline or Main profile only (no High profile 8x8 transform)
 *  - Maximum encode resolution: 1920x1088 (FHD)
 */

#include <linux/types.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/swab.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>

#include "hantro.h"
#include "hantro_hw.h"
#include "hantro_v4l2.h"
#include "rockchip_vpu2_regs.h"
#include "rockchip_vpu2_h264_enc_cabac.h"

/*
 * CABAC context table for H.264 encoding, read by the VEPU2 at
 * VEPU_REG_ADDR_CABAC_TBL in a CABAC (Main profile) encode.
 *
 * The hardware picks the slice's initial context states from this table
 * itself, by slice QP and slice type, so it holds every QP: 52 QPs, each
 * an intra and an inter row of 464 bytes (460 contexts used). Each byte is
 * the H.264 9.3.1.1 initial state for (m, n) at that QP:
 *	preCtxState = Clip3(1, 126, ((m * QP) >> 4) + n)
 *	byte = preCtxState <= 63 ? (63 - preCtxState) << 1	(valMPS 0)
 *				 : ((preCtxState - 64) << 1) | 1	(valMPS 1)
 * and the bytes go to memory with each 8-byte group reversed, the order
 * the VEPU2 reads its tables in. The intra row uses the I-slice (m, n)
 * values, the inter row those of the cabac_init_idc the slices signal.
 */
#define CABAC_TABLE_ROW		464
#define CABAC_TABLE_QPS		52
#define CABAC_INIT_TABLE_SIZE	(CABAC_TABLE_QPS * 2 * CABAC_TABLE_ROW)

static u8 h264_cabac_state(const s8 mn[2], int qp)
{
	int s = clamp(((mn[0] * qp) >> 4) + mn[1], 1, 126);

	return s <= 63 ? (63 - s) << 1 : ((s - 64) << 1) | 1;
}

static void rockchip_vpu2_h264_enc_fill_cabac(u8 *tbl, unsigned int idc)
{
	int qp, i;
	size_t k;

	memset(tbl, 0, CABAC_INIT_TABLE_SIZE);
	for (qp = 0; qp < CABAC_TABLE_QPS; qp++) {
		u8 *intra = tbl + qp * 2 * CABAC_TABLE_ROW;
		u8 *inter = intra + CABAC_TABLE_ROW;

		for (i = 0; i < VEPU2_H264_CABAC_CTX; i++) {
			intra[i] = h264_cabac_state(vepu2_h264_cabac_init_i[i], qp);
			inter[i] = h264_cabac_state(vepu2_h264_cabac_init_pb[idc][i], qp);
		}
	}
	/* reverse each 8-byte group */
	for (k = 0; k < CABAC_INIT_TABLE_SIZE; k += 8) {
		u64 *p = (u64 *)(tbl + k);

		*p = swab64(*p);
	}
}

/*
 * Upper bound on the bytes this driver writes ahead of the hardware's slice
 * data: SPS (13) + PPS (8) + padding to the 8-byte output-address grain + the
 * slice start code. 64 leaves room for a cropped SPS and keeps the buffer-size
 * check ahead of the writes.
 */
#define H264_HDR_RESERVE	64

/*
 * VEPU_REG_FRAME_NUM is a 16-bit field and the block emits frame_num into the
 * slice header at that full width, so the SPS must declare
 * log2_max_frame_num = 16. Measured: with the SPS declaring 4 (the natural
 * choice, and what this driver used to write), every slice-header field after
 * frame_num is parsed 12 bits early and the first macroblock decodes as
 * garbage -- ffmpeg reports "error while decoding MB 0 0". Only the parameter
 * set was ever wrong; the hardware's slice bytes are correct.
 */
#define H264_LOG2_MAX_FRAME_NUM_MINUS4	12
#define H264_MAX_FRAME_NUM_MASK		0xffff

/*
 * Default frame rate for rate control calculations when the actual
 * frame rate is not available. 30 fps is a common default.
 */
#define DEFAULT_FPS		30

/* QP bounds for the per-frame rate controller. */
#define RC_QP_MIN		10
#define RC_QP_MAX		51


/*
 * Per-context state for the H.264 encoder.
 * Allocated in init, freed in exit.
 */
struct rockchip_vpu2_h264_enc_ctx {
	/* DMA buffer for CABAC probability table */
	struct hantro_aux_buf cabac_tbl;

	/*
	 * DMA buffers for reconstructed reference frames (double-buffered).
	 * rec_buf[0] and rec_buf[1] alternate as the current reconstruction
	 * target and the previous frame reference. This avoids the need
	 * for a frame copy between encodes.
	 */
	struct hantro_aux_buf rec_buf[2];
	int rec_cur;		/* index of current reconstruction buffer */

	/* DMA buffer for MV output (optional, for debugging) */
	struct hantro_aux_buf mv_out_buf;

	/* Encoder state tracking */
	u32 frame_num;		/* H.264 frame_num for slice header */
	u32 idr_pic_id;		/* alternates 0/1 between IDRs */
	bool is_idr;		/* current frame is IDR */
	u32 gop_counter;	/* frames since last IDR */

	/*
	 * Rate control state: done() steps qp_adj from each frame's bit
	 * count against the per-frame budget, and set_params() applies it
	 * to the next frame's QP.
	 */
	u32 prev_frame_bits;	/* bits produced by previous frame */
	s32 qp_adj;		/* accumulated QP adjustment from RC */

	/*
	 * The rate-control mode the frame now in the hardware was programmed
	 * with, latched by set_params() and read back by done().
	 *
	 * BITRATE_MODE is runtime-settable, so done() must not re-read it: it
	 * would otherwise integrate the just-finished frame against whatever
	 * mode userspace happens to have selected by the time the IRQ lands.
	 * A single stored decision per frame is what keeps set_params() and
	 * done() from disagreeing about which controller is running.
	 */
	bool rc_cbr;

	/*
	 * The target bitrate the frame now in the hardware was programmed
	 * with, latched by set_params() for the same reason as rc_cbr above.
	 * BITRATE is runtime-settable too, so a done() that re-read it would
	 * score the just-finished frame against a target it was not encoded
	 * under: an S_EXT_CTRLS that RAISES BITRATE between run() and the
	 * completion IRQ reads as "under budget" and wrongly LOWERS QP.
	 */
	s32 rc_bitrate;

	/*
	 * The base QP (I_FRAME_QP or P_FRAME_QP) the frame now in the
	 * hardware started from, latched with rc_bitrate: done() bounds
	 * qp_adj so base + qp_adj stays inside [RC_QP_MIN, RC_QP_MAX].
	 */
	s32 rc_base_qp;

	/* Whether the frame now in the hardware is intra, latched likewise. */
	bool rc_intra;

	/*
	 * Bits spent minus bits budgeted since the controller started,
	 * bounded to one window either way. A P-frame's target is the
	 * per-frame budget less this balance spread over the window, so an
	 * I-frame's excess, and any steady drift, is paid back.
	 */
	s64 rc_balance;

	/* Header size (SPS+PPS) prepended to current frame's output */
	u32 hdr_bytes;
};

/*
 * The VEPU2 H.264 encoder context is stored in the codec union
 * inside hantro_ctx. Since the upstream struct doesn't have an
 * h264_enc member yet, we store our context pointer in the h264_dec
 * union slot's priv field since encode and decode are mutually
 * exclusive per context instance.
 *
 * TODO: Add a proper h264_enc field to the codec union in hantro_ctx.
 */

static struct rockchip_vpu2_h264_enc_ctx *
get_h264_enc_ctx(struct hantro_ctx *ctx)
{
	return (struct rockchip_vpu2_h264_enc_ctx *)ctx->h264_dec.priv.cpu;
}

/*
 * Everything one frame's registers depend on that is not a format or a
 * table: the stateful encoder fills it from its own sequencing and rate
 * control, the stateless one from the encode core's active state. Both then
 * program the block through the same functions, so the two paths differ only
 * in where these values come from.
 */
struct vepu2_h264_frame {
	bool intra;
	bool cabac;
	bool constrained_intra;
	u32 qp;			/* the frame's QP (LUMA_INIT_QP) */
	u32 pps_init_qp;	/* 26 + pic_init_qp_minus26 of the PPS in use */
	u32 pps_id;
	u32 cabac_init_idc;
	u32 deblock_mode;	/* disable_deblocking_filter_idc */
	s32 alpha_div2;
	s32 beta_div2;
	s32 chroma_qp_offset;
	u32 idr_pic_id;
	u32 frame_num;

	dma_addr_t rec;		/* reconstruction written by this frame */
	dma_addr_t ref;		/* reference read by a P frame */
	u32 rec_luma_size;	/* chroma follows the luma at this offset */
	dma_addr_t mv_out;
	dma_addr_t cabac_tbl;

	dma_addr_t out;		/* CAPTURE plane 0 */
	u32 out_size;
	u32 hdr_size;		/* bytes the CPU wrote ahead of the slice */
};

/*
 * Read a scalar V4L2 control value. Returns the control's current
 * 32-bit value, or the provided default if the control is not found.
 */
static s32 h264_enc_get_ctrl_val(struct hantro_ctx *ctx, u32 id, s32 defval)
{
	struct v4l2_ctrl *ctrl;

	ctrl = v4l2_ctrl_find(&ctx->ctrl_handler, id);
	if (!ctrl)
		return defval;
	return v4l2_ctrl_g_ctrl(ctrl);
}

/*
 * The VEPU2's two DMV penalty tables (128 entries each, 4 per 32-bit
 * word) hold the motion-vector-difference COST IN BITS, independent of
 * QP; the hardware weights them by QP itself. The integer-pixel table
 * is |mvd| itself, the quarter-pixel one the length of mvd's se(v)
 * Exp-Golomb code (2 * floor(log2(2|v|)) + 1 bits, 1 for 0), clamped
 * to the 8-bit field. Within each word entry 4k sits in the TOP byte
 * and entry 4k+3 in the bottom one.
 *
 * These used to be lambda(QP) * bits with lambda = 0.85 * 2^((QP-12)/3)
 * (the mode-decision lambda, not a SAD one), packed in the opposite
 * byte order: above QP ~35 every entry saturated at 255, the encoder
 * stopped choosing motion, and the bitrate rose with QP -- on ROC-
 * RK3328-CC at 1280x720, CQ 35/40/45/51 gave 2714/3190/3830/4233 kb/s.
 */
/*
 * Mode-decision penalties indexed by the frame QP, from Rockchip MPP
 * mpp/hal/vpu/h264e/hal_h264e_vpu_tbl.c (h264_diff_mv_penalty,
 * h264_diff_mv_penalty4p, h264_intra16_favor, h264_inter_favor,
 * h264_skip_sad_penalty), which hal_h264e_vepu2_v2.c programs per frame from
 * the frame's initial QP. Fixed penalties make the coarse-QP end wrong: with
 * the 4MV penalty at 0, 8x8 vectors stay free while the residual shrinks.
 */
static const u16 h264_diff_mv_penalty[52] = {
	2, 2, 3, 3, 3, 4, 4, 4, 5, 6,
	6, 7, 8, 9, 10, 11, 13, 14, 16, 18,
	20, 23, 26, 29, 32, 36, 40, 45, 51, 57,
	64, 72, 81, 91, 102, 114, 128, 144, 161, 181,
	203, 228, 256, 287, 323, 362, 406, 456, 512, 575,
	645, 724
};

static const u16 h264_diff_mv_penalty4p[52] = {
	2, 2, 2, 3, 3, 3, 4, 4, 5, 5,
	6, 7, 8, 9, 10, 11, 12, 14, 16, 17,
	20, 22, 25, 28, 31, 35, 39, 44, 49, 55,
	62, 70, 78, 88, 98, 110, 124, 139, 156, 175,
	197, 221, 248, 278, 312, 351, 394, 442, 496, 557,
	625, 701
};

static const u16 h264_intra16_favor[52] = {
	24, 24, 24, 26, 27, 30, 32, 35, 39, 43, 48, 53, 58, 64, 71, 78,
	85, 93, 102, 111, 121, 131, 142, 154, 167, 180, 195, 211, 229,
	248, 271, 296, 326, 361, 404, 457, 523, 607, 714, 852, 1034,
	1272, 1588, 2008, 2568, 3318, 4323, 5672, 7486, 9928, 13216,
	17648
};

static const u16 h264_inter_favor[52] = {
	0, 0, 0, 0, 0, 0, 45, 48, 51, 53, 55, 60, 62, 67, 69, 72,
	78, 84, 90, 96, 110, 120, 135, 152, 170, 189, 210, 235, 265,
	297, 335, 376, 420, 470, 522, 572, 620, 670, 724, 770, 820,
	867, 915, 970, 1020, 1076, 1132, 1180, 1230, 1275, 1320, 1370
};

static const u8 h264_skip_sad_penalty[52] = {
	255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 233, 205, 182, 163,
	146, 132, 120, 109, 100, 92, 84, 78, 71, 66, 61, 56, 52, 48,
	44, 41, 38, 35, 32, 30, 27, 25, 23, 21, 19, 17, 15, 14,
	12, 11, 9, 8, 7, 5, 4, 3, 2, 1
};

static u8 dmv_penalty_ipel(int mvd)
{
	return min(abs(mvd), 255);
}

static u8 dmv_penalty_qpel(int mvd)
{
	int v = abs(mvd);

	return v ? min(2 * ilog2(2 * v) + 1, 255) : 1;
}

static void rockchip_vpu2_h264_enc_set_src_img(struct hantro_dev *vpu,
					       struct hantro_ctx *ctx)
{
	u32 overfill_r, overfill_b;
	u32 reg;

	/*
	 * The format width and height are already macroblock aligned
	 * by .vidioc_s_fmt_vid_cap_mplane() callback. Destination
	 * format width and height can be further modified by
	 * .vidioc_s_selection(), and the width is 4-aligned.
	 */
	overfill_r = ctx->src_fmt.width - ctx->dst_fmt.width;
	overfill_b = ctx->src_fmt.height - ctx->dst_fmt.height;

	/* Input luma row length (bytes per row) */
	reg = VEPU_REG_IN_IMG_CTRL_ROW_LEN(ctx->src_fmt.width);
	vepu_write_relaxed(vpu, reg, VEPU_REG_INPUT_LUMA_INFO);

	/*
	 * Overfill and stream start offset.
	 * Stream start offset = 0 (no pre-existing header bits).
	 * Skip macroblock penalty = 0 (let mode decision handle it).
	 */
	reg = VEPU_REG_STREAM_START_OFFSET(0) |
	      VEPU_REG_SKIP_MACROBLOCK_PENALTY(0) |
	      VEPU_REG_IN_IMG_CTRL_OVRFLR_D4(overfill_r / 4) |
	      VEPU_REG_IN_IMG_CTRL_OVRFLB(overfill_b);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_OVER_FILL_STRM_OFFSET);

	/*
	 * ENC_CTRL1 (0x128): MAD threshold and input format.
	 *
	 * MAD threshold: Used by the rate controller to detect scene
	 * changes. A macroblock with MAD above this threshold is
	 * considered a significant change. Value 0x3f = maximum
	 * threshold (least sensitive). For CBR mode, lower values
	 * make the RC react more aggressively to motion.
	 *
	 * Input format: From the encoder format descriptor.
	 */
	reg = VEPU_REG_MAD_THRESHOLD(0x3f) |
	      VEPU_REG_IN_IMG_CTRL_FMT(ctx->vpu_src_fmt->enc_fmt);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL1);
}

static void rockchip_vpu2_h264_enc_set_buffers(struct hantro_dev *vpu,
					       struct hantro_ctx *ctx,
					       struct vb2_buffer *src_buf,
					       const struct vepu2_h264_frame *f)
{
	struct v4l2_pix_format_mplane *pix_fmt = &ctx->src_fmt;
	dma_addr_t src[3];

	/*
	 * Output bitstream buffer, past the header block the CPU wrote.
	 *
	 * VEPU_REG_ADDR_OUTPUT_STREAM ignores its low 3 bits (measured on
	 * RK3399: an unaligned address rounds DOWN and the block overwrites
	 * the end of the header), so hdr_size is a multiple of 8.
	 *
	 * In H.264 mode the limit counts 64-bit words, not bytes (MPP's
	 * setup_output_packet(): size >> 3, rounded down to 8 words). A byte
	 * count let the block write up to 8x past the buffer: no BUFFER_FULL,
	 * an IOMMU write fault past the CAPTURE buffer and an encoder wedged
	 * until reboot.
	 */
	vepu_write_relaxed(vpu, f->out + f->hdr_size,
			   VEPU_REG_ADDR_OUTPUT_STREAM);
	vepu_write_relaxed(vpu, ((f->out_size - f->hdr_size) >> 3) & ~7u,
			   VEPU_REG_STR_BUF_LIMIT);

	/* Input YUV planes */
	if (pix_fmt->num_planes == 1) {
		src[0] = vb2_dma_contig_plane_dma_addr(src_buf, 0);
		vepu_write_relaxed(vpu, src[0], VEPU_REG_ADDR_IN_PLANE_0);
		/* one-buffer NV12: the CbCr rows follow the luma's */
		if (ctx->vpu_src_fmt->enc_fmt == ROCKCHIP_VPU_ENC_FMT_YUV420SP)
			vepu_write_relaxed(vpu, src[0] + pix_fmt->plane_fmt[0].bytesperline *
					   pix_fmt->height, VEPU_REG_ADDR_IN_PLANE_1);
	} else if (pix_fmt->num_planes == 2) {
		src[0] = vb2_dma_contig_plane_dma_addr(src_buf, 0);
		src[1] = vb2_dma_contig_plane_dma_addr(src_buf, 1);
		vepu_write_relaxed(vpu, src[0], VEPU_REG_ADDR_IN_PLANE_0);
		vepu_write_relaxed(vpu, src[1], VEPU_REG_ADDR_IN_PLANE_1);
	} else {
		src[0] = vb2_dma_contig_plane_dma_addr(src_buf, 0);
		src[1] = vb2_dma_contig_plane_dma_addr(src_buf, 1);
		src[2] = vb2_dma_contig_plane_dma_addr(src_buf, 2);
		vepu_write_relaxed(vpu, src[0], VEPU_REG_ADDR_IN_PLANE_0);
		vepu_write_relaxed(vpu, src[1], VEPU_REG_ADDR_IN_PLANE_1);
		vepu_write_relaxed(vpu, src[2], VEPU_REG_ADDR_IN_PLANE_2);
	}

	/*
	 * Reconstructed frame buffer -- the encoder writes the deblocked,
	 * reconstructed frame here, the reference for the next P-frame.
	 */
	vepu_write_relaxed(vpu, f->rec, VEPU_REG_ADDR_REC_LUMA);
	vepu_write_relaxed(vpu, f->rec + f->rec_luma_size,
			   VEPU_REG_ADDR_REC_CHROMA);

	/*
	 * Reference frame buffer -- for P-frames, the previous reconstructed
	 * frame. For I-frames it must still be a valid address (HW reads it
	 * regardless), so the caller passes the current reconstruction buffer
	 * (contents ignored).
	 */
	vepu_write_relaxed(vpu, f->ref, VEPU_REG_ADDR_REF_LUMA);
	vepu_write_relaxed(vpu, f->ref + f->rec_luma_size,
			   VEPU_REG_ADDR_REF_CHROMA);

	/*
	 * MV output buffer -- the encoder can optionally write out
	 * motion vectors for debugging or external analysis.
	 * We allocate a buffer but disable MV write via the interrupt
	 * register (VEPU_REG_MV_WRITE_EN not set).
	 */
	vepu_write_relaxed(vpu, f->mv_out, VEPU_REG_ADDR_MV_OUT);

	/*
	 * Output control and next picture registers.
	 * ADDR_OUTPUT_CTRL: Used for output size table (not needed for
	 *   single-slice encoding).
	 * ADDR_NEXT_PIC: For pre-fetching the next input frame (0=disable).
	 */
	vepu_write_relaxed(vpu, 0, VEPU_REG_ADDR_OUTPUT_CTRL);
	vepu_write_relaxed(vpu, 0, VEPU_REG_ADDR_NEXT_PIC);

	/*
	 * Stream header remainder registers.
	 * These are used when the driver wants to prepend header bits
	 * that the HW should include before its encoded slice data.
	 * We set them to 0 because we handle SPS/PPS NALUs separately.
	 */
	vepu_write_relaxed(vpu, 0, VEPU_REG_STR_HDR_REM_MSB);
	vepu_write_relaxed(vpu, 0, VEPU_REG_STR_HDR_REM_LSB);
}

/*
 * Generate SPS (Sequence Parameter Set) NAL unit.
 *
 * The VEPU2 generates only slice data. SPS and PPS must be prepended
 * by software. We generate a minimal SPS conforming to the selected
 * profile and level.
 *
 * Returns the number of bytes written, or 0 on error.
 *
 * The SPS is written in H.264 Annex B byte stream format:
 *   00 00 00 01 <nal_header> <sps_rbsp>
 *
 * Fields encoded:
 *  - profile_idc: 66 (Baseline) or 77 (Main)
 *  - constraint_set flags: set0=1 for Baseline, set1=1 for Main
 *  - level_idc: from V4L2 control
 *  - seq_parameter_set_id: 0
 *  - log2_max_frame_num_minus4: 0 (max_frame_num = 16)
 *  - pic_order_cnt_type: 2 (no POC fields needed)
 *  - max_num_ref_frames: 1 (single reference)
 *  - gaps_in_frame_num_value_allowed: 0
 *  - pic_width/height_in_mbs
 *  - direct_8x8_inference_flag: 1
 *  - frame_cropping: only if overfill
 *  - vui_parameters_present: only to carry video_signal_type, when the raw
 *    format's colorimetry was set (h264_enc_colour())
 */

/* H.264 VUI video_signal_type: Table E-3/E-4/E-5 code points */
struct h264_enc_colour {
	u8 primaries, transfer, matrix;
	bool full_range;
};

/*
 * The RGB-to-YUV conversion for RGB input, zero for YUV. The encoder computes
 *   Y  = (a R + b G + c B) >> 16
 *   Cb = (e (B - Y) >> 16) + 128
 *   Cr = (f (R - Y) >> 16) + 128
 * with no offset on Y, so the YUV is full range. The coefficients are Rockchip
 * MPP's (hal_h264e_vepu_v2.c) for BT.709 and BT.601; the masks give each
 * channel's MSB in the little-endian word of DRM's XRGB8888/ARGB8888 (MPP's
 * ARGB8888LE row: R 23, G 15, B 7).
 */
static void h264_enc_rgb_conversion(struct hantro_dev *vpu,
				    struct hantro_ctx *ctx)
{
	u32 a = 0, b = 0, c = 0, e = 0, f = 0, mask = 0;

	if (ctx->vpu_src_fmt->enc_fmt == ROCKCHIP_VPU_ENC_FMT_RGB888) {
		if (hantro_enc_rgb_709(&ctx->src_fmt)) {
			a = 13933, b = 46871, c = 4732, e = 35317, f = 41615;
		} else {
			a = 19589, b = 38443, c = 7504, e = 37008, f = 46740;
		}
		mask = VEPU_REG_RGB_MASK_R_MSB(23) | VEPU_REG_RGB_MASK_G_MSB(15) |
		       VEPU_REG_RGB_MASK_B_MSB(7);
	}
	vepu_write_relaxed(vpu, VEPU_REG_RGB2YUV_CONVERSION_COEFB(b) |
			   VEPU_REG_RGB2YUV_CONVERSION_COEFA(a),
			   VEPU_REG_RGB2YUV_CONVERSION_COEF1);
	vepu_write_relaxed(vpu, VEPU_REG_RGB2YUV_CONVERSION_COEFE(e) |
			   VEPU_REG_RGB2YUV_CONVERSION_COEFC(c),
			   VEPU_REG_RGB2YUV_CONVERSION_COEF2);
	vepu_write_relaxed(vpu, VEPU_REG_RGB2YUV_CONVERSION_COEFF(f),
			   VEPU_REG_RGB2YUV_CONVERSION_COEF3);
	vepu_write_relaxed(vpu, mask, VEPU_REG_RGB_MASK_MSB);
}

/*
 * The colorimetry the program set on the raw (OUTPUT) format, which hantro
 * copies to the coded format, as H.264 code points. False when it is still
 * the reset default (JPEG, the rest DEFAULT): the stream then carries no VUI,
 * as before, and a decoder guesses.
 */
static bool h264_enc_colour(const struct v4l2_pix_format_mplane *fmt,
			    struct h264_enc_colour *c)
{
	enum v4l2_colorspace cs = fmt->colorspace;
	enum v4l2_ycbcr_encoding enc = fmt->ycbcr_enc;
	enum v4l2_xfer_func xfer = fmt->xfer_func;
	enum v4l2_quantization q = fmt->quantization;

	if ((cs == V4L2_COLORSPACE_DEFAULT || cs == V4L2_COLORSPACE_JPEG) &&
	    enc == V4L2_YCBCR_ENC_DEFAULT && xfer == V4L2_XFER_FUNC_DEFAULT &&
	    q == V4L2_QUANTIZATION_DEFAULT)
		return false;

	if (enc == V4L2_YCBCR_ENC_DEFAULT)
		enc = V4L2_MAP_YCBCR_ENC_DEFAULT(cs);
	if (xfer == V4L2_XFER_FUNC_DEFAULT)
		xfer = V4L2_MAP_XFER_FUNC_DEFAULT(cs);
	if (q == V4L2_QUANTIZATION_DEFAULT)
		q = V4L2_MAP_QUANTIZATION_DEFAULT(false, cs, enc);

	switch (cs) {
	case V4L2_COLORSPACE_REC709:
	case V4L2_COLORSPACE_SRGB:
	case V4L2_COLORSPACE_JPEG:
	case V4L2_COLORSPACE_OPRGB:
		c->primaries = 1;	/* BT.709 */
		break;
	case V4L2_COLORSPACE_470_SYSTEM_M:
		c->primaries = 4;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_BG:
		c->primaries = 5;
		break;
	case V4L2_COLORSPACE_SMPTE170M:
		c->primaries = 6;
		break;
	case V4L2_COLORSPACE_SMPTE240M:
		c->primaries = 7;
		break;
	case V4L2_COLORSPACE_BT2020:
		c->primaries = 9;
		break;
	default:
		c->primaries = 2;	/* unspecified */
		break;
	}

	switch (xfer) {
	case V4L2_XFER_FUNC_709:
		c->transfer = 1;
		break;
	case V4L2_XFER_FUNC_SMPTE240M:
		c->transfer = 7;
		break;
	case V4L2_XFER_FUNC_NONE:
		c->transfer = 8;	/* linear */
		break;
	case V4L2_XFER_FUNC_SRGB:
		c->transfer = 13;	/* IEC 61966-2-1 */
		break;
	case V4L2_XFER_FUNC_SMPTE2084:
		c->transfer = 16;
		break;
	default:
		c->transfer = 2;
		break;
	}

	switch (enc) {
	case V4L2_YCBCR_ENC_601:
	case V4L2_YCBCR_ENC_XV601:
		c->matrix = 6;		/* BT.601 (SMPTE 170M) */
		break;
	case V4L2_YCBCR_ENC_709:
	case V4L2_YCBCR_ENC_XV709:
		c->matrix = 1;
		break;
	case V4L2_YCBCR_ENC_BT2020:
		c->matrix = 9;
		break;
	case V4L2_YCBCR_ENC_SMPTE240M:
		c->matrix = 7;
		break;
	default:
		c->matrix = 2;
		break;
	}

	c->full_range = q == V4L2_QUANTIZATION_FULL_RANGE;
	return true;
}

static int h264_enc_write_sps(struct hantro_ctx *ctx, u8 *buf, int max_len)
{
	struct h264_enc_colour colour;
	bool vui;
	int profile, level;
	u32 mb_w, mb_h;
	u32 crop_r, crop_b;
	int i = 0;
	u8 rbsp[64];
	int bit = 0;

	profile = h264_enc_get_ctrl_val(ctx,
					V4L2_CID_MPEG_VIDEO_H264_PROFILE,
					V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE);
	level = h264_enc_get_ctrl_val(ctx,
				      V4L2_CID_MPEG_VIDEO_H264_LEVEL,
				      V4L2_MPEG_VIDEO_H264_LEVEL_4_0);

	mb_w = MB_WIDTH(ctx->src_fmt.width);
	mb_h = MB_HEIGHT(ctx->src_fmt.height);
	crop_r = ctx->src_fmt.width - ctx->dst_fmt.width;
	crop_b = ctx->src_fmt.height - ctx->dst_fmt.height;
	vui = h264_enc_colour(&ctx->dst_fmt, &colour);
	if (ctx->vpu_src_fmt->enc_fmt == ROCKCHIP_VPU_ENC_FMT_RGB888) {
		/*
		 * The encoder made the YUV from RGB: full range, with the
		 * matrix h264_enc_rgb_conversion() programmed, whatever the
		 * format's own quantization reads as.
		 */
		if (!vui) {
			colour.primaries = 1;	/* BT.709, sRGB's too */
			colour.transfer = 2;	/* unspecified */
		}
		colour.matrix = hantro_enc_rgb_709(&ctx->src_fmt) ? 1 : 6;
		colour.full_range = true;
		vui = true;
	}

	if (max_len < 48)
		return 0;

	/*
	 * Manual RBSP encoding with exp-Golomb.
	 * We write to a byte array bit-by-bit using helper macros.
	 * This is simpler than maintaining a full bitstream writer
	 * for the small amount of data in SPS/PPS.
	 */
#define PUT_BITS(val, n) do { \
	int _n = (n); \
	u32 _v = (val); \
	while (_n-- > 0) { \
		rbsp[bit / 8] |= ((_v >> _n) & 1) << (7 - (bit % 8)); \
		bit++; \
	} \
} while (0)

/* Exp-Golomb unsigned: code_num -> 0-indexed */
#define PUT_UE(val) do { \
	u32 _val = (val) + 1; \
	int _bits = fls(_val); \
	PUT_BITS(0, _bits - 1); \
	PUT_BITS(_val, _bits); \
} while (0)

/* Exp-Golomb signed */
#define PUT_SE(val) do { \
	int _sv = (val); \
	u32 _code = (_sv > 0) ? (2 * _sv - 1) : (-2 * _sv); \
	PUT_UE(_code); \
} while (0)

	memset(rbsp, 0, sizeof(rbsp));

	/* profile_idc */
	if (profile == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN)
		PUT_BITS(77, 8);
	else
		PUT_BITS(66, 8); /* Baseline */

	/*
	 * level_idc, and the constraint_set flags that qualify it.
	 *
	 * The map is indexed by the V4L2 enumerator, which is dense and starts
	 * V4L2_MPEG_VIDEO_H264_LEVEL_1_0 = 0, _1B = 1, _1_1 = 2 ... _4_0 = 11.
	 * Level 1b has no level_idc of its own below High profile: it is
	 * level_idc 11 with constraint_set3_flag set, which is what separates
	 * it from level 1.1. Omitting the 1b row shifted every entry above it
	 * by one, so the default LEVEL_4_0 control emitted level_idc 41.
	 */
	{
		static const u8 level_idc_map[] = {
			10, 11, 11, 12, 13, 20, 21, 22, 30, 31,
			32, 40, 41, 42, 50, 51, 52, 60, 61, 62,
		};
		u8 lidc = (level < ARRAY_SIZE(level_idc_map)) ?
			  level_idc_map[level] : 40;
		u8 cset;

		/* constraint_set0_flag .. constraint_set5_flag + 2 reserved */
		if (profile == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN)
			cset = 0x40;	/* constraint_set1_flag = 1 */
		else
			cset = 0x80;	/* constraint_set0_flag = 1 */
		if (level == V4L2_MPEG_VIDEO_H264_LEVEL_1B)
			cset |= 0x10;	/* constraint_set3_flag = 1 */
		PUT_BITS(cset, 8);

		PUT_BITS(lidc, 8);
	}

	PUT_UE(0);	/* seq_parameter_set_id */
	/* log2_max_frame_num = 16: the width the block emits. See the define. */
	PUT_UE(H264_LOG2_MAX_FRAME_NUM_MINUS4);
	PUT_UE(2);	/* pic_order_cnt_type = 2 (no POC coding) */
	PUT_UE(1);	/* max_num_ref_frames = 1 */
	PUT_BITS(0, 1);	/* gaps_in_frame_num_value_allowed_flag = 0 */
	PUT_UE(mb_w - 1);	/* pic_width_in_mbs_minus1 */
	PUT_UE(mb_h - 1);	/* pic_height_in_map_units_minus1 */
	PUT_BITS(1, 1);	/* frame_mbs_only_flag = 1 (progressive) */
	/* mb_adaptive_frame_field_flag: not present when frame_mbs_only=1 */
	PUT_BITS(1, 1);	/* direct_8x8_inference_flag = 1 */

	/* Frame cropping */
	if (crop_r || crop_b) {
		PUT_BITS(1, 1); /* frame_cropping_flag */
		PUT_UE(0);		/* crop_left */
		PUT_UE(crop_r / 2);	/* crop_right (in 2-pixel units) */
		PUT_UE(0);		/* crop_top */
		PUT_UE(crop_b / 2);	/* crop_bottom (in 2-pixel units) */
	} else {
		PUT_BITS(0, 1);	/* frame_cropping_flag = 0 */
	}

	PUT_BITS(vui, 1);	/* vui_parameters_present_flag */
	if (vui) {
		PUT_BITS(0, 1);	/* aspect_ratio_info_present_flag */
		PUT_BITS(0, 1);	/* overscan_info_present_flag */
		PUT_BITS(1, 1);	/* video_signal_type_present_flag */
		PUT_BITS(5, 3);	/* video_format: unspecified */
		PUT_BITS(colour.full_range, 1);	/* video_full_range_flag */
		PUT_BITS(1, 1);	/* colour_description_present_flag */
		PUT_BITS(colour.primaries, 8);
		PUT_BITS(colour.transfer, 8);
		PUT_BITS(colour.matrix, 8);
		PUT_BITS(0, 1);	/* chroma_loc_info_present_flag */
		PUT_BITS(0, 1);	/* timing_info_present_flag */
		PUT_BITS(0, 1);	/* nal_hrd_parameters_present_flag */
		PUT_BITS(0, 1);	/* vcl_hrd_parameters_present_flag */
		PUT_BITS(0, 1);	/* pic_struct_present_flag */
		PUT_BITS(0, 1);	/* bitstream_restriction_flag */
	}

	/* RBSP trailing bits */
	PUT_BITS(1, 1);	/* stop bit */
	while (bit % 8)
		PUT_BITS(0, 1);

	/* Write Annex B start code + NAL header + RBSP */
	buf[i++] = 0x00;
	buf[i++] = 0x00;
	buf[i++] = 0x00;
	buf[i++] = 0x01;
	buf[i++] = 0x67; /* NAL type 7 = SPS, nal_ref_idc=3 */
	/*
	 * The RBSP with emulation prevention: an 0x03 after any two zero bytes
	 * that precede a byte <= 3, so the payload can never form a start code.
	 */
	{
		int n = (bit + 7) / 8, zeros = 0, k;

		for (k = 0; k < n; k++) {
			if (i + 2 > max_len)
				return 0;
			if (zeros >= 2 && rbsp[k] <= 3) {
				buf[i++] = 0x03;
				zeros = 0;
			}
			buf[i++] = rbsp[k];
			zeros = rbsp[k] ? 0 : zeros + 1;
		}
	}

#undef PUT_BITS
#undef PUT_UE
#undef PUT_SE

	return i;
}

/*
 * Generate PPS (Picture Parameter Set) NAL unit.
 *
 * Minimal PPS matching our SPS. Key fields:
 *  - entropy_coding_mode_flag: 0=CAVLC (Baseline), 1=CABAC (Main)
 *  - deblocking_filter_control_present_flag: 1
 */
static int h264_enc_write_pps(struct hantro_ctx *ctx, u8 *buf, int max_len)
{
	int profile;
	u8 rbsp[32];
	int bit = 0;
	int i = 0;
	s32 i_qp;

	profile = h264_enc_get_ctrl_val(ctx,
					V4L2_CID_MPEG_VIDEO_H264_PROFILE,
					V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE);
	i_qp = h264_enc_get_ctrl_val(ctx,
				     V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 26);

	if (max_len < 20)
		return 0;

#define PUT_BITS(val, n) do { \
	int _n = (n); \
	u32 _v = (val); \
	while (_n-- > 0) { \
		rbsp[bit / 8] |= ((_v >> _n) & 1) << (7 - (bit % 8)); \
		bit++; \
	} \
} while (0)

#define PUT_UE(val) do { \
	u32 _val = (val) + 1; \
	int _bits = fls(_val); \
	PUT_BITS(0, _bits - 1); \
	PUT_BITS(_val, _bits); \
} while (0)

#define PUT_SE(val) do { \
	int _sv = (val); \
	u32 _code = (_sv > 0) ? (2 * _sv - 1) : (-2 * _sv); \
	PUT_UE(_code); \
} while (0)

	memset(rbsp, 0, sizeof(rbsp));

	PUT_UE(0);		/* pic_parameter_set_id */
	PUT_UE(0);		/* seq_parameter_set_id */

	/* entropy_coding_mode_flag: 0=CAVLC, 1=CABAC */
	if (profile == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN)
		PUT_BITS(1, 1);
	else
		PUT_BITS(0, 1);

	PUT_BITS(0, 1);	/* bottom_field_pic_order_in_frame_present = 0 */
	PUT_UE(0);		/* num_slice_groups_minus1 = 0 */
	PUT_UE(0);		/* num_ref_idx_l0_default_active_minus1 = 0 */
	PUT_UE(0);		/* num_ref_idx_l1_default_active_minus1 = 0 */
	PUT_BITS(0, 1);	/* weighted_pred_flag = 0 */
	PUT_BITS(0, 2);	/* weighted_bipred_idc = 0 */
	PUT_SE(i_qp - 26);	/* pic_init_qp_minus26 */
	PUT_SE(i_qp - 26);	/* pic_init_qs_minus26 */
	PUT_SE(0);		/* chroma_qp_index_offset = 0 */
	PUT_BITS(1, 1);	/* deblocking_filter_control_present_flag = 1 */
	PUT_BITS(0, 1);	/* constrained_intra_pred_flag = 0 */
	PUT_BITS(0, 1);	/* redundant_pic_cnt_present_flag = 0 */

	/* RBSP trailing bits */
	PUT_BITS(1, 1);
	while (bit % 8)
		PUT_BITS(0, 1);

	buf[i++] = 0x00;
	buf[i++] = 0x00;
	buf[i++] = 0x00;
	buf[i++] = 0x01;
	buf[i++] = 0x68; /* NAL type 8 = PPS, nal_ref_idc=3 */
	memcpy(buf + i, rbsp, (bit + 7) / 8);
	i += (bit + 7) / 8;

#undef PUT_BITS
#undef PUT_UE
#undef PUT_SE

	return i;
}

/*
 * Start QP for the first, intra, frame at a target bit rate, as Rockchip
 * MPP's rc_model_v2.c computes it: the I-frame's share of a GOP's bits
 * (stat_bits_param_init() with the H.264 default init_ip_ratio 160, an
 * I-frame ten P-frames' worth), turned into a qscale by a bits-per-MB
 * table and into a QP (cal_first_i_start_qp()).
 */
static s32 h264_enc_first_qp(u32 bitrate, s32 gop, u32 mbs)
{
	static const u32 mb_num[8] = {
		0, 200, 700, 1200, 2000, 4000, 8000, 16000,
	};
	static const u16 tab_bit[9] = {
		3780, 3570, 3150, 2940, 2730, 3780, 2100, 1680, 2100,
	};
	static const u8 qscale2qp[96] = {
		15, 15, 15, 15, 15, 16, 18, 20, 21, 22, 23, 24,
		25, 25, 26, 27, 28, 28, 29, 29, 30, 30, 30, 31,
		31, 32, 32, 33, 33, 33, 34, 34, 34, 34, 35, 35,
		35, 36, 36, 36, 36, 36, 37, 37, 37, 37, 38, 38,
		38, 38, 38, 39, 39, 39, 39, 39, 39, 40, 40, 40,
		40, 41, 41, 41, 41, 41, 41, 41, 42, 42, 42, 42,
		42, 42, 42, 42, 43, 43, 43, 43, 43, 43, 43, 43,
		44, 44, 44, 44, 44, 44, 44, 44, 45, 45, 45, 45,
	};
	u64 i_bits = bitrate / DEFAULT_FPS;
	s64 idx;
	int cnt = 0;

	if (gop > 1)
		i_bits = div_u64((u64)i_bits * gop * 160, 160 + 16 * (gop - 1));
	if (!i_bits)
		return qscale2qp[95];

	while (cnt < ARRAY_SIZE(mb_num) && mb_num[cnt] <= mbs)
		cnt++;

	idx = div64_s64((s64)mbs * tab_bit[cnt] - 350, (s64)i_bits);
	return qscale2qp[clamp_t(s64, idx, 4, 95)];
}

/*
 * The stateful encoder's per-frame decisions: its rate controller's QP and
 * the parameter-set values its own SPS/PPS writers emit.
 */
static void rockchip_vpu2_h264_enc_rc_frame(struct hantro_ctx *ctx,
					    bool is_intra,
					    struct vepu2_h264_frame *f)
{
	struct rockchip_vpu2_h264_enc_ctx *h264_ctx = get_h264_enc_ctx(ctx);
	s32 i_qp, p_qp, profile, bitrate;
	bool cbr;
	u32 qp;

	/* Read V4L2 controls */
	profile = h264_enc_get_ctrl_val(ctx,
					V4L2_CID_MPEG_VIDEO_H264_PROFILE,
					V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE);
	i_qp = h264_enc_get_ctrl_val(ctx,
				     V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 26);
	p_qp = h264_enc_get_ctrl_val(ctx,
				     V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP, 26);
	bitrate = h264_enc_get_ctrl_val(ctx,
					V4L2_CID_MPEG_VIDEO_BITRATE, 0);
	/*
	 * Rate control is selected by BITRATE_MODE, not by `bitrate > 0`.
	 * V4L2_CID_MPEG_VIDEO_BITRATE is registered with .min = 10000, so
	 * `bitrate > 0` was a tautology: CBR was the only reachable mode and
	 * every constant-QP branch behind that test was dead code.
	 */
	/*
	 * CBR and VBR both run the rate controller (an average-rate loop on
	 * BITRATE); only CQ encodes at the fixed I/P QPs. rc_cbr below holds
	 * "rate-controlled". VBR used to fall through to fixed QP, so a VBR
	 * request ignored its bitrate entirely.
	 */
	cbr = h264_enc_get_ctrl_val(ctx, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
				    V4L2_MPEG_VIDEO_BITRATE_MODE_CBR) !=
	      V4L2_MPEG_VIDEO_BITRATE_MODE_CQ;
	if (!cbr)
		bitrate = 0;

	/*
	 * Latch the decision for done(), and drop the accumulator whenever the
	 * mode changes. qp_adj is the rate controller's integrator; carrying it
	 * across a switch to or from CQ would apply an offset accumulated under
	 * a controller that is no longer running to the first frame after it.
	 */
	if (h264_ctx->rc_cbr != cbr) {
		h264_ctx->qp_adj = 0;
		h264_ctx->prev_frame_bits = 0;
		h264_ctx->rc_cbr = cbr;
	}
	h264_ctx->rc_bitrate = bitrate;
	h264_ctx->rc_intra = is_intra;
	if (!h264_ctx->prev_frame_bits)
		h264_ctx->rc_balance = 0;

	/* Select QP based on frame type */
	qp = is_intra ? i_qp : p_qp;
	h264_ctx->rc_base_qp = qp;

	/*
	 * The first frame the controller runs (stream start, or the first
	 * after a mode change) starts at a QP estimated from its budget, not
	 * at the base QP: from 26 the loop climbs 2 QP a frame and a low
	 * target spends most of its first GOP on the climb.
	 */
	if (bitrate > 0 && !h264_ctx->prev_frame_bits)
		h264_ctx->qp_adj = h264_enc_first_qp(bitrate,
				h264_enc_get_ctrl_val(ctx,
					V4L2_CID_MPEG_VIDEO_GOP_SIZE, 30),
				MB_WIDTH(ctx->src_fmt.width) *
				MB_HEIGHT(ctx->src_fmt.height)) - (s32)qp;

	/*
	 * Apply the rate controller's offset to I and P frames alike: an
	 * I-frame left at its fixed QP spends a GOP's budget the controller
	 * then has to claw back from the P-frames.
	 */
	if (bitrate > 0) {
		s32 adj_qp = (s32)qp + h264_ctx->qp_adj;

		qp = clamp_t(s32, adj_qp, RC_QP_MIN, RC_QP_MAX);
	}

	/*
	 * PPS_INIT_QP must carry what the PPS in the bitstream DECLARES, not
	 * the QP this frame is actually coded at: the block derives the slice
	 * header's slice_qp_delta from (LUMA_INIT_QP - PPS_INIT_QP), and a
	 * decoder recovers SliceQP as 26 + pic_init_qp_minus26 + slice_qp_delta.
	 * h264_enc_write_pps() always emits pic_init_qp_minus26 = i_qp - 26, so
	 * feeding the rate-controlled frame QP there made every P-frame (and
	 * every RC-adjusted frame) dequantize off by i_qp - qp. Invisible while
	 * i_qp == p_qp and RC is idle, which is every test run so far.
	 */
	f->intra = is_intra;
	f->qp = qp;
	f->pps_init_qp = i_qp;
	/* CABAC for Main profile, as h264_enc_write_pps() declares */
	f->cabac = profile == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;
	f->constrained_intra = false;
	f->pps_id = 0;
	f->cabac_init_idc = 0;
	f->deblock_mode = 0;
	f->alpha_div2 = 0;
	f->beta_div2 = 0;
	f->chroma_qp_offset = 0;
	f->idr_pic_id = h264_ctx->idr_pic_id & 0xf;
	f->frame_num = h264_ctx->frame_num & H264_MAX_FRAME_NUM_MASK;
}

/* Program one frame's coding parameters and mode-decision tables. */
static void rockchip_vpu2_h264_enc_set_params(struct hantro_dev *vpu,
					      struct hantro_ctx *ctx,
					      const struct vepu2_h264_frame *f)
{
	u32 qp = f->qp, tqp;
	u32 reg;
	u32 mb_w, mb_h;
	int i;

	mb_w = MB_WIDTH(ctx->src_fmt.width);
	mb_h = MB_HEIGHT(ctx->src_fmt.height);

	/*
	 * ENC_CTRL0 (0x0ec): H.264 encoding parameters.
	 *
	 * Register fields:
	 *  [28]    DISABLE_QUARTER_PIXEL_MV: 0 = enable qpel MVs
	 *  [25:24] DEBLOCKING_FILTER_MODE:
	 *          0 = enabled for all edges (best quality)
	 *          1 = disabled
	 *          2 = disabled at slice boundaries
	 *  [22:21] CABAC_INIT_IDC: 0-2, selects CABAC init table
	 *  [20]    ENTROPY_CODING_MODE: 0=CAVLC, 1=CABAC
	 *  [17]    H264_TRANS8X8_MODE: 0 (not supported, High profile only)
	 *  [16]    H264_INTER4X4_MODE: 1 = enable 4x4 inter partitions
	 *  [15]    H264_STREAM_MODE: 1 = Annex B byte stream
	 *  [14:8]  H264_SLICE_SIZE: 0 = single slice per frame
	 */
	reg = VEPU_REG_DEBLOCKING_FILTER_MODE(f->deblock_mode) |
	      VEPU_REG_CABAC_INIT_IDC(f->cabac_init_idc) |
	      VEPU_REG_H264_STREAM_MODE |
	      VEPU_REG_H264_INTER4X4_MODE |
	      VEPU_REG_H264_SLICE_SIZE(0);

	if (f->cabac)
		reg |= VEPU_REG_ENTROPY_CODING_MODE;

	/* Keep quarter-pixel MVs enabled (do NOT set DISABLE_QUARTER_PIXEL_MV) */

	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL0);

	/*
	 * ENC_CTRL2 (0x130): PPS/slice parameters.
	 *
	 * Register fields:
	 *  [31:26] PPS_INIT_QP: Initial QP from PPS (26 + pic_init_qp_minus26)
	 *  [25:22] SLICE_FILTER_ALPHA: deblocking alpha offset / 2
	 *  [21:18] SLICE_FILTER_BETA: deblocking beta offset / 2
	 *  [17:13] CHROMA_QP_OFFSET: chroma QP offset (-12 to +12)
	 *  [5]     FILTER_DISABLE: 0=deblocking enabled, 1=disabled
	 *  [4:1]   IDR_PIC_ID: alternating IDR picture ID
	 *  [0]     CONSTRAINED_INTRA_PREDICTION: 0
	 *
	 * Deblocking filter alpha/beta offsets:
	 *  0 = default (no offset), range -6 to +6 in register (signed 4-bit)
	 *  Positive values = stronger filtering, negative = weaker
	 *  We use 0 (default) for balanced quality.
	 */
	/*
	 * PPS_INIT_QP is what the PPS in the bitstream declares (see
	 * rockchip_vpu2_h264_enc_rc_frame()); the block writes slice_qp_delta
	 * as LUMA_INIT_QP - PPS_INIT_QP. The filter offsets are the slice's
	 * signed div2 values, the chroma offset the PPS's, both two's
	 * complement in their fields.
	 */
	reg = VEPU_REG_PPS_INIT_QP(f->pps_init_qp) |
	      VEPU_REG_SLICE_FILTER_ALPHA(f->alpha_div2) |
	      VEPU_REG_SLICE_FILTER_BETA(f->beta_div2) |
	      VEPU_REG_CHROMA_QP_OFFSET(f->chroma_qp_offset) |
	      VEPU_REG_IDR_PIC_ID(f->idr_pic_id);
	if (f->constrained_intra)
		reg |= VEPU_REG_CONSTRAINED_INTRA_PREDICTION;
	/* VEPU_REG_FILTER_DISABLE stays clear: DEBLOCKING_FILTER_MODE decides */
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL2);

	/*
	 * ENC_CTRL3 (0x1a8): PPS ID, intra prediction, frame number.
	 *
	 * Register fields:
	 *  [31:24] PPS_ID: picture parameter set ID (always 0)
	 *  [23:16] INTRA_PRED_MODE: intra prediction penalty bias
	 *          0 = no bias (let HW choose optimal mode)
	 *  [15:0]  FRAME_NUM: H.264 frame_num for slice header, emitted at
	 *          the full 16-bit width -- so it wraps at 65536 and the SPS
	 *          declares log2_max_frame_num = 16 to match.
	 */
	reg = VEPU_REG_PPS_ID(f->pps_id) |
	      VEPU_REG_INTRA_PRED_MODE(0) |
	      VEPU_REG_FRAME_NUM(f->frame_num);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL3);

	/*
	 * QP_VAL (0x190): the frame QP, the window the in-frame rate
	 * control may move it in, and the checkpoint distance in macroblocks
	 * (0 = in-frame rate control off).
	 *
	 * The in-frame (checkpoint) rate control is off in every mode, and
	 * rate control is the per-frame loop in done() alone. The checkpoint
	 * block was programmed with bit targets, one positive error band
	 * repeated six times and a delta table of the opposite sign to MPP's
	 * (hal_h264e_vepu_v2.c: targets in RLC counts / 32, signed bands
	 * -3t..+3t, deltas +3..-3), so a frame over budget had its QP LOWERED
	 * at each checkpoint, down to the bottom of the window: CBR could not
	 * reach a 500 kb/s target at 720p and spent 19% more bits than asked
	 * at 2 Mb/s. With the checkpoints off, and with MPP's programming
	 * ported, CBR lands closer to its target at a higher PSNR, and the
	 * two are within a few percent of each other; off is the one with
	 * nothing to get wrong. The MAD QP adjustment goes with it (MPP's
	 * mbrc_prepare() clears it too).
	 */
	vepu_write_relaxed(vpu, VEPU_REG_H264_LUMA_INIT_QP(qp) |
			   VEPU_REG_H264_QP_MAX(qp) |
			   VEPU_REG_H264_QP_MIN(qp) |
			   VEPU_REG_H264_CHKPT_DISTANCE(0),
			   VEPU_REG_QP_VAL);
	for (i = 0; i < 5; i++)
		vepu_write_relaxed(vpu, 0, VEPU_REG_CHECKPOINT(i));
	for (i = 0; i < 3; i++)
		vepu_write_relaxed(vpu, 0, VEPU_REG_CHKPT_WORD_ERR(i));
	vepu_write_relaxed(vpu, 0, VEPU_REG_CHKPT_DELTA_QP);
	vepu_write_relaxed(vpu, 0, VEPU_QP_ADJUST_MAD_DELTA_ROI);

	/*
	 * MV_PENALTY (0x18c): Motion vector cost penalties.
	 *
	 * These penalties bias the mode decision toward or against
	 * certain partition sizes:
	 *  [30:21] 1MV_PENALTY: Cost of using 1 MV per macroblock (16x16)
	 *  [20:11] QMV_PENALTY: Quarter-pixel MV penalty
	 *  [10:1]  4MV_PENALTY: Cost of using 4 MVs (8x8 partitions)
	 *  [0]     SPLIT_MV_MODE_EN: Enable sub-macroblock MV splits
	 *
	 * Lower penalties encourage the encoder to use that mode. They scale
	 * with the frame QP as MPP's hal_h264e_vepu2_v2.c scales them: 1MV and
	 * QMV from h264_diff_mv_penalty, 4MV from h264_diff_mv_penalty4p.
	 */
	tqp = min_t(u32, qp, ARRAY_SIZE(h264_diff_mv_penalty) - 1);
	reg = VEPU_REG_1MV_PENALTY(h264_diff_mv_penalty[tqp]) |
	      VEPU_REG_QMV_PENALTY(h264_diff_mv_penalty[tqp]) |
	      VEPU_REG_4MV_PENALTY(h264_diff_mv_penalty4p[tqp]) |
	      VEPU_REG_SPLIT_MV_MODE_EN;
	vepu_write_relaxed(vpu, reg, VEPU_REG_MV_PENALTY);

	/*
	 * Skip macroblock penalty, in the register set_src_img() wrote with
	 * the overfill fields: MPP's h264_skip_sad_penalty[qp] scaled by
	 * max(1, 200 / (mb_w + mb_h)), capped at 255.
	 */
	reg = vepu_read(vpu, VEPU_REG_ENC_OVER_FILL_STRM_OFFSET);
	reg &= ~VEPU_REG_SKIP_MACROBLOCK_PENALTY(0xff);
	reg |= VEPU_REG_SKIP_MACROBLOCK_PENALTY(min_t(u32, 255,
			h264_skip_sad_penalty[tqp] * max_t(u32, 1, 200 / (mb_w + mb_h))));
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_OVER_FILL_STRM_OFFSET);

	/*
	 * ENC_CTRL4 (0x1ac): Sub-macroblock MV penalties.
	 *
	 *  [29:20] MV_PENALTY_16X8_8X16: Cost for 16x8 or 8x16 partitions
	 *  [19:10] MV_PENALTY_8X8: Cost for 8x8 partition
	 *  [9:0]   MV_PENALTY_8X4_4X8: Cost for 8x4 or 4x8 sub-partitions
	 *
	 * Values from Hantro H1 reference encoder. These represent the
	 * mode decision overhead in bits, scaled by the internal
	 * lambda factor.
	 */
	reg = VEPU_REG_MV_PENALTY_16X8_8X16(0x041) |
	      VEPU_REG_MV_PENALTY_8X8(0x02a) |
	      VEPU_REG_MV_PENALTY_8X4_4X8(0x01a);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL4);

	/*
	 * MVC_RELATE (0x198): MVC/misc parameters.
	 *
	 *  [23:20] ZERO_MV_FAVOR_D2: Bias toward zero MV (0-15)
	 *          Higher = more likely to choose zero MV
	 *  [19:11] PENALTY_4X4MV: Penalty for 4x4 sub-partitions
	 *  [10:8]  MVC_VIEW_ID: 0 (not MVC)
	 *  [7]     MVC_ANCHOR_PIC_FLAG: 0
	 *  [6:4]   MVC_PRIORITY_ID: 0
	 *  [3:1]   MVC_TEMPORAL_ID: 0
	 *  [0]     MVC_INTER_VIEW_FLAG: 0
	 *
	 * Zero MV favor 10, as MPP's hal_h264e_vepu2_v2.c sets it.
	 */
	reg = VEPU_REG_ZERO_MV_FAVOR_D2(10) |
	      VEPU_REG_PENALTY_4X4MV(0x015);
	vepu_write_relaxed(vpu, reg, VEPU_REG_MVC_RELATE);

	/*
	 * INTRA_INTER_MODE (0x12c): Intra/inter mode penalties.
	 *
	 *  [31:16] INTRA16X16_MODE: Penalty for choosing intra 16x16
	 *  [15:0]  INTER_MODE: Penalty for choosing inter mode
	 *
	 * These bias the encoder toward intra or inter modes, per QP as
	 * MPP's hal_h264e_vepu2_v2.c sets them (h264_intra16_favor,
	 * h264_inter_favor), on I- and P-frames alike.
	 */
	reg = VEPU_REG_INTRA16X16_MODE(h264_intra16_favor[tqp]) |
	      VEPU_REG_INTER_MODE(h264_inter_favor[tqp]);
	vepu_write_relaxed(vpu, reg, VEPU_REG_INTRA_INTER_MODE);

	/*
	 * CABAC table address (0x144).
	 * Required for CABAC mode (Main profile). Points to the DMA
	 * buffer containing pre-computed CABAC initial probability
	 * states from the H.264 spec.
	 * Must be set even in CAVLC mode on some VEPU2 revisions.
	 */
	vepu_write_relaxed(vpu, f->cabac_tbl, VEPU_REG_ADDR_CABAC_TBL);

	/*
	 * MB control register (0x1a0).
	 *
	 *  [31:16] MB_CNT_OUT: Read-only output, total MBs encoded
	 *  [15:0]  MB_CNT_SET: Starting MB for multi-slice (0 for single)
	 */
	vepu_write_relaxed(vpu, VEPU_REG_MB_CNT_SET(0), VEPU_REG_MB_CTRL);

	/*
	 * Intra area control (0x0b8): Force intra coding in a region.
	 *  Set to 0xff for all fields = disable forced intra area.
	 */
	reg = VEPU_REG_INTRA_AREA_TOP(0xff) |
	      VEPU_REG_INTRA_AREA_BOTTOM(0xff) |
	      VEPU_REG_INTRA_AREA_LEFT(0xff) |
	      VEPU_REG_INTRA_AREA_RIGHT(0xff);
	vepu_write_relaxed(vpu, reg, VEPU_REG_INTRA_AREA_CTRL);

	/*
	 * CIR (Cyclic Intra Refresh) control (0x0bc).
	 * Disabled: first_mb=0, interval=0.
	 */
	vepu_write_relaxed(vpu, 0, VEPU_REG_CIR_INTRA_CTRL);

	/*
	 * ROI registers (0x148, 0x14c): Region of Interest.
	 * Disabled: set all coordinates to 0.
	 */
	vepu_write_relaxed(vpu, 0, VEPU_REG_ROI1);
	vepu_write_relaxed(vpu, 0, VEPU_REG_ROI2);

	/*
	 * Stabilization registers (0x150-0x178): Image stabilization.
	 * Not used for H.264 encoding; zero out the matrix and controls.
	 */
	for (i = 0; i < 9; i++)
		vepu_write_relaxed(vpu, 0, VEPU_REG_STABLE_MATRIX(i));
	vepu_write_relaxed(vpu, 0, VEPU_REG_STABLE_MOTION_SUM);
	vepu_write_relaxed(vpu, 0, VEPU_REG_STABILIZATION_OUTPUT);

	/*
	 * RGB-to-YUV conversion coefficients (0x17c-0x184) and the bit
	 * position of each channel's MSB in the input word (0x188), for RGB
	 * input; zero for YUV, which ignores them.
	 */
	h264_enc_rgb_conversion(vpu, ctx);

	/*
	 * DMV (Direct MV) penalty tables (0x1E0 - 0x25C, 0x260 - 0x2DC).
	 *
	 * Integer-pixel MV penalty table: 128 entries packed 4-per-word
	 * in 32 words at VEPU_REG_DMV_PENALTY_TBL(0..31).
	 *
	 * Quarter-pixel MV penalty table: 128 entries packed 4-per-word
	 * in 32 words at VEPU_REG_DMV_Q_PIXEL_PENALTY_TBL(0..31).
	 *
	 * Both hold bit costs, not QP-scaled ones: see dmv_penalty_ipel().
	 */
	for (i = 0; i < 32; i++) {
		u32 val;

		val = VEPU_REG_DMV_PENALTY_TABLE_BIT(dmv_penalty_ipel(i * 4), 3) |
		      VEPU_REG_DMV_PENALTY_TABLE_BIT(dmv_penalty_ipel(i * 4 + 1), 2) |
		      VEPU_REG_DMV_PENALTY_TABLE_BIT(dmv_penalty_ipel(i * 4 + 2), 1) |
		      VEPU_REG_DMV_PENALTY_TABLE_BIT(dmv_penalty_ipel(i * 4 + 3), 0);
		vepu_write_relaxed(vpu, val, VEPU_REG_DMV_PENALTY_TBL(i));

		val = VEPU_REG_DMV_Q_PIXEL_PENALTY_TABLE_BIT(dmv_penalty_qpel(i * 4), 3) |
		      VEPU_REG_DMV_Q_PIXEL_PENALTY_TABLE_BIT(dmv_penalty_qpel(i * 4 + 1), 2) |
		      VEPU_REG_DMV_Q_PIXEL_PENALTY_TABLE_BIT(dmv_penalty_qpel(i * 4 + 2), 1) |
		      VEPU_REG_DMV_Q_PIXEL_PENALTY_TABLE_BIT(dmv_penalty_qpel(i * 4 + 3), 0);
		vepu_write_relaxed(vpu, val, VEPU_REG_DMV_Q_PIXEL_PENALTY_TBL(i));
	}
}

static int rockchip_vpu2_h264_enc_program(struct hantro_ctx *ctx,
					  struct vb2_buffer *src_buf,
					  const struct vepu2_h264_frame *f);

int rockchip_vpu2_h264_enc_run(struct hantro_ctx *ctx)
{
	struct rockchip_vpu2_h264_enc_ctx *h264_ctx = get_h264_enc_ctx(ctx);
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct vepu2_h264_frame f = {};
	bool is_intra;
	s32 gop_size;
	int hdr_size = 0;

	src_buf = hantro_get_src_buf(ctx);
	dst_buf = hantro_get_dst_buf(ctx);

	/*
	 * The CAPTURE buffer must be CPU-writable and big enough to hold the
	 * parameter sets, BEFORE anything else happens.
	 *
	 * This encoder writes SPS, PPS and the slice's Annex B start code with
	 * the CPU; the block emits the slice NAL byte but no start code of its
	 * own. Without a kernel mapping there is nowhere to put any of that, and
	 * the old code simply skipped the header block and started the hardware
	 * anyway -- producing a headerless, start-code-less stream that
	 * userspace was told was a SUCCESSFUL capture, and that no decoder can
	 * open. Two ways to reach it: a DMABUF-imported CAPTURE buffer, whose
	 * vb2_plane_vaddr() is NULL, and an application-supplied sizeimage of
	 * H264_HDR_RESERVE or less (sizeimage is application-owned for a coded
	 * format, so this is reachable straight from v4l2-ctl).
	 *
	 * The sibling JPEG encoder already refuses exactly this condition
	 * (rockchip_vpu2_jpeg_enc_run(): "if (!jpeg_ctx.buffer) return
	 * -ENOMEM"). Refuse it here too: device_run() turns a non-zero return
	 * into VB2_BUF_STATE_ERROR, which is the honest answer.
	 *
	 * That refusal reaches userspace ONLY as V4L2_BUF_FLAG_ERROR on the
	 * DQBUF'd CAPTURE buffer. v4l2-ctl neither prints that flag nor exits
	 * non-zero on it, so 5d410e25ead1c's "the old code reported it as a
	 * successful encode" was never actually discriminated by the evidence
	 * it carried -- both arms showed rc=0, which is what v4l2-ctl reports
	 * either way. What that evidence did establish is that the hardware is
	 * no longer programmed. The flag itself is read by the c7err arm of
	 * our internal vepu-r7r8.sh harness (vepu-c7-buferr.py); until that
	 * runs on a board, the user-visible half of the claim is unproven.
	 *
	 * Checked before hantro_start_prepare_run() so that a refused job has
	 * consumed no control request and armed no watchdog.
	 */
	if (!vb2_plane_vaddr(&dst_buf->vb2_buf, 0) ||
	    vb2_plane_size(&dst_buf->vb2_buf, 0) <= H264_HDR_RESERVE) {
		vpu_err("H.264 CAPTURE buffer unusable: vaddr=%p size=%lu (needs a CPU mapping and > %d bytes)\n",
			vb2_plane_vaddr(&dst_buf->vb2_buf, 0),
			vb2_plane_size(&dst_buf->vb2_buf, 0),
			H264_HDR_RESERVE);
		return -ENOMEM;
	}

	hantro_start_prepare_run(ctx);

	/* Read GOP size from V4L2 control */
	gop_size = h264_enc_get_ctrl_val(ctx,
					 V4L2_CID_MPEG_VIDEO_GOP_SIZE, 30);

	/*
	 * Determine frame type based on GOP structure.
	 * GOP size of 0 means all-intra (every frame is IDR).
	 * GOP size of 1 means alternating IDR/P (first is IDR).
	 * GOP size of N means 1 IDR followed by N-1 P-frames.
	 * FORCE_KEY_FRAME restarts the GOP here: this frame is the IDR and
	 * the count of P-frames after it starts again.
	 */
	if (xchg(&ctx->force_key, false))
		h264_ctx->gop_counter = 0;
	if (gop_size == 0 || h264_ctx->gop_counter == 0) {
		is_intra = true;
		h264_ctx->is_idr = true;
		h264_ctx->frame_num = 0;
		h264_ctx->idr_pic_id ^= 1;
		/*
		 * qp_adj carries across IDRs: zeroing it every GOP threw away
		 * what the controller had learnt and restarted each GOP at the
		 * base QP.
		 */
	} else {
		is_intra = false;
		h264_ctx->is_idr = false;
	}

	/*
	 * Prepend SPS and PPS NALUs at stream start (first IDR).
	 * For subsequent IDRs, we also prepend SPS+PPS since some
	 * decoders require them before each IDR.
	 *
	 * The NALUs are written to the beginning of the output buffer.
	 * We then set VEPU_REG_STREAM_START_OFFSET to tell the HW
	 * where to start writing its slice data (after our headers).
	 *
	 * Note: VEPU_REG_STREAM_START_OFFSET is in bits and has a
	 * 6-bit field (max 63 bits = ~7 bytes). Since our SPS+PPS is
	 * larger than that, we instead write the headers and set the
	 * output buffer address past them. The HW writes slice data
	 * starting at the address we give it.
	 *
	 * Two properties of that address were measured on RK3399 and both
	 * have to be honoured here, on EVERY frame, not just IDRs:
	 *
	 *  - VEPU_REG_ADDR_OUTPUT_STREAM ignores its low 3 bits. Handing it
	 *    an unaligned offset does not shift the write, it rounds it DOWN:
	 *    a 21-byte SPS+PPS made the block start writing at byte 16 and
	 *    eat the last five bytes of our own PPS.
	 *  - the block emits the slice NAL byte (0x25 for an IDR) but NO
	 *    Annex B start code, so nothing marks where the slice begins.
	 *
	 * So the header is always padded to an 8-byte boundary and the last
	 * four bytes of that padding are the slice's own start code. The
	 * zeros between the last parameter set and the start code are
	 * leading_zero_8bits, which Annex B allows.
	 */
	{
		u8 *dst = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
		int max_len = vb2_plane_size(&dst_buf->vb2_buf, 0);
		int nal_len = 0;

		/* Validated at the top of run(): dst is mapped and roomy. */
		if (h264_ctx->is_idr) {
			nal_len = h264_enc_write_sps(ctx, dst, max_len);
			nal_len += h264_enc_write_pps(ctx, dst + nal_len,
						      max_len - nal_len);
		}
		hdr_size = ALIGN(nal_len + 4, 8);
		memset(dst + nal_len, 0, hdr_size - nal_len);
		dst[hdr_size - 1] = 0x01;
	}

	/* Store header size for done() to include in payload */
	h264_ctx->hdr_bytes = hdr_size;

	rockchip_vpu2_h264_enc_rc_frame(ctx, is_intra, &f);

	/*
	 * Double-buffered reconstruction: rec_cur is the write target, the
	 * other buffer the previous frame, read as the P-frame reference. An
	 * I-frame points its (ignored) reference at the write target.
	 */
	f.rec_luma_size = ALIGN(ctx->src_fmt.width, MB_DIM) *
			  ALIGN(ctx->src_fmt.height, MB_DIM);
	f.rec = h264_ctx->rec_buf[h264_ctx->rec_cur].dma;
	f.ref = is_intra ? f.rec : h264_ctx->rec_buf[h264_ctx->rec_cur ^ 1].dma;
	f.mv_out = h264_ctx->mv_out_buf.dma;
	f.cabac_tbl = h264_ctx->cabac_tbl.dma;

	/*
	 * hdr_size is ALIGN(nal_len + 4, 8) and nal_len >= 0, so it is >= 8 on
	 * every frame -- the four bytes are the slice's own start code, which
	 * is written unconditionally.
	 */
	f.out = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	f.out_size = vb2_plane_size(&dst_buf->vb2_buf, 0);
	f.hdr_size = hdr_size;

	return rockchip_vpu2_h264_enc_program(ctx, &src_buf->vb2_buf, &f);
}

/*
 * Program and start one frame: everything after the header block, the same
 * for the stateful and the stateless encoder.
 */
static int rockchip_vpu2_h264_enc_program(struct hantro_ctx *ctx,
					  struct vb2_buffer *src_buf,
					  const struct vepu2_h264_frame *f)
{
	struct hantro_dev *vpu = ctx->dev;
	u32 reg;

	/* Switch to H.264 encoder mode before writing registers */
	vepu_write_relaxed(vpu, VEPU_REG_ENCODE_FORMAT_H264,
			   VEPU_REG_ENCODE_START);

	rockchip_vpu2_h264_enc_set_src_img(vpu, ctx);
	rockchip_vpu2_h264_enc_set_buffers(vpu, ctx, src_buf, f);
	rockchip_vpu2_h264_enc_set_params(vpu, ctx, f);

	/*
	 * Data endianness. A 32-bit RGB pixel is one little-endian word, which
	 * the encoder reads with the 32-bit swap only (as Rockchip MPP's VEPU2
	 * format table sets it); YUV bytes take all three.
	 */
	reg = VEPU_REG_OUTPUT_SWAP32 |
	      VEPU_REG_OUTPUT_SWAP16 |
	      VEPU_REG_OUTPUT_SWAP8 |
	      VEPU_REG_INPUT_SWAP32;
	if (ctx->vpu_src_fmt->enc_fmt != ROCKCHIP_VPU_ENC_FMT_RGB888)
		reg |= VEPU_REG_INPUT_SWAP8 | VEPU_REG_INPUT_SWAP16;
	vepu_write(vpu, reg, VEPU_REG_DATA_ENDIAN);

	/*
	 * AXI bus configuration (0x0d8).
	 *
	 *  [31:24] AXI_CTRL_READ_ID: AXI read channel ID (0=default)
	 *  [23:16] AXI_CTRL_WRITE_ID: AXI write channel ID (0=default)
	 *  [13:8]  AXI_CTRL_BURST_LEN: Max burst length (16=optimal)
	 *  [2]     INCREMENT_MODE: 0=INCR, 1=single
	 *  [1]     BIRST_DISCARD: 0=normal
	 *  [0]     BIRST_DISABLE: 0=bursts enabled
	 */
	reg = VEPU_REG_AXI_CTRL_BURST_LEN(16);
	vepu_write_relaxed(vpu, reg, VEPU_REG_AXI_CTRL);

	/*
	 * Interrupt register (0x1b4).
	 *
	 *  [28] INTERRUPT_NON: Not-an-interrupt flag
	 *  [24] MV_WRITE_EN: Enable MV output write (0=disable)
	 *  [20] RECON_WRITE_DIS: Disable reconstructed frame write
	 *  [16] INTERRUPT_SLICE_READY_EN: Slice completion IRQ (0=disable)
	 *  [12] CLK_GATING_EN: Enable clock gating for power saving
	 *  [10] INTERRUPT_TIMEOUT_EN: Enable timeout IRQ
	 *
	 * Bits [6:0] of this register are the interrupt STATUS field --
	 * rockchip_vpu2_vepu_irq() reads VEPU_REG_INTERRUPT_FRAME_READY
	 * (bit 1) out of it to decide DONE vs ERROR. It is not an enable,
	 * and setting it here stops the block dead: the encoder accepts
	 * ENCODE_ENABLE, advances zero macroblocks, raises no interrupt of
	 * any kind (not frame-ready, not bus-error, not buffer-full) and
	 * stays busy until the SoC is power cycled -- neither this driver's
	 * .reset nor a module reload clears it. The JPEG path never writes
	 * this register at all, which is why only H.264 was affected.
	 *
	 * Never disable reconstructed frame write (needed for P-frame ref).
	 * MV write disabled (not needed for normal encoding).
	 */
	/*
	 * No INTERRUPT_TIMEOUT_EN: on the RK3399 a DDR rate switch stalls the
	 * VCODEC NIU for the retrain, the encoder's timeout fired inside that
	 * stall (status 0x1441) and the frame -- and with it the reference
	 * every later P frame predicts from -- was lost: 248 timeouts in 251
	 * iterations of 60 frames with the rate switched every 150 ms, none
	 * with it held. hantro_watchdog() still resets an encode that hangs.
	 */
	reg = VEPU_REG_CLK_GATING_EN;
	vepu_write_relaxed(vpu, reg, VEPU_REG_INTERRUPT);

	/*
	 * Start encoding: set dimensions, frame type, codec format,
	 * and enable bit.
	 *
	 * ENCODE_START register (0x19c):
	 *  [28:20] MB_HEIGHT: Frame height in macroblocks
	 *  [16:8]  MB_WIDTH: Frame width in macroblocks
	 *  [7:6]   FRAME_TYPE: 0=inter, 1=intra, 2=MVC inter
	 *  [5:4]   ENCODE_FORMAT: 2=JPEG, 3=H.264
	 *  [0]     ENCODE_ENABLE: Start encoding
	 */
	reg = VEPU_REG_MB_WIDTH(MB_WIDTH(ctx->src_fmt.width)) |
	      VEPU_REG_MB_HEIGHT(MB_HEIGHT(ctx->src_fmt.height)) |
	      (f->intra ? VEPU_REG_FRAME_TYPE_INTRA :
			  VEPU_REG_FRAME_TYPE_INTER) |
	      VEPU_REG_ENCODE_FORMAT_H264 |
	      VEPU_REG_ENCODE_ENABLE;

	/*
	 * frame_num / gop_counter / rec_cur are advanced in _done(), i.e. only
	 * for a frame the hardware actually finished. Advancing them here
	 * corrupted the encoder for every frame after ANY error: an errored
	 * frame still consumed a frame_num, leaving a gap against the SPS's
	 * gaps_in_frame_num_value_allowed_flag = 0, and still flipped rec_cur,
	 * so the next P-frame referenced a reconstruction buffer the failed
	 * frame never wrote. hantro_irq_done() calls .done only on
	 * VB2_BUF_STATE_DONE, and the watchdog path calls only .reset.
	 */

	/* Kick the watchdog and start encoding */
	hantro_end_prepare_run(ctx);
	vepu_write(vpu, reg, VEPU_REG_ENCODE_START);

	return 0;
}

void rockchip_vpu2_h264_enc_done(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct rockchip_vpu2_h264_enc_ctx *h264_ctx = get_h264_enc_ctx(ctx);
	struct vb2_v4l2_buffer *dst_buf = hantro_get_dst_buf(ctx);
	u32 stream_bits;
	u32 bytesused;

	/*
	 * VEPU_REG_STR_BUF_LIMIT contains the number of bits written
	 * by the hardware (slice data only). Convert to bytes.
	 */
	stream_bits = vepu_read(vpu, VEPU_REG_STR_BUF_LIMIT);
	bytesused = stream_bits / 8;

	/*
	 * Advance the per-frame state HERE, not in run(): this callback runs
	 * only for a frame the hardware finished. See the note in run().
	 */
	{
		s32 gop_size = h264_enc_get_ctrl_val(ctx,
					V4L2_CID_MPEG_VIDEO_GOP_SIZE, 30);

		h264_ctx->frame_num++;
		h264_ctx->gop_counter++;
		if (gop_size <= 0 ||
		    h264_ctx->gop_counter >= (u32)gop_size)
			h264_ctx->gop_counter = 0;

		/* Swap reconstruction buffers for double-buffering */
		h264_ctx->rec_cur ^= 1;
	}

	/*
	 * Total payload = software-written headers (SPS+PPS for IDR)
	 * plus hardware-written slice data. The header size was stored
	 * in the context by run() before the HW started.
	 */
	vb2_set_plane_payload(&dst_buf->vb2_buf, 0,
			      h264_ctx->hdr_bytes + bytesused);

	/*
	 * The frame type, as the VP8 encoder reports it: is_idr is still this
	 * frame's (run() sets it, and the next run() has not begun). Without
	 * it a client had to find the IDR slice in the bitstream itself.
	 */
	dst_buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			    V4L2_BUF_FLAG_BFRAME);
	dst_buf->flags |= h264_ctx->is_idr ? V4L2_BUF_FLAG_KEYFRAME :
					     V4L2_BUF_FLAG_PFRAME;

	/*
	 * Rate control feedback: read the QP sum to determine the actual
	 * average QP used by the encoder for this frame. This feeds into
	 * the next frame's QP decision.
	 *
	 * QP_SUM_DIV2 (0x0e8): Sum of QP values across all MBs, divided
	 * by 2. Actual sum = register_value * 2.
	 *
	 * RLC_SUM (0x0f8): Total RLC count (coefficients encoded),
	 * useful for complexity estimation.
	 *
	 * Only CBR runs this integrator. set_params() latched BOTH rc_cbr and
	 * rc_bitrate for the frame that just completed, so neither a
	 * BITRATE_MODE change nor a BITRATE change between run() and this IRQ
	 * can make done() score a frame against a controller -- or a target --
	 * it was not encoded under. Before rc_cbr, done() consulted only
	 * BITRATE (.min = 10000, so always > 0) and kept integrating in CQ
	 * mode: qp_adj was not applied while CQ was selected, but a CQ -> CBR
	 * switch mid-stream then applied the whole accumulated offset, up to
	 * +-10 QP, to the next P-frame. Before rc_bitrate, done() still
	 * re-read BITRATE, so a mid-GOP raise scored the finished frame as
	 * under budget and lowered QP for a frame it did not encode.
	 */
	if (h264_ctx->rc_cbr && h264_ctx->rc_bitrate > 0) {
		s64 budget = h264_ctx->rc_bitrate / DEFAULT_FPS;
		s64 actual = (s64)(h264_ctx->hdr_bytes + bytesused) * 8;
		s32 gop = h264_enc_get_ctrl_val(ctx,
						V4L2_CID_MPEG_VIDEO_GOP_SIZE, 30);
		s64 window = clamp_t(s32, gop, 8, DEFAULT_FPS);
		s64 target;

		/*
		 * Every frame, the I-frame included, enters the balance. The
		 * balance is bounded to one window either way, so a stretch
		 * the QP range cannot follow (QP 51 above the target on hard
		 * content) does not wind up into a long undershoot after it.
		 */
		h264_ctx->rc_balance = clamp_t(s64,
					       h264_ctx->rc_balance + actual - budget,
					       -budget * window, budget * window);

		/*
		 * Only P-frames step the QP. An I-frame is several P-frames'
		 * worth at the same QP; scored against a P budget it would
		 * raise the QP of the whole next GOP, and its excess is paid
		 * back through the balance instead. A P-frame is scored against
		 * the per-frame budget less the balance spread over the window,
		 * and the QP moves by the steps that close the gap: one QP per
		 * 2^(1/6) (about 9/8) of rate, up to 6 a frame, nothing inside
		 * 9/8 either way. The old controller stepped 1 or 2 QP a frame
		 * outside +-25% of a flat budget: a GOP's start took a second
		 * to settle (3.06 Mb/s in the first second at a 2 Mb/s target,
		 * 1080p testsrc2), and the rate sat anywhere in the +-25% band
		 * after.
		 */
		if (!h264_ctx->rc_intra && h264_ctx->prev_frame_bits > 0) {
			s32 step = 0;

			target = budget - div64_s64(h264_ctx->rc_balance, window);
			target = max_t(s64, target, budget / 8);

			while (step < 6 && actual * 8 > target * 9) {
				actual = div64_s64(actual * 8, 9);
				step++;
			}
			while (step > -6 && actual * 9 < target * 8) {
				actual = div64_s64(actual * 9, 8);
				step--;
			}

			h264_ctx->qp_adj = clamp_t(s32, h264_ctx->qp_adj + step,
						   RC_QP_MIN - h264_ctx->rc_base_qp,
						   RC_QP_MAX - h264_ctx->rc_base_qp);
		}
	}
	h264_ctx->prev_frame_bits = bytesused * 8;
}

int rockchip_vpu2_h264_enc_init(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct rockchip_vpu2_h264_enc_ctx *h264_ctx;
	size_t rec_size;
	size_t mv_out_size;
	int ret;
	int i;

	/*
	 * Allocate the encoder context structure.
	 * We store it in the h264_dec.priv aux_buf (encoder and decoder
	 * are mutually exclusive).
	 */
	ctx->h264_dec.priv.cpu = kzalloc(sizeof(*h264_ctx), GFP_KERNEL);
	if (!ctx->h264_dec.priv.cpu)
		return -ENOMEM;

	h264_ctx = get_h264_enc_ctx(ctx);

	/* Allocate DMA buffer for CABAC initialization table */
	h264_ctx->cabac_tbl.cpu = dma_alloc_coherent(vpu->dev,
						     CABAC_INIT_TABLE_SIZE,
						     &h264_ctx->cabac_tbl.dma,
						     GFP_KERNEL);
	if (!h264_ctx->cabac_tbl.cpu) {
		ret = -ENOMEM;
		goto err_free_ctx;
	}
	h264_ctx->cabac_tbl.size = CABAC_INIT_TABLE_SIZE;

	/* the slices signal cabac_init_idc 0 (ENC_CTRL0 CABAC_INIT_IDC) */
	rockchip_vpu2_h264_enc_fill_cabac(h264_ctx->cabac_tbl.cpu, 0);

	/*
	 * Allocate two reconstructed frame buffers for double-buffering.
	 * Each buffer holds one full-resolution NV12 frame (luma + chroma).
	 * Use FHD dimensions as the maximum since that is the VEPU2 encode
	 * limit for H.264.
	 */
	rec_size = ALIGN(FMT_FHD_WIDTH, MB_DIM) *
		   ALIGN(FMT_FHD_HEIGHT, MB_DIM) * 3 / 2;

	for (i = 0; i < 2; i++) {
		h264_ctx->rec_buf[i].cpu = dma_alloc_coherent(vpu->dev,
							      rec_size,
							      &h264_ctx->rec_buf[i].dma,
							      GFP_KERNEL);
		if (!h264_ctx->rec_buf[i].cpu) {
			ret = -ENOMEM;
			goto err_free_rec;
		}
		h264_ctx->rec_buf[i].size = rec_size;
	}

	/*
	 * Allocate MV output buffer. Size: 4 bytes per macroblock
	 * (2 components * 16 bits each). Even if MV write is disabled,
	 * the register must point to a valid address.
	 */
	mv_out_size = MB_WIDTH(FMT_FHD_WIDTH) * MB_HEIGHT(FMT_FHD_HEIGHT) * 4;
	h264_ctx->mv_out_buf.cpu = dma_alloc_coherent(vpu->dev, mv_out_size,
						       &h264_ctx->mv_out_buf.dma,
						       GFP_KERNEL);
	if (!h264_ctx->mv_out_buf.cpu) {
		ret = -ENOMEM;
		goto err_free_rec;
	}
	h264_ctx->mv_out_buf.size = mv_out_size;

	/* Initialize encoder state */
	rockchip_vpu2_h264_enc_reset_state(ctx);

	return 0;

err_free_rec:
	for (i = 0; i < 2; i++) {
		if (h264_ctx->rec_buf[i].cpu)
			dma_free_coherent(vpu->dev, h264_ctx->rec_buf[i].size,
					  h264_ctx->rec_buf[i].cpu,
					  h264_ctx->rec_buf[i].dma);
	}
	dma_free_coherent(vpu->dev, h264_ctx->cabac_tbl.size,
			  h264_ctx->cabac_tbl.cpu, h264_ctx->cabac_tbl.dma);
err_free_ctx:
	kfree(ctx->h264_dec.priv.cpu);
	ctx->h264_dec.priv.cpu = NULL;
	return ret;
}

/*
 * Return the per-SESSION sequencing state to its start-of-stream values.
 *
 * Called from .init, and from hantro_start_streaming() when the OUTPUT queue
 * starts. The second caller is the point: hantro_vq_is_coded() is
 * `ctx->is_encoder != V4L2_TYPE_IS_OUTPUT(q->type)`, so for an ENCODER only the
 * CAPTURE queue is the coded one and codec_ops->init / ->exit run only there.
 * An application that STREAMOFFs and STREAMONs just the OUTPUT queue -- the
 * ordinary way to change source without tearing down the encode session -- kept
 * frame_num, gop_counter, rec_cur and qp_adj from the previous run, so the
 * first frame of the new session was emitted as a P-frame with NO SPS and NO
 * PPS, predicting from the reconstruction buffer the PREVIOUS session wrote.
 *
 * Nothing .init allocated is touched here: the CABAC table, the reconstruction
 * buffers and the MV buffer all belong to the CAPTURE-queue lifetime and stay
 * valid across an OUTPUT restart.
 */
void rockchip_vpu2_h264_enc_reset_state(struct hantro_ctx *ctx)
{
	struct rockchip_vpu2_h264_enc_ctx *h264_ctx;

	if (!ctx->h264_dec.priv.cpu)
		return;

	h264_ctx = get_h264_enc_ctx(ctx);
	h264_ctx->frame_num = 0;
	h264_ctx->idr_pic_id = 0;
	h264_ctx->is_idr = false;
	h264_ctx->gop_counter = 0;
	h264_ctx->rec_cur = 0;
	h264_ctx->prev_frame_bits = 0;
	h264_ctx->qp_adj = 0;
	h264_ctx->rc_balance = 0;
	h264_ctx->hdr_bytes = 0;
}

void rockchip_vpu2_h264_enc_exit(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct rockchip_vpu2_h264_enc_ctx *h264_ctx;
	int i;

	if (!ctx->h264_dec.priv.cpu)
		return;

	h264_ctx = get_h264_enc_ctx(ctx);

	if (h264_ctx->mv_out_buf.cpu)
		dma_free_coherent(vpu->dev, h264_ctx->mv_out_buf.size,
				  h264_ctx->mv_out_buf.cpu,
				  h264_ctx->mv_out_buf.dma);

	for (i = 0; i < 2; i++) {
		if (h264_ctx->rec_buf[i].cpu)
			dma_free_coherent(vpu->dev, h264_ctx->rec_buf[i].size,
					  h264_ctx->rec_buf[i].cpu,
					  h264_ctx->rec_buf[i].dma);
	}

	if (h264_ctx->cabac_tbl.cpu)
		dma_free_coherent(vpu->dev, h264_ctx->cabac_tbl.size,
				  h264_ctx->cabac_tbl.cpu,
				  h264_ctx->cabac_tbl.dma);

	kfree(ctx->h264_dec.priv.cpu);
	ctx->h264_dec.priv.cpu = NULL;
}

/*
 * Stateless encoder (hantro.h264_enc_stateless=1): the V4L2 H.264 encode
 * core owns the parameter sets, the reference list and the rate control,
 * and writes SPS/PPS (and AUD) into the CAPTURE buffer through its RBSP
 * writer. This block writes the slice header itself, so everything the core
 * asks for has to fit the slice header the block emits:
 *
 *  - frame_num at 16 bits (log2_max_frame_num 16), see
 *    H264_LOG2_MAX_FRAME_NUM_MINUS4;
 *  - no picture order count fields: pic_order_cnt_type 2;
 *  - idr_pic_id in 4 bits, nal_ref_idc 1, one reference, no active-count
 *    override, no long-term marking;
 *  - the deblocking fields always present, so the PPS must say so;
 *  - Baseline or Main only: no 8x8 transform, no weighted prediction.
 *
 * state_constrain() rewrites a request to that; the core returns the
 * rewritten values to userspace through the controls.
 */

static int vepu2_h264_sl_state_constrain(struct v4l2_h264_enc *enc,
					 struct v4l2_h264_enc_state *state)
{
	struct v4l2_ctrl_h264_sps *sps = &state->sps;
	struct v4l2_ctrl_h264_pps *pps = &state->pps;
	struct v4l2_ctrl_h264_encode_params *encode = &state->encode;

	/* SPS */

	if (sps->profile_idc != 66 && sps->profile_idc != 77) {
		sps->profile_idc =
			pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE ?
			77 : 66;
		sps->constraint_set_flags &= V4L2_H264_SPS_CONSTRAINT_SET3_FLAG;
	}

	if (V4L2_H264_SPS_HAS_CHROMA_FORMAT(sps)) {
		sps->chroma_format_idc = 1;
		sps->flags &= ~V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE;
		sps->bit_depth_luma_minus8 = 0;
		sps->bit_depth_chroma_minus8 = 0;
		sps->flags &= ~V4L2_H264_SPS_FLAG_QPPRIME_Y_ZERO_TRANSFORM_BYPASS;
	}

	sps->log2_max_frame_num_minus4 = H264_LOG2_MAX_FRAME_NUM_MINUS4;
	sps->pic_order_cnt_type = 2;

	if (sps->max_num_ref_frames > 1)
		sps->max_num_ref_frames = 1;

	sps->flags &= ~(V4L2_H264_SPS_FLAG_GAPS_IN_FRAME_NUM_VALUE_ALLOWED |
			V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD);
	sps->flags |= V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY |
		      V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE;

	/* PPS */

	/* Baseline has no CABAC. */
	if (sps->profile_idc == 66)
		pps->flags &= ~V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;

	pps->flags &= ~(V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT |
			V4L2_H264_PPS_FLAG_WEIGHTED_PRED |
			V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT |
			V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE |
			V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT);
	pps->flags |= V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT;

	pps->num_slice_groups_minus1 = 0;
	pps->num_ref_idx_l0_default_active_minus1 = 0;
	pps->num_ref_idx_l1_default_active_minus1 = 0;
	pps->weighted_bipred_idc = 0;
	pps->chroma_qp_index_offset = clamp_t(s8, pps->chroma_qp_index_offset,
					      -12, 12);
	pps->second_chroma_qp_index_offset = pps->chroma_qp_index_offset;

	/* Encode */

	/* The block marks every picture it writes as a reference. */
	encode->nal_ref_idc = 1;
	encode->pic_parameter_set_id = pps->pic_parameter_set_id;
	encode->colour_plane_id = 0;

	/*
	 * slice_type needs nothing here: the core has already mapped SI/SP to
	 * I/P and refused B (no V4L2_H264_ENC_FLAG_INTER_BIPRED) with -EINVAL.
	 */

	encode->idr_pic_id &= 0xf;

	if (encode->flags & V4L2_H264_ENCODE_FLAG_NUM_REF_IDX_ACTIVE_OVERRIDE) {
		encode->flags &= ~V4L2_H264_ENCODE_FLAG_NUM_REF_IDX_ACTIVE_OVERRIDE;
		encode->num_ref_idx_l0_active_minus1 = 0;
		encode->num_ref_idx_l1_active_minus1 = 0;
	}

	encode->flags &= ~(V4L2_H264_ENCODE_FLAG_FIELD_PIC |
			   V4L2_H264_ENCODE_FLAG_BOTTOM_FIELD |
			   V4L2_H264_ENCODE_FLAG_NO_OUTPUT_OF_PRIOR_PICS |
			   V4L2_H264_ENCODE_FLAG_LONG_TERM_REFERENCE);

	if (encode->cabac_init_idc > 2)
		encode->cabac_init_idc = 2;
	if (encode->disable_deblocking_filter_idc > 2)
		encode->disable_deblocking_filter_idc = 0;
	encode->slice_alpha_c0_offset_div2 =
		clamp_t(s8, encode->slice_alpha_c0_offset_div2, -6, 6);
	encode->slice_beta_offset_div2 =
		clamp_t(s8, encode->slice_beta_offset_div2, -6, 6);

	return 0;
}

static u32 vepu2_h264_sl_rec_size(struct hantro_ctx *ctx)
{
	return ALIGN(ctx->src_fmt.width, MB_DIM) *
	       ALIGN(ctx->src_fmt.height, MB_DIM) * 3 / 2;
}

static int vepu2_h264_sl_rec_buffer_alloc(struct v4l2_h264_enc *enc,
					  struct v4l2_h264_enc_rec_buffer *buffer)
{
	struct hantro_ctx *ctx = enc->private_data;
	struct hantro_aux_buf *rec;

	rec = kzalloc(sizeof(*rec), GFP_KERNEL);
	if (!rec)
		return -ENOMEM;

	rec->size = vepu2_h264_sl_rec_size(ctx);
	rec->cpu = dma_alloc_coherent(ctx->dev->dev, rec->size, &rec->dma,
				      GFP_KERNEL);
	if (!rec->cpu) {
		kfree(rec);
		return -ENOMEM;
	}

	buffer->private_data = rec;

	return 0;
}

static int vepu2_h264_sl_rec_buffer_free(struct v4l2_h264_enc *enc,
					 struct v4l2_h264_enc_rec_buffer *buffer)
{
	struct hantro_ctx *ctx = enc->private_data;
	struct hantro_aux_buf *rec = buffer->private_data;

	if (!rec)
		return -EINVAL;

	dma_free_coherent(ctx->dev->dev, rec->size, rec->cpu, rec->dma);
	kfree(rec);
	buffer->private_data = NULL;

	return 0;
}

static const struct v4l2_h264_enc_ops vepu2_h264_sl_enc_ops = {
	.state_constrain	= vepu2_h264_sl_state_constrain,
	.rec_buffer_alloc	= vepu2_h264_sl_rec_buffer_alloc,
	.rec_buffer_free	= vepu2_h264_sl_rec_buffer_free,
};

static void vepu2_h264_sl_free_aux(struct hantro_ctx *ctx)
{
	struct hantro_h264_enc_hw_ctx *h264 = &ctx->h264_enc;
	struct device *dev = ctx->dev->dev;

	if (h264->mv_out.cpu)
		dma_free_coherent(dev, h264->mv_out.size, h264->mv_out.cpu,
				  h264->mv_out.dma);
	h264->mv_out.cpu = NULL;

	if (h264->cabac_tbl.cpu)
		dma_free_coherent(dev, h264->cabac_tbl.size,
				  h264->cabac_tbl.cpu, h264->cabac_tbl.dma);
	h264->cabac_tbl.cpu = NULL;
}

int rockchip_vpu2_h264_sl_enc_init(struct hantro_ctx *ctx)
{
	struct hantro_h264_enc_hw_ctx *h264 = &ctx->h264_enc;
	struct v4l2_h264_enc *enc = &h264->enc;
	struct device *dev = ctx->dev->dev;
	int ret;

	memset(h264, 0, sizeof(*h264));

	h264->cabac_tbl.size = CABAC_INIT_TABLE_SIZE;
	h264->cabac_tbl.cpu = dma_alloc_coherent(dev, h264->cabac_tbl.size,
						 &h264->cabac_tbl.dma,
						 GFP_KERNEL);
	if (!h264->cabac_tbl.cpu)
		return -ENOMEM;
	rockchip_vpu2_h264_enc_fill_cabac(h264->cabac_tbl.cpu, 0);
	h264->cabac_init_idc = 0;

	/* 4 bytes a macroblock; the block needs the address even unwritten */
	h264->mv_out.size = MB_WIDTH(ctx->src_fmt.width) *
			    MB_HEIGHT(ctx->src_fmt.height) * 4;
	h264->mv_out.cpu = dma_alloc_coherent(dev, h264->mv_out.size,
					      &h264->mv_out.dma, GFP_KERNEL);
	if (!h264->mv_out.cpu) {
		ret = -ENOMEM;
		goto err_free;
	}

	enc->ops = &vepu2_h264_sl_enc_ops;
	enc->private_data = ctx;
	enc->format_mplane = &ctx->dst_fmt;
	enc->timeperframe = &ctx->dst_timeperframe;
	enc->ctrl_handler = &ctx->ctrl_handler;
	enc->ref_slots_count_init = 1;
	enc->flags = V4L2_H264_ENC_FLAG_INTER_PRED |
		     V4L2_H264_ENC_FLAG_HW_SLICE_HEADER;

	ret = v4l2_h264_enc_init(enc);
	if (ret)
		goto err_free;

	return 0;

err_free:
	vepu2_h264_sl_free_aux(ctx);
	return ret;
}

void rockchip_vpu2_h264_sl_enc_exit(struct hantro_ctx *ctx)
{
	v4l2_h264_enc_exit(&ctx->h264_enc.enc);
	vepu2_h264_sl_free_aux(ctx);
}

int rockchip_vpu2_h264_sl_enc_run(struct hantro_ctx *ctx)
{
	struct hantro_h264_enc_hw_ctx *h264 = &ctx->h264_enc;
	struct v4l2_h264_enc *enc = &h264->enc;
	const struct v4l2_h264_enc_state *state = &enc->state_active;
	const struct v4l2_ctrl_h264_pps *pps = &state->pps;
	const struct v4l2_ctrl_h264_encode_params *encode = &state->encode;
	const struct v4l2_h264_enc_ref *ref = &enc->ref;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct vepu2_h264_frame f = {};
	struct hantro_aux_buf *rec, *ref_buf;
	unsigned int size, nal_len, hdr_size;
	u8 *dst;
	int ret;

	src_buf = hantro_get_src_buf(ctx);
	dst_buf = hantro_get_dst_buf(ctx);

	/*
	 * The core writes the parameter sets with the CPU, and this function
	 * the slice's start code: the CAPTURE buffer needs a kernel mapping and
	 * room for both. Refused before hantro_start_prepare_run(), as the
	 * stateful run() does, so a refused job has armed no watchdog.
	 */
	dst = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
	size = vb2_plane_size(&dst_buf->vb2_buf, 0);
	if (!dst || size <= H264_HDR_RESERVE) {
		vpu_err("H.264 CAPTURE buffer unusable: vaddr=%p size=%u (needs a CPU mapping and > %d bytes)\n",
			dst, size, H264_HDR_RESERVE);
		return -ENOMEM;
	}

	hantro_start_prepare_run(ctx);

	ret = v4l2_h264_enc_step(enc, dst_buf);
	if (ret)
		goto err_abort;

	/*
	 * The block emits the slice NAL byte but no start code, and its output
	 * address ignores the low 3 bits: pad what the core wrote to an 8-byte
	 * boundary whose last four bytes are the slice's start code (the zeros
	 * before it are Annex B leading_zero_8bits).
	 */
	nal_len = v4l2_h264_enc_rbsp_bytes_count(&enc->rbsp);
	hdr_size = ALIGN(nal_len + 4, 8);
	if (hdr_size + H264_HDR_RESERVE > size) {
		ret = -ENOSPC;
		goto err_abort;
	}
	memset(dst + nal_len, 0, hdr_size - nal_len);
	dst[hdr_size - 1] = 0x01;
	h264->hdr_bytes = hdr_size;

	f.intra = encode->slice_type == V4L2_H264_SLICE_TYPE_I;
	f.pps_init_qp = 26 + pps->pic_init_qp_minus26;
	f.qp = f.pps_init_qp + encode->slice_qp_delta;
	f.cabac = pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;
	f.constrained_intra = pps->flags &
			      V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED;
	f.pps_id = pps->pic_parameter_set_id;
	f.cabac_init_idc = encode->cabac_init_idc;
	f.deblock_mode = encode->disable_deblocking_filter_idc;
	f.alpha_div2 = encode->slice_alpha_c0_offset_div2;
	f.beta_div2 = encode->slice_beta_offset_div2;
	f.chroma_qp_offset = pps->chroma_qp_index_offset;
	f.idr_pic_id = encode->idr_pic_id;
	f.frame_num = encode->frame_num & H264_MAX_FRAME_NUM_MASK;

	/* The table's inter rows are those of the slice's cabac_init_idc. */
	if (f.cabac && f.cabac_init_idc != h264->cabac_init_idc) {
		rockchip_vpu2_h264_enc_fill_cabac(h264->cabac_tbl.cpu,
						  f.cabac_init_idc);
		h264->cabac_init_idc = f.cabac_init_idc;
	}

	rec = ref->buffer_current.private_data;
	if (WARN_ON(!rec)) {
		ret = -EINVAL;
		goto err_abort;
	}

	if (f.intra) {
		ref_buf = rec;
	} else {
		if (!ref->l0_active_count) {
			ret = -EINVAL;
			goto err_abort;
		}
		ref_buf = ref->buffers[ref->l0[0].index].private_data;
		if (WARN_ON(!ref_buf)) {
			ret = -EINVAL;
			goto err_abort;
		}
	}

	/*
	 * The buffers were sized for the format when they were allocated; a
	 * larger frame would make the block write past them.
	 */
	if (rec->size < vepu2_h264_sl_rec_size(ctx) ||
	    ref_buf->size < vepu2_h264_sl_rec_size(ctx) ||
	    h264->mv_out.size < MB_WIDTH(ctx->src_fmt.width) *
				MB_HEIGHT(ctx->src_fmt.height) * 4) {
		ret = -EINVAL;
		goto err_abort;
	}

	f.rec = rec->dma;
	f.ref = ref_buf->dma;
	f.rec_luma_size = ALIGN(ctx->src_fmt.width, MB_DIM) *
			  ALIGN(ctx->src_fmt.height, MB_DIM);
	f.mv_out = h264->mv_out.dma;
	f.cabac_tbl = h264->cabac_tbl.dma;
	f.out = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	f.out_size = size;
	f.hdr_size = hdr_size;

	return rockchip_vpu2_h264_enc_program(ctx, &src_buf->vb2_buf, &f);

err_abort:
	hantro_abort_prepare_run(ctx);
	return ret;
}

void rockchip_vpu2_h264_sl_enc_done(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_h264_enc_hw_ctx *h264 = &ctx->h264_enc;
	struct v4l2_h264_enc *enc = &h264->enc;
	const struct v4l2_ctrl_h264_encode_params *encode =
		&enc->state_active.encode;
	struct vb2_v4l2_buffer *dst_buf = hantro_get_dst_buf(ctx);
	u32 bytesused;

	/* VEPU_REG_STR_BUF_LIMIT reads back the bits the block wrote */
	bytesused = vepu_read(vpu, VEPU_REG_STR_BUF_LIMIT) / 8;
	vb2_set_plane_payload(&dst_buf->vb2_buf, 0,
			      h264->hdr_bytes + bytesused);

	dst_buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			    V4L2_BUF_FLAG_BFRAME);
	dst_buf->flags |= encode->slice_type == V4L2_H264_SLICE_TYPE_I ?
			  V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;

	v4l2_h264_enc_complete(enc, dst_buf);
}
