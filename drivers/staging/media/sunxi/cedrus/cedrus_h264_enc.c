// SPDX-License-Identifier: GPL-2.0
/*
 * Cedrus VPU driver - H.264 (AVC) Encoder
 *
 * Copyright (C) 2026 Libre Computer Project
 *
 * Based on reverse engineering by:
 *   Jens Kuske <jenskuske@gmail.com>
 *   Luc Verhaegen <libv@skynet.be>
 * Via the cedarx_h264_encoder project (GPL-2.0).
 *
 * Hardware: Allwinner H3/H5 Video Engine AVC encoder subengine
 * Registers: ISP at 0xA00, AVC encoder at 0xB00
 *
 * Capabilities:
 *   - H.264 Baseline/Main profile encode
 *   - I and P frames (no B frames)
 *   - CAVLC and CABAC entropy coding
 *   - Up to 1080p (hardware limit)
 *   - NV12 input
 *   - Constant QP mode (rate control registers exist but are untested)
 *   - Motion estimation (configurable search range)
 *
 * Architecture:
 *   This is a V4L2 M2M stateful encoder. It creates a second video device
 *   node (/dev/videoN) separate from the existing decoder. The encoder and
 *   decoder share the same VE hardware block but use different register
 *   banks (0x200 for decode, 0xA00+0xB00 for encode) and cannot run
 *   concurrently (single VE instance with shared IRQ).
 *
 * Encoding flow (per frame):
 *   1. Program ISP registers with input buffer addresses and dimensions
 *   2. Program VLE (bitstream output) buffer addresses
 *   3. Write SPS/PPS/slice header via VLE put_bits interface
 *   4. Set encoder parameters (QP, frame type, entropy mode)
 *   5. Program reference/reconstructed frame buffer addresses
 *   6. Trigger encoding (VE_AVC_TRIGGER = 0x08)
 *   7. Wait for IRQ (encode done / error)
 *   8. Read encoded bitstream length from VE_AVC_VLE_LENGTH
 *   9. Swap reference frame ping-pong buffers
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/types.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>

#include "cedrus.h"
#include "cedrus_h264_enc.h"
#include "cedrus_regs.h"

/*
 * On the H5 (VE version 0x1718) the encoder's address registers hold the
 * bus address in 256-byte units: a register value v makes the engine
 * access bus address v << 8 (truncated to 32 bits). Measured 2026-11-19 on
 * the bench H5 with reserved canary windows: VLE value 0x00001000 put the
 * bitstream at bus 0x00100000, 0x40000000 and 0x71000000 at bus 0.
 * Every buffer the engine addresses is therefore 256-byte aligned.
 *
 * The H3's older engine (VE version 0x1680) takes plain bus addresses
 * there: given the shifted form it wrote into the bottom of DRAM, where the
 * 32-bit kernel's text lives, and the kernel oopsed on its own code.
 * The shift is a property of the SoC (CEDRUS_CAPABILITY_ENC_ADDR_SHIFT8).
 */
#define CEDRUS_ENC_ADDR_SHIFT	8

/*
 * AVC-block address registers take the SoC's form; the ISP block's
 * address registers (0xa70-0xa80) take plain bus addresses on both -- shifted,
 * the H5's ISP read from the wrong place.
 */
static void cedrus_enc_write_addr(struct cedrus_dev *dev, u32 reg,
				  dma_addr_t addr)
{
	unsigned int shift = dev->capabilities & CEDRUS_CAPABILITY_ENC_ADDR_SHIFT8 ?
			     CEDRUS_ENC_ADDR_SHIFT : 0;

	WARN_ON_ONCE(addr & (BIT(CEDRUS_ENC_ADDR_SHIFT) - 1) &&
		     reg != VE_AVC_VLE_END);
	cedrus_write(dev, reg, (u32)(addr >> shift));
}

/*
 * Wait for VLE put_bits ready status bit before writing bitstream data.
 * The hardware sets bit 9 of VE_AVC_STATUS when the VLE is ready to
 * accept the next put_bits command.
 */
int cedrus_h264_enc_vle_wait(struct cedrus_dev *dev)
{
	u32 status;
	int i;

	for (i = 0; i < 10000; i++) {
		status = cedrus_read(dev, VE_AVC_STATUS);
		if (status & VE_AVC_STATUS_PUT_BITS_READY)
			return 0;
	}

	v4l2_err(&dev->v4l2_dev, "VLE put_bits timeout\n");
	return -ETIMEDOUT;
}

/*
 * Write arbitrary bits to the VLE bitstream output.
 * The hardware VLE accepts up to 31 bits per write via the put_bits
 * trigger mechanism.
 *
 * @data: bits to write (MSB-aligned within the used bit count)
 * @nbits: number of bits to write (1-31)
 */
void cedrus_h264_enc_put_bits(struct cedrus_dev *dev, u32 data, int nbits)
{

	cedrus_h264_enc_vle_wait(dev);
	cedrus_write(dev, VE_AVC_BASIC_BITS, data);
	cedrus_write(dev, VE_AVC_TRIGGER,
		     VE_AVC_TRIGGER_PUT_BITS(nbits));
}

/*
 * Write an unsigned Exp-Golomb coded value to the bitstream.
 * H.264 uses Exp-Golomb coding for most syntax elements in SPS/PPS/slice.
 *
 * The codeword is (len - 1) zeros followed by the len-bit value val + 1.
 * One VE_AVC_TRIGGER_PUT_BITS write carries at most 31 bits (its length
 * field is 5 bits wide), so a longer codeword -- val >= 65535, e.g.
 * idr_pic_id 65535 -- writes its leading zeros separately.
 */
static void cedrus_h264_enc_put_ue(struct cedrus_dev *dev, u32 val)
{
	int len;

	val++;
	len = 32 - __builtin_clz(val);
	if (2 * len - 1 <= 31) {
		cedrus_h264_enc_put_bits(dev, val, 2 * len - 1);
		return;
	}
	cedrus_h264_enc_put_bits(dev, 0, len - 1);
	cedrus_h264_enc_put_bits(dev, val, len);
}

/*
 * Write a signed Exp-Golomb coded value to the bitstream.
 */
static void cedrus_h264_enc_put_se(struct cedrus_dev *dev, s32 val)
{
	/* H.264 9.1.1: k > 0 -> 2k - 1, k <= 0 -> -2k */
	u32 mapped = val > 0 ? 2 * (u32)val - 1 : 2 * (u32)(-val);

	cedrus_h264_enc_put_ue(dev, mapped);
}

/*
 * Turn the VLE's emulation prevention on or off: off for bits that are not
 * RBSP (a start code, a NAL unit header).
 */
void cedrus_h264_enc_emulation_prevention(struct cedrus_dev *dev, bool on)
{
	u32 param = cedrus_read(dev, VE_AVC_PARAM);

	if (on)
		param &= ~VE_AVC_PARAM_DISABLE_EMULATION_PREV;
	else
		param |= VE_AVC_PARAM_DISABLE_EMULATION_PREV;
	cedrus_write(dev, VE_AVC_PARAM, param);
}

/*
 * Write NAL unit start code (00 00 01) and NAL header.
 * Temporarily disables emulation prevention so the start code is written
 * verbatim.
 */
static void cedrus_h264_enc_nal_start(struct cedrus_dev *dev,
				      u8 ref_idc, u8 nal_type)
{
	u32 param;

	/* Disable emulation prevention for start code */
	param = cedrus_read(dev, VE_AVC_PARAM);
	cedrus_write(dev, VE_AVC_PARAM,
		     param | VE_AVC_PARAM_DISABLE_EMULATION_PREV);

	/* 00 00 01 start code (24 zero bits then 1 byte header) */
	cedrus_h264_enc_put_bits(dev, 0, 24);
	cedrus_h264_enc_put_bits(dev,
				 0x100 | ((ref_idc & 0x03) << 5) |
				 (nal_type & 0x1f),
				 16);

	/* Re-enable emulation prevention */
	cedrus_write(dev, VE_AVC_PARAM,
		     param & ~VE_AVC_PARAM_DISABLE_EMULATION_PREV);
}

/*
 * Write RBSP trailing bits to byte-align the bitstream.
 */
static void cedrus_h264_enc_rbsp_trailing(struct cedrus_dev *dev)
{
	u32 len;
	int pad;

	len = cedrus_read(dev, VE_AVC_VLE_LENGTH);
	/* stop bit, then zero bits up to the next byte boundary */
	pad = (8 - ((len + 1) & 0x7)) & 0x7;
	cedrus_h264_enc_put_bits(dev, 1 << pad, pad + 1);
}

/*
 * Write Sequence Parameter Set (SPS) NAL unit.
 */
static void cedrus_h264_enc_write_sps(struct cedrus_dev *dev,
				      struct cedrus_h264_enc_ctx *enc)
{
	unsigned int width_mb = DIV_ROUND_UP(enc->width, 16);
	unsigned int height_mb = DIV_ROUND_UP(enc->height, 16);
	unsigned int width_crop = 0;
	unsigned int height_crop = 0;

	/*
	 * frame_crop_*_offset counts CropUnitX/Y = 2 pixels for 4:2:0 with
	 * frame_mbs_only_flag (H.264 7.4.2.1.1): 1080 lines crop 8, coded 4.
	 */
	if (enc->width & 0x0f)
		width_crop = (0x10 - (enc->width & 0x0f)) / 2;
	if (enc->height & 0x0f)
		height_crop = (0x10 - (enc->height & 0x0f)) / 2;

	/* nal_ref_idc=3, nal_unit_type=7 (SPS) */
	cedrus_h264_enc_nal_start(dev, 3, 7);

	/* profile_idc */
	cedrus_h264_enc_put_bits(dev, enc->profile_idc, 8);
	/* constraint_set flags (none) */
	cedrus_h264_enc_put_bits(dev, 0, 8);
	/* level_idc */
	cedrus_h264_enc_put_bits(dev, enc->level_idc, 8);

	/* seq_parameter_set_id = 0 */
	cedrus_h264_enc_put_ue(dev, 0);
	/* log2_max_frame_num_minus4 = 0 (max_frame_num = 16) */
	cedrus_h264_enc_put_ue(dev, 0);
	/* pic_order_cnt_type = 2 (no POC, implicit from frame_num) */
	cedrus_h264_enc_put_ue(dev, 2);
	/* max_num_ref_frames = 1 */
	cedrus_h264_enc_put_ue(dev, 1);
	/* gaps_in_frame_num_value_allowed_flag = 0 */
	cedrus_h264_enc_put_bits(dev, 0, 1);
	/* pic_width_in_mbs_minus1 */
	cedrus_h264_enc_put_ue(dev, width_mb - 1);
	/* pic_height_in_map_units_minus1 */
	cedrus_h264_enc_put_ue(dev, height_mb - 1);
	/* frame_mbs_only_flag = 1 */
	cedrus_h264_enc_put_bits(dev, 1, 1);
	/* direct_8x8_inference_flag = 0 */
	cedrus_h264_enc_put_bits(dev, 0, 1);

	/* frame_cropping */
	if (width_crop || height_crop) {
		cedrus_h264_enc_put_bits(dev, 1, 1);
		cedrus_h264_enc_put_ue(dev, 0);
		cedrus_h264_enc_put_ue(dev, width_crop);
		cedrus_h264_enc_put_ue(dev, 0);
		cedrus_h264_enc_put_ue(dev, height_crop);
	} else {
		cedrus_h264_enc_put_bits(dev, 0, 1);
	}

	/* vui_parameters_present_flag = 0 */
	cedrus_h264_enc_put_bits(dev, 0, 1);

	cedrus_h264_enc_rbsp_trailing(dev);
}

/*
 * Write Picture Parameter Set (PPS) NAL unit.
 */
static void cedrus_h264_enc_write_pps(struct cedrus_dev *dev,
				      struct cedrus_h264_enc_ctx *enc)
{
	/* nal_ref_idc=3, nal_unit_type=8 (PPS) */
	cedrus_h264_enc_nal_start(dev, 3, 8);

	/* pic_parameter_set_id = 0 */
	cedrus_h264_enc_put_ue(dev, 0);
	/* seq_parameter_set_id = 0 */
	cedrus_h264_enc_put_ue(dev, 0);

	/* entropy_coding_mode_flag */
	cedrus_h264_enc_put_bits(dev, enc->cabac ? 1 : 0, 1);

	/* bottom_field_pic_order_in_frame_present_flag = 0 */
	cedrus_h264_enc_put_bits(dev, 0, 1);
	/* num_slice_groups_minus1 = 0 */
	cedrus_h264_enc_put_ue(dev, 0);
	/* num_ref_idx_l0_default_active_minus1 = 0 */
	cedrus_h264_enc_put_ue(dev, 0);
	/* num_ref_idx_l1_default_active_minus1 = 0 */
	cedrus_h264_enc_put_ue(dev, 0);
	/* weighted_pred_flag = 0 */
	cedrus_h264_enc_put_bits(dev, 0, 1);
	/* weighted_bipred_idc = 0 */
	cedrus_h264_enc_put_bits(dev, 0, 2);

	/*
	 * pic_init_qp_minus26 / pic_init_qs_minus26 = 0: each slice carries
	 * its QP as slice_qp_delta, so the QP can change between frames.
	 */
	cedrus_h264_enc_put_se(dev, 0);
	cedrus_h264_enc_put_se(dev, 0);
	/* chroma_qp_index_offset = 4 */
	cedrus_h264_enc_put_se(dev, 4);

	/* deblocking_filter_control_present_flag = 1 */
	cedrus_h264_enc_put_bits(dev, 1, 1);
	/* constrained_intra_pred_flag = 0 */
	cedrus_h264_enc_put_bits(dev, 0, 1);
	/* redundant_pic_cnt_present_flag = 0 */
	cedrus_h264_enc_put_bits(dev, 0, 1);

	cedrus_h264_enc_rbsp_trailing(dev);
}

/*
 * Write slice header.
 */
static void cedrus_h264_enc_write_slice_header(struct cedrus_dev *dev,
					       struct cedrus_h264_enc_ctx *enc,
					       bool is_idr)
{
	if (is_idr)
		/* nal_ref_idc=3, nal_unit_type=5 (IDR) */
		cedrus_h264_enc_nal_start(dev, 3, 5);
	else
		/* nal_ref_idc=2, nal_unit_type=1 (non-IDR) */
		cedrus_h264_enc_nal_start(dev, 2, 1);

	/* first_mb_in_slice = 0 */
	cedrus_h264_enc_put_ue(dev, 0);
	/* slice_type: 2 = I, 0 = P */
	cedrus_h264_enc_put_ue(dev, is_idr ? 2 : 0);
	/* pic_parameter_set_id = 0 */
	cedrus_h264_enc_put_ue(dev, 0);

	/* frame_num (4 bits, log2_max_frame_num_minus4 = 0 -> 4 bits) */
	cedrus_h264_enc_put_bits(dev, enc->p_count & 0x0f, 4);

	if (is_idr) {
		/* idr_pic_id: differs between consecutive IDRs */
		cedrus_h264_enc_put_ue(dev, enc->idr_pic_id);
		/* no_output_of_prior_pics_flag = 0 */
		cedrus_h264_enc_put_bits(dev, 0, 1);
		/* long_term_reference_flag = 0 */
		cedrus_h264_enc_put_bits(dev, 0, 1);
	} else {
		/* num_ref_idx_active_override_flag = 0 */
		cedrus_h264_enc_put_bits(dev, 0, 1);
		/* ref_pic_list_modification_flag_l0 = 0 */
		cedrus_h264_enc_put_bits(dev, 0, 1);
		/* adaptive_ref_pic_marking_mode_flag = 0 */
		cedrus_h264_enc_put_bits(dev, 0, 1);
		if (enc->cabac)
			/* cabac_init_idc = 0 */
			cedrus_h264_enc_put_ue(dev, 0);
	}

	/* slice_qp_delta: QP relative to the PPS's pic_init_qp (26) */
	cedrus_h264_enc_put_se(dev, (s32)enc->qp - 26);

	/* deblocking filter params (present because deblocking control = 1) */
	/* disable_deblocking_filter_idc = 0 */
	cedrus_h264_enc_put_ue(dev, 0);
	/* slice_alpha_c0_offset_div2 = 0 */
	cedrus_h264_enc_put_se(dev, 0);
	/* slice_beta_offset_div2 = 0 */
	cedrus_h264_enc_put_se(dev, 0);
}

/*
 * Program ISP registers for input frame.
 */
static void cedrus_h264_enc_setup_isp(struct cedrus_dev *dev,
				      struct cedrus_h264_enc_ctx *enc,
				      dma_addr_t luma_addr,
				      dma_addr_t chroma_addr)
{
	unsigned int width_mb = DIV_ROUND_UP(enc->width, 16);
	unsigned int height_mb = DIV_ROUND_UP(enc->height, 16);
	unsigned int stride_mb = width_mb;

	cedrus_write(dev, VE_ISP_INPUT_STRIDE, stride_mb << 16);
	cedrus_write(dev, VE_ISP_MB_STRIDE, stride_mb);
	cedrus_write(dev, VE_ISP_INPUT_SIZE,
		     (width_mb << 16) | height_mb);
	/*
	 * On the H5 the engine reads the scaler size in 8-pixel units, not
	 * macroblocks: given MB counts it coded a quarter-size picture (row 0
	 * switched to vertical prediction at MB width / 2), and halving them
	 * halved the coded size again. Whole macroblocks: 1080 lines are 68
	 * MBs, 136 units, not DIV_ROUND_UP(1080, 8) = 135.
	 */
	cedrus_write(dev, VE_ISP_SCALER_SIZE,
		     (2 * height_mb << 16) | (2 * width_mb));
	/*
	 * The input format; the stride stays in macroblocks for packed RGB
	 * too (the ISP scales it by the pixel size), and the ISP converts RGB
	 * to BT.601 limited-range Y'CbCr itself.
	 */
	cedrus_write(dev, VE_ISP_CTRL,
		     VE_ISP_CTRL_INPUT_FMT(enc->rgb ? VE_ISP_INPUT_FMT_BGRX8888 :
						      VE_ISP_INPUT_FMT_NV12));
	cedrus_write(dev, VE_ISP_INPUT_LUMA, luma_addr);
	cedrus_write(dev, VE_ISP_INPUT_CHROMA, chroma_addr);
}

static void *cedrus_h264_enc_alloc(struct cedrus_dev *dev, size_t size,
				   dma_addr_t *dma)
{
	return dma_alloc_coherent(dev->dev, size, dma, GFP_KERNEL);
}

static void cedrus_h264_enc_free(struct cedrus_dev *dev, size_t size,
				 void *cpu, dma_addr_t dma)
{
	if (cpu)
		dma_free_coherent(dev->dev, size, cpu, dma);
}

/*
 * The engine writes a little past the reference luma area it is given:
 * 608 bytes on a busy 1080p P frame. At 1080p, ALIGN(1080, 64) = 1088
 * rows is exactly the coded height, so with the chroma right after the
 * luma those bytes overwrote the first chroma tiles. The corrupt
 * reference spread through motion compensation, and P frames decoded
 * with wrong colour until the next IDR. 128 spare rows keep the
 * overrun off the chroma.
 */
static size_t cedrus_h264_enc_ref_luma_size(const struct cedrus_h264_enc_ctx *enc)
{
	return ALIGN(enc->width, 32) * (ALIGN(enc->height, 64) + 128);
}

static size_t cedrus_h264_enc_ref_chroma_size(const struct cedrus_h264_enc_ctx *enc)
{
	return ALIGN(enc->width, 32) * ALIGN(enc->height, 128) / 2;
}

/*
 * One reconstruction / reference picture: luma with the chroma right after
 * it in one allocation, and the subpixel plane the motion search reads.
 * Sized from enc->width and enc->height.
 */
int cedrus_h264_enc_ref_buf_alloc(struct cedrus_dev *dev,
				  const struct cedrus_h264_enc_ctx *enc,
				  struct cedrus_h264_enc_ref_buf *r)
{
	size_t luma_size = cedrus_h264_enc_ref_luma_size(enc);
	size_t chroma_size = cedrus_h264_enc_ref_chroma_size(enc);
	size_t subpic_size = luma_size >> 1;

	r->luma = cedrus_h264_enc_alloc(dev, luma_size + chroma_size,
					&r->luma_dma);
	if (!r->luma)
		return -ENOMEM;
	r->luma_size = luma_size;
	r->chroma_dma = r->luma_dma + luma_size;
	r->chroma_size = chroma_size;

	r->subpic = cedrus_h264_enc_alloc(dev, subpic_size, &r->subpic_dma);
	if (!r->subpic) {
		cedrus_h264_enc_ref_buf_free(dev, r);
		return -ENOMEM;
	}
	r->subpic_size = subpic_size;

	return 0;
}

void cedrus_h264_enc_ref_buf_free(struct cedrus_dev *dev,
				  struct cedrus_h264_enc_ref_buf *r)
{
	cedrus_h264_enc_free(dev, r->luma_size + r->chroma_size, r->luma,
			     r->luma_dma);
	r->luma = NULL;
	cedrus_h264_enc_free(dev, r->subpic_size, r->subpic, r->subpic_dma);
	r->subpic = NULL;
}

/*
 * Allocate internal encoder buffers.
 */
int cedrus_h264_enc_start(struct cedrus_dev *dev,
			struct cedrus_h264_enc_ctx *enc)
{
	unsigned int width_mb = DIV_ROUND_UP(enc->width, 16);
	unsigned int height_mb = DIV_ROUND_UP(enc->height, 16);
	size_t ref_luma_size = cedrus_h264_enc_ref_luma_size(enc);
	size_t ref_chroma_size = cedrus_h264_enc_ref_chroma_size(enc);
	int i;

	/* Reconstruction ping-pong; the stateless core allocates its own */
	for (i = 0; i < 2 && !enc->stateless; i++)
		if (cedrus_h264_enc_ref_buf_alloc(dev, enc, &enc->ref_bufs[i]))
			goto err_free;

	/* MB info buffer */
	enc->mb_info_size = DIV_ROUND_UP(width_mb, 32) * SZ_4K;
	enc->mb_info = cedrus_h264_enc_alloc(dev, enc->mb_info_size,
					     &enc->mb_info_dma);
	if (!enc->mb_info)
		goto err_free;

	/* Motion vector buffer */
	enc->mv_buf_size = ALIGN(width_mb, 4) * height_mb * 8;
	enc->mv_buf = cedrus_h264_enc_alloc(dev, enc->mv_buf_size,
					    &enc->mv_buf_dma);
	if (!enc->mv_buf)
		goto err_free;

	/*
	 * Deblock, temporal-filter count, second reference and thumbnail
	 * addresses: sizes unknown, so each gets a whole frame.
	 */
	for (i = 0; i < CEDRUS_ENC_SCR_NUM; i++) {
		enc->scratch[i].size = ref_luma_size + ref_chroma_size;
		enc->scratch[i].cpu = cedrus_h264_enc_alloc(dev,
				enc->scratch[i].size, &enc->scratch[i].dma);
		if (!enc->scratch[i].cpu)
			goto err_free;
	}

	enc->cur_ref = 0;
	enc->p_count = 0;
	enc->frame_count = 0;
	enc->idr_pic_id = 0;
	enc->last_idr = false;

	return 0;

err_free:
	cedrus_h264_enc_stop(dev, enc);
	return -ENOMEM;
}

/*
 * Free internal encoder buffers.
 */
void cedrus_h264_enc_stop(struct cedrus_dev *dev,
			struct cedrus_h264_enc_ctx *enc)
{
	int i;

	/*
	 * No register access here: the VE may be running another context's
	 * job. This context has no job in flight (the m2m core waited for
	 * it), and every encode job ends with the encoder disabled.
	 */
	for (i = 0; i < 2; i++)
		cedrus_h264_enc_ref_buf_free(dev, &enc->ref_bufs[i]);

	cedrus_h264_enc_free(dev, enc->mb_info_size, enc->mb_info,
			     enc->mb_info_dma);
	enc->mb_info = NULL;

	cedrus_h264_enc_free(dev, enc->mv_buf_size, enc->mv_buf,
			     enc->mv_buf_dma);
	enc->mv_buf = NULL;

	for (i = 0; i < CEDRUS_ENC_SCR_NUM; i++) {
		cedrus_h264_enc_free(dev, enc->scratch[i].size,
				     enc->scratch[i].cpu, enc->scratch[i].dma);
		enc->scratch[i].cpu = NULL;
	}
}

/*
 * Enable the AVC encoder subengine: VE_MODE_ENC_H264 (0x001300c7, encoder
 * and ISP enabled, decoder field disabled) after an encoder reset pulse.
 */
void cedrus_h264_enc_enable(struct cedrus_dev *dev)
{
	/* Bootlin's order: encoder off, reset pulse, encoder + ISP on */
	cedrus_write(dev, VE_MODE, VE_MODE_DISABLED);
	cedrus_write(dev, VE_RESET,
		     cedrus_read(dev, VE_RESET) | VE_RESET_ENCODER_RESET);
	cedrus_write(dev, VE_RESET,
		     cedrus_read(dev, VE_RESET) & ~VE_RESET_ENCODER_RESET);
	cedrus_write(dev, VE_MODE, VE_MODE_ENC_H264);

	/* Enable encoder interrupts, clear status */
	cedrus_write(dev, VE_AVC_CTRL,
		     cedrus_read(dev, VE_AVC_CTRL) | VE_AVC_CTRL_IRQ_ALL);
	cedrus_write(dev, VE_AVC_STATUS,
		     cedrus_read(dev, VE_AVC_STATUS) | VE_AVC_STATUS_IRQ_MASK);
}

/*
 * Disable the AVC encoder subengine.
 */
void cedrus_h264_enc_disable(struct cedrus_dev *dev)
{
	/* Disable encoder interrupts, clear status */
	cedrus_write(dev, VE_AVC_CTRL,
		     cedrus_read(dev, VE_AVC_CTRL) & ~VE_AVC_CTRL_IRQ_ALL);
	cedrus_write(dev, VE_AVC_STATUS,
		     cedrus_read(dev, VE_AVC_STATUS) | VE_AVC_STATUS_IRQ_MASK);

	cedrus_write(dev, VE_MODE, VE_MODE_DISABLED);
}

/*
 * Check encoder IRQ status.
 */
enum cedrus_irq_status cedrus_h264_enc_irq_status(struct cedrus_dev *dev)
{
	u32 enable, status;

	enable = cedrus_read(dev, VE_AVC_CTRL) & VE_AVC_CTRL_IRQ_ALL;
	status = cedrus_read(dev, VE_AVC_STATUS) & VE_AVC_STATUS_IRQ_MASK;

	if (!enable || !status)
		return CEDRUS_IRQ_NONE;

	if (status & VE_AVC_STATUS_ENCODE_DONE)
		return CEDRUS_IRQ_OK;

	return CEDRUS_IRQ_ERROR;
}

/*
 * Clear encoder IRQ.
 */
void cedrus_h264_enc_irq_clear(struct cedrus_dev *dev)
{

	cedrus_write(dev, VE_AVC_STATUS,
		     cedrus_read(dev, VE_AVC_STATUS) | VE_AVC_STATUS_IRQ_MASK);
}

/*
 * Disable encoder IRQ.
 */
void cedrus_h264_enc_irq_disable(struct cedrus_dev *dev)
{

	cedrus_write(dev, VE_AVC_CTRL,
		     cedrus_read(dev, VE_AVC_CTRL) & ~VE_AVC_CTRL_IRQ_ALL);
}

/*
 * Set up and trigger one frame encode.
 *
 * This is the main encode function. It:
 * 1. Selects encoder mode
 * 2. Programs VLE output buffer
 * 3. Writes SPS/PPS (first frame only) and slice header
 * 4. Programs ISP input
 * 5. Programs encoder parameters and reference frames
 * 6. Does NOT trigger -- trigger is done separately
 */
/*
 * Select the encoder and point the VLE at the CAPTURE buffer. The headers
 * are written through put_bits after this and before
 * cedrus_h264_enc_program().
 */
void cedrus_h264_enc_vle_begin(struct cedrus_dev *dev, dma_addr_t dst_addr,
			       size_t dst_size)
{
	/* Enable encoder subengine */
	cedrus_h264_enc_enable(dev);

	/* Set up VLE (bitstream output) buffer */
	cedrus_write(dev, VE_AVC_VLE_OFFSET, 0);
	cedrus_enc_write_addr(dev, VE_AVC_VLE_ADDR, dst_addr);
	cedrus_enc_write_addr(dev, VE_AVC_VLE_END, dst_addr + dst_size - 1);
	cedrus_write(dev, VE_AVC_VLE_MAX, dst_size * 8);
	cedrus_write(dev, VE_AVC_VLE_LENGTH, 0);
	cedrus_write(dev, VE_AVC_HDR_BITS, 0);
	cedrus_write(dev, VE_AVC_TXT_BITS, 0);
}

int cedrus_h264_enc_setup(struct cedrus_dev *dev,
			  struct cedrus_h264_enc_ctx *enc,
			  dma_addr_t src_luma, dma_addr_t src_chroma,
			  dma_addr_t dst_addr, size_t dst_size)
{
	int cur = enc->cur_ref;
	int prev = cur ^ 1;
	struct cedrus_h264_enc_frame frame;
	bool is_idr;

	is_idr = (enc->p_count == 0);

	cedrus_h264_enc_vle_begin(dev, dst_addr, dst_size);

	/* SPS and PPS before every IDR, so a stream can be joined at any IDR */
	if (is_idr) {
		cedrus_h264_enc_write_sps(dev, enc);
		cedrus_h264_enc_write_pps(dev, enc);
	}

	/* Write slice header */
	cedrus_h264_enc_write_slice_header(dev, enc, is_idr);

	/*
	 * Consecutive IDRs must differ in idr_pic_id (H.264 7.4.3); the
	 * completion path reads last_idr to flag the buffer.
	 */
	enc->last_idr = is_idr;
	if (is_idr)
		enc->idr_pic_id = (enc->idr_pic_id + 1) & 0xffff;

	frame.intra = is_idr;
	frame.qp = enc->qp;
	frame.cabac = enc->cabac;
	/* as the PPS writes it */
	frame.chroma_qp_offset = 4;
	frame.rec = &enc->ref_bufs[cur];
	/* Bootlin: with no previous frame, "last" subpixel = current */
	frame.ref = is_idr ? &enc->ref_bufs[cur] : &enc->ref_bufs[prev];

	cedrus_h264_enc_program(dev, enc, &frame, src_luma, src_chroma);

	return 0;
}

/*
 * Program one frame after its headers are in the VLE: the source, the
 * reconstruction and reference pictures, the work buffers and the coding
 * parameters. Does not trigger.
 */
/*
 * Program the source and every buffer address the engine may write: the
 * reconstruction and reference pictures and the work buffers. The JPEG
 * encoder uses this too: it codes no reference, but a work-buffer address
 * left at 0 has the engine write to bus address 0.
 */
void cedrus_h264_enc_program_buffers(struct cedrus_dev *dev,
				     struct cedrus_h264_enc_ctx *enc,
				     const struct cedrus_h264_enc_ref_buf *rec,
				     const struct cedrus_h264_enc_ref_buf *ref,
				     dma_addr_t src_luma, dma_addr_t src_chroma)
{
	size_t ref_luma_size = cedrus_h264_enc_ref_luma_size(enc);

	/* Program ISP input */
	cedrus_h264_enc_setup_isp(dev, enc, src_luma, src_chroma);

	/* Program reconstructed frame output (current reference) */
	cedrus_enc_write_addr(dev, VE_AVC_REC_LUMA, rec->luma_dma);
	cedrus_enc_write_addr(dev, VE_AVC_REC_CHROMA, rec->chroma_dma);
	cedrus_enc_write_addr(dev, VE_AVC_REC_SLUMA, rec->subpic_dma);

	/* Program the reference picture (the reconstruction for an I frame) */
	cedrus_enc_write_addr(dev, VE_AVC_REF_LUMA, ref->luma_dma);
	cedrus_enc_write_addr(dev, VE_AVC_REF_CHROMA, ref->chroma_dma);
	cedrus_enc_write_addr(dev, VE_AVC_REF_SLUMA, ref->subpic_dma);

	/* Program MB info and MV buffers */
	cedrus_enc_write_addr(dev, VE_AVC_MB_INFO, enc->mb_info_dma);
	cedrus_enc_write_addr(dev, VE_AVC_UNK_BUF, enc->mv_buf_dma);

	/* Address registers the reference leaves at their reset value 0 */
	cedrus_enc_write_addr(dev, VE_AVC_DBLK_ADDR,
			      enc->scratch[CEDRUS_ENC_SCR_DBLK].dma);
	cedrus_enc_write_addr(dev, VE_AVC_TFCNT_ADDR,
			      enc->scratch[CEDRUS_ENC_SCR_TFCNT].dma);
	/*
	 * Left at 0, the engine writes 2 bytes per macroblock row to bus
	 * address 0: the start of DRAM, where slab metadata lives.
	 */
	cedrus_enc_write_addr(dev, VE_AVC_ROW_BUF,
			      enc->scratch[CEDRUS_ENC_SCR_ROW].dma);
	cedrus_enc_write_addr(dev, VE_AVC_REF1_LUMA,
			      enc->scratch[CEDRUS_ENC_SCR_REF1].dma);
	cedrus_enc_write_addr(dev, VE_AVC_REF1_CHROMA,
			      enc->scratch[CEDRUS_ENC_SCR_REF1].dma +
			      ref_luma_size);
	/* ISP block: plain bus addresses */
	cedrus_write(dev, VE_ISP_THUMB_LUMA,
		     enc->scratch[CEDRUS_ENC_SCR_THUMB].dma);
	cedrus_write(dev, VE_ISP_THUMB_CHROMA,
		     enc->scratch[CEDRUS_ENC_SCR_THUMB].dma +
		     ref_luma_size);
}

void cedrus_h264_enc_program(struct cedrus_dev *dev,
			     struct cedrus_h264_enc_ctx *enc,
			     const struct cedrus_h264_enc_frame *frame,
			     dma_addr_t src_luma, dma_addr_t src_chroma)
{
	u32 param;

	cedrus_h264_enc_program_buffers(dev, enc, frame->rec, frame->ref,
					src_luma, src_chroma);

	/* Set encoder parameters */
	param = cedrus_read(dev, VE_AVC_PARAM);
	param &= ~(VE_AVC_PARAM_CABAC | VE_AVC_PARAM_FRAME_TYPE_MASK);

	if (frame->cabac)
		param |= VE_AVC_PARAM_CABAC;

	if (frame->intra)
		param |= VE_AVC_PARAM_FRAME_TYPE_I;
	else
		param |= VE_AVC_PARAM_FRAME_TYPE_P;

	cedrus_write(dev, VE_AVC_PARAM, param);

	/* PARA1: chroma_qp_offset (as in the PPS), MB stride / 48, fixed QP */
	cedrus_write(dev, VE_AVC_QP,
		     VE_AVC_PARA1_QP_CHROMA_OFFSET0(frame->chroma_qp_offset) |
		     VE_AVC_PARA1_STRIDE_MBS_DIV_48(DIV_ROUND_UP(DIV_ROUND_UP(enc->width, 16), 48)) |
		     VE_AVC_PARA1_FIXED_QP(frame->qp));

	/*
	 * ME_PARA as Bootlin writes it: motion estimation on (bit 8, ME_DIS,
	 * clear), MV-info write-back off (bit 16), FME search level 2 (bits
	 * 2:1). The A10 value 0x104 had ME_DIS set, so every P macroblock
	 * was coded without motion search.
	 */
	cedrus_write(dev, VE_AVC_MOTION_EST, BIT(16) | (2 << 1));
}

/*
 * Trigger encoding.
 */
void cedrus_h264_enc_trigger(struct cedrus_dev *dev)
{

	cedrus_write(dev, VE_AVC_TRIGGER, VE_AVC_TRIGGER_ENCODE);
}

/*
 * Post-encode: read bitstream length and advance state.
 * Returns encoded bitstream size in bytes.
 */
unsigned int cedrus_h264_enc_get_length(struct cedrus_dev *dev,
			struct cedrus_h264_enc_ctx *enc)
{
	u32 bits;

	bits = cedrus_read(dev, VE_AVC_VLE_LENGTH);

	/* Advance frame state */
	enc->cur_ref ^= 1;
	enc->p_count++;
	if (enc->p_count >= enc->gop_size)
		enc->p_count = 0;
	enc->frame_count++;

	return bits / 8;
}
