// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 Libre Computer Project
 *
 * Amlogic VDEC_1 stateless MPEG-1/2 decoder (V4L2_PIX_FMT_MPEG2_SLICE).
 * Drives the custom flat 16 KiB AMRISC firmware lc_<soc>_mpeg2.bin with
 * direct zero-copy canvas binding and direct VIFIFO DMA (no ES resynthesis,
 * no scratch-copy bridge, no frame delivery lag).
 */

#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "codec_mpeg12_lc.h"
#include "dos_regs.h"
#include "vdec.h"
#include "vdec_helpers.h"

#define LC_MPEG2_CMD_IDLE		0x00
#define LC_MPEG2_CMD_DECODE		0x01
#define LC_MPEG2_CMD_DONE		0x02
#define LC_MPEG2_CMD_PING		0x50

#define INTRA_QUANT_MATRIX		0x3808	/* CR 0x0e02 << 2 */
#define NON_I_QUANT_MATRIX		0x380c	/* CR 0x0e03 << 2 */

/* Tail padding: 4-byte 0x000001B7 sentinel + 4 KiB zeros for VLD prefetch */
#define LC_MPEG2_TAIL_PAD		(4 + SZ_4K)
#define LC_MPEG2_BOUNCE_INIT		SZ_256K

static bool mpeg2_lc_ping;
module_param(mpeg2_lc_ping, bool, 0644);
MODULE_PARM_DESC(mpeg2_lc_ping,
		 "Run one-shot CMD_PING (0x50->0x5001) handshake on frame 0");

enum {
	CANVAS_DST_Y = 0,
	CANVAS_DST_UV,
	CANVAS_FWD_Y,
	CANVAS_FWD_UV,
	CANVAS_BWD_Y,
	CANVAS_BWD_UV,
	CANVAS_COUNT
};

struct codec_mpeg12_lc {
	u8 canvas_id[CANVAS_COUNT];
	bool canvas_alloc[CANVAS_COUNT];

	/* Bounce buffer fallback when OUTPUT vb2 has insufficient tail room */
	void *bounce_vaddr;
	dma_addr_t bounce_paddr;
	size_t bounce_size;

	/* In-flight request state */
	struct vb2_v4l2_buffer *cur_src;
	struct vb2_v4l2_buffer *cur_dst;
	struct media_request *cur_req;
	bool in_flight;

	/* Field-picture pair tracking */
	u8 prev_field_struct;
	bool prev_field_pending;

	bool cur_hold;
	bool ping_done;
	u32 frames_decoded;
};

static void mpeg12_canvas_blk32(struct amvdec_core *core, u8 idx)
{
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, VDEC_ASSIST_CANVAS_BLK32,
				 CANVAS_BLK32_WR |
				 (MESON_CANVAS_BLKMODE_LINEAR << CANVAS_BLK32_BIT) |
				 CANVAS_INDEX_WR | idx);
}

static u32 mpeg12_bind_canvas(struct amvdec_session *sess,
			      struct vb2_buffer *vb, u8 y_id, u8 uv_id)
{
	struct amvdec_core *core = sess->core;
	u32 stride = ALIGN(sess->width, 64);
	u32 height = ALIGN(sess->height, 32);
	u32 pixfmt = sess->pixfmt_cap;
	bool swap_uv = (pixfmt == V4L2_PIX_FMT_NV21 ||
			pixfmt == V4L2_PIX_FMT_NV21M);
	u32 y_endian = MESON_CANVAS_ENDIAN_SWAP64;
	u32 uv_endian = swap_uv ?
		(MESON_CANVAS_ENDIAN_SWAP64 ^ MESON_CANVAS_ENDIAN_SWAP16) :
		MESON_CANVAS_ENDIAN_SWAP64;
	dma_addr_t y_paddr, uv_paddr;

	y_paddr = vb2_dma_contig_plane_dma_addr(vb, 0);
	if (pixfmt == V4L2_PIX_FMT_NV12M || pixfmt == V4L2_PIX_FMT_NV21M)
		uv_paddr = vb2_dma_contig_plane_dma_addr(vb, 1);
	else
		uv_paddr = y_paddr + (dma_addr_t)stride * height;

	meson_canvas_config(core->canvas, y_id, y_paddr,
			    stride, height, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR, y_endian);
	mpeg12_canvas_blk32(core, y_id);

	meson_canvas_config(core->canvas, uv_id, uv_paddr,
			    stride, height / 2, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR, uv_endian);
	mpeg12_canvas_blk32(core, uv_id);

	return ((u32)uv_id << 16) | ((u32)uv_id << 8) | (u32)y_id;
}

static int mpeg12_load_quant(struct amvdec_core *core,
			     const struct v4l2_ctrl_mpeg2_quantisation *quant)
{
	u32 val;
	int i, ret;

	ret = readl_relaxed_poll_timeout_atomic(core->dos_base + VCOP_CTRL_REG,
						val, val & BIT(1), 10, 10000);
	if (ret)
		return ret;

	/* Load 64-byte intra quantiser matrix as 32 big-endian 16-bit pairs */
	amvdec_write_dos(core, INTRA_QUANT_MATRIX, 0x00010000);
	for (i = 0; i < 64; i += 2) {
		val = ((u32)quant->intra_quantiser_matrix[i] << 8) |
		      (u32)quant->intra_quantiser_matrix[i + 1];
		amvdec_write_dos(core, INTRA_QUANT_MATRIX, val);
	}

	/* Load 64-byte non-intra quantiser matrix as 32 big-endian 16-bit pairs */
	amvdec_write_dos(core, INTRA_QUANT_MATRIX, 0x00010000);
	for (i = 0; i < 64; i += 2) {
		val = ((u32)quant->non_intra_quantiser_matrix[i] << 8) |
		      (u32)quant->non_intra_quantiser_matrix[i + 1];
		amvdec_write_dos(core, NON_I_QUANT_MATRIX, val);
	}

	return 0;
}

static int mpeg12_ensure_bounce(struct amvdec_core *core,
				struct codec_mpeg12_lc *mpeg12, size_t need)
{
	size_t new_size;
	void *vaddr;
	dma_addr_t paddr;

	if (mpeg12->bounce_vaddr && mpeg12->bounce_size >= need)
		return 0;

	new_size = PAGE_ALIGN(max_t(size_t, need, LC_MPEG2_BOUNCE_INIT));
	vaddr = dma_alloc_coherent(core->dev, new_size, &paddr, GFP_KERNEL);
	if (!vaddr)
		return -ENOMEM;

	if (mpeg12->bounce_vaddr)
		dma_free_coherent(core->dev, mpeg12->bounce_size,
				  mpeg12->bounce_vaddr, mpeg12->bounce_paddr);

	mpeg12->bounce_vaddr = vaddr;
	mpeg12->bounce_paddr = paddr;
	mpeg12->bounce_size = new_size;
	return 0;
}

static void mpeg12_program_vififo(struct amvdec_core *core,
				  dma_addr_t base, u32 len)
{
	u32 val;

	/* Stop VIFIFO and wait for any in-flight DMA to idle */
	amvdec_write_dos(core, VLD_MEM_VIFIFO_CONTROL, 0);
	readl_relaxed_poll_timeout_atomic(core->dos_base + VLD_MEM_VIFIFO_CONTROL,
					  val, !(val & BIT(8)), 10, 5000);

	/* Pulse VLD reset so no stale bytes remain in the VLD shift register */
	amvdec_write_dos(core, DOS_SW_RESET0, DOS_SW_RESET0_VLD);
	amvdec_write_dos(core, DOS_SW_RESET0, 0);
	amvdec_read_dos(core, DOS_SW_RESET0);

	/* Re-initialize VIFIFO in manual direct-DMA mode over [base..base+len) */
	amvdec_write_dos(core, VLD_MEM_VIFIFO_WRAP_COUNT, 0);
	amvdec_write_dos(core, POWER_CTL_VLD, POWER_CTL_VLD_ENABLE);
	amvdec_write_dos(core, VLD_MEM_VIFIFO_START_PTR, base);
	amvdec_write_dos(core, VLD_MEM_VIFIFO_CURR_PTR, base);
	amvdec_write_dos(core, VLD_MEM_VIFIFO_END_PTR, base + len - 8);
	amvdec_write_dos_bits(core, VLD_MEM_VIFIFO_CONTROL, 1);
	amvdec_clear_dos_bits(core, VLD_MEM_VIFIFO_CONTROL, 1);

	amvdec_write_dos(core, VLD_MEM_VIFIFO_BUF_CNTL, MEM_BUFCTRL_MANUAL);
	amvdec_write_dos(core, VLD_MEM_VIFIFO_WP, base);
	amvdec_write_dos_bits(core, VLD_MEM_VIFIFO_BUF_CNTL, 1);
	amvdec_clear_dos_bits(core, VLD_MEM_VIFIFO_BUF_CNTL, 1);

	/*
	 * Direct CPU/DMA feed (no esparser): esparser normally writes VIFIFO
	 * with FETCH_ENDIAN_SWAP64; without esparser we must set VLD endian
	 * bits [5:3] = 7 (SWAP64) so VLD sees the bitstream in byte order.
	 */
	amvdec_write_dos(core, VLD_MEM_VIFIFO_CONTROL,
			 (0x11 << MEM_FIFO_CNT_BIT) | MEM_FILL_ON_LEVEL |
			 (7 << 3) | MEM_CTRL_FILL_EN | MEM_CTRL_EMPTY_EN);

	/* Commit the entire frame + 0xB7 sentinel + zero pad (WP <= END_PTR) */
	amvdec_write_dos(core, VLD_MEM_VIFIFO_WP, base + len - 8);
}

static int mpeg12_do_ping(struct amvdec_core *core)
{
	u32 val;
	int ret;

	amvdec_write_dos(core, AV_SCRATCH_A, 0);
	wmb();
	amvdec_write_dos(core, AV_SCRATCH_9, LC_MPEG2_CMD_PING);

	ret = readl_relaxed_poll_timeout(core->dos_base + AV_SCRATCH_9,
					 val, val == LC_MPEG2_CMD_IDLE,
					 50, 20000);
	if (ret) {
		dev_err(core->dev, "MPEG2 LC ping timeout (SCRATCH_9=0x%x)\n", val);
		return ret;
	}

	val = amvdec_read_dos(core, AV_SCRATCH_A);
	if (val != 0x5001) {
		dev_err(core->dev, "MPEG2 LC ping bad echo 0x%x (expected 0x5001)\n", val);
		return -EIO;
	}

	dev_info(core->dev, "MPEG2 LC ping OK (0x%04x)\n", val);
	return 0;
}

static int codec_mpeg12_lc_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg12_lc *mpeg12;
	int i, ret;

	mpeg12 = kzalloc(sizeof(*mpeg12), GFP_KERNEL);
	if (!mpeg12)
		return -ENOMEM;

	for (i = 0; i < CANVAS_COUNT; i++) {
		ret = meson_canvas_alloc(core->canvas, &mpeg12->canvas_id[i]);
		if (ret)
			goto err_canvas;
		mpeg12->canvas_alloc[i] = true;
	}

	amvdec_write_dos(core, AV_SCRATCH_9, LC_MPEG2_CMD_IDLE);
	amvdec_write_dos(core, AV_SCRATCH_A, 0);
	amvdec_write_dos(core, AV_SCRATCH_B, 0);

	sess->priv = mpeg12;
	sess->frame_based = true;
	return 0;

err_canvas:
	for (i = 0; i < CANVAS_COUNT; i++) {
		if (mpeg12->canvas_alloc[i])
			meson_canvas_free(core->canvas, mpeg12->canvas_id[i]);
	}
	kfree(mpeg12);
	return ret;
}

static int codec_mpeg12_lc_stop(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg12_lc *mpeg12 = sess->priv;
	int i;

	sess->frame_based = false;
	if (!mpeg12)
		return 0;

	if (mpeg12->in_flight) {
		dev_warn(core->dev,
			 "MPEG2 LC stop while in_flight: S9=0x%x SA=0x%x SB=0x%x VLD_CTL=0x%x VLD_ST=0x%x FIFO_LVL=0x%x AVAIL=0x%x START=0x%x CURR=0x%x RP=0x%x WP=0x%x MPC_E=0x%x\n",
			 amvdec_read_dos(core, AV_SCRATCH_9),
			 amvdec_read_dos(core, AV_SCRATCH_A),
			 amvdec_read_dos(core, AV_SCRATCH_B),
			 amvdec_read_dos(core, 0x3000),
			 amvdec_read_dos(core, 0x30e8),
			 amvdec_read_dos(core, VLD_MEM_VIFIFO_LEVEL),
			 amvdec_read_dos(core, 0x310c),
			 amvdec_read_dos(core, VLD_MEM_VIFIFO_START_PTR),
			 amvdec_read_dos(core, VLD_MEM_VIFIFO_CURR_PTR),
			 amvdec_read_dos(core, VLD_MEM_VIFIFO_RP),
			 amvdec_read_dos(core, VLD_MEM_VIFIFO_WP),
			 amvdec_read_dos(core, MPC_E));
		if (mpeg12->cur_dst && !mpeg12->cur_hold)
			v4l2_m2m_buf_done(mpeg12->cur_dst, VB2_BUF_STATE_ERROR);
		if (mpeg12->cur_src)
			v4l2_m2m_buf_done(mpeg12->cur_src, VB2_BUF_STATE_ERROR);
		if (mpeg12->cur_req)
			v4l2_ctrl_request_complete(mpeg12->cur_req,
						   &sess->ctrl_handler);
		mpeg12->cur_dst = NULL;
		mpeg12->cur_src = NULL;
		mpeg12->cur_req = NULL;
		mpeg12->cur_hold = false;
		mpeg12->in_flight = false;
	}

	if (mpeg12->bounce_vaddr)
		dma_free_coherent(core->dev, mpeg12->bounce_size,
				  mpeg12->bounce_vaddr, mpeg12->bounce_paddr);

	for (i = 0; i < CANVAS_COUNT; i++) {
		if (mpeg12->canvas_alloc[i])
			meson_canvas_free(core->canvas, mpeg12->canvas_id[i]);
	}

	kfree(mpeg12);
	sess->priv = NULL;
	return 0;
}

static int codec_mpeg12_lc_frame_queue(struct amvdec_session *sess,
				       struct vb2_v4l2_buffer *src_buf)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg12_lc *mpeg12 = sess->priv;
	struct vb2_queue *cap_q = &sess->m2m_ctx->cap_q_ctx.q;
	struct vb2_v4l2_buffer *dst_buf;
	struct vb2_buffer *dst_vb, *fwd_vb = NULL, *bwd_vb = NULL;
	struct v4l2_ctrl *ctrl_seq, *ctrl_pic, *ctrl_quant;
	const struct v4l2_ctrl_mpeg2_sequence *seq;
	const struct v4l2_ctrl_mpeg2_picture *pic;
	const struct v4l2_ctrl_mpeg2_quantisation *quant = NULL;
	u32 payload_len, total_len;
	u32 dst_canvas, fwd_canvas, bwd_canvas;
	u32 mb_w, mb_h_full, mb_h, pic_type, pic_struct, is_mpeg2;
	u32 second_field = 0, full_pel_fwd = 0, full_pel_bwd = 0;
	u32 f_code, pic_head_info, vcop_ctrl = 0;
	u32 scratch0;
	dma_addr_t dma_base;
	u8 *vaddr;

	if (!mpeg12) {
		v4l2_m2m_job_finish(sess->m2m_dev, sess->m2m_ctx);
		return -EINVAL;
	}

	if (mpeg2_lc_ping && !mpeg12->ping_done) {
		mpeg12_do_ping(core);
		mpeg12->ping_done = true;
	}

	ctrl_seq = v4l2_ctrl_find(&sess->ctrl_handler,
				  V4L2_CID_STATELESS_MPEG2_SEQUENCE);
	ctrl_pic = v4l2_ctrl_find(&sess->ctrl_handler,
				  V4L2_CID_STATELESS_MPEG2_PICTURE);
	ctrl_quant = v4l2_ctrl_find(&sess->ctrl_handler,
				    V4L2_CID_STATELESS_MPEG2_QUANTISATION);
	if (!ctrl_seq || !ctrl_pic) {
		dev_err(core->dev, "MPEG2 LC: missing sequence/picture controls\n");
		v4l2_m2m_job_finish(sess->m2m_dev, sess->m2m_ctx);
		return -EINVAL;
	}

	seq = ctrl_seq->p_cur.p;
	pic = ctrl_pic->p_cur.p;
	if (ctrl_quant)
		quant = ctrl_quant->p_cur.p;

	/* Take ownership of src (and dst unless held for second field); completed in threaded ISR */
	src_buf = v4l2_m2m_src_buf_remove(sess->m2m_ctx);
	if (!src_buf) {
		v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);
		return -EINVAL;
	}
	mpeg12->cur_hold = !!(src_buf->flags & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF);
	dst_buf = mpeg12->cur_hold ? v4l2_m2m_next_dst_buf(sess->m2m_ctx)
				   : v4l2_m2m_dst_buf_remove(sess->m2m_ctx);
	if (!dst_buf) {
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
		if (src_buf->vb2_buf.req_obj.req)
			v4l2_ctrl_request_complete(src_buf->vb2_buf.req_obj.req,
						   &sess->ctrl_handler);
		mpeg12->cur_hold = false;
		v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);
		return -EINVAL;
	}

	sess->src_req_held = true;
	mpeg12->cur_src = src_buf;
	mpeg12->cur_dst = dst_buf;
	mpeg12->cur_req = src_buf->vb2_buf.req_obj.req;
	mpeg12->in_flight = true;

	/* Zero-copy canvas binding for dst, fwd ref, bwd ref */
	dst_vb = &dst_buf->vb2_buf;
	if (pic->picture_coding_type != V4L2_MPEG2_PIC_CODING_TYPE_I)
		fwd_vb = vb2_find_buffer(cap_q, pic->forward_ref_ts);
	if (pic->picture_coding_type == V4L2_MPEG2_PIC_CODING_TYPE_B)
		bwd_vb = vb2_find_buffer(cap_q, pic->backward_ref_ts);

	if (!fwd_vb)
		fwd_vb = dst_vb;
	if (!bwd_vb)
		bwd_vb = fwd_vb;

	dst_canvas = mpeg12_bind_canvas(sess, dst_vb,
					mpeg12->canvas_id[CANVAS_DST_Y],
					mpeg12->canvas_id[CANVAS_DST_UV]);
	fwd_canvas = mpeg12_bind_canvas(sess, fwd_vb,
					mpeg12->canvas_id[CANVAS_FWD_Y],
					mpeg12->canvas_id[CANVAS_FWD_UV]);
	bwd_canvas = mpeg12_bind_canvas(sess, bwd_vb,
					mpeg12->canvas_id[CANVAS_BWD_Y],
					mpeg12->canvas_id[CANVAS_BWD_UV]);

	/* Prepare bitstream DMA with trailing 00 00 01 B7 + 4 KiB zero pad */
	payload_len = vb2_get_plane_payload(&src_buf->vb2_buf, 0);
	total_len = ALIGN(payload_len + LC_MPEG2_TAIL_PAD, 8);
	vaddr = vb2_plane_vaddr(&src_buf->vb2_buf, 0);

	if (vaddr && vb2_plane_size(&src_buf->vb2_buf, 0) >= total_len) {
		vaddr[payload_len + 0] = 0x00;
		vaddr[payload_len + 1] = 0x00;
		vaddr[payload_len + 2] = 0x01;
		vaddr[payload_len + 3] = 0xb7;
		memset(vaddr + payload_len + 4, 0, total_len - (payload_len + 4));
		dma_wmb();
		dma_base = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	} else {
		if (mpeg12_ensure_bounce(core, mpeg12, total_len)) {
			dev_err(core->dev, "MPEG2 LC: bounce alloc failed (%u bytes)\n",
				total_len);
			goto err_fail_frame;
		}
		if (vaddr && payload_len)
			memcpy(mpeg12->bounce_vaddr, vaddr, payload_len);
		vaddr = mpeg12->bounce_vaddr;
		vaddr[payload_len + 0] = 0x00;
		vaddr[payload_len + 1] = 0x00;
		vaddr[payload_len + 2] = 0x01;
		vaddr[payload_len + 3] = 0xb7;
		memset(vaddr + payload_len + 4, 0, total_len - (payload_len + 4));
		dma_wmb();
		dma_base = mpeg12->bounce_paddr;
	}

	/* Program VIFIFO direct DMA */
	mpeg12_program_vififo(core, dma_base, total_len);

	/* Load quantisation matrices if supplied */
	if (quant && !mpeg12_load_quant(core, quant))
		vcop_ctrl = BIT(4) | BIT(3);

	/* Pack picture parameters */
	is_mpeg2 = (sess->fmt_out->pixfmt != V4L2_PIX_FMT_MPEG1_SLICE &&
		    !(pic->flags & V4L2_MPEG2_PIC_FLAG_MPEG1) &&
		    seq->profile_and_level_indication != 0) ? 1 : 0;
	if (!is_mpeg2) {
		full_pel_fwd = (pic->flags & V4L2_MPEG2_PIC_FLAG_FULL_PEL_FORWARD) ? 1 : 0;
		full_pel_bwd = (pic->flags & V4L2_MPEG2_PIC_FLAG_FULL_PEL_BACKWARD) ? 1 : 0;
	}
	pic_type = clamp_t(u32, pic->picture_coding_type, 1, 3) - 1;
	pic_struct = is_mpeg2 ? (pic->picture_structure & 3) : 3;
	if (!pic_struct)
		pic_struct = 3;

	mb_w = DIV_ROUND_UP(seq->horizontal_size ? seq->horizontal_size : sess->width, 16);
	mb_h_full = DIV_ROUND_UP(seq->vertical_size ? seq->vertical_size : sess->height, 16);
	mb_h = (pic_struct == 3) ? mb_h_full : DIV_ROUND_UP(mb_h_full, 2);

	if (pic_struct != 3) {
		if (mpeg12->prev_field_pending &&
		    mpeg12->prev_field_struct != pic_struct) {
			second_field = 1;
			mpeg12->prev_field_pending = false;
		} else {
			second_field = 0;
			mpeg12->prev_field_struct = pic_struct;
			mpeg12->prev_field_pending = true;
		}
	} else {
		mpeg12->prev_field_pending = false;
	}

	if (is_mpeg2) {
		u32 prog = (pic->flags & V4L2_MPEG2_PIC_FLAG_PROGRESSIVE) ? 1 : 0;

		f_code = ((pic->f_code[0][0] & 0xf) << 12) |
			 ((pic->f_code[0][1] & 0xf) << 8) |
			 ((pic->f_code[1][0] & 0xf) << 4) |
			 (pic->f_code[1][1] & 0xf);
		pic_head_info =
			((pic->intra_dc_precision & 0x3) << 10) |
			(pic_struct << 8) |
			((pic->flags & V4L2_MPEG2_PIC_FLAG_TOP_FIELD_FIRST) ? BIT(7) : 0) |
			((pic->flags & V4L2_MPEG2_PIC_FLAG_FRAME_PRED_DCT) ? BIT(6) : 0) |
			((pic->flags & V4L2_MPEG2_PIC_FLAG_CONCEALMENT_MV) ? BIT(5) : 0) |
			((pic->flags & V4L2_MPEG2_PIC_FLAG_Q_SCALE_TYPE) ? BIT(4) : 0) |
			((pic->flags & V4L2_MPEG2_PIC_FLAG_INTRA_VLC) ? BIT(3) : 0) |
			((pic->flags & V4L2_MPEG2_PIC_FLAG_ALT_SCAN) ? BIT(2) : 0) |
			((pic->flags & V4L2_MPEG2_PIC_FLAG_REPEAT_FIRST) ? BIT(1) : 0) |
			prog;
	} else {
		u32 fwd = pic->f_code[0][0] & 0x7;
		u32 bwd = pic->f_code[1][0] & 0x7;

		f_code = (fwd << 12) | (fwd << 8) | (bwd << 4) | bwd;
		pic_head_info = (3 << 8) | BIT(6);
	}

	scratch0 = (mb_w & 0xff) |
		   ((mb_h & 0xff) << 8) |
		   ((pic_type & 0x3) << 16) |
		   ((pic_struct & 0x3) << 18) |
		   (is_mpeg2 << 20) |
		   (second_field << 21) |
		   (full_pel_fwd << 22) |
		   (full_pel_bwd << 23);

	amvdec_write_dos(core, AV_SCRATCH_0, scratch0);
	amvdec_write_dos(core, AV_SCRATCH_1, f_code);
	amvdec_write_dos(core, AV_SCRATCH_2, pic_head_info);
	amvdec_write_dos(core, AV_SCRATCH_3, dst_canvas);
	amvdec_write_dos(core, AV_SCRATCH_4, fwd_canvas);
	amvdec_write_dos(core, AV_SCRATCH_5, bwd_canvas);
	amvdec_write_dos(core, AV_SCRATCH_6, vcop_ctrl);
	wmb();
	amvdec_write_dos(core, AV_SCRATCH_9, LC_MPEG2_CMD_DECODE);
	return 0;

err_fail_frame:
	mpeg12->in_flight = false;
	mpeg12->cur_src = NULL;
	mpeg12->cur_dst = NULL;
	mpeg12->cur_req = NULL;
	if (!mpeg12->cur_hold)
		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
	mpeg12->cur_hold = false;
	v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
	if (src_buf->vb2_buf.req_obj.req)
		v4l2_ctrl_request_complete(src_buf->vb2_buf.req_obj.req,
					   &sess->ctrl_handler);
	v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);
	return -ENOMEM;
}

static irqreturn_t codec_mpeg12_lc_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t codec_mpeg12_lc_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg12_lc *mpeg12 = sess->priv;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct media_request *req;
	bool hold;
	u32 status;

	if (!mpeg12)
		return IRQ_HANDLED;

	status = amvdec_read_dos(core, AV_SCRATCH_9);
	if (status != LC_MPEG2_CMD_DONE)
		return IRQ_HANDLED;

	amvdec_write_dos(core, AV_SCRATCH_9, LC_MPEG2_CMD_IDLE);

	mutex_lock(&sess->lock);
	if (!mpeg12->in_flight) {
		mutex_unlock(&sess->lock);
		return IRQ_HANDLED;
	}

	src_buf = mpeg12->cur_src;
	dst_buf = mpeg12->cur_dst;
	req = mpeg12->cur_req;
	hold = mpeg12->cur_hold;
	mpeg12->cur_src = NULL;
	mpeg12->cur_dst = NULL;
	mpeg12->cur_req = NULL;
	mpeg12->cur_hold = false;
	mpeg12->in_flight = false;
	mpeg12->frames_decoded++;
	sess->stateless_frames_done++;
	mutex_unlock(&sess->lock);

	if (dst_buf && src_buf) {
		v4l2_m2m_buf_copy_metadata(src_buf, dst_buf, true);
		if (hold) {
			dst_buf->is_held = true;
		} else {
			u32 stride = ALIGN(sess->width, 64);
			u32 height = ALIGN(sess->height, 32);
			u32 y_size = stride * height;

			dst_buf->is_held = false;
			dst_buf->field = V4L2_FIELD_NONE;
			if (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M ||
			    sess->pixfmt_cap == V4L2_PIX_FMT_NV21M) {
				vb2_set_plane_payload(&dst_buf->vb2_buf, 0, y_size);
				vb2_set_plane_payload(&dst_buf->vb2_buf, 1, y_size / 2);
			} else {
				vb2_set_plane_payload(&dst_buf->vb2_buf, 0,
						      y_size + y_size / 2);
			}
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_DONE);
		}
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_DONE);
	}

	if (req)
		v4l2_ctrl_request_complete(req, &sess->ctrl_handler);

	v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);
	return IRQ_HANDLED;
}

struct amvdec_codec_ops codec_mpeg12_lc_ops = {
	.start = codec_mpeg12_lc_start,
	.stop = codec_mpeg12_lc_stop,
	.frame_queue = codec_mpeg12_lc_frame_queue,
	.isr = codec_mpeg12_lc_isr,
	.threaded_isr = codec_mpeg12_lc_threaded_isr,
};

static int __init codec_mpeg12_lc_mod_init(void)
{
	int ret;

	ret = amvdec_register_codec(V4L2_PIX_FMT_MPEG2_SLICE,
				    &codec_mpeg12_lc_ops);
	if (ret)
		return ret;
	ret = amvdec_register_codec(V4L2_PIX_FMT_MPEG1_SLICE,
				    &codec_mpeg12_lc_ops);
	if (ret)
		amvdec_unregister_codec(V4L2_PIX_FMT_MPEG2_SLICE,
					&codec_mpeg12_lc_ops);
	return ret;
}

static void __exit codec_mpeg12_lc_mod_exit(void)
{
	amvdec_unregister_codec(V4L2_PIX_FMT_MPEG1_SLICE,
				&codec_mpeg12_lc_ops);
	amvdec_unregister_codec(V4L2_PIX_FMT_MPEG2_SLICE,
				&codec_mpeg12_lc_ops);
}

module_init(codec_mpeg12_lc_mod_init);
module_exit(codec_mpeg12_lc_mod_exit);

MODULE_DESCRIPTION("Amlogic VDEC_1 stateless MPEG-1/2 decoder (Libre Computer)");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
