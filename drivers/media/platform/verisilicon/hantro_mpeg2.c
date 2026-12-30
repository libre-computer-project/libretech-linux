// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU codec driver
 *
 * Copyright (C) 2018 Rockchip Electronics Co., Ltd.
 */

#include "hantro.h"

static const u8 zigzag[64] = {
	0,   1,  8, 16,  9,  2,  3, 10,
	17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34,
	27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36,
	29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46,
	53, 60, 61, 54, 47, 55, 62, 63
};

void hantro_mpeg2_dec_copy_qtable(u8 *qtable,
				  const struct v4l2_ctrl_mpeg2_quantisation *ctrl)
{
	int i, n;

	if (!qtable || !ctrl)
		return;

	for (i = 0; i < ARRAY_SIZE(zigzag); i++) {
		n = zigzag[i];
		qtable[n + 0] = ctrl->intra_quantiser_matrix[i];
		qtable[n + 64] = ctrl->non_intra_quantiser_matrix[i];
		qtable[n + 128] = ctrl->chroma_intra_quantiser_matrix[i];
		qtable[n + 192] = ctrl->chroma_non_intra_quantiser_matrix[i];
	}
}

/*
 * A P or B picture's reference, looked up by the timestamp userspace gave
 * for it. A miss is invisible to the hardware: the caller then decodes
 * against its own output buffer, and the picture and everything predicted
 * from it come out as garbage up to the next I picture. A miss is expected
 * for the B pictures of an open GOP at a stream start or after a seek;
 * otherwise it means userspace requeued a reference buffer it still needed
 * (once requeued, the buffer takes the timestamp of the picture decoded
 * into it). Say so instead of failing silently -- except for the second
 * field of a P frame with no frame before it (the stream's first frame, an
 * I/P field pair): it predicts from its own first field, already in the
 * current buffer, and userspace rightly has no forward reference to give.
 */
dma_addr_t hantro_mpeg2_get_ref(struct hantro_ctx *ctx, u64 ts,
				const char *which, bool own_field_ref)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct vb2_buffer *buf = vb2_find_buffer(q, ts);
	dma_addr_t addr = buf ? hantro_get_dec_buf_addr(ctx, buf) : 0;

	if (!addr && !own_field_ref)
		dev_warn_ratelimited(ctx->dev->dev,
				     "MPEG-2: %s reference ts %llu is not in the CAPTURE queue, decoding against the current buffer\n",
				     which, ts);
	else
		vpu_debug(1, "mpeg2 %s ref ts %llu -> buffer %u dma %pad\n",
			  which, ts, buf->index, &addr);
	return addr;
}

/* Debug bit 1: which CAPTURE buffer a picture is decoded into. */
void hantro_mpeg2_trace_dst(const struct v4l2_ctrl_mpeg2_picture *pic,
			    const struct vb2_buffer *dst, dma_addr_t addr)
{
	vpu_debug(1, "mpeg2 pic type %u structure %u -> buffer %u ts %llu dma %pad\n",
		  pic->picture_coding_type, pic->picture_structure,
		  dst->index, dst->timestamp, &addr);
}

/*
 * Tell the first field of a frame from the second by decode order.
 *
 * ISO/IEC 13818-2 6.3.10 fixes top_field_first at 0 in a field picture, so
 * V4L2_MPEG2_PIC_FLAG_TOP_FIELD_FIRST carries no field order there and the
 * V4L2 stateless MPEG-2 API has no other field-order information. The two
 * fields of a frame are decoded into the same CAPTURE buffer (the first one
 * held), one after the other and with opposite parity, so the second field
 * is the field picture that follows a first field of the other parity into
 * the same buffer. A frame picture, or a first field with no second, resets
 * the pairing. The vendor stack (rkmpp m2vd_parser.c) likewise discards the
 * bitstream flag for field pictures and synthesizes one from decode order,
 * feeding it to both the reference selection and TOPFIELDFIRST_E.
 */
void hantro_mpeg2_dec_field_order(struct hantro_ctx *ctx,
				  const struct v4l2_ctrl_mpeg2_picture *pic,
				  const struct vb2_buffer *dst_buf,
				  struct hantro_mpeg2_field_order *order)
{
	struct hantro_mpeg2_dec_hw_ctx *mpeg2 = &ctx->mpeg2_dec;
	u32 structure = pic->picture_structure;

	order->second_field = false;
	order->top_field_first = !!(pic->flags & V4L2_MPEG2_PIC_FLAG_TOP_FIELD_FIRST);

	if (structure == V4L2_MPEG2_PIC_FRAME) {
		mpeg2->first_field = 0;
		return;
	}

	if (mpeg2->first_field && mpeg2->first_field != structure &&
	    mpeg2->first_field_buf == dst_buf->index) {
		order->second_field = true;
		order->top_field_first =
			mpeg2->first_field == V4L2_MPEG2_PIC_TOP_FIELD;
		mpeg2->first_field = 0;
		return;
	}

	order->top_field_first = structure == V4L2_MPEG2_PIC_TOP_FIELD;
	mpeg2->first_field = structure;
	mpeg2->first_field_buf = dst_buf->index;
}

int hantro_mpeg2_dec_init(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;

	ctx->mpeg2_dec.first_field = 0;
	ctx->mpeg2_dec.qtable.size = ARRAY_SIZE(zigzag) * 4;
	ctx->mpeg2_dec.qtable.cpu =
		dma_alloc_coherent(vpu->dev,
				   ctx->mpeg2_dec.qtable.size,
				   &ctx->mpeg2_dec.qtable.dma,
				   GFP_KERNEL);
	if (!ctx->mpeg2_dec.qtable.cpu)
		return -ENOMEM;
	return 0;
}

void hantro_mpeg2_dec_exit(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;

	dma_free_coherent(vpu->dev,
			  ctx->mpeg2_dec.qtable.size,
			  ctx->mpeg2_dec.qtable.cpu,
			  ctx->mpeg2_dec.qtable.dma);
}
