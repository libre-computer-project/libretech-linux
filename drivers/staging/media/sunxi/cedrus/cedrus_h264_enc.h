/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Cedrus VPU driver - H.264 (AVC) Encoder header
 *
 * Copyright (C) 2026 Libre Computer Project
 */

#ifndef _CEDRUS_H264_ENC_H_
#define _CEDRUS_H264_ENC_H_

struct cedrus_h264_enc_ctx;
struct cedrus_h264_enc_ref_buf;
struct cedrus_dev;
enum cedrus_irq_status;

/* One frame's coding parameters, as cedrus_h264_enc_program() writes them */
struct cedrus_h264_enc_frame {
	bool					intra;
	bool					cabac;
	unsigned int				qp;
	unsigned int				chroma_qp_offset;
	/* the reconstruction, and the picture P macroblocks predict from */
	const struct cedrus_h264_enc_ref_buf	*rec;
	const struct cedrus_h264_enc_ref_buf	*ref;
};

/* Encoder lifecycle */
int cedrus_h264_enc_start(struct cedrus_dev *dev,
			  struct cedrus_h264_enc_ctx *enc);
void cedrus_h264_enc_stop(struct cedrus_dev *dev,
			 struct cedrus_h264_enc_ctx *enc);

/* Engine enable/disable */
void cedrus_h264_enc_enable(struct cedrus_dev *dev);
void cedrus_h264_enc_disable(struct cedrus_dev *dev);

/* IRQ handling */
enum cedrus_irq_status cedrus_h264_enc_irq_status(struct cedrus_dev *dev);
void cedrus_h264_enc_irq_clear(struct cedrus_dev *dev);
void cedrus_h264_enc_irq_disable(struct cedrus_dev *dev);

/* Encode operations */
int cedrus_h264_enc_setup(struct cedrus_dev *dev,
			  struct cedrus_h264_enc_ctx *enc,
			  dma_addr_t src_luma, dma_addr_t src_chroma,
			  dma_addr_t dst_addr, size_t dst_size);
void cedrus_h264_enc_trigger(struct cedrus_dev *dev);

/* Pieces of setup() for a caller that writes its own headers */
void cedrus_h264_enc_vle_begin(struct cedrus_dev *dev, dma_addr_t dst_addr,
			       size_t dst_size);
void cedrus_h264_enc_put_bits(struct cedrus_dev *dev, u32 data, int nbits);
int cedrus_h264_enc_vle_wait(struct cedrus_dev *dev);
void cedrus_h264_enc_program_buffers(struct cedrus_dev *dev,
				     struct cedrus_h264_enc_ctx *enc,
				     const struct cedrus_h264_enc_ref_buf *rec,
				     const struct cedrus_h264_enc_ref_buf *ref,
				     dma_addr_t src_luma, dma_addr_t src_chroma);
void cedrus_h264_enc_emulation_prevention(struct cedrus_dev *dev, bool on);
void cedrus_h264_enc_program(struct cedrus_dev *dev,
			     struct cedrus_h264_enc_ctx *enc,
			     const struct cedrus_h264_enc_frame *frame,
			     dma_addr_t src_luma, dma_addr_t src_chroma);
int cedrus_h264_enc_ref_buf_alloc(struct cedrus_dev *dev,
				  const struct cedrus_h264_enc_ctx *enc,
				  struct cedrus_h264_enc_ref_buf *r);
void cedrus_h264_enc_ref_buf_free(struct cedrus_dev *dev,
				  struct cedrus_h264_enc_ref_buf *r);
unsigned int cedrus_h264_enc_get_length(struct cedrus_dev *dev,
					struct cedrus_h264_enc_ctx *enc);

#endif /* _CEDRUS_H264_ENC_H_ */
