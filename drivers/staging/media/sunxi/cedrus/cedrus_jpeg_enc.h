/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Cedrus VPU driver - baseline JPEG encoder
 *
 * Copyright (C) 2026 Libre Computer Project
 */

#ifndef _CEDRUS_JPEG_ENC_H_
#define _CEDRUS_JPEG_ENC_H_

struct cedrus_dev;
struct cedrus_h264_enc_ctx;

#define CEDRUS_JPEG_ENC_DEFAULT_QUALITY	75

void cedrus_jpeg_enc_setup(struct cedrus_dev *dev,
			   struct cedrus_h264_enc_ctx *enc,
			   unsigned int quality,
			   dma_addr_t src_luma, dma_addr_t src_chroma,
			   dma_addr_t dst_addr, size_t dst_size);
void cedrus_jpeg_enc_trigger(struct cedrus_dev *dev);
unsigned int cedrus_jpeg_enc_finish(struct cedrus_dev *dev, void *vaddr,
				    size_t size);

#endif /* _CEDRUS_JPEG_ENC_H_ */
