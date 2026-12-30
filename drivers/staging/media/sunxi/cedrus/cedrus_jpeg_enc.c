// SPDX-License-Identifier: GPL-2.0
/*
 * Cedrus VPU driver - baseline JPEG encoder
 *
 * Copyright (C) 2026 Libre Computer Project
 *
 * The AVC encoder subengine also codes baseline JPEG: bit 16 of
 * VE_AVC_TRIGGER selects JPEG mode for the put_bits and encode triggers.
 * The engine codes the entropy-coded scan from the ISP's 4:2:0 input with
 * the quantizer held in its SRAM and the ITU-T T.81 Annex K Huffman tables;
 * the driver writes every marker segment. Register sequence after Manuel
 * Braga's A20 proof of concept (as carried in sunxi-tvin2jpeg_h264).
 *
 * The file the CAPTURE buffer holds: SOI, DQT, SOF0, DHT and SOS written
 * through the VLE with byte stuffing off, then the engine's scan with
 * stuffing on, then EOI written by the CPU after the engine finishes.
 */

#include <linux/kernel.h>
#include <linux/log2.h>

#include "cedrus.h"
#include "cedrus_h264_enc.h"
#include "cedrus_jpeg_enc.h"
#include "cedrus_regs.h"

/* VE_AVC_TRIGGER: JPEG mode for the put_bits and encode triggers */
#define VE_AVC_TRIGGER_JPEG_MODE	BIT(16)

/*
 * VE_AVC_PARAM in JPEG mode:
 *   [31]    pad the scan's last byte with 1 bits
 *   [30]    byte stuffing: a 0x00 after every 0xff the scan writes
 *   [26:16] chroma DC bias, 0x400 / the chroma DC quantizer
 *   [10:0]  luma DC bias, 0x400 / the luma DC quantizer
 */
#define VE_AVC_PARAM_JPEG_FILL1		BIT(31)
#define VE_AVC_PARAM_JPEG_STUFF		BIT(30)
#define VE_AVC_PARAM_JPEG_BIAS_C(b)	(((b) & 0x7ff) << 16)
#define VE_AVC_PARAM_JPEG_BIAS_Y(b)	((b) & 0x7ff)

/* ITU-T T.81 Annex K.1 quantization tables, natural (row-major) order */
static const u8 cedrus_jpeg_luma_q[64] = {
	16, 11, 10, 16,  24,  40,  51,  61,
	12, 12, 14, 19,  26,  58,  60,  55,
	14, 13, 16, 24,  40,  57,  69,  56,
	14, 17, 22, 29,  51,  87,  80,  62,
	18, 22, 37, 56,  68, 109, 103,  77,
	24, 35, 55, 64,  81, 104, 113,  92,
	49, 64, 78, 87, 103, 121, 120, 101,
	72, 92, 95, 98, 112, 100, 103,  99,
};

static const u8 cedrus_jpeg_chroma_q[64] = {
	17, 18, 24, 47, 99, 99, 99, 99,
	18, 21, 26, 66, 99, 99, 99, 99,
	24, 26, 56, 99, 99, 99, 99, 99,
	47, 66, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99,
};

/* Zig-zag scan position -> natural position */
static const u8 cedrus_jpeg_zigzag[64] = {
	 0,  1,  8, 16,  9,  2,  3, 10,
	17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34,
	27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36,
	29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46,
	53, 60, 61, 54, 47, 55, 62, 63,
};

/* ITU-T T.81 Annex K.3 Huffman tables: 16 code counts, then the values */
static const u8 cedrus_jpeg_dc_luma[] = {
	0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0,
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
};

static const u8 cedrus_jpeg_dc_chroma[] = {
	0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0,
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
};

static const u8 cedrus_jpeg_ac_luma[] = {
	0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d,
	0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12,
	0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
	0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08,
	0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
	0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16,
	0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
	0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
	0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
	0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
	0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
	0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
	0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
	0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
	0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
	0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6,
	0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
	0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4,
	0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
	0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea,
	0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	0xf9, 0xfa,
};

static const u8 cedrus_jpeg_ac_chroma[] = {
	0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77,
	0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21,
	0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
	0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91,
	0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
	0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34,
	0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
	0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38,
	0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
	0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
	0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
	0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
	0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
	0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96,
	0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
	0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4,
	0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
	0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2,
	0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
	0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9,
	0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	0xf9, 0xfa,
};

/* One VLE write of up to 16 bits, in JPEG mode */
static void cedrus_jpeg_enc_put_bits(struct cedrus_dev *dev, u32 data,
				     int nbits)
{
	cedrus_h264_enc_vle_wait(dev);
	cedrus_write(dev, VE_AVC_BASIC_BITS, data);
	cedrus_write(dev, VE_AVC_TRIGGER, VE_AVC_TRIGGER_JPEG_MODE |
		     VE_AVC_TRIGGER_PUT_BITS(nbits));
}

static void cedrus_jpeg_enc_put_bytes(struct cedrus_dev *dev, const u8 *b,
				      unsigned int n)
{
	unsigned int i;

	for (i = 0; i + 1 < n; i += 2)
		cedrus_jpeg_enc_put_bits(dev, (b[i] << 8) | b[i + 1], 16);
	if (i < n)
		cedrus_jpeg_enc_put_bits(dev, b[i], 8);
}

/* The IJG scaling of an Annex K table to a quality of 1..100 */
static void cedrus_jpeg_enc_scale(const u8 *base, unsigned int quality,
				  u8 *out)
{
	unsigned int scale, i;

	quality = clamp(quality, 1U, 100U);
	scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;
	for (i = 0; i < 64; i++)
		out[i] = clamp((base[i] * scale + 50) / 100, 1U, 255U);
}

static void cedrus_jpeg_enc_put_dht(struct cedrus_dev *dev, u8 class_id,
				    const u8 *table, unsigned int size)
{
	cedrus_jpeg_enc_put_bits(dev, 0xffc4, 16);
	cedrus_jpeg_enc_put_bits(dev, 2 + 1 + size, 16);
	cedrus_jpeg_enc_put_bits(dev, class_id, 8);
	cedrus_jpeg_enc_put_bytes(dev, table, size);
}

static void cedrus_jpeg_enc_headers(struct cedrus_dev *dev,
				    unsigned int width, unsigned int height,
				    const u8 *qy, const u8 *qc)
{
	unsigned int i;

	/* SOI */
	cedrus_jpeg_enc_put_bits(dev, 0xffd8, 16);

	/* DQT: tables 0 and 1, 8-bit, zig-zag order */
	cedrus_jpeg_enc_put_bits(dev, 0xffdb, 16);
	cedrus_jpeg_enc_put_bits(dev, 2 + 2 * 65, 16);
	cedrus_jpeg_enc_put_bits(dev, 0x00, 8);
	for (i = 0; i < 64; i++)
		cedrus_jpeg_enc_put_bits(dev, qy[cedrus_jpeg_zigzag[i]], 8);
	cedrus_jpeg_enc_put_bits(dev, 0x01, 8);
	for (i = 0; i < 64; i++)
		cedrus_jpeg_enc_put_bits(dev, qc[cedrus_jpeg_zigzag[i]], 8);

	/* SOF0: 8-bit, Y 2x2 with table 0, Cb and Cr 1x1 with table 1 */
	cedrus_jpeg_enc_put_bits(dev, 0xffc0, 16);
	cedrus_jpeg_enc_put_bits(dev, 8 + 3 * 3, 16);
	cedrus_jpeg_enc_put_bits(dev, 8, 8);
	cedrus_jpeg_enc_put_bits(dev, height, 16);
	cedrus_jpeg_enc_put_bits(dev, width, 16);
	cedrus_jpeg_enc_put_bits(dev, 3, 8);
	cedrus_jpeg_enc_put_bits(dev, 0x012200, 24);
	cedrus_jpeg_enc_put_bits(dev, 0x021101, 24);
	cedrus_jpeg_enc_put_bits(dev, 0x031101, 24);

	/* DHT: the Annex K tables the engine codes with */
	cedrus_jpeg_enc_put_dht(dev, 0x00, cedrus_jpeg_dc_luma,
				sizeof(cedrus_jpeg_dc_luma));
	cedrus_jpeg_enc_put_dht(dev, 0x10, cedrus_jpeg_ac_luma,
				sizeof(cedrus_jpeg_ac_luma));
	cedrus_jpeg_enc_put_dht(dev, 0x01, cedrus_jpeg_dc_chroma,
				sizeof(cedrus_jpeg_dc_chroma));
	cedrus_jpeg_enc_put_dht(dev, 0x11, cedrus_jpeg_ac_chroma,
				sizeof(cedrus_jpeg_ac_chroma));

	/* SOS: Y with tables 0/0, Cb and Cr with 1/1; Ss 0, Se 63, Ah/Al 0 */
	cedrus_jpeg_enc_put_bits(dev, 0xffda, 16);
	cedrus_jpeg_enc_put_bits(dev, 6 + 2 * 3, 16);
	cedrus_jpeg_enc_put_bits(dev, 3, 8);
	cedrus_jpeg_enc_put_bits(dev, 0x0100, 16);
	cedrus_jpeg_enc_put_bits(dev, 0x0211, 16);
	cedrus_jpeg_enc_put_bits(dev, 0x0311, 16);
	cedrus_jpeg_enc_put_bits(dev, 0x003f00, 24);
}

/*
 * The engine's quantizer: 64 luma then 64 chroma entries in natural order,
 * each the reciprocal 0xffff / q with the rounding term (q + 1) / 2.
 */
static void cedrus_jpeg_enc_load_quant(struct cedrus_dev *dev, const u8 *qy,
				       const u8 *qc)
{
	unsigned int i;

	cedrus_write(dev, VE_AVC_ENC_SRAM_INDEX, 0);
	for (i = 0; i < 64; i++)
		cedrus_write(dev, VE_AVC_ENC_SRAM_DATA,
			     (0xffff / qy[i]) | (((qy[i] + 1) / 2) << 16));
	for (i = 0; i < 64; i++)
		cedrus_write(dev, VE_AVC_ENC_SRAM_DATA,
			     (0xffff / qc[i]) | (((qc[i] + 1) / 2) << 16));
}

void cedrus_jpeg_enc_setup(struct cedrus_dev *dev,
			   struct cedrus_h264_enc_ctx *enc,
			   unsigned int quality,
			   dma_addr_t src_luma, dma_addr_t src_chroma,
			   dma_addr_t dst_addr, size_t dst_size)
{
	u8 qy[64], qc[64];

	cedrus_jpeg_enc_scale(cedrus_jpeg_luma_q, quality, qy);
	cedrus_jpeg_enc_scale(cedrus_jpeg_chroma_q, quality, qc);

	/*
	 * The engine removes the level shift in quantized DC units, the
	 * integer bias 0x400 / q: a DC quantizer that does not divide 1024
	 * shifts every block. Measured on the H2+: DC q 80 (quality 10) put
	 * the decoded luma 8.15 levels high, the 0.8 units truncated from
	 * 12.8, and q 3 put it 0.12 high. A power of two divides it exactly;
	 * the DQT carries the finer value, so the file stays consistent.
	 */
	qy[0] = rounddown_pow_of_two(qy[0]);
	qc[0] = rounddown_pow_of_two(qc[0]);

	/* Encoder on, VLE at the CAPTURE buffer */
	cedrus_h264_enc_vle_begin(dev, dst_addr, dst_size);

	/* The headers go out as they are: no stuffing */
	cedrus_write(dev, VE_AVC_PARAM, VE_AVC_PARAM_JPEG_FILL1);
	cedrus_write(dev, VE_AVC_TRIGGER, VE_AVC_TRIGGER_JPEG_MODE);
	cedrus_jpeg_enc_headers(dev, enc->width, enc->height, qy, qc);

	cedrus_jpeg_enc_load_quant(dev, qy, qc);
	cedrus_h264_enc_vle_wait(dev);
	cedrus_write(dev, VE_AVC_PARAM, VE_AVC_PARAM_JPEG_FILL1 |
		     VE_AVC_PARAM_JPEG_STUFF |
		     VE_AVC_PARAM_JPEG_BIAS_C(0x400 / qc[0]) |
		     VE_AVC_PARAM_JPEG_BIAS_Y(0x400 / qy[0]));

	/*
	 * The H5's engine (VE 0x1718) also zeroes small coefficients in JPEG
	 * mode by the H.264 fixed QP, which resets to 30: at quality 100 a
	 * 640x480 picture coded at 41.35 dB luma, and 50.38 dB with QP 0,
	 * every DCT frequency then kept. Quality is the tables' alone.
	 */
	cedrus_write(dev, VE_AVC_QP, 0);

	/* No reference is coded; the buffers keep every address valid */
	cedrus_h264_enc_program_buffers(dev, enc, &enc->ref_bufs[0],
					&enc->ref_bufs[0], src_luma,
					src_chroma);
}

void cedrus_jpeg_enc_trigger(struct cedrus_dev *dev)
{
	cedrus_write(dev, VE_AVC_TRIGGER, VE_AVC_TRIGGER_JPEG_MODE |
		     VE_AVC_TRIGGER_ENCODE);
}

/*
 * The coded length in bytes, headers included, after EOI is appended at
 * the end of the scan; 0 when the buffer has no room or no kernel mapping.
 */
unsigned int cedrus_jpeg_enc_finish(struct cedrus_dev *dev, void *vaddr,
				    size_t size)
{
	unsigned int len = DIV_ROUND_UP(cedrus_read(dev, VE_AVC_VLE_LENGTH), 8);
	u8 *p = vaddr;

	if (!p || len + 2 > size)
		return 0;

	p[len] = 0xff;
	p[len + 1] = 0xd9;

	return len + 2;
}
