// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU MPEG-4 Part 2 decoder helpers
 *
 * Copyright (C) 2026 Libre Computer Project
 *
 * Shared by the VDPU2 backend (rockchip_vpu2_hw_mpeg4_dec.c): the
 * quantisation table and the direct-mode motion vector buffer. The register
 * programming follows Rockchip MPP's hal_m4vd_vdpu2.c, the vendor userspace
 * driver for the same block.
 */

#include "hantro.h"
#include "hantro_hw.h"

/* Zigzag scan position -> raster position (ISO/IEC 14496-2 Figure 7-2). */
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

/* Default matrices, raster order (ISO/IEC 14496-2 6.3.3, Table 6-12). */
static const u8 default_intra_matrix[64] = {
	 8, 17, 18, 19, 21, 23, 25, 27,
	17, 18, 19, 21, 23, 25, 27, 28,
	20, 21, 22, 23, 24, 26, 28, 30,
	21, 22, 23, 24, 26, 28, 30, 32,
	22, 23, 24, 26, 28, 30, 32, 35,
	23, 24, 26, 28, 30, 32, 35, 38,
	25, 26, 28, 30, 32, 35, 38, 41,
	27, 28, 30, 32, 35, 38, 41, 45
};

static const u8 default_non_intra_matrix[64] = {
	16, 17, 18, 19, 20, 21, 22, 23,
	17, 18, 19, 20, 21, 22, 23, 24,
	18, 19, 20, 21, 22, 23, 24, 25,
	19, 20, 21, 22, 23, 24, 26, 27,
	20, 21, 22, 23, 25, 26, 27, 28,
	21, 22, 23, 24, 26, 27, 28, 30,
	22, 23, 24, 26, 27, 28, 30, 31,
	23, 24, 25, 27, 28, 30, 31, 33
};

/* Direct-mode MV buffer, sized as MPP sizes it: 1920x1088, 4 words per MB. */
#define MPEG4_MV_BUF_SIZE	((1920 / 16) * (1088 / 16) * 4 * sizeof(u32))

/*
 * The hardware reads 128 bytes: the intra matrix, then the non-intra one,
 * each in raster order, with the intra DC entry forced to 8. MPP's VDPU2 HAL
 * passes its default matrices in raster order; the control carries a loaded
 * matrix in bitstream (zigzag) order, so it is put into raster order here.
 * Measured on RK3328: zigzag order reads 37 dB, raster order max error 1.
 */
void hantro_mpeg4_dec_copy_qtable(u8 *qtable,
				  const struct v4l2_ctrl_mpeg4_quantisation *ctrl)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(zigzag); i++) {
		qtable[zigzag[i]] = (ctrl->flags & V4L2_MPEG4_QUANT_FLAG_LOAD_INTRA) ?
				    ctrl->intra_quantiser_matrix[i] :
				    default_intra_matrix[zigzag[i]];
		qtable[64 + zigzag[i]] =
			(ctrl->flags & V4L2_MPEG4_QUANT_FLAG_LOAD_NON_INTRA) ?
			ctrl->non_intra_quantiser_matrix[i] :
			default_non_intra_matrix[zigzag[i]];
	}
	qtable[0] = 8;
}

static unsigned int stream_bit(const u8 *buf, size_t pos)
{
	return (buf[pos >> 3] >> (7 - (pos & 7))) & 1;
}

/*
 * Length in zero bits of a resync marker starting at byte @q, or 0 if
 * there is none: 16 to 22 zeros and a one (23 zeros and a one is the next
 * start code). Macroblock data never holds 16 zeros in a row.
 */
static unsigned int resync_marker_zeros(const u8 *buf, size_t len, size_t q)
{
	size_t pos = q * 8, end = len * 8;
	unsigned int z = 0;

	if (q + 2 >= len || buf[q] || buf[q + 1])
		return 0;
	while (pos < end && !stream_bit(buf, pos) && z < 23) {
		pos++;
		z++;
	}
	return (z >= 16 && z <= 22 && pos < end) ? z : 0;
}

/* A bit writer over @buf, @cap bytes; @over is set, and nothing more is
 * written, once a write would pass the end. */
struct m4_bitw {
	u8 *buf;
	size_t pos, cap;
	bool over;
};

static void m4_put_bit(struct m4_bitw *w, unsigned int b)
{
	u8 *p;

	if (w->over || w->pos >= w->cap * 8) {
		w->over = true;
		return;
	}
	p = &w->buf[w->pos >> 3];
	if (b)
		*p |= 0x80 >> (w->pos & 7);
	else
		*p &= ~(0x80 >> (w->pos & 7));
	w->pos++;
}

/* bits [@a, @b) of @src, byte by byte where the alignment allows */
static void m4_put_bits(struct m4_bitw *w, const u8 *src, size_t a, size_t b)
{
	if (w->over)
		return;
	while (a < b && ((w->pos & 7) || (b - a) < 8))
		m4_put_bit(w, stream_bit(src, a++));
	if (a >= b)
		return;
	if (w->pos + (b - a) > w->cap * 8) {
		w->over = true;
		return;
	}
	if (!(a & 7)) {
		size_t n = (b - a) >> 3;

		memcpy(&w->buf[w->pos >> 3], &src[a >> 3], n);
		w->pos += n * 8;
		a += n * 8;
	} else {
		unsigned int sh = a & 7;

		for (; b - a >= 8; a += 8, w->pos += 8)
			w->buf[w->pos >> 3] = (src[a >> 3] << sh) |
					      (src[(a >> 3) + 1] >> (8 - sh));
	}
	while (a < b)
		m4_put_bit(w, stream_bit(src, a++));
}

/*
 * Two VDPU2 faults with video packets, both mended in a copy of the stream
 * (hantro_mpeg4_dec_fix_packets()). A packet header is the resync marker,
 * macroblock_number, quant_scale (5 bits) and header_extension_code; both
 * ends of a packet are byte-aligned.
 *
 * @strip_empty: the VDPU2 decodes a B-VOP wrong when it holds an EMPTY video
 * packet: a header followed only by stuffing and the next marker. ffmpeg's
 * slice-threaded encoder writes runs of them over skipped areas, where a B
 * macroblock carries no bits. An empty packet changes nothing a decoder
 * reconstructs (its macroblocks are skipped and the next header sets the
 * quantiser again), so it is cut out whole. A packet with the header
 * extension, and the last packet, are never treated as empty.
 *
 * @widen: the VDPU2 reads macroblock_number fls(mb_count) bits wide, where
 * the standard says ceil(log2(mb_count)), the same except when mb_count is a
 * power of two, where it reads one bit more and every packeted VOP decodes
 * wrong. Measured on the RK3328: a packeted clip of 16, 32, 64 or 256
 * macroblocks decodes at about 6-7 dB to software, and right (67-75 dB)
 * with one leading zero bit added to each macroblock_number; at 9, 36 and
 * 100 the added bit breaks it. So each packet is copied with a 0 bit after
 * the marker and its stuffing rewritten for the new length: the field keeps
 * its value and every other bit is unchanged.
 *
 * Copies the @len bytes of @src (a VOP, its packets found after byte @start)
 * to @dst (@dst_size bytes) and returns the new length, or 0 when nothing
 * changed or the stream cannot be rewritten (decode @src as it is).
 */
size_t hantro_mpeg4_dec_fix_packets(u8 *dst, size_t dst_size, const u8 *src,
				    size_t len, size_t start,
				    unsigned int mb_count, bool strip_empty,
				    bool widen)
{
	unsigned int mbn = max(fls(mb_count - 1), 1);
	struct m4_bitw w = { .buf = dst, .cap = dst_size };
	size_t q, prev = 0, prev_z = 0;
	bool changed = false;

	for (q = start; q <= len; q++) {
		unsigned int z = q + 2 < len ? resync_marker_zeros(src, len, q) : 0;
		bool last = q == len;
		size_t h, p, s;

		if (!z && !last)
			continue;
		if (!prev_z) {
			if (last)
				break;
			/* the VOP header and the first packet, which has no header */
			m4_put_bits(&w, src, 0, q * 8);
			goto next;
		}
		/* the packet [@prev, @q) */
		h = prev * 8 + prev_z + 1 + mbn + 5;
		if (strip_empty && !last && !stream_bit(src, h) &&
		    q * 8 - (h + 1) >= 1 && q * 8 - (h + 1) <= 8 &&
		    !stream_bit(src, h + 1)) {
			for (p = h + 2; p < q * 8 && stream_bit(src, p); p++)
				;
			if (p == q * 8) {
				changed = true;
				goto next;
			}
		}
		if (!widen) {
			m4_put_bits(&w, src, prev * 8, q * 8);
			goto next;
		}
		/*
		 * The stuffing: the last 0 bit and the 1s after it (1 to 8 bits).
		 * Zero bytes after the last packet's stuffing would be read as
		 * stuffing too; they follow the last macroblock, which the
		 * decoder stops at, so carrying them shifted is harmless, where
		 * trimming them could cut a data byte of seven zero bits and a
		 * one-bit stuffing.
		 */
		for (s = q * 8; s > prev * 8 && stream_bit(src, s - 1); s--)
			;
		if (s <= prev * 8 + prev_z + 1 + mbn || q * 8 - (s - 1) > 8)
			return 0;
		s--;
		m4_put_bits(&w, src, prev * 8, prev * 8 + prev_z + 1);
		m4_put_bit(&w, 0);
		m4_put_bits(&w, src, prev * 8 + prev_z + 1, s);
		m4_put_bit(&w, 0);
		while (w.pos & 7)
			m4_put_bit(&w, 1);
		changed = true;
next:
		if (last)
			break;
		prev = q;
		prev_z = z;
		q += 1;
	}
	if (!changed || w.over || (w.pos & 7))
		return 0;
	return w.pos >> 3;
}

int hantro_mpeg4_dec_init(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_mpeg4_dec_hw_ctx *m4 = &ctx->mpeg4_dec;

	m4->strm.cpu = NULL;
	m4->strm.size = 0;
	m4->qtable.size = 2 * ARRAY_SIZE(zigzag);
	m4->qtable.cpu = dma_alloc_coherent(vpu->dev, m4->qtable.size,
					    &m4->qtable.dma, GFP_KERNEL);
	if (!m4->qtable.cpu)
		return -ENOMEM;

	m4->mv.size = MPEG4_MV_BUF_SIZE;
	m4->mv.cpu = dma_alloc_coherent(vpu->dev, m4->mv.size,
					&m4->mv.dma, GFP_KERNEL);
	if (!m4->mv.cpu) {
		dma_free_coherent(vpu->dev, m4->qtable.size, m4->qtable.cpu,
				  m4->qtable.dma);
		return -ENOMEM;
	}

	return 0;
}

void hantro_mpeg4_dec_exit(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_mpeg4_dec_hw_ctx *m4 = &ctx->mpeg4_dec;

	if (m4->strm.cpu)
		dma_free_coherent(vpu->dev, m4->strm.size, m4->strm.cpu,
				  m4->strm.dma);
	m4->strm.cpu = NULL;
	dma_free_coherent(vpu->dev, m4->mv.size, m4->mv.cpu, m4->mv.dma);
	dma_free_coherent(vpu->dev, m4->qtable.size, m4->qtable.cpu,
			  m4->qtable.dma);
}
