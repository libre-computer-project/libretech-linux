// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU2 (VDPU2) baseline JPEG decoder
 *
 * The register fields, the table buffer layout and the order the tables are
 * written in follow Rockchip MPP's hal_jpegd_vdpu2.c and hal_jpegd_common.c.
 *
 * The JPEG headers are parsed in the kernel with v4l2_jpeg_parse_header(): the
 * OUTPUT queue takes a whole V4L2_PIX_FMT_JPEG picture and the CAPTURE queue
 * receives the picture's own sampling -- NV12 (4:2:0), NV16 (4:2:2), NV24
 * (4:4:4), NV40 (4:4:0), NV11 (4:1:1) or GREY -- so no controls or requests
 * are involved.
 */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <media/v4l2-jpeg.h>
#include <media/v4l2-mem2mem.h>

#include "hantro.h"
#include "hantro_hw.h"

#define VDPU_SWREG(nr)			((nr) * 4)

/* swreg 50 */
#define VDPU_JPEG_FILTERING_DIS		BIT(8)
/* swreg 51 */
#define VDPU_JPEG_STREAM_LEN		GENMASK(23, 0)
/* swreg 53 */
#define VDPU_JPEG_DEC_MODE		3
/* swreg 54: input big endian, everything else little endian, 32-bit swaps */
#define VDPU_JPEG_ENDIAN		(BIT(1) | BIT(2) | BIT(3) | BIT(4) | BIT(5))
/* swreg 56 */
#define VDPU_JPEG_AXI_RD_ID		GENMASK(7, 0)
#define VDPU_JPEG_MAX_BURST		GENMASK(20, 16)
/* swreg 57 */
#define VDPU_JPEG_DEC_E			BIT(0)
#define VDPU_JPEG_CLK_GATE_E		BIT(4)
#define VDPU_JPEG_TIMEOUT_E		BIT(5)
/* swreg 61, 63, 64, 131: table, luma output, stream, chroma output */
#define VDPU_JPEG_QTABLE_BASE		VDPU_SWREG(61)
#define VDPU_JPEG_OUT_BASE		VDPU_SWREG(63)
#define VDPU_JPEG_STREAM_BASE		VDPU_SWREG(64)
#define VDPU_JPEG_CH_OUT_BASE		VDPU_SWREG(131)
/* swreg 120 */
#define VDPU_JPEG_MB_H_EXT		GENMASK(2, 0)
#define VDPU_JPEG_MB_W_EXT		GENMASK(5, 3)
#define VDPU_JPEG_MB_HEIGHT		GENMASK(18, 11)
#define VDPU_JPEG_MB_WIDTH		GENMASK(31, 23)
/* swreg 121 */
#define VDPU_JPEG_SE			GENMASK(7, 0)
#define VDPU_JPEG_FILLDOWN_E		BIT(26)
/* swreg 122 */
#define VDPU_JPEG_CB_DC_VLCTABLE	BIT(2)
#define VDPU_JPEG_CR_DC_VLCTABLE	BIT(3)
#define VDPU_JPEG_CB_AC_VLCTABLE	BIT(4)
#define VDPU_JPEG_CR_AC_VLCTABLE	BIT(5)
#define VDPU_JPEG_STREAM_ALL		BIT(6)
#define VDPU_JPEG_FILLRIGHT_E		BIT(7)
#define VDPU_JPEG_MODE			GENMASK(10, 8)
#define VDPU_JPEG_QTABLES		GENMASK(12, 11)
#define VDPU_JPEG_SYNC_MARKER_E		BIT(25)
#define VDPU_JPEG_STRM_START_BIT	GENMASK(31, 26)
/* swreg 123 */
#define VDPU_JPEG_REST_FREQ		GENMASK(15, 0)
/* swreg 148 */
#define VDPU_JPEG_HEIGHT8_FLAG		BIT(20)
#define VDPU_JPEG_SYN_MARKER_E		BIT(21)

/* swreg 122 jpeg_mode */
#define VDPU_JPEG_YUV400		0
#define VDPU_JPEG_YUV420		2
#define VDPU_JPEG_YUV422		3
#define VDPU_JPEG_YUV444		4
#define VDPU_JPEG_YUV440		5
#define VDPU_JPEG_YUV411		6

#define JPEG_QT_LEN			64
#define JPEG_AC_VALS			162
#define JPEG_DC_VALS			12
/* qtables, AC luma, AC chroma, DC luma, DC chroma, 4 bytes of zero padding */
#define JPEG_TABLES_SIZE		(3 * JPEG_QT_LEN + 2 * JPEG_AC_VALS + \
					 2 * JPEG_DC_VALS + 4)

/* zigzag index -> natural (raster) index */
static const u8 jpeg_zigzag[JPEG_QT_LEN] = {
	 0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

struct jpeg_huff {
	const u8 *bits;		/* 16 code-length counts */
	const u8 *vals;
	unsigned int num_vals;
};

/*
 * Huffman table @id of class @ac, or the Annex K table a stream without a DHT
 * segment (Motion JPEG) implies.
 */
static void jpeg_get_huff(const struct v4l2_jpeg_header *hdr, bool ac,
			  unsigned int id, struct jpeg_huff *h)
{
	const struct v4l2_jpeg_reference *ref =
		&hdr->huffman_tables[(ac ? 2 : 0) + id];
	const u8 *t;
	unsigned int i, n = 0;

	if (ref->start)
		t = ref->start;
	else if (ac)
		t = id ? v4l2_jpeg_ref_table_chroma_ac_ht :
			 v4l2_jpeg_ref_table_luma_ac_ht;
	else
		t = id ? v4l2_jpeg_ref_table_chroma_dc_ht :
			 v4l2_jpeg_ref_table_luma_dc_ht;

	for (i = 0; i < 16; i++)
		n += t[i];

	h->bits = t;
	h->vals = t + 16;
	h->num_vals = n;
}

/* Bytes go to the table in order, packed big endian into each 32-bit word. */
struct jpeg_table_writer {
	u32 *word;
	u32 acc;
	unsigned int shift;
};

static void jpeg_put_byte(struct jpeg_table_writer *w, u8 b)
{
	w->shift -= 8;
	w->acc |= (u32)b << w->shift;
	if (!w->shift) {
		*w->word++ = w->acc;
		w->acc = 0;
		w->shift = 32;
	}
}

static void jpeg_put_vals(struct jpeg_table_writer *w,
			  const struct jpeg_huff *h, unsigned int len)
{
	unsigned int i;

	for (i = 0; i < len; i++)
		jpeg_put_byte(w, h && i < h->num_vals ? h->vals[i] : 0);
}

/* The code-length counts, in the per-register field layout of swreg 134-144. */
static void jpeg_write_code_counts(struct hantro_dev *vpu,
				   const struct jpeg_huff *ac0,
				   const struct jpeg_huff *ac1,
				   const struct jpeg_huff *dc0,
				   const struct jpeg_huff *dc1)
{
	const u8 *a = ac0->bits, *b = ac1->bits;
	const u8 *c = dc0->bits, *d = dc1->bits;

	vdpu_write_relaxed(vpu, (a[0] & 0x3) | (a[1] & 0x7) << 3 |
			   (a[2] & 0xf) << 7 | (a[3] & 0x1f) << 11 |
			   (a[4] & 0x3f) << 16 | (a[5] & 0x7f) << 24,
			   VDPU_SWREG(134));
	vdpu_write_relaxed(vpu, a[6] | a[7] << 8 | a[8] << 16 | a[9] << 24,
			   VDPU_SWREG(135));
	vdpu_write_relaxed(vpu, a[10] | a[11] << 8 | a[12] << 16 | a[13] << 24,
			   VDPU_SWREG(136));
	vdpu_write_relaxed(vpu, a[14] | a[15] << 8 | (b[0] & 0x3) << 16 |
			   (b[1] & 0x7) << 19 | (b[2] & 0xf) << 23 |
			   (b[3] & 0x1f) << 27, VDPU_SWREG(137));
	vdpu_write_relaxed(vpu, (b[4] & 0x3f) | (b[5] & 0x7f) << 8 |
			   b[6] << 16 | b[7] << 24, VDPU_SWREG(138));
	vdpu_write_relaxed(vpu, b[8] | b[9] << 8 | b[10] << 16 | b[11] << 24,
			   VDPU_SWREG(139));
	vdpu_write_relaxed(vpu, b[12] | b[13] << 8 | b[14] << 16 | b[15] << 24,
			   VDPU_SWREG(140));
	vdpu_write_relaxed(vpu, (c[0] & 0x3) | (c[1] & 0x7) << 4 |
			   (c[2] & 0xf) << 8 | (c[3] & 0xf) << 12 |
			   (c[4] & 0xf) << 16 | (c[5] & 0xf) << 20 |
			   (c[6] & 0xf) << 24 | (c[7] & 0xf) << 28,
			   VDPU_SWREG(141));
	vdpu_write_relaxed(vpu, (c[8] & 0xf) | (c[9] & 0xf) << 4 |
			   (c[10] & 0xf) << 8 | (c[11] & 0xf) << 12 |
			   (c[12] & 0xf) << 16 | (c[13] & 0xf) << 20 |
			   (c[14] & 0xf) << 24 | (c[15] & 0xf) << 28,
			   VDPU_SWREG(142));
	vdpu_write_relaxed(vpu, (d[0] & 0x3) | (d[1] & 0x7) << 4 |
			   (d[2] & 0xf) << 8 | (d[3] & 0xf) << 12 |
			   (d[4] & 0xf) << 16 | (d[5] & 0xf) << 20 |
			   (d[6] & 0xf) << 24 | (d[7] & 0xf) << 28,
			   VDPU_SWREG(143));
	vdpu_write_relaxed(vpu, (d[8] & 0xf) | (d[9] & 0xf) << 4 |
			   (d[10] & 0xf) << 8 | (d[11] & 0xf) << 12 |
			   (d[12] & 0xf) << 16 | (d[13] & 0xf) << 20 |
			   (d[14] & 0xf) << 24 | (d[15] & 0xf) << 28,
			   VDPU_SWREG(144));
}

/*
 * The table id a chroma component uses, given that the hardware always takes
 * luma's table as its table 0.
 */
static bool jpeg_chroma_table(unsigned int luma, unsigned int chroma)
{
	return luma == 0 ? chroma : luma != chroma;
}

static bool jpeg_factors(const struct v4l2_jpeg_frame_component_spec *c,
			 u8 h, u8 v)
{
	return c->horizontal_sampling_factor == h &&
	       c->vertical_sampling_factor == v;
}

/*
 * The hardware's jpeg_mode for the picture's sampling, and the CAPTURE format
 * it writes: one luma plane then interleaved CbCr at the chroma's own size.
 */
static int jpeg_mode(const struct v4l2_jpeg_frame_header *f, u32 *mode,
		     u32 *fourcc)
{
	const struct v4l2_jpeg_frame_component_spec *c = f->component;

	if (f->num_components == 1 &&
	    c[0].horizontal_sampling_factor == c[0].vertical_sampling_factor) {
		*mode = VDPU_JPEG_YUV400;
		*fourcc = V4L2_PIX_FMT_GREY;
		return 0;
	}
	if (f->num_components != 3 || !jpeg_factors(&c[1], 1, 1) ||
	    !jpeg_factors(&c[2], 1, 1))
		return -EINVAL;

	if (jpeg_factors(&c[0], 2, 2)) {
		*mode = VDPU_JPEG_YUV420;
		*fourcc = V4L2_PIX_FMT_NV12;
	} else if (jpeg_factors(&c[0], 2, 1)) {
		*mode = VDPU_JPEG_YUV422;
		*fourcc = V4L2_PIX_FMT_NV16;
	} else if (jpeg_factors(&c[0], 1, 1)) {
		*mode = VDPU_JPEG_YUV444;
		*fourcc = V4L2_PIX_FMT_NV24;
	} else if (jpeg_factors(&c[0], 1, 2)) {
		*mode = VDPU_JPEG_YUV440;
		*fourcc = V4L2_PIX_FMT_NV40;
	} else if (jpeg_factors(&c[0], 4, 1)) {
		*mode = VDPU_JPEG_YUV411;
		*fourcc = V4L2_PIX_FMT_NV11;
	} else {
		return -EINVAL;
	}
	return 0;
}

/* A size that ends in a half macroblock: its last 8-line or 8-column block. */
static bool jpeg_half_mb(unsigned int size)
{
	return (size & 0xf) && (size & 0xf) <= 8;
}

int rockchip_vpu2_jpeg_dec_init(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_aux_buf *t = &ctx->jpeg_dec.tables;

	t->size = JPEG_TABLES_SIZE;
	t->cpu = dma_alloc_coherent(vpu->dev, t->size, &t->dma, GFP_KERNEL);
	if (!t->cpu)
		return -ENOMEM;

	return 0;
}

void rockchip_vpu2_jpeg_dec_exit(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_aux_buf *t = &ctx->jpeg_dec.tables;

	dma_free_coherent(vpu->dev, t->size, t->cpu, t->dma);
}

/* A buffer's content is the client's: what is wrong with it is not worth a flood. */
#define jpeg_warn(ctx, fmt, ...)					\
	dev_warn_ratelimited((ctx)->dev->dev, "JPEG: " fmt, ##__VA_ARGS__)

int rockchip_vpu2_jpeg_dec_parse_header(struct vb2_buffer *vb, u32 *width,
					u32 *height, u32 *fourcc)
{
	struct v4l2_jpeg_scan_header scan = {};
	struct v4l2_jpeg_header hdr = { .scan = &scan };
	const void *src = vb2_plane_vaddr(vb, 0);
	u32 mode;
	int ret;

	if (!src)
		return -EINVAL;

	ret = v4l2_jpeg_parse_header((void *)src, vb2_get_plane_payload(vb, 0),
				     &hdr);
	if (ret < 0)
		return ret;

	if (hdr.frame.precision != 8 ||
	    scan.num_components != hdr.frame.num_components)
		return -EINVAL;

	ret = jpeg_mode(&hdr.frame, &mode, fourcc);
	if (ret)
		return ret;

	*width = hdr.frame.width;
	*height = hdr.frame.height;
	return 0;
}

/* Parse the picture and program everything but the decoder enable. */
static int jpeg_dec_program(struct hantro_ctx *ctx,
			    struct vb2_v4l2_buffer *src_buf,
			    struct vb2_v4l2_buffer *dst_buf)
{
	struct hantro_dev *vpu = ctx->dev;
	struct v4l2_jpeg_reference qtables[V4L2_JPEG_MAX_TABLES] = {};
	struct v4l2_jpeg_reference htables[V4L2_JPEG_MAX_TABLES] = {};
	struct v4l2_jpeg_scan_header scan = {};
	struct v4l2_jpeg_header hdr = {};
	struct jpeg_huff ac[2], dc[2];
	struct jpeg_table_writer w;
	unsigned int ncomp, mbw, mbh, i, j, luma_ac, luma_dc, offset;
	u32 len, luma_size, mode, fourcc, reg;
	bool fill_right = false, fill_bottom = false;
	dma_addr_t src_dma, dst_dma;
	u8 *src;
	int ret;

	src = vb2_plane_vaddr(&src_buf->vb2_buf, 0);
	len = vb2_get_plane_payload(&src_buf->vb2_buf, 0);
	if (!src)
		return -EINVAL;

	hdr.scan = &scan;
	hdr.quantization_tables = qtables;
	hdr.huffman_tables = htables;
	ret = v4l2_jpeg_parse_header(src, len, &hdr);
	if (ret < 0) {
		jpeg_warn(ctx, "header parse failed: %d\n", ret);
		return ret;
	}

	ncomp = hdr.frame.num_components;
	if (hdr.frame.precision != 8 || scan.num_components != ncomp) {
		jpeg_warn(ctx, "only 8-bit single-scan baseline is supported\n");
		return -EINVAL;
	}
	ret = jpeg_mode(&hdr.frame, &mode, &fourcc);
	if (ret) {
		jpeg_warn(ctx, "unsupported sampling (%u components)\n", ncomp);
		return ret;
	}
	if (ctx->vpu_dst_fmt->fourcc != fourcc) {
		jpeg_warn(ctx, "this picture's sampling decodes to %p4cc, not %p4cc\n",
			  &fourcc, &ctx->vpu_dst_fmt->fourcc);
		return -EINVAL;
	}

	/*
	 * The picture is decoded in whole MCUs. A 4:1:1 MCU is 32 columns, two
	 * macroblocks, so its width is an even number of macroblocks (NV11 has a
	 * width step of 32); the other MCUs fit whole macroblocks or are filled
	 * to one (fill_right / fill_bottom).
	 */
	mbw = MB_WIDTH(hdr.frame.width);
	if (mode == VDPU_JPEG_YUV411)
		mbw = round_up(mbw, 2);
	mbh = MB_HEIGHT(hdr.frame.height);
	/* hantro rounds the OUTPUT format up to whole macroblocks */
	if (MB_WIDTH(hdr.frame.width) != MB_WIDTH(ctx->src_fmt.width) ||
	    mbh != MB_HEIGHT(ctx->src_fmt.height) ||
	    ctx->dst_fmt.plane_fmt[0].bytesperline != mbw * MB_DIM ||
	    ctx->dst_fmt.height < mbh * MB_DIM) {
		jpeg_warn(ctx, "%ux%u does not match the %ux%u format\n",
			  hdr.frame.width, hdr.frame.height,
			  ctx->src_fmt.width, ctx->src_fmt.height);
		return -EINVAL;
	}

	/*
	 * A picture whose MCU is 8 lines (4:2:2, 4:4:4, 4:1:1, grayscale) or 8
	 * columns (4:4:4, 4:4:0, grayscale) and that ends in half a macroblock:
	 * the hardware fills the other half (MPP's fill_bottom / fill_right).
	 */
	if (mode != VDPU_JPEG_YUV420 && mode != VDPU_JPEG_YUV440)
		fill_bottom = jpeg_half_mb(hdr.frame.height);
	if (mode == VDPU_JPEG_YUV444 || mode == VDPU_JPEG_YUV440 ||
	    mode == VDPU_JPEG_YUV400)
		fill_right = jpeg_half_mb(hdr.frame.width);

	/* the hardware takes luma's Huffman tables as its tables 0 */
	luma_ac = scan.component[0].ac_entropy_coding_table_selector;
	luma_dc = scan.component[0].dc_entropy_coding_table_selector;
	for (i = 0; i < 2; i++) {
		jpeg_get_huff(&hdr, true, i ^ luma_ac, &ac[i]);
		jpeg_get_huff(&hdr, false, i ^ luma_dc, &dc[i]);
	}

	w.word = ctx->jpeg_dec.tables.cpu;
	w.acc = 0;
	w.shift = 32;
	for (i = 0; i < ncomp; i++) {
		const struct v4l2_jpeg_reference *q =
			&qtables[hdr.frame.component[i].quantization_table_selector];
		u8 natural[JPEG_QT_LEN];

		if (!q->start || q->length != JPEG_QT_LEN) {
			jpeg_warn(ctx, "missing 8-bit quantization table\n");
			return -EINVAL;
		}
		for (j = 0; j < JPEG_QT_LEN; j++)
			natural[jpeg_zigzag[j]] = q->start[j];
		for (j = 0; j < JPEG_QT_LEN; j++)
			jpeg_put_byte(&w, natural[j]);
	}
	jpeg_put_vals(&w, &ac[0], JPEG_AC_VALS);
	jpeg_put_vals(&w, ncomp > 1 ? &ac[1] : NULL, JPEG_AC_VALS);
	jpeg_put_vals(&w, &dc[0], JPEG_DC_VALS);
	jpeg_put_vals(&w, ncomp > 1 ? &dc[1] : NULL, JPEG_DC_VALS);
	jpeg_put_vals(&w, NULL, 4);

	jpeg_write_code_counts(vpu, &ac[0], &ac[1], &dc[0], &dc[1]);

	src_dma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	dst_dma = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	luma_size = ctx->dst_fmt.plane_fmt[0].bytesperline * ctx->dst_fmt.height;
	/* the stream base is 8-byte aligned; the rest is a start bit */
	offset = hdr.ecs_offset & ~7;

	vdpu_write_relaxed(vpu, VDPU_JPEG_FILTERING_DIS, VDPU_SWREG(50));
	vdpu_write_relaxed(vpu, FIELD_PREP(VDPU_JPEG_STREAM_LEN, len - offset),
			   VDPU_SWREG(51));
	vdpu_write_relaxed(vpu, 0, VDPU_SWREG(52));
	vdpu_write_relaxed(vpu, VDPU_JPEG_DEC_MODE, VDPU_SWREG(53));
	vdpu_write_relaxed(vpu, VDPU_JPEG_ENDIAN, VDPU_SWREG(54));
	vdpu_write_relaxed(vpu, FIELD_PREP(VDPU_JPEG_AXI_RD_ID, 0xff) |
			   FIELD_PREP(VDPU_JPEG_MAX_BURST, 16), VDPU_SWREG(56));
	/* no VDPU_JPEG_TIMEOUT_E: see rockchip_vpu2_vdpu_irq() */
	vdpu_write_relaxed(vpu, VDPU_JPEG_CLK_GATE_E, VDPU_SWREG(57));

	vdpu_write_relaxed(vpu, ctx->jpeg_dec.tables.dma, VDPU_JPEG_QTABLE_BASE);
	vdpu_write_relaxed(vpu, dst_dma, VDPU_JPEG_OUT_BASE);
	/* grayscale has no chroma plane, and none is written */
	vdpu_write_relaxed(vpu, mode == VDPU_JPEG_YUV400 ? dst_dma :
			   dst_dma + luma_size, VDPU_JPEG_CH_OUT_BASE);
	vdpu_write_relaxed(vpu, src_dma + offset, VDPU_JPEG_STREAM_BASE);

	reg = FIELD_PREP(VDPU_JPEG_MB_H_EXT, mbh >> 8) |
	      FIELD_PREP(VDPU_JPEG_MB_W_EXT, mbw >> 9) |
	      FIELD_PREP(VDPU_JPEG_MB_HEIGHT, mbh & 0xff) |
	      FIELD_PREP(VDPU_JPEG_MB_WIDTH, mbw & 0x1ff);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(120));
	vdpu_write_relaxed(vpu, FIELD_PREP(VDPU_JPEG_SE, 63) |
			   (fill_bottom ? VDPU_JPEG_FILLDOWN_E : 0),
			   VDPU_SWREG(121));

	reg = VDPU_JPEG_STREAM_ALL |
	      FIELD_PREP(VDPU_JPEG_MODE, mode) |
	      FIELD_PREP(VDPU_JPEG_QTABLES, ncomp) |
	      FIELD_PREP(VDPU_JPEG_STRM_START_BIT, (hdr.ecs_offset & 7) * 8);
	if (ncomp > 1) {
		if (jpeg_chroma_table(luma_dc, scan.component[1].dc_entropy_coding_table_selector))
			reg |= VDPU_JPEG_CB_DC_VLCTABLE;
		if (jpeg_chroma_table(luma_dc, scan.component[2].dc_entropy_coding_table_selector))
			reg |= VDPU_JPEG_CR_DC_VLCTABLE;
		if (jpeg_chroma_table(luma_ac, scan.component[1].ac_entropy_coding_table_selector))
			reg |= VDPU_JPEG_CB_AC_VLCTABLE;
		if (jpeg_chroma_table(luma_ac, scan.component[2].ac_entropy_coding_table_selector))
			reg |= VDPU_JPEG_CR_AC_VLCTABLE;
	}
	if (hdr.restart_interval)
		reg |= VDPU_JPEG_SYNC_MARKER_E;
	if (fill_right)
		reg |= VDPU_JPEG_FILLRIGHT_E;
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(122));
	vdpu_write_relaxed(vpu, FIELD_PREP(VDPU_JPEG_REST_FREQ, hdr.restart_interval),
			   VDPU_SWREG(123));
	/* height 8-aligned but not 16-aligned, for the 8-line MCU samplings */
	vdpu_write_relaxed(vpu, VDPU_JPEG_SYN_MARKER_E |
			   (fill_bottom && mode != VDPU_JPEG_YUV400 ?
			    VDPU_JPEG_HEIGHT8_FLAG : 0), VDPU_SWREG(148));

	return 0;
}

int rockchip_vpu2_jpeg_dec_run(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	u32 reg;
	int ret;

	hantro_start_prepare_run(ctx);

	ret = jpeg_dec_program(ctx, hantro_get_src_buf(ctx),
			       hantro_get_dst_buf(ctx));
	if (ret) {
		hantro_abort_prepare_run(ctx);
		return ret;
	}

	/* Kick the watchdog and start decoding */
	hantro_end_prepare_run(ctx);

	reg = vdpu_read(vpu, VDPU_SWREG(57)) | VDPU_JPEG_DEC_E;
	vdpu_write(vpu, reg, VDPU_SWREG(57));

	return 0;
}
