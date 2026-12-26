// SPDX-License-Identifier: GPL-2.0
/*
 * Cedrus VPU driver - JPEG decoding
 *
 * Copyright (C) 2022 Emmanuel Gil Peyrot <linkmauve@linkmauve.fr>
 *
 * Based on the cedrus_mpeg2.c implementation and the CedarX JPEG register
 * documentation from linux-sunxi.org/CedarX/JPEG-MJPEG_Decoding.
 *
 * The JPEG decoder shares the MPEG engine register space (base + 0x100).
 * It uses the same VLD (variable-length decoder), IQ (inverse quantization),
 * and IDCT blocks as MPEG, plus JPEG-specific Huffman table loading via
 * the SRAM read/write interface and a JPEG-specific trigger mode.
 */

#include <media/videobuf2-dma-contig.h>
#include <media/v4l2-jpeg.h>

#include "cedrus.h"
#include "cedrus_hw.h"
#include "cedrus_regs.h"

static enum cedrus_irq_status cedrus_jpeg_irq_status(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	u32 reg;

	reg = cedrus_read(dev, VE_DEC_MPEG_STATUS);
	reg &= VE_DEC_MPEG_STATUS_CHECK_MASK;

	if (!reg)
		return CEDRUS_IRQ_NONE;

	if (reg & VE_DEC_MPEG_STATUS_CHECK_ERROR)
		return CEDRUS_IRQ_ERROR;

	return CEDRUS_IRQ_OK;
}

static void cedrus_jpeg_irq_clear(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;

	cedrus_write(dev, VE_DEC_MPEG_STATUS, VE_DEC_MPEG_STATUS_CHECK_MASK);
}

static void cedrus_jpeg_irq_disable(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	u32 reg = cedrus_read(dev, VE_DEC_MPEG_CTRL);

	reg &= ~VE_DEC_MPEG_CTRL_IRQ_MASK;

	cedrus_write(dev, VE_DEC_MPEG_CTRL, reg);
}

/*
 * Write one Huffman table header into SRAM.
 *
 * The hardware expects 16 start codes (16 x u16 = 8 x u32), followed by
 * 16 offsets (16 x u8 = 4 x u32), followed by 4 words of padding.
 * Total: 16 u32 words per table header.
 */
static int cedrus_write_table_header(struct cedrus_dev *dev,
				     struct v4l2_jpeg_reference *table)
{
	u16 start_codes[16];
	u8 offsets[16];
	u16 code;
	unsigned int count;
	u32 *ptr32;
	u8 *ptr;
	int i;

	ptr = table->start;
	if (!ptr)
		return -EINVAL;

	/* Build start codes and offsets from the 16-byte lengths table */
	count = 0;
	code = 0;
	for (i = 0; i < 16; i++) {
		offsets[i] = count;
		start_codes[i] = code;
		count += ptr[i];
		code += ptr[i];
		code *= 2;
	}

	/* Mark unused code lengths with 0xffff */
	for (i = 15; i >= 0 && !ptr[i]; i--)
		start_codes[i] = 0xffff;

	/* Write start codes (8 u32 words) */
	ptr32 = (u32 *)start_codes;
	for (i = 0; i < 8; i++)
		cedrus_write(dev, VE_DEC_MPEG_SRAM_RW_DATA, ptr32[i]);

	/* Write offsets (4 u32 words) */
	ptr32 = (u32 *)offsets;
	for (i = 0; i < 4; i++)
		cedrus_write(dev, VE_DEC_MPEG_SRAM_RW_DATA, ptr32[i]);

	/* 4 words of padding */
	for (i = 0; i < 4; i++)
		cedrus_write(dev, VE_DEC_MPEG_SRAM_RW_DATA, 0);

	return 0;
}

/*
 * Write Huffman tables for JPEG decode via the SRAM interface.
 *
 * The hardware SRAM layout is:
 *   Offset 0x000: 4 table headers (16 words each = 64 words total)
 *   Offset 0x100: 192 words of padding/reserved
 *   Offset 0x400: 4 symbol value tables (64 words each = 256 words total)
 *
 * Tables are ordered: luma-DC, luma-AC, chroma-DC, chroma-AC
 */
static int cedrus_jpeg_write_dh_tables(struct cedrus_dev *dev,
				       struct v4l2_jpeg_header *hdr)
{
	struct v4l2_jpeg_reference *tables[4];
	struct v4l2_jpeg_reference *table;
	struct v4l2_jpeg_scan_component_spec *comp;
	unsigned int i, j;
	size_t length;
	u32 *ptr, val;
	int ret;

	/* Start SRAM write at offset 0 */
	cedrus_write(dev, VE_DEC_MPEG_SRAM_RW_OFFSET, 0);

	/* Select tables for components 0 and 1 (luma and chroma) */
	j = 0;
	for (i = 0; i < 2; i++) {
		comp = &hdr->scan->component[i];
		tables[j++] = &hdr->huffman_tables[comp->dc_entropy_coding_table_selector];
		tables[j++] = &hdr->huffman_tables[comp->ac_entropy_coding_table_selector + 2];
	}

	/* Write 4 table headers */
	for (i = 0; i < 4; i++) {
		ret = cedrus_write_table_header(dev, tables[i]);
		if (ret)
			return ret;
	}

	/* 192 words of padding between headers and symbol values */
	for (i = 0; i < 192; i++)
		cedrus_write(dev, VE_DEC_MPEG_SRAM_RW_DATA, 0);

	/* Write 4 symbol value tables (up to 256 bytes each, padded to 64 words) */
	for (i = 0; i < 4; i++) {
		table = tables[i];
		/* Symbol values start after the 16-byte lengths table */
		ptr = (u32 *)&table->start[16];
		length = table->length - 16;

		/* Write full u32 words */
		for (j = 0; j < length / 4; j++)
			cedrus_write(dev, VE_DEC_MPEG_SRAM_RW_DATA, ptr[j]);

		/* Write remaining bytes if not u32-aligned */
		if (length & 3) {
			val = 0;
			for (j = 0; j < (length & 3); j++)
				val = (val << 8) | table->start[15 + length - j];
			cedrus_write(dev, VE_DEC_MPEG_SRAM_RW_DATA, val);
		}

		/* Pad to 64 words per table */
		for (j = 0; j < 64 - DIV_ROUND_UP(length, 4); j++)
			cedrus_write(dev, VE_DEC_MPEG_SRAM_RW_DATA, 0);
	}

	return 0;
}

/*
 * Write a quantization matrix using the IQ matrix input register.
 * Same register as MPEG2 quantization -- the hardware reuses the IQ block.
 */
static int cedrus_write_quantization_matrix(struct cedrus_dev *dev, u32 flags,
					    struct v4l2_jpeg_reference *table)
{
	const u8 *matrix;
	u32 reg, val;
	int i;

	matrix = table->start;
	if (!matrix)
		return -EINVAL;

	for (i = 0; i < 64; i++) {
		val = *matrix++;
		/* 16-bit precision quantization tables */
		if (table->length > 64)
			val = (val << 8) | *matrix++;

		reg = VE_DEC_MPEG_IQMINPUT_WEIGHT(i, val);
		reg |= flags;

		cedrus_write(dev, VE_DEC_MPEG_IQMINPUT, reg);
	}

	return 0;
}

static int cedrus_jpeg_setup(struct cedrus_ctx *ctx, struct cedrus_run *run)
{
	struct cedrus_dev *dev = ctx->dev;
	dma_addr_t src_buf_addr, dst_luma_addr, dst_chroma_addr;
	struct v4l2_jpeg_scan_header scan_header = {};
	struct v4l2_jpeg_reference quantization_tables[4] = {};
	struct v4l2_jpeg_reference huffman_tables[4] = {};
	struct v4l2_jpeg_header header = {
		.scan = &scan_header,
		.quantization_tables = quantization_tables,
		.huffman_tables = huffman_tables,
	};
	struct vb2_buffer *src_buf = &run->src->vb2_buf;
	struct v4l2_jpeg_frame_component_spec *components;
	u32 reg, subsampling;
	unsigned long size;
	int ret, index;
	u8 hmax, vmax;
	u16 width, height;

	size = vb2_get_plane_payload(src_buf, 0);
	ret = v4l2_jpeg_parse_header(vb2_plane_vaddr(src_buf, 0), size,
				     &header);
	if (ret < 0) {
		v4l2_err(&dev->v4l2_dev,
			 "failed to parse JPEG header: %d\n", ret);
		return -EINVAL;
	}

	width = header.frame.width;
	height = header.frame.height;
	if (width > 2048 || height > 2048) {
		v4l2_err(&dev->v4l2_dev,
			 "unsupported JPEG resolution %ux%u (max 2048x2048)\n",
			 width, height);
		return -EINVAL;
	}

	if (!cedrus_dst_fits(ctx, width, height))
		return -EINVAL;

	if (header.frame.precision != 8) {
		v4l2_err(&dev->v4l2_dev,
			 "unsupported JPEG precision %u (8 required)\n",
			 header.frame.precision);
		return -EINVAL;
	}

	if (header.frame.num_components != 3) {
		v4l2_err(&dev->v4l2_dev,
			 "unsupported JPEG with %u components (3 required)\n",
			 header.frame.num_components);
		return -EINVAL;
	}

	/*
	 * Determine chroma subsampling from the sampling factors.
	 * Pack H[0]:V[0]:H[1]:V[1]:H[2]:V[2] into a single integer
	 * for easy comparison.
	 */
	components = header.frame.component;
	index = components[0].horizontal_sampling_factor << 20 |
		components[0].vertical_sampling_factor << 16 |
		components[1].horizontal_sampling_factor << 12 |
		components[1].vertical_sampling_factor << 8 |
		components[2].horizontal_sampling_factor << 4 |
		components[2].vertical_sampling_factor;

	switch (index) {
	case 0x221111:
		subsampling = VE_DEC_MPEG_TRIGGER_CHROMA_FMT_420;
		break;
	case 0x211111:
		subsampling = VE_DEC_MPEG_TRIGGER_CHROMA_FMT_422;
		break;
	case 0x111111:
		subsampling = VE_DEC_MPEG_TRIGGER_CHROMA_FMT_444;
		break;
	case 0x121111:
		subsampling = VE_DEC_MPEG_TRIGGER_CHROMA_FMT_422T;
		break;
	default:
		v4l2_err(&dev->v4l2_dev,
			 "unsupported JPEG subsampling 0x%06x\n", index);
		return -EINVAL;
	}

	ctx->codec.jpeg.subsampling = subsampling;

	/* Activate MPEG engine (JPEG shares the MPEG engine). */
	cedrus_engine_enable(ctx);

	/* Write initial JPEG trigger with subsampling info. */
	reg = VE_DEC_MPEG_TRIGGER_JPEG | subsampling;
	cedrus_write(dev, VE_DEC_MPEG_TRIGGER, reg);

	/* Set JPEG restart interval. */
	cedrus_write(dev, VE_DEC_MPEG_JPEG_RES_INT, header.restart_interval);

	/*
	 * Set JPEG resolution in MCU blocks.
	 * Each MCU dimension is 8 * max_sampling_factor pixels.
	 */
	hmax = components[0].horizontal_sampling_factor;
	vmax = components[0].vertical_sampling_factor;
	for (index = 1; index < 3; index++) {
		if (hmax < components[index].horizontal_sampling_factor)
			hmax = components[index].horizontal_sampling_factor;
		if (vmax < components[index].vertical_sampling_factor)
			vmax = components[index].vertical_sampling_factor;
	}

	reg = VE_DEC_MPEG_JPEG_SIZE_WIDTH(DIV_ROUND_UP(width, 8 * hmax));
	reg |= VE_DEC_MPEG_JPEG_SIZE_HEIGHT(DIV_ROUND_UP(height, 8 * vmax));
	cedrus_write(dev, VE_DEC_MPEG_JPEG_SIZE, reg);

	/* Load intra quantisation matrix (luma). */
	index = components[0].quantization_table_selector;
	ret = cedrus_write_quantization_matrix(dev,
					       VE_DEC_MPEG_IQMINPUT_FLAG_INTRA,
					       &quantization_tables[index]);
	if (ret)
		return ret;

	/* Load non-intra quantisation matrix (chroma). */
	index = components[1].quantization_table_selector;
	ret = cedrus_write_quantization_matrix(dev,
					       VE_DEC_MPEG_IQMINPUT_FLAG_NON_INTRA,
					       &quantization_tables[index]);
	if (ret)
		return ret;

	/* Load Huffman tables into SRAM. */
	ret = cedrus_jpeg_write_dh_tables(dev, &header);
	if (ret)
		return ret;

	/* JPEG outputs to rotation/scale down output buffers. */
	dst_luma_addr = cedrus_dst_buf_addr(ctx, &run->dst->vb2_buf, 0);
	dst_chroma_addr = cedrus_dst_buf_addr(ctx, &run->dst->vb2_buf, 1);

	cedrus_write(dev, VE_DEC_MPEG_ROT_LUMA, dst_luma_addr);
	cedrus_write(dev, VE_DEC_MPEG_ROT_CHROMA, dst_chroma_addr);

	/*
	 * The rotation/scale-down output takes its format from the secondary
	 * output format (VE_CHROMA_BUF_LEN bits 31:30, EXT reading bits 2:0 of
	 * VE_PRIMARY_OUT_FMT), not the primary one cedrus_dst_format_set()
	 * wrote: left at 0 it is 32x32-tiled NV12 whatever the capture format
	 * (measured on the H5). The chroma length is a U plane's for YU12/YV12.
	 */
	if (ctx->dst_fmt.pixelformat != V4L2_PIX_FMT_NV12_32L32) {
		u32 chroma_len = ctx->dst_fmt.bytesperline *
				 ALIGN(ctx->dst_fmt.height, 16) / 4;
		u32 sec;

		switch (ctx->dst_fmt.pixelformat) {
		case V4L2_PIX_FMT_YUV420:
			sec = VE_SECONDARY_OUT_FMT_YU12;
			break;
		case V4L2_PIX_FMT_YVU420:
			sec = VE_SECONDARY_OUT_FMT_YV12;
			break;
		case V4L2_PIX_FMT_NV21:
			sec = VE_SECONDARY_OUT_FMT_EXT;
			cedrus_write(dev, VE_PRIMARY_OUT_FMT,
				     VE_PRIMARY_OUT_FMT_NV21 |
				     VE_SECONDARY_OUT_FMT_EXT_NV21);
			break;
		case V4L2_PIX_FMT_NV12:
		default:
			sec = VE_SECONDARY_OUT_FMT_EXT;
			cedrus_write(dev, VE_PRIMARY_OUT_FMT,
				     VE_PRIMARY_OUT_FMT_NV12 |
				     VE_SECONDARY_OUT_FMT_EXT_NV12);
			break;
		}
		cedrus_write(dev, VE_CHROMA_BUF_LEN,
			     sec | VE_CHROMA_BUF_LEN_SDRT(chroma_len));
	}

	/* Disable rotation and scaling. */
	cedrus_write(dev, VE_DEC_MPEG_SD_ROT_DBLK_CTL, 0);

	/* Source offset and length in bits. */
	cedrus_write(dev, VE_DEC_MPEG_VLD_OFFSET, 8 * header.ecs_offset);

	reg = size * 8;
	cedrus_write(dev, VE_DEC_MPEG_VLD_LEN, reg);

	/* Source beginning and end addresses. */
	src_buf_addr = vb2_dma_contig_plane_dma_addr(src_buf, 0);

	reg = VE_DEC_MPEG_VLD_ADDR_BASE(src_buf_addr);
	reg |= VE_DEC_MPEG_VLD_ADDR_VALID_PIC_DATA;
	reg |= VE_DEC_MPEG_VLD_ADDR_LAST_PIC_DATA;
	reg |= VE_DEC_MPEG_VLD_ADDR_FIRST_PIC_DATA;

	cedrus_write(dev, VE_DEC_MPEG_VLD_ADDR, reg);

	reg = src_buf_addr + size;
	cedrus_write(dev, VE_DEC_MPEG_VLD_END_ADDR, reg);

	/*
	 * Enable interrupts and configure downsampling.
	 * For 4:2:2, 4:2:2T, and 4:4:4 input, force output to 4:2:0
	 * since the driver only supports NV12 capture format.
	 */
	reg = VE_DEC_MPEG_CTRL_IRQ_MASK;
	if (subsampling == VE_DEC_MPEG_TRIGGER_CHROMA_FMT_422 ||
	    subsampling == VE_DEC_MPEG_TRIGGER_CHROMA_FMT_422T ||
	    subsampling == VE_DEC_MPEG_TRIGGER_CHROMA_FMT_444)
		reg |= VE_DEC_MPEG_CTRL_JPEG_FORCE_420;

	cedrus_write(dev, VE_DEC_MPEG_CTRL, reg);

	return 0;
}

static void cedrus_jpeg_trigger(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	u32 reg;

	/* Trigger JPEG engine decode. */
	reg = VE_DEC_MPEG_TRIGGER_HW_JPEG_VLD | VE_DEC_MPEG_TRIGGER_JPEG;
	reg |= ctx->codec.jpeg.subsampling;

	cedrus_write(dev, VE_DEC_MPEG_TRIGGER, reg);
}

struct cedrus_dec_ops cedrus_dec_ops_jpeg = {
	.irq_clear	= cedrus_jpeg_irq_clear,
	.irq_disable	= cedrus_jpeg_irq_disable,
	.irq_status	= cedrus_jpeg_irq_status,
	.setup		= cedrus_jpeg_setup,
	.trigger	= cedrus_jpeg_trigger,
};
