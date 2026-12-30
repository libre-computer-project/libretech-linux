// SPDX-License-Identifier: GPL-2.0-only
/*
 * Checks for the registers of one neural network layer
 *
 * Copyright (C) 2026 Libre Computer
 *
 * A layer is the register values of the compute units it uses. All addresses
 * in them are engine addresses, which go through the page table of the file.
 * That alone is not enough: the page table has no read-only entries, so a job
 * could write over its own command memory after the kernel has checked it.
 * Only the write unit can write to memory. Its registers are therefore checked
 * until the last byte that it can reach is known, and every mode in which that
 * is not known is refused.
 *
 * The other units cannot damage anything: what they read must be mapped for the
 * file, or the job fails. But sizes that do not fit together make a unit wait
 * for data that never comes, until the job times out and the engine is reset.
 * So the sizes, the areas to read and the space in the convolution buffer are
 * checked as well.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/math.h>

#include <drm/drm_gem.h>

#include "adla_drv.h"

/* MC, convolution */
#define MC_IN_SIZE			0x00
#define MC_IN_CHANNELS			0x04
#define  MC_IN_CHANNELS_VAL		GENMASK(15, 0)
#define  MC_OUT_WIDTH			GENMASK(31, 16)
#define MC_OUT				0x08
#define  MC_OUT_HEIGHT			GENMASK(9, 0)
#define  MC_OUT_CHANNELS		GENMASK(31, 16)
#define MC_KERNEL			0x0c
#define  MC_KERNEL_W			GENMASK(7, 0)
#define  MC_KERNEL_H			GENMASK(15, 8)
#define  MC_PAD_LEFT			GENMASK(23, 16)
#define  MC_PAD_TOP			GENMASK(31, 24)
#define MC_STRIDE			0x10
#define  MC_STRIDE_W			GENMASK(15, 8)
#define  MC_STRIDE_H			GENMASK(23, 16)
#define MC_FORMAT			0x14
#define  MC_FORMAT_IN			GENMASK(11, 8)
#define  MC_FORMAT_WEIGHTS		GENMASK(15, 12)
#define   MC_FORMAT_S8			1
#define   MC_FORMAT_I16			2
#define   MC_FORMAT_BF16		3
#define   MC_FORMAT_FP16		4
#define   MC_FORMAT_FP8_E5M2		5
#define   MC_FORMAT_FP8_E4M3		6
#define   MC_FORMAT_S4			7
#define MC_BUF_IN			0x44
#define  MC_BUF_IN_LEN			GENMASK(15, 0)
#define  MC_BUF_IN_KEEP			BIT(16)
#define  MC_BUF_IN_ARRANGE		GENMASK(21, 17)
#define   MC_ARRANGE_8BIT_STRIDE_2	1
#define MC_BUF_IN_UNITS			0x5c
#define MC_BUF_WEIGHTS_A		0x60
#define MC_BUF_WEIGHTS_B		0x64
/* The convolution buffer: its units and the entries that MC counts in */
#define MC_BUF_UNIT_BYTES		16384
#define MC_BUF_ENTRY_BYTES		16

/* DW, depthwise convolution, pooling and operations on two inputs */
#define DW_MODE				0x00
#define  DW_MODE_OPERATION		GENMASK(6, 4)
#define   DW_OP_DEPTHWISE		0
#define   DW_OP_POOL			1
#define   DW_OP_GLOBAL_POOL		2
#define   DW_OP_EWISE1			3
#define   DW_OP_EWISE2			4
#define  DW_MODE_SOURCE			GENMASK(17, 16)
#define   DW_SOURCE_PE			0
#define  DW_MODE_W_ONLY			BIT(27)
#define DW_PE_SIZE			0x08
#define DW_OUT_SIZE			0x10
#define DW_CHANNELS			0x14
#define DW_PAD				0x34
#define  DW_PAD_LEFT			GENMASK(7, 0)
#define  DW_PAD_TOP			GENMASK(15, 8)
#define DW_KERNEL			0x38
#define  DW_KERNEL_W			GENMASK(5, 0)
#define  DW_KERNEL_H			GENMASK(13, 8)
#define  DW_STRIDE_W			GENMASK(21, 16)
#define  DW_STRIDE_H			GENMASK(29, 24)

/* Width, height and channels lie at the same bits in several units */
#define IMAGE_WIDTH			GENMASK(15, 0)
#define IMAGE_HEIGHT			GENMASK(25, 16)
#define CHANNELS			GENMASK(15, 0)

/* DM_F, fetches features */
#define DM_F_MODE			0x00
#define  DM_F_MODE_OP			GENMASK(3, 0)
#define   DM_F_OP_FEATURES		1
#define   DM_F_OP_IMAGE			3
#define  DM_F_MODE_FORMAT		GENMASK(7, 4)
#define   DM_F_FEATURES_8BIT		0
#define   DM_F_FEATURES_16BIT		1
#define   DM_F_FEATURES_32BIT		2
#define   DM_F_FEATURES_I4_TO_I8	6
#define   DM_F_IMAGE_RGB32		0
#define   DM_F_IMAGE_RGB24		3
#define   DM_F_IMAGE_GRAY8		5
#define  DM_F_MODE_COMPRESSION		GENMASK(11, 8)
#define DM_F_LINE_STRIDE		0x18
#define DM_F_SURFACE_STRIDE		0x1c
#define DM_F_SRC_ADDR			0x08
#define DM_F_CMP_ADDR			0x0c
#define DM_F_SRC_ADDR_MSB		0x10
#define DM_F_CMP_ADDR_MSB		0x14
/* DM_W, fetches weights */
#define DM_W_MODE			0x00
#define  DM_W_MODE_OP			GENMASK(3, 0)
#define   DM_W_OP_CONV			1
#define   DM_W_OP_DEPTHWISE		2
#define  DM_W_MODE_COMPRESSION		GENMASK(7, 4)
#define  DM_W_MODE_FORMAT		GENMASK(17, 16)
#define   DM_W_FORMAT_8BIT		0
#define   DM_W_FORMAT_16BIT		1
#define   DM_W_FORMAT_I4		2
#define   DM_W_FORMAT_I4_TO_I8		3
#define  DM_W_MODE_HD_MODE		GENMASK(19, 18)
#define   DM_W_HD_DENSE			1
#define  DM_W_MODE_BLK_SIZE		GENMASK(22, 21)
#define   DM_W_BLK_K32			0
#define  DM_W_MODE_FORMAT2		BIT(28)
#define DM_W_KERNEL			0x04
#define  DM_W_KERNEL_TAPS		GENMASK(15, 0)
#define DM_W_CHANNEL_STRIDE		0x20
#define DM_W_BLOCK_STRIDE		0x24
#define DM_W_CMP_CHANNEL_STRIDE		0x28
#define DM_W_CMP_BLOCK_STRIDE		0x2c
/* Kernels that lie next to each other in memory */
#define DM_W_CONV_BLOCK			32
#define DM_W_DEPTHWISE_BLOCK		16
#define DM_W_SRC_ADDR			0x08
#define DM_W_CMP_ADDR			0x0c
#define DM_W_P0_ADDR			0x10
#define DM_W_SRC_ADDR_MSB		0x14
#define DM_W_CMP_ADDR_MSB		0x18
#define DM_W_P0_ADDR_MSB		0x1c
/* PE and PX, fetch bias and scale. Bits 3:0 of the low word are not address. */
#define PE_SIZE				0x04
#define PE_CHANNELS			0x08
#define PE_BIAS_ADDR			0x10
#define  PE_DATA_TYPE			GENMASK(2, 0)
#define PE_BIAS_ADDR_MSB		0x14
#define PE_SCALE_ADDR			0x18
#define PE_SCALE_ADDR_MSB		0x1c
#define  PE_ADDR_LOW			GENMASK(31, 4)
#define  PE_FETCH_OFF			BIT(31)	/* in both ADDR_MSB */

/* SF, special function unit (transcendental / LUT) */
#define SF_TABLE_ADDR			0x04
#define SF_TABLE_ADDR_MSB		0x08
#define SF_WORDS			5

/* RS, standalone reshape / format transform / gather / scatter DMA */
#define RS_MODE				0x00
#define  RS_MODE_OP			GENMASK(3, 0)
#define   RS_OP_COPY			1
#define   RS_OP_BROADCAST		2
#define   RS_OP_FORMAT			3
#define   RS_OP_RESIZE_NN		4
#define   RS_OP_CONTRACT		5
#define   RS_OP_UPSAMPLE		7
#define   RS_OP_GATHER_ND		11
#define   RS_OP_SCATTER_ND		13
#define  RS_MODE_FORMAT			GENMASK(7, 4)
#define  RS_MODE_UNIT_LEN		GENMASK(11, 8)
#define  RS_MODE_DST			GENMASK(15, 12)
#define RS_SRC_ADDR			0x08
#define RS_DST_ADDR			0x0c
#define RS_SRC_ADDR_MSB			0x10
#define RS_DST_ADDR_MSB			0x14
#define RS_D_LINE_STRIDE		0x24
#define RS_D_SURFACE_STRIDE		0x28
#define RS_D_CUBE_STRIDE		0x2c
#define RS_D_LINE_LEN			0x40
#define RS_D_SURFACE_LEN		0x44
#define RS_D_CUBE_LEN			0x48
#define RS_D_BATCH_LEN			0x4c
#define RS_CMP_ADDR			0x70
#define RS_CMP_ADDR_MSB			0x74
#define RS_WORDS			34

#define ADDR_MSB			GENMASK(4, 0)

/* PW, writes the result */
#define PW_MODE				0x00
#define  PW_MODE_OP_MODE		GENMASK(2, 0)
#define  PW_MODE_IN_FORMAT		GENMASK(5, 3)
#define   PW_IN_8BIT			1
#define   PW_IN_16BIT			3
#define   PW_IN_32BIT			4
#define  PW_MODE_OUT_FORMAT		GENMASK(7, 6)
#define   PW_OUT_NCHW16C		0
#define   PW_OUT_CVECTOR		1
#define  PW_MODE_DEST			GENMASK(10, 8)
#define   PW_DEST_MEMORY		0
#define   PW_DEST_CONV_BUFFER		1
#define PW_GROUPS			0x04
#define  PW_GROUPS_GC			GENMASK(8, 0)
#define  PW_GROUPS_GW			GENMASK(17, 9)
#define  PW_GROUPS_BATCH		GENMASK(25, 18)
#define PW_HEIGHT			0x08
#define  PW_HEIGHT_VAL			GENMASK(9, 0)
#define  PW_HEIGHT_WH_RATIO		GENMASK(21, 16)
#define  PW_HEIGHT_C_RATIO		GENMASK(31, 22)
#define PW_SIZE				0x0c
#define  PW_SIZE_WIDTH			GENMASK(15, 0)
#define  PW_SIZE_CHANNELS		GENMASK(31, 16)
#define PW_OUT_CHANNELS			0x10
#define  PW_OUT_CHANNELS_VAL		GENMASK(15, 0)
#define PW_DST_ADDR			0x14
#define PW_DST_ADDR_MSB			0x18
#define PW_GC_STRIDE			0x1c
#define PW_GW_STRIDE			0x20
#define PW_CUBE_STRIDE			0x24
#define PW_SURFACE_STRIDE		0x28
#define PW_LINE_STRIDE			0x2c
#define PW_COMPRESS			0x30
#define  PW_COMPRESS_CENTER		GENMASK(20, 5)
/* Where the output goes in the convolution buffer, if it goes there */
#define PW_BUFFER_FIRST			0x50
#define PW_BUFFER_LAST			0x60
#define PW_WORDS			30
/* Channels that lie next to each other in memory, one byte each */
#define PW_CELL				16

struct adla_addr {
	u8 low;
	u8 msb;
	u32 mask;
};

struct adla_unit {
	u32 bit;
	u32 words;
	const struct adla_addr *addrs;
	u32 num_addrs;
};

static const struct adla_addr adla_dm_f_addrs[] = {
	{ DM_F_SRC_ADDR, DM_F_SRC_ADDR_MSB, ~0 },
	{ DM_F_CMP_ADDR, DM_F_CMP_ADDR_MSB, ~0 },
};

static const struct adla_addr adla_dm_w_addrs[] = {
	{ DM_W_SRC_ADDR, DM_W_SRC_ADDR_MSB, ~0 },
	{ DM_W_CMP_ADDR, DM_W_CMP_ADDR_MSB, ~0 },
	{ DM_W_P0_ADDR, DM_W_P0_ADDR_MSB, ~0 },
};

static const struct adla_addr adla_pe_addrs[] = {
	{ PE_BIAS_ADDR, PE_BIAS_ADDR_MSB, PE_ADDR_LOW },
	{ PE_SCALE_ADDR, PE_SCALE_ADDR_MSB, PE_ADDR_LOW },
};

static const struct adla_addr adla_sf_addrs[] = {
	{ SF_TABLE_ADDR, SF_TABLE_ADDR_MSB, ~0 },
};

static const struct adla_addr adla_rs_addrs[] = {
	{ RS_SRC_ADDR, RS_SRC_ADDR_MSB, ~0 },
	{ RS_CMP_ADDR, RS_CMP_ADDR_MSB, ~0 },
};

#define ADLA_UNIT(name, count, list) \
	{ DRM_ADLA_UNIT_##name, count, list, ARRAY_SIZE(list) }

/* In the order in which the parser expects their registers */
static const struct adla_unit adla_units[] = {
	ADLA_UNIT(SF, SF_WORDS, adla_sf_addrs),
	ADLA_UNIT(RS, RS_WORDS, adla_rs_addrs),
	{ DRM_ADLA_UNIT_MC, 39 },
	ADLA_UNIT(DM_CF, 18, adla_dm_f_addrs),
	ADLA_UNIT(DM_CW, 13, adla_dm_w_addrs),
	ADLA_UNIT(PE, 23, adla_pe_addrs),
	{ DRM_ADLA_UNIT_DW, 20 },
	ADLA_UNIT(DM_DF, 18, adla_dm_f_addrs),
	ADLA_UNIT(DM_DW, 13, adla_dm_w_addrs),
	ADLA_UNIT(PX, 23, adla_pe_addrs),
	{ DRM_ADLA_UNIT_PW_E, PW_WORDS },
	{ DRM_ADLA_UNIT_PW_X, PW_WORDS },
};

static u32 reg(const u32 *regs, u32 offset)
{
	return regs[offset / sizeof(u32)];
}

static u64 reg_addr(const u32 *regs, u32 low, u32 msb, u32 mask)
{
	return (reg(regs, low) & mask) |
	       (u64)FIELD_GET(ADDR_MSB, reg(regs, msb)) << 32;
}

/* The size is not zero, and neither sum can overflow: see the callers. */
static bool adla_layer_in_buffer(struct adla_job *job, u64 addr, u64 size)
{
	u64 start, end;
	u32 i;

	for (i = 0; i < job->bo_count; i++) {
		adla_bo_range(job->bos[i], &start, &end);
		if (addr >= start && addr + size <= end)
			return true;
	}

	return false;
}

/*
 * A unit that does not use an address has zero there. Nothing is mapped at
 * zero, so an engine that uses it all the same only makes the job fail.
 */
static int adla_layer_check_read(struct adla_job *job, u64 addr)
{
	return !addr || adla_layer_in_buffer(job, addr, 1) ? 0 : -EINVAL;
}

static int adla_layer_check_rs(struct adla_job *job, const u32 *regs)
{
	u32 mode = reg(regs, RS_MODE);
	u32 op = FIELD_GET(RS_MODE_OP, mode);
	u32 fmt = FIELD_GET(RS_MODE_FORMAT, mode);
	u32 unit_len = FIELD_GET(RS_MODE_UNIT_LEN, mode);
	u32 dst_mode = FIELD_GET(RS_MODE_DST, mode);
	u64 batch, cube, surf, line, unit_bytes, size;
	u64 dst_addr;

	if (dst_mode != 0)
		return -EINVAL;

	switch (op) {
	case RS_OP_COPY:
	case RS_OP_BROADCAST:
	case RS_OP_FORMAT:
	case RS_OP_RESIZE_NN:
	case RS_OP_CONTRACT:
	case RS_OP_UPSAMPLE:
	case RS_OP_GATHER_ND:
	case RS_OP_SCATTER_ND:
		break;
	default:
		return -EINVAL;
	}

	switch (unit_len) {
	case 0:
	case 5:
	case 6:
	case 7:
		unit_bytes = 1;
		break;
	case 1:
		unit_bytes = 2;
		break;
	case 2:
		unit_bytes = 4;
		break;
	default:
		return -EINVAL;
	}

	dst_addr = reg_addr(regs, RS_DST_ADDR, RS_DST_ADDR_MSB, ~0);
	if (!dst_addr)
		return -EINVAL;

	batch = max_t(u32, reg(regs, RS_D_BATCH_LEN), 1);
	cube = max_t(u32, reg(regs, RS_D_CUBE_LEN), 1);
	surf = max_t(u32, reg(regs, RS_D_SURFACE_LEN), 1);
	line = max_t(u32, reg(regs, RS_D_LINE_LEN), 1);

	if ((op != RS_OP_FORMAT && fmt == 2) ||
	    (op == RS_OP_FORMAT && (fmt == 1 || fmt == 4)))
		size = (batch - 1) * reg(regs, RS_D_CUBE_STRIDE) +
		       (DIV_ROUND_UP(cube, PW_CELL) - 1) *
		       reg(regs, RS_D_SURFACE_STRIDE) +
		       (surf - 1) * reg(regs, RS_D_LINE_STRIDE) +
		       line * PW_CELL * unit_bytes;
	else
		size = (batch - 1) * reg(regs, RS_D_CUBE_STRIDE) +
		       (cube - 1) * reg(regs, RS_D_SURFACE_STRIDE) +
		       (surf - 1) * reg(regs, RS_D_LINE_STRIDE) +
		       line * unit_bytes;

	return adla_layer_in_buffer(job, dst_addr, max_t(u64, size, 1)) ?
		0 : -EINVAL;
}

static int adla_layer_check_write(struct adla_job *job, const u32 *regs)
{
	u32 mode = reg(regs, PW_MODE);
	u32 in_format = FIELD_GET(PW_MODE_IN_FORMAT, mode);
	u32 format = FIELD_GET(PW_MODE_OUT_FORMAT, mode);
	u32 dest = FIELD_GET(PW_MODE_DEST, mode);
	u32 groups = reg(regs, PW_GROUPS);
	u32 batch = FIELD_GET(PW_GROUPS_BATCH, groups);
	u32 height = FIELD_GET(PW_HEIGHT_VAL, reg(regs, PW_HEIGHT));
	u32 width = FIELD_GET(PW_SIZE_WIDTH, reg(regs, PW_SIZE));
	u32 channels = FIELD_GET(PW_SIZE_CHANNELS, reg(regs, PW_SIZE));
	u32 out_channels = reg(regs, PW_OUT_CHANNELS);
	u32 cell_bytes;
	u64 addr, size;
	u32 i;

	if (in_format == PW_IN_8BIT)
		cell_bytes = PW_CELL;
	else if (in_format == PW_IN_16BIT)
		cell_bytes = PW_CELL * 2;
	else if (in_format == PW_IN_32BIT)
		cell_bytes = PW_CELL * 4;
	else
		return -EINVAL;

	/* No option may be set that moves or reshapes the output. */
	if (mode & ~(PW_MODE_OP_MODE | PW_MODE_IN_FORMAT | PW_MODE_OUT_FORMAT |
		     PW_MODE_DEST) ||
	    groups & ~(PW_GROUPS_GC | PW_GROUPS_GW | PW_GROUPS_BATCH) ||
	    FIELD_GET(PW_GROUPS_GC, groups) != 1 ||
	    FIELD_GET(PW_GROUPS_GW, groups) != 1 ||
	    reg(regs, PW_HEIGHT) != (FIELD_PREP(PW_HEIGHT_VAL, height) |
				     FIELD_PREP(PW_HEIGHT_WH_RATIO, 1) |
				     FIELD_PREP(PW_HEIGHT_C_RATIO, 1)) ||
	    out_channels & ~PW_OUT_CHANNELS_VAL ||
	    reg(regs, PW_DST_ADDR_MSB) & ~ADDR_MSB ||
	    reg(regs, PW_GC_STRIDE) || reg(regs, PW_GW_STRIDE) ||
	    reg(regs, PW_COMPRESS) & ~PW_COMPRESS_CENTER)
		return -EINVAL;

	/* The rest is for compression and for changing the shape. */
	for (i = PW_COMPRESS / sizeof(u32) + 1; i < PW_WORDS; i++) {
		if (dest == PW_DEST_CONV_BUFFER &&
		    i >= PW_BUFFER_FIRST / sizeof(u32) &&
		    i <= PW_BUFFER_LAST / sizeof(u32))
			continue;
		if (regs[i])
			return -EINVAL;
	}

	if (!batch || !height || !width || !channels || !out_channels)
		return -EINVAL;

	if (format != PW_OUT_NCHW16C &&
	    !(format == PW_OUT_CVECTOR && width == 1 && height == 1))
		return -EINVAL;

	addr = reg_addr(regs, PW_DST_ADDR, PW_DST_ADDR_MSB, ~0);

	if (dest == PW_DEST_CONV_BUFFER)
		return addr ? -EINVAL : 0;
	if (dest != PW_DEST_MEMORY)
		return -EINVAL;

	/* The factors have at most 16 and 32 bits. */
	channels = max(channels, out_channels);
	size = (u64)(batch - 1) * reg(regs, PW_CUBE_STRIDE) +
	       (u64)(DIV_ROUND_UP(channels, PW_CELL) - 1) *
	       reg(regs, PW_SURFACE_STRIDE) +
	       (u64)(height - 1) * reg(regs, PW_LINE_STRIDE) +
	       (u64)width * cell_bytes;

	return adla_layer_in_buffer(job, addr, size) ? 0 : -EINVAL;
}

/* The registers of each unit of a layer, or NULL */
struct adla_layer_regs {
	const u32 *rs, *mc, *dm_cf, *dm_cw, *pe, *dw, *dm_df, *dm_dw, *px,
		  *pw_e, *pw_x;
};

/* An area to read. @size can be anything, also 0 if the sizes are nonsense. */
static bool adla_layer_can_read(struct adla_job *job, u64 addr, u64 size)
{
	return size && size <= U32_MAX && adla_layer_in_buffer(job, addr, size);
}

/*
 * How many steps of a window fit, if the padding behind the input is always
 * smaller than the window. None if @size, @kernel or @stride is 0.
 */
static u32 adla_layer_steps(u32 size, u32 pad, u32 kernel, u32 stride)
{
	return size && kernel && stride ? (size + pad - 1) / stride + 1 : 0;
}

static bool adla_mc_formats_valid(u32 f_fmt, u32 w_fmt)
{
	if (f_fmt <= MC_FORMAT_S8 &&
	    (w_fmt <= MC_FORMAT_S8 || w_fmt == MC_FORMAT_S4))
		return true;
	if (f_fmt == MC_FORMAT_I16 && w_fmt == MC_FORMAT_I16)
		return true;
	if (f_fmt == MC_FORMAT_BF16 && w_fmt == MC_FORMAT_BF16)
		return true;
	if (f_fmt == MC_FORMAT_FP16 && w_fmt == MC_FORMAT_FP16)
		return true;
	if ((f_fmt == MC_FORMAT_FP8_E5M2 || f_fmt == MC_FORMAT_FP8_E4M3) &&
	    (w_fmt == MC_FORMAT_FP8_E5M2 || w_fmt == MC_FORMAT_FP8_E4M3))
		return true;
	return false;
}

static int adla_layer_check_conv(const struct adla_layer_regs *r)
{
	const u32 *mc = r->mc;
	u32 kernel = reg(mc, MC_KERNEL);
	u32 stride = reg(mc, MC_STRIDE);
	u32 buf = reg(mc, MC_BUF_IN);
	u32 format = reg(mc, MC_FORMAT);
	u32 in = reg(mc, MC_BUF_IN_UNITS);
	u32 a = reg(mc, MC_BUF_WEIGHTS_A);
	u32 b = reg(mc, MC_BUF_WEIGHTS_B);
	u32 width = FIELD_GET(MC_OUT_WIDTH, reg(mc, MC_IN_CHANNELS));
	u32 height = FIELD_GET(MC_OUT_HEIGHT, reg(mc, MC_OUT));
	u32 bytes;

	if (!width || !height || !FIELD_GET(MC_OUT_CHANNELS, reg(mc, MC_OUT)) ||
	    !FIELD_GET(MC_IN_CHANNELS_VAL, reg(mc, MC_IN_CHANNELS)) ||
	    !adla_mc_formats_valid(FIELD_GET(MC_FORMAT_IN, format),
				   FIELD_GET(MC_FORMAT_WEIGHTS, format)) ||
	    width > adla_layer_steps(FIELD_GET(IMAGE_WIDTH, reg(mc, MC_IN_SIZE)),
				     FIELD_GET(MC_PAD_LEFT, kernel),
				     FIELD_GET(MC_KERNEL_W, kernel),
				     FIELD_GET(MC_STRIDE_W, stride)) ||
	    height > adla_layer_steps(FIELD_GET(IMAGE_HEIGHT, reg(mc, MC_IN_SIZE)),
				      FIELD_GET(MC_PAD_TOP, kernel),
				      FIELD_GET(MC_KERNEL_H, kernel),
				      FIELD_GET(MC_STRIDE_H, stride)))
		return -EINVAL;

	/* Weights need units of their own, and those of a and b differ. */
	if (!a || a & in || b & in || a & b)
		return -EINVAL;

	/* An input that an earlier layer left in the buffer has its units. */
	if (buf & MC_BUF_IN_KEEP || !r->dm_cf)
		return 0;

	/* With stride 2, the length is that of one of two halves. */
	bytes = FIELD_GET(MC_BUF_IN_LEN, buf) * MC_BUF_ENTRY_BYTES;
	if (FIELD_GET(MC_BUF_IN_ARRANGE, buf) == MC_ARRANGE_8BIT_STRIDE_2)
		bytes *= 2;

	return bytes && bytes <= hweight32(in) * MC_BUF_UNIT_BYTES ? 0 : -EINVAL;
}

/* Check a DM_F (DM_CF or DM_DF) 8/16/32-bit feature read area */
static int adla_layer_check_dm_features(struct adla_job *job, const u32 *dm,
					u32 width, u32 height, u32 channels,
					bool allow_rgb)
{
	u32 mode = reg(dm, DM_F_MODE);
	u32 op = FIELD_GET(DM_F_MODE_OP, mode);
	u32 fmt = FIELD_GET(DM_F_MODE_FORMAT, mode);
	u64 size = (u64)(height - 1) * reg(dm, DM_F_LINE_STRIDE);

	if (mode & DM_F_MODE_COMPRESSION)
		return -EINVAL;

	if (op == DM_F_OP_FEATURES) {
		u32 cell_bytes;

		if (fmt == DM_F_FEATURES_8BIT)
			cell_bytes = PW_CELL;
		else if (fmt == DM_F_FEATURES_16BIT)
			cell_bytes = PW_CELL * 2;
		else if (fmt == DM_F_FEATURES_32BIT)
			cell_bytes = PW_CELL * 4;
		else if (fmt == DM_F_FEATURES_I4_TO_I8)
			cell_bytes = PW_CELL / 2;
		else
			return -EINVAL;
		size += (u64)(DIV_ROUND_UP(channels, PW_CELL) - 1) *
			reg(dm, DM_F_SURFACE_STRIDE) + (u64)width * cell_bytes;
	} else if (allow_rgb && op == DM_F_OP_IMAGE &&
		   fmt == DM_F_IMAGE_RGB24) {
		size += width * 3;
	} else if (allow_rgb && op == DM_F_OP_IMAGE &&
		   fmt == DM_F_IMAGE_RGB32) {
		size += width * 4;
	} else if (allow_rgb && op == DM_F_OP_IMAGE &&
		   fmt == DM_F_IMAGE_GRAY8) {
		size += width;
	} else {
		return -EINVAL;
	}

	return adla_layer_can_read(job, reg_addr(dm, DM_F_SRC_ADDR,
						 DM_F_SRC_ADDR_MSB, ~0), size) ?
		0 : -EINVAL;
}

/* The input of the convolution */
static int adla_layer_check_features(struct adla_job *job,
				     const struct adla_layer_regs *r)
{
	return adla_layer_check_dm_features(
		job, r->dm_cf,
		FIELD_GET(IMAGE_WIDTH, reg(r->mc, MC_IN_SIZE)),
		FIELD_GET(IMAGE_HEIGHT, reg(r->mc, MC_IN_SIZE)),
		FIELD_GET(MC_IN_CHANNELS_VAL, reg(r->mc, MC_IN_CHANNELS)),
		true);
}

static int adla_layer_check_weights(struct adla_job *job, const u32 *dm,
				    u32 op, u32 block, u32 kernels,
				    u32 channels, u32 kernel_size)
{
	u32 mode = reg(dm, DM_W_MODE);
	u32 cmp = FIELD_GET(DM_W_MODE_COMPRESSION, mode);
	u32 w_fmt = FIELD_GET(DM_W_MODE_FORMAT, mode);
	u32 taps = FIELD_GET(DM_W_KERNEL_TAPS, reg(dm, DM_W_KERNEL));
	u64 size, blk_bytes;

	if (FIELD_GET(DM_W_MODE_OP, mode) != op || taps != kernel_size ||
	    (mode & DM_W_MODE_FORMAT2))
		return -EINVAL;

	if (cmp) {
		u32 k_blocks = DIV_ROUND_UP(kernels, block);
		u32 c_groups = DIV_ROUND_UP(channels, PW_CELL);
		u64 hdr_size;

		if (op != DM_W_OP_CONV || cmp > 4 ||
		    FIELD_GET(DM_W_MODE_HD_MODE, mode) != DM_W_HD_DENSE ||
		    FIELD_GET(DM_W_MODE_BLK_SIZE, mode) != DM_W_BLK_K32)
			return -EINVAL;

		if (taps == 1) {
			u32 hdrs_per_k = DIV_ROUND_UP(c_groups, 4);

			hdr_size = (u64)(k_blocks - 1) *
				   reg(dm, DM_W_CMP_BLOCK_STRIDE) +
				   (u64)hdrs_per_k * 16;
		} else {
			u32 hdrs_per_c = taps <= 5 ? 1 : (taps - 2) / 4 + 1;

			hdr_size = (u64)(k_blocks - 1) *
				   reg(dm, DM_W_CMP_BLOCK_STRIDE) +
				   (u64)(c_groups - 1) *
				   reg(dm, DM_W_CMP_CHANNEL_STRIDE) +
				   (u64)hdrs_per_c * 16;
		}

		if (!adla_layer_can_read(job, reg_addr(dm, DM_W_CMP_ADDR,
						       DM_W_CMP_ADDR_MSB, ~0),
					 hdr_size))
			return -EINVAL;

		return adla_layer_can_read(job, reg_addr(dm, DM_W_SRC_ADDR,
							 DM_W_SRC_ADDR_MSB, ~0),
					   1) ? 0 : -EINVAL;
	}

	size = (u64)(DIV_ROUND_UP(kernels, block) - 1) *
	       reg(dm, DM_W_BLOCK_STRIDE);
	blk_bytes = (u64)taps * block * (op == DM_W_OP_CONV ? PW_CELL : 1);
	if (w_fmt == DM_W_FORMAT_16BIT)
		blk_bytes *= 2;
	else if (w_fmt == DM_W_FORMAT_I4 || w_fmt == DM_W_FORMAT_I4_TO_I8)
		blk_bytes /= 2;
	if (op == DM_W_OP_CONV)
		size += (u64)(DIV_ROUND_UP(channels, PW_CELL) - 1) *
			reg(dm, DM_W_CHANNEL_STRIDE) + blk_bytes;
	else
		size += blk_bytes;

	return adla_layer_can_read(job, reg_addr(dm, DM_W_SRC_ADDR,
						 DM_W_SRC_ADDR_MSB, ~0), size) ?
		0 : -EINVAL;
}

/* Bias and scale of PE or PX. Both can be off. */
static int adla_layer_check_scale(struct adla_job *job, const u32 *pe)
{
	/* Bytes per channel of each data type, 0 if we do not use it */
	static const u8 bias_bytes[8] = { [1] = 2, [2] = 4, [5] = 2 };
	static const u8 scale_bytes[8] = { [0] = 2, [2] = 4, [4] = 2, [6] = 4, [7] = 8 };
	u32 channels = FIELD_GET(CHANNELS, reg(pe, PE_CHANNELS));
	u32 bytes;

	bytes = bias_bytes[FIELD_GET(PE_DATA_TYPE, reg(pe, PE_BIAS_ADDR))];
	if (!(reg(pe, PE_BIAS_ADDR_MSB) & PE_FETCH_OFF) &&
	    !adla_layer_can_read(job, reg_addr(pe, PE_BIAS_ADDR,
					       PE_BIAS_ADDR_MSB, PE_ADDR_LOW),
				 (u64)channels * bytes))
		return -EINVAL;

	bytes = scale_bytes[FIELD_GET(PE_DATA_TYPE, reg(pe, PE_SCALE_ADDR))];
	if (!(reg(pe, PE_SCALE_ADDR_MSB) & PE_FETCH_OFF) &&
	    !adla_layer_can_read(job, reg_addr(pe, PE_SCALE_ADDR,
					       PE_SCALE_ADDR_MSB, PE_ADDR_LOW),
				 (u64)channels * bytes))
		return -EINVAL;

	return 0;
}

/*
 * The step after the convolution, which gets @size pixels of @channels, and the
 * units behind it.
 */
static int adla_layer_check_second(struct adla_job *job,
				   const struct adla_layer_regs *r,
				   u32 size, u32 channels)
{
	u32 op = FIELD_GET(DW_MODE_OPERATION, reg(r->dw, DW_MODE));
	u32 kernel = reg(r->dw, DW_KERNEL);
	u32 pad = reg(r->dw, DW_PAD);
	u32 out = reg(r->dw, DW_OUT_SIZE);
	int ret;

	if (op == DW_OP_DEPTHWISE || op == DW_OP_POOL) {
		if (FIELD_GET(IMAGE_WIDTH, out) >
		    adla_layer_steps(FIELD_GET(IMAGE_WIDTH, size),
				     FIELD_GET(DW_PAD_LEFT, pad),
				     FIELD_GET(DW_KERNEL_W, kernel),
				     FIELD_GET(DW_STRIDE_W, kernel)) ||
		    FIELD_GET(IMAGE_HEIGHT, out) >
		    adla_layer_steps(FIELD_GET(IMAGE_HEIGHT, size),
				     FIELD_GET(DW_PAD_TOP, pad),
				     FIELD_GET(DW_KERNEL_H, kernel),
				     FIELD_GET(DW_STRIDE_H, kernel)))
			return -EINVAL;
	} else if (op == DW_OP_GLOBAL_POOL) {
		/* The unit names its input again; the result is 1x1 or 1xH (w_only). */
		if (out != size)
			return -EINVAL;
		if (reg(r->dw, DW_MODE) & DW_MODE_W_ONLY)
			out = FIELD_PREP(IMAGE_WIDTH, 1) |
			      (size & IMAGE_HEIGHT);
		else
			out = FIELD_PREP(IMAGE_WIDTH, 1) |
			      FIELD_PREP(IMAGE_HEIGHT, 1);
	} else if (op == DW_OP_EWISE1 || op == DW_OP_EWISE2) {
		if (out != size)
			return -EINVAL;
	} else {
		return -EINVAL;
	}

	/* Only ewise2 fetches a second feature operand through DM_DF. */
	if (r->dm_df ? op != DW_OP_EWISE2 : op == DW_OP_EWISE2)
		return -EINVAL;
	if (r->dm_df) {
		ret = adla_layer_check_dm_features(
			job, r->dm_df,
			FIELD_GET(IMAGE_WIDTH, size),
			FIELD_GET(IMAGE_HEIGHT, size),
			channels, false);
		if (ret)
			return ret;
	}

	/* Only the depthwise convolution has weights. */
	if (r->dm_dw ? op != DW_OP_DEPTHWISE : op == DW_OP_DEPTHWISE)
		return -EINVAL;
	if (r->dm_dw) {
		ret = adla_layer_check_weights(job, r->dm_dw, DM_W_OP_DEPTHWISE,
					       DM_W_DEPTHWISE_BLOCK, channels,
					       1,
					       FIELD_GET(DW_KERNEL_W, kernel) *
					       FIELD_GET(DW_KERNEL_H, kernel));
		if (ret)
			return ret;
	}

	if (reg(r->px, PE_SIZE) != out ||
	    FIELD_GET(CHANNELS, reg(r->px, PE_CHANNELS)) != channels ||
	    FIELD_GET(PW_SIZE_WIDTH, reg(r->pw_x, PW_SIZE)) !=
	    FIELD_GET(IMAGE_WIDTH, out) ||
	    FIELD_GET(PW_HEIGHT_VAL, reg(r->pw_x, PW_HEIGHT)) !=
	    FIELD_GET(IMAGE_HEIGHT, out) ||
	    FIELD_GET(PW_SIZE_CHANNELS, reg(r->pw_x, PW_SIZE)) != channels)
		return -EINVAL;

	ret = adla_layer_check_scale(job, r->pe);

	return ret ?: adla_layer_check_scale(job, r->px);
}

/* Every unit must get as much data as the one before it gives. */
static int adla_layer_check_sizes(struct adla_job *job,
				  const struct adla_layer_regs *r)
{
	u32 size, channels;
	int ret;

	/* Standalone RS job has no MC/DW/PW pipeline. */
	if (r->rs && !r->mc && !r->pw_e && !r->pw_x)
		return 0;

	if (!r->mc || !r->dm_cw || !r->pe)
		return -EINVAL;

	ret = adla_layer_check_conv(r);
	if (ret)
		return ret;

	size = FIELD_PREP(IMAGE_WIDTH,
			  FIELD_GET(MC_OUT_WIDTH, reg(r->mc, MC_IN_CHANNELS))) |
	       FIELD_PREP(IMAGE_HEIGHT,
			  FIELD_GET(MC_OUT_HEIGHT, reg(r->mc, MC_OUT)));
	channels = FIELD_GET(MC_OUT_CHANNELS, reg(r->mc, MC_OUT));
	if (r->dm_cf) {
		ret = adla_layer_check_features(job, r);
		if (ret)
			return ret;
	}
	ret = adla_layer_check_weights(job, r->dm_cw, DM_W_OP_CONV,
				       DM_W_CONV_BLOCK, channels,
				       FIELD_GET(MC_IN_CHANNELS_VAL,
						 reg(r->mc, MC_IN_CHANNELS)),
				       FIELD_GET(MC_KERNEL_W,
						 reg(r->mc, MC_KERNEL)) *
				       FIELD_GET(MC_KERNEL_H,
						 reg(r->mc, MC_KERNEL)));
	if (ret)
		return ret;

	if (reg(r->pe, PE_SIZE) != size ||
	    FIELD_GET(CHANNELS, reg(r->pe, PE_CHANNELS)) != channels)
		return -EINVAL;

	if (r->pw_e) {
		if (FIELD_GET(PW_SIZE_WIDTH, reg(r->pw_e, PW_SIZE)) !=
		    FIELD_GET(IMAGE_WIDTH, size) ||
		    FIELD_GET(PW_HEIGHT_VAL, reg(r->pw_e, PW_HEIGHT)) !=
		    FIELD_GET(IMAGE_HEIGHT, size) ||
		    FIELD_GET(PW_SIZE_CHANNELS, reg(r->pw_e, PW_SIZE)) !=
		    channels)
			return -EINVAL;
	}

	/* Early write-out via PW_E only (no DW/PX/PW_X). */
	if (!r->pw_x) {
		if (r->dw || r->px || r->dm_df || r->dm_dw)
			return -EINVAL;
		return adla_layer_check_scale(job, r->pe);
	}

	if (!r->dw || !r->px ||
	    reg(r->dw, DW_PE_SIZE) != size ||
	    FIELD_GET(CHANNELS, reg(r->dw, DW_CHANNELS)) != channels ||
	    FIELD_GET(DW_MODE_SOURCE, reg(r->dw, DW_MODE)) != DW_SOURCE_PE)
		return -EINVAL;

	return adla_layer_check_second(job, r, size, channels);
}

static void adla_layer_set_regs(struct adla_layer_regs *r, u32 unit,
				const u32 *regs)
{
	switch (unit) {
	case DRM_ADLA_UNIT_RS:
		r->rs = regs;
		break;
	case DRM_ADLA_UNIT_MC:
		r->mc = regs;
		break;
	case DRM_ADLA_UNIT_DM_CF:
		r->dm_cf = regs;
		break;
	case DRM_ADLA_UNIT_DM_CW:
		r->dm_cw = regs;
		break;
	case DRM_ADLA_UNIT_PE:
		r->pe = regs;
		break;
	case DRM_ADLA_UNIT_DW:
		r->dw = regs;
		break;
	case DRM_ADLA_UNIT_DM_DF:
		r->dm_df = regs;
		break;
	case DRM_ADLA_UNIT_DM_DW:
		r->dm_dw = regs;
		break;
	case DRM_ADLA_UNIT_PX:
		r->px = regs;
		break;
	case DRM_ADLA_UNIT_PW_E:
		r->pw_e = regs;
		break;
	case DRM_ADLA_UNIT_PW_X:
		r->pw_x = regs;
		break;
	}
}

/* job->cmds has the registers, copied from the user. */
int adla_layer_check(struct adla_job *job)
{
	struct adla_layer_regs layer = { };
	const struct adla_unit *unit;
	const struct adla_addr *a;
	const u32 *regs = job->cmds;
	u32 left = job->units;
	u32 words = 0;
	int i, j, ret;

	for (i = 0; i < ARRAY_SIZE(adla_units); i++) {
		if (left & adla_units[i].bit)
			words += adla_units[i].words;
		left &= ~adla_units[i].bit;
	}

	/* A layer without a write/RS unit would never be finished. */
	if (left || words != job->cmd_count ||
	    !(job->units & (DRM_ADLA_UNIT_PW_X | DRM_ADLA_UNIT_PW_E |
			    DRM_ADLA_UNIT_RS)))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(adla_units); i++) {
		unit = &adla_units[i];
		if (!(job->units & unit->bit))
			continue;

		for (j = 0; j < unit->num_addrs; j++) {
			a = &unit->addrs[j];
			ret = adla_layer_check_read(job,
						    reg_addr(regs, a->low,
							     a->msb, a->mask));
			if (ret)
				return ret;
		}

		if (unit->bit == DRM_ADLA_UNIT_PW_X ||
		    unit->bit == DRM_ADLA_UNIT_PW_E) {
			ret = adla_layer_check_write(job, regs);
			if (ret)
				return ret;
		} else if (unit->bit == DRM_ADLA_UNIT_RS) {
			ret = adla_layer_check_rs(job, regs);
			if (ret)
				return ret;
		}

		adla_layer_set_regs(&layer, unit->bit, regs);
		regs += unit->words;
	}

	return adla_layer_check_sizes(job, &layer);
}
