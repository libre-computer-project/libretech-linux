// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Amlogic A9 encoder unit tests (debug only)
 *
 * Test 1: the input unit (PRP) of the Tahoe encoder reads the source picture.
 * It also has a scaler, which can write a smaller copy to memory while the rest
 * of the encoder is off. This module lets it scale 128x128 to 64x64 and compares
 * each byte, which shows that the unit reads, works and writes as programmed.
 *
 * The register fields are known, but not how to start the unit. So the module
 * tries a few ways, resets the encoder after each, and uses the first that
 * gives a picture.
 *
 * Test 2: the intra search (IMD) gets the picture from the input unit. Its only
 * way to memory is a line buffer, where it keeps the bottom lines of a row of
 * blocks for the row below. These are bytes of the source, so the right content
 * is known. a9-tahoe-ref.py computes it; see a9-tahoetest-ref.h.
 *
 * Test 2 may set the start bit of the whole encoder. A unit whose address
 * register is still 0 might then write to address 0. So all write addresses of
 * all units first get a place in the buffer of this test, and the clocks of the
 * units behind the intra search are off.
 *
 * The tests run once, when the module is loaded. The encoder driver must not
 * hold the device. That is the case while its firmware cannot encode.
 *
 * Copyright (C) 2026 Libre Computer Project
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "a9-tahoetest-ref.h"

#define VRISC_CORECFG		0x0014
#define VRISC_IRQ_MASK		0x00a4
#define  VRISC_IRQ_ALL		GENMASK(18, 0)
#define VRISC_IRQ_STAT		0x00a8
#define TOPCLK_CTRL		0x0104
/* RFMU, EC, ME, LPF and RDO: all units behind the intra search. */
#define  TOPCLK_LATER_OFF	GENMASK(12, 6)
#define  TOPCLK_IMD_OFF		GENMASK(4, 3)
#define  TOPCLK_OTHERS_OFF	(TOPCLK_LATER_OFF | TOPCLK_IMD_OFF)
#define TCTRL_TOP		0x0400
#define  TCTRL_START		BIT(1)
#define  TCTRL_SLICE_TYPE	GENMASK(4, 3)
#define  TCTRL_SLICE_I		2
#define  TCTRL_WIDTH_D8M1	GENMASK(14, 5)
#define  TCTRL_HEIGHT_D8M1	GENMASK(24, 15)
#define TOP_SW_RST		0x3c00
#define  TOP_SW_RST_ALL		GENMASK(13, 0)

#define PRP_TOP_CTRL		0x0800
#define  PRP_TOP_START		BIT(4)
#define  PRP_TOP_SLICE_TYPE	GENMASK(6, 5)
#define  PRP_TOP_SLICE_I	2
#define  PRP_TOP_WIDTH_D8M1	GENMASK(16, 7)
#define  PRP_TOP_HEIGHT_D8M1	GENMASK(26, 17)
#define  PRP_TOP_MFDI_STS_SEL	GENMASK(31, 28)
#define PRP_MFDI_CTRL		0x0804
#define  PRP_MFDI_FORMAT	GENMASK(15, 8)
#define  PRP_MFDI_NV12		1
#define  PRP_MFDI_ENDIAN	GENMASK(19, 16)
#define PRP_MFDI_ADDRH		0x0808
#define PRP_MFDI_ADDRL(n)	(0x080c + 4 * (n))
#define PRP_MFDI_STRIDE(n)	(0x0818 + 4 * (n))
#define PRP_MFDI_CROP_START	0x0824
#define PRP_MFDI_CROP_SIZE	0x0828
#define PRP_MFDI_PICTURE	0x082c
#define PRP_MFDI_STATUS		0x0890
#define PRP_FRM_WH		0x0898
#define PRP_MISC		0x089c
#define  PRP_MISC_CLK_ON	GENMASK(4, 0)
#define PRP_ENH_COMMON		0x08a0
#define  PRP_ENH_DS_ENABLE	BIT(1)
#define  PRP_ENH_DS_ONLY	BIT(4)
#define  PRP_ENH_START_SEP	BIT(5)
#define  PRP_ENH_STS_SEL	GENMASK(30, 28)
#define  PRP_ENH_START		BIT(31)
#define PRP_ENH_STATUS		0x08a4
#define PRP_DS_COMMON		0x0988
#define  PRP_DS_PRE_HRATIO	GENMASK(3, 2)
#define  PRP_DS_PRE_VRATIO	GENMASK(5, 4)
#define  PRP_DS_RATIO_2		1
#define  PRP_DS_Y_ADDRH		GENMASK(7, 6)
#define  PRP_DS_C_ADDRH		GENMASK(9, 8)
#define  PRP_DS_TBUF_ADDRH	GENMASK(11, 10)
#define  PRP_DS_TBUF_STRIDE	GENMASK(23, 12)
#define PRP_DS_FRM_WH		0x098c
#define PRP_DS_POST_HSTEP	0x09b8
#define PRP_DS_POST_VSTEP	0x09bc
#define PRP_DS_Y_ADDRL		0x09c0
#define PRP_DS_C_ADDRL		0x09c4
#define PRP_DS_STRIDE		0x09c8
#define PRP_DS_TBUF_ADDRL	0x09cc
#define PRP_DEBUG_CTRL		0x09e4
#define  PRP_DEBUG_STS_SEL	GENMASK(7, 0)
#define  PRP_DEBUG_CRC_EN	GENMASK(9, 8)	/* source reader and scaler */
#define  PRP_DEBUG_CRC_EN_ALL	GENMASK(11, 8)
#define  PRP_DEBUG_CRC_INDEX	GENMASK(23, 16)
#define PRP_DEBUG_STATUS	0x09e8
#define PRP_DEBUG_CRC		0x09ec
#define PRP_DS_EXTRA		0x0a04
#define  PRP_DS_Y_WID		GENMASK(3, 0)
#define  PRP_DS_C_WID		GENMASK(7, 4)
#define  PRP_DS_TBUF_WID	GENMASK(11, 8)
#define  PRP_DS_TBUF_RID	GENMASK(15, 12)

#define IMD_CTRL		0x0c00
#define  IMD_WIDTH_D8M1		GENMASK(9, 0)
#define  IMD_HEIGHT_D8M1	GENMASK(19, 10)
#define  IMD_LINE_ADDRH		GENMASK(22, 21)
#define  IMD_AXI_ID		GENMASK(26, 23)
#define IMD_LINE_ADDRL		0x0c04
#define IMD_CRC_CTRL		0x0c18
#define  IMD_CRC_EN		BIT(0)
#define  IMD_CRC_INDEX		GENMASK(3, 1)
#define IMD_CRC_VAL		0x0c1c

/* Write addresses of the later units: the register, and that of bits 33:32. */
#define DQME_WDMA_ADDRL		0x100c
#define DQME_CACHE_CFG		0x101c
#define RDO_COL_ADDRL		0x1404
#define RDO_UPMV_ADDRL		0x140c
#define RDO_UPMODE_ADDRL	0x1410
#define RDO_DMA_COMMON0		0x1414
#define LPF_DBK_ADDRL		0x180c
#define LPF_DBK_MISC		0x1810
#define LPF_SAO_ADDRL		0x1830
#define LPF_SAO_MISC		0x1834
#define FBC_COMMON1		0x185c
#define FBC_ADDRL(n)		(0x1860 + 4 * (n))
#define FBC_RING_ADDRL(n)	(0x1878 + 4 * (n))
#define EC_DMA_ADDRL(n)		(0x1c08 + 4 * (n))
#define EC_DMA6			0x1c20

#define SIZE_WH(w, h)		((w) | ((h) << 16))

#define SRC			128		/* width and height */
#define DST			64
#define FILL			0xee		/* in no picture below */

/*
 * One buffer. The unit of a stride is not documented. Each part has room for
 * strides that count 64 bytes, so that a wrong guess stays inside the buffer.
 */
#define OFF_SRC			SZ_256K
#define SRC_SIZE		(SRC * SRC * 3 / 2)
#define OFF_Y			SZ_512K
#define OFF_C			SZ_1M
#define OFF_TBUF		(SZ_1M + SZ_512K)
#define OFF_END			SZ_2M		/* of the scaler test */
#define SLOT_SIZE		SZ_256K
#define OFF_SLOT(n)		(OFF_END + (n) * SLOT_SIZE)
#define BUF_SIZE		(OFF_SLOT(NUM_SLOTS) + SZ_256K)
#define Y_SIZE			(DST * DST)
#define C_SIZE			(DST * DST / 2)

#define NUM_CRC			4
#define TIMEOUT_MS		20

/* One part of the buffer for each thing that the encoder may write. */
enum slot {
	SLOT_IMD, SLOT_DQME, SLOT_RDO_COL, SLOT_RDO_UPMV, SLOT_RDO_UPMODE,
	SLOT_DBK, SLOT_SAO, SLOT_FBC_HEAD_Y, SLOT_FBC_HEAD_CB, SLOT_FBC_HEAD_CR,
	SLOT_FBC_BODY_Y, SLOT_FBC_BODY_CB, SLOT_FBC_BODY_CR, SLOT_EC_STREAM,
	SLOT_EC_NEIGHBOUR, NUM_SLOTS
};

static const char * const slot_names[] = {
	"intra lines", "motion search", "RDO col", "RDO upper mv",
	"RDO upper mode", "deblocking", "SAO", "FBC head Y", "FBC head Cb",
	"FBC head Cr", "FBC body Y", "FBC body Cb", "FBC body Cr", "stream",
	"EC neighbour",
};

struct sink {
	u16 lo, hi;
	u8 shift, slot;
	bool end;		/* the end of the slot, not its start */
};

static const struct sink sinks[] = {
	{ DQME_WDMA_ADDRL, DQME_CACHE_CFG, 3, SLOT_DQME },
	{ RDO_COL_ADDRL, RDO_DMA_COMMON0, 0, SLOT_RDO_COL },
	{ RDO_UPMV_ADDRL, RDO_DMA_COMMON0, 4, SLOT_RDO_UPMV },
	{ RDO_UPMODE_ADDRL, RDO_DMA_COMMON0, 6, SLOT_RDO_UPMODE },
	{ LPF_DBK_ADDRL, LPF_DBK_MISC, 0, SLOT_DBK },
	{ LPF_SAO_ADDRL, LPF_SAO_MISC, 0, SLOT_SAO },
	{ FBC_ADDRL(0), FBC_COMMON1, 0, SLOT_FBC_HEAD_Y },
	{ FBC_ADDRL(1), FBC_COMMON1, 2, SLOT_FBC_HEAD_CB },
	{ FBC_ADDRL(2), FBC_COMMON1, 4, SLOT_FBC_HEAD_CR },
	{ FBC_ADDRL(3), FBC_COMMON1, 6, SLOT_FBC_BODY_Y },
	{ FBC_ADDRL(4), FBC_COMMON1, 8, SLOT_FBC_BODY_CB },
	{ FBC_ADDRL(5), FBC_COMMON1, 10, SLOT_FBC_BODY_CR },
	{ FBC_RING_ADDRL(0), FBC_COMMON1, 12, SLOT_FBC_BODY_Y },
	{ FBC_RING_ADDRL(1), FBC_COMMON1, 14, SLOT_FBC_BODY_Y, true },
	{ FBC_RING_ADDRL(2), FBC_COMMON1, 16, SLOT_FBC_BODY_CB },
	{ FBC_RING_ADDRL(3), FBC_COMMON1, 18, SLOT_FBC_BODY_CB, true },
	{ FBC_RING_ADDRL(4), FBC_COMMON1, 20, SLOT_FBC_BODY_CR },
	{ FBC_RING_ADDRL(5), FBC_COMMON1, 22, SLOT_FBC_BODY_CR, true },
	{ EC_DMA_ADDRL(0), EC_DMA6, 0, SLOT_EC_STREAM },
	{ EC_DMA_ADDRL(1), EC_DMA6, 2, SLOT_EC_STREAM, true },	/* maximum */
	{ EC_DMA_ADDRL(2), EC_DMA6, 4, SLOT_EC_STREAM },	/* minimum */
	{ EC_DMA_ADDRL(3), EC_DMA6, 6, SLOT_EC_STREAM, true },	/* overflow */
	{ EC_DMA_ADDRL(4), EC_DMA6, 8, SLOT_EC_NEIGHBOUR },
	{ EC_DMA_ADDRL(5), EC_DMA6, 10, SLOT_EC_NEIGHBOUR, true },
};

struct tahoetest {
	struct device *dev;
	void __iomem *regs;
	u8 *buf;		/* for the encoder */
	dma_addr_t dma;
	u8 *copy;		/* buf after a run, in cached memory */
	u8 *src;		/* what the source was */
	bool all_debug;		/* all checksum switches and unit clocks on */
};

/* CHANGED is NOISE with one other byte in each line that the reference has. */
enum picture { FLAT, PATTERN, NOISE, CHANGED };

struct way {
	u32 enh;		/* added to the scaler's control register */
	bool prp_first;
	bool others_on;
};

static const struct way ways[] = {
	{ PRP_ENH_START_SEP | PRP_ENH_START, false, false },
	{ PRP_ENH_START, false, false },
	{ 0, false, false },
	{ PRP_ENH_START_SEP | PRP_ENH_START, true, false },
	{ PRP_ENH_START_SEP | PRP_ENH_START, false, true },
	{ PRP_ENH_START, false, true },
	{ 0, false, true },
	{ PRP_ENH_START_SEP | PRP_ENH_START, true, true },
};

struct extent {
	u32 bytes, first, last;
};

struct result {
	bool complete;		/* each expected byte was written */
	bool stray;		/* something else was written, too */
	struct extent y, c, tbuf;
	int y_order, c_order;	/* see tahoetest_order(); -1: wrong picture */
	u32 crc[NUM_CRC];
};

static void wr(struct tahoetest *t, u32 reg, u32 val)
{
	writel(val, t->regs + reg);
}

static u32 rd(struct tahoetest *t, u32 reg)
{
	return readl(t->regs + reg);
}

/* The scaled picture. Neighbours differ, so that a swap or a shift shows. */
static u8 want_y(enum picture pic, u32 x, u32 y)
{
	return pic == FLAT ? 0x50 : 16 + ((3 * x + 7 * y) & 127);
}

static u8 want_u(enum picture pic, u32 x, u32 y)
{
	return pic == FLAT ? 0x60 : 32 + ((3 * x + 5 * y) & 63);
}

static u8 want_v(enum picture pic, u32 x, u32 y)
{
	return pic == FLAT ? 0xa0 : 96 + ((5 * x + 3 * y) & 63);
}

/* The output format is called NV21, so V comes first. */
static u8 want_c(enum picture pic, u32 x, u32 y)
{
	return x & 1 ? want_u(pic, x / 2, y) : want_v(pic, x / 2, y);
}

/* Four equal samples for each scaled one: any average gives the same value. */
static void tahoetest_draw(struct tahoetest *t, enum picture pic)
{
	u8 *y_plane = t->src, *c_plane = t->src + SRC * SRC;
	u32 x, y;

	for (y = 0; y < SRC; y++)
		for (x = 0; x < SRC; x++)
			y_plane[y * SRC + x] = want_y(pic, x / 2, y / 2);

	for (y = 0; y < SRC / 2; y++) {
		for (x = 0; x < SRC / 2; x++) {
			c_plane[y * SRC + 2 * x] = want_u(pic, x / 2, y / 2);
			c_plane[y * SRC + 2 * x + 1] = want_v(pic, x / 2, y / 2);
		}
	}
}

/*
 * Compare a plane. If its bytes are in another order within groups of 2 to 64,
 * return the number to combine with a column (exclusive or) to find its byte.
 * 0 is the order that we expect, -1 is no order at all.
 */
static int tahoetest_order(const u8 *got, enum picture pic, u32 rows,
			   u8 (*want)(enum picture pic, u32 x, u32 y))
{
	u32 order, x, y;

	for (order = 0; order < DST; order++) {
		for (y = 0; y < rows; y++)
			for (x = 0; x < DST; x++)
				if (got[y * DST + (x ^ order)] != want(pic, x, y))
					goto next;
		return order;
next:
		;
	}

	return -1;
}

static struct extent tahoetest_extent(const u8 *p, u32 size)
{
	struct extent e = { };
	u32 i;

	for (i = 0; i < size; i++) {
		if (p[i] == FILL)
			continue;
		if (!e.bytes)
			e.first = i;
		e.last = i;
		e.bytes++;
	}

	return e;
}

/* As the vendor driver does it. It also stops all DMA of the encoder. */
static void tahoetest_reset(struct tahoetest *t)
{
	wr(t, VRISC_CORECFG, 0);
	wr(t, TOP_SW_RST, TOP_SW_RST_ALL);
	wr(t, TOP_SW_RST, 0);
	/* Read back, so that the writes arrive before the memory is used. */
	rd(t, TOP_SW_RST);
	usleep_range(100, 200);
	wr(t, VRISC_IRQ_MASK, VRISC_IRQ_ALL);
}

/* Write a setting, and return 1 if the register does not keep it. */
static int tahoetest_set(struct tahoetest *t, u32 reg, u32 val)
{
	u32 got;

	wr(t, reg, val);
	got = rd(t, reg);
	if (got == val)
		return 0;

	dev_warn(t->dev, "register %#x: wrote %#x, reads %#x\n", reg, val, got);
	return 1;
}

static u32 tahoetest_crc_enable(struct tahoetest *t)
{
	return t->all_debug ? PRP_DEBUG_CRC_EN_ALL : PRP_DEBUG_CRC_EN;
}

static u32 tahoetest_top(void)
{
	return FIELD_PREP(PRP_TOP_SLICE_TYPE, PRP_TOP_SLICE_I) |
	       FIELD_PREP(PRP_TOP_WIDTH_D8M1, SRC / 8 - 1) |
	       FIELD_PREP(PRP_TOP_HEIGHT_D8M1, SRC / 8 - 1);
}

static int tahoetest_setup_input(struct tahoetest *t, u32 endian)
{
	dma_addr_t src_y = t->dma + OFF_SRC, src_c = src_y + SRC * SRC;
	u32 hi_y = upper_32_bits(src_y), hi_c = upper_32_bits(src_c);
	int bad = 0;

	bad += tahoetest_set(t, PRP_TOP_CTRL, tahoetest_top());
	bad += tahoetest_set(t, PRP_FRM_WH, SIZE_WH(SRC, SRC));
	bad += tahoetest_set(t, PRP_MFDI_CTRL,
			     FIELD_PREP(PRP_MFDI_FORMAT, PRP_MFDI_NV12) |
			     FIELD_PREP(PRP_MFDI_ENDIAN, endian));
	bad += tahoetest_set(t, PRP_MFDI_ADDRH, hi_y | hi_c << 2 | hi_c << 4);
	bad += tahoetest_set(t, PRP_MFDI_ADDRL(0), lower_32_bits(src_y));
	bad += tahoetest_set(t, PRP_MFDI_ADDRL(1), lower_32_bits(src_c));
	bad += tahoetest_set(t, PRP_MFDI_ADDRL(2), lower_32_bits(src_c));
	bad += tahoetest_set(t, PRP_MFDI_STRIDE(0), SRC);
	bad += tahoetest_set(t, PRP_MFDI_STRIDE(1), SRC);
	bad += tahoetest_set(t, PRP_MFDI_STRIDE(2), SRC);
	bad += tahoetest_set(t, PRP_MFDI_CROP_START, 0);
	bad += tahoetest_set(t, PRP_MFDI_CROP_SIZE, SIZE_WH(SRC, SRC));
	bad += tahoetest_set(t, PRP_MFDI_PICTURE, SIZE_WH(SRC, SRC));

	return bad;
}

static int tahoetest_setup(struct tahoetest *t, u32 endian, bool others_on)
{
	dma_addr_t dst_y = t->dma + OFF_Y, dst_c = t->dma + OFF_C;
	dma_addr_t tbuf = t->dma + OFF_TBUF;
	int bad;

	wr(t, TOPCLK_CTRL, others_on ? 0 : TOPCLK_OTHERS_OFF);

	bad = tahoetest_setup_input(t, endian);
	bad += tahoetest_set(t, PRP_DS_COMMON,
			     FIELD_PREP(PRP_DS_PRE_HRATIO, PRP_DS_RATIO_2) |
			     FIELD_PREP(PRP_DS_PRE_VRATIO, PRP_DS_RATIO_2) |
			     FIELD_PREP(PRP_DS_Y_ADDRH, upper_32_bits(dst_y)) |
			     FIELD_PREP(PRP_DS_C_ADDRH, upper_32_bits(dst_c)) |
			     FIELD_PREP(PRP_DS_TBUF_ADDRH, upper_32_bits(tbuf)) |
			     FIELD_PREP(PRP_DS_TBUF_STRIDE, SRC));
	bad += tahoetest_set(t, PRP_DS_FRM_WH, SIZE_WH(DST, DST));
	bad += tahoetest_set(t, PRP_DS_POST_HSTEP, 1);
	bad += tahoetest_set(t, PRP_DS_POST_VSTEP, 1);
	bad += tahoetest_set(t, PRP_DS_Y_ADDRL, lower_32_bits(dst_y));
	bad += tahoetest_set(t, PRP_DS_C_ADDRL, lower_32_bits(dst_c));
	bad += tahoetest_set(t, PRP_DS_STRIDE, SIZE_WH(DST, DST));
	bad += tahoetest_set(t, PRP_DS_TBUF_ADDRL, lower_32_bits(tbuf));
	/* The source reader has ID 0; the scaler's own reads need another. */
	bad += tahoetest_set(t, PRP_DS_EXTRA,
			     FIELD_PREP(PRP_DS_Y_WID, 0) |
			     FIELD_PREP(PRP_DS_C_WID, 1) |
			     FIELD_PREP(PRP_DS_TBUF_WID, 2) |
			     FIELD_PREP(PRP_DS_TBUF_RID, 8));
	bad += tahoetest_set(t, PRP_DEBUG_CTRL, tahoetest_crc_enable(t));
	if (t->all_debug)
		bad += tahoetest_set(t, PRP_MISC, PRP_MISC_CLK_ON);
	bad += tahoetest_set(t, PRP_ENH_COMMON,
			     PRP_ENH_DS_ENABLE | PRP_ENH_DS_ONLY);

	return bad;
}

static void tahoetest_start(struct tahoetest *t, const struct way *way)
{
	u32 enh = PRP_ENH_DS_ENABLE | PRP_ENH_DS_ONLY | way->enh;

	if (!way->prp_first)
		wr(t, PRP_ENH_COMMON, enh);
	wr(t, PRP_TOP_CTRL, tahoetest_top() | PRP_TOP_START);
	if (way->prp_first)
		wr(t, PRP_ENH_COMMON, enh);
}

static bool tahoetest_is_complete(struct tahoetest *t)
{
	memcpy(t->copy + OFF_Y, t->buf + OFF_Y, Y_SIZE);
	memcpy(t->copy + OFF_C, t->buf + OFF_C, C_SIZE);

	return !memchr(t->copy + OFF_Y, FILL, Y_SIZE) &&
	       !memchr(t->copy + OFF_C, FILL, C_SIZE);
}

static void tahoetest_check(struct tahoetest *t, enum picture pic,
			    struct result *r)
{
	memcpy(t->copy, t->buf, BUF_SIZE);

	r->y = tahoetest_extent(t->copy + OFF_Y, OFF_C - OFF_Y);
	r->c = tahoetest_extent(t->copy + OFF_C, OFF_TBUF - OFF_C);
	r->tbuf = tahoetest_extent(t->copy + OFF_TBUF, OFF_END - OFF_TBUF);

	r->y_order = tahoetest_order(t->copy + OFF_Y, pic, DST, want_y);
	r->c_order = tahoetest_order(t->copy + OFF_C, pic, DST / 2, want_c);

	r->stray = memcmp(t->copy + OFF_SRC, t->src, SRC_SIZE) ||
		   memchr_inv(t->copy, FILL, OFF_SRC) ||
		   memchr_inv(t->copy + OFF_SRC + SRC_SIZE, FILL,
			      OFF_Y - OFF_SRC - SRC_SIZE) ||
		   memchr_inv(t->copy + OFF_END, FILL, BUF_SIZE - OFF_END) ||
		   r->y.bytes > Y_SIZE || r->c.bytes > C_SIZE;
}

static void tahoetest_run(struct tahoetest *t, enum picture pic, u32 endian,
			  const struct way *way, struct result *r)
{
	unsigned int i;

	*r = (struct result){ };

	/* The reset comes first: nothing may write to the buffer any more. */
	tahoetest_reset(t);
	tahoetest_draw(t, pic);
	memset(t->buf, FILL, BUF_SIZE);
	memcpy(t->buf + OFF_SRC, t->src, SRC_SIZE);

	tahoetest_setup(t, endian, way->others_on);
	tahoetest_start(t, way);

	for (i = 0; i < TIMEOUT_MS && !r->complete; i++) {
		usleep_range(1000, 1200);
		r->complete = tahoetest_is_complete(t);
	}
	/* Time for bytes that should not come. */
	usleep_range(1000, 1200);

	for (i = 0; i < NUM_CRC; i++) {
		wr(t, PRP_DEBUG_CTRL, tahoetest_crc_enable(t) |
		   FIELD_PREP(PRP_DEBUG_CRC_INDEX, i));
		r->crc[i] = rd(t, PRP_DEBUG_CRC);
	}

	tahoetest_check(t, pic, r);
}

static void tahoetest_print(struct tahoetest *t, const char *name,
			    const struct result *r)
{
	dev_info(t->dev,
		 "%s: luma %u bytes at %#x to %#x, chroma %u at %#x to %#x, work buffer %u, order %d/%d%s\n",
		 name, r->y.bytes, r->y.first, r->y.last,
		 r->c.bytes, r->c.first, r->c.last, r->tbuf.bytes,
		 r->y_order, r->c_order, r->stray ? ", STRAY WRITES" : "");
	dev_info(t->dev, "%s: checksums %08x %08x %08x %08x\n", name,
		 r->crc[0], r->crc[1], r->crc[2], r->crc[3]);
}

/* What the unit says after a way that gave no picture. */
static void tahoetest_print_state(struct tahoetest *t)
{
	u32 enh[8], mfdi[8], prp[3], i;

	for (i = 0; i < ARRAY_SIZE(enh); i++) {
		wr(t, PRP_ENH_COMMON, PRP_ENH_DS_ENABLE | PRP_ENH_DS_ONLY |
		   FIELD_PREP(PRP_ENH_STS_SEL, i));
		enh[i] = rd(t, PRP_ENH_STATUS);
	}
	for (i = 0; i < ARRAY_SIZE(mfdi); i++) {
		wr(t, PRP_TOP_CTRL, tahoetest_top() |
		   FIELD_PREP(PRP_TOP_MFDI_STS_SEL, i));
		mfdi[i] = rd(t, PRP_MFDI_STATUS);
	}
	for (i = 0; i < ARRAY_SIZE(prp); i++) {
		wr(t, PRP_DEBUG_CTRL, FIELD_PREP(PRP_DEBUG_STS_SEL, i));
		prp[i] = rd(t, PRP_DEBUG_STATUS);
	}

	dev_info(t->dev, "  scaler %08x %08x %08x %08x %08x %08x %08x %08x\n",
		 enh[0], enh[1], enh[2], enh[3], enh[4], enh[5], enh[6], enh[7]);
	dev_info(t->dev, "  reader %08x %08x %08x %08x %08x %08x %08x %08x\n",
		 mfdi[0], mfdi[1], mfdi[2], mfdi[3], mfdi[4], mfdi[5], mfdi[6],
		 mfdi[7]);
	dev_info(t->dev, "  control %08x %08x %08x, interrupts %#x\n",
		 prp[0], prp[1], prp[2], rd(t, VRISC_IRQ_STAT));
}

static bool tahoetest_order_is_good(const struct result *r)
{
	/* U or V first is a matter of the format, not a fault. */
	return r->y_order == 0 && (r->c_order == 0 || r->c_order == 1);
}

/*
 * Find the byte order codes that give the right picture; -1 for none. There
 * are two answers: a code that swaps the bytes of each pair turns U and V, and
 * leaves the luma average as it is. So it looks like a scaler that writes them
 * in the other order. codes[0] is right if V comes first, codes[1] if U does.
 */
static void tahoetest_find_endian(struct tahoetest *t, const struct way *way,
				  int codes[2])
{
	struct result r;
	u32 endian;

	codes[0] = -1;
	codes[1] = -1;

	for (endian = 0; endian < 16; endian++) {
		tahoetest_run(t, PATTERN, endian, way, &r);
		dev_info(t->dev, "byte order code %u: order %d/%d%s\n", endian,
			 r.y_order, r.c_order, r.stray ? ", STRAY WRITES" : "");
		if (!r.stray && tahoetest_order_is_good(&r) &&
		    codes[r.c_order] < 0)
			codes[r.c_order] = endian;
	}
}

/*
 * The checksums of the input unit were all 0 on the board, with two of the four
 * switches on and four of the 256 numbers read. Look at all of them. If they
 * stay 0 while the status words are not, this chip has no such checksums.
 */
static void tahoetest_look_for_crc(struct tahoetest *t, const struct way *way)
{
	u32 i, val, count, first, first_val;
	struct result r;
	int all;

	for (all = 0; all < 2; all++) {
		t->all_debug = all;
		tahoetest_run(t, PATTERN, 0, way, &r);

		count = 0;
		first = 0;
		first_val = 0;
		for (i = 0; i < 256; i++) {
			wr(t, PRP_DEBUG_CTRL, tahoetest_crc_enable(t) |
			   FIELD_PREP(PRP_DEBUG_CRC_INDEX, i));
			val = rd(t, PRP_DEBUG_CRC);
			if (val && !count++) {
				first = i;
				first_val = val;
			}
		}
		dev_info(t->dev,
			 "input unit checksums, %s: %u of 256 are not 0, first %u: %08x\n",
			 all ? "all switches and clocks on" : "as before",
			 count, first, first_val);
	}
	t->all_debug = false;

	dev_info(t->dev, "input unit status after a good job:\n");
	tahoetest_print_state(t);
}

/* Test 2: the intra search */

struct imd_way {
	bool encoder_start, encoder_first, later_on;
};

static const struct imd_way imd_ways[] = {
	{ },				/* only the input unit's start bit */
	{ .encoder_start = true },
	{ .encoder_start = true, .encoder_first = true },
	{ .later_on = true },
};

struct imd_result {
	struct extent lines;	/* what was written to the line buffer */
	u32 row;		/* line of the reference that fits best */
	u32 right;		/* bytes of the first line that fit it */
	u32 wrong_column;	/* first one that does not */
	bool whole;		/* only lines of the reference, all bytes right */
	bool stray;
	u32 slots;		/* written slots, apart from the line buffer */
	u32 crc[8];
	u32 irq;
};

/* The same generator as in a9-tahoe-ref.py. */
static void tahoetest_draw_noise(struct tahoetest *t, enum picture pic)
{
	u32 state = REF_SEED, sum = 0, i;

	for (i = 0; i < SRC_SIZE; i++) {
		state ^= state << 13;
		state ^= state >> 17;
		state ^= state << 5;
		t->src[i] = state >> 24;
		if (t->src[i] == FILL)
			t->src[i] = 0x11;
		sum = sum * 31 + t->src[i];
	}
	if (sum != REF_SOURCE_SUM)
		dev_err(t->dev, "the picture is not that of the reference\n");

	if (pic == CHANGED)
		for (i = 0; i < REF_LINES; i++)
			t->src[ref_rows[i] * SRC + REF_CHANGED_COLUMN] =
				REF_CHANGED_VALUE;
}

/* Give each write address of the later units a place in our buffer. */
static int tahoetest_set_sinks(struct tahoetest *t)
{
	const struct sink *s;
	dma_addr_t addr;
	int bad = 0;
	u32 i;

	for (i = 0; i < ARRAY_SIZE(sinks); i++) {
		s = &sinks[i];
		addr = t->dma + OFF_SLOT(s->slot);
		if (s->end)
			addr += SLOT_SIZE - SZ_4K;
		bad += tahoetest_set(t, s->lo, lower_32_bits(addr));
		bad += tahoetest_set(t, s->hi, rd(t, s->hi) |
				     upper_32_bits(addr) << s->shift);
	}

	return bad;
}

static int tahoetest_setup_imd(struct tahoetest *t, bool later_on)
{
	dma_addr_t lines = t->dma + OFF_SLOT(SLOT_IMD);
	int bad;

	/* With a clock off, a register access might hang: addresses first. */
	wr(t, TOPCLK_CTRL, 0);
	bad = tahoetest_set_sinks(t);
	bad += tahoetest_set(t, TCTRL_TOP,
			     FIELD_PREP(TCTRL_SLICE_TYPE, TCTRL_SLICE_I) |
			     FIELD_PREP(TCTRL_WIDTH_D8M1, SRC / 8 - 1) |
			     FIELD_PREP(TCTRL_HEIGHT_D8M1, SRC / 8 - 1));
	bad += tahoetest_set(t, IMD_CTRL,
			     FIELD_PREP(IMD_WIDTH_D8M1, SRC / 8 - 1) |
			     FIELD_PREP(IMD_HEIGHT_D8M1, SRC / 8 - 1) |
			     FIELD_PREP(IMD_LINE_ADDRH, upper_32_bits(lines)) |
			     FIELD_PREP(IMD_AXI_ID, 0));
	bad += tahoetest_set(t, IMD_LINE_ADDRL, lower_32_bits(lines));
	bad += tahoetest_set(t, IMD_CRC_CTRL, IMD_CRC_EN);
	bad += tahoetest_setup_input(t, 0);
	bad += tahoetest_set(t, TOPCLK_CTRL, later_on ? 0 : TOPCLK_LATER_OFF);

	return bad;
}

static void tahoetest_compare_lines(const u8 *got, struct imd_result *r)
{
	u32 line, row, x, right, i;

	for (row = 0; row < REF_LINES; row++) {
		for (x = 0, right = 0; x < SRC; x++)
			right += got[x] == ref_lines[row][x];
		if (right > r->right) {
			r->right = right;
			r->row = row;
		}
	}
	for (x = 0; x < SRC && got[x] == ref_lines[r->row][x]; x++)
		;
	r->wrong_column = x;

	r->whole = r->lines.bytes && r->lines.bytes % SRC == 0 &&
		   r->lines.last + 1 == r->lines.bytes;
	for (line = 0; r->whole && line < r->lines.bytes / SRC; line++) {
		for (i = 0; i < REF_LINES; i++)
			if (!memcmp(got + line * SRC, ref_lines[i], SRC))
				break;
		r->whole = i < REF_LINES;
	}
}

static int tahoetest_run_imd(struct tahoetest *t, enum picture pic,
			     const struct imd_way *way, struct imd_result *r)
{
	const u8 *lines = t->copy + OFF_SLOT(SLOT_IMD);
	u32 top = tahoetest_top(), ctrl, i;
	int bad;

	*r = (struct imd_result){ };

	tahoetest_reset(t);
	tahoetest_draw_noise(t, pic);
	memset(t->buf, FILL, BUF_SIZE);
	memcpy(t->buf + OFF_SRC, t->src, SRC_SIZE);

	bad = tahoetest_setup_imd(t, way->later_on);
	if (bad)
		return bad;

	ctrl = rd(t, TCTRL_TOP) | TCTRL_START;
	if (way->encoder_start && way->encoder_first)
		wr(t, TCTRL_TOP, ctrl);
	wr(t, PRP_TOP_CTRL, top | PRP_TOP_START);
	if (way->encoder_start && !way->encoder_first)
		wr(t, TCTRL_TOP, ctrl);

	/* Nothing tells the end; a picture of this size takes microseconds. */
	usleep_range(10000, 11000);

	r->irq = rd(t, VRISC_IRQ_STAT);
	for (i = 0; i < ARRAY_SIZE(r->crc); i++) {
		wr(t, IMD_CRC_CTRL, IMD_CRC_EN | FIELD_PREP(IMD_CRC_INDEX, i));
		r->crc[i] = rd(t, IMD_CRC_VAL);
	}

	memcpy(t->copy, t->buf, BUF_SIZE);
	r->lines = tahoetest_extent(lines, SLOT_SIZE);
	tahoetest_compare_lines(lines, r);
	for (i = SLOT_IMD + 1; i < NUM_SLOTS; i++)
		if (memchr_inv(t->copy + OFF_SLOT(i), FILL, SLOT_SIZE))
			r->slots |= BIT(i);
	r->stray = memcmp(t->copy + OFF_SRC, t->src, SRC_SIZE) ||
		   memchr_inv(t->copy, FILL, OFF_SRC) ||
		   memchr_inv(t->copy + OFF_SRC + SRC_SIZE, FILL,
			      OFF_END - OFF_SRC - SRC_SIZE) ||
		   memchr_inv(t->copy + OFF_SLOT(NUM_SLOTS), FILL, SZ_256K);

	return 0;
}

/* Say for 16 bytes of the line buffer where in the source they come from. */
static void tahoetest_locate(struct tahoetest *t, u32 off)
{
	const u8 *got = t->copy + OFF_SLOT(SLOT_IMD) + off;
	u32 order, pos, i;

	for (order = 0; order < 16; order++) {
		for (pos = 0; pos + 16 <= SRC_SIZE; pos++) {
			for (i = 0; i < 16; i++)
				if (got[i ^ order] != t->src[pos + i])
					break;
			if (i < 16)
				continue;
			dev_info(t->dev,
				 "  +%#x: %s row %u, column %u, byte order %u\n",
				 off, pos < SRC * SRC ? "luma" : "chroma",
				 pos < SRC * SRC ? pos / SRC : pos / SRC - SRC,
				 pos % SRC, order);
			return;
		}
	}
	dev_info(t->dev, "  +%#x: not in the source: %16ph\n", off, got);
}

static void tahoetest_print_imd(struct tahoetest *t, const char *name,
				const struct imd_result *r)
{
	u32 i;

	dev_info(t->dev,
		 "%s: %u bytes at %#x to %#x, %u of %u right against source row %u, interrupts %#x%s\n",
		 name, r->lines.bytes, r->lines.first, r->lines.last, r->right,
		 SRC, ref_rows[r->row], r->irq,
		 r->stray ? ", STRAY WRITES" : "");
	dev_info(t->dev, "%s: checksums %08x %08x %08x %08x %08x %08x %08x %08x\n",
		 name, r->crc[0], r->crc[1], r->crc[2], r->crc[3], r->crc[4],
		 r->crc[5], r->crc[6], r->crc[7]);
	for (i = 0; i < NUM_SLOTS; i++)
		if (r->slots & BIT(i))
			dev_info(t->dev, "%s: also written: %s\n", name,
				 slot_names[i]);
	if (r->lines.bytes && !r->whole)
		for (i = 0; i < 16; i++)
			if (memchr_inv(t->copy + OFF_SLOT(SLOT_IMD) + 16 * i,
				       FILL, 16))
				tahoetest_locate(t, 16 * i);
}

static void tahoetest_imd(struct tahoetest *t)
{
	struct imd_result r, changed;
	u32 i, best = 0;
	char name[24];

	for (i = 0; i < ARRAY_SIZE(imd_ways); i++) {
		if (tahoetest_run_imd(t, NOISE, &imd_ways[i], &r)) {
			dev_err(t->dev,
				"intra search FAILED: a register does not keep its value\n");
			return;
		}
		snprintf(name, sizeof(name), "intra search way %u", i + 1);
		tahoetest_print_imd(t, name, &r);
		if (r.whole)
			break;
		if (r.lines.bytes)
			best = max(best, r.right);
	}
	if (i == ARRAY_SIZE(imd_ways)) {
		if (best)
			dev_err(t->dev,
				"intra search FAILED: it works, but at best %u of %u bytes are right\n",
				best, SRC);
		else
			dev_err(t->dev, "intra search FAILED: it wrote nothing\n");
		return;
	}
	/* With their clocks on, later units may write to their own places. */
	if (r.stray || (r.slots && !imd_ways[i].later_on)) {
		dev_err(t->dev, "intra search FAILED: other memory was written\n");
		return;
	}

	/* The case that must fail, and at this one byte only. */
	if (tahoetest_run_imd(t, CHANGED, &imd_ways[i], &changed))
		return;
	tahoetest_print_imd(t, "changed picture", &changed);
	if (changed.whole || changed.right != SRC - 1 ||
	    changed.wrong_column != REF_CHANGED_COLUMN) {
		dev_err(t->dev,
			"intra search FAILED: one changed byte was not found\n");
		return;
	}

	dev_info(t->dev,
		 "intra search PASSED: %u line(s) of %u bytes equal the reference, way %u; a changed byte is found at column %u\n",
		 r.lines.bytes / SRC, SRC, i + 1, changed.wrong_column);
}

static void tahoetest_all(struct tahoetest *t)
{
	const struct way *way = NULL;
	struct result flat, again, pattern;
	int bad, codes[2];
	char name[16];
	u32 i;

	tahoetest_reset(t);
	bad = tahoetest_setup(t, 0, false);
	if (bad) {
		dev_err(t->dev, "FAILED: %d registers do not keep a value\n", bad);
		return;
	}
	dev_info(t->dev, "the registers of the input unit keep their values\n");

	for (i = 0; i < ARRAY_SIZE(ways); i++) {
		tahoetest_run(t, FLAT, 0, &ways[i], &flat);
		snprintf(name, sizeof(name), "start way %u", i + 1);
		tahoetest_print(t, name, &flat);
		if (flat.complete) {
			way = &ways[i];
			break;
		}
		tahoetest_print_state(t);
	}
	if (!way) {
		dev_err(t->dev, "FAILED: no start way gave a whole picture\n");
		return;
	}

	tahoetest_run(t, FLAT, 0, way, &again);
	tahoetest_print(t, "flat again", &again);

	tahoetest_run(t, PATTERN, 0, way, &pattern);
	tahoetest_print(t, "pattern", &pattern);
	dev_info(t->dev, "luma   %16ph\n", t->copy + OFF_Y);
	dev_info(t->dev, "chroma %16ph\n", t->copy + OFF_C);

	dev_info(t->dev, "checksums %s for the same picture, %s for another\n",
		 memcmp(flat.crc, again.crc, sizeof(flat.crc)) ?
		 "DIFFER" : "are equal",
		 memcmp(flat.crc, pattern.crc, sizeof(flat.crc)) ?
		 "differ" : "are EQUAL");

	tahoetest_find_endian(t, way, codes);

	/* For a flat picture, order 0 or 1 says that each byte is right. */
	if (flat.stray || again.stray || !tahoetest_order_is_good(&flat) ||
	    !tahoetest_order_is_good(&again)) {
		dev_err(t->dev, "FAILED: the flat picture is wrong\n");
		return;
	}
	if (codes[0] < 0 && codes[1] < 0) {
		dev_err(t->dev, "FAILED: flat is right, the pattern is wrong\n");
		return;
	}
	dev_info(t->dev,
		 "PASSED: %dx%d scaled to %dx%d, every byte right, start way %d, byte order code %d if V is first, %d if U is\n",
		 SRC, SRC, DST, DST, (int)(way - ways) + 1, codes[0], codes[1]);

	tahoetest_look_for_crc(t, way);
	tahoetest_imd(t);
}

static int tahoetest_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tahoetest *t;
	struct clk *clk;
	int ret;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;

	t->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(t->regs))
		return PTR_ERR(t->regs);

	clk = devm_clk_get(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;

	t->buf = dmam_alloc_coherent(dev, BUF_SIZE, &t->dma, GFP_KERNEL);
	t->src = devm_kmalloc(dev, SRC_SIZE, GFP_KERNEL);
	if (!t->buf || !t->src)
		return -ENOMEM;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	t->copy = kvmalloc(BUF_SIZE, GFP_KERNEL);
	if (!t->copy)
		return -ENOMEM;

	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "failed to switch power on: %d\n", ret);
		goto free_copy;
	}
	ret = clk_prepare_enable(clk);
	if (ret)
		goto power_off;

	/* The vendor driver waits this long after switching power on. */
	usleep_range(5000, 6000);

	tahoetest_all(t);

	/* No DMA may be left when the buffer is freed. */
	tahoetest_reset(t);
	clk_disable_unprepare(clk);
power_off:
	pm_runtime_put_sync(dev);
free_copy:
	kvfree(t->copy);

	return ret;
}

/*
 * There is no MODULE_DEVICE_TABLE on purpose: only a person may load this
 * module, and not the device tree.
 */
static const struct of_device_id tahoetest_of_match[] = {
	{ .compatible = "amlogic,a9-tahoe" },
	{ }
};

static struct platform_driver tahoetest_driver = {
	.probe = tahoetest_probe,
	.driver = {
		.name = "a9-tahoetest",
		.of_match_table = tahoetest_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(tahoetest_driver);

MODULE_DESCRIPTION("Amlogic A9 encoder unit tests (debug only)");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
