// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic A9 capture engine VDIN0: writes the HDMI receiver's video to memory
 *
 * The engine is a child of the display controller, which owns the register
 * window, the shared reset register and the secure call. This driver has no
 * video node. The HDMI receiver driver has one and calls the functions here.
 *
 * The datasheet names the registers, but calls the fields of many of them
 * reserved. Those are marked "vendor only" below: their meaning, and the order
 * of the set-up, come from Amlogic's driver, which is
 * Copyright (c) 2017 Amlogic, Inc.
 *
 * Copyright (C) 2026 Da Xue <da@libre.computer>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/soc/amlogic/meson-a9-vpu.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>
#include <linux/wait.h>

#include <media/v4l2-device.h>
#include <media/videobuf2-dma-contig.h>

#include "a9-vdin.h"

#define VDIN_COM_CTRL0			0x4808
/* Vendor only, up to VDIN_COM_ENABLE */
#define  VDIN_COM_HOLD_LINES		GENMASK(26, 20)
#define  VDIN_COM_VSYNC_DELAY_EN	BIT(19)
#define  VDIN_COM_VSYNC_DELAY_LINES	GENMASK(18, 12)
#define  VDIN_COM_MAP_COMP2		GENMASK(11, 10)
#define  VDIN_COM_MAP_COMP1		GENMASK(9, 8)
#define  VDIN_COM_MAP_COMP0		GENMASK(7, 6)
#define  VDIN_COM_ENABLE		BIT(4)
#define  VDIN_COM_INPUT			GENMASK(3, 0)
#define  VDIN_COM_INPUT_HDMI		5
/* Components in the order in which they arrive */
#define  VDIN_COM_MAP_IN_ORDER		(FIELD_PREP_CONST(VDIN_COM_MAP_COMP2, 2) | \
					 FIELD_PREP_CONST(VDIN_COM_MAP_COMP1, 1) | \
					 FIELD_PREP_CONST(VDIN_COM_MAP_COMP0, 0))
#define VDIN_ASFIFO_CTRL1		0x4824
/* Vendor only: use DE, vsync and hsync, and reset the FIFO at vsync */
#define  VDIN_ASFIFO_HDMI		GENMASK(23, 16)
#define  VDIN_ASFIFO_HDMI_VAL		0xe4
#define VDIN_WIDTHM1I_WIDTHM1O		0x4828
#define VDIN_SC_MISC_CTRL		0x482c
/* Vendor only */
#define  VDIN_SC_HSCALE_EN		GENMASK(7, 6)
#define VDIN_ASFIFO_CTRL2		0x483c
#define VDIN_MATRIX_CTRL		0x4840
/* Vendor only. Bit 8, bypass, and bit 0, the first matrix, stay 0. */
#define  VDIN_MATRIX_SELECT_1		BIT(2)
#define  VDIN_MATRIX_ENABLE_1		BIT(1)
#define VDIN_MATRIX_COEF00_01		0x4844
#define VDIN_MATRIX_COEF02_10		0x4848
#define VDIN_MATRIX_COEF11_12		0x484c
#define VDIN_MATRIX_COEF20_21		0x4850
#define VDIN_MATRIX_COEF22		0x4854
#define VDIN_MATRIX_OFFSET0_1		0x4858
#define VDIN_MATRIX_OFFSET2		0x485c
#define VDIN_MATRIX_PRE_OFFSET0_1	0x4860
#define VDIN_MATRIX_PRE_OFFSET2		0x4864
#define VDIN_LFIFO_CTRL			0x4868
/* Vendor only. While paused, the line FIFO discards its input. */
#define  VDIN_LFIFO_PAUSE		BIT(28)
#define  VDIN_LFIFO_CH1_OUT_EN		BIT(18)
#define  VDIN_LFIFO_CH0_OUT_EN		BIT(17)
#define  VDIN_LFIFO_SCALE_MODE		BIT(16)
#define  VDIN_LFIFO_SIZE		GENMASK(12, 0)
#define  VDIN_LFIFO_SIZE_VAL		4096
#define VDIN_COM_GCLK_CTRL		0x486c
#define VDIN_COM_GCLK_CTRL2		0x49c0
/* Vendor only: two bits per clock, 0 = automatic, 1 = off */
#define  VDIN_GCLK_AUTO			0
#define  VDIN_GCLK_OFF			0x55555555
#define VDIN_INTF_WIDTHM1		0x4870
/* Vendor only */
#define  VDIN_INTF_WIDTH		GENMASK(12, 0)
#define VDIN_WRMIF_CTRL0		0x487c
/* Vendor only */
#define  VDIN_WRMIF_EOL_SEL		BIT(12)
#define VDIN_WRMIF_CTRL1		0x4880
#define  VDIN_WRMIF_DEPTH		GENMASK(29, 28)
#define  VDIN_WRMIF_DEPTH_8		0
#define  VDIN_WRMIF_FORMAT		GENMASK(27, 26)
#define  VDIN_WRMIF_FORMAT_420		2
#define  VDIN_WRMIF_SEPARATE		BIT(25)
#define  VDIN_WRMIF_UVSWAP		BIT(24)
#define  VDIN_WRMIF_VMODE		GENMASK(23, 22)
#define  VDIN_WRMIF_HMODE		GENMASK(21, 20)
#define VDIN_WRMIF_LUMA_CTRL0		0x4884
#define VDIN_WRMIF_CHRM_CTRL0		0x4960
#define  VDIN_WRMIF_SWAP_64BIT		BIT(25)
#define  VDIN_WRMIF_LITTLE_ENDIAN	BIT(24)
#define  VDIN_WRMIF_REVERSE		GENMASK(23, 22)
/* Address and stride are in units of 16 bytes. The unit is vendor only. */
#define VDIN_WRMIF_LUMA_BADDR		0x4888
#define VDIN_WRMIF_CHRM_BADDR		0x4b30
#define VDIN_WRMIF_LUMA_CTRL1		0x495c
#define VDIN_WRMIF_CHRM_CTRL1		0x4b3c
#define  VDIN_WRMIF_ADDR_SHIFT		4
#define  VDIN_WRMIF_ADDR_BITS		36
#define VDIN_WRMIF_LUMA_X		0x4b1c
#define VDIN_WRMIF_LUMA_Y		0x4b20
#define VDIN_WRMIF_CHRM_X		0x4b34
#define VDIN_WRMIF_CHRM_Y		0x4b38
#define  VDIN_WRMIF_END			GENMASK(28, 16)
#define VDIN_WRMIF_FRM_EN_CTRL		0x489c
/* Vendor only: each vsync starts a frame, two lines later */
#define  VDIN_WRMIF_FRM_AUTO		0x08
#define VDIN_VSC_PHASE_STEP		0x488c
#define VDIN_VSC_INI_CTRL		0x4890
#define VDIN_SCIN_HEIGHTM1		0x4894
#define VDIN_DUMMY_DATA			0x4898
#define VDIN_VSHRK_CTRL			0x49c4
/* Not in the datasheet */
#define VDIN_HDR2_MATRIXI_EN_CTRL	0x4aec
/* The datasheet calls it VDIN_LINE_INT, and all of it reserved. */
#define VDIN_WR_DONE_CTL		0x4b2c
#define  VDIN_WR_DONE			BIT(30)
#define  VDIN_WR_DONE_CLEAR		BIT(16)
/* Both are shared with VDIN1, and vendor only. */
#define VDIN_TOP_DOUBLE_CTRL		0x1042c
#define  VDIN_TOP_WRMIF0_SOURCE		GENMASK(7, 4)
#define  VDIN_TOP_AFBCE_SOURCE		GENMASK(3, 0)
#define  VDIN_TOP_SOURCE_NONE		0
#define  VDIN_TOP_SOURCE_VDIN0		1
#define VDIN_TOP_MISC			0x10434
#define  VDIN_TOP_RESET_WRMIF0		BIT(29)
#define  VDIN_TOP_RESET_VDIN0		BIT(26)
#define  VDIN_TOP_HIST_SOURCE		BIT(12)

/* The set-up ends in the middle of a frame. Let whole frames pass first. */
#define A9_VDIN_SKIP_VSYNCS		2
/* More than two frames at 24 Hz */
#define A9_VDIN_VSYNC_TIMEOUT_MS	150

struct a9_vdin_matrix {
	u32 pre_offset0_1;
	u32 pre_offset2;
	u32 coef00_01;
	u32 coef02_10;
	u32 coef11_12;
	u32 coef20_21;
	u32 coef22;
};

/* The vendor's values. They are BT.709, with 1024 for 1.0. */
static const struct a9_vdin_matrix a9_vdin_rgb_full = {
	.pre_offset0_1	= 0x00000000,
	.pre_offset2	= 0x000,
	.coef00_01	= 0x00bb0275,
	.coef02_10	= 0x003f1f99,
	.coef11_12	= 0x1ea601c2,
	.coef20_21	= 0x01c21e67,
	.coef22		= 0x1fd7,
};

static const struct a9_vdin_matrix a9_vdin_rgb_limited = {
	.pre_offset0_1	= 0x07c007c0,
	.pre_offset2	= 0x7c0,
	.coef00_01	= 0x00da02dc,
	.coef02_10	= 0x004a1f87,
	.coef11_12	= 0x1e6d020b,
	.coef20_21	= 0x020b1e25,
	.coef22		= 0x1fd0,
};

static const char * const a9_vdin_clks[] = { "vpu", "vapb" };

struct a9_vdin {
	struct device *dev;
	void __iomem *regs;
	struct clk_bulk_data clks[ARRAY_SIZE(a9_vdin_clks)];
	int irq;

	/* Memory that Linux must not touch, from the device tree */
	struct resource *no_map;
	unsigned int num_no_map;

	/* Set between start and stop. The caller serialises the two. */
	bool running;

	/* Protects everything below, which the interrupt handler uses */
	spinlock_t lock;
	struct list_head buffers;
	/* Its address is in the registers */
	struct a9_vdin_buffer *cur;
	/* Its frame has ended, but see a9_vdin_irq() */
	struct a9_vdin_buffer *last;
	bool stopping;
	unsigned int skip;
	unsigned int stop_vsyncs;
	unsigned int sequence;
	unsigned int unfinished;
	wait_queue_head_t vsync_wait;
};

static u32 a9_vdin_read(struct a9_vdin *vdin, u32 reg)
{
	return readl(vdin->regs + reg);
}

static void a9_vdin_write(struct a9_vdin *vdin, u32 reg, u32 val)
{
	writel(val, vdin->regs + reg);
}

static void a9_vdin_update(struct a9_vdin *vdin, u32 reg, u32 mask, u32 val)
{
	a9_vdin_write(vdin, reg, (a9_vdin_read(vdin, reg) & ~mask) | val);
}

static void a9_vdin_pulse(struct a9_vdin *vdin, u32 reg, u32 bit)
{
	a9_vdin_update(vdin, reg, 0, bit);
	a9_vdin_update(vdin, reg, bit, 0);
}

static void a9_vdin_pause(struct a9_vdin *vdin, bool pause)
{
	a9_vdin_update(vdin, VDIN_LFIFO_CTRL, VDIN_LFIFO_PAUSE,
		       pause ? VDIN_LFIFO_PAUSE : 0);
}

static void a9_vdin_set_address(struct a9_vdin *vdin, struct a9_vdin_buffer *buf)
{
	struct vb2_buffer *vb = &buf->vb.vb2_buf;

	a9_vdin_write(vdin, VDIN_WRMIF_LUMA_BADDR,
		      vb2_dma_contig_plane_dma_addr(vb, 0) >> VDIN_WRMIF_ADDR_SHIFT);
	a9_vdin_write(vdin, VDIN_WRMIF_CHRM_BADDR,
		      vb2_dma_contig_plane_dma_addr(vb, 1) >> VDIN_WRMIF_ADDR_SHIFT);
}

/*
 * One interrupt per vsync, before the first line of a frame.
 *
 * It is not known whether a new address counts from this frame or from the next
 * one. So a buffer goes back to its user one vsync after its address was
 * replaced. Then it is complete in both cases.
 */
static irqreturn_t a9_vdin_irq(int irq, void *data)
{
	struct a9_vdin *vdin = data;
	struct a9_vdin_buffer *next;
	unsigned int sequence;
	bool done;

	guard(spinlock)(&vdin->lock);

	if (vdin->stopping) {
		/* Leave the write-done bit for a9_vdin_stop(). */
		a9_vdin_pause(vdin, true);
		vdin->stop_vsyncs++;
		wake_up(&vdin->vsync_wait);
		return IRQ_HANDLED;
	}

	done = a9_vdin_read(vdin, VDIN_WR_DONE_CTL) & VDIN_WR_DONE;
	a9_vdin_pulse(vdin, VDIN_WR_DONE_CTL, VDIN_WR_DONE_CLEAR);

	if (vdin->skip) {
		if (!--vdin->skip)
			a9_vdin_pause(vdin, false);
		return IRQ_HANDLED;
	}

	sequence = vdin->sequence++;

	if (vdin->last) {
		vb2_buffer_done(&vdin->last->vb.vb2_buf, VB2_BUF_STATE_DONE);
		vdin->last = NULL;
	}

	/* The next frame overwrites an unfinished one. */
	if (!done) {
		vdin->unfinished++;
		return IRQ_HANDLED;
	}

	/* Without a free buffer, the next frame overwrites this one. */
	next = list_first_entry_or_null(&vdin->buffers, struct a9_vdin_buffer, list);
	if (!next)
		return IRQ_HANDLED;

	vdin->cur->vb.sequence = sequence;
	vdin->cur->vb.field = V4L2_FIELD_NONE;
	vdin->cur->vb.vb2_buf.timestamp = ktime_get_ns();
	vdin->last = vdin->cur;

	list_del(&next->list);
	vdin->cur = next;
	a9_vdin_set_address(vdin, next);

	return IRQ_HANDLED;
}

static void a9_vdin_set_matrix(struct a9_vdin *vdin, enum a9_vdin_input input)
{
	const struct a9_vdin_matrix *m;

	if (input == A9_VDIN_YCBCR) {
		a9_vdin_write(vdin, VDIN_MATRIX_CTRL, 0);
		return;
	}

	m = input == A9_VDIN_RGB_FULL ? &a9_vdin_rgb_full : &a9_vdin_rgb_limited;

	/* The registers below belong to the selected matrix. */
	a9_vdin_write(vdin, VDIN_MATRIX_CTRL, VDIN_MATRIX_SELECT_1);
	a9_vdin_write(vdin, VDIN_MATRIX_PRE_OFFSET0_1, m->pre_offset0_1);
	a9_vdin_write(vdin, VDIN_MATRIX_PRE_OFFSET2, m->pre_offset2);
	a9_vdin_write(vdin, VDIN_MATRIX_COEF00_01, m->coef00_01);
	a9_vdin_write(vdin, VDIN_MATRIX_COEF02_10, m->coef02_10);
	a9_vdin_write(vdin, VDIN_MATRIX_COEF11_12, m->coef11_12);
	a9_vdin_write(vdin, VDIN_MATRIX_COEF20_21, m->coef20_21);
	a9_vdin_write(vdin, VDIN_MATRIX_COEF22, m->coef22);
	a9_vdin_write(vdin, VDIN_MATRIX_OFFSET0_1, 0x00400200);
	a9_vdin_write(vdin, VDIN_MATRIX_OFFSET2, 0x200);
	a9_vdin_write(vdin, VDIN_MATRIX_CTRL,
		      VDIN_MATRIX_SELECT_1 | VDIN_MATRIX_ENABLE_1);
}

/* The write DMA halves the chroma in both directions, so no scaler is used. */
static void a9_vdin_set_format(struct a9_vdin *vdin)
{
	static const u32 plane_ctrl[] = {
		VDIN_WRMIF_LUMA_CTRL0, VDIN_WRMIF_CHRM_CTRL0,
	};
	static const u32 plane_stride[] = {
		VDIN_WRMIF_LUMA_CTRL1, VDIN_WRMIF_CHRM_CTRL1,
	};
	unsigned int i;

	/*
	 * The vendor sets UVSWAP for NV12 from HDMI on this SoC only, and in
	 * one place the other way round.
	 */
	a9_vdin_write(vdin, VDIN_WRMIF_CTRL1,
		      FIELD_PREP(VDIN_WRMIF_DEPTH, VDIN_WRMIF_DEPTH_8) |
		      FIELD_PREP(VDIN_WRMIF_FORMAT, VDIN_WRMIF_FORMAT_420) |
		      VDIN_WRMIF_SEPARATE | VDIN_WRMIF_UVSWAP |
		      FIELD_PREP(VDIN_WRMIF_VMODE, 0) |
		      FIELD_PREP(VDIN_WRMIF_HMODE, 2));

	for (i = 0; i < ARRAY_SIZE(plane_ctrl); i++) {
		a9_vdin_update(vdin, plane_ctrl[i],
			       VDIN_WRMIF_SWAP_64BIT | VDIN_WRMIF_REVERSE,
			       VDIN_WRMIF_LITTLE_ENDIAN);
		a9_vdin_write(vdin, plane_stride[i],
			      A9_VDIN_WIDTH >> VDIN_WRMIF_ADDR_SHIFT);
	}

	a9_vdin_write(vdin, VDIN_WRMIF_LUMA_X,
		      FIELD_PREP(VDIN_WRMIF_END, A9_VDIN_WIDTH - 1));
	a9_vdin_write(vdin, VDIN_WRMIF_LUMA_Y,
		      FIELD_PREP(VDIN_WRMIF_END, A9_VDIN_HEIGHT - 1));
	a9_vdin_write(vdin, VDIN_WRMIF_CHRM_X,
		      FIELD_PREP(VDIN_WRMIF_END, A9_VDIN_WIDTH / 2 - 1));
	a9_vdin_write(vdin, VDIN_WRMIF_CHRM_Y,
		      FIELD_PREP(VDIN_WRMIF_END, A9_VDIN_HEIGHT / 2 - 1));
}

/* In the vendor's order. Ends with the input on and writing paused. */
static int a9_vdin_configure(struct a9_vdin *vdin, enum a9_vdin_input input)
{
	u32 com = VDIN_COM_MAP_IN_ORDER | VDIN_COM_VSYNC_DELAY_EN |
		  FIELD_PREP(VDIN_COM_VSYNC_DELAY_LINES, 2) |
		  FIELD_PREP(VDIN_COM_HOLD_LINES, 2);
	int ret;

	a9_vdin_write(vdin, VDIN_COM_GCLK_CTRL, VDIN_GCLK_AUTO);
	a9_vdin_write(vdin, VDIN_COM_GCLK_CTRL2, VDIN_GCLK_AUTO);
	a9_vdin_pulse(vdin, VDIN_TOP_MISC, VDIN_TOP_RESET_VDIN0);
	a9_vdin_pulse(vdin, VDIN_TOP_MISC, VDIN_TOP_RESET_WRMIF0);

	a9_vdin_write(vdin, VDIN_COM_CTRL0, com);
	a9_vdin_update(vdin, VDIN_LFIFO_CTRL,
		       VDIN_LFIFO_SIZE | VDIN_LFIFO_CH1_OUT_EN |
		       VDIN_LFIFO_SCALE_MODE,
		       FIELD_PREP(VDIN_LFIFO_SIZE, VDIN_LFIFO_SIZE_VAL) |
		       VDIN_LFIFO_CH0_OUT_EN | VDIN_LFIFO_PAUSE);
	a9_vdin_update(vdin, VDIN_INTF_WIDTHM1, VDIN_INTF_WIDTH,
		       FIELD_PREP(VDIN_INTF_WIDTH, A9_VDIN_WIDTH - 1));
	a9_vdin_write(vdin, VDIN_WIDTHM1I_WIDTHM1O,
		      (A9_VDIN_WIDTH - 1) << 16 | (A9_VDIN_WIDTH - 1));
	a9_vdin_write(vdin, VDIN_ASFIFO_CTRL2, 0);

	/* Scalers, shrinker and HDR conversion off */
	a9_vdin_write(vdin, VDIN_VSHRK_CTRL, 0);
	a9_vdin_write(vdin, VDIN_HDR2_MATRIXI_EN_CTRL, 0);
	a9_vdin_update(vdin, VDIN_SC_MISC_CTRL, VDIN_SC_HSCALE_EN, 0);
	a9_vdin_write(vdin, VDIN_VSC_PHASE_STEP, 0);
	a9_vdin_write(vdin, VDIN_VSC_INI_CTRL, 0);
	a9_vdin_write(vdin, VDIN_SCIN_HEIGHTM1, 0);
	a9_vdin_write(vdin, VDIN_DUMMY_DATA, 0x8080);

	a9_vdin_update(vdin, VDIN_TOP_MISC, VDIN_TOP_HIST_SOURCE, 0);
	a9_vdin_update(vdin, VDIN_TOP_DOUBLE_CTRL,
		       VDIN_TOP_WRMIF0_SOURCE | VDIN_TOP_AFBCE_SOURCE,
		       FIELD_PREP(VDIN_TOP_WRMIF0_SOURCE, VDIN_TOP_SOURCE_VDIN0) |
		       FIELD_PREP(VDIN_TOP_AFBCE_SOURCE, VDIN_TOP_SOURCE_NONE));
	a9_vdin_update(vdin, VDIN_WRMIF_CTRL0, VDIN_WRMIF_EOL_SEL, 0);
	a9_vdin_write(vdin, VDIN_WRMIF_FRM_EN_CTRL, VDIN_WRMIF_FRM_AUTO);

	a9_vdin_set_address(vdin, vdin->cur);
	a9_vdin_set_matrix(vdin, input);
	a9_vdin_set_format(vdin);

	a9_vdin_update(vdin, VDIN_ASFIFO_CTRL1, VDIN_ASFIFO_HDMI,
		       FIELD_PREP(VDIN_ASFIFO_HDMI, VDIN_ASFIFO_HDMI_VAL));
	ret = meson_a9_vpu_reset_vdin0(vdin->dev);
	if (ret)
		return ret;

	com |= FIELD_PREP(VDIN_COM_INPUT, VDIN_COM_INPUT_HDMI);
	a9_vdin_write(vdin, VDIN_COM_CTRL0, com);
	a9_vdin_write(vdin, VDIN_COM_CTRL0, com | VDIN_COM_ENABLE);
	a9_vdin_pulse(vdin, VDIN_WR_DONE_CTL, VDIN_WR_DONE_CLEAR);

	return 0;
}

/* Disconnect the write DMA, then the input, and stop the clocks. */
static void a9_vdin_disable(struct a9_vdin *vdin)
{
	a9_vdin_update(vdin, VDIN_TOP_DOUBLE_CTRL, VDIN_TOP_WRMIF0_SOURCE,
		       FIELD_PREP(VDIN_TOP_WRMIF0_SOURCE, VDIN_TOP_SOURCE_NONE));
	a9_vdin_update(vdin, VDIN_COM_CTRL0, VDIN_COM_ENABLE, 0);
	a9_vdin_write(vdin, VDIN_COM_CTRL0, VDIN_COM_MAP_IN_ORDER);
	a9_vdin_write(vdin, VDIN_COM_GCLK_CTRL, VDIN_GCLK_OFF);
	a9_vdin_write(vdin, VDIN_COM_GCLK_CTRL2, VDIN_GCLK_OFF);
	clk_bulk_disable_unprepare(ARRAY_SIZE(vdin->clks), vdin->clks);
}

/**
 * a9_vdin_start() - write frames to the queued buffers
 * @vdin: the capture engine
 * @input: what the source sends
 *
 * At least one buffer must be queued, and the receiver must send 1920x1080
 * progressive. The caller serialises this with a9_vdin_stop().
 *
 * Return: 0 or a negative error code. The buffers stay queued on an error.
 */
int a9_vdin_start(struct a9_vdin *vdin, enum a9_vdin_input input)
{
	int ret;

	if (vdin->running)
		return -EBUSY;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(vdin->clks), vdin->clks);
	if (ret)
		return ret;

	ret = meson_a9_vpu_open_vdin0(vdin->dev);
	if (ret) {
		dev_err(vdin->dev, "firmware did not open the engine: %d\n", ret);
		clk_bulk_disable_unprepare(ARRAY_SIZE(vdin->clks), vdin->clks);
		return ret;
	}

	/* The interrupt is off, but buffers may be queued at any time. */
	scoped_guard(spinlock_irqsave, &vdin->lock) {
		vdin->cur = list_first_entry_or_null(&vdin->buffers,
						     struct a9_vdin_buffer, list);
		if (vdin->cur)
			list_del(&vdin->cur->list);
		vdin->stopping = false;
		vdin->skip = A9_VDIN_SKIP_VSYNCS;
		vdin->stop_vsyncs = 0;
		vdin->sequence = 0;
		vdin->unfinished = 0;
	}

	ret = vdin->cur ? a9_vdin_configure(vdin, input) : -EINVAL;
	if (ret) {
		a9_vdin_disable(vdin);
		return ret;
	}

	vdin->running = true;
	enable_irq(vdin->irq);

	return 0;
}
EXPORT_SYMBOL_GPL(a9_vdin_start);

/**
 * a9_vdin_stop() - stop writing to memory
 * @vdin: the capture engine
 *
 * When it returns, the buffers may be freed. It takes a bounded time, also
 * without a signal, and does nothing if the engine is stopped.
 *
 * No documented bit says that the write DMA is idle. What is known:
 *
 * - The pause bit, the write-done bit and its clear bit are vendor only. The
 *   datasheet calls all three reserved.
 * - The datasheet names an abort and a status field for each plane, but does
 *   not explain their values. They are only printed.
 *
 * So the interrupt handler pauses writing at a vsync, between two frames. The
 * second vsync proves that a whole frame time has passed since then. The
 * write-done bit must then be set, from the last frame that was written.
 *
 * Without a signal there is no vsync. Then writing is paused after the timeout,
 * and the last frame may be incomplete.
 */
void a9_vdin_stop(struct a9_vdin *vdin)
{
	bool vsync;
	u32 val;

	if (!vdin->running)
		return;

	scoped_guard(spinlock_irqsave, &vdin->lock)
		vdin->stopping = true;

	vsync = wait_event_timeout(vdin->vsync_wait,
				   READ_ONCE(vdin->stop_vsyncs) >= 2,
				   msecs_to_jiffies(A9_VDIN_VSYNC_TIMEOUT_MS));
	disable_irq(vdin->irq);
	a9_vdin_pause(vdin, true);

	/* Nothing was written if the first frame had not started. */
	if (!vdin->skip &&
	    readl_poll_timeout(vdin->regs + VDIN_WR_DONE_CTL, val,
			       val & VDIN_WR_DONE, 100, 20000))
		dev_warn(vdin->dev,
			 "DMA not idle (%s, done 0x%08x, luma 0x%08x, chroma 0x%08x)\n",
			 vsync ? "vsync seen" : "no vsync", val,
			 a9_vdin_read(vdin, VDIN_WRMIF_LUMA_CTRL1),
			 a9_vdin_read(vdin, VDIN_WRMIF_CHRM_CTRL1));

	a9_vdin_disable(vdin);
	vdin->running = false;
}
EXPORT_SYMBOL_GPL(a9_vdin_stop);

/**
 * a9_vdin_queue_buffer() - give a buffer to the engine
 * @vdin: the capture engine
 * @buf: a buffer that passed a9_vdin_check_buffer()
 */
void a9_vdin_queue_buffer(struct a9_vdin *vdin, struct a9_vdin_buffer *buf)
{
	guard(spinlock_irqsave)(&vdin->lock);

	list_add_tail(&buf->list, &vdin->buffers);
}
EXPORT_SYMBOL_GPL(a9_vdin_queue_buffer);

/**
 * a9_vdin_return_buffers() - give all buffers back to videobuf2
 * @vdin: the capture engine, which must be stopped
 * @state: the state to return them in
 */
void a9_vdin_return_buffers(struct a9_vdin *vdin, enum vb2_buffer_state state)
{
	struct a9_vdin_buffer *buf, *tmp;

	guard(spinlock_irqsave)(&vdin->lock);

	/* Oldest first */
	if (vdin->cur)
		list_add(&vdin->cur->list, &vdin->buffers);
	if (vdin->last)
		list_add(&vdin->last->list, &vdin->buffers);
	vdin->cur = NULL;
	vdin->last = NULL;

	list_for_each_entry_safe(buf, tmp, &vdin->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}
EXPORT_SYMBOL_GPL(a9_vdin_return_buffers);

static bool a9_vdin_range_ok(struct a9_vdin *vdin, dma_addr_t addr, size_t size)
{
	/* There is no IOMMU, so this is also the physical address. */
	struct resource range = DEFINE_RES_MEM(addr, size);
	unsigned int i;

	if (!IS_ALIGNED(addr, BIT(VDIN_WRMIF_ADDR_SHIFT)) ||
	    range.end < range.start ||
	    range.end > DMA_BIT_MASK(VDIN_WRMIF_ADDR_BITS))
		return false;

	for (i = 0; i < vdin->num_no_map; i++)
		if (resource_overlaps(&range, &vdin->no_map[i]))
			return false;

	return true;
}

/**
 * a9_vdin_check_buffer() - check that the engine may write to a buffer
 * @vdin: the capture engine
 * @vb: a buffer, which may have been imported
 *
 * Refuses an address that the registers cannot hold, memory that the device
 * tree reserves with "no-map", such as that of the secure monitor, and two
 * planes in the same place.
 *
 * Return: 0 or -EINVAL.
 */
int a9_vdin_check_buffer(struct a9_vdin *vdin, struct vb2_buffer *vb)
{
	dma_addr_t luma = vb2_dma_contig_plane_dma_addr(vb, 0);
	dma_addr_t chroma = vb2_dma_contig_plane_dma_addr(vb, 1);

	if (vb2_plane_size(vb, 0) < A9_VDIN_LUMA_SIZE ||
	    vb2_plane_size(vb, 1) < A9_VDIN_CHROMA_SIZE)
		return -EINVAL;

	if (!a9_vdin_range_ok(vdin, luma, A9_VDIN_LUMA_SIZE) ||
	    !a9_vdin_range_ok(vdin, chroma, A9_VDIN_CHROMA_SIZE)) {
		dev_dbg(vdin->dev, "refused buffer at %pad, %pad\n", &luma, &chroma);
		return -EINVAL;
	}

	if (luma < chroma + A9_VDIN_CHROMA_SIZE && chroma < luma + A9_VDIN_LUMA_SIZE)
		return -EINVAL;

	return 0;
}
EXPORT_SYMBOL_GPL(a9_vdin_check_buffer);

/**
 * a9_vdin_dma_dev() - the device that accesses the buffers
 * @vdin: the capture engine
 *
 * Return: the device for the videobuf2 allocator.
 */
struct device *a9_vdin_dma_dev(struct a9_vdin *vdin)
{
	return vdin->dev;
}
EXPORT_SYMBOL_GPL(a9_vdin_dma_dev);

/**
 * a9_vdin_log_status() - print the state of the engine
 * @vdin: the capture engine
 * @v4l2_dev: the device to print for
 */
void a9_vdin_log_status(struct a9_vdin *vdin, struct v4l2_device *v4l2_dev)
{
	guard(spinlock_irqsave)(&vdin->lock);

	v4l2_info(v4l2_dev, "capture: %s, %u frames, %u of them unfinished\n",
		  vdin->running ? "running" : "stopped", vdin->sequence,
		  vdin->unfinished);
}
EXPORT_SYMBOL_GPL(a9_vdin_log_status);

/* @data is where the receiver wants the pointer to the engine. */
static int a9_vdin_bind(struct device *dev, struct device *receiver, void *data)
{
	struct a9_vdin **engine = data;

	*engine = dev_get_drvdata(dev);

	return 0;
}

static void a9_vdin_unbind(struct device *dev, struct device *receiver,
			   void *data)
{
	struct a9_vdin **engine = data;

	*engine = NULL;
}

static const struct component_ops a9_vdin_component_ops = {
	.bind = a9_vdin_bind,
	.unbind = a9_vdin_unbind,
};

static int a9_vdin_add_no_map(struct a9_vdin *vdin, const struct resource *res)
{
	struct resource *no_map;

	no_map = devm_krealloc_array(vdin->dev, vdin->no_map,
				     vdin->num_no_map + 1, sizeof(*no_map),
				     GFP_KERNEL);
	if (!no_map)
		return -ENOMEM;

	no_map[vdin->num_no_map++] = *res;
	vdin->no_map = no_map;

	return 0;
}

/* Remember the memory that the device tree keeps from Linux. */
static int a9_vdin_find_no_map(struct a9_vdin *vdin)
{
	struct device_node *parent __free(device_node) =
		of_find_node_by_path("/reserved-memory");
	struct resource res;
	unsigned int i;
	int ret;

	if (!parent)
		return 0;

	for_each_available_child_of_node_scoped(parent, np) {
		struct reserved_mem *rmem;

		if (!of_property_read_bool(np, "no-map"))
			continue;

		for (i = 0; !of_address_to_resource(np, i, &res); i++) {
			ret = a9_vdin_add_no_map(vdin, &res);
			if (ret)
				return ret;
		}
		if (i)
			continue;

		/* Only a size in the device tree, placed at boot */
		rmem = of_reserved_mem_lookup(np);
		if (!rmem)
			return dev_err_probe(vdin->dev, -EINVAL,
					     "no address for %pOF\n", np);
		res = DEFINE_RES_MEM(rmem->base, rmem->size);
		ret = a9_vdin_add_no_map(vdin, &res);
		if (ret)
			return ret;
	}

	return 0;
}

static int a9_vdin_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a9_vdin *vdin;
	struct resource *res;
	unsigned int i;
	int ret;

	vdin = devm_kzalloc(dev, sizeof(*vdin), GFP_KERNEL);
	if (!vdin)
		return -ENOMEM;

	vdin->dev = dev;
	spin_lock_init(&vdin->lock);
	INIT_LIST_HEAD(&vdin->buffers);
	init_waitqueue_head(&vdin->vsync_wait);

	/* The display has requested its window, so only map it. */
	if (!dev->parent || !dev_is_platform(dev->parent))
		return -ENODEV;
	res = platform_get_resource(to_platform_device(dev->parent),
				    IORESOURCE_MEM, 0);
	if (!res || resource_size(res) <= VDIN_TOP_MISC)
		return dev_err_probe(dev, -EINVAL, "no registers in the parent\n");
	vdin->regs = devm_ioremap(dev, res->start, resource_size(res));
	if (!vdin->regs)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(a9_vdin_clks); i++)
		vdin->clks[i].id = a9_vdin_clks[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(vdin->clks), vdin->clks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get clocks\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(VDIN_WRMIF_ADDR_BITS));
	if (ret)
		return ret;
	dma_set_max_seg_size(dev, UINT_MAX);

	ret = a9_vdin_find_no_map(vdin);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, vdin);

	vdin->irq = platform_get_irq(pdev, 0);
	if (vdin->irq < 0)
		return vdin->irq;

	ret = devm_request_irq(dev, vdin->irq, a9_vdin_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), vdin);
	if (ret)
		return ret;

	return component_add(dev, &a9_vdin_component_ops);
}

static void a9_vdin_remove(struct platform_device *pdev)
{
	/* The receiver stops the engine and frees the buffers. */
	component_del(&pdev->dev, &a9_vdin_component_ops);
}

static const struct of_device_id a9_vdin_of_match[] = {
	{ .compatible = "amlogic,a9-vdin" },
	{ }
};
MODULE_DEVICE_TABLE(of, a9_vdin_of_match);

static struct platform_driver a9_vdin_driver = {
	.probe = a9_vdin_probe,
	.remove = a9_vdin_remove,
	.driver = {
		.name = "a9-vdin",
		.of_match_table = a9_vdin_of_match,
	},
};
module_platform_driver(a9_vdin_driver);

MODULE_DESCRIPTION("Amlogic A9 video capture engine driver");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
