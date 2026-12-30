// SPDX-License-Identifier: GPL-2.0
/*
 * Allwinner sun8i deinterlacer with scaler driver -- the hardware half.
 *
 * Copyright (C) 2019 Jernej Skrabec <jernej.skrabec@siol.net>
 *
 * The engine: how a job is written to the block, how it says the job is done
 * (deinterlace_irq), the power-on state (deinterlace_init), and the clocks and
 * reset that make the registers readable at all (runtime PM). A job runs in
 * the core's three phases -- deinterlace_prog_build() records the register
 * program in memory, deinterlace_prog_write() writes what the block does not
 * already hold, deinterlace_start() latches and starts it -- reached through
 * the backend ops at the bottom, which probe registers with the 2D core
 * (deinterlace_engine_setup()). The core takes the slot, the runtime-PM
 * reference and the watchdog around each job, and the interrupt reports the
 * completion to it; the V4L2 unit gets its buffers back from the job's end.
 * The V4L2 mem2mem device, its formats, queues and ioctls are in
 * sun8i-di-v4l2.c.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>

#include <drm/drm_fourcc.h>
#include <drm/twod.h>
#include <uapi/drm/twod_drm.h>

#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "sun8i-di.h"
#include "sun8i-di-priv.h"

/*
 * Phase 1 (the core's precommit): build the job's register program in memory.
 * Nothing reaches the block -- every write below is recorded, so a program
 * that turns out not to fit can be refused having written nothing, which is
 * what lets a failure leave the engine as it found it.
 */
static int deinterlace_prog_build(struct deinterlace_dev *dev,
				  struct deinterlace_hwjob *hw)
{
	struct deinterlace_ctx *ctx = hw->ctx;
	struct deinterlace_regimg *img = &dev->img;
	u32 size, stride, width, height, val;
	u32 src_fcc, dst_fcc, src_w, src_h, src_stride, dst_w, dst_h, dst_stride;
	bool src_is_422, dst_is_422;
	unsigned int in_fmt;
	unsigned int ch1_w, ch1_h;
	unsigned int hstep, vstep;
	dma_addr_t src_addr, dst_addr, prev_addr;

	if (hw->is_drm) {
		src_fcc = hw->drm_src_fcc;
		dst_fcc = hw->drm_dst_fcc;
		src_w = hw->drm_src_w;
		src_h = hw->drm_src_h;
		src_stride = hw->drm_src_stride;
		dst_w = hw->drm_dst_w;
		dst_h = hw->drm_dst_h;
		dst_stride = hw->drm_dst_stride;
		src_addr = hw->drm_src_dma;
		dst_addr = hw->drm_dst_dma;
		prev_addr = src_addr;
	} else {
		if (!ctx || !hw->src || !hw->dst)
			return -EINVAL;
		v4l2_m2m_buf_copy_metadata(hw->src, hw->dst, true);
		src_fcc = ctx->src_fmt.pixelformat;
		dst_fcc = ctx->dst_fmt.pixelformat;
		src_w = ctx->src_fmt.width;
		src_h = ctx->src_fmt.height;
		src_stride = ctx->src_fmt.bytesperline;
		dst_w = ctx->dst_fmt.width;
		dst_h = ctx->dst_fmt.height;
		dst_stride = ctx->dst_fmt.bytesperline;
		src_addr = vb2_dma_contig_plane_dma_addr(&hw->src->vb2_buf, 0);
		dst_addr = vb2_dma_contig_plane_dma_addr(&hw->dst->vb2_buf, 0);
		prev_addr = hw->prev ?
			vb2_dma_contig_plane_dma_addr(&hw->prev->vb2_buf, 0) :
			src_addr;
	}

	src_is_422 = deinterlace_is_yuv422(src_fcc);
	dst_is_422 = deinterlace_is_yuv422(dst_fcc);

	img->n = 0;
	img->overflow = false;
	dev->rec = img;

	deinterlace_write(dev, DEINTERLACE_MOD_ENABLE,
			  DEINTERLACE_MOD_ENABLE_EN);

	if (hw->is_drm) {
		deinterlace_write(dev, DEINTERLACE_TILE_FLAG0, 0);
		deinterlace_write(dev, DEINTERLACE_TILE_FLAG1, 0);
	} else if (hw->field) {
		deinterlace_write(dev, DEINTERLACE_TILE_FLAG0,
				  ctx->flag1_buf_dma);
		deinterlace_write(dev, DEINTERLACE_TILE_FLAG1,
				  ctx->flag2_buf_dma);
	} else {
		deinterlace_write(dev, DEINTERLACE_TILE_FLAG0,
				  ctx->flag2_buf_dma);
		deinterlace_write(dev, DEINTERLACE_TILE_FLAG1,
				  ctx->flag1_buf_dma);
	}
	deinterlace_write(dev, DEINTERLACE_FLAG_LINE_STRIDE, 0x200);

	/* the job's snapshotted V4L2_CID_DEINTERLACING_MODE; deinterlace_init() sets the rest */
	deinterlace_clr_set_bits(dev, DEINTERLACE_CTRL,
				 DEINTERLACE_CTRL_MODE_MSK, hw->mode);

	width = src_w;
	height = src_h;
	ch1_w = width / 2;
	ch1_h = src_is_422 ? height : height / 2;

	if (src_fcc == V4L2_PIX_FMT_NV12_32L32) {
		u32 mb_w = ALIGN(width, 32);
		u32 mb_stride = (mb_w - 0x1f) << 5;

		size = mb_w * ALIGN(height, 32);
		deinterlace_write(dev, DEINTERLACE_TB_OFFSET0,
				  DEINTERLACE_TB_OFFSET_X1((width + 0x1f) & 0x1f));
		deinterlace_write(dev, DEINTERLACE_TB_OFFSET1,
				  DEINTERLACE_TB_OFFSET_X1(((ch1_w << 1) + 0x1f) & 0x1f));
		deinterlace_write(dev, DEINTERLACE_LINE_STRIDE0, mb_stride);
		deinterlace_write(dev, DEINTERLACE_LINE_STRIDE1, mb_stride);
	} else {
		stride = src_stride;
		size = stride * height;
		deinterlace_write(dev, DEINTERLACE_TB_OFFSET0, 0);
		deinterlace_write(dev, DEINTERLACE_TB_OFFSET1, 0);
		deinterlace_write(dev, DEINTERLACE_LINE_STRIDE0, stride);
		deinterlace_write(dev, DEINTERLACE_LINE_STRIDE1, stride);
	}

	deinterlace_write(dev, DEINTERLACE_BUF_ADDR0, src_addr);
	deinterlace_write(dev, DEINTERLACE_BUF_ADDR1, src_addr + size);
	deinterlace_write(dev, DEINTERLACE_BUF_ADDR2, 0);

	deinterlace_write(dev, DEINTERLACE_CH0_IN_SIZE,
			  DEINTERLACE_SIZE(width, height));
	deinterlace_write(dev, DEINTERLACE_CH1_IN_SIZE,
			  DEINTERLACE_SIZE(ch1_w, ch1_h));

	in_fmt = src_is_422 ? DEINTERLACE_IN_FMT_YUV422 : DEINTERLACE_IN_FMT_YUV420;
	val = DEINTERLACE_IN_FMT_FMT(in_fmt) |
	      DEINTERLACE_IN_FMT_MOD(src_fcc == V4L2_PIX_FMT_NV12_32L32 ?
				     DEINTERLACE_MODE_UV_COMBINED_MB :
				     DEINTERLACE_MODE_UV_COMBINED);
	switch (src_fcc) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV12_32L32:
	case V4L2_PIX_FMT_NV16:
		val |= DEINTERLACE_IN_FMT_PS(DEINTERLACE_PS_UVUV);
		break;
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_NV61:
		val |= DEINTERLACE_IN_FMT_PS(DEINTERLACE_PS_VUVU);
		break;
	}
	deinterlace_write(dev, DEINTERLACE_IN_FMT, val);

	deinterlace_write(dev, DEINTERLACE_PRELUMA, prev_addr);
	deinterlace_write(dev, DEINTERLACE_PRECHROMA, prev_addr + size);

	/*
	 * The vendor driver names one UV-combined output format, YUV420SP. On
	 * the H5 the write-back is the same for NV16 under OUT_FMT 12 to 15
	 * (and under IN_FMT 0 to 3): the CH1 sizes set how many chroma lines
	 * are read and written, so YUV422 keeps that value. Both output
	 * settings come from the capture format -- the source's chroma order
	 * and subsampling belong to the input registers alone.
	 */
	val = DEINTERLACE_OUT_FMT_FMT(DEINTERLACE_OUT_FMT_YUV420SP);
	switch (dst_fcc) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV16:
		val |= DEINTERLACE_OUT_FMT_PS(DEINTERLACE_PS_UVUV);
		break;
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_NV61:
		val |= DEINTERLACE_OUT_FMT_PS(DEINTERLACE_PS_VUVU);
		break;
	}
	deinterlace_write(dev, DEINTERLACE_OUT_FMT, val);

	width = dst_w;
	height = dst_h;
	stride = dst_stride;
	size = stride * height;

	ch1_w = width / 2;
	ch1_h = dst_is_422 ? height : height / 2;

	deinterlace_write(dev, DEINTERLACE_CH0_OUT_SIZE,
			  DEINTERLACE_SIZE(width, height));
	deinterlace_write(dev, DEINTERLACE_CH1_OUT_SIZE,
			  DEINTERLACE_SIZE(ch1_w, ch1_h));

	deinterlace_write(dev, DEINTERLACE_WB_LINE_STRIDE0, stride);
	deinterlace_write(dev, DEINTERLACE_WB_LINE_STRIDE1, stride);

	deinterlace_write(dev, DEINTERLACE_WB_ADDR0, dst_addr);
	deinterlace_write(dev, DEINTERLACE_WB_ADDR1, dst_addr + size);
	deinterlace_write(dev, DEINTERLACE_WB_ADDR2, 0);

	hstep = (src_w << 16) / dst_w;
	vstep = (src_h << 16) / dst_h;
	deinterlace_write(dev, DEINTERLACE_CH0_HORZ_FACT, hstep);
	deinterlace_write(dev, DEINTERLACE_CH0_VERT_FACT, vstep);
	deinterlace_write(dev, DEINTERLACE_CH1_HORZ_FACT, hstep);
	deinterlace_write(dev, DEINTERLACE_CH1_VERT_FACT, vstep);

	dev->req_h_mode = (src_w == dst_w) ? DEINTERLACE_COEF_IDENTITY :
			  (src_w >= dst_w * 2) ? DEINTERLACE_COEF_DOWNSCALE :
			  DEINTERLACE_COEF_BILINEAR;
	dev->req_v_mode = (src_h == dst_h) ? DEINTERLACE_COEF_IDENTITY :
			  (src_h >= dst_h * 2) ? DEINTERLACE_COEF_DOWNSCALE :
			  DEINTERLACE_COEF_BILINEAR;

	dev->rec = NULL;

	if (img->overflow) {
		dev_err(dev->dev, "DI program: %u writes exceed the %d-entry image\n",
			img->n, DEINTERLACE_IMG_MAX);
		return -EOVERFLOW;
	}

	return 0;
}

static u32 deinterlace_coef_pack(s8 t0, s8 t1, s8 t2, s8 t3)
{
	return (u32)(u8)t0 | ((u32)(u8)t1 << 8) |
	       ((u32)(u8)t2 << 16) | ((u32)(u8)t3 << 24);
}

static u32 deinterlace_coef_val(enum deinterlace_coef_mode mode, unsigned int p)
{
	switch (mode) {
	case DEINTERLACE_COEF_BILINEAR:
		return deinterlace_coef_pack(0, 64 - 2 * p, 2 * p, 0);
	case DEINTERLACE_COEF_DOWNSCALE:
		return deinterlace_coef_pack(0, 32 - p, 32, p);
	case DEINTERLACE_COEF_IDENTITY:
	default:
		return DEINTERLACE_IDENTITY_COEF;
	}
}

/*
 * Phase 2 (the core's commit): put the program into the block, in the order it
 * was built. deinterlace_write() skips a register that already holds the
 * value, which is what the shadow is for -- the coefficient banks are loaded
 * once per power-up and only reloaded when the scaling mode changes.
 */
static void deinterlace_prog_write(struct deinterlace_dev *dev)
{
	const struct deinterlace_regimg *img = &dev->img;
	unsigned int i;
	u32 val;

	for (i = 0; i < img->n; i++) {
		const struct deinterlace_img_entry *e = &img->e[i];

		if (e->op == DEINTERLACE_IMG_RMW)
			deinterlace_clr_set_bits(dev, e->reg, e->mask, e->val);
		else
			deinterlace_write(dev, e->reg, e->val);
	}

	if (dev->coef_loaded &&
	    dev->coef_h_mode == dev->req_h_mode &&
	    dev->coef_v_mode == dev->req_v_mode)
		return;

	deinterlace_set_bits(dev, DEINTERLACE_FRM_CTRL,
			     DEINTERLACE_FRM_CTRL_COEF_ACCESS);
	readl_poll_timeout(dev->base + DEINTERLACE_STATUS, val,
			   val & DEINTERLACE_STATUS_COEF_STATUS, 2, 40);

	for (i = 0; i < 32; i++) {
		u32 hc = deinterlace_coef_val(dev->req_h_mode, i);
		u32 vc = deinterlace_coef_val(dev->req_v_mode, i);

		deinterlace_write(dev, DEINTERLACE_CH0_HORZ_COEF0 + i * 4, hc);
		deinterlace_write(dev, DEINTERLACE_CH0_VERT_COEF + i * 4, vc);
		deinterlace_write(dev, DEINTERLACE_CH1_HORZ_COEF0 + i * 4, hc);
		deinterlace_write(dev, DEINTERLACE_CH1_VERT_COEF + i * 4, vc);
	}

	deinterlace_clr_set_bits(dev, DEINTERLACE_FRM_CTRL,
				 DEINTERLACE_FRM_CTRL_COEF_ACCESS, 0);

	dev->coef_h_mode = dev->req_h_mode;
	dev->coef_v_mode = dev->req_v_mode;
	dev->coef_loaded = true;
}

/*
 * Phase 3 (the core's kick): the start and latch pair. These are the only
 * writes that make the block work, and none of them is ever skipped -- the
 * frame control and the interrupt enable are excluded from the shadow for
 * exactly that reason.
 */
static void deinterlace_start(struct deinterlace_dev *dev,
			      struct deinterlace_hwjob *hw)
{
	deinterlace_clr_set_bits(dev, DEINTERLACE_FIELD_CTRL,
				 DEINTERLACE_FIELD_CTRL_FIELD_CNT_MSK,
				 DEINTERLACE_FIELD_CTRL_FIELD_CNT(hw->field));

	deinterlace_set_bits(dev, DEINTERLACE_FRM_CTRL,
			     DEINTERLACE_FRM_CTRL_START);

	deinterlace_set_bits(dev, DEINTERLACE_FRM_CTRL,
			     DEINTERLACE_FRM_CTRL_REG_READY);

	/* Whoever opens the interrupt owns a clean pending state: an edge the block
	 * latched for an earlier frame -- one whose job the core has since ended --
	 * would otherwise read as this job's completion, and the block latches it
	 * whether or not the enable was up at the time (measured: the arm's classification
	 * is LATE, INT_STATUS raising the edge 20 ms after the enable went down).
	 * Like the ack in reset, this clears what the block latched; a handler already
	 * running is the core's to wait for (disable_irq() across its resets), not this
	 * driver's to approximate.
	 */
	deinterlace_set_bits(dev, DEINTERLACE_INT_STATUS,
			     DEINTERLACE_INT_STATUS_WRITEBACK);

	deinterlace_set_bits(dev, DEINTERLACE_INT_ENABLE,
			     DEINTERLACE_INT_ENABLE_WB_EN);

	deinterlace_set_bits(dev, DEINTERLACE_FRM_CTRL,
			     DEINTERLACE_FRM_CTRL_WB_EN);
}

irqreturn_t deinterlace_irq(int irq, void *data)
{
	struct deinterlace_dev *dev = data;
	struct deinterlace_hwjob *hw;
	unsigned int val;

	val = deinterlace_read(dev, DEINTERLACE_INT_STATUS);
	if (!(val & DEINTERLACE_INT_STATUS_WRITEBACK))
		return IRQ_NONE;

	hw = READ_ONCE(dev->cur_job);
	if (!hw) {
		dev_info_ratelimited(dev->dev,
				     "write-back edge with no job on the engine -- acknowledged\n");
		deinterlace_write(dev, DEINTERLACE_INT_ENABLE, 0);
		deinterlace_set_bits(dev, DEINTERLACE_INT_STATUS,
				     DEINTERLACE_INT_STATUS_WRITEBACK);
		return IRQ_NONE;
	}

	deinterlace_write(dev, DEINTERLACE_INT_ENABLE, 0);
	deinterlace_set_bits(dev, DEINTERLACE_INT_STATUS,
			     DEINTERLACE_INT_STATUS_WRITEBACK);
	deinterlace_write(dev, DEINTERLACE_MOD_ENABLE, 0);
	deinterlace_clr_set_bits(dev, DEINTERLACE_FRM_CTRL,
				 DEINTERLACE_FRM_CTRL_START, 0);

	val = deinterlace_read(dev, DEINTERLACE_STATUS);
	hw->wb_error = !!(val & DEINTERLACE_STATUS_WB_ERROR);

	/*
	 * Each field (motion-adaptive/bob) or frame (weave) is its own core job
	 * (K102): the core ends it, runs release_job(), starts any next queued
	 * job, and calls the job's fence callback to return its buffer.
	 */
	twod_engine_job_done(dev->eng);

	return IRQ_HANDLED;
}

static void deinterlace_init(struct deinterlace_dev *dev)
{
	u32 val;

	deinterlace_write(dev, DEINTERLACE_BYPASS,
			  DEINTERLACE_BYPASS_CSC);
	deinterlace_write(dev, DEINTERLACE_WB_LINE_STRIDE_CTRL,
			  DEINTERLACE_WB_LINE_STRIDE_CTRL_EN);
	deinterlace_set_bits(dev, DEINTERLACE_FRM_CTRL,
			     DEINTERLACE_FRM_CTRL_OUT_CTRL);
	deinterlace_write(dev, DEINTERLACE_AGTH_SEL,
			  DEINTERLACE_AGTH_SEL_LINEBUF);

	val = DEINTERLACE_CTRL_EN |
	      DEINTERLACE_CTRL_MODE_MIXED |
	      DEINTERLACE_CTRL_DIAG_INTP_EN |
	      DEINTERLACE_CTRL_TEMP_DIFF_EN;
	deinterlace_write(dev, DEINTERLACE_CTRL, val);

	deinterlace_clr_set_bits(dev, DEINTERLACE_LUMA_TH,
				 DEINTERLACE_LUMA_TH_MIN_LUMA_MSK,
				 DEINTERLACE_LUMA_TH_MIN_LUMA(4));

	deinterlace_clr_set_bits(dev, DEINTERLACE_SPAT_COMP,
				 DEINTERLACE_SPAT_COMP_TH2_MSK,
				 DEINTERLACE_SPAT_COMP_TH2(5));

	deinterlace_clr_set_bits(dev, DEINTERLACE_TEMP_DIFF,
				 DEINTERLACE_TEMP_DIFF_AMBIGUITY_TH_MSK,
				 DEINTERLACE_TEMP_DIFF_AMBIGUITY_TH(5));

	val = DEINTERLACE_DIAG_INTP_TH0(60) |
	      DEINTERLACE_DIAG_INTP_TH1(0) |
	      DEINTERLACE_DIAG_INTP_TH3(30);
	deinterlace_write(dev, DEINTERLACE_DIAG_INTP, val);

	deinterlace_clr_set_bits(dev, DEINTERLACE_CHROMA_DIFF,
				 DEINTERLACE_CHROMA_DIFF_TH_MSK,
				 DEINTERLACE_CHROMA_DIFF_TH(31));
}

/*
 * Decided (a) in the plan: DI v1 has no soft reset -- the vendor's low-level
 * driver reaches its one soft-reset bit at power-on and never in a timeout
 * path -- so "stopped" is proven the way the block allows. Clear the two bits
 * that ask it to work, wait a bounded time for the two that say it is still
 * working to drop, and only then touch the CCU bus line: it resets the bus
 * interface, not the engine, and asserting it while the block is driving DRAM
 * is how GE2D wedged SM1.
 *
 * A block that never idles returns -ETIMEDOUT and the core marks the engine
 * dead; it is not reported as stopped.
 */
static int deinterlace_hw_reset(struct deinterlace_dev *dev)
{
	u32 val;
	int ret;

	/*
	 * No one may be interrupted by a job that is about to stop existing: the
	 * enable goes down before the block does, so a write-back that completes
	 * during the reset is left in the status for the ack below instead of
	 * arriving as the completion of whichever job starts next.
	 */
	deinterlace_write(dev, DEINTERLACE_INT_ENABLE, 0);

	deinterlace_clr_set_bits(dev, DEINTERLACE_FRM_CTRL,
				 DEINTERLACE_FRM_CTRL_START, 0);
	deinterlace_write(dev, DEINTERLACE_MOD_ENABLE, 0);

	ret = readl_poll_timeout(dev->base + DEINTERLACE_STATUS, val,
				 !(val & (DEINTERLACE_STATUS_FRM_BUSY |
					  DEINTERLACE_STATUS_WB_STATUS)),
				 100, 2000);

	/*
	 * The edge is acknowledged whether or not the block came idle. It is the
	 * block's only claim that a frame was written, and the next job arms the
	 * enable expecting to find none, so an edge left here -- one raised while
	 * the block was being stopped, or after the enable went down -- would be read
	 * as the completion of a job the core has already ended. Acknowledging it only
	 * on the path that proved idle was the hole: a block that never idles returns
	 * -ETIMEDOUT below, and the edge outlived the reset that failed to stop it.
	 *
	 * What this does NOT do, and cannot from here: stop a handler that is already
	 * running. The enable going down does not recall an interrupt in flight. That
	 * is the core's clause of the MMIO row: the core holds this line off across
	 * reset() (twod_engine_set_irq() at probe), and disable_irq() waits for a
	 * handler already running before this function is called.
	 */
	deinterlace_set_bits(dev, DEINTERLACE_INT_STATUS,
			     DEINTERLACE_INT_STATUS_WRITEBACK);

	if (ret) {
		dev_err(dev->dev, "DI v1 still busy 2 ms after STOP: STATUS=%#x\n",
			val);
		return -ETIMEDOUT;
	}

	/* Idle: the bus line is the only reset DI v1 has, and the registers go
	 * with it, so what the block holds is no longer what we wrote. */
	ret = reset_control_assert(dev->rstc);
	if (ret) {
		dev_err(dev->dev, "Failed to assert reset: %d\n", ret);
		return ret;
	}

	/* No minimum pulse width is documented for the bus line; give it the
	 * scheduler's shortest slice before asking for the registers back. */
	usleep_range(10, 20);

	ret = reset_control_deassert(dev->rstc);
	if (ret) {
		dev_err(dev->dev, "Failed to deassert reset: %d\n", ret);
		return ret;
	}

	deinterlace_shadow_forget(dev);
	deinterlace_init(dev);

	return 0;
}

/*
 * The backend ops, as the core will call them: validate before the slot is
 * taken, then precommit, commit and kick with the slot held and the device
 * resumed, release_job as the job leaves, reset in process context after the
 * watchdog's timeout. The bodies are the phases above, reached through the
 * engine's priv; probe hands this table to the core (deinterlace_engine_setup).
 *
 * No prepare_state: DI v1 has no state type of its own to check -- its
 * parameters are the two formats and the field, and nothing is allocated per
 * job to free (no canvases, no config). release_job is not optional here: it is
 * the engine's memory of whether the core has a job on the block, which is what
 * lets the interrupt tell its own completion from the edge of one the watchdog
 * or a reset already ended (deinterlace_irq). busy_latency_us is the atomic-chain
 * class's and this engine is atomic-slot, so it requests nothing.
 */
static u32 deinterlace_drm_fourcc_to_v4l2(u32 drm_fourcc, bool *is_422)
{
	switch (drm_fourcc) {
	case DRM_FORMAT_NV12:
		*is_422 = false;
		return V4L2_PIX_FMT_NV12;
	case DRM_FORMAT_NV21:
		*is_422 = false;
		return V4L2_PIX_FMT_NV21;
	case DRM_FORMAT_NV16:
		*is_422 = true;
		return V4L2_PIX_FMT_NV16;
	case DRM_FORMAT_NV61:
		*is_422 = true;
		return V4L2_PIX_FMT_NV61;
	default:
		return 0;
	}
}

static int deinterlace_be_validate_drm(struct twod_job *tj)
{
	struct deinterlace_hwjob *hw = twod_job_priv(tj);
	const struct drm_twod_blit_params *bp;
	u32 sfcc, dfcc;
	bool s422 = false, d422 = false;
	u64 sbytes, dbytes;

	if (!tj->state || !tj->surf[0] || !tj->surf[1])
		return -EINVAL;
	if (tj->state->size != sizeof(*bp))
		return -EINVAL;

	bp = twod_state_params(tj->state);
	if (bp->magic != DRM_TWOD_STATE_BLIT_MAGIC || bp->flags)
		return -EINVAL;
	if (bp->src_w < DEINTERLACE_MIN_WIDTH || bp->src_w > DEINTERLACE_MAX_WIDTH ||
	    bp->src_h < DEINTERLACE_MIN_HEIGHT || bp->src_h > DEINTERLACE_MAX_HEIGHT ||
	    bp->dst_w < DEINTERLACE_MIN_WIDTH || bp->dst_w > DEINTERLACE_MAX_WIDTH ||
	    bp->dst_h < DEINTERLACE_MIN_HEIGHT || bp->dst_h > DEINTERLACE_MAX_HEIGHT)
		return -EINVAL;
	if ((bp->src_w & 3) || (bp->dst_w & 3))
		return -EINVAL;

	sfcc = deinterlace_drm_fourcc_to_v4l2(bp->src_fourcc, &s422);
	dfcc = deinterlace_drm_fourcc_to_v4l2(bp->dst_fourcc, &d422);
	if (!sfcc || !dfcc)
		return -EINVAL;
	if ((!s422 && (bp->src_h & 1)) || (!d422 && (bp->dst_h & 1)))
		return -EINVAL;
	if (bp->src_stride < bp->src_w || bp->dst_stride < bp->dst_w)
		return -EINVAL;

	sbytes = (u64)bp->src_stride * (s422 ? (u64)bp->src_h * 2 : (u64)bp->src_h * 3 / 2);
	dbytes = (u64)bp->dst_stride * (d422 ? (u64)bp->dst_h * 2 : (u64)bp->dst_h * 3 / 2);
	if (!sbytes || sbytes > tj->surf[0]->size ||
	    !dbytes || dbytes > tj->surf[1]->size)
		return -EINVAL;

	hw->is_drm = true;
	hw->mode = DEINTERLACE_CTRL_MODE_WEAVE;
	hw->field = 0;
	hw->drm_src_fcc = sfcc;
	hw->drm_dst_fcc = dfcc;
	hw->drm_src_w = bp->src_w;
	hw->drm_src_h = bp->src_h;
	hw->drm_src_stride = bp->src_stride;
	hw->drm_dst_w = bp->dst_w;
	hw->drm_dst_h = bp->dst_h;
	hw->drm_dst_stride = bp->dst_stride;
	hw->drm_src_dma = twod_job_dma(tj, 0);
	hw->drm_dst_dma = twod_job_dma(tj, 1);
	return 0;
}

static int deinterlace_be_validate(struct twod_engine *eng, struct twod_job *tj)
{
	if (tj->from_drm)
		return deinterlace_be_validate_drm(tj);

	/*
	 * A V4L2 job's fourcc and geometry are refused at S_FMT and
	 * buf_prepare, as they always were. An in-kernel job has no parameter
	 * type yet -- the first in-kernel caller is what gives validate the
	 * size limits to enforce -- so it is refused rather than waved
	 * through.
	 */
	if (!tj->in_kernel)
		return 0;

	return -ENOTSUPP;
}

static int deinterlace_be_precommit(struct twod_engine *eng, struct twod_job *tj)
{
	struct deinterlace_hwjob *job = twod_job_priv(tj);

	return deinterlace_prog_build(twod_engine_priv(eng), job);
}

static void deinterlace_be_commit(struct twod_engine *eng, struct twod_job *tj)
{
	deinterlace_prog_write(twod_engine_priv(eng));
}

static void deinterlace_be_kick(struct twod_engine *eng, struct twod_job *tj)
{
	struct deinterlace_hwjob *job = twod_job_priv(tj);
	struct deinterlace_dev *dev = twod_engine_priv(eng);

	job->wb_error = false;
	WRITE_ONCE(dev->cur_job, job);
	deinterlace_start(dev, job);
}

static void deinterlace_be_release_job(struct twod_engine *eng, struct twod_job *tj)
{
	struct deinterlace_dev *dev = twod_engine_priv(eng);

	WRITE_ONCE(dev->cur_job, NULL);
}

static int deinterlace_be_reset(struct twod_engine *eng)
{
	return deinterlace_hw_reset(twod_engine_priv(eng));
}

static const struct twod_caps deinterlace_caps = {
	.dispatch_class = TWOD_DISPATCH_ATOMIC_SLOT,
	.mem_class = TWOD_MEM_CONTIG,
	.min_width = DEINTERLACE_MIN_WIDTH,
	.min_height = DEINTERLACE_MIN_HEIGHT,
	.max_width = DEINTERLACE_MAX_WIDTH,
	.max_height = DEINTERLACE_MAX_HEIGHT,
	.quantum_us = 1000,
	.max_rects = 1,
};

static const struct twod_backend_ops deinterlace_backend = {
	.caps = &deinterlace_caps,
	.job_priv_size = sizeof(struct deinterlace_hwjob),
	.validate = deinterlace_be_validate,
	.precommit = deinterlace_be_precommit,
	.commit = deinterlace_be_commit,
	.kick = deinterlace_be_kick,
	.release_job = deinterlace_be_release_job,
	.reset = deinterlace_be_reset,
};

/*
 * probe's call: the block becomes an engine of the 2D core, which from here
 * owns the job slot, the runtime-PM reference and the watchdog around every job
 * submitted on it, and answers to it when one has to be reset. probe adds the
 * V4L2 client and publishes the engine after this, in that order, as ge2d's
 * platform driver does.
 */
int deinterlace_engine_setup(struct deinterlace_dev *dev)
{
	struct twod_engine *eng;

	eng = devm_twod_engine_create(dev->dev, DEINTERLACE_NAME,
				      &deinterlace_backend, dev);
	if (IS_ERR(eng))
		return PTR_ERR(eng);

	dev->eng = eng;

	return 0;
}

static int deinterlace_runtime_resume(struct device *device)
{
	struct deinterlace_dev *dev = dev_get_drvdata(device);
	int ret;

	ret = clk_set_rate_exclusive(dev->mod_clk, 300000000);
	if (ret) {
		dev_err(dev->dev, "Failed to set exclusive mod clock rate\n");

		return ret;
	}

	ret = reset_control_deassert(dev->rstc);
	if (ret) {
		dev_err(dev->dev, "Failed to apply reset\n");

		goto err_exclusive_rate;
	}

	ret = clk_prepare_enable(dev->bus_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable bus clock\n");

		goto err_rst;
	}

	ret = clk_prepare_enable(dev->mod_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable mod clock\n");

		goto err_bus_clk;
	}

	ret = clk_prepare_enable(dev->ram_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable ram clock\n");

		goto err_mod_clk;
	}

	/* The bus reset took the register values with it: the block holds its
	 * reset defaults, not what the last job wrote. */
	deinterlace_shadow_forget(dev);

	deinterlace_init(dev);

	return 0;

err_mod_clk:
	clk_disable_unprepare(dev->mod_clk);
err_bus_clk:
	clk_disable_unprepare(dev->bus_clk);
err_rst:
	reset_control_assert(dev->rstc);
err_exclusive_rate:
	clk_rate_exclusive_put(dev->mod_clk);

	return ret;
}

/*
 * Not static: remove() has to run the same suspend the runtime PM core would,
 * after it has switched runtime PM off -- see deinterlace_remove().
 */
int deinterlace_runtime_suspend(struct device *device)
{
	struct deinterlace_dev *dev = dev_get_drvdata(device);

	clk_disable_unprepare(dev->ram_clk);
	clk_disable_unprepare(dev->mod_clk);
	clk_disable_unprepare(dev->bus_clk);

	reset_control_assert(dev->rstc);

	clk_rate_exclusive_put(dev->mod_clk);

	return 0;
}

/*
 * System sleep: the 2D core drains the
 * engine and powers it down. The V4L2 client is a child device, so its own
 * suspend has paused the m2m device already.
 */
static int deinterlace_suspend(struct device *device)
{
	struct deinterlace_dev *dev = dev_get_drvdata(device);

	return twod_engine_suspend(dev->eng);
}

static int deinterlace_resume(struct device *device)
{
	struct deinterlace_dev *dev = dev_get_drvdata(device);

	return twod_engine_resume(dev->eng);
}

const struct dev_pm_ops deinterlace_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(deinterlace_suspend, deinterlace_resume)
	.runtime_resume		= deinterlace_runtime_resume,
	.runtime_suspend	= deinterlace_runtime_suspend,
};

/*
 * The hardware half is the platform driver: it asks for the block's clocks,
 * reset, registers and interrupt, makes the block an engine of the 2D core, and
 * adds the client device the V4L2 mem2mem module binds to. It registers no video
 * node and owns no v4l2_device -- those belong to the client, so unbinding and
 * rebinding the node is one module's work and does not touch the block.
 */
static int deinterlace_probe(struct platform_device *pdev)
{
	struct deinterlace_dev *dev;
	int irq, ret;

	dev = devm_kzalloc(&pdev->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->dev = &pdev->dev;
	platform_set_drvdata(pdev, dev);

	irq = platform_get_irq(pdev, 0);
	if (irq <= 0)
		return irq;

	ret = devm_request_irq(dev->dev, irq, deinterlace_irq,
			       0, dev_name(dev->dev), dev);
	if (ret) {
		dev_err(dev->dev, "Failed to request IRQ\n");

		return ret;
	}

	dev->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dev->base))
		return PTR_ERR(dev->base);

	dev->bus_clk = devm_clk_get(dev->dev, "bus");
	if (IS_ERR(dev->bus_clk)) {
		dev_err(dev->dev, "Failed to get bus clock\n");

		return PTR_ERR(dev->bus_clk);
	}

	dev->mod_clk = devm_clk_get(dev->dev, "mod");
	if (IS_ERR(dev->mod_clk)) {
		dev_err(dev->dev, "Failed to get mod clock\n");

		return PTR_ERR(dev->mod_clk);
	}

	dev->ram_clk = devm_clk_get(dev->dev, "ram");
	if (IS_ERR(dev->ram_clk)) {
		dev_err(dev->dev, "Failed to get ram clock\n");

		return PTR_ERR(dev->ram_clk);
	}

	dev->rstc = devm_reset_control_get(dev->dev, NULL);
	if (IS_ERR(dev->rstc)) {
		dev_err(dev->dev, "Failed to get reset control\n");

		return PTR_ERR(dev->rstc);
	}

	ret = deinterlace_engine_setup(dev);
	if (ret) {
		dev_err(dev->dev, "Failed to create the 2D engine\n");

		return ret;
	}

	/*
	 * The core turns this line off across every reset it makes and waits
	 * for a handler in flight, so an edge taken between the claim and the
	 * reset cannot end the job after it.
	 */
	twod_engine_set_irq(dev->eng, irq);

	/* runtime PM before the client exists: the engine is powered the moment
	 * a job can be submitted on it */
	pm_runtime_enable(dev->dev);

	/*
	 * The V4L2 mem2mem device is a client of the engine: an auxiliary device
	 * under this platform device, which the sun8i-di-v4l2 module binds to and
	 * registers the video node from.
	 */
	ret = twod_engine_add_client(dev->eng, "sun8i_di_v4l2");
	if (ret) {
		pm_runtime_disable(dev->dev);

		return ret;
	}

	ret = twod_engine_add_client(dev->eng, "drm");
	if (ret) {
		pm_runtime_disable(dev->dev);

		return ret;
	}

	/* in-kernel clients naming this device node bind from here */
	twod_engine_publish(dev->eng);

	return 0;
}

static void deinterlace_remove(struct platform_device *pdev)
{
	struct deinterlace_dev *dev = platform_get_drvdata(pdev);

	/*
	 * Runtime PM comes off before the block is stopped and before anything
	 * else comes down -- the shape the single-module landing carries as
	 * f40ba1b3ef7e5. It is not decoration: device_unbind_cleanup()
	 * (drivers/base/dd.c:608) clears the driver data at :615 and only then
	 * calls dev_pm_domain_detach() at :616, which can ask for one more
	 * runtime suspend; this block's callback is dev_get_drvdata() then
	 * clk_disable_unprepare(), and with the tail below the V4L2 teardown it
	 * measured faulting at deinterlace_runtime_suspend+0x8/0x5c reading
	 * 0x380. With disable_depth up, rpm_suspend() returns -EACCES
	 * (drivers/base/power/runtime.c:277-278) and never reaches the callback.
	 * pm_runtime_force_suspend() is the wrong call here: it disables runtime
	 * PM itself (runtime.c:2026) and its kernel-doc assumes an analogous
	 * force_resume (:2019) that a remove path never calls.
	 */
	pm_runtime_disable(&pdev->dev);
	if (!pm_runtime_status_suspended(&pdev->dev))
		deinterlace_runtime_suspend(&pdev->dev);
	pm_runtime_set_suspended(&pdev->dev);

	/*
	 * Then the engine: it stops taking jobs, its watchdog goes, a job still
	 * in its slot is ended with -EIO while this driver's ops and clocks are
	 * still there, and the V4L2 client's remove runs inside this call.
	 */
	twod_engine_shutdown(dev->eng);
}

static const struct of_device_id deinterlace_dt_match[] = {
	{ .compatible = "allwinner,sun8i-h3-deinterlace" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, deinterlace_dt_match);

static struct platform_driver deinterlace_driver = {
	.probe		= deinterlace_probe,
	.remove		= deinterlace_remove,
	.driver		= {
		.name		= DEINTERLACE_NAME,
		.of_match_table	= deinterlace_dt_match,
		.pm		= &deinterlace_pm_ops,
	},
};
module_platform_driver(deinterlace_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Jernej Skrabec <jernej.skrabec@siol.net>");
MODULE_DESCRIPTION("Allwinner Deinterlace driver -- the DI v1 engine");
