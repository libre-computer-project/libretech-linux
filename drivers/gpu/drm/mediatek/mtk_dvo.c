// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek DVO (display video output) driver.
 *
 * The DVO is the timing generator in front of the MT8189 eDP and DP
 * transmitters. Ported from the ChromeOS MT8189/MT8196 driver (chromeos-6.6
 * drivers/gpu/drm/mediatek/mtk_dvo.c) to the 6.18 bridge API, without its
 * seamless refresh-rate switching, MMDVFS/MMQoS hooks and MT8196 data.
 *
 * Copyright (c) 2024 MediaTek Inc.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/media-bus-format.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/types.h>

#include <video/videomode.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_encoder.h>
#include <drm/drm_of.h>

#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mtk_dvo_regs.h"

/* DVO input is 1T2P, output 1T4P */
#define MTK_DVO_INPUT_MODE		2
#define MTK_DVO_OUTPUT_MODE		4
/* 1 unit = 2 group data = 2 * 1T4P = 8P */
#define MTK_DISP_BUF_SRAM_UNIT_SIZE	8
#define MTK_DISP_LINE_BUF_DVO_US	40
#define MTK_DVO_EDP_MAX_CLK		297
#define MTK_DVO_MAX_HACTIVE		3840
#define TWAKE_UP			5
#define PREULTRA_HIGH_US		26
#define PREULTRA_LOW_US			25
#define ULTRA_HIGH_US			25
#define ULTRA_LOW_US			23
#define URGENT_HIGH_US			12
#define URGENT_LOW_US			11
/* Delay the DVO SOF to give the RDMA more time to prepare */
#define INT_SOF_DLY			0xf
/* consume-rate fixed point used by the buffer thresholds */
#define MTK_DVO_RATE_DIV		((u64)8 * 32 * 1000000)

enum mtk_dvo_out_color_format {
	MTK_DVO_COLOR_FORMAT_RGB,
	MTK_DVO_COLOR_FORMAT_YCBCR_422,
};

enum mtk_dvo_golden_setting_level {
	MTK_DVO_FHD_60FPS_1920 = 0,
	MTK_DVO_8K_30FPS,
	MTK_DVO_GSL_MAX,
};

struct mtk_dvo_gs_info {
	u32 dvo_buf_sodi_high;
	u32 dvo_buf_sodi_low;
};

static const struct mtk_dvo_gs_info mtk_dvo_gs[MTK_DVO_GSL_MAX] = {
	[MTK_DVO_FHD_60FPS_1920] = { 6880, 511 },
	[MTK_DVO_8K_30FPS] = { 5255, 3899 },
};

/**
 * struct mtk_dvo_conf - per-SoC DVO configuration
 * @cal_factor: TVDPLL to pixel clock factor for a mode clock (kHz), keeping
 *		the PLL in its valid range
 * @max_clock_khz: highest supported pixel clock
 * @output_fmts: supported output bus formats
 * @num_output_fmts: number of @output_fmts
 * @out_np_sel: DVO_OUTPUT_SET pixels-per-cycle selection
 * @dimension_mask: mask of the porch and sync-width fields
 * @hvsize_mask: mask of the size fields
 * @pixels_per_iter: pixels output per clock cycle
 * @is_dp: feeds the DP transmitter, which creates its own connector
 * @hfp_adjustment_for_bs: move the front porch into the back porch (DP)
 * @irq_en: request the frame-done / underflow interrupt
 */
struct mtk_dvo_conf {
	unsigned int (*cal_factor)(int clock);
	u32 max_clock_khz;
	const u32 *output_fmts;
	u32 num_output_fmts;
	u32 out_np_sel;
	u32 dimension_mask;
	u32 hvsize_mask;
	u32 pixels_per_iter;
	bool is_dp;
	bool hfp_adjustment_for_bs;
	bool irq_en;
};

struct mtk_dvo {
	struct drm_encoder encoder;
	struct drm_bridge bridge;
	struct drm_bridge *next_bridge;
	struct drm_connector *connector;
	void __iomem *regs;
	struct device *dev;
	struct device *mmsys_dev;
	struct clk *engine_clk;
	struct clk *pixel_clk;
	struct clk *tvd_clk;
	struct clk *hf_fdvo_clk;
	int irq;
	struct drm_display_mode mode;
	const struct mtk_dvo_conf *conf;
	enum mtk_dvo_out_color_format color_format;
	u32 output_fmt;
	int refcount;
	enum mtk_dvo_golden_setting_level gs_level;
};

struct mtk_dvo_sync_param {
	u32 sync_width;
	u32 front_porch;
	u32 back_porch;
};

static inline struct mtk_dvo *bridge_to_dvo(struct drm_bridge *b)
{
	return container_of(b, struct mtk_dvo, bridge);
}

static void mtk_dvo_mask(struct mtk_dvo *dvo, u32 offset, u32 val, u32 mask)
{
	u32 tmp = readl(dvo->regs + offset) & ~mask;

	tmp |= (val & mask);
	writel(tmp, dvo->regs + offset);
}

static void mtk_dvo_sw_reset(struct mtk_dvo *dvo, bool reset)
{
	mtk_dvo_mask(dvo, DVO_RET, reset ? SWRST : 0, SWRST);
}

static void mtk_dvo_enable(struct mtk_dvo *dvo)
{
	mtk_dvo_mask(dvo, DVO_EN, EN, EN);
}

static void mtk_dvo_disable(struct mtk_dvo *dvo)
{
	mtk_dvo_mask(dvo, DVO_EN, 0, EN);
}

static void mtk_dvo_irq_enable(struct mtk_dvo *dvo)
{
	mtk_dvo_mask(dvo, DVO_INTEN, INT_VDE_END_EN | UNDERFLOW_EN,
		     INT_VDE_END_EN | UNDERFLOW_EN);
}

static irqreturn_t mtk_dvo_irq_handler(int irq, void *dev_id)
{
	struct mtk_dvo *dvo = dev_id;
	u32 val;

	val = readl(dvo->regs + DVO_INTSTA);
	if (!val)
		return IRQ_NONE;

	writel(0x0, dvo->regs + DVO_INTSTA);

	if (val & INT_UNDERFLOW_STA)
		dev_err_ratelimited(dvo->dev, "frame underflow\n");

	return IRQ_HANDLED;
}

static void mtk_dvo_golden_setting(struct mtk_dvo *dvo)
{
	const struct mtk_dvo_gs_info *gs;

	if (dvo->mode.hdisplay == 1920 && dvo->mode.vdisplay == 1080)
		dvo->gs_level = MTK_DVO_FHD_60FPS_1920;
	else
		dvo->gs_level = MTK_DVO_8K_30FPS;

	gs = &mtk_dvo_gs[dvo->gs_level];
	writel(gs->dvo_buf_sodi_high, dvo->regs + DVO_BUF_SODI_HIGHT);
	writel(gs->dvo_buf_sodi_low, dvo->regs + DVO_BUF_SODI_LOW);
}

/* x * us / MTK_DVO_RATE_DIV, rounded up, for the remainder part of a rate */
static u64 mtk_dvo_rem_us(u64 rem, u32 us)
{
	return div64_u64(rem * us + MTK_DVO_RATE_DIV - 1, MTK_DVO_RATE_DIV);
}

/* Display-buffer thresholds, from the ChromeOS mtk_dvo_sodi_setting() */
static void mtk_dvo_sodi_setting(struct mtk_dvo *dvo, struct drm_display_mode *mode)
{
	u64 sram_div = (u64)32 * MTK_DISP_BUF_SRAM_UNIT_SIZE;
	u64 fill_rate, fill_rate_rem, consume_rate, consume_rate_rem;
	u64 data_rate, fifo_size, dvo_fifo_size, total_bit, total;
	u64 sodi_high, sodi_high_rem, sodi_low, tmp;
	u32 mmsys_clk;

	mmsys_clk = mode->clock / 1000;
	if (!mmsys_clk)
		mmsys_clk = 273;

	fill_rate = div64_u64_rem((u64)mmsys_clk * MTK_DVO_INPUT_MODE * 30,
				  sram_div, &fill_rate_rem);

	data_rate = (u64)mode->hdisplay * mode->vdisplay *
		    div64_u64((u64)mode->clock * 1000, (u64)mode->htotal * mode->vtotal);
	consume_rate = div64_u64_rem(data_rate * 30 * 5 / 4, MTK_DVO_RATE_DIV,
				     &consume_rate_rem);

	total_bit = (u64)MTK_DVO_EDP_MAX_CLK * MTK_DVO_OUTPUT_MODE * 30 *
		    MTK_DISP_LINE_BUF_DVO_US;
	fifo_size = div64_u64(total_bit, MTK_DISP_BUF_SRAM_UNIT_SIZE * 30);
	/* MSO mode adds three line buffers */
	dvo_fifo_size = fifo_size +
			(MTK_DVO_MAX_HACTIVE / MTK_DISP_BUF_SRAM_UNIT_SIZE) * 3;

	sodi_high_rem = fill_rate_rem * MTK_DVO_RATE_DIV;
	tmp = consume_rate_rem * sram_div;
	total = MTK_DVO_RATE_DIV * sram_div;
	if (sodi_high_rem < tmp) {
		fill_rate -= 1;
		sodi_high_rem = div64_u64((total + sodi_high_rem - tmp) * 32 * 6, total);
	} else {
		sodi_high_rem = div64_u64((sodi_high_rem - tmp) * 32 * 6, total);
	}

	sodi_high = div64_u64(dvo_fifo_size * 30 * 5 -
			      32 * 6 * (fill_rate - consume_rate) -
			      sodi_high_rem + (5 * 32 - 1), 5 * 32);
	sodi_low = consume_rate * (ULTRA_LOW_US + TWAKE_UP) +
		   mtk_dvo_rem_us(consume_rate_rem, ULTRA_LOW_US + TWAKE_UP);

	writel(sodi_high, dvo->regs + DVO_BUF_SODI_HIGHT);
	writel(sodi_low, dvo->regs + DVO_BUF_SODI_LOW);
	writel(consume_rate * PREULTRA_HIGH_US +
	       mtk_dvo_rem_us(consume_rate_rem, PREULTRA_HIGH_US),
	       dvo->regs + DVO_BUF_PREULTRA_HIGHT);
	writel(consume_rate * PREULTRA_LOW_US +
	       mtk_dvo_rem_us(consume_rate_rem, PREULTRA_LOW_US),
	       dvo->regs + DVO_BUF_PREULTRA_LOW);
	writel(consume_rate * ULTRA_HIGH_US +
	       mtk_dvo_rem_us(consume_rate_rem, ULTRA_HIGH_US),
	       dvo->regs + DVO_BUF_ULTRA_HIGHT);
	writel(consume_rate * ULTRA_LOW_US +
	       mtk_dvo_rem_us(consume_rate_rem, ULTRA_LOW_US),
	       dvo->regs + DVO_BUF_ULTRA_LOW);
	writel(consume_rate * URGENT_HIGH_US +
	       mtk_dvo_rem_us(consume_rate_rem, URGENT_HIGH_US),
	       dvo->regs + DVO_BUF_URGENT_HIGHT);
	writel(consume_rate * URGENT_LOW_US +
	       mtk_dvo_rem_us(consume_rate_rem, URGENT_LOW_US),
	       dvo->regs + DVO_BUF_URGENT_LOW);
}

static void mtk_dvo_config_hsync(struct mtk_dvo *dvo, struct mtk_dvo_sync_param *sync)
{
	u32 mask = dvo->conf->dimension_mask;

	mtk_dvo_mask(dvo, DVO_TGEN_H0, sync->sync_width << HSYNC, mask << HSYNC);
	mtk_dvo_mask(dvo, DVO_TGEN_H0, sync->front_porch << HFP, mask << HFP);
	mtk_dvo_mask(dvo, DVO_TGEN_H1, (sync->back_porch + sync->sync_width) << HSYNC2ACT,
		     mask << HSYNC2ACT);
}

static void mtk_dvo_config_vsync(struct mtk_dvo *dvo, struct mtk_dvo_sync_param *sync)
{
	u32 mask = dvo->conf->dimension_mask;

	mtk_dvo_mask(dvo, DVO_TGEN_V0, sync->sync_width << VSYNC, mask << VSYNC);
	mtk_dvo_mask(dvo, DVO_TGEN_V0, sync->front_porch << VFP, mask << VFP);
	mtk_dvo_mask(dvo, DVO_TGEN_V1, (sync->back_porch + sync->sync_width) << VSYNC2ACT,
		     mask << VSYNC2ACT);
	mtk_dvo_mask(dvo, DVO_MUTEX_VSYNC_SET, INT_SOF_DLY << INT_SOF_DLY_SHIFT,
		     INT_SOF_DLY_MASK);
}

static void mtk_dvo_config_fb_size(struct mtk_dvo *dvo, u32 width, u32 height)
{
	u32 mask = dvo->conf->hvsize_mask;

	mtk_dvo_mask(dvo, DVO_SRC_SIZE, width << SRC_HSIZE, mask << SRC_HSIZE);
	mtk_dvo_mask(dvo, DVO_SRC_SIZE, height << SRC_VSIZE, mask << SRC_VSIZE);
	mtk_dvo_mask(dvo, DVO_PIC_SIZE, width << PIC_HSIZE, mask << PIC_HSIZE);
	mtk_dvo_mask(dvo, DVO_PIC_SIZE, height << PIC_VSIZE, mask << PIC_VSIZE);
	mtk_dvo_mask(dvo, DVO_TGEN_H1,
		     DIV_ROUND_UP(width, dvo->conf->pixels_per_iter) << HACT,
		     mask << HACT);
	mtk_dvo_mask(dvo, DVO_TGEN_V1, height << VACT, mask << VACT);
}

static void mtk_dvo_config_color_format(struct mtk_dvo *dvo)
{
	if (dvo->color_format == MTK_DVO_COLOR_FORMAT_YCBCR_422) {
		mtk_dvo_mask(dvo, DVO_YUV422_SET, DVO_YUV422_EN | DVO_CRYCB_MAP,
			     DVO_YUV422_EN | DVO_CRYCB_MAP);
		mtk_dvo_mask(dvo, DVO_MATRIX_SET, 0x2 << 4, DVO_INT_MTX_SEL_MASK);
		mtk_dvo_mask(dvo, DVO_MATRIX_SET, DVO_CSC_EN, DVO_CSC_EN);
	} else {
		mtk_dvo_mask(dvo, DVO_MATRIX_SET, 0, DVO_INT_MTX_SEL_MASK | DVO_CSC_EN);
		mtk_dvo_mask(dvo, DVO_YUV422_SET, 0, DVO_YUV422_EN | DVO_CRYCB_MAP);
	}
}

static void mtk_dvo_power_off(struct mtk_dvo *dvo)
{
	if (WARN_ON(dvo->refcount == 0))
		return;

	if (--dvo->refcount != 0)
		return;

	mtk_dvo_disable(dvo);
	clk_disable_unprepare(dvo->engine_clk);
	clk_disable_unprepare(dvo->tvd_clk);
	clk_disable_unprepare(dvo->hf_fdvo_clk);
}

static int mtk_dvo_power_on(struct mtk_dvo *dvo)
{
	int ret;

	if (++dvo->refcount != 1)
		return 0;

	ret = clk_prepare_enable(dvo->hf_fdvo_clk);
	if (ret) {
		dev_err(dvo->dev, "Failed to enable hf_fdvo clock: %d\n", ret);
		goto err_refcount;
	}

	ret = clk_prepare_enable(dvo->tvd_clk);
	if (ret) {
		dev_err(dvo->dev, "Failed to enable tvd clock: %d\n", ret);
		goto err_hf_fdvo;
	}

	ret = clk_prepare_enable(dvo->engine_clk);
	if (ret) {
		dev_err(dvo->dev, "Failed to enable engine clock: %d\n", ret);
		goto err_tvd;
	}

	return 0;

err_tvd:
	clk_disable_unprepare(dvo->tvd_clk);
err_hf_fdvo:
	clk_disable_unprepare(dvo->hf_fdvo_clk);
err_refcount:
	dvo->refcount--;
	return ret;
}

static void mtk_dvo_set_display_mode(struct mtk_dvo *dvo, struct drm_display_mode *mode)
{
	unsigned int ppi = dvo->conf->pixels_per_iter;
	struct mtk_dvo_sync_param hsync = { 0 }, vsync = { 0 };
	struct videomode vm = { 0 };
	unsigned long pll_rate;
	unsigned int factor;

	/* keep the TVDPLL in its valid range */
	factor = dvo->conf->cal_factor(mode->clock);
	drm_display_mode_to_videomode(mode, &vm);
	if (vm.hactive % 4)
		vm.pixelclock = (vm.hsync_len + vm.hback_porch + vm.hfront_porch +
				 round_up(vm.hactive, 4)) *
				(vm.vsync_len + vm.vback_porch + vm.vfront_porch +
				 vm.vactive) * drm_mode_vrefresh(mode);
	pll_rate = vm.pixelclock * factor;

	clk_set_rate(dvo->tvd_clk, pll_rate);
	pll_rate = clk_get_rate(dvo->tvd_clk);

	/* the DVO outputs pixels_per_iter pixels per clock */
	vm.pixelclock = pll_rate / factor / ppi;
	clk_set_rate(dvo->pixel_clk, vm.pixelclock);
	vm.pixelclock = clk_get_rate(dvo->pixel_clk);
	dev_dbg(dvo->dev, "PLL %lu Hz, pixel clock %lu Hz\n", pll_rate, vm.pixelclock);

	hsync.sync_width = vm.hsync_len / ppi;
	hsync.back_porch = vm.hback_porch / ppi;
	hsync.front_porch = vm.hfront_porch / ppi;
	if (dvo->conf->hfp_adjustment_for_bs) {
		/* move the front porch into the back porch so DP sends BS */
		hsync.back_porch += hsync.front_porch;
		hsync.front_porch = 0;
	}

	vsync.sync_width = vm.vsync_len;
	vsync.back_porch = vm.vback_porch;
	vsync.front_porch = vm.vfront_porch;

	mtk_dvo_sw_reset(dvo, true);
	mtk_dvo_irq_enable(dvo);
	mtk_dvo_config_hsync(dvo, &hsync);
	mtk_dvo_config_vsync(dvo, &vsync);
	mtk_dvo_mask(dvo, DVO_CON, (vm.flags & DISPLAY_FLAGS_INTERLACED) ? INTL_EN : 0,
		     INTL_EN);
	if (vm.flags & DISPLAY_FLAGS_INTERLACED)
		mtk_dvo_config_fb_size(dvo, vm.hactive, vm.vactive >> 1);
	else
		mtk_dvo_config_fb_size(dvo, vm.hactive, vm.vactive);
	mtk_dvo_config_color_format(dvo);

	/* info queue starts immediately, display buffer on */
	mtk_dvo_mask(dvo, DVO_TGEN_INFOQ_LATENCY, 0,
		     INFOQ_START_LATENCY_MASK | INFOQ_END_LATENCY_MASK);
	mtk_dvo_mask(dvo, DVO_BUF_CON0, DISP_BUF_EN | FIFO_UNDERFLOW_DONE_BLOCK,
		     DISP_BUF_EN | FIFO_UNDERFLOW_DONE_BLOCK);

	if (!dvo->conf->is_dp) {
		mtk_dvo_mask(dvo, DVO_TGEN_V_LAST_TRAILING_BLANK, 0x20,
			     V_LAST_TRAILING_BLANK_MASK);
		mtk_dvo_mask(dvo, DVO_TGEN_OUTPUT_DELAY_LINE, 0x20, EXT_TG_DLY_LINE_MASK);
		mtk_dvo_golden_setting(dvo);
		mtk_dvo_sodi_setting(dvo, mode);
	}

	/* registers take effect on the next frame, committed now */
	mtk_dvo_mask(dvo, DVO_SHADOW_CTRL, 0, BYPASS_SHADOW);
	mtk_dvo_mask(dvo, DVO_SHADOW_CTRL, FORCE_COMMIT, FORCE_COMMIT);

	if (dvo->conf->out_np_sel)
		mtk_dvo_mask(dvo, DVO_OUTPUT_SET, dvo->conf->out_np_sel, OUT_NP_SEL);

	mtk_dvo_sw_reset(dvo, false);
}

static u32 *mtk_dvo_bridge_atomic_get_output_bus_fmts(struct drm_bridge *bridge,
						      struct drm_bridge_state *bridge_state,
						      struct drm_crtc_state *crtc_state,
						      struct drm_connector_state *conn_state,
						      unsigned int *num_output_fmts)
{
	struct mtk_dvo *dvo = bridge_to_dvo(bridge);
	u32 *output_fmts;

	*num_output_fmts = 0;
	output_fmts = kmemdup_array(dvo->conf->output_fmts, dvo->conf->num_output_fmts,
				    sizeof(*output_fmts), GFP_KERNEL);
	if (!output_fmts)
		return NULL;

	*num_output_fmts = dvo->conf->num_output_fmts;
	return output_fmts;
}

static u32 *mtk_dvo_bridge_atomic_get_input_bus_fmts(struct drm_bridge *bridge,
						     struct drm_bridge_state *bridge_state,
						     struct drm_crtc_state *crtc_state,
						     struct drm_connector_state *conn_state,
						     u32 output_fmt,
						     unsigned int *num_input_fmts)
{
	u32 *input_fmts;

	*num_input_fmts = 0;
	input_fmts = kcalloc(1, sizeof(*input_fmts), GFP_KERNEL);
	if (!input_fmts)
		return NULL;

	*num_input_fmts = 1;
	input_fmts[0] = MEDIA_BUS_FMT_RGB888_1X24;
	return input_fmts;
}

static int mtk_dvo_bridge_atomic_check(struct drm_bridge *bridge,
				       struct drm_bridge_state *bridge_state,
				       struct drm_crtc_state *crtc_state,
				       struct drm_connector_state *conn_state)
{
	struct mtk_dvo *dvo = bridge_to_dvo(bridge);
	u32 out_bus_format = bridge_state->output_bus_cfg.format;

	if (out_bus_format == MEDIA_BUS_FMT_FIXED)
		out_bus_format = dvo->conf->output_fmts[0];

	dvo->output_fmt = out_bus_format;
	dvo->color_format = out_bus_format == MEDIA_BUS_FMT_YUYV8_1X16 ?
			    MTK_DVO_COLOR_FORMAT_YCBCR_422 : MTK_DVO_COLOR_FORMAT_RGB;
	return 0;
}

static int mtk_dvo_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	struct mtk_dvo *dvo = bridge_to_dvo(bridge);

	return drm_bridge_attach(encoder, dvo->next_bridge, &dvo->bridge, flags);
}

static void mtk_dvo_bridge_mode_set(struct drm_bridge *bridge,
				    const struct drm_display_mode *mode,
				    const struct drm_display_mode *adjusted_mode)
{
	struct mtk_dvo *dvo = bridge_to_dvo(bridge);

	drm_mode_copy(&dvo->mode, adjusted_mode);
}

static void mtk_dvo_bridge_disable(struct drm_bridge *bridge,
				   struct drm_atomic_commit *commit)
{
	mtk_dvo_power_off(bridge_to_dvo(bridge));
}

static void mtk_dvo_bridge_enable(struct drm_bridge *bridge,
				  struct drm_atomic_commit *commit)
{
	struct mtk_dvo *dvo = bridge_to_dvo(bridge);

	if (mtk_dvo_power_on(dvo))
		return;
	mtk_dvo_set_display_mode(dvo, &dvo->mode);
	mtk_dvo_enable(dvo);
}

static enum drm_mode_status
mtk_dvo_bridge_mode_valid(struct drm_bridge *bridge,
			  const struct drm_display_info *info,
			  const struct drm_display_mode *mode)
{
	struct mtk_dvo *dvo = bridge_to_dvo(bridge);

	if (mode->clock > dvo->conf->max_clock_khz)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static const struct drm_bridge_funcs mtk_dvo_bridge_funcs = {
	.attach = mtk_dvo_bridge_attach,
	.mode_set = mtk_dvo_bridge_mode_set,
	.mode_valid = mtk_dvo_bridge_mode_valid,
	.atomic_disable = mtk_dvo_bridge_disable,
	.atomic_enable = mtk_dvo_bridge_enable,
	.atomic_check = mtk_dvo_bridge_atomic_check,
	.atomic_get_output_bus_fmts = mtk_dvo_bridge_atomic_get_output_bus_fmts,
	.atomic_get_input_bus_fmts = mtk_dvo_bridge_atomic_get_input_bus_fmts,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
};

static const struct drm_encoder_funcs mtk_dvo_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

void mtk_dvo_start(struct device *dev)
{
	mtk_dvo_power_on(dev_get_drvdata(dev));
}

void mtk_dvo_stop(struct device *dev)
{
	mtk_dvo_power_off(dev_get_drvdata(dev));
}

unsigned int mtk_dvo_encoder_index(struct device *dev)
{
	struct mtk_dvo *dvo = dev_get_drvdata(dev);

	return drm_encoder_index(&dvo->encoder);
}

static int mtk_dvo_bind(struct device *dev, struct device *master, void *data)
{
	struct mtk_dvo *dvo = dev_get_drvdata(dev);
	struct drm_device *drm_dev = data;
	struct mtk_drm_private *priv = drm_dev->dev_private;
	int ret;

	dvo->mmsys_dev = priv->mmsys_dev;
	ret = drm_encoder_init(drm_dev, &dvo->encoder, &mtk_dvo_encoder_funcs,
			       DRM_MODE_ENCODER_TMDS, NULL);
	if (ret) {
		dev_err(dev, "Failed to initialize encoder: %d\n", ret);
		return ret;
	}

	ret = mtk_find_possible_crtcs(drm_dev, dvo->dev);
	if (ret < 0)
		goto err_cleanup;
	dvo->encoder.possible_crtcs = ret;

	/* the DP transmitter creates its own connector */
	ret = drm_bridge_attach(&dvo->encoder, &dvo->bridge, NULL,
				dvo->conf->is_dp ? 0 : DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		goto err_cleanup;

	if (!dvo->conf->is_dp) {
		dvo->connector = drm_bridge_connector_init(drm_dev, &dvo->encoder);
		if (IS_ERR(dvo->connector)) {
			dev_err(dev, "Unable to create bridge connector\n");
			ret = PTR_ERR(dvo->connector);
			goto err_cleanup;
		}
	}

	return 0;

err_cleanup:
	drm_encoder_cleanup(&dvo->encoder);
	return ret;
}

static void mtk_dvo_unbind(struct device *dev, struct device *master, void *data)
{
	struct mtk_dvo *dvo = dev_get_drvdata(dev);

	drm_encoder_cleanup(&dvo->encoder);
}

static const struct component_ops mtk_dvo_component_ops = {
	.bind = mtk_dvo_bind,
	.unbind = mtk_dvo_unbind,
};

static unsigned int mt8189_calculate_factor(int clock)
{
	if (clock < 70000)
		return 4;
	else if (clock < 200000)
		return 2;
	else
		return 1;
}

static const u32 mt8189_output_fmts[] = {
	MEDIA_BUS_FMT_RGB888_1X24,
	MEDIA_BUS_FMT_YUYV8_1X16,
};

static const struct mtk_dvo_conf mt8189_edp_conf = {
	.cal_factor = mt8189_calculate_factor,
	.out_np_sel = 0x2,
	.max_clock_khz = 640000,
	.output_fmts = mt8189_output_fmts,
	.num_output_fmts = ARRAY_SIZE(mt8189_output_fmts),
	.pixels_per_iter = 4,
	.dimension_mask = HFP_MASK,
	.hvsize_mask = PIC_HSIZE_MASK,
};

/* MT8196 eDP DVO: the MT8189 one with a 600 MHz limit (ChromeOS mt8196_conf) */
static const struct mtk_dvo_conf mt8196_edp_conf = {
	.cal_factor = mt8189_calculate_factor,
	.out_np_sel = 0x2,
	.max_clock_khz = 600000,
	.output_fmts = mt8189_output_fmts,
	.num_output_fmts = ARRAY_SIZE(mt8189_output_fmts),
	.pixels_per_iter = 4,
	.dimension_mask = HFP_MASK,
	.hvsize_mask = PIC_HSIZE_MASK,
};

static const struct mtk_dvo_conf mt8189_dp_conf = {
	.cal_factor = mt8189_calculate_factor,
	.out_np_sel = 0x2,
	.max_clock_khz = 640000,
	.output_fmts = mt8189_output_fmts,
	.num_output_fmts = ARRAY_SIZE(mt8189_output_fmts),
	.pixels_per_iter = 4,
	.dimension_mask = HFP_MASK,
	.hvsize_mask = PIC_HSIZE_MASK,
	.is_dp = true,
	.hfp_adjustment_for_bs = true,
};

static int mtk_dvo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *endpoint, *port;
	struct mtk_dvo *dvo;
	int ret;

	dvo = devm_drm_bridge_alloc(dev, struct mtk_dvo, bridge, &mtk_dvo_bridge_funcs);
	if (IS_ERR(dvo))
		return PTR_ERR(dvo);

	dvo->dev = dev;
	dvo->conf = of_device_get_match_data(dev);
	dvo->output_fmt = MEDIA_BUS_FMT_RGB888_1X24;

	dvo->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dvo->regs))
		return dev_err_probe(dev, PTR_ERR(dvo->regs), "Failed to ioremap registers\n");

	dvo->engine_clk = devm_clk_get(dev, "engine");
	if (IS_ERR(dvo->engine_clk))
		return dev_err_probe(dev, PTR_ERR(dvo->engine_clk), "Failed to get engine clock\n");

	dvo->pixel_clk = devm_clk_get(dev, "pixel");
	if (IS_ERR(dvo->pixel_clk))
		return dev_err_probe(dev, PTR_ERR(dvo->pixel_clk), "Failed to get pixel clock\n");

	dvo->tvd_clk = devm_clk_get(dev, "pll");
	if (IS_ERR(dvo->tvd_clk))
		return dev_err_probe(dev, PTR_ERR(dvo->tvd_clk), "Failed to get pll clock\n");

	dvo->hf_fdvo_clk = devm_clk_get(dev, "hf_fdvo_clk");
	if (IS_ERR(dvo->hf_fdvo_clk))
		return dev_err_probe(dev, PTR_ERR(dvo->hf_fdvo_clk),
				     "Failed to get hf_fdvo clock\n");

	dvo->irq = platform_get_irq(pdev, 0);
	if (dvo->irq < 0)
		return dvo->irq;

	if (dvo->conf->irq_en) {
		ret = devm_request_irq(dev, dvo->irq, mtk_dvo_irq_handler,
				       IRQF_TRIGGER_NONE, dev_name(dev), dvo);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to request irq %d\n", dvo->irq);
	}

	platform_set_drvdata(pdev, dvo);

	if (!dvo->conf->is_dp) {
		dvo->next_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
		if (IS_ERR(dvo->next_bridge))
			return dev_err_probe(dev, PTR_ERR(dvo->next_bridge),
					     "Failed to get next bridge\n");
	} else {
		/* the DP transmitter registers one bridge per input port */
		endpoint = of_graph_get_endpoint_by_regs(dev->of_node, 0, 0);
		if (!endpoint)
			return dev_err_probe(dev, -ENODEV, "Failed to find endpoint\n");

		port = of_graph_get_remote_port(endpoint);
		of_node_put(endpoint);
		if (!port)
			return dev_err_probe(dev, -ENODEV, "Failed to find remote port\n");

		/*
		 * Hold a reference: bridge.next_bridge is put when this bridge
		 * is freed, so the DP bridge cannot go away under it.
		 */
		dvo->bridge.next_bridge = of_drm_find_and_get_bridge(port);
		of_node_put(port);
		if (!dvo->bridge.next_bridge)
			return dev_err_probe(dev, -EPROBE_DEFER, "Failed to find next bridge\n");
		dvo->next_bridge = dvo->bridge.next_bridge;
	}

	dvo->bridge.of_node = dev->of_node;
	dvo->bridge.type = DRM_MODE_CONNECTOR_DPI;

	ret = devm_drm_bridge_add(dev, &dvo->bridge);
	if (ret)
		return ret;

	ret = component_add(dev, &mtk_dvo_component_ops);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add component\n");

	return 0;
}

static void mtk_dvo_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_dvo_component_ops);
}

static const struct of_device_id mtk_dvo_of_ids[] = {
	{ .compatible = "mediatek,mt8189-dp-dvo", .data = &mt8189_dp_conf },
	{ .compatible = "mediatek,mt8189-edp-dvo", .data = &mt8189_edp_conf },
	{ .compatible = "mediatek,mt8196-edp-dvo", .data = &mt8196_edp_conf },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_dvo_of_ids);

struct platform_driver mtk_dvo_driver = {
	.probe = mtk_dvo_probe,
	.remove = mtk_dvo_remove,
	.driver = {
		.name = "mediatek-dvo",
		.of_match_table = mtk_dvo_of_ids,
	},
};
