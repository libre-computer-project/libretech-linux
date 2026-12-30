// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8196 DP_INTF: the timing generator in front of the DP
 * transmitter of the second display path.
 *
 * Trimmed from the ChromeOS driver (chromeos-6.6
 * drivers/gpu/drm/mediatek/mtk_dpi_v2.c, Jie Qiu, MediaTek) to one SoC,
 * progressive RGB888 output, without DSC, interlace, 3D and the DPI pin
 * modes.
 *
 * A missing or failing DP must not hold up the DRM device, whose other
 * CRTC drives the internal panel: once probed, this component always binds
 * (see mtk_dp_intf_bind()), and the probe waits for the DP transmitter's
 * bridge only until the deferred-probe timeout.
 *
 * Copyright (c) 2014 MediaTek Inc.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/media-bus-format.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/types.h>

#include <video/videomode.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>

#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"

/* registers, from ChromeOS mtk_dpi_regs_v2.h */
#define DPI_EN				0x00
#define EN				BIT(0)
#define DPI_RET				0x04
#define RST				BIT(0)
#define DPI_CON				0x10
#define INTL_EN				BIT(2)
#define TDFP_EN				BIT(3)
#define DPI_OUTPUT_SETTING		0x14
#define CH_SWAP_MASK			GENMASK(3, 1)	/* DPINTF_CH_SWAP = 1 */
#define HSYNC_POL			BIT(13)
#define VSYNC_POL			BIT(14)
#define OUT_BIT_MASK			GENMASK(19, 18)
#define DPI_SIZE			0x18
#define HSIZE_MASK			GENMASK(15, 0)
#define VSIZE_MASK			GENMASK(31, 16)
#define DPI_TGEN_HWIDTH			0x20
#define HPW_MASK			GENMASK(15, 0)
#define DPI_TGEN_HPORCH			0x24
#define HBP_MASK			GENMASK(15, 0)
#define HFP_MASK			GENMASK(31, 16)
#define DPI_TGEN_VWIDTH			0x28
#define DPI_TGEN_VPORCH			0x2c
#define VSYNC_WIDTH_MASK		GENMASK(15, 0)
#define VSYNC_HALF_LINE			BIT(16)
#define VSYNC_BACK_PORCH_MASK		GENMASK(15, 0)
#define VSYNC_FRONT_PORCH_MASK		GENMASK(31, 16)
#define DPI_YUV				0x54
#define DPI_YUV_EN			BIT(0)
#define DPI_YUV422_EN			BIT(2)
#define DPI_TGEN_VWIDTH_LEVEN		0x68
#define DPI_TGEN_VPORCH_LEVEN		0x6c
#define DPI_TGEN_VWIDTH_RODD		0x70
#define DPI_TGEN_VPORCH_RODD		0x74
#define DPI_TGEN_VWIDTH_REVEN		0x78
#define DPI_TGEN_VPORCH_REVEN		0x7c
#define DPI_Y_LIMIT			0x98
#define DPI_C_LIMIT			0x9c
#define LIMIT_BOT_MASK			GENMASK(11, 0)
#define LIMIT_TOP_MASK			GENMASK(27, 16)
#define DPI_BUF_CON0			0x210
#define BUF_EN				BIT(0)
#define BUF_FIFO_UNDERFLOW_DONT_BLOCK	BIT(4)
#define DPI_BUF_RW_TIMES		0x220
#define DPI_BUF_SODI_HIGH		0x224
#define DPI_BUF_SODI_LOW		0x228
#define DPI_CONFIG_1TNP			0x250
#define DPI_CONFIG_1TNP_MASK		GENMASK(3, 0)
#define DPI_CONFIG_1T2P			BIT(1)

/* ChromeOS mt8196_dpintf_conf and mtk_dpi_set_golden_setting_v2() */
#define MTK_DP_INTF_MAX_CLOCK_KHZ	600000
#define MTK_DP_INTF_PIXELS_PER_ITER	4
#define MTK_DP_INTF_SODI_HIGH		5255
#define MTK_DP_INTF_SODI_LOW		3899
/* the timing generator needs three frames to settle after enable */
#define MTK_DP_INTF_SETTLE_FRAMES	3

/* the dp0 mux parents, by the log2 of their divider */
enum mtk_dp_intf_pll_div {
	MTK_DP_INTF_PLL_D4 = 2,
	MTK_DP_INTF_PLL_D8 = 3,
	MTK_DP_INTF_PLL_D16 = 4,
};

struct mtk_dp_intf {
	struct drm_encoder encoder;
	bool encoder_ready;
	struct drm_bridge bridge;
	struct drm_connector *connector;
	struct device *dev;
	void __iomem *regs;
	struct clk *engine_clk;		/* CLK_MM1_DISP_DP_INTF0 */
	struct clk *mod_clk;		/* CLK_MM1_MOD4 */
	struct clk *mux_clk;		/* topckgen2 dp0 */
	struct clk *pll_div_clk[MTK_DP_INTF_PLL_D16 + 1];
	struct clk *pll_clk;		/* TVDPLL1 */
	struct clk *ref_clk;		/* 26 MHz, dp0's parent while DP_INTF is off */
	/* resources failed: bind but never drive the hardware */
	bool broken;
	struct drm_display_mode mode;
	/*
	 * Two users hold the power: the CRTC (start/stop) and the bridge
	 * (enable/disable). Each holds it only if its power-on succeeded, so
	 * that a failed power-on is never followed by an unbalanced off.
	 */
	struct mutex power_lock;
	bool crtc_holds, bridge_holds;
	int refcount;
};

static inline struct mtk_dp_intf *bridge_to_dp_intf(struct drm_bridge *b)
{
	return container_of(b, struct mtk_dp_intf, bridge);
}

static void mtk_dp_intf_mask(struct mtk_dp_intf *dpi, u32 offset, u32 val, u32 mask)
{
	u32 tmp = readl(dpi->regs + offset) & ~mask;

	writel(tmp | (val & mask), dpi->regs + offset);
}

static void mtk_dp_intf_power_off(struct mtk_dp_intf *dpi, bool *holds)
{
	int ret;

	guard(mutex)(&dpi->power_lock);

	if (!*holds)
		return;
	*holds = false;

	if (WARN_ON(dpi->refcount == 0) || --dpi->refcount)
		return;

	mtk_dp_intf_mask(dpi, DPI_EN, 0, EN);
	/*
	 * dp0 has a second user: the DP-TX keeps it enabled at 26 MHz for HPD
	 * and AUX. Hand it back to the reference before letting go of the PLL,
	 * or TVDPLL1 stays on behind dp0 until reboot.
	 */
	ret = clk_set_parent(dpi->mux_clk, dpi->ref_clk);
	if (ret)
		dev_err(dpi->dev, "Failed to return dp0 to the reference: %d\n", ret);
	clk_disable_unprepare(dpi->mux_clk);
	clk_disable_unprepare(dpi->pll_clk);
	clk_disable_unprepare(dpi->mod_clk);
	clk_disable_unprepare(dpi->engine_clk);
	pm_runtime_put(dpi->dev);
}

static int mtk_dp_intf_power_on(struct mtk_dp_intf *dpi, bool *holds)
{
	int ret;

	if (dpi->broken)
		return -ENODEV;

	guard(mutex)(&dpi->power_lock);

	if (*holds)
		return 0;

	if (dpi->refcount++) {
		*holds = true;
		return 0;
	}

	ret = pm_runtime_resume_and_get(dpi->dev);
	if (ret)
		goto err_refcount;

	/* the ChromeOS mtk_dpi_power_on_v2() order */
	ret = clk_prepare_enable(dpi->engine_clk);
	if (ret)
		goto err_pm;
	ret = clk_prepare_enable(dpi->mod_clk);
	if (ret)
		goto err_engine;
	ret = clk_prepare_enable(dpi->pll_clk);
	if (ret)
		goto err_mod;
	ret = clk_prepare_enable(dpi->mux_clk);
	if (ret)
		goto err_pll;

	*holds = true;
	return 0;

err_pll:
	clk_disable_unprepare(dpi->pll_clk);
err_mod:
	clk_disable_unprepare(dpi->mod_clk);
err_engine:
	clk_disable_unprepare(dpi->engine_clk);
err_pm:
	pm_runtime_put(dpi->dev);
err_refcount:
	dpi->refcount--;
	dev_err(dpi->dev, "Failed to power on: %d\n", ret);
	return ret;
}

/*
 * The pixel clock: TVDPLL1 / 4, 8 or 16 through the dp0 mux, one clock per
 * four pixels (ChromeOS mtk_dpi_set_display_mode_v2()).
 */
static void mtk_dp_intf_set_clock(struct mtk_dp_intf *dpi, unsigned long pixelclock)
{
	enum mtk_dp_intf_pll_div div;
	int ret;

	if (pixelclock < 70000000)
		div = MTK_DP_INTF_PLL_D16;
	else if (pixelclock < 200000000)
		div = MTK_DP_INTF_PLL_D8;
	else
		div = MTK_DP_INTF_PLL_D4;

	ret = clk_set_rate(dpi->pll_clk, (pixelclock << div) / MTK_DP_INTF_PIXELS_PER_ITER);
	if (ret)
		dev_err(dpi->dev, "Failed to set the PLL rate: %d\n", ret);

	ret = clk_set_parent(dpi->mux_clk, dpi->pll_div_clk[div]);
	if (ret)
		dev_err(dpi->dev, "Failed to set the dp0 parent: %d\n", ret);

	dev_dbg(dpi->dev, "pixel %lu Hz: PLL %lu Hz, dp0 %lu Hz\n", pixelclock,
		clk_get_rate(dpi->pll_clk), clk_get_rate(dpi->mux_clk));
}

static void mtk_dp_intf_set_display_mode(struct mtk_dp_intf *dpi,
					 const struct drm_display_mode *mode)
{
	unsigned int ppi = MTK_DP_INTF_PIXELS_PER_ITER;
	u32 hpw, hbp, hfp, limit_bot, limit_top, rw_times;
	struct videomode vm = { 0 };

	drm_display_mode_to_videomode(mode, &vm);
	mtk_dp_intf_set_clock(dpi, vm.pixelclock);

	/* horizontal timing in clocks of four pixels, at least one */
	hpw = max(vm.hsync_len / ppi, 1U);
	hbp = max(vm.hback_porch / ppi, 1U);
	hfp = max(vm.hfront_porch / ppi, 1U);
	/* keep a one-clock front porch, so that the DP TX sends its BS symbol */
	hbp += hfp - 1;
	hfp = 1;

	if (drm_default_rgb_quant_range(mode) == HDMI_QUANTIZATION_RANGE_LIMITED) {
		limit_bot = 0x10;
		limit_top = 0xfe0;
	} else {
		limit_bot = 0;
		limit_top = 0xfff;
	}

	rw_times = DIV_ROUND_UP(vm.hactive, 4) * vm.vactive;

	mtk_dp_intf_mask(dpi, DPI_RET, RST, RST);

	/* the hardware wants positive syncs whatever the mode says */
	mtk_dp_intf_mask(dpi, DPI_OUTPUT_SETTING, 0, HSYNC_POL | VSYNC_POL);

	writel(MTK_DP_INTF_SODI_HIGH, dpi->regs + DPI_BUF_SODI_HIGH);
	writel(MTK_DP_INTF_SODI_LOW, dpi->regs + DPI_BUF_SODI_LOW);
	writel(rw_times, dpi->regs + DPI_BUF_RW_TIMES);
	mtk_dp_intf_mask(dpi, DPI_BUF_CON0, BUF_EN | BUF_FIFO_UNDERFLOW_DONT_BLOCK,
			 BUF_EN | BUF_FIFO_UNDERFLOW_DONT_BLOCK);

	mtk_dp_intf_mask(dpi, DPI_TGEN_HWIDTH, hpw, HPW_MASK);
	mtk_dp_intf_mask(dpi, DPI_TGEN_HPORCH, hbp, HBP_MASK);
	mtk_dp_intf_mask(dpi, DPI_TGEN_HPORCH, hfp << 16, HFP_MASK);

	mtk_dp_intf_mask(dpi, DPI_TGEN_VWIDTH, vm.vsync_len,
			 VSYNC_WIDTH_MASK | VSYNC_HALF_LINE);
	mtk_dp_intf_mask(dpi, DPI_TGEN_VPORCH, vm.vback_porch | vm.vfront_porch << 16,
			 VSYNC_BACK_PORCH_MASK | VSYNC_FRONT_PORCH_MASK);
	/* the other fields of an interlaced or 3D frame: unused */
	writel(0, dpi->regs + DPI_TGEN_VWIDTH_LEVEN);
	writel(0, dpi->regs + DPI_TGEN_VPORCH_LEVEN);
	writel(0, dpi->regs + DPI_TGEN_VWIDTH_RODD);
	writel(0, dpi->regs + DPI_TGEN_VPORCH_RODD);
	writel(0, dpi->regs + DPI_TGEN_VWIDTH_REVEN);
	writel(0, dpi->regs + DPI_TGEN_VPORCH_REVEN);
	mtk_dp_intf_mask(dpi, DPI_CON, 0, INTL_EN | TDFP_EN);

	mtk_dp_intf_mask(dpi, DPI_SIZE, vm.hactive | vm.vactive << 16,
			 HSIZE_MASK | VSIZE_MASK);

	mtk_dp_intf_mask(dpi, DPI_Y_LIMIT, limit_bot | limit_top << 16,
			 LIMIT_BOT_MASK | LIMIT_TOP_MASK);
	mtk_dp_intf_mask(dpi, DPI_C_LIMIT, limit_bot | limit_top << 16,
			 LIMIT_BOT_MASK | LIMIT_TOP_MASK);

	/* 8 bits per component, RGB order, no YUV */
	mtk_dp_intf_mask(dpi, DPI_OUTPUT_SETTING, 0, OUT_BIT_MASK | CH_SWAP_MASK);
	mtk_dp_intf_mask(dpi, DPI_YUV, 0, DPI_YUV_EN | DPI_YUV422_EN);

	/* the input is two pixels per clock */
	mtk_dp_intf_mask(dpi, DPI_CONFIG_1TNP, DPI_CONFIG_1T2P, DPI_CONFIG_1TNP_MASK);

	mtk_dp_intf_mask(dpi, DPI_RET, 0, RST);
}

static u32 *mtk_dp_intf_get_input_bus_fmts(struct drm_bridge *bridge,
					   struct drm_bridge_state *bridge_state,
					   struct drm_crtc_state *crtc_state,
					   struct drm_connector_state *conn_state,
					   u32 output_fmt,
					   unsigned int *num_input_fmts)
{
	u32 *input_fmts;

	*num_input_fmts = 0;
	if (output_fmt != MEDIA_BUS_FMT_RGB888_1X24 && output_fmt != MEDIA_BUS_FMT_FIXED)
		return NULL;

	input_fmts = kzalloc_obj(*input_fmts);
	if (!input_fmts)
		return NULL;

	input_fmts[0] = MEDIA_BUS_FMT_RGB888_1X24;
	*num_input_fmts = 1;
	return input_fmts;
}

static int mtk_dp_intf_bridge_attach(struct drm_bridge *bridge,
				     struct drm_encoder *encoder,
				     enum drm_bridge_attach_flags flags)
{
	if (!bridge->next_bridge)
		return -ENODEV;

	return drm_bridge_attach(encoder, bridge->next_bridge, bridge,
				 flags | DRM_BRIDGE_ATTACH_NO_CONNECTOR);
}

static void mtk_dp_intf_bridge_mode_set(struct drm_bridge *bridge,
					const struct drm_display_mode *mode,
					const struct drm_display_mode *adjusted_mode)
{
	drm_mode_copy(&bridge_to_dp_intf(bridge)->mode, adjusted_mode);
}

static void mtk_dp_intf_bridge_enable(struct drm_bridge *bridge,
				      struct drm_atomic_commit *commit)
{
	struct mtk_dp_intf *dpi = bridge_to_dp_intf(bridge);
	int vrefresh = drm_mode_vrefresh(&dpi->mode);

	if (mtk_dp_intf_power_on(dpi, &dpi->bridge_holds))
		return;

	mtk_dp_intf_set_display_mode(dpi, &dpi->mode);
	mtk_dp_intf_mask(dpi, DPI_EN, EN, EN);

	if (vrefresh > 0)
		msleep(DIV_ROUND_UP(MTK_DP_INTF_SETTLE_FRAMES * 1000, vrefresh));
}

static void mtk_dp_intf_bridge_disable(struct drm_bridge *bridge,
				       struct drm_atomic_commit *commit)
{
	struct mtk_dp_intf *dpi = bridge_to_dp_intf(bridge);

	mtk_dp_intf_power_off(dpi, &dpi->bridge_holds);
}

static enum drm_mode_status
mtk_dp_intf_bridge_mode_valid(struct drm_bridge *bridge,
			      const struct drm_display_info *info,
			      const struct drm_display_mode *mode)
{
	if (mode->clock > MTK_DP_INTF_MAX_CLOCK_KHZ)
		return MODE_CLOCK_HIGH;
	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;
	if (mode->flags & DRM_MODE_FLAG_3D_MASK)
		return MODE_BAD;

	return MODE_OK;
}

static const struct drm_bridge_funcs mtk_dp_intf_bridge_funcs = {
	.attach = mtk_dp_intf_bridge_attach,
	.mode_set = mtk_dp_intf_bridge_mode_set,
	.mode_valid = mtk_dp_intf_bridge_mode_valid,
	.atomic_enable = mtk_dp_intf_bridge_enable,
	.atomic_disable = mtk_dp_intf_bridge_disable,
	.atomic_get_input_bus_fmts = mtk_dp_intf_get_input_bus_fmts,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
};

static const struct drm_encoder_funcs mtk_dp_intf_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

void mtk_dp_intf_v2_start(struct device *dev)
{
	struct mtk_dp_intf *dpi = dev_get_drvdata(dev);

	mtk_dp_intf_power_on(dpi, &dpi->crtc_holds);
}

void mtk_dp_intf_v2_stop(struct device *dev)
{
	struct mtk_dp_intf *dpi = dev_get_drvdata(dev);

	mtk_dp_intf_power_off(dpi, &dpi->crtc_holds);
}

unsigned int mtk_dp_intf_v2_encoder_index(struct device *dev)
{
	struct mtk_dp_intf *dpi = dev_get_drvdata(dev);

	/* -1: no encoder, the CRTC then routes to none (mtk_crtc.c) */
	if (!dpi->encoder_ready)
		return (unsigned int)-1;

	return drm_encoder_index(&dpi->encoder);
}

/*
 * Never fail: a failed bind fails component_bind_all() and with it the
 * whole DRM device, the internal panel included. Whatever goes wrong here
 * leaves this output without a connector, so its CRTC is never enabled.
 */
static int mtk_dp_intf_bind(struct device *dev, struct device *master, void *data)
{
	struct mtk_dp_intf *dpi = dev_get_drvdata(dev);
	struct drm_device *drm = data;
	int ret;

	dpi->encoder_ready = false;
	dpi->connector = NULL;

	ret = drm_encoder_init(drm, &dpi->encoder, &mtk_dp_intf_encoder_funcs,
			       DRM_MODE_ENCODER_TMDS, NULL);
	if (ret) {
		dev_err(dev, "DP output off: no encoder (%d)\n", ret);
		return 0;
	}
	dpi->encoder_ready = true;

	ret = mtk_find_possible_crtcs(drm, dev);
	if (ret <= 0) {
		dev_err(dev, "DP output off: no CRTC (%d)\n", ret);
		drm_encoder_cleanup(&dpi->encoder);
		dpi->encoder_ready = false;
		return 0;
	}
	dpi->encoder.possible_crtcs = ret;

	if (dpi->broken || !dpi->bridge.next_bridge) {
		dev_warn(dev, "DP output off: %s\n",
			 dpi->broken ? "resources failed" : "no DP transmitter");
		return 0;
	}

	ret = drm_bridge_attach(&dpi->encoder, &dpi->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret) {
		dev_err(dev, "DP output off: bridge attach failed (%d)\n", ret);
		return 0;
	}

	dpi->connector = drm_bridge_connector_init(drm, &dpi->encoder);
	if (IS_ERR(dpi->connector)) {
		dev_err(dev, "DP output off: no connector (%ld)\n", PTR_ERR(dpi->connector));
		dpi->connector = NULL;
		return 0;
	}

	ret = drm_connector_attach_encoder(dpi->connector, &dpi->encoder);
	if (ret)
		dev_err(dev, "Failed to attach the connector: %d\n", ret);

	return 0;
}

static void mtk_dp_intf_unbind(struct device *dev, struct device *master, void *data)
{
	struct mtk_dp_intf *dpi = dev_get_drvdata(dev);

	if (dpi->encoder_ready)
		drm_encoder_cleanup(&dpi->encoder);
	dpi->encoder_ready = false;
}

static const struct component_ops mtk_dp_intf_component_ops = {
	.bind = mtk_dp_intf_bind,
	.unbind = mtk_dp_intf_unbind,
};

/*
 * Get a resource; -EPROBE_DEFER is passed up (the clock providers are the
 * ones the panel path needs too), any other error marks the output broken.
 */
static int mtk_dp_intf_get_clk(struct mtk_dp_intf *dpi, const char *name, struct clk **clk)
{
	*clk = devm_clk_get(dpi->dev, name);
	if (!IS_ERR(*clk))
		return 0;

	if (PTR_ERR(*clk) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	dev_err(dpi->dev, "Failed to get clock %s: %ld\n", name, PTR_ERR(*clk));
	*clk = NULL;
	dpi->broken = true;
	return 0;
}

/*
 * The DP transmitter's bridge. While it is not there yet, defer, but only
 * until the deferred-probe timeout: past it, go on without DP, so that a
 * missing or failing DP-TX driver does not keep the DRM device, and with it
 * the panel, from binding forever.
 */
static int mtk_dp_intf_find_next_bridge(struct mtk_dp_intf *dpi)
{
	struct device_node *remote;
	int ret;

	remote = of_graph_get_remote_node(dpi->dev->of_node, 0, 0);
	if (!remote) {
		dev_warn(dpi->dev, "No DP transmitter in the graph\n");
		return 0;
	}

	dpi->bridge.next_bridge = of_drm_find_and_get_bridge(remote);
	of_node_put(remote);
	if (dpi->bridge.next_bridge)
		return 0;

	ret = driver_deferred_probe_check_state(dpi->dev);
	if (ret == -EPROBE_DEFER)
		return dev_err_probe(dpi->dev, ret, "Waiting for the DP transmitter\n");

	dev_warn(dpi->dev, "No DP transmitter bridge (%d), going on without DP\n", ret);
	return 0;
}

static int mtk_dp_intf_probe(struct platform_device *pdev)
{
	static const char * const div_names[] = {
		[MTK_DP_INTF_PLL_D4] = "pll-d4",
		[MTK_DP_INTF_PLL_D8] = "pll-d8",
		[MTK_DP_INTF_PLL_D16] = "pll-d16",
	};
	struct device *dev = &pdev->dev;
	struct mtk_dp_intf *dpi;
	unsigned int i;
	int ret;

	dpi = devm_drm_bridge_alloc(dev, struct mtk_dp_intf, bridge, &mtk_dp_intf_bridge_funcs);
	if (IS_ERR(dpi))
		return PTR_ERR(dpi);

	dpi->dev = dev;
	ret = devm_mutex_init(dev, &dpi->power_lock);
	if (ret)
		return ret;

	dpi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dpi->regs)) {
		dev_err(dev, "Failed to map registers: %ld\n", PTR_ERR(dpi->regs));
		dpi->regs = NULL;
		dpi->broken = true;
	}

	ret = mtk_dp_intf_get_clk(dpi, "engine", &dpi->engine_clk) ?:
	      mtk_dp_intf_get_clk(dpi, "mod", &dpi->mod_clk) ?:
	      mtk_dp_intf_get_clk(dpi, "mux", &dpi->mux_clk) ?:
	      mtk_dp_intf_get_clk(dpi, "pll", &dpi->pll_clk) ?:
	      mtk_dp_intf_get_clk(dpi, "ref", &dpi->ref_clk);
	for (i = MTK_DP_INTF_PLL_D4; !ret && i < ARRAY_SIZE(div_names); i++)
		ret = mtk_dp_intf_get_clk(dpi, div_names[i], &dpi->pll_div_clk[i]);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret) {
		dev_err(dev, "Failed to enable runtime PM: %d\n", ret);
		dpi->broken = true;
	}

	ret = mtk_dp_intf_find_next_bridge(dpi);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, dpi);

	dpi->bridge.of_node = dev->of_node;
	dpi->bridge.type = DRM_MODE_CONNECTOR_DPI;
	ret = devm_drm_bridge_add(dev, &dpi->bridge);
	if (ret) {
		dev_err(dev, "Failed to add the bridge: %d\n", ret);
		dpi->broken = true;
	}

	ret = component_add(dev, &mtk_dp_intf_component_ops);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add component\n");

	return 0;
}

static void mtk_dp_intf_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_dp_intf_component_ops);
}

static const struct of_device_id mtk_dp_intf_of_ids[] = {
	{ .compatible = "mediatek,mt8196-dp-intf" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_dp_intf_of_ids);

struct platform_driver mtk_dp_intf_v2_driver = {
	.probe = mtk_dp_intf_probe,
	.remove = mtk_dp_intf_remove,
	.driver = {
		.name = "mediatek-dp-intf-v2",
		.of_match_table = mtk_dp_intf_of_ids,
	},
};
