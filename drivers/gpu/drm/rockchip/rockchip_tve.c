// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) Fuzhou Rockchip Electronics Co.Ltd
 * Author: Algea Cao <algea.cao@rock-chips.com>
 *
 * Rockchip TV Encoder (TVE) DRM driver for CVBS/composite video output.
 *
 * Based on the Rockchip BSP kernel driver (GPL-2.0).
 * Adapted for mainline DRM by Libre Computer.
 *
 * The RK3328 TVE block generates NTSC/PAL composite video (CVBS) output.
 * It consists of two register regions:
 *   - TVE encoder registers at VOP + 0x3e00 (0xff373e00)
 *   - VDAC (Video DAC) PHY registers at 0xff420000
 *
 * The TVE takes YUV data from the VOP and encodes it into a composite
 * video signal, which is then converted to analog by the VDAC.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_of.h>
#include <drm/drm_encoder.h>
#include <drm/drm_probe_helper.h>

#include "rockchip_drm_drv.h"
#include "rockchip_tve.h"

#define RK322X_VDAC_STANDARD	0x15

struct rockchip_tve {
	struct device		*dev;
	struct drm_device	*drm_dev;
	struct drm_connector	connector;
	struct rockchip_encoder	encoder;

	void __iomem		*regbase;	/* TVE encoder registers */
	void __iomem		*vdacbase;	/* VDAC PHY registers */

	struct mutex		suspend_lock;
	bool			enabled;

	u32			tv_format;

	/* Configuration from device tree */
	u32			saturation;
	u32			brightcontrast;
	u32			adjtiming;
	u32			lumafilter0;
	u32			lumafilter1;
	u32			lumafilter2;
	u32			daclevel;
	u32			dac1level;
	u32			preferred_mode;
};

/* Standard CVBS display modes */
static const struct drm_display_mode cvbs_mode[] = {
	/* 720x576i @ 50Hz (PAL) */
	{
		DRM_MODE("720x576i", DRM_MODE_TYPE_DRIVER, 13500, 720, 753,
			 816, 864, 0, 576, 580, 586, 625, 0,
			 DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC |
			 DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLCLK),
	},
	/* 720x480i @ 60Hz (NTSC) */
	{
		DRM_MODE("720x480i", DRM_MODE_TYPE_DRIVER, 13500, 720, 753,
			 815, 858, 0, 480, 480, 486, 525, 0,
			 DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC |
			 DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLCLK),
	},
};

#define tve_writel(offset, v)		writel_relaxed(v, tve->regbase + (offset))
#define tve_readl(offset)		readl_relaxed(tve->regbase + (offset))
#define tve_dac_writel(offset, v)	writel_relaxed(v, tve->vdacbase + (offset))
#define tve_dac_readl(offset)		readl_relaxed(tve->vdacbase + (offset))

#define connector_to_tve(x) \
	container_of(x, struct rockchip_tve, connector)
#define encoder_to_tve(x) \
	container_of(to_rockchip_encoder(x), struct rockchip_tve, encoder)

static void tve_set_mode(struct rockchip_tve *tve)
{
	int mode = tve->tv_format;

	dev_dbg(tve->dev, "tve set mode: %s\n",
		mode == TVOUT_CVBS_PAL ? "PAL" : "NTSC");

	/*
	 * RK3328 TVE input is YUV from VOP, so CSC path = 3 (bypass,
	 * data already in YUV from VOP). For RGB-input SoCs (RK3036),
	 * CSC path = 0 would be used instead.
	 */
	tve_writel(TV_CTRL, v_CVBS_MODE(mode) | v_CLK_UPSTREAM_EN(2) |
		   v_TIMING_EN(2) | v_LUMA_FILTER_GAIN(0) |
		   v_LUMA_FILTER_UPSAMPLE(1) | v_CSC_PATH(3));

	tve_writel(TV_LUMA_FILTER0, tve->lumafilter0);
	tve_writel(TV_LUMA_FILTER1, tve->lumafilter1);
	tve_writel(TV_LUMA_FILTER2, tve->lumafilter2);

	if (mode == TVOUT_CVBS_NTSC) {
		tve_writel(TV_ROUTING, v_DAC_SENSE_EN(0) | v_Y_IRE_7_5(1) |
			   v_Y_AGC_PULSE_ON(0) | v_Y_VIDEO_ON(1) |
			   v_YPP_MODE(1) | v_Y_SYNC_ON(1) | v_PIC_MODE(mode));
		tve_writel(TV_BW_CTRL, v_CHROMA_BW(BP_FILTER_NTSC) |
			   v_COLOR_DIFF_BW(COLOR_DIFF_FILTER_BW_1_3));
		tve_writel(TV_SATURATION, 0x0042543C);
		tve_writel(TV_BRIGHTNESS_CONTRAST, 0x00007900);
		tve_writel(TV_FREQ_SC, 0x21F07BD7);
		tve_writel(TV_SYNC_TIMING, 0x00C07a81);
		tve_writel(TV_ADJ_TIMING, 0x96B40000 | 0x70);
		tve_writel(TV_ACT_ST, 0x001500D6);
		tve_writel(TV_ACT_TIMING, 0x069800FC | (1 << 12) | (1 << 28));
	} else {
		/* PAL */
		tve_writel(TV_ROUTING, v_DAC_SENSE_EN(0) | v_Y_IRE_7_5(0) |
			   v_Y_AGC_PULSE_ON(0) | v_Y_VIDEO_ON(1) |
			   v_YPP_MODE(1) | v_Y_SYNC_ON(1) | v_PIC_MODE(mode));
		tve_writel(TV_BW_CTRL, v_CHROMA_BW(BP_FILTER_PAL) |
			   v_COLOR_DIFF_BW(COLOR_DIFF_FILTER_BW_1_3));
		tve_writel(TV_SATURATION, tve->saturation);
		tve_writel(TV_BRIGHTNESS_CONTRAST, tve->brightcontrast);
		tve_writel(TV_FREQ_SC, 0x2A098ACB);
		tve_writel(TV_SYNC_TIMING, 0x00C28381);
		tve_writel(TV_ADJ_TIMING, tve->adjtiming);
		tve_writel(TV_ACT_ST, 0x001500F6);
		tve_writel(TV_ACT_TIMING, 0x0694011D | (1 << 12) | (2 << 28));
	}
}

static void dac_init(struct rockchip_tve *tve)
{
	tve_dac_writel(VDAC_VDAC1, v_CUR_REG(tve->dac1level) |
		       m_DR_PWR_DOWN | m_BG_PWR_DOWN);
	tve_dac_writel(VDAC_VDAC2, v_CUR_CTR(tve->daclevel));
	tve_dac_writel(VDAC_VDAC3, v_CAB_EN(0));
}

static void dac_enable(struct rockchip_tve *tve, bool enable)
{
	if (enable) {
		dev_dbg(tve->dev, "dac enable\n");
		tve_dac_writel(VDAC_VDAC1,
			       v_CUR_REG(tve->dac1level) |
			       v_DR_PWR_DOWN(0) | v_BG_PWR_DOWN(0));
	} else {
		dev_dbg(tve->dev, "dac disable\n");
		tve_dac_writel(VDAC_VDAC1,
			       v_CUR_REG(tve->dac1level) |
			       m_DR_PWR_DOWN | m_BG_PWR_DOWN);
	}
}

static int cvbs_set_enable(struct rockchip_tve *tve)
{
	int ret;

	if (tve->enabled)
		return 0;

	ret = pm_runtime_get_sync(tve->dev);
	if (ret < 0) {
		dev_err(tve->dev, "failed to get pm runtime: %d\n", ret);
		pm_runtime_put_noidle(tve->dev);
		return ret;
	}

	dac_enable(tve, true);
	tve_set_mode(tve);
	tve->enabled = true;

	return 0;
}

static int cvbs_set_disable(struct rockchip_tve *tve)
{
	if (!tve->enabled)
		return 0;

	dac_enable(tve, false);
	pm_runtime_put(tve->dev);
	tve->enabled = false;

	return 0;
}

/*
 * DRM Encoder functions
 */

static void rockchip_tve_encoder_enable(struct drm_encoder *encoder,
					struct drm_atomic_commit *state)
{
	struct rockchip_tve *tve = encoder_to_tve(encoder);
	const struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, &tve->connector);

	/* The connector's standard TV mode property picks the encoding. */
	if (conn_state)
		tve->tv_format = conn_state->tv.mode == DRM_MODE_TV_MODE_NTSC ?
				 TVOUT_CVBS_NTSC : TVOUT_CVBS_PAL;

	mutex_lock(&tve->suspend_lock);
	cvbs_set_enable(tve);
	mutex_unlock(&tve->suspend_lock);
}

static void rockchip_tve_encoder_disable(struct drm_encoder *encoder,
					 struct drm_atomic_commit *state)
{
	struct rockchip_tve *tve = encoder_to_tve(encoder);

	mutex_lock(&tve->suspend_lock);
	cvbs_set_disable(tve);
	mutex_unlock(&tve->suspend_lock);
}

static int
rockchip_tve_encoder_atomic_check(struct drm_encoder *encoder,
				  struct drm_crtc_state *crtc_state,
				  struct drm_connector_state *conn_state)
{
	struct rockchip_crtc_state *s = to_rockchip_crtc_state(crtc_state);
	unsigned int lines = conn_state->tv.mode == DRM_MODE_TV_MODE_NTSC ?
			     480 : 576;

	/* The mode's timing must be the one of the selected TV standard. */
	if (crtc_state->mode.vdisplay != lines)
		return -EINVAL;

	s->output_mode = ROCKCHIP_OUT_MODE_P888;
	s->output_type = DRM_MODE_CONNECTOR_TV;

	return 0;
}

static const struct drm_encoder_helper_funcs rockchip_tve_encoder_helper_funcs = {
	.atomic_check	= rockchip_tve_encoder_atomic_check,
	.atomic_enable	= rockchip_tve_encoder_enable,
	.atomic_disable	= rockchip_tve_encoder_disable,
};

/*
 * DRM Connector functions
 */

static int rockchip_tve_connector_get_modes(struct drm_connector *connector)
{
	/* cvbs_mode[0] is the PAL timing, cvbs_mode[1] the NTSC one */
	int preferred = connector->state &&
			connector->state->tv.mode == DRM_MODE_TV_MODE_NTSC;
	int count;

	for (count = 0; count < ARRAY_SIZE(cvbs_mode); count++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &cvbs_mode[count]);
		if (!mode)
			return count;

		if (preferred == count)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_probed_add(connector, mode);
	}

	return count;
}

static enum drm_mode_status
rockchip_tve_connector_mode_valid(struct drm_connector *connector,
				  const struct drm_display_mode *mode)
{
	if (mode->hdisplay == 720 &&
	    (mode->vdisplay == 576 || mode->vdisplay == 480) &&
	    (mode->flags & DRM_MODE_FLAG_INTERLACE))
		return MODE_OK;

	return MODE_BAD;
}

static enum drm_connector_status
rockchip_tve_connector_detect(struct drm_connector *connector, bool force)
{
	/*
	 * CVBS has no hot-plug or load detection, so whether a display is
	 * attached is unknown. Reporting "connected" made the fbdev client give
	 * the VOP's one CRTC to CVBS and leave a connected HDMI monitor dark;
	 * "unknown" keeps the modes and lets a connected output win.
	 */
	return connector_status_unknown;
}

static const struct drm_connector_helper_funcs
rockchip_tve_connector_helper_funcs = {
	.atomic_check	= drm_atomic_helper_connector_tv_check,
	.get_modes	= rockchip_tve_connector_get_modes,
	.mode_valid	= rockchip_tve_connector_mode_valid,
};

static void rockchip_tve_connector_reset(struct drm_connector *connector)
{
	drm_atomic_helper_connector_reset(connector);
	drm_atomic_helper_connector_tv_reset(connector);
}

static const struct drm_encoder_funcs rockchip_tve_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static const struct drm_connector_funcs rockchip_tve_connector_funcs = {
	.detect			= rockchip_tve_connector_detect,
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.destroy		= drm_connector_cleanup,
	/* .reset, not .atomic_create_state: the TV state needs tv_reset */
	.reset			= rockchip_tve_connector_reset,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

/*
 * Device tree parsing
 */

static int tve_parse_dt(struct rockchip_tve *tve)
{
	struct device_node *np = tve->dev->of_node;
	int ret;
	u32 val;
	struct nvmem_cell *cell;
	unsigned char *efuse_buf;
	size_t len;
	u32 getdac = 0;

	ret = of_property_read_u32(np, "rockchip,tvemode", &val);
	if (ret < 0 || val > 1)
		tve->preferred_mode = 0;
	else
		tve->preferred_mode = val;

	ret = of_property_read_u32(np, "rockchip,saturation", &val);
	if (ret < 0 || val == 0) {
		dev_err(tve->dev, "missing rockchip,saturation\n");
		return -EINVAL;
	}
	tve->saturation = val;

	ret = of_property_read_u32(np, "rockchip,brightcontrast", &val);
	if (ret < 0 || val == 0) {
		dev_err(tve->dev, "missing rockchip,brightcontrast\n");
		return -EINVAL;
	}
	tve->brightcontrast = val;

	ret = of_property_read_u32(np, "rockchip,adjtiming", &val);
	if (ret < 0 || val == 0) {
		dev_err(tve->dev, "missing rockchip,adjtiming\n");
		return -EINVAL;
	}
	tve->adjtiming = val;

	ret = of_property_read_u32(np, "rockchip,lumafilter0", &val);
	if (ret < 0 || val == 0) {
		dev_err(tve->dev, "missing rockchip,lumafilter0\n");
		return -EINVAL;
	}
	tve->lumafilter0 = val;

	ret = of_property_read_u32(np, "rockchip,lumafilter1", &val);
	if (ret < 0 || val == 0) {
		dev_err(tve->dev, "missing rockchip,lumafilter1\n");
		return -EINVAL;
	}
	tve->lumafilter1 = val;

	ret = of_property_read_u32(np, "rockchip,lumafilter2", &val);
	if (ret < 0 || val == 0) {
		dev_err(tve->dev, "missing rockchip,lumafilter2\n");
		return -EINVAL;
	}
	tve->lumafilter2 = val;

	ret = of_property_read_u32(np, "rockchip,daclevel", &val);
	if (ret < 0 || val == 0) {
		dev_err(tve->dev, "missing rockchip,daclevel\n");
		return -EINVAL;
	}
	tve->daclevel = val;

	/*
	 * Try to read DAC calibration from eFuse. If available, adjust
	 * the DAC level based on the per-chip calibration value.
	 */
	cell = nvmem_cell_get(tve->dev, "tve_dac_adj");
	if (!IS_ERR(cell)) {
		efuse_buf = nvmem_cell_read(cell, &len);
		nvmem_cell_put(cell);
		if (!IS_ERR(efuse_buf)) {
			if (len == 1)
				getdac = efuse_buf[0];
			kfree(efuse_buf);

			if (getdac > 0) {
				tve->daclevel = getdac + 5 + val -
						RK322X_VDAC_STANDARD;
				if (tve->daclevel > 0x3f) {
					dev_warn(tve->dev,
						 "adjusted daclevel 0x%x out of range, using DT value\n",
						 tve->daclevel);
					tve->daclevel = val;
				}
			}
		}
	}

	ret = of_property_read_u32(np, "rockchip,dac1level", &val);
	if (ret < 0 || val == 0) {
		dev_err(tve->dev, "missing rockchip,dac1level\n");
		return -EINVAL;
	}
	tve->dac1level = val;

	return 0;
}

/*
 * Component bind/unbind
 */

static int rockchip_tve_bind(struct device *dev, struct device *master,
			     void *data)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct drm_device *drm_dev = data;
	struct rockchip_tve *tve;
	struct resource *res;
	struct drm_encoder *encoder;
	struct drm_connector *connector;
	int ret;

	tve = devm_kzalloc(dev, sizeof(*tve), GFP_KERNEL);
	if (!tve)
		return -ENOMEM;

	tve->dev = dev;
	tve->drm_dev = drm_dev;

	ret = tve_parse_dt(tve);
	if (ret) {
		dev_err(dev, "failed to parse DT: %d\n", ret);
		return ret;
	}

	/*
	 * Map TVE encoder registers. They sit inside the VOP's register window
	 * (VOP 0xff370000 + 0x3efc, TVE 0xff373e00 + 0x100), which the VOP
	 * driver requests, so map them without claiming the region.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	tve->regbase = devm_ioremap(dev, res->start, resource_size(res));
	if (!tve->regbase) {
		dev_err(dev, "failed to map TVE registers\n");
		return -ENOMEM;
	}

	/* Map VDAC PHY registers */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	tve->vdacbase = devm_ioremap_resource(dev, res);
	if (IS_ERR(tve->vdacbase)) {
		dev_err(dev, "failed to map VDAC registers\n");
		return PTR_ERR(tve->vdacbase);
	}

	mutex_init(&tve->suspend_lock);

	/* Initialize DAC in powered-down state */
	dac_init(tve);
	tve->tv_format = TVOUT_CVBS_PAL;
	tve->enabled = false;

	/* Initialize DRM encoder */
	encoder = &tve->encoder.encoder;
	encoder->possible_crtcs = drm_of_find_possible_crtcs(drm_dev,
							     dev->of_node);
	if (!encoder->possible_crtcs) {
		dev_err(dev, "no possible CRTCs found\n");
		return -ENODEV;
	}

	ret = drm_encoder_init(drm_dev, encoder, &rockchip_tve_encoder_funcs,
			       DRM_MODE_ENCODER_TVDAC, NULL);
	if (ret < 0) {
		dev_err(dev, "failed to initialize encoder: %d\n", ret);
		return ret;
	}

	drm_encoder_helper_add(encoder, &rockchip_tve_encoder_helper_funcs);

	ret = rockchip_drm_encoder_set_crtc_endpoint_id(&tve->encoder,
							dev->of_node, 0, 0);
	if (ret < 0) {
		dev_err(dev, "failed to set crtc endpoint id: %d\n", ret);
		goto err_free_encoder;
	}

	/* Initialize DRM connector */
	connector = &tve->connector;
	connector->interlace_allowed = true;

	ret = drm_connector_init(drm_dev, connector,
				 &rockchip_tve_connector_funcs,
				 DRM_MODE_CONNECTOR_Composite);
	if (ret < 0) {
		dev_err(dev, "failed to initialize connector: %d\n", ret);
		goto err_free_encoder;
	}

	drm_connector_helper_add(connector,
				 &rockchip_tve_connector_helper_funcs);

	/*
	 * The standard TV mode property selects PAL or NTSC; its default is
	 * the DT's rockchip,tvemode (0 PAL, 1 NTSC).
	 */
	ret = drm_mode_create_tv_properties(drm_dev,
					    BIT(DRM_MODE_TV_MODE_NTSC) |
					    BIT(DRM_MODE_TV_MODE_PAL));
	if (ret) {
		dev_err(dev, "failed to create TV properties: %d\n", ret);
		goto err_free_connector;
	}
	drm_object_attach_property(&connector->base,
				   drm_dev->mode_config.tv_mode_property,
				   tve->preferred_mode ? DRM_MODE_TV_MODE_NTSC :
							 DRM_MODE_TV_MODE_PAL);

	ret = drm_connector_attach_encoder(connector, encoder);
	if (ret < 0) {
		dev_err(dev, "failed to attach connector to encoder: %d\n",
			ret);
		goto err_free_connector;
	}

	/*
	 * tve is devm memory of this bind (component devres group): published
	 * only on success, and cleared in unbind, so .shutdown never reaches
	 * a freed one.
	 */
	platform_set_drvdata(pdev, tve);
	pm_runtime_enable(dev);

	dev_info(dev, "RK3328 TVE CVBS encoder registered\n");
	return 0;

err_free_connector:
	drm_connector_cleanup(connector);
err_free_encoder:
	drm_encoder_cleanup(encoder);
	return ret;
}

static void rockchip_tve_unbind(struct device *dev, struct device *master,
				void *data)
{
	struct rockchip_tve *tve = dev_get_drvdata(dev);

	if (tve->enabled) {
		mutex_lock(&tve->suspend_lock);
		cvbs_set_disable(tve);
		mutex_unlock(&tve->suspend_lock);
	}

	drm_connector_cleanup(&tve->connector);
	drm_encoder_cleanup(&tve->encoder.encoder);
	pm_runtime_disable(dev);
	dev_set_drvdata(dev, NULL);
}

static const struct component_ops rockchip_tve_component_ops = {
	.bind	= rockchip_tve_bind,
	.unbind	= rockchip_tve_unbind,
};

static int rockchip_tve_probe(struct platform_device *pdev)
{
	return component_add(&pdev->dev, &rockchip_tve_component_ops);
}

static void rockchip_tve_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &rockchip_tve_component_ops);
}

static void rockchip_tve_shutdown(struct platform_device *pdev)
{
	struct rockchip_tve *tve = dev_get_drvdata(&pdev->dev);

	if (!tve)
		return;

	mutex_lock(&tve->suspend_lock);
	cvbs_set_disable(tve);
	mutex_unlock(&tve->suspend_lock);
}

static const struct of_device_id rockchip_tve_dt_ids[] = {
	{ .compatible = "rockchip,rk3328-tve" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rockchip_tve_dt_ids);

struct platform_driver rockchip_tve_driver = {
	.probe		= rockchip_tve_probe,
	.remove		= rockchip_tve_remove,
	.shutdown	= rockchip_tve_shutdown,
	.driver		= {
		.name	= "rockchip-tve",
		.of_match_table = rockchip_tve_dt_ids,
	},
};
