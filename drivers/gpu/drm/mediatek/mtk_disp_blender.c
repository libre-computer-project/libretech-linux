// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8196 OVLSYS blender: blends one EXDMA layer over the output of
 * the previous blender (or a constant colour for the first one).
 *
 * Ported from the ChromeOS driver (chromeos-6.6
 * drivers/gpu/drm/mediatek/mtk_disp_blender.c, Nancy Lin, MediaTek).
 */

#include <drm/drm_blend.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mtk_plane.h"

#define DISP_REG_OVL_BLD_DATAPATH_CON			0x010
#define OVL_BLD_BGCLR_IN_SEL					BIT(0)
#define OVL_BLD_BGCLR_OUT_TO_PROC				BIT(4)
#define OVL_BLD_BGCLR_OUT_TO_NEXT_LAYER				BIT(5)
#define DISP_REG_OVL_BLD_EN				0x020
#define OVL_BLD_EN						BIT(0)
#define DISP_REG_OVL_BLD_RST				0x024
#define OVL_BLD_RST						BIT(0)
#define DISP_REG_OVL_BLD_SHADOW_CTRL			0x028
#define OVL_BLD_BYPASS_SHADOW					BIT(2)
#define DISP_REG_OVL_BLD_ROI_SIZE			0x030
#define DISP_REG_OVL_BLD_L_EN				0x040
#define OVL_BLD_L_EN						BIT(0)
#define DISP_REG_OVL_BLD_OFFSET				0x044
#define DISP_REG_OVL_BLD_SRC_SIZE			0x048
#define DISP_REG_OVL_BLD_L0_CLRFMT			0x050
#define OVL_BLD_CON_FLD_CLRFMT					GENMASK(3, 0)
#define OVL_BLD_CON_CLRFMT_MAN					BIT(4)
#define OVL_BLD_CON_FLD_CLRFMT_NB				GENMASK(9, 8)
#define OVL_BLD_CON_CLRFMT_NB_10_BIT				BIT(8)
#define OVL_BLD_CON_BYTE_SWAP					BIT(16)
#define OVL_BLD_CON_RGB_SWAP					BIT(17)
#define OVL_BLD_CON_CLRFMT_RGB565				0x000
#define OVL_BLD_CON_CLRFMT_BGR888				0x001
#define OVL_BLD_CON_CLRFMT_BGRA8888				0x002
#define OVL_BLD_CON_CLRFMT_ABGRB8888				0x003
#define OVL_BLD_CON_CLRFMT_UYVY					0x004
#define OVL_BLD_CON_CLRFMT_YUYV					0x005
#define OVL_BLD_CON_CLRFMT_BGR565				(0x000 | OVL_BLD_CON_BYTE_SWAP)
#define OVL_BLD_CON_CLRFMT_RGB888				(0x001 | OVL_BLD_CON_BYTE_SWAP)
#define OVL_BLD_CON_CLRFMT_RGBA8888				(0x002 | OVL_BLD_CON_BYTE_SWAP)
#define OVL_BLD_CON_CLRFMT_ARGB8888				(0x003 | OVL_BLD_CON_BYTE_SWAP)
#define OVL_BLD_CON_CLRFMT_PBGRA8888				(0x003 | OVL_BLD_CON_CLRFMT_MAN)
#define OVL_BLD_CON_CLRFMT_PARGB8888				(OVL_BLD_CON_CLRFMT_PBGRA8888 | \
								 OVL_BLD_CON_BYTE_SWAP)
#define OVL_BLD_CON_CLRFMT_PRGBA8888				(OVL_BLD_CON_CLRFMT_PBGRA8888 | \
								 OVL_BLD_CON_RGB_SWAP)
#define OVL_BLD_CON_CLRFMT_PABGR8888				(OVL_BLD_CON_CLRFMT_PBGRA8888 | \
								 OVL_BLD_CON_RGB_SWAP | \
								 OVL_BLD_CON_BYTE_SWAP)
#define DISP_REG_OVL_BLD_BGCLR_CLR			0x104
#define DISP_REG_OVL_BLD_L_CON2				0x200
#define OVL_BLD_L_ALPHA						GENMASK(7, 0)
#define OVL_BLD_L_ALPHA_EN					BIT(12)
#define DISP_REG_OVL_BLD_L0_ALPHA_SEL			0x208
#define OVL_BLD_L0_CONST					BIT(24)
#define DISP_REG_OVL_BLD_L0_CLR				0x20c
#define OVL_BLD_BGCLR_BLACK					0xff000000

#define OVL_BLD_MAX_SIZE				8191

struct mtk_disp_blender {
	void __iomem		*regs;
	struct clk		*clk;
	struct cmdq_client_reg	cmdq_reg;
};

static bool is_10bit_rgb(u32 fmt)
{
	switch (fmt) {
	case DRM_FORMAT_XRGB2101010:
	case DRM_FORMAT_ARGB2101010:
	case DRM_FORMAT_RGBX1010102:
	case DRM_FORMAT_RGBA1010102:
	case DRM_FORMAT_XBGR2101010:
	case DRM_FORMAT_ABGR2101010:
	case DRM_FORMAT_BGRX1010102:
	case DRM_FORMAT_BGRA1010102:
		return true;
	}
	return false;
}

static unsigned int mtk_disp_blender_fmt_convert(unsigned int fmt, unsigned int blend_mode)
{
	bool premul = blend_mode == DRM_MODE_BLEND_PREMULTI;
	unsigned int nb = is_10bit_rgb(fmt) ? OVL_BLD_CON_CLRFMT_NB_10_BIT : 0;

	/* DRM_FORMAT: bit 32->0, BLD_FMT: bit 0->32 */
	switch (fmt) {
	default:
	case DRM_FORMAT_BGR565:
		return OVL_BLD_CON_CLRFMT_RGB565;
	case DRM_FORMAT_RGB565:
		return OVL_BLD_CON_CLRFMT_BGR565;
	case DRM_FORMAT_RGB888:
		return OVL_BLD_CON_CLRFMT_BGR888;
	case DRM_FORMAT_BGR888:
		return OVL_BLD_CON_CLRFMT_RGB888;
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_RGBA8888:
	case DRM_FORMAT_RGBX1010102:
	case DRM_FORMAT_RGBA1010102:
		return (premul ? OVL_BLD_CON_CLRFMT_PABGR8888 :
				 OVL_BLD_CON_CLRFMT_ABGRB8888) | nb;
	case DRM_FORMAT_BGRX8888:
	case DRM_FORMAT_BGRA8888:
	case DRM_FORMAT_BGRX1010102:
	case DRM_FORMAT_BGRA1010102:
		return (premul ? OVL_BLD_CON_CLRFMT_PARGB8888 :
				 OVL_BLD_CON_CLRFMT_ARGB8888) | nb;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_XRGB2101010:
	case DRM_FORMAT_ARGB2101010:
		return (premul ? OVL_BLD_CON_CLRFMT_PBGRA8888 :
				 OVL_BLD_CON_CLRFMT_BGRA8888) | nb;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_XBGR2101010:
	case DRM_FORMAT_ABGR2101010:
		return (premul ? OVL_BLD_CON_CLRFMT_PRGBA8888 :
				 OVL_BLD_CON_CLRFMT_RGBA8888) | nb;
	case DRM_FORMAT_UYVY:
		return OVL_BLD_CON_CLRFMT_UYVY;
	case DRM_FORMAT_YUYV:
		return OVL_BLD_CON_CLRFMT_YUYV;
	}
}

void mtk_disp_blender_layer_config(struct device *dev, struct mtk_plane_state *state,
				   struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_blender *priv = dev_get_drvdata(dev);
	struct mtk_plane_pending_state *pending = &state->pending;
	unsigned int alpha, clrfmt, ignore_pixel_alpha = 0;
	unsigned int blend_mode = DRM_MODE_BLEND_PIXEL_NONE;

	if (!pending->enable || !pending->height || !pending->width ||
	    pending->x > OVL_BLD_MAX_SIZE || pending->y > OVL_BLD_MAX_SIZE) {
		mtk_ddp_write(cmdq_pkt, 0, &priv->cmdq_reg, priv->regs, DISP_REG_OVL_BLD_L_EN);
		return;
	}

	mtk_ddp_write(cmdq_pkt, pending->y << 16 | pending->x, &priv->cmdq_reg, priv->regs,
		      DISP_REG_OVL_BLD_OFFSET);
	mtk_ddp_write(cmdq_pkt, pending->height << 16 | pending->width, &priv->cmdq_reg,
		      priv->regs, DISP_REG_OVL_BLD_SRC_SIZE);

	if (state->base.fb && state->base.fb->format->has_alpha)
		blend_mode = state->base.pixel_blend_mode;

	clrfmt = mtk_disp_blender_fmt_convert(pending->format, blend_mode);
	mtk_ddp_write_mask(cmdq_pkt, clrfmt, &priv->cmdq_reg, priv->regs,
			   DISP_REG_OVL_BLD_L0_CLRFMT, OVL_BLD_CON_CLRFMT_MAN |
			   OVL_BLD_CON_RGB_SWAP | OVL_BLD_CON_BYTE_SWAP |
			   OVL_BLD_CON_FLD_CLRFMT | OVL_BLD_CON_FLD_CLRFMT_NB);

	if (blend_mode == DRM_MODE_BLEND_PIXEL_NONE)
		ignore_pixel_alpha = OVL_BLD_L0_CONST;
	mtk_ddp_write_mask(cmdq_pkt, ignore_pixel_alpha, &priv->cmdq_reg, priv->regs,
			   DISP_REG_OVL_BLD_L0_ALPHA_SEL, OVL_BLD_L0_CONST);

	alpha = (OVL_BLD_L_ALPHA & (state->base.alpha >> 8)) | OVL_BLD_L_ALPHA_EN;
	mtk_ddp_write_mask(cmdq_pkt, alpha, &priv->cmdq_reg, priv->regs,
			   DISP_REG_OVL_BLD_L_CON2, OVL_BLD_L_ALPHA_EN | OVL_BLD_L_ALPHA);

	mtk_ddp_write(cmdq_pkt, OVL_BLD_L_EN, &priv->cmdq_reg, priv->regs, DISP_REG_OVL_BLD_L_EN);
}

/*
 * @top: this blender feeds OUTPROC, else the next blender.
 * @bottom: this blender's background is its constant colour, else the
 * previous blender's output.
 */
void mtk_disp_blender_config(struct device *dev, unsigned int w, unsigned int h,
			     bool top, bool bottom)
{
	struct mtk_disp_blender *priv = dev_get_drvdata(dev);
	unsigned int tmp, val;
	unsigned int mask = OVL_BLD_BGCLR_OUT_TO_PROC | OVL_BLD_BGCLR_OUT_TO_NEXT_LAYER |
			    OVL_BLD_BGCLR_IN_SEL;

	tmp = readl(priv->regs + DISP_REG_OVL_BLD_SHADOW_CTRL);
	writel(tmp | OVL_BLD_BYPASS_SHADOW, priv->regs + DISP_REG_OVL_BLD_SHADOW_CTRL);

	writel(h << 16 | w, priv->regs + DISP_REG_OVL_BLD_ROI_SIZE);
	writel(OVL_BLD_BGCLR_BLACK, priv->regs + DISP_REG_OVL_BLD_BGCLR_CLR);
	/* colour of the blender's own constant layer */
	writel(OVL_BLD_BGCLR_BLACK, priv->regs + DISP_REG_OVL_BLD_L0_CLR);

	val = top ? OVL_BLD_BGCLR_OUT_TO_PROC : OVL_BLD_BGCLR_OUT_TO_NEXT_LAYER;
	if (!bottom)
		val |= OVL_BLD_BGCLR_IN_SEL;

	tmp = readl(priv->regs + DISP_REG_OVL_BLD_DATAPATH_CON);
	writel((tmp & ~mask) | val, priv->regs + DISP_REG_OVL_BLD_DATAPATH_CON);
}

void mtk_disp_blender_start(struct device *dev)
{
	struct mtk_disp_blender *priv = dev_get_drvdata(dev);

	writel(readl(priv->regs + DISP_REG_OVL_BLD_EN) | OVL_BLD_EN,
	       priv->regs + DISP_REG_OVL_BLD_EN);
}

void mtk_disp_blender_stop(struct device *dev)
{
	struct mtk_disp_blender *priv = dev_get_drvdata(dev);

	writel(readl(priv->regs + DISP_REG_OVL_BLD_EN) & ~OVL_BLD_EN,
	       priv->regs + DISP_REG_OVL_BLD_EN);
	writel(OVL_BLD_RST, priv->regs + DISP_REG_OVL_BLD_RST);
	writel(0, priv->regs + DISP_REG_OVL_BLD_RST);
}

int mtk_disp_blender_clk_enable(struct device *dev)
{
	struct mtk_disp_blender *priv = dev_get_drvdata(dev);

	return clk_prepare_enable(priv->clk);
}

void mtk_disp_blender_clk_disable(struct device *dev)
{
	struct mtk_disp_blender *priv = dev_get_drvdata(dev);

	clk_disable_unprepare(priv->clk);
}

u32 mtk_disp_blender_get_blend_modes(struct device *dev)
{
	return BIT(DRM_MODE_BLEND_PREMULTI) |
	       BIT(DRM_MODE_BLEND_COVERAGE) |
	       BIT(DRM_MODE_BLEND_PIXEL_NONE);
}

static int mtk_disp_blender_bind(struct device *dev, struct device *master, void *data)
{
	return 0;
}

static void mtk_disp_blender_unbind(struct device *dev, struct device *master, void *data)
{
}

static const struct component_ops mtk_disp_blender_component_ops = {
	.bind	= mtk_disp_blender_bind,
	.unbind = mtk_disp_blender_unbind,
};

static int mtk_disp_blender_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_blender *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs), "failed to ioremap blender\n");

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk), "failed to get blender clk\n");

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret)
		dev_dbg(dev, "No mediatek,gce-client-reg\n");
#endif
	platform_set_drvdata(pdev, priv);

	ret = component_add(dev, &mtk_disp_blender_component_ops);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add component\n");

	return 0;
}

static void mtk_disp_blender_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_disp_blender_component_ops);
}

static const struct of_device_id mtk_disp_blender_driver_dt_match[] = {
	{ .compatible = "mediatek,mt8196-blender" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_disp_blender_driver_dt_match);

struct platform_driver mtk_disp_blender_driver = {
	.probe		= mtk_disp_blender_probe,
	.remove		= mtk_disp_blender_remove,
	.driver		= {
		.name	= "mediatek-disp-blender",
		.of_match_table = mtk_disp_blender_driver_dt_match,
	},
};
