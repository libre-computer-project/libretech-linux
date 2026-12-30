// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8196 OVLSYS EXDMA: the memory read engine of one overlay layer.
 *
 * Ported from the ChromeOS driver (chromeos-6.6
 * drivers/gpu/drm/mediatek/mtk_disp_exdma.c, Nancy Lin, MediaTek) without its
 * secure-buffer path and MMQoS bandwidth requests. The SMI larb is optional:
 * with no larb driver bound, the larb clock is listed among the EXDMA clocks
 * and all of them are enabled together.
 */

#include <drm/drm_blend.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mtk_plane.h"

#define DISP_REG_OVL_EXDMA_EN_CON		0xc
#define OVL_EXDMA_OP_8BIT_MODE				BIT(4)
#define OVL_EXDMA_HG_FOVL_CK_ON				BIT(8)
#define OVL_EXDMA_HF_FOVL_CK_ON				BIT(10)
#define DISP_REG_OVL_EXDMA_DATAPATH_CON		0x014
#define OVL_EXDMA_DATAPATH_CON_LAYER_SMI_ID_EN		BIT(0)
#define OVL_EXDMA_DATAPATH_CON_GCLAST_EN		BIT(24)
#define OVL_EXDMA_DATAPATH_CON_HDR_GCLAST_EN		BIT(25)
#define DISP_REG_OVL_EXDMA_EN			0x020
#define OVL_EXDMA_EN					BIT(0)
#define DISP_REG_OVL_EXDMA_RST			0x024
#define OVL_EXDMA_RST					BIT(0)
#define DISP_REG_OVL_EXDMA_ROI_SIZE		0x030
#define DISP_REG_OVL_EXDMA_L0_EN		0x040
#define OVL_EXDMA_L0_EN					BIT(0)
#define DISP_REG_OVL_EXDMA_L0_OFFSET		0x044
#define DISP_REG_OVL_EXDMA_SRC_SIZE		0x048
#define DISP_REG_OVL_EXDMA_L0_CLRFMT		0x050
#define OVL_EXDMA_CON_FLD_CLRFMT			GENMASK(3, 0)
#define OVL_EXDMA_CON_CLRFMT_MAN			BIT(4)
#define OVL_EXDMA_CON_FLD_CLRFMT_NB			GENMASK(9, 8)
#define OVL_EXDMA_CON_CLRFMT_NB_10_BIT			BIT(8)
#define OVL_EXDMA_CON_BYTE_SWAP				BIT(16)
#define OVL_EXDMA_CON_RGB_SWAP				BIT(17)
#define OVL_EXDMA_CON_CLRFMT_RGB565			0x000
#define OVL_EXDMA_CON_CLRFMT_RGB888			0x001
#define OVL_EXDMA_CON_CLRFMT_BGRA8888			0x002
#define OVL_EXDMA_CON_CLRFMT_ABGR8888			0x003
#define OVL_EXDMA_CON_CLRFMT_UYVY			0x004
#define OVL_EXDMA_CON_CLRFMT_YUYV			0x005
#define OVL_EXDMA_CON_CLRFMT_BGR565			(0x000 | OVL_EXDMA_CON_BYTE_SWAP)
#define OVL_EXDMA_CON_CLRFMT_BGR888			(0x001 | OVL_EXDMA_CON_BYTE_SWAP)
#define OVL_EXDMA_CON_CLRFMT_RGBA8888			(0x002 | OVL_EXDMA_CON_BYTE_SWAP)
#define OVL_EXDMA_CON_CLRFMT_ARGB8888			(0x003 | OVL_EXDMA_CON_BYTE_SWAP)
#define OVL_EXDMA_CON_CLRFMT_PBGRA8888			(0x003 | OVL_EXDMA_CON_CLRFMT_MAN)
#define OVL_EXDMA_CON_CLRFMT_PARGB8888			(OVL_EXDMA_CON_CLRFMT_PBGRA8888 | \
							 OVL_EXDMA_CON_BYTE_SWAP)
#define OVL_EXDMA_CON_CLRFMT_PRGBA8888			(OVL_EXDMA_CON_CLRFMT_PBGRA8888 | \
							 OVL_EXDMA_CON_RGB_SWAP)
#define OVL_EXDMA_CON_CLRFMT_PABGR8888			(OVL_EXDMA_CON_CLRFMT_PBGRA8888 | \
							 OVL_EXDMA_CON_RGB_SWAP | \
							 OVL_EXDMA_CON_BYTE_SWAP)
#define DISP_REG_OVL_EXDMA_RDMA0_CTRL		0x100
#define OVL_EXDMA_RDMA0_EN				BIT(0)
#define DISP_REG_OVL_EXDMA_RDMA_BURST_CON1	0x1f4
#define OVL_EXDMA_RDMA_BURST_CON1_BURST16_EN		BIT(28)
#define OVL_EXDMA_RDMA_BURST_CON1_DDR_EN		BIT(30)
#define OVL_EXDMA_RDMA_BURST_CON1_DDR_ACK_EN		BIT(31)
#define DISP_REG_OVL_EXDMA_DUMMY_REG		0x200
#define OVL_EXDMA_EXT_DDR_EN_OPT			BIT(2)
#define OVL_EXDMA_FORCE_EXT_DDR_EN			BIT(3)
#define DISP_REG_OVL_EXDMA_GDRDY_PRD		0x208
#define DISP_REG_OVL_EXDMA_PITCH_MSB		0x2f0
#define OVL_EXDMA_L0_SRC_PITCH_MSB_MASK			GENMASK(3, 0)
#define DISP_REG_OVL_EXDMA_PITCH		0x2f4
#define OVL_EXDMA_L0_CONST_BLD				BIT(28)
#define OVL_EXDMA_L0_SRC_PITCH_MASK			GENMASK(15, 0)
#define DISP_REG_OVL_EXDMA_L0_GUSER_EXT		0x2fc
#define OVL_EXDMA_RDMA0_L0_VCSEL			BIT(5)
#define DISP_REG_OVL_EXDMA_CON			0x300
#define OVL_EXDMA_CON_FLD_INT_MTX_SEL			GENMASK(19, 16)
#define OVL_EXDMA_CON_INT_MTX_BT601_TO_RGB		(6 << 16)
#define OVL_EXDMA_CON_INT_MTX_BT709_TO_RGB		(7 << 16)
#define OVL_EXDMA_CON_INT_MTX_EN			BIT(27)
#define DISP_REG_OVL_EXDMA_ADDR			0xf40
#define DISP_REG_OVL_EXDMA_MOUT			0xff0
#define OVL_EXDMA_MOUT_OUT_DATA				BIT(0)
#define OVL_EXDMA_MOUT_BGCLR_OUT			BIT(1)

#define OVL_EXDMA_MAX_SIZE			8191

static const u32 formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_BGRA8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGBX8888,
	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_BGR888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_BGR565,
	DRM_FORMAT_UYVY,
	DRM_FORMAT_YUYV,
	DRM_FORMAT_XRGB2101010,
	DRM_FORMAT_ARGB2101010,
	DRM_FORMAT_RGBX1010102,
	DRM_FORMAT_RGBA1010102,
	DRM_FORMAT_XBGR2101010,
	DRM_FORMAT_ABGR2101010,
	DRM_FORMAT_BGRX1010102,
	DRM_FORMAT_BGRA1010102,
};

struct mtk_disp_exdma {
	void __iomem		*regs;
	struct clk_bulk_data	*clks;
	int			num_clks;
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

static unsigned int mtk_disp_exdma_fmt_convert(unsigned int fmt, unsigned int blend_mode)
{
	bool premul = blend_mode == DRM_MODE_BLEND_PREMULTI;
	unsigned int nb = is_10bit_rgb(fmt) ? OVL_EXDMA_CON_CLRFMT_NB_10_BIT : 0;

	/* DRM_FORMAT: bit 32->0, OVL_FMT: bit 0->32 */
	switch (fmt) {
	default:
	case DRM_FORMAT_RGB565:
		return OVL_EXDMA_CON_CLRFMT_RGB565;
	case DRM_FORMAT_BGR565:
		return OVL_EXDMA_CON_CLRFMT_BGR565;
	case DRM_FORMAT_RGB888:
		return OVL_EXDMA_CON_CLRFMT_RGB888;
	case DRM_FORMAT_BGR888:
		return OVL_EXDMA_CON_CLRFMT_BGR888;
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_RGBA8888:
	case DRM_FORMAT_RGBA1010102:
	case DRM_FORMAT_RGBX1010102:
		return (premul ? OVL_EXDMA_CON_CLRFMT_PABGR8888 :
				 OVL_EXDMA_CON_CLRFMT_ABGR8888) | nb;
	case DRM_FORMAT_BGRX8888:
	case DRM_FORMAT_BGRA8888:
	case DRM_FORMAT_BGRA1010102:
	case DRM_FORMAT_BGRX1010102:
		return (premul ? OVL_EXDMA_CON_CLRFMT_PARGB8888 :
				 OVL_EXDMA_CON_CLRFMT_ARGB8888) | nb;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_ARGB2101010:
	case DRM_FORMAT_XRGB2101010:
		return (premul ? OVL_EXDMA_CON_CLRFMT_PBGRA8888 :
				 OVL_EXDMA_CON_CLRFMT_BGRA8888) | nb;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_ABGR2101010:
	case DRM_FORMAT_XBGR2101010:
		return (premul ? OVL_EXDMA_CON_CLRFMT_PRGBA8888 :
				 OVL_EXDMA_CON_CLRFMT_RGBA8888) | nb;
	case DRM_FORMAT_UYVY:
		return OVL_EXDMA_CON_CLRFMT_UYVY;
	case DRM_FORMAT_YUYV:
		return OVL_EXDMA_CON_CLRFMT_YUYV;
	}
}

void mtk_disp_exdma_start(struct device *dev)
{
	struct mtk_disp_exdma *priv = dev_get_drvdata(dev);

	writel(OVL_EXDMA_DATAPATH_CON_LAYER_SMI_ID_EN |
	       OVL_EXDMA_DATAPATH_CON_HDR_GCLAST_EN |
	       OVL_EXDMA_DATAPATH_CON_GCLAST_EN,
	       priv->regs + DISP_REG_OVL_EXDMA_DATAPATH_CON);
	writel(OVL_EXDMA_EN, priv->regs + DISP_REG_OVL_EXDMA_EN);
}

void mtk_disp_exdma_stop(struct device *dev)
{
	struct mtk_disp_exdma *priv = dev_get_drvdata(dev);

	writel(0, priv->regs + DISP_REG_OVL_EXDMA_EN);
	writel(0, priv->regs + DISP_REG_OVL_EXDMA_DATAPATH_CON);
	writel(OVL_EXDMA_RST, priv->regs + DISP_REG_OVL_EXDMA_RST);
	writel(0, priv->regs + DISP_REG_OVL_EXDMA_RST);
}

void mtk_disp_exdma_layer_config(struct device *dev, struct mtk_plane_state *state,
				 struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_exdma *priv = dev_get_drvdata(dev);
	struct mtk_plane_pending_state *pending = &state->pending;
	const struct drm_format_info *fmt_info = drm_format_info(pending->format);
	bool csc_enable = fmt_info ? fmt_info->is_yuv : false;
	unsigned int blend_mode = DRM_MODE_BLEND_PIXEL_NONE;
	unsigned int val;

	if (!pending->enable || !pending->height || !pending->width ||
	    pending->x > OVL_EXDMA_MAX_SIZE || pending->y > OVL_EXDMA_MAX_SIZE) {
		mtk_ddp_write_mask(cmdq_pkt, 0, &priv->cmdq_reg, priv->regs,
				   DISP_REG_OVL_EXDMA_RDMA0_CTRL, OVL_EXDMA_RDMA0_EN);
		mtk_ddp_write_mask(cmdq_pkt, 0, &priv->cmdq_reg, priv->regs,
				   DISP_REG_OVL_EXDMA_L0_EN, OVL_EXDMA_L0_EN);
		return;
	}

	mtk_ddp_write(cmdq_pkt, pending->height << 16 | pending->width, &priv->cmdq_reg,
		      priv->regs, DISP_REG_OVL_EXDMA_ROI_SIZE);
	mtk_ddp_write(cmdq_pkt, pending->height << 16 | pending->width, &priv->cmdq_reg,
		      priv->regs, DISP_REG_OVL_EXDMA_SRC_SIZE);
	mtk_ddp_write(cmdq_pkt, pending->y << 16 | pending->x, &priv->cmdq_reg, priv->regs,
		      DISP_REG_OVL_EXDMA_L0_OFFSET);
	mtk_ddp_write(cmdq_pkt, pending->addr, &priv->cmdq_reg, priv->regs,
		      DISP_REG_OVL_EXDMA_ADDR);

	if (state->base.fb && state->base.fb->format->has_alpha)
		blend_mode = state->base.pixel_blend_mode;

	val = pending->pitch;
	if (blend_mode == DRM_MODE_BLEND_PIXEL_NONE)
		val |= OVL_EXDMA_L0_CONST_BLD;
	mtk_ddp_write_mask(cmdq_pkt, val, &priv->cmdq_reg, priv->regs, DISP_REG_OVL_EXDMA_PITCH,
			   OVL_EXDMA_L0_CONST_BLD | OVL_EXDMA_L0_SRC_PITCH_MASK);
	mtk_ddp_write_mask(cmdq_pkt, pending->pitch >> 16, &priv->cmdq_reg, priv->regs,
			   DISP_REG_OVL_EXDMA_PITCH_MSB, OVL_EXDMA_L0_SRC_PITCH_MSB_MASK);

	val = pending->color_encoding == DRM_COLOR_YCBCR_BT601 ?
	      OVL_EXDMA_CON_INT_MTX_BT601_TO_RGB : OVL_EXDMA_CON_INT_MTX_BT709_TO_RGB;
	if (csc_enable)
		val |= OVL_EXDMA_CON_INT_MTX_EN;
	mtk_ddp_write_mask(cmdq_pkt, val, &priv->cmdq_reg, priv->regs, DISP_REG_OVL_EXDMA_CON,
			   OVL_EXDMA_CON_FLD_INT_MTX_SEL | OVL_EXDMA_CON_INT_MTX_EN);

	val = mtk_disp_exdma_fmt_convert(pending->format, blend_mode);
	mtk_ddp_write_mask(cmdq_pkt, val, &priv->cmdq_reg, priv->regs,
			   DISP_REG_OVL_EXDMA_L0_CLRFMT,
			   OVL_EXDMA_CON_RGB_SWAP | OVL_EXDMA_CON_BYTE_SWAP |
			   OVL_EXDMA_CON_CLRFMT_MAN | OVL_EXDMA_CON_FLD_CLRFMT |
			   OVL_EXDMA_CON_FLD_CLRFMT_NB);

	mtk_ddp_write_mask(cmdq_pkt, OVL_EXDMA_RDMA0_EN, &priv->cmdq_reg, priv->regs,
			   DISP_REG_OVL_EXDMA_RDMA0_CTRL, OVL_EXDMA_RDMA0_EN);
	mtk_ddp_write_mask(cmdq_pkt, OVL_EXDMA_L0_EN, &priv->cmdq_reg, priv->regs,
			   DISP_REG_OVL_EXDMA_L0_EN, OVL_EXDMA_L0_EN);
}

static void mtk_disp_exdma_update_bits(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

void mtk_disp_exdma_config(struct device *dev)
{
	struct mtk_disp_exdma *priv = dev_get_drvdata(dev);

	/* SRT mode: let the EXDMA switch DRAM power dynamically */
	mtk_disp_exdma_update_bits(priv->regs + DISP_REG_OVL_EXDMA_RDMA_BURST_CON1,
				   OVL_EXDMA_RDMA_BURST_CON1_BURST16_EN |
				   OVL_EXDMA_RDMA_BURST_CON1_DDR_EN |
				   OVL_EXDMA_RDMA_BURST_CON1_DDR_ACK_EN,
				   OVL_EXDMA_RDMA_BURST_CON1_BURST16_EN |
				   OVL_EXDMA_RDMA_BURST_CON1_DDR_ACK_EN);

	/* request DDR and wait for its ack before reading DRAM */
	writel(OVL_EXDMA_EXT_DDR_EN_OPT | OVL_EXDMA_FORCE_EXT_DDR_EN,
	       priv->regs + DISP_REG_OVL_EXDMA_DUMMY_REG);

	mtk_disp_exdma_update_bits(priv->regs + DISP_REG_OVL_EXDMA_MOUT,
				   OVL_EXDMA_MOUT_BGCLR_OUT | OVL_EXDMA_MOUT_OUT_DATA,
				   OVL_EXDMA_MOUT_BGCLR_OUT);

	writel(GENMASK(31, 0), priv->regs + DISP_REG_OVL_EXDMA_GDRDY_PRD);
	writel(OVL_EXDMA_HG_FOVL_CK_ON | OVL_EXDMA_HF_FOVL_CK_ON | OVL_EXDMA_OP_8BIT_MODE,
	       priv->regs + DISP_REG_OVL_EXDMA_EN_CON);
	writel(OVL_EXDMA_RDMA0_L0_VCSEL, priv->regs + DISP_REG_OVL_EXDMA_L0_GUSER_EXT);
}

const u32 *mtk_disp_exdma_get_formats(struct device *dev)
{
	return formats;
}

size_t mtk_disp_exdma_get_num_formats(struct device *dev)
{
	return ARRAY_SIZE(formats);
}

int mtk_disp_exdma_clk_enable(struct device *dev)
{
	struct mtk_disp_exdma *priv = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(priv->num_clks, priv->clks);
}

void mtk_disp_exdma_clk_disable(struct device *dev)
{
	struct mtk_disp_exdma *priv = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);
}

static int mtk_disp_exdma_bind(struct device *dev, struct device *master, void *data)
{
	return 0;
}

static void mtk_disp_exdma_unbind(struct device *dev, struct device *master, void *data)
{
}

static const struct component_ops mtk_disp_exdma_component_ops = {
	.bind	= mtk_disp_exdma_bind,
	.unbind = mtk_disp_exdma_unbind,
};

static int mtk_disp_exdma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *larb_node;
	struct mtk_disp_exdma *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs), "failed to ioremap exdma\n");

	priv->num_clks = devm_clk_bulk_get_all(dev, &priv->clks);
	if (priv->num_clks < 0)
		return dev_err_probe(dev, priv->num_clks, "failed to get exdma clocks\n");

	larb_node = of_parse_phandle(dev->of_node, "mediatek,larb", 0);
	if (larb_node) {
		struct platform_device *larb_pdev = of_find_device_by_node(larb_node);

		of_node_put(larb_node);
		if (!larb_pdev)
			return -EPROBE_DEFER;
		device_link_add(dev, &larb_pdev->dev, DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS);
		put_device(&larb_pdev->dev);
	}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret)
		dev_dbg(dev, "No mediatek,gce-client-reg\n");
#endif
	platform_set_drvdata(pdev, priv);

	pm_runtime_enable(dev);

	ret = component_add(dev, &mtk_disp_exdma_component_ops);
	if (ret) {
		pm_runtime_disable(dev);
		return dev_err_probe(dev, ret, "Failed to add component\n");
	}

	return 0;
}

static void mtk_disp_exdma_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_disp_exdma_component_ops);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_disp_exdma_driver_dt_match[] = {
	{ .compatible = "mediatek,mt8196-exdma" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_disp_exdma_driver_dt_match);

struct platform_driver mtk_disp_exdma_driver = {
	.probe = mtk_disp_exdma_probe,
	.remove = mtk_disp_exdma_remove,
	.driver = {
		.name = "mediatek-disp-exdma",
		.of_match_table = mtk_disp_exdma_driver_dt_match,
	},
};
