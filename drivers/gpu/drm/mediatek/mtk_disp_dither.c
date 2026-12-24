// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek display DITHER.
 *
 * The block used to be driven from mtk_ddp_comp.c with no platform driver
 * of its own, so its device never bound and fw_devlink kept the power
 * controller's sync_state() pending forever: unused power domains stayed
 * on after boot. It now has a component driver, like CCORR and GAMMA.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"

#define DISP_REG_DITHER_EN			0x0000
#define DITHER_EN				BIT(0)
#define DISP_REG_DITHER_CFG			0x0020
#define DITHER_RELAY_MODE			BIT(0)
#define DITHER_ENGINE_EN			BIT(1)
#define DISP_REG_DITHER_SIZE			0x0030

struct mtk_disp_dither {
	struct clk *clk;
	void __iomem *regs;
	struct cmdq_client_reg cmdq_reg;
};

int mtk_dither_clk_enable(struct device *dev)
{
	struct mtk_disp_dither *dither = dev_get_drvdata(dev);

	return clk_prepare_enable(dither->clk);
}

void mtk_dither_clk_disable(struct device *dev)
{
	struct mtk_disp_dither *dither = dev_get_drvdata(dev);

	clk_disable_unprepare(dither->clk);
}

void mtk_dither_config(struct device *dev, unsigned int w,
		       unsigned int h, unsigned int vrefresh,
		       unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_dither *dither = dev_get_drvdata(dev);

	mtk_ddp_write(cmdq_pkt, w << 16 | h, &dither->cmdq_reg, dither->regs,
		      DISP_REG_DITHER_SIZE);
	mtk_ddp_write(cmdq_pkt, DITHER_RELAY_MODE, &dither->cmdq_reg,
		      dither->regs, DISP_REG_DITHER_CFG);
	mtk_dither_set_common(dither->regs, &dither->cmdq_reg, bpc,
			      DISP_REG_DITHER_CFG, DITHER_ENGINE_EN, cmdq_pkt);
}

void mtk_dither_start(struct device *dev)
{
	struct mtk_disp_dither *dither = dev_get_drvdata(dev);

	writel(DITHER_EN, dither->regs + DISP_REG_DITHER_EN);
}

void mtk_dither_stop(struct device *dev)
{
	struct mtk_disp_dither *dither = dev_get_drvdata(dev);

	writel_relaxed(0x0, dither->regs + DISP_REG_DITHER_EN);
}

static int mtk_disp_dither_bind(struct device *dev, struct device *master,
				void *data)
{
	return 0;
}

static void mtk_disp_dither_unbind(struct device *dev, struct device *master,
				   void *data)
{
}

static const struct component_ops mtk_disp_dither_component_ops = {
	.bind	= mtk_disp_dither_bind,
	.unbind	= mtk_disp_dither_unbind,
};

static int mtk_disp_dither_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_dither *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get dither clk\n");

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to ioremap dither\n");

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret)
		dev_dbg(dev, "get mediatek,gce-client-reg fail!\n");
#endif

	platform_set_drvdata(pdev, priv);

	ret = component_add(dev, &mtk_disp_dither_component_ops);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add component\n");

	return 0;
}

static void mtk_disp_dither_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_disp_dither_component_ops);
}

static const struct of_device_id mtk_disp_dither_driver_dt_match[] = {
	{ .compatible = "mediatek,mt8167-disp-dither" },
	{ .compatible = "mediatek,mt8183-disp-dither" },
	{},
};
MODULE_DEVICE_TABLE(of, mtk_disp_dither_driver_dt_match);

struct platform_driver mtk_disp_dither_driver = {
	.probe		= mtk_disp_dither_probe,
	.remove		= mtk_disp_dither_remove,
	.driver		= {
		.name	= "mediatek-disp-dither",
		.of_match_table = mtk_disp_dither_driver_dt_match,
	},
};
