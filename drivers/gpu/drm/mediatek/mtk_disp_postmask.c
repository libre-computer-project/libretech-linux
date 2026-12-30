// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek display POSTMASK.
 *
 * The block used to be driven from mtk_ddp_comp.c with no platform driver
 * of its own, so its device never bound and fw_devlink kept the power
 * controller's sync_state() pending forever: unused power domains stayed
 * on after boot. It now has a component driver, like DITHER and CCORR.
 * The driver runs it in relay mode, as before.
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

#define DISP_REG_POSTMASK_EN			0x0000
#define POSTMASK_EN				BIT(0)
#define DISP_REG_POSTMASK_CFG			0x0020
#define POSTMASK_RELAY_MODE			BIT(0)
#define DISP_REG_POSTMASK_SIZE			0x0030

struct mtk_disp_postmask {
	struct clk *clk;
	void __iomem *regs;
	struct cmdq_client_reg cmdq_reg;
};

int mtk_postmask_clk_enable(struct device *dev)
{
	struct mtk_disp_postmask *postmask = dev_get_drvdata(dev);

	return clk_prepare_enable(postmask->clk);
}

void mtk_postmask_clk_disable(struct device *dev)
{
	struct mtk_disp_postmask *postmask = dev_get_drvdata(dev);

	clk_disable_unprepare(postmask->clk);
}

void mtk_postmask_config(struct device *dev, unsigned int w,
			 unsigned int h, unsigned int vrefresh,
			 unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_postmask *postmask = dev_get_drvdata(dev);

	mtk_ddp_write(cmdq_pkt, w << 16 | h, &postmask->cmdq_reg,
		      postmask->regs, DISP_REG_POSTMASK_SIZE);
	mtk_ddp_write(cmdq_pkt, POSTMASK_RELAY_MODE, &postmask->cmdq_reg,
		      postmask->regs, DISP_REG_POSTMASK_CFG);
}

void mtk_postmask_start(struct device *dev)
{
	struct mtk_disp_postmask *postmask = dev_get_drvdata(dev);

	writel(POSTMASK_EN, postmask->regs + DISP_REG_POSTMASK_EN);
}

void mtk_postmask_stop(struct device *dev)
{
	struct mtk_disp_postmask *postmask = dev_get_drvdata(dev);

	writel_relaxed(0x0, postmask->regs + DISP_REG_POSTMASK_EN);
}

static int mtk_disp_postmask_bind(struct device *dev, struct device *master,
				  void *data)
{
	return 0;
}

static void mtk_disp_postmask_unbind(struct device *dev, struct device *master,
				     void *data)
{
}

static const struct component_ops mtk_disp_postmask_component_ops = {
	.bind	= mtk_disp_postmask_bind,
	.unbind	= mtk_disp_postmask_unbind,
};

static int mtk_disp_postmask_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_postmask *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get postmask clk\n");

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to ioremap postmask\n");

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret)
		dev_dbg(dev, "get mediatek,gce-client-reg fail!\n");
#endif

	platform_set_drvdata(pdev, priv);

	ret = component_add(dev, &mtk_disp_postmask_component_ops);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add component\n");

	return 0;
}

static void mtk_disp_postmask_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_disp_postmask_component_ops);
}

static const struct of_device_id mtk_disp_postmask_driver_dt_match[] = {
	{ .compatible = "mediatek,mt8192-disp-postmask" },
	{},
};
MODULE_DEVICE_TABLE(of, mtk_disp_postmask_driver_dt_match);

struct platform_driver mtk_disp_postmask_driver = {
	.probe		= mtk_disp_postmask_probe,
	.remove		= mtk_disp_postmask_remove,
	.driver		= {
		.name	= "mediatek-disp-postmask",
		.of_match_table = mtk_disp_postmask_driver_dt_match,
	},
};
