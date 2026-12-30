// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2024 MediaTek Inc.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk_apu_pwr.h>
#include "mtk_apu_top.h"

static int mtk_apu_top_probe(struct platform_device *pdev)
{
	const struct apupwr_plat_data *pwr_data = of_device_get_match_data(&pdev->dev);

	dev_dbg(&pdev->dev, "%s ++\n", __func__);

	if (!pwr_data)
		return dev_err_probe(&pdev->dev, -ENODEV, "no platform data found\n");

	devm_pm_runtime_enable(&pdev->dev);
	dev_dbg(&pdev->dev, "%s pm_runtime_enable done\n", __func__);

	return pwr_data->probe(pdev);
}

static void mtk_apu_top_remove(struct platform_device *pdev)
{
	const struct apupwr_plat_data *pwr_data = of_device_get_match_data(&pdev->dev);

	if (pwr_data->remove)
		pwr_data->remove(pdev);
}

/*
 * No runtime-PM callbacks: the platform code makes apu_top_3 a member of the
 * APU power domain it provides, so a runtime get/put on this device is a vote
 * on that domain, and the domain's power_on/power_off are the only callers of
 * the APU top power SMCs after probe.
 */
static const struct of_device_id of_match_mtk_apu_top[] = {
	{ .compatible = "mt8196,apu-top-3", .data = &mt8196_plat_data },
	{},
};
MODULE_DEVICE_TABLE(of, of_match_mtk_apu_top);

static struct platform_driver mtk_apu_top_drv = {
	.probe = mtk_apu_top_probe,
	.remove = mtk_apu_top_remove,
	.driver = {
		.name = "apu_top_3",
		.of_match_table = of_match_mtk_apu_top,
	},
};
module_platform_driver(mtk_apu_top_drv);

int mtk_apu_get_rpc_status(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apupwr_plat_data *pwr_data;

	if (dev->driver != &mtk_apu_top_drv.driver) {
		dev_err(dev, "Device not supported by MTK APU TOP driver\n");
		return -EINVAL;
	}

	pwr_data = of_device_get_match_data(dev);
	if (!pwr_data->get_rpc_status) {
		dev_err(dev, "No get_rpc_status function defined for this platform\n");
		return -EINVAL;
	}

	return pwr_data->get_rpc_status(pdev);
}
EXPORT_SYMBOL_NS(mtk_apu_get_rpc_status, "MTK_APU_PWR");

int mtk_apu_get_rpc_pwr_status(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apupwr_plat_data *pwr_data;

	if (dev->driver != &mtk_apu_top_drv.driver) {
		dev_err(dev, "Device not supported by MTK APU TOP driver\n");
		return -EINVAL;
	}

	pwr_data = of_device_get_match_data(dev);

	if (!pwr_data->get_rpc_pwr_status) {
		dev_err(dev, "No get_rpc_pwr_status function defined for this platform\n");
		return -EINVAL;
	}

	return pwr_data->get_rpc_pwr_status(pdev);
}
EXPORT_SYMBOL_NS(mtk_apu_get_rpc_pwr_status, "MTK_APU_PWR");

MODULE_SOFTDEP("pre: mtk-apu-mailbox");

MODULE_DESCRIPTION("MediaTek APU Power Driver");
MODULE_LICENSE("GPL");
