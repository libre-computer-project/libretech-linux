// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2018 MediaTek Inc.
 *
 * Author: Jerry-ch Chen <jerry-ch.chen@mediatek.com>
 *
 * Platform glue for FDVT 4.0. The three video nodes live in
 * mtk_fd40_nodes.c and the job execution in mtk_fd40_hw.c. This driver
 * does not talk to the SCP.
 */

#include <linux/clk.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include "mtk_fd.h"

static int mtk_fd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_fd_dev *fd;
	int irq, ret;

	fd = devm_kzalloc(dev, sizeof(*fd), GFP_KERNEL);
	if (!fd)
		return -ENOMEM;

	dev_set_drvdata(dev, fd);
	fd->dev = dev;

	/*
	 * Level-low interrupt. Its handler acts only while a job runs, which
	 * is when the clock is on: acknowledging it reads a register.
	 */
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	fd->irq = irq;

	fd->fd_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(fd->fd_base))
		return PTR_ERR(fd->fd_base);

	fd->fd_clk = devm_clk_get(dev, "fd");
	if (IS_ERR(fd->fd_clk))
		return PTR_ERR(fd->fd_clk);

	mutex_init(&fd->lock);

	ret = mtk_fd40_hw_init(fd);
	if (ret) {
		mutex_destroy(&fd->lock);
		return ret;
	}
	pm_runtime_enable(dev);

	ret = mtk_fd40_nodes_register(fd);
	if (ret) {
		pm_runtime_disable(dev);
		mtk_fd40_hw_fini(fd);
		mutex_destroy(&fd->lock);
		return ret;
	}

	return 0;
}

static void mtk_fd_remove(struct platform_device *pdev)
{
	struct mtk_fd_dev *fd = dev_get_drvdata(&pdev->dev);

	mtk_fd40_nodes_unregister(fd);
	mtk_fd40_hw_fini(fd);
	pm_runtime_disable(&pdev->dev);
	mutex_destroy(&fd->lock);
}

static int mtk_fd_suspend(struct device *dev)
{
	struct mtk_fd_dev *fd = dev_get_drvdata(dev);

	if (pm_runtime_suspended(dev))
		return 0;

	clk_disable_unprepare(fd->fd_clk);
	return 0;
}

static int mtk_fd_resume(struct device *dev)
{
	struct mtk_fd_dev *fd = dev_get_drvdata(dev);
	int ret;

	if (pm_runtime_suspended(dev))
		return 0;

	ret = clk_prepare_enable(fd->fd_clk);
	if (ret < 0)
		return ret;
	return 0;
}

static int mtk_fd_runtime_suspend(struct device *dev)
{
	struct mtk_fd_dev *fd = dev_get_drvdata(dev);

	clk_disable_unprepare(fd->fd_clk);
	return 0;
}

static int mtk_fd_runtime_resume(struct device *dev)
{
	struct mtk_fd_dev *fd = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(fd->fd_clk);
	if (ret < 0)
		return ret;
	return 0;
}

static const struct dev_pm_ops mtk_fd_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(mtk_fd_suspend, mtk_fd_resume)
	SET_RUNTIME_PM_OPS(mtk_fd_runtime_suspend, mtk_fd_runtime_resume, NULL)
};

static const struct of_device_id mtk_fd_of_ids[] = {
	{ .compatible = "mediatek,mt8183-fd", },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_fd_of_ids);

static struct platform_driver mtk_fd_driver = {
	.probe = mtk_fd_probe,
	.remove = mtk_fd_remove,
	.driver = {
		.name = "mtk-fd-4.0",
		.of_match_table = mtk_fd_of_ids,
		.pm = &mtk_fd_pm_ops,
	}
};
module_platform_driver(mtk_fd_driver);

MODULE_AUTHOR("Jerry-ch Chen <jerry-ch.chen@mediatek.com>");
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Mediatek FD driver");
