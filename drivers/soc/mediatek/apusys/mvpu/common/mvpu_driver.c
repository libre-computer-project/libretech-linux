// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "mvpu_plat.h"

/*
 * Reduced to the platform data that mvpu_config_init()/mvpu_config_remove()
 * read (core-num, the preemption level). The command handler and its
 * apusys_register_device(), the secure image load (mvpu25_sec), the command
 * validation (mvpu25_valid), the IPI and the sysfs nodes are not ported.
 */
static int mvpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	if (mvpu_platdata_init(pdev)) {
		dev_info(dev, "%s: get plat info fail\n", __func__);
		return -EINVAL;
	}
	dev_info(dev, "%s: get plat info pass\n", __func__);

	return 0;
}

static struct platform_driver mvpu_driver = {
	.probe = mvpu_probe,
	.driver = {
		.name = "mtk_mvpu",
	}
};

static int __init mvpu_init(void)
{
	mvpu_driver.driver.of_match_table = mvpu_plat_get_device();

	return platform_driver_register(&mvpu_driver);
}

static void __exit mvpu_exit(void)
{
	platform_driver_unregister(&mvpu_driver);
}

module_init(mvpu_init);
module_exit(mvpu_exit);
MODULE_DESCRIPTION("APU MVPU Driver");
MODULE_LICENSE("GPL");
