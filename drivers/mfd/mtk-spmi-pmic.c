// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6363 / MT6373 SPMI PMIC parent driver
 *
 * Registers a regmap over SPMI and creates the PMIC's function devices
 * (regulators, AUXADC) from its device tree children. The children's
 * interrupts are mapped by the SPMI arbiter's own interrupt domain, so
 * this driver provides no interrupt controller.
 *
 * Probe does not access the PMIC: regmap init without a cache reads and
 * writes nothing.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

static const struct regmap_config mtk_spmi_pmic_regmap_config = {
	.reg_bits	= 16,
	.val_bits	= 8,
	.max_register	= 0xffff,
	.fast_io	= true,
};

static int mtk_spmi_pmic_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct regmap *regmap;

	/* The AUXADC child takes this regmap with dev_get_regmap(parent) */
	regmap = devm_regmap_init_spmi_ext(sdev, &mtk_spmi_pmic_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "Cannot initialize regmap\n");

	return devm_of_platform_populate(dev);
}

static const struct of_device_id mtk_spmi_pmic_of_match[] = {
	{ .compatible = "mediatek,mt6363" },
	{ .compatible = "mediatek,mt6373" },
	/* The MT6685 clock IC: the same SPMI parent for its RTC child */
	{ .compatible = "mediatek,mt6685" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_spmi_pmic_of_match);

static struct spmi_driver mtk_spmi_pmic_driver = {
	.driver = {
		.name = "mtk-spmi-pmic",
		.of_match_table = mtk_spmi_pmic_of_match,
	},
	.probe = mtk_spmi_pmic_probe,
};
module_spmi_driver(mtk_spmi_pmic_driver);

MODULE_DESCRIPTION("MediaTek MT6363/MT6373 SPMI PMIC driver");
MODULE_LICENSE("GPL");
