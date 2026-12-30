// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rockchip hardware spinlock driver
 *
 * Each lock is one register with a 4-bit owner. A write takes effect only while
 * the owner is 0; writing 0 always releases it.
 */

#include <linux/clk.h>
#include <linux/hwspinlock.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "hwspinlock_internal.h"

#define RK_HWSPINLOCK_NUM	64
#define RK_HWSPINLOCK_OWNER	GENMASK(3, 0)
/* Linux; another processor sharing the locks has to use another number */
#define RK_HWSPINLOCK_LINUX	1

static int rockchip_hwspinlock_trylock(struct hwspinlock *lock)
{
	void __iomem *addr = lock->priv;

	/*
	 * The core's spinlock keeps other Linux users out while a lock is held,
	 * but a lock left held by an earlier kernel would read back as ours.
	 */
	if (readl(addr) & RK_HWSPINLOCK_OWNER)
		return 0;

	writel(RK_HWSPINLOCK_LINUX, addr);

	return (readl(addr) & RK_HWSPINLOCK_OWNER) == RK_HWSPINLOCK_LINUX;
}

static void rockchip_hwspinlock_unlock(struct hwspinlock *lock)
{
	writel(0, lock->priv);
}

static const struct hwspinlock_ops rockchip_hwspinlock_ops = {
	.trylock	= rockchip_hwspinlock_trylock,
	.unlock		= rockchip_hwspinlock_unlock,
};

static int rockchip_hwspinlock_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hwspinlock_device *bank;
	void __iomem *base;
	struct clk *clk;
	int i;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get the clock\n");

	bank = devm_kzalloc(dev, struct_size(bank, lock, RK_HWSPINLOCK_NUM), GFP_KERNEL);
	if (!bank)
		return -ENOMEM;

	for (i = 0; i < RK_HWSPINLOCK_NUM; i++)
		bank->lock[i].priv = base + i * sizeof(u32);

	return devm_hwspin_lock_register(dev, bank, &rockchip_hwspinlock_ops, 0,
					 RK_HWSPINLOCK_NUM);
}

static const struct of_device_id rockchip_hwspinlock_ids[] = {
	{ .compatible = "rockchip,rk3568-hwspinlock" },
	{ .compatible = "rockchip,rk3588-hwspinlock" },
	{ }
};
MODULE_DEVICE_TABLE(of, rockchip_hwspinlock_ids);

static struct platform_driver rockchip_hwspinlock_driver = {
	.probe = rockchip_hwspinlock_probe,
	.driver = {
		.name = "rockchip_hwspinlock",
		.of_match_table = rockchip_hwspinlock_ids,
	},
};
module_platform_driver(rockchip_hwspinlock_driver);

MODULE_DESCRIPTION("Rockchip hardware spinlock driver");
MODULE_LICENSE("GPL");
