// SPDX-License-Identifier: GPL-2.0
/*
 * RK3399: which wake source wakes which sleep, for the suspend depth decision
 * (power-and-wake policy A4, W2).
 *
 * One entry: the console UART, UART2 (alias serial2). Its RX pin is in GPIO4,
 * which `deep` powers down with the oscillator stopped, so it cannot wake
 * `deep`. Libre Computer's BL31 offers the deep-keeper, `deep` with the
 * oscillator and PLLs kept while the M0 watches UART2 RX, armed for the next
 * SYSTEM_SUSPEND by a SiP call: then UART2 wakes that variant. A BL31
 * without it answers SMC_UNK to the query, and a user-armed console moves
 * the suspend to s2idle, where Linux's own UART wake works. Every other
 * source is unknown here and leaves the depth alone.
 */

#define pr_fmt(fmt) "rk3399-wake-depth: " fmt

#include <linux/arm-smccc.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/pm_wakedepth.h>
#include <linux/pm_wakereason.h>
#include <soc/rockchip/rockchip_sip.h>

#define RK3399_VARIANT_KEEPER	1

static bool rk3399_has_keeper;

static unsigned long rk3399_keeper_smc(unsigned long op)
{
	struct arm_smccc_res res;

	arm_smccc_smc(ROCKCHIP_SIP_SUSPEND_MODE, ROCKCHIP_SLEEP_KEEPER, op,
		      0, 0, 0, 0, 0, &res);
	return res.a0;
}

/* The armed device is the tty; its UART is the first ancestor with a node. */
static bool rk3399_is_console_uart(struct device *dev)
{
	int depth;

	for (depth = 0; dev && depth < 4; depth++, dev = dev->parent) {
		if (!dev->of_node)
			continue;
		return of_device_is_compatible(dev->of_node, "rockchip,rk3399-uart") &&
		       of_alias_get_id(dev->of_node, "serial") == 2;
	}
	return false;
}

static enum pm_wake_verdict rk3399_classify(struct device *dev,
					    suspend_state_t state, int *variant)
{
	if (!rk3399_is_console_uart(dev))
		return PM_WAKE_UNKNOWN;
	if (state == PM_SUSPEND_TO_IDLE)
		return PM_WAKE_YES;
	if (rk3399_has_keeper) {
		*variant = RK3399_VARIANT_KEEPER;
		return PM_WAKE_VARIANT;
	}
	return PM_WAKE_NO;
}

static int rk3399_apply(int variant)
{
	if (variant != RK3399_VARIANT_KEEPER)
		return -EINVAL;
	return rk3399_keeper_smc(ROCKCHIP_SLEEP_KEEPER_ARM) ? -EIO : 0;
}

/*
 * After the keeper's sleep: report what ended it, before disarming. BL31 keeps
 * the keeper's reason from its resume; 0 means the keeper did not wake the
 * board (the RTC, the PHY, the key: the wake reason is then pm_wakeup_irq) or
 * the suspend was aborted before the sleep.
 */
static void rk3399_clear(int variant)
{
	unsigned long reason = rk3399_keeper_smc(ROCKCHIP_SLEEP_KEEPER_REASON);

	if (reason == 1)
		pm_wake_reason_report("console");
	else if (reason == 0)
		pr_info("deep-keeper: another source woke the board, or the suspend was aborted\n");
	else
		pr_info("deep-keeper: no wake reason from BL31 (%#lx)\n", reason);
	rk3399_keeper_smc(ROCKCHIP_SLEEP_KEEPER_CLEAR);
}

static const struct pm_wake_depth_ops rk3399_wake_depth_ops = {
	.name		= "rk3399",
	.classify	= rk3399_classify,
	.apply		= rk3399_apply,
	.clear		= rk3399_clear,
};

static int __init rk3399_wake_depth_init(void)
{
	if (!of_machine_is_compatible("rockchip,rk3399"))
		return 0;
	if (arm_smccc_1_1_get_conduit() != SMCCC_CONDUIT_SMC)
		return 0;

	rk3399_has_keeper = !rk3399_keeper_smc(ROCKCHIP_SLEEP_KEEPER_QUERY);
	pr_info("console UART wakes deep %s\n",
		rk3399_has_keeper ? "in the BL31 deep-keeper" :
		"not at all (no deep-keeper): a user arm moves it to s2idle");
	return pm_wake_depth_register(&rk3399_wake_depth_ops);
}
late_initcall(rk3399_wake_depth_init);
