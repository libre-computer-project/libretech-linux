// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fits the RK3568's CPU voltages to the chip; see opp.c for the corrections.
 *
 * cpufreq-dt fills the CPU's operating points and starts to use them right after,
 * and it does so again if it is bound again. So this waits for its policy:
 *
 *   - The policy comes later: its notifier runs before the governor starts and
 *     before the energy model is made. No other code changes the rate yet.
 *   - The policy is there already: a cpufreq transition without a change of the
 *     rate keeps the governor out meanwhile. The energy model is updated after.
 *   - The policy never comes: nothing happens.
 *
 * The policy and the operating points stay across CPU hotplug and system sleep,
 * and so do the corrections.
 *
 * The rate limit of the RK3568J is a frequency request. Its operating points stay
 * enabled: cpufreq has copied the rates, and could no longer set a disabled one.
 *
 * There is no way to unload this: the operating points are corrected then, and a
 * second correction would add to the first.
 */

#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/energy_model.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/limits.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/units.h>

#include <soc/rockchip/rockchip_opp.h>

static struct rockchip_opp_fix rockchip_opp_cpu_fix;
static unsigned int rockchip_opp_cpu_last_mhz;
static struct freq_qos_request rockchip_opp_cpu_limit;

/* The policy whose operating points are corrected; the lock is for it and the limit */
static struct cpufreq_policy *rockchip_opp_cpu_policy;
static DEFINE_MUTEX(rockchip_opp_cpu_lock);

/* With the policy's lock held. @live: the policy is in use already. */
static int rockchip_opp_cpu_fit(struct cpufreq_policy *policy, bool live)
{
	struct cpufreq_freqs freqs = { .old = policy->cur, .new = policy->cur };
	struct device *dev = get_cpu_device(policy->cpu);
	int ret;

	guard(mutex)(&rockchip_opp_cpu_lock);

	/* The notifier has done it already */
	if (rockchip_opp_cpu_policy)
		return 0;

	if (rockchip_opp_cpu_last_mhz != UINT_MAX) {
		ret = freq_qos_add_request(&policy->constraints, &rockchip_opp_cpu_limit,
					   FREQ_QOS_MAX,
					   rockchip_opp_cpu_last_mhz * KHZ_PER_MHZ);
		if (ret < 0)
			goto err;
	}

	if (live)
		cpufreq_freq_transition_begin(policy, &freqs);
	ret = rockchip_opp_apply(dev, &rockchip_opp_cpu_fix, clk_get_rate(policy->clk));
	if (live)
		cpufreq_freq_transition_end(policy, &freqs, 0);
	if (ret)
		goto err;

	rockchip_opp_cpu_policy = policy;
	dev_info(dev, "OTP: voltages fitted to the chip\n");

	return 0;

err:
	if (freq_qos_request_active(&rockchip_opp_cpu_limit))
		freq_qos_remove_request(&rockchip_opp_cpu_limit);
	dev_err(dev, "OTP: voltages stay those for the slowest chips: %d\n", ret);

	return ret;
}

static int rockchip_opp_cpu_notify(struct notifier_block *nb, unsigned long event,
				   void *data)
{
	struct cpufreq_policy *policy = data;

	if (event == CPUFREQ_CREATE_POLICY && cpumask_test_cpu(0, policy->related_cpus)) {
		rockchip_opp_cpu_fit(policy, false);
	} else if (event == CPUFREQ_REMOVE_POLICY) {
		guard(mutex)(&rockchip_opp_cpu_lock);

		if (rockchip_opp_cpu_policy == policy) {
			if (freq_qos_request_active(&rockchip_opp_cpu_limit))
				freq_qos_remove_request(&rockchip_opp_cpu_limit);
			rockchip_opp_cpu_policy = NULL;
		}
	}

	return NOTIFY_OK;
}

static struct notifier_block rockchip_opp_cpu_nb = {
	.notifier_call = rockchip_opp_cpu_notify,
};

static int rockchip_opp_cpu_probe(struct platform_device *pdev)
{
	struct device *dev = get_cpu_device(0);
	int ret;

	if (!dev)
		return -ENODEV;

	ret = rockchip_opp_read(dev, ROCKCHIP_OPP_CPU, &rockchip_opp_cpu_fix);
	if (ret)
		return ret;

	/* The limit is a frequency request here, and no disabled operating points */
	rockchip_opp_cpu_last_mhz = rockchip_opp_cpu_fix.last_mhz;
	rockchip_opp_cpu_fix.last_mhz = UINT_MAX;

	ret = cpufreq_register_notifier(&rockchip_opp_cpu_nb, CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return ret;

	struct cpufreq_policy *policy __free(put_cpufreq_policy) = cpufreq_cpu_get(0);
	if (!policy)
		return 0;

	scoped_guard(cpufreq_policy_write, policy) {
		if (policy_is_inactive(policy) || rockchip_opp_cpu_fit(policy, true))
			return 0;
	}

	/* Without the model there is nothing to update; it is made from the new voltages */
	if (em_pd_get(dev) && em_dev_update_chip_binning(dev))
		dev_warn(dev, "OTP: the energy model has the old voltages\n");

	return 0;
}

static struct platform_driver rockchip_opp_cpu_driver = {
	.probe = rockchip_opp_cpu_probe,
	.driver = {
		.name = "rockchip-opp-cpu",
		.suppress_bind_attrs = true,
	},
};

static int __init rockchip_opp_cpu_init(void)
{
	struct platform_device *pdev;
	int ret;

	if (!of_machine_is_compatible("rockchip,rk3568"))
		return -ENODEV;

	ret = platform_driver_register(&rockchip_opp_cpu_driver);
	if (ret)
		return ret;

	pdev = platform_device_register_simple("rockchip-opp-cpu", PLATFORM_DEVID_NONE,
					       NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&rockchip_opp_cpu_driver);
		return PTR_ERR(pdev);
	}

	return 0;
}
module_init(rockchip_opp_cpu_init);

/* Loads the module with the OTP. This driver does not bind to it. */
static const struct of_device_id rockchip_opp_cpu_of_match[] __maybe_unused = {
	{ .compatible = "rockchip,rk3568-otp" },
	{ }
};
MODULE_DEVICE_TABLE(of, rockchip_opp_cpu_of_match);

MODULE_DESCRIPTION("Rockchip RK3568 CPU voltages from the OTP");
MODULE_LICENSE("GPL");
