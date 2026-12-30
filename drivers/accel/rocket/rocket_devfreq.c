// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clock and voltage of an NPU core, from the operating points in the devicetree.
 *
 * A core without operating points keeps the clock that the devicetree or the
 * boot has set, and nothing in this file touches it.
 *
 * On the RK3568 the firmware makes the higher rates with a ring oscillator that
 * lies in the NPU's own power domain. The core's bus clocks come from the same
 * clock, and the power domain needs them to open and close its bus. So the ring
 * may only be in use while the domain is on: the core is put on its lowest rate,
 * which is a divider of a PLL outside the domain, before it can go off, and gets
 * its working rate back after it has come on. The voltage stays as it is, the
 * domain switches the supply itself.
 *
 * The firmware changes the rate in several steps, and nothing says that the core
 * may compute meanwhile. So the clock and the voltage change only between jobs. A
 * change that is asked for while a job runs waits for the next job's start.
 *
 * Nothing here waits for runtime PM: the runtime PM callbacks wait for the lock.
 */

#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq-governor.h>
#include <linux/err.h>
#include <linux/lockdep.h>
#include <linux/mutex.h>
#include <linux/pm_opp.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include <soc/rockchip/rockchip_opp.h>

#include "rocket_core.h"
#include "rocket_device.h"
#include "rocket_devfreq.h"

/* As long as the core stays on without a job, so a steady load is seen */
#define ROCKET_POLLING_MS	50

#define ROCKET_GOVERNOR		"rocket"

static struct rocket_core *rocket_devfreq_core(struct device *dev)
{
	struct rocket_device *rdev = dev_get_drvdata(dev);

	for (unsigned int i = 0; i < rdev->max_cores; i++) {
		if (rdev->cores[i].dev == dev)
			return &rdev->cores[i];
	}

	return NULL;
}

/* Adds the time since the last call to what the core has done since then */
static void rocket_devfreq_update_load(struct rocket_devfreq *rdf)
{
	ktime_t now = ktime_get();
	ktime_t passed = ktime_sub(now, rdf->last_update);

	lockdep_assert_held(&rdf->load_lock);

	if (rdf->busy)
		rdf->busy_time = ktime_add(rdf->busy_time, passed);
	else
		rdf->idle_time = ktime_add(rdf->idle_time, passed);

	rdf->last_update = now;
}

static void rocket_devfreq_reset_load(struct rocket_devfreq *rdf)
{
	lockdep_assert_held(&rdf->load_lock);

	rdf->busy_time = 0;
	rdf->idle_time = 0;
	rdf->last_update = ktime_get();
}

/* A core has one job at a time, so there is nothing to count */
static void rocket_devfreq_set_busy(struct rocket_devfreq *rdf, bool busy)
{
	guard(spinlock)(&rdf->load_lock);

	rocket_devfreq_update_load(rdf);
	WRITE_ONCE(rdf->busy, busy);
}

static int rocket_devfreq_set_clk(struct rocket_core *core, unsigned long rate)
{
	return clk_set_rate(core->clks[ROCKET_CLK_NPU].clk, rate);
}

static int rocket_devfreq_set_voltage(struct rocket_core *core, unsigned long rate)
{
	struct rocket_devfreq *rdf = &core->devfreq;
	struct dev_pm_opp_supply supply = {};
	int ret;

	if (rdf->volt_rate == rate)
		return 0;

	struct dev_pm_opp *opp __free(put_opp) =
		dev_pm_opp_find_freq_exact(core->dev, rate, true);

	if (IS_ERR(opp))
		return PTR_ERR(opp);

	ret = dev_pm_opp_get_supplies(opp, &supply);
	if (ret)
		return ret;

	ret = regulator_set_voltage_triplet(rdf->supply, supply.u_volt_min,
					    supply.u_volt, supply.u_volt_max);
	if (ret)
		return ret;

	rdf->volt_rate = rate;

	return 0;
}

/* The core must be on and have no job. */
static int rocket_devfreq_set_rate(struct rocket_core *core, unsigned long rate)
{
	struct rocket_devfreq *rdf = &core->devfreq;
	bool up = rate >= rdf->clk_rate;
	int ret;

	lockdep_assert_held(&rdf->lock);

	if (up) {
		ret = rocket_devfreq_set_voltage(core, rate);
		if (ret)
			return ret;
	}

	ret = rocket_devfreq_set_clk(core, rate);
	if (ret)
		return ret;

	rdf->clk_rate = rate;

	/* The old voltage is enough for the lower rate, so this is no error */
	if (!up && rocket_devfreq_set_voltage(core, rate))
		dev_warn(core->dev, "failed to lower the voltage for %lu Hz\n", rate);

	return 0;
}

static int rocket_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct rocket_core *core = rocket_devfreq_core(dev);
	struct rocket_devfreq *rdf;
	int ret = 0;
	bool lower;

	if (!core)
		return -ENODEV;

	rdf = &core->devfreq;

	struct dev_pm_opp *opp __free(put_opp) = devfreq_recommended_opp(dev, freq, flags);

	if (IS_ERR(opp))
		return PTR_ERR(opp);

	guard(mutex)(&rdf->lock);

	if (*freq == rdf->rate)
		return 0;

	lower = *freq < rdf->rate;

	if (!rdf->on) {
		/* The clock is parked, and any working voltage is enough for that */
		ret = rocket_devfreq_set_voltage(core, *freq);
		if (ret && lower) {
			dev_warn(dev, "failed to lower the voltage for %lu Hz\n", *freq);
			ret = 0;
		}
	} else if (!READ_ONCE(rdf->busy)) {
		ret = rocket_devfreq_set_rate(core, *freq);
	}

	/* It may be a thermal limit, so the next job tries a lower rate again */
	if (!ret || lower)
		rdf->rate = *freq;

	return ret;
}

static int rocket_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct rocket_core *core = rocket_devfreq_core(dev);
	struct rocket_devfreq *rdf;

	if (!core)
		return -ENODEV;

	rdf = &core->devfreq;

	guard(mutex)(&rdf->lock);
	*freq = rdf->on ? rdf->clk_rate : rdf->rate;

	return 0;
}

/* For a governor that follows the load. The time between two jobs is idle. */
static int rocket_devfreq_get_dev_status(struct device *dev,
					 struct devfreq_dev_status *status)
{
	struct rocket_core *core = rocket_devfreq_core(dev);
	struct rocket_devfreq *rdf;
	int ret;

	ret = rocket_devfreq_get_cur_freq(dev, &status->current_frequency);
	if (ret)
		return ret;

	rdf = &core->devfreq;

	guard(spinlock)(&rdf->load_lock);

	rocket_devfreq_update_load(rdf);
	status->busy_time = ktime_to_ns(rdf->busy_time);
	status->total_time = ktime_to_ns(ktime_add(rdf->busy_time, rdf->idle_time));
	/* last_update stays, so that no time is lost between two calls */
	rdf->busy_time = 0;
	rdf->idle_time = 0;

	return 0;
}

/*
 * Asks for the SoC's default rate at all times. The thermal zones and user space can
 * set a limit below it, and user space can choose another governor for the rates
 * above it.
 *
 * The jobs are short bursts. A governor that follows the load sees them too late, or
 * as a small load, and runs them slowly. That saves little: a job needs the same
 * number of cycles, the lower rates share one voltage, and a core that has finished
 * goes off.
 */
static int rocket_governor_get_target_freq(struct devfreq *df, unsigned long *freq)
{
	struct rocket_core *core = rocket_devfreq_core(df->dev.parent);

	if (!core)
		return -ENODEV;

	*freq = core->rdev->soc->default_rate;

	return 0;
}

static int rocket_governor_event_handler(struct devfreq *df, unsigned int event, void *data)
{
	if (event != DEVFREQ_GOV_START)
		return 0;

	guard(mutex)(&df->lock);

	return update_devfreq(df);
}

static struct devfreq_governor rocket_governor = {
	.name = ROCKET_GOVERNOR,
	.get_target_freq = rocket_governor_get_target_freq,
	.event_handler = rocket_governor_event_handler,
};

int rocket_devfreq_register(void)
{
	return devfreq_add_governor(&rocket_governor);
}

void rocket_devfreq_unregister(void)
{
	devfreq_remove_governor(&rocket_governor);
}

/* After this only the runtime PM callbacks set the clock. */
void rocket_devfreq_fini(struct rocket_core *core)
{
	if (core->devfreq.devfreq)
		devfreq_remove_device(core->devfreq.devfreq);
	core->devfreq.devfreq = NULL;
}

/* For a core without devfreq. The core must be on. */
static void rocket_devfreq_set_lowest(struct rocket_core *core)
{
	struct rocket_devfreq *rdf = &core->devfreq;

	guard(mutex)(&rdf->lock);

	/* If a job runs or this fails, the next job tries it */
	rdf->rate = rdf->park_rate;
	if (!READ_ONCE(rdf->busy) && rdf->clk_rate != rdf->rate &&
	    rocket_devfreq_set_rate(core, rdf->rate))
		dev_err(core->dev, "failed to set the lowest rate\n");
}

/* Called with the core on. The core gets its default rate, or a zone's limit. */
int rocket_devfreq_init(struct rocket_core *core)
{
	struct rocket_devfreq *rdf = &core->devfreq;
	struct device *dev = core->dev;
	unsigned long rate = 0;
	int ret;

	mutex_init(&rdf->lock);
	spin_lock_init(&rdf->load_lock);

	if (!device_property_present(dev, "operating-points-v2"))
		return 0;

	/*
	 * Not handed to the OPP core: that enables the only supply of a device at
	 * the first change and leaves it on, so it would never go off with the
	 * power domain.
	 */
	rdf->supply = devm_regulator_get(dev, "npu");
	if (IS_ERR(rdf->supply))
		return PTR_ERR(rdf->supply);

	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return ret;

	ret = rockchip_opp_adjust(dev, ROCKCHIP_OPP_NPU);
	if (ret)
		return ret;

	struct dev_pm_opp *opp __free(put_opp) = dev_pm_opp_find_freq_ceil(dev, &rate);

	if (IS_ERR(opp))
		return PTR_ERR(opp);

	scoped_guard(mutex, &rdf->lock) {
		ret = rocket_devfreq_set_rate(core, rate);
		if (ret)
			return ret;

		rdf->on = true;
		rdf->rate = rate;
		rdf->park_rate = rate;
	}

	scoped_guard(spinlock, &rdf->load_lock)
		rocket_devfreq_reset_load(rdf);

	rdf->profile.initial_freq = rate;
	rdf->profile.target = rocket_devfreq_target;
	rdf->profile.get_cur_freq = rocket_devfreq_get_cur_freq;
	rdf->profile.get_dev_status = rocket_devfreq_get_dev_status;
	rdf->profile.timer = DEVFREQ_TIMER_DELAYED;
	rdf->profile.polling_ms = ROCKET_POLLING_MS;
	rdf->profile.is_cooling_device = true;

	rdf->devfreq = devfreq_add_device(dev, &rdf->profile, ROCKET_GOVERNOR, NULL);
	if (IS_ERR(rdf->devfreq)) {
		ret = PTR_ERR(rdf->devfreq);
		rdf->devfreq = NULL;
		rocket_devfreq_set_lowest(core);
		return ret;
	}

	/* devfreq keeps quiet about it, but then nothing would slow down a hot NPU */
	if (!rdf->devfreq->cdev) {
		rocket_devfreq_fini(core);
		rocket_devfreq_set_lowest(core);
		return -ENODEV;
	}

	return 0;
}

static int rocket_devfreq_park_clk(struct rocket_core *core)
{
	struct rocket_devfreq *rdf = &core->devfreq;
	int ret;

	guard(mutex)(&rdf->lock);

	if (rdf->clk_rate != rdf->park_rate) {
		ret = rocket_devfreq_set_clk(core, rdf->park_rate);
		if (ret) {
			dev_err(core->dev, "failed to park the clock: %d\n", ret);
			return ret;
		}
		rdf->clk_rate = rdf->park_rate;
	}
	rdf->on = false;

	return 0;
}

static void rocket_devfreq_unpark_clk(struct rocket_core *core)
{
	struct rocket_devfreq *rdf = &core->devfreq;
	int ret;

	guard(mutex)(&rdf->lock);

	rdf->on = true;
	if (rdf->clk_rate == rdf->rate)
		return;

	ret = rocket_devfreq_set_rate(core, rdf->rate);
	if (ret)
		dev_err(core->dev, "failed to set %lu Hz: %d\n", rdf->rate, ret);
}

/* Call this before the core's power domain can go off. The core must have no job. */
int rocket_devfreq_park(struct rocket_core *core)
{
	struct rocket_devfreq *rdf = &core->devfreq;
	int ret;

	if (!rdf->park_rate)
		return 0;

	/* Nobody reads the load of a core that is off. This waits for a last read. */
	if (rdf->devfreq)
		devfreq_suspend_device(rdf->devfreq);

	ret = rocket_devfreq_park_clk(core);
	if (ret && rdf->devfreq)
		devfreq_resume_device(rdf->devfreq);

	return ret;
}

/*
 * Call this after the core's power domain has come on. If it fails, the core runs
 * at its lowest rate, for which any working voltage is enough.
 */
void rocket_devfreq_unpark(struct rocket_core *core)
{
	struct rocket_devfreq *rdf = &core->devfreq;

	if (!rdf->park_rate)
		return;

	rocket_devfreq_unpark_clk(core);

	scoped_guard(spinlock, &rdf->load_lock)
		rocket_devfreq_reset_load(rdf);

	if (rdf->devfreq)
		devfreq_resume_device(rdf->devfreq);
}

/*
 * Call this before a job starts, with the core on. It waits for a change of the
 * rate that is under way, and makes one that had to wait. If that fails, the job
 * runs at the old rate, which still has its voltage.
 */
void rocket_devfreq_job_start(struct rocket_core *core)
{
	struct rocket_devfreq *rdf = &core->devfreq;

	if (!rdf->park_rate)
		return;

	guard(mutex)(&rdf->lock);

	if (rdf->clk_rate != rdf->rate && rocket_devfreq_set_rate(core, rdf->rate))
		dev_err_ratelimited(core->dev, "failed to set %lu Hz for a job\n", rdf->rate);

	rocket_devfreq_set_busy(rdf, true);
}

/*
 * Call this when the core computes no more: the job has ended, or a reset has
 * stopped it. Once more does no harm. It must come before the job's fence
 * signals, which lets the next job start.
 */
void rocket_devfreq_job_end(struct rocket_core *core)
{
	if (core->devfreq.park_rate)
		rocket_devfreq_set_busy(&core->devfreq, false);
}
