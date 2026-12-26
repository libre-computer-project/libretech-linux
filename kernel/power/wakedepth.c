// SPDX-License-Identifier: GPL-2.0
/*
 * The suspend depth decision (power-and-wake policy A4, A6, FSM1).
 *
 * For each device armed for wakeup, the platform provider says whether it
 * wakes the requested sleep (deep, PM_SUSPEND_MEM) and, when not, whether it
 * wakes s2idle or a variant of deep. Then:
 *
 *  - an arm the kernel made by default never moves the depth; if it cannot
 *    wake the sleep it is dropped for that suspend;
 *  - a user arm (device_wakeup_user()) that cannot wake deep moves the
 *    suspend to s2idle when it wakes that, or asks for deep's variant when
 *    it wakes that; with several, the shallowest any of them needs wins;
 *  - one that no sleep serves is dropped, and the suspend goes ahead;
 *  - an unknown entry leaves the depth alone, and so does having no
 *    provider at all.
 *
 * Each move and drop is one line in the log naming the device (A6).
 */

#define pr_fmt(fmt) "PM: wake depth: " fmt

#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/pm_wakedepth.h>
#include <linux/pm_wakeup.h>
#include <linux/printk.h>

#include "power.h"

static DEFINE_MUTEX(wake_depth_lock);
static const struct pm_wake_depth_ops *wake_depth_ops;
static int wake_depth_applied = -1;	/* the variant armed, or -1 */

int pm_wake_depth_register(const struct pm_wake_depth_ops *ops)
{
	int ret = 0;

	if (!ops || !ops->classify)
		return -EINVAL;
	if (ops->apply && !ops->clear)
		return -EINVAL;

	mutex_lock(&wake_depth_lock);
	if (wake_depth_ops) {
		pr_warn("%s refused: %s is the provider\n", ops->name,
			wake_depth_ops->name);
		ret = -EBUSY;
	} else {
		wake_depth_ops = ops;
		pr_info("provider %s\n", ops->name);
	}
	mutex_unlock(&wake_depth_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(pm_wake_depth_register);

void pm_wake_depth_unregister(const struct pm_wake_depth_ops *ops)
{
	mutex_lock(&wake_depth_lock);
	if (wake_depth_ops == ops)
		wake_depth_ops = NULL;
	mutex_unlock(&wake_depth_lock);
}
EXPORT_SYMBOL_GPL(pm_wake_depth_unregister);

/*
 * Called by enter_state() with system_transition_mutex held, after the state
 * is validated and before anything is frozen or prepared. Returns the state
 * to enter; a variant it chose is armed through the provider and must be
 * disarmed with pm_wake_depth_finish().
 */
suspend_state_t pm_wake_depth_decide(suspend_state_t state)
{
	const struct pm_wake_depth_ops *ops;
	struct wakeup_source *ws;
	bool to_idle = false;
	int variant = -1, idx;

	if (state != PM_SUSPEND_MEM)
		return state;

	mutex_lock(&wake_depth_lock);
	ops = wake_depth_ops;
	if (!ops)
		goto out;

	idx = wakeup_sources_read_lock();
	for_each_wakeup_source(ws) {
		/* ws->dev is the wakeup class device; the armed device is its parent */
		struct device *dev = ws->dev ? ws->dev->parent : NULL;
		enum pm_wake_verdict deep, idle;
		bool user;
		int v = -1, vi = -1;

		if (!dev || !device_may_wakeup(dev))
			continue;
		deep = ops->classify(dev, PM_SUSPEND_MEM, &v);
		if (deep == PM_WAKE_YES || deep == PM_WAKE_UNKNOWN)
			continue;

		user = device_wakeup_user(dev);
		idle = ops->classify(dev, PM_SUSPEND_TO_IDLE, &vi);
		if (!user) {
			pr_info("%s: kernel-armed, cannot wake deep: dropped for this suspend\n",
				dev_name(dev));
			continue;
		}
		if (deep == PM_WAKE_VARIANT && ops->apply) {
			if (variant >= 0 && variant != v) {
				/* two variants cannot both be entered: the lighter sleep */
				if (idle == PM_WAKE_YES) {
					pr_info("%s: needs deep variant %d, %d is chosen: s2idle\n",
						dev_name(dev), v, variant);
					to_idle = true;
				} else {
					pr_info("%s: needs deep variant %d, %d is chosen: dropped\n",
						dev_name(dev), v, variant);
				}
				continue;
			}
			variant = v;
			pr_info("%s: user-armed, wakes deep in variant %d\n",
				dev_name(dev), v);
			continue;
		}
		if (idle == PM_WAKE_YES) {
			pr_info("%s: user-armed, cannot wake deep: s2idle\n",
				dev_name(dev));
			to_idle = true;
		} else {
			pr_info("%s: user-armed, wakes no sleep: dropped\n",
				dev_name(dev));
		}
	}
	wakeup_sources_read_unlock(idx);

	if (to_idle) {
		if (variant >= 0)
			pr_info("variant %d not used: s2idle is shallower\n", variant);
		state = PM_SUSPEND_TO_IDLE;
		goto out;
	}
	if (variant >= 0) {
		int ret = ops->apply(variant);

		if (ret) {
			pr_warn("variant %d not armed (%d): deep\n", variant, ret);
		} else {
			wake_depth_applied = variant;
			pr_info("deep, variant %d\n", variant);
		}
	}
out:
	mutex_unlock(&wake_depth_lock);
	return state;
}

/* After the resume, or when the suspend was aborted: disarm the variant. */
void pm_wake_depth_finish(void)
{
	mutex_lock(&wake_depth_lock);
	if (wake_depth_applied >= 0 && wake_depth_ops && wake_depth_ops->clear)
		wake_depth_ops->clear(wake_depth_applied);
	wake_depth_applied = -1;
	mutex_unlock(&wake_depth_lock);
}
