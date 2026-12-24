/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The suspend depth decision (power-and-wake policy A4): a wake source the
 * user armed (device_wakeup_user()) that cannot wake the requested sleep moves
 * the suspend to the deepest lighter sleep that it can; an arm a kernel
 * default made never moves it. Taken once per suspend, before any device is
 * prepared, from a platform provider's table of which source wakes which
 * sleep (policy W2).
 *
 * A provider may also offer a variant of a sleep, which it applies just
 * before entering it and clears after (RK3399's deep-keeper: PSCI
 * SYSTEM_SUSPEND takes no variant argument, so the firmware is told by a SiP
 * call beforehand). A variant is chosen only for a user arm that needs it.
 */

#ifndef _LINUX_PM_WAKEDEPTH_H
#define _LINUX_PM_WAKEDEPTH_H

#include <linux/errno.h>
#include <linux/suspend.h>

struct device;

enum pm_wake_verdict {
	PM_WAKE_UNKNOWN,	/* no entry: leaves the depth alone */
	PM_WAKE_NO,		/* cannot wake this sleep */
	PM_WAKE_YES,		/* wakes this sleep */
	PM_WAKE_VARIANT,	/* wakes it only in the variant *variant names */
};

struct pm_wake_depth_ops {
	const char *name;
	/* state: PM_SUSPEND_MEM or PM_SUSPEND_TO_IDLE */
	enum pm_wake_verdict (*classify)(struct device *dev,
					 suspend_state_t state, int *variant);
	/* arm the variant for the next entry; 0 or a negative errno */
	int (*apply)(int variant);
	/* disarm it: after the resume, or when the suspend is aborted */
	void (*clear)(int variant);
};

#ifdef CONFIG_PM_WAKE_DEPTH
int pm_wake_depth_register(const struct pm_wake_depth_ops *ops);
void pm_wake_depth_unregister(const struct pm_wake_depth_ops *ops);
#else
static inline int pm_wake_depth_register(const struct pm_wake_depth_ops *ops)
{
	return -EOPNOTSUPP;
}

static inline void pm_wake_depth_unregister(const struct pm_wake_depth_ops *ops)
{
}
#endif

#endif /* _LINUX_PM_WAKEDEPTH_H */
