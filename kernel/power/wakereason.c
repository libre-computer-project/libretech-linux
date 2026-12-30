// SPDX-License-Identifier: GPL-2.0
/*
 * The one wake reason (include/linux/pm_wakereason.h; power-and-wake policy
 * FSM5, WS2). /sys/power/wake_reason reads
 *
 *   start <cause>		until the first sleep: the bootloader's
 *				/chosen/u-boot,reset-cause
 *   wake <source>		the always-on firmware's record
 *   wake irq <n> <name>	the first wakeup interrupt (pm_wakeup_irq)
 *   wake unknown		neither
 *
 * One line in the log says the same at each wake. A suspend that did not sleep
 * changes nothing.
 */

#define pr_fmt(fmt) "PM: " fmt

#include <linux/export.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakereason.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>

#include "power.h"

static DEFINE_MUTEX(wake_reason_lock);
static char wake_reason[64];
static char wake_reported[32];	/* by the firmware, for this sleep */

/**
 * pm_wake_reason_report - say what the always-on firmware recorded
 * @source: the source that ended this sleep, e.g. "rtc"
 *
 * Process context, while the devices resume. The first report of a sleep wins.
 */
void pm_wake_reason_report(const char *source)
{
	mutex_lock(&wake_reason_lock);
	if (!wake_reported[0])
		strscpy(wake_reported, source);
	mutex_unlock(&wake_reason_lock);
}
EXPORT_SYMBOL_GPL(pm_wake_reason_report);

void pm_wake_reason_begin(void)
{
	mutex_lock(&wake_reason_lock);
	wake_reported[0] = '\0';
	mutex_unlock(&wake_reason_lock);
}

static void wake_reason_irq(unsigned int irq)
{
	struct irq_desc *desc = irq_to_desc(irq);
	const char *name = "";
	unsigned long flags;

	if (!desc)
		return;

	raw_spin_lock_irqsave(&desc->lock, flags);
	if (desc->action && desc->action->name)
		name = desc->action->name;
	scnprintf(wake_reason, sizeof(wake_reason), "wake irq %u %s", irq, name);
	raw_spin_unlock_irqrestore(&desc->lock, flags);
}

/* The system slept and is awake. */
void pm_wake_reason_end(void)
{
	unsigned int irq = pm_wakeup_irq();

	mutex_lock(&wake_reason_lock);
	strscpy(wake_reason, "wake unknown");
	if (wake_reported[0])
		scnprintf(wake_reason, sizeof(wake_reason), "wake %s", wake_reported);
	else if (irq)
		wake_reason_irq(irq);
	pr_info("%s\n", wake_reason);
	mutex_unlock(&wake_reason_lock);
}

ssize_t pm_wake_reason_show(char *buf)
{
	ssize_t ret = -ENODATA;

	mutex_lock(&wake_reason_lock);
	if (wake_reason[0])
		ret = sysfs_emit(buf, "%s\n", wake_reason);
	mutex_unlock(&wake_reason_lock);

	return ret;
}

static int __init wake_reason_start(void)
{
	const char *cause;

	if (of_chosen &&
	    !of_property_read_string(of_chosen, "u-boot,reset-cause", &cause)) {
		mutex_lock(&wake_reason_lock);
		scnprintf(wake_reason, sizeof(wake_reason), "start %s", cause);
		pr_info("%s\n", wake_reason);
		mutex_unlock(&wake_reason_lock);
	}

	return 0;
}
core_initcall(wake_reason_start);
