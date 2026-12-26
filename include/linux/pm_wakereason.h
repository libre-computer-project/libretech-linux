/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The one wake reason (/sys/power/wake_reason): what ended the last sleep, or
 * what started this boot.
 *
 * A driver of always-on firmware that records what woke the system reports the
 * source here while the devices resume. Without a report the reason is the
 * first wakeup interrupt, and without one of those it is unknown: never a
 * source that was only armed.
 */

#ifndef _LINUX_PM_WAKEREASON_H
#define _LINUX_PM_WAKEREASON_H

#ifdef CONFIG_SUSPEND
void pm_wake_reason_report(const char *source);
#else
static inline void pm_wake_reason_report(const char *source) {}
#endif

#endif /* _LINUX_PM_WAKEREASON_H */
