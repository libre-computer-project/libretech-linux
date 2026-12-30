/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __ROCKET_DEVFREQ_H__
#define __ROCKET_DEVFREQ_H__

#include <linux/devfreq.h>
#include <linux/ktime.h>
#include <linux/mutex_types.h>
#include <linux/spinlock_types.h>
#include <linux/types.h>

struct regulator;
struct rocket_core;

/* All 0 for a core without operating points */
struct rocket_devfreq {
	struct devfreq *devfreq;
	struct devfreq_dev_profile profile;
	struct regulator *supply;
	/* The lowest rate, for while the core is off. 0 until the clock is set up. */
	unsigned long park_rate;

	/* Protects what follows. A job starts, and the core goes on or off, under it. */
	struct mutex lock;
	/* The rate that the core should have, and the one that its clock has */
	unsigned long rate;
	unsigned long clk_rate;
	/* The supply has the voltage for this rate, which is never below clk_rate */
	unsigned long volt_rate;
	bool on;

	/* Protects what follows, for the end of a job, which does not take the mutex */
	spinlock_t load_lock;
	bool busy;
	/* Since the load was read last, or since the core came on */
	ktime_t busy_time;
	ktime_t idle_time;
	ktime_t last_update;
};

int rocket_devfreq_register(void);
void rocket_devfreq_unregister(void);
int rocket_devfreq_init(struct rocket_core *core);
void rocket_devfreq_fini(struct rocket_core *core);
int rocket_devfreq_park(struct rocket_core *core);
void rocket_devfreq_unpark(struct rocket_core *core);
void rocket_devfreq_job_start(struct rocket_core *core);
void rocket_devfreq_job_end(struct rocket_core *core);

#endif
