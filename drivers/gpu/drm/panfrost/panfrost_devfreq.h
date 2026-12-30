/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright 2019 Collabora ltd. */

#ifndef __PANFROST_DEVFREQ_H__
#define __PANFROST_DEVFREQ_H__

#include <linux/devfreq.h>
#include <linux/spinlock.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>

struct devfreq;
struct thermal_cooling_device;

struct panfrost_device;

/*
 * Load check interval. Longer than one 60 Hz frame, so that a single frame at
 * the lowest clock does not look like a full load.
 */
#define PANFROST_POLLING_MS 25

/*
 * Idle time before suspend. Longer than one 60 Hz frame, so that steady drawing
 * does not suspend. No shorter than the polling interval: polling starts over
 * at every resume, so if the GPU suspended between frames before the first
 * poll, the clock would never change.
 */
#define PANFROST_AUTOSUSPEND_MS 30

/*
 * Time from a resume to an extra load check. Longer than a light frame takes at
 * the lowest clock, so that only a heavy one raises the clock early.
 */
#define PANFROST_WAKE_CHECK_MS 12

struct panfrost_devfreq {
	struct devfreq *devfreq;
	struct delayed_work wake_work;
	bool early_check; /* wake_work is reading the load; under devfreq->lock */
	bool last_empty; /* no job ran in the last polling window */
	struct thermal_cooling_device *cooling;
	struct devfreq_simple_ondemand_data gov_data;
	bool opp_of_table_added;

	unsigned long current_frequency;
	unsigned long fast_rate;

	ktime_t busy_time;
	ktime_t idle_time;
	ktime_t time_last_update;
	int busy_count;
	/*
	 * Protect busy_time, idle_time, time_last_update and busy_count
	 * because these can be updated concurrently between multiple jobs.
	 */
	spinlock_t lock;
};

int panfrost_devfreq_init(struct panfrost_device *pfdev);
void panfrost_devfreq_fini(struct panfrost_device *pfdev);

void panfrost_devfreq_resume(struct panfrost_device *pfdev);
void panfrost_devfreq_suspend(struct panfrost_device *pfdev);
void panfrost_devfreq_cancel_wake_work(struct panfrost_device *pfdev);

void panfrost_devfreq_record_busy(struct panfrost_devfreq *devfreq);
void panfrost_devfreq_record_idle(struct panfrost_devfreq *devfreq);

#endif /* __PANFROST_DEVFREQ_H__ */
