// SPDX-License-Identifier: GPL-2.0
/*
 * CPU latency request while APU commands are in flight.
 *
 * A thread that sleeps through a command of a few hundred microseconds lets
 * its CPU reach core-off or cluster-off, whose exit latencies on MT8196 are
 * 107 to 325 us, and the command's completion then waits for that wake-up.
 * While at least one command is in flight, mdw therefore holds a global CPU
 * latency request below every idle state but WFI.
 *
 * The request is taken before a command's mailbox send and dropped
 * MDW_LAT_HOLD_MS after the last command in flight has completed, so that
 * back-to-back commands do not toggle it. It is dropped at once when the
 * switch is turned off, when the system prepares to suspend or hibernate,
 * when no command has been sent or completed for MDW_LAT_STUCK_MS while
 * commands are in flight (the APU is not answering), and when the device
 * goes away. /sys/class/misc/apusys/sched/cpu_latency_qos is the switch,
 * on by default; cpu_latency_qos_held shows whether the request is held.
 *
 * The same in-flight count carries a DRAM bandwidth vote on the APU's
 * interconnect path (the "interconnects" property of the mdw rpmsg node,
 * MDLA to EMI). With DVFSRC START the DRAM follows the votes, and no other
 * consumer votes while the CPUs only wait for the APU: a language model's
 * decode then ran 9 % slower. The vote is dropped MDW_BW_HOLD_MS after the
 * last completion, long enough to bridge the CPU work between two tokens'
 * commands, and in every case the latency request is dropped (switch off,
 * suspend, stuck, device gone). sched/dram_vote is its switch, on by
 * default; sched/dram_vote_held shows whether it is on the path. No
 * "interconnects" property: no vote.
 */

#include <linux/interconnect.h>
#include <linux/jiffies.h>
#include <linux/lockdep.h>
#include <linux/mutex.h>
#include <linux/rpmsg.h>
#include <linux/pm_qos.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#include "mdw_cmn.h"

/* Below the shortest exit latency of any MT8196 idle state but WFI (107 us, cpu-off). */
#define MDW_LAT_QOS_US		50
#define MDW_LAT_HOLD_MS		2
#define MDW_LAT_STUCK_MS	10000U

/*
 * DRAM vote: 772 units of 64 MB/s, peak and average, as the CPU frequency
 * driver votes for a busy cluster; the peak alone takes the DVFSRC to its
 * top DRAM level (8528 MT/s).
 */
#define MDW_BW_KBPS		(772 * 64 * 1000)
#define MDW_BW_HOLD_MS		50

/* Hold the request and the vote exactly when they are wanted. */
static void mdw_lat_apply(struct mdw_device *mdev)
{
	bool live, want, held;

	lockdep_assert_held(&mdev->lat_mtx);

	live = !mdev->lat_suspended && !mdev->lat_stuck && !mdev->lat_dead;
	want = mdev->lat_enable && live && (mdev->lat_inflight || mdev->lat_linger);
	held = cpu_latency_qos_request_active(&mdev->lat_req);
	if (want && !held)
		cpu_latency_qos_add_request(&mdev->lat_req, MDW_LAT_QOS_US);
	else if (!want && held)
		cpu_latency_qos_remove_request(&mdev->lat_req);

	want = mdev->bw_path && mdev->bw_enable && live &&
	       (mdev->lat_inflight || mdev->bw_linger);
	if (want != mdev->bw_on) {
		u32 bw = want ? MDW_BW_KBPS : 0;

		if (!icc_set_bw(mdev->bw_path, bw, bw))
			mdev->bw_on = want;
	}
}

static void mdw_lat_work(struct work_struct *work)
{
	struct mdw_device *mdev = container_of(to_delayed_work(work), struct mdw_device, lat_wk);

	mutex_lock(&mdev->lat_mtx);
	/* A get or put since this work was queued has queued it again. */
	if (!mdev->lat_inflight) {
		unsigned long bw_end = mdev->lat_last + msecs_to_jiffies(MDW_BW_HOLD_MS);

		if (time_after_eq(jiffies, mdev->lat_last + msecs_to_jiffies(MDW_LAT_HOLD_MS)))
			mdev->lat_linger = false;
		if (time_after_eq(jiffies, bw_end))
			mdev->bw_linger = false;
		else if (mdev->bw_linger)
			mod_delayed_work(system_wq, &mdev->lat_wk, bw_end - jiffies);
	} else if (time_after_eq(jiffies, mdev->lat_last + msecs_to_jiffies(MDW_LAT_STUCK_MS))) {
		if (!mdev->lat_stuck)
			mdw_drv_warn("%u cmds in flight, none done for %u ms: dropping the CPU latency request and DRAM vote\n",
				     mdev->lat_inflight, MDW_LAT_STUCK_MS);
		mdev->lat_stuck = true;
	}
	mdw_lat_apply(mdev);
	mutex_unlock(&mdev->lat_mtx);
}

/* A command is about to be sent to the APU. */
void mdw_lat_get(struct mdw_device *mdev)
{
	mutex_lock(&mdev->lat_mtx);
	mdev->lat_inflight++;
	mdev->lat_stuck = false;
	mdev->lat_last = jiffies;
	mod_delayed_work(system_wq, &mdev->lat_wk, msecs_to_jiffies(MDW_LAT_STUCK_MS));
	mdw_lat_apply(mdev);
	mutex_unlock(&mdev->lat_mtx);
}

/* A command got by mdw_lat_get() completed, or was not sent after all. */
void mdw_lat_put(struct mdw_device *mdev)
{
	mutex_lock(&mdev->lat_mtx);
	if (!WARN_ON_ONCE(!mdev->lat_inflight))
		mdev->lat_inflight--;
	mdev->lat_stuck = false;
	mdev->lat_last = jiffies;
	if (!mdev->lat_inflight) {
		mdev->lat_linger = true;
		mdev->bw_linger = true;
		mod_delayed_work(system_wq, &mdev->lat_wk, msecs_to_jiffies(MDW_LAT_HOLD_MS));
	} else {
		mod_delayed_work(system_wq, &mdev->lat_wk, msecs_to_jiffies(MDW_LAT_STUCK_MS));
	}
	mdw_lat_apply(mdev);
	mutex_unlock(&mdev->lat_mtx);
}

void mdw_lat_set_enable(struct mdw_device *mdev, bool on)
{
	mutex_lock(&mdev->lat_mtx);
	mdev->lat_enable = on;
	mdw_lat_apply(mdev);
	mutex_unlock(&mdev->lat_mtx);
}

bool mdw_lat_enabled(struct mdw_device *mdev)
{
	return READ_ONCE(mdev->lat_enable);
}

bool mdw_lat_held(struct mdw_device *mdev)
{
	bool held;

	mutex_lock(&mdev->lat_mtx);
	held = cpu_latency_qos_request_active(&mdev->lat_req);
	mutex_unlock(&mdev->lat_mtx);

	return held;
}

void mdw_bw_set_enable(struct mdw_device *mdev, bool on)
{
	mutex_lock(&mdev->lat_mtx);
	mdev->bw_enable = on;
	mdw_lat_apply(mdev);
	mutex_unlock(&mdev->lat_mtx);
}

bool mdw_bw_enabled(struct mdw_device *mdev)
{
	return READ_ONCE(mdev->bw_enable);
}

bool mdw_bw_held(struct mdw_device *mdev)
{
	bool on;

	mutex_lock(&mdev->lat_mtx);
	on = mdev->bw_on;
	mutex_unlock(&mdev->lat_mtx);

	return on;
}

static int mdw_lat_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct mdw_device *mdev = container_of(nb, struct mdw_device, lat_pm_nb);
	bool suspended;

	switch (action) {
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
	case PM_SUSPEND_PREPARE:
		suspended = true;
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
	case PM_POST_SUSPEND:
		suspended = false;
		break;
	default:
		return NOTIFY_DONE;
	}

	mutex_lock(&mdev->lat_mtx);
	mdev->lat_suspended = suspended;
	mdw_lat_apply(mdev);
	mutex_unlock(&mdev->lat_mtx);

	return NOTIFY_OK;
}

void mdw_lat_init(struct mdw_device *mdev)
{
	mutex_init(&mdev->lat_mtx);
	INIT_DELAYED_WORK(&mdev->lat_wk, mdw_lat_work);
	mdev->lat_enable = true;
	mdev->bw_enable = true;
	/* the rpmsg device's node is the DT's apu-mdw-rpmsg channel */
	mdev->bw_path = of_icc_get(&mdev->rpdev->dev, NULL);
	if (IS_ERR(mdev->bw_path)) {
		mdw_drv_warn("no interconnect path (%ld): no DRAM vote for APU commands\n",
			     PTR_ERR(mdev->bw_path));
		mdev->bw_path = NULL;
	}
	mdev->lat_pm_nb.notifier_call = mdw_lat_pm_notify;
	if (register_pm_notifier(&mdev->lat_pm_nb))
		mdw_drv_warn("no PM notifier: the CPU latency request is not dropped for suspend\n");
}

/* After the last command path and the sysfs files are gone. */
void mdw_lat_deinit(struct mdw_device *mdev)
{
	unregister_pm_notifier(&mdev->lat_pm_nb);
	mutex_lock(&mdev->lat_mtx);
	mdev->lat_dead = true;
	mdw_lat_apply(mdev);
	mutex_unlock(&mdev->lat_mtx);
	cancel_delayed_work_sync(&mdev->lat_wk);
	/* lat_dead took the vote off above; nothing can put it back now */
	icc_put(mdev->bw_path);
	mutex_destroy(&mdev->lat_mtx);
}
