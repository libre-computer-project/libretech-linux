// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2019 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>
#include <linux/io.h>
#include <linux/irq_work.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pvclock_gtod.h>
#include <linux/random.h>
#include <linux/scmi_lc_vrtc.h>
#include <linux/suspend.h>
#include <linux/time64.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

/*
 * Kept time (optional): four words in share SRAM that the SoC keeps across a
 * WARM reset but not a power cut, at the location the open SC reports over
 * SCMI vendor protocol 0x84 (lc-vrtc, include/linux/scmi_lc_vrtc.h). Never at
 * an address a DT names: an SC that does not list 0x84 (the vendor BL30, an
 * older open SC) gives no kept time, and nothing is mapped. Layout: magic,
 * epoch low, epoch high, check = ~(magic ^ low ^ high). The location may
 * arrive before or after this device probes; this driver asks for it only
 * once its RTC is registered.
 *
 * The SC keeps the record. This driver is served only by an lc-vrtc SC that
 * says, in PROTOCOL_ATTRIBUTES bit 0, that it advances the record while it runs
 * and is its only writer: it reads the record live and hands a clock set to the
 * SC (lc_scmi_vrtc_set_time()), and writes nothing of its own. An SC that
 * answers 1.0, or 1.1 with that bit clear, is refused by lc-vrtc.c and reaches
 * this driver as an SC that lists no 0x84 at all: no kept time, the system
 * clock and the wake word only. So a valid record says that some boot set the
 * time.
 *
 * Known good: an
 * SC that claims bit 2 also keeps whether the record is known good, in its
 * magic ("VRTK" known good, "VRTN" not), as an RK805 keeps its bit 7. Only an
 * RTC write makes it known good: this RTC's set_time, and a send of a chip's
 * reading or of a clock that holds the chip's time, go as SET_TIME. Every
 * other send is a clock step and goes as MOVE_TIME, which moves the time and
 * keeps the state; over an invalid record (a power cut) it writes "VRTN". A
 * send that is an RTC write stays one until it lands (send_write). Both magics
 * are a record, for reading, carrying and the first run; RTC_VL_READ answers
 * invalid for "VRTN" as for no record. With bit 2 clear (every SC before it)
 * every send is a SET_TIME and only "VRTK" is a record, as before: a "VRTN" an
 * earlier SC left in this power session is no record to it.
 *
 * The keeper:
 *
 * - keep_work, on the first run after the SC's answer, compares the clock with
 *   the record as it then is. A clock more than MESON_VRTC_SET_SLACK ahead of
 *   a valid record was set by a battery chip, NTP or a user and is sent; one
 *   within it read this record (rtc-efi) and sends nothing; one behind it is
 *   the wrong one (across a warm reset the record only loses time) and the
 *   clock is set from it. With an invalid record, a clock that was
 *   set is sent; with bit 2 the clock is sent even when nothing set it, as a
 *   move ("VRTN"), so that the SC counts the sleeps from there.
 * - Later, a set of the system clock (realtime moving against boottime) is
 *   sent. Timekeeping also reports a set on every resume, before rtc_resume()
 *   has added the sleep: that report finds the keeper suspended, and the
 *   sleep's injection does not move the offset, so nothing is sent for it.
 * - A send goes at the next second boundary, rounded to the nearest second,
 *   as the SC zeroes its sub-second count on a set. A failed send stays
 *   pending and is retried with a backoff, never while suspended, and once
 *   more at shutdown. The keeper is suspended from .prepare to .complete:
 *   .prepare sends a step not sent yet, before rtc_suspend() notes the record.
 * - With another clock as rtc0 (a battery chip, built in or merged), the first
 *   run asks that chip, which owns the time if it reads: see
 *   meson_vrtc_first_run_chip(). One that refuses its time, or is not there,
 *   leaves the rule above. One whose read fails otherwise is waited for, with the
 *   send's backoff, and then taken as refusing. Later clock sets are sent either
 *   way.
 * Lock order: the RTC core's ops_lock (a chip's included: it is read without
 * keep_lock), then keep_lock, then lc-vrtc's own.
 * keep_attach() runs under lc-vrtc's lock, so it takes neither keep_lock nor
 * an SCMI call: it publishes the record with one release store and queues
 * keep_work.
 *
 * The wake alarm across a hibernate.
 *  Hibernation suspends and thaws
 * the devices around its snapshot, and powers off later, so the alarm has to
 * outlive a thaw:
 * - PM_HIBERNATION_PREPARE to PM_POST_HIBERNATION is one hibernate. Both ends
 *   drop an alarm that has passed, so one that has passed in between passed
 *   during this hibernate. PM_POST_HIBERNATION is also the restored kernel's.
 * - In it, a thaw, a resume and a restore clear the firmware's word and keep
 *   the alarm, and .complete puts back the alarm .prepare found:
 *   alarmtimer_suspend() may have armed its own timer over it for the sleep.
 *   If that replaced an alarm that had passed, alarm_due remembers it.
 * - At hibernation's poweroff an alarm that has passed arms a 1 s wake.
 * Outside a hibernate, .complete (the first point where the clock holds the
 * sleep) drops an alarm that has passed and keeps one still in the future, so
 * the next suspend arms it again -- step 22 of the same review.
 *
 * The clock and the record across a hibernate (the same review, steps 2b and
 * 2c). The image holds the old clock and an old SC's answers, and the record
 * has moved on, by the off time or by a set of the boot kernel:
 * - A real restore is a .restore that finds the two cookies different: a
 *   hibernate aborted before its snapshot delivers a .restore as well.
 * - It drops what the keeper knew and asks the SC again, before rtc_resume()
 *   reads this RTC: by then the record read is the new SC's. Without an answer
 *   there is no record and nothing is sent or stored. The retries are made from
 *   .complete on, with the send's backoff.
 * - .complete sets the clock to itself, so that the kernel is not NTP-synced and
 *   no 11-minute write sends the image's clock. Then the first run decides, as
 *   after the SC's first answer, with no clock set before that .complete, and with
 *   a chip as rtc0 from it and the difference the freeze noted.
 * - rtc_resume() adds what the record gained since the freeze. So from a
 *   hibernate's .freeze to its end nothing is sent, or a restore would take a
 *   step for off time. A send left over goes at PM_POST_HIBERNATION.
 */
#define MESON_VRTC_KEEP_MAGIC		LC_VRTC_MAGIC_GOOD	/* "VRTK" */
#define MESON_VRTC_KEEP_MAGIC_NOT_GOOD	LC_VRTC_MAGIC_NOT_GOOD	/* "VRTN" */
#define MESON_VRTC_KEEP_WORD_MAGIC	0x0
#define MESON_VRTC_KEEP_WORD_LO		0x4
#define MESON_VRTC_KEEP_WORD_HI		0x8
#define MESON_VRTC_KEEP_WORD_CHECK	0xc
#define MESON_VRTC_KEEP_SIZE		0x10
/* s: a clock this close to a valid record already follows it */
#define MESON_VRTC_SET_SLACK		2
/* s: a clock past this held a real time, not the epoch plus the boot */
#define MESON_VRTC_REAL_TIME		(24 * 60 * 60)
#define MESON_VRTC_SEND_RETRY_MIN	HZ
#define MESON_VRTC_SEND_RETRY_MAX	(64 * HZ)

struct meson_vrtc_data {
	struct device *dev;
	void __iomem *io_alarm;

	struct mutex keep_lock;		/* everything below */
	unsigned long alarm_time;
	bool enabled;
	bool hibernating;		/* PM_HIBERNATION_PREPARE to PM_POST_HIBERNATION */
	bool alarm_due;			/* then: a passed alarm was replaced */
	unsigned long prepare_alarm;	/* alarm_time as .prepare found it */
	unsigned long alarm_fired;	/* the alarm the RTC core was told had passed */
	bool alarm_irq_owed;		/* .complete: tell the core of an alarm the sleep spent */
	void __iomem *io_keep;		/* published last, by keep_attach() */
	void __iomem *keep_map;		/* the record's mapping, and where it is */
	phys_addr_t keep_addr;
	bool sc_wakes;			/* the SC starts the system at a poweroff's alarm */
	bool sc_sync;			/* the SC keeps "known good": "VRTN", MOVE_TIME */
	bool keep_valid;
	time64_t keep_base;		/* kept epoch at keep_boot */
	time64_t keep_boot;		/* ktime_get_boottime_seconds() then */
	bool pre_set;			/* the clock held a real time when probe began */
	ktime_t base_offset;		/* the wall offset once the RTC is registered */
	bool first_done;		/* keep_work has made its first-run decision */
	ktime_t sent_offset;		/* the wall offset the SC's record last followed */
	bool send_pending;		/* the system clock is still to be sent */
	bool send_write;		/* and that send is an RTC write: SET_TIME */
	bool set_failed;		/* a set of another time failed, and may land yet */
	unsigned long send_retry;	/* jiffies before the next retry */
	bool suspended;			/* .prepare to .complete, and from shutdown */
	bool sleeping;			/* the vRTC's own suspend to .complete */
	time64_t sleep_offset;		/* then: this RTC's clock less the record */
	bool sleep_noted;		/* then: the next two were taken */
	time64_t sleep_rec;		/* the record at the vRTC's suspend */
	ktime_t sleep_boot;		/* boottime there: the clock, without its sets */
	bool hold;			/* a hibernate's .freeze to its end: send nothing */
	bool restored;			/* a real .restore to .complete */
	bool refresh_pending;		/* the SC has not answered since the restore */
	unsigned long refresh_at;	/* jiffies of the next try, from .complete on */
	int (*sc_set_time)(time64_t t);	/* lc_scmi_vrtc_set_time(), but for the tests */
	int (*sc_move_time)(time64_t t);	/* lc_scmi_vrtc_move_time() */
	ktime_t (*wall_offset)(void);	/* meson_vrtc_wall_offset(), but for the tests */
	bool (*powering_off)(void);	/* meson_vrtc_powering_off() */
	/* meson_vrtc_alarm_queue(), meson_vrtc_alarm_irq(), but for the tests */
	void (*alarm_queue)(struct meson_vrtc_data *vrtc, long delay);
	void (*alarm_irq)(struct meson_vrtc_data *vrtc);
	struct delayed_work alarm_work;	/* the alarm's interrupt, while awake */
	struct rtc_device *rtc;
	int (*sc_refresh)(struct lc_scmi_vrtc_kept *kept);	/* lc_scmi_vrtc_refresh() */
	int (*set_clock)(const struct timespec64 *ts);	/* do_settimeofday64() */
	struct rtc_device *(*rtc0_open)(void);	/* rtc_class_open() of rtc0 */
	int (*hctosys_ret)(void);		/* rtc_hctosys_ret */
	bool (*suspend_diff)(time64_t *diff);	/* rtc_suspend_diff() */
	ktime_t (*boottime)(void);		/* ktime_get_boottime() */
	bool gxl;			/* its SC wakes from a poweroff only where bit 1 says so */
	unsigned long chip_wait;	/* jiffies of the last wait for rtc0's read, 0: none */
	unsigned long chip_at;		/* jiffies of the next read, then */
	bool hctosys_latched;		/* the next two are what HCTOSYS left */
	int hctosys;			/* rtc_hctosys_ret when rtc0 was first seen */
	ktime_t hctosys_offset;		/* the wall offset then */
	bool chip_late;			/* rtc0 registered while the first run decided */
	bool chip_watch;		/* no rtc0 at the first run: a chip may come later */
	bool send_chip;			/* the pending send is of rtc0's reading */
	bool restore_run;		/* a restore's first run has not decided */
	time64_t restore_diff;		/* then: rtc0's time less the clock at the freeze */
	bool restore_unsent;		/* and a step was unsent at the freeze */
	struct delayed_work keep_work;
	struct delayed_work send_work;
	struct irq_work set_irq_work;	/* a clock set: look at it now */
	struct notifier_block set_nb;
	struct notifier_block pm_nb;
};

/* What the keeper found as rtc0, without keep_lock: reading a chip takes its ops_lock. */
struct meson_vrtc_rtc0 {
	enum {
		RTC0_NONE,	/* none yet, or not looked for */
		RTC0_RECORD,	/* this RTC or rtc-efi: it reads this record */
		RTC0_READS,	/* from here another clock: a chip */
		RTC0_REFUSES,
		RTC0_FAILS,
	} state;
	int hctosys;
	ktime_t offset;		/* the wall offset before anything else was read */
	time64_t time;		/* its reading, and the boottime of that */
	ktime_t boot;
};

/*
 * One hibernate's cookie (0: none), in a word that the image holds and in one
 * that it does not: they differ after a thaw, and in a restored kernel.
 */
static u64 meson_vrtc_image_cookie;
static u64 __nosavedata meson_vrtc_nosave_cookie;

/* The record's location once published, with everything keep_attach() filled before it. */
static void __iomem *meson_vrtc_keep_io(struct meson_vrtc_data *vrtc)
{
	return smp_load_acquire(&vrtc->io_keep);
}

/*
 * A valid record's seconds, or false: no magic (a store in progress, none yet) or
 * a bad check. "VRTN" is a record only where the SC keeps the state (@sync).
 * @good, if not NULL: whether it is known good ("VRTK").
 */
static bool meson_vrtc_keep_read(void __iomem *io, bool sync, time64_t *t, bool *good)
{
	u32 magic = readl(io + MESON_VRTC_KEEP_WORD_MAGIC);
	u32 lo = readl(io + MESON_VRTC_KEEP_WORD_LO);
	u32 hi = readl(io + MESON_VRTC_KEEP_WORD_HI);
	u32 check = readl(io + MESON_VRTC_KEEP_WORD_CHECK);

	if (magic != MESON_VRTC_KEEP_MAGIC &&
	    !(sync && magic == MESON_VRTC_KEEP_MAGIC_NOT_GOOD))
		return false;
	if (check != ~(magic ^ lo ^ hi))
		return false;
	*t = ((time64_t)hi << 32) | lo;
	if (good)
		*good = magic == MESON_VRTC_KEEP_MAGIC;
	return true;
}

/* Read again if a read meets one of the SC's once-a-second stores in progress. */
static bool meson_vrtc_keep_read_good(struct meson_vrtc_data *vrtc, void __iomem *io,
				      time64_t *t, bool *good)
{
	int i;

	for (i = 0; i < 3; i++) {
		if (meson_vrtc_keep_read(io, vrtc->sc_sync, t, good))
			return true;
		udelay(10);
	}
	return false;
}

static bool meson_vrtc_keep_read_retry(struct meson_vrtc_data *vrtc, void __iomem *io,
				       time64_t *t)
{
	return meson_vrtc_keep_read_good(vrtc, io, t, NULL);
}

/* The record as the SC left it; while one is held, this boot's copy of it. */
static time64_t meson_vrtc_kept_time(struct meson_vrtc_data *vrtc, void __iomem *io)
{
	time64_t t;

	if (meson_vrtc_keep_read_retry(vrtc, io, &t))
		return t;
	return vrtc->keep_base + (ktime_get_boottime_seconds() - vrtc->keep_boot);
}

/*
 * Realtime minus boottime, exactly: it moves only when the system clock is SET
 * (settimeofday, clock_settime, an adjtimex step). NTP slewing and suspend move
 * both clocks together.
 */
static ktime_t meson_vrtc_wall_offset(void)
{
	return ktime_sub(ktime_mono_to_any(0, TK_OFFS_REAL),
			 ktime_mono_to_any(0, TK_OFFS_BOOT));
}

/*
 * The shutdown is a poweroff, a hibernate's included (kernel_power_off() sets
 * this before device_shutdown()). A restart or kexec is not: the firmware's
 * wake word must not carry an alarm into a boot whose firmware reads it at its
 * own poweroff (the G12 SC keeps the word across a warm reset).
 */
static bool meson_vrtc_powering_off(void)
{
	return system_state == SYSTEM_POWER_OFF;
}

/*
 * Under keep_lock, where the SC keeps the record: its time, or false where it
 * is invalid. Read afresh while no valid copy is held, so that a set made by
 * rtc-efi, or before a restore, is what is read.
 */
static bool meson_vrtc_record(struct meson_vrtc_data *vrtc, void __iomem *io, time64_t *t)
{
	if (!vrtc->keep_valid)
		return meson_vrtc_keep_read_retry(vrtc, io, t);
	*t = meson_vrtc_kept_time(vrtc, io);
	return true;
}

/*
 * Under keep_lock: the SC's record does not follow the system clock yet, for a
 * step that is pending or that keep_work has not seen. Only once the first run
 * has been made: before it, what looks like a step may be a boot floor, and
 * the record is the better time. A pending send of rtc0's reading is none: the
 * clock may not hold that time yet.
 */
static bool meson_vrtc_unsent(struct meson_vrtc_data *vrtc)
{
	return vrtc->first_done &&
	       ((vrtc->send_pending && !vrtc->send_chip) ||
		vrtc->wall_offset() != vrtc->sent_offset);
}

/* rtc0 reads this record: it is this RTC, or rtc-efi (an invalid one as the epoch). */
static bool meson_vrtc_rtc0_is_record(struct meson_vrtc_data *vrtc, struct rtc_device *rtc0)
{
	const struct device_driver *drv;
	struct device *parent;

	/*
	 * An RTC that still has its ops is bound: its release takes this lock to take
	 * them, before its parent and the parent's driver can go. Nothing here holds
	 * a reference to either.
	 */
	guard(mutex)(&rtc0->ops_lock);
	if (!rtc0->ops)
		return false;
	parent = rtc0->dev.parent;
	drv = parent->driver;
	return parent == vrtc->dev || (drv && !strcmp(drv->name, "rtc-efi"));
}

/* Not under keep_lock: the chip's ops_lock comes first. */
static void meson_vrtc_ask_rtc0(struct meson_vrtc_data *vrtc, struct meson_vrtc_rtc0 *r)
{
	struct rtc_device *rtc0 = vrtc->rtc0_open();
	struct rtc_time tm;
	int ret;

	r->state = RTC0_NONE;
	if (!rtc0)
		return;
	if (meson_vrtc_rtc0_is_record(vrtc, rtc0)) {
		r->state = RTC0_RECORD;
	} else {
		/* In this order: a step made meanwhile is not in the offset. */
		r->offset = vrtc->wall_offset();
		r->hctosys = vrtc->hctosys_ret();
		ret = rtc_read_time(rtc0, &tm);
		if (!ret) {
			r->state = RTC0_READS;
			r->time = rtc_tm_to_time64(&tm);
			r->boot = ktime_get_boottime();
		} else {
			/* -EINVAL: it says that its time is lost, or it is no time. */
			r->state = ret == -EINVAL ? RTC0_REFUSES : RTC0_FAILS;
			dev_dbg(vrtc->dev, "rtc0 not read: %d\n", ret);
		}
	}
	rtc_class_close(rtc0);
}

/* The time that a chip that read has now. */
static time64_t meson_vrtc_rtc0_now(const struct meson_vrtc_rtc0 *r)
{
	s64 ms = ktime_ms_delta(ktime_get_boottime(), r->boot);

	return r->time + div_s64(ms + MSEC_PER_SEC / 2, MSEC_PER_SEC);
}

/*
 * Under keep_lock: HCTOSYS's result, once, as every rtc_resume() writes over
 * rtc_hctosys_ret. After a restore it is no HCTOSYS's, and is not looked at.
 */
static void meson_vrtc_latch(struct meson_vrtc_data *vrtc, int hctosys, ktime_t offset)
{
	if (vrtc->hctosys_latched || vrtc->first_done || vrtc->restore_run)
		return;
	vrtc->hctosys_latched = true;
	vrtc->hctosys = hctosys;
	vrtc->hctosys_offset = offset;
}

/*
 * This RTC's clock, under keep_lock: the record, which the SC advances across a
 * suspend too, so the RTC core's suspend correction (rtc_resume(), on rtc0),
 * hwclock and the alarm read a clock the kernel did not keep.
 *
 * While a clock step is unsent it is the system clock, which the send will
 * write: an alarm set on the old record would be in the past, or late, once
 * the send lands. From the vRTC's suspend to .complete it is the record plus
 * the offset between the two that its suspend found, as the system clock then
 * lacks the sleep: one clock for rtc_suspend(), rtc_resume() and the alarm.
 */
static time64_t meson_vrtc_rtc_now(struct meson_vrtc_data *vrtc)
{
	void __iomem *io = meson_vrtc_keep_io(vrtc);
	time64_t now = ktime_get_real_seconds();
	time64_t rec;

	if (!io)
		return now;
	if (!vrtc->sleeping && meson_vrtc_unsent(vrtc))
		return now;
	if (!meson_vrtc_record(vrtc, io, &rec))
		return now;
	return vrtc->sleeping ? rec + vrtc->sleep_offset : rec;
}

/* The SC wrote the record at t: from here the record is the clock. */
static void meson_vrtc_keep_at(struct meson_vrtc_data *vrtc, time64_t t)
{
	vrtc->keep_base = t;
	vrtc->keep_boot = ktime_get_boottime_seconds();
	vrtc->keep_valid = true;
}

/*
 * Under keep_lock: hand the SC @t, as an RTC write (@write: SET_TIME, known good)
 * or as a clock step (MOVE_TIME, the state kept). An SC without bit 2 has only
 * SET_TIME, and every send is one, as before it.
 */
static int meson_vrtc_send(struct meson_vrtc_data *vrtc, time64_t t, bool write)
{
	int ret = write || !vrtc->sc_sync ? vrtc->sc_set_time(t) : vrtc->sc_move_time(t);

	if (ret)
		return ret;
	meson_vrtc_keep_at(vrtc, t);
	vrtc->send_pending = false;
	vrtc->send_write = false;
	vrtc->send_chip = false;
	vrtc->set_failed = false;
	vrtc->send_retry = MESON_VRTC_SEND_RETRY_MIN;
	return 0;
}

/*
 * Under keep_lock: the system clock, rounded to the nearest second. A step, but
 * for a send that is an RTC write: one of a set_time that failed, or of a clock
 * that holds a chip's time. A step made after it in the same send changes
 * nothing, as MOVE_TIME keeps the state SET_TIME leaves.
 */
static int meson_vrtc_send_clock(struct meson_vrtc_data *vrtc)
{
	/* Before the clock is read: a step made during the send is not in it. */
	ktime_t off = vrtc->wall_offset();
	struct timespec64 ts;
	int ret;

	ktime_get_real_ts64(&ts);
	ret = meson_vrtc_send(vrtc, ts.tv_sec + (ts.tv_nsec >= NSEC_PER_SEC / 2),
			      vrtc->send_write);
	if (!ret)
		vrtc->sent_offset = off;
	return ret;
}

static unsigned long meson_vrtc_to_next_second(void)
{
	struct timespec64 ts;

	ktime_get_real_ts64(&ts);
	return nsecs_to_jiffies(NSEC_PER_SEC - ts.tv_nsec);
}

/* Under keep_lock: send the clock, or rtc0's reading, at the second boundary after @delay. */
static void meson_vrtc_pend_send(struct meson_vrtc_data *vrtc, unsigned long delay)
{
	vrtc->send_pending = true;
	if (!vrtc->suspended && !vrtc->hold)
		mod_delayed_work(system_percpu_wq, &vrtc->send_work,
				 delay + meson_vrtc_to_next_second());
}

/* Set the system clock to @t, the kept time or a chip's, as rtc_hctosys() would. */
static int meson_vrtc_bridge(struct meson_vrtc_data *vrtc, time64_t t, const char *from)
{
	struct timespec64 ts = { .tv_sec = t, .tv_nsec = NSEC_PER_SEC >> 1 };
	int ret;

	ret = vrtc->set_clock(&ts);
	if (ret)
		dev_warn(vrtc->dev, "%s not set as the system time: %d\n", from, ret);
	else
		dev_info(vrtc->dev, "system time set from the %s %lld\n", from, t);
	return ret;
}

/*
 * The first-run rule where the SC keeps the record, on the record as it is now.
 * @diff: how far it was set ahead of the clock on purpose, which a restore keeps.
 */
static void meson_vrtc_first_run_sc(struct meson_vrtc_data *vrtc, void __iomem *io,
				    time64_t diff)
{
	time64_t now = ktime_get_real_seconds();
	time64_t rec;

	if (!meson_vrtc_keep_read_retry(vrtc, io, &rec)) {
		vrtc->keep_valid = false;
		/*
		 * After a power cut: the clock is the only time there is. Where the
		 * SC keeps the state, a step over no record writes "VRTN", not known
		 * good, so the clock goes even if nothing set it: the SC then holds a
		 * time and counts a suspend or a poweroff from it. Without bit 2 every
		 * send is an RTC write, which would make the epoch known good, so
		 * only a clock something set goes.
		 */
		if (vrtc->sc_sync || vrtc->pre_set ||
		    vrtc->wall_offset() != vrtc->base_offset)
			meson_vrtc_pend_send(vrtc, 0);
		return;
	}
	meson_vrtc_keep_at(vrtc, rec);
	rec -= diff;
	if (now > rec + MESON_VRTC_SET_SLACK)
		meson_vrtc_pend_send(vrtc, 0);
	else if (now < rec - MESON_VRTC_SET_SLACK)
		meson_vrtc_bridge(vrtc, rec, "kept time");
}

/*
 * The first-run rule with a chip that reads as rtc0: the chip owns the time, and
 * the record follows the system clock once that holds it.
 * - HCTOSYS has run: the clock is the chip's, or a later set. Where it has not,
 *   the clock may be anything, and the chip's own reading is sent.
 * - HCTOSYS failed, or the chip registered while the record was carried forward
 *   over what it had set: the chip sets the clock, but not back over a set made
 *   since, to a time ahead of it. One behind it was a floor.
 * - After a restore the clock is right by the chip less the difference at the
 *   freeze, so that an offset a user gave it is kept, or rtc_resume() missed the
 *   off time.
 * The record never carries the clock forward here: with another chip it drifts
 * between sends, so it may be ahead.
 *
 * The chip said its time is not lost, so a send of it is an RTC write: of its
 * reading, of a clock HCTOSYS set from it with no set since, or of one the bridge
 * set from it. A set made since that wins over the chip is a step. Where the SC
 * keeps the state, a record that agrees but is not known good is sent all the
 * same, by an RTC write, so that it is.
 */
static void meson_vrtc_first_run_chip(struct meson_vrtc_data *vrtc, void __iomem *io,
				      const struct meson_vrtc_rtc0 *r)
{
	time64_t now = ktime_get_real_seconds();
	time64_t t = meson_vrtc_rtc0_now(r);
	bool set = false, chip = false, write = false, good;
	time64_t rec;

	if (vrtc->restore_run)
		t -= vrtc->restore_diff;
	if (vrtc->chip_late)
		set = r->offset == vrtc->sent_offset || now <= t;
	else if (vrtc->restore_run)
		set = now < t - MESON_VRTC_SET_SLACK;
	else if (vrtc->hctosys == -ENODEV)
		chip = true;
	else if (vrtc->hctosys)
		set = r->offset == vrtc->hctosys_offset || now <= t;
	else
		/* HCTOSYS set the clock from the chip: no set since, or one. */
		write = r->offset == vrtc->hctosys_offset;

	/* A step made after this offset was read stays unsent. */
	vrtc->sent_offset = r->offset;
	if (set) {
		if (meson_vrtc_bridge(vrtc, t, "time of rtc0")) {
			chip = !vrtc->restore_run;
		} else {
			now = t;
			write = true;
		}
		vrtc->sent_offset = vrtc->wall_offset();
	}
	if (chip)
		now = t;
	/* Also a send left from before: it would be of a clock that may not be set. */
	vrtc->send_chip = chip;
	vrtc->keep_valid = false;
	if (meson_vrtc_keep_read_good(vrtc, io, &rec, &good)) {
		meson_vrtc_keep_at(vrtc, rec);
		if (abs(now - rec) <= MESON_VRTC_SET_SLACK && (good || !(write || chip))) {
			vrtc->send_chip &= vrtc->send_pending;
			return;
		}
	}
	/* Kept until it lands: an earlier one too, as a step keeps what it marks. */
	if (write)
		vrtc->send_write = true;
	meson_vrtc_pend_send(vrtc, 0);
}

/* Under keep_lock: the chip's reading, read again for this send: an RTC write. */
static int meson_vrtc_send_rtc0(struct meson_vrtc_data *vrtc, const struct meson_vrtc_rtc0 *r)
{
	void __iomem *io = meson_vrtc_keep_io(vrtc);

	if (r->state == RTC0_READS)
		return meson_vrtc_send(vrtc, meson_vrtc_rtc0_now(r), true);
	if (r->state != RTC0_REFUSES && vrtc->send_retry < MESON_VRTC_SEND_RETRY_MAX)
		return -EAGAIN;
	/* It has no time after all: what the first run does with one that refuses. */
	vrtc->send_pending = false;
	vrtc->send_chip = false;
	vrtc->send_retry = MESON_VRTC_SEND_RETRY_MIN;
	if (io) {
		meson_vrtc_first_run_sc(vrtc, io, 0);
		vrtc->sent_offset = vrtc->wall_offset();
	}
	return 0;
}

static void meson_vrtc_send_work(struct work_struct *work)
{
	struct meson_vrtc_data *vrtc = container_of(to_delayed_work(work),
						    struct meson_vrtc_data, send_work);
	struct meson_vrtc_rtc0 r = {};
	bool ask;
	int ret;

	scoped_guard(mutex, &vrtc->keep_lock)
		ask = vrtc->send_chip && vrtc->send_pending && !vrtc->suspended && !vrtc->hold;
	if (ask)
		meson_vrtc_ask_rtc0(vrtc, &r);

	guard(mutex)(&vrtc->keep_lock);
	/* Before the first run the clock may be the wrong one: it queues this again. */
	if (vrtc->suspended || vrtc->hold || !vrtc->send_pending || !vrtc->first_done)
		return;
	/* The chip's HCTOSYS, or a set: the clock holds a time now. */
	if (vrtc->wall_offset() != vrtc->sent_offset)
		vrtc->send_chip = false;
	if (vrtc->send_chip)
		ret = meson_vrtc_send_rtc0(vrtc, &r);
	else
		ret = meson_vrtc_send_clock(vrtc);
	if (!ret)
		return;
	dev_warn_ratelimited(vrtc->dev, "clock not sent to the SC: %d, retrying in %lus\n",
			     ret, vrtc->send_retry / HZ);
	meson_vrtc_pend_send(vrtc, vrtc->send_retry);
	vrtc->send_retry = min_t(unsigned long, vrtc->send_retry * 2,
				 MESON_VRTC_SEND_RETRY_MAX);
}

/* The mapping of the record at @kept, the one there is if it has not moved, or NULL. */
static void __iomem *meson_vrtc_keep_map(struct meson_vrtc_data *vrtc,
					 const struct lc_scmi_vrtc_kept *kept)
{
	void __iomem *io;

	if (kept->size < MESON_VRTC_KEEP_SIZE) {
		dev_warn(vrtc->dev, "kept-time record of %u bytes, need %u\n", kept->size,
			 MESON_VRTC_KEEP_SIZE);
		return NULL;
	}
	if (vrtc->keep_map && vrtc->keep_addr == kept->addr)
		return vrtc->keep_map;
	/* Not requested: the SRAM partition's own driver already maps it. */
	io = devm_ioremap(vrtc->dev, kept->addr, MESON_VRTC_KEEP_SIZE);
	if (!io) {
		dev_warn(vrtc->dev, "kept time at %pa not mapped\n", &kept->addr);
		return NULL;
	}
	vrtc->keep_map = io;
	vrtc->keep_addr = kept->addr;
	return io;
}

/*
 * Under keep_lock, after a restore: the SC's answer again, which replaces the
 * image's. Without one there is no record, so nothing is sent or stored.
 */
static int meson_vrtc_refresh(struct meson_vrtc_data *vrtc)
{
	struct lc_scmi_vrtc_kept kept = {};
	void __iomem *io = NULL;
	int ret;

	ret = vrtc->sc_refresh(&kept);
	if (!ret) {
		io = meson_vrtc_keep_map(vrtc, &kept);
		if (!io)
			ret = -EINVAL;
	}
	vrtc->sc_wakes = !ret && kept.sc_wakes;
	/* Another SC may answer after a restore: an older one without the state. */
	vrtc->sc_sync = !ret && kept.sc_sync;
	/* Pairs with meson_vrtc_keep_io(), as keep_attach()'s does. */
	smp_store_release(&vrtc->io_keep, io);
	return ret;
}

/*
 * A refresh answer that asking again will not change: -ENODEV, no 0x84 or an SC
 * that keeps no record (lc-vrtc.c), and -EOPNOTSUPP, an SC that refuses the
 * protocol's messages. Either leaves the board with no record, not retried.
 */
static bool meson_vrtc_refresh_final(int ret)
{
	return ret == -ENODEV || ret == -EOPNOTSUPP;
}

/* Try the refresh that failed again, if it is time; true once the SC has answered. */
static bool meson_vrtc_refresh_retry(struct meson_vrtc_data *vrtc)
{
	int ret;

	if (time_before(jiffies, vrtc->refresh_at)) {
		mod_delayed_work(system_percpu_wq, &vrtc->keep_work, vrtc->refresh_at - jiffies);
		return false;
	}
	ret = meson_vrtc_refresh(vrtc);
	if (meson_vrtc_refresh_final(ret)) {
		dev_warn(vrtc->dev, "the SC after the restore keeps no record: %d\n", ret);
		vrtc->refresh_pending = false;
		vrtc->send_retry = MESON_VRTC_SEND_RETRY_MIN;
		return false;
	}
	if (ret) {
		dev_warn_ratelimited(vrtc->dev, "no answer from the SC after the restore: %d, retrying in %lus\n",
				     ret, vrtc->send_retry / HZ);
		vrtc->refresh_at = jiffies + vrtc->send_retry;
		mod_delayed_work(system_percpu_wq, &vrtc->keep_work, vrtc->send_retry);
		vrtc->send_retry = min_t(unsigned long, vrtc->send_retry * 2,
					 MESON_VRTC_SEND_RETRY_MAX);
		return false;
	}
	vrtc->refresh_pending = false;
	vrtc->send_retry = MESON_VRTC_SEND_RETRY_MIN;
	return true;
}

/* Under keep_lock: the run can go on; whether it needs rtc0 asked first. */
static bool meson_vrtc_keep_ready(struct meson_vrtc_data *vrtc, bool *ask)
{
	if (vrtc->suspended)
		return false;
	if (vrtc->refresh_pending && !meson_vrtc_refresh_retry(vrtc))
		return false;
	if (!meson_vrtc_keep_io(vrtc))
		return false;
	/*
	 * Before the first run; and after it, at a clock step while no rtc0 has been
	 * seen: a chip that registers late (a module) steps the clock at its own
	 * HCTOSYS, and that step is the chip's time, an RTC write (keep_run).
	 */
	*ask = !vrtc->first_done ||
	       (vrtc->chip_watch && vrtc->wall_offset() != vrtc->sent_offset);
	if (*ask && !vrtc->first_done && vrtc->chip_wait &&
	    time_before(jiffies, vrtc->chip_at)) {
		/* A clock set came in the wait for a chip whose read fails. */
		mod_delayed_work(system_percpu_wq, &vrtc->keep_work, vrtc->chip_at - jiffies);
		return false;
	}
	return true;
}

/* A chip's read failed: wait and read it again, but not after the longest wait. */
static bool meson_vrtc_chip_waits(struct meson_vrtc_data *vrtc)
{
	if (vrtc->chip_wait >= MESON_VRTC_SEND_RETRY_MAX) {
		dev_warn(vrtc->dev, "rtc0 does not answer, its time is not used\n");
		return false;
	}
	vrtc->chip_wait = vrtc->chip_wait ? vrtc->chip_wait * 2 : MESON_VRTC_SEND_RETRY_MIN;
	vrtc->chip_at = jiffies + vrtc->chip_wait;
	mod_delayed_work(system_percpu_wq, &vrtc->keep_work, vrtc->chip_wait);
	return true;
}

/*
 * Under keep_lock: make the first-run decision, if it can be made. True where
 * @rtc0 has registered since @r was asked: to be closed, and asked.
 */
static bool meson_vrtc_first_run(struct meson_vrtc_data *vrtc, void __iomem *io,
				 const struct meson_vrtc_rtc0 *r, struct rtc_device **rtc0)
{
	if (r->state == RTC0_NONE) {
		*rtc0 = vrtc->rtc0_open();
		if (*rtc0)
			return true;
	}
	if (r->state >= RTC0_READS)
		meson_vrtc_latch(vrtc, r->hctosys, r->offset);
	if (r->state == RTC0_FAILS && meson_vrtc_chip_waits(vrtc))
		return false;
	if (r->state == RTC0_READS) {
		meson_vrtc_first_run_chip(vrtc, io, r);
		goto done;
	}
	/*
	 * After a restore the record is as far from the clock as the freeze noted it,
	 * where rtc0 reads it: what a user set it apart by is no off time. Not over a
	 * step unsent then: rtc-efi read the record without it, so that the difference
	 * is the step, no set of the user's, and is sent.
	 */
	meson_vrtc_first_run_sc(vrtc, io, vrtc->restore_run && r->state == RTC0_RECORD &&
				!vrtc->restore_unsent ? vrtc->restore_diff : 0);
	/* After the decision and the bridge's own set: neither is a set to send. */
	vrtc->sent_offset = vrtc->wall_offset();
	if (r->state == RTC0_NONE) {
		/* Its HCTOSYS may be in that offset, or lost under the bridge's set. */
		*rtc0 = vrtc->rtc0_open();
		if (*rtc0) {
			vrtc->chip_late = true;
			return true;
		}
		/* None at all: one that registers after this is looked at (keep_run). */
		vrtc->chip_watch = true;
	}
done:
	vrtc->first_done = true;
	vrtc->restore_run = false;
	vrtc->chip_late = false;
	vrtc->chip_wait = 0;
	/* One that send_work left until now. */
	if (vrtc->send_pending)
		meson_vrtc_pend_send(vrtc, 0);
	return false;
}

/*
 * Under keep_lock, at a clock step after the first run, while no rtc0 had been
 * seen: true where the step is a chip's that registered since, its HCTOSYS
 * (rtc_hctosys_ret 0) having set the clock to its reading. The chip says its
 * time is not lost, so the send is an RTC write, as the first run's chip rule
 * makes it (meson_vrtc_first_run_chip()). A clock away from the chip is a
 * user's set made meanwhile: a step, kept as it is. Once an rtc0 is seen the
 * watch ends, whatever it is.
 */
static bool meson_vrtc_late_chip_time(struct meson_vrtc_data *vrtc,
				      const struct meson_vrtc_rtc0 *r)
{
	if (!vrtc->chip_watch || r->state == RTC0_NONE)
		return false;
	vrtc->chip_watch = false;
	return r->state == RTC0_READS && r->hctosys == 0 &&
	       abs(ktime_get_real_seconds() - meson_vrtc_rtc0_now(r)) <=
	       MESON_VRTC_SET_SLACK;
}

/* Under keep_lock: one run, with what meson_vrtc_first_run() says of rtc0. */
static bool meson_vrtc_keep_run(struct meson_vrtc_data *vrtc, const struct meson_vrtc_rtc0 *r,
				struct rtc_device **rtc0)
{
	void __iomem *io = meson_vrtc_keep_io(vrtc);
	ktime_t off;

	if (vrtc->suspended || vrtc->refresh_pending || !io)
		return false;
	if (!vrtc->first_done) {
		if (meson_vrtc_first_run(vrtc, io, r, rtc0))
			return true;
		if (!vrtc->first_done)
			return false;
	} else {
		off = vrtc->wall_offset();
		if (off != vrtc->sent_offset) {
			vrtc->sent_offset = off;
			vrtc->send_chip = false;
			if (meson_vrtc_late_chip_time(vrtc, r))
				vrtc->send_write = true;
			meson_vrtc_pend_send(vrtc, 0);
		}
	}
	return false;
}

static void meson_vrtc_alarm_arm(struct meson_vrtc_data *vrtc);

static void meson_vrtc_keep_work(struct work_struct *work)
{
	struct meson_vrtc_data *vrtc = container_of(to_delayed_work(work),
						    struct meson_vrtc_data, keep_work);
	bool ask, again;

	/*
	 * Every clock step runs this work: the alarm is on the vRTC's clock, so
	 * its moment moved with the step, and its wait is measured again.
	 */
	scoped_guard(mutex, &vrtc->keep_lock)
		meson_vrtc_alarm_arm(vrtc);

	do {
		struct meson_vrtc_rtc0 r = {};
		struct rtc_device *rtc0 = NULL;

		scoped_guard(mutex, &vrtc->keep_lock) {
			if (!meson_vrtc_keep_ready(vrtc, &ask))
				return;
		}
		if (ask)
			meson_vrtc_ask_rtc0(vrtc, &r);
		scoped_guard(mutex, &vrtc->keep_lock)
			again = meson_vrtc_keep_run(vrtc, &r, &rtc0);
		/* Not under keep_lock: the last reference's release takes its ops_lock. */
		if (rtc0)
			rtc_class_close(rtc0);
	} while (again);
}

static void meson_vrtc_set_irq_work(struct irq_work *work)
{
	struct meson_vrtc_data *vrtc = container_of(work, struct meson_vrtc_data,
						    set_irq_work);

	mod_delayed_work(system_percpu_wq, &vrtc->keep_work, 0);
}

/*
 * Called on every timekeeping update with the timekeeper write-locked, so it
 * must not read the time: it only queues the irq_work.
 */
static int meson_vrtc_clock_notify(struct notifier_block *nb, unsigned long was_set,
				   void *priv)
{
	struct meson_vrtc_data *vrtc = container_of(nb, struct meson_vrtc_data, set_nb);

	if (was_set)
		irq_work_queue(&vrtc->set_irq_work);
	return NOTIFY_OK;
}

static void meson_vrtc_keep_stop(void *data)
{
	struct meson_vrtc_data *vrtc = data;

	pvclock_gtod_unregister_notifier(&vrtc->set_nb);
	irq_work_sync(&vrtc->set_irq_work);
	scoped_guard(mutex, &vrtc->keep_lock)
		vrtc->suspended = true;
	cancel_delayed_work_sync(&vrtc->keep_work);
	cancel_delayed_work_sync(&vrtc->send_work);
	cancel_delayed_work_sync(&vrtc->alarm_work);
}

/* Before the RTC device goes: the alarm's work calls rtc_update_irq() on it. */
static void meson_vrtc_alarm_stop(void *data)
{
	struct meson_vrtc_data *vrtc = data;

	scoped_guard(mutex, &vrtc->keep_lock)
		vrtc->suspended = true;
	cancel_delayed_work_sync(&vrtc->alarm_work);
}

/*
 * The SC's answer (lc_scmi_vrtc_kept_watch()), under lc-vrtc's lock: map and
 * read the record, publish it, and leave every decision to keep_work. Called
 * once, in process context, once this device's RTC is registered.
 */
static void meson_vrtc_keep_attach(void *ctx, const struct lc_scmi_vrtc_kept *kept)
{
	struct meson_vrtc_data *vrtc = ctx;
	struct device *dev = vrtc->dev;
	void __iomem *io;
	time64_t t;

	io = meson_vrtc_keep_map(vrtc, kept);
	if (!io)
		return;

	/* Nobody reads these before io_keep is published; sc_sync before the read. */
	vrtc->sc_wakes = kept->sc_wakes;
	vrtc->sc_sync = kept->sc_sync;
	if (meson_vrtc_keep_read_retry(vrtc, io, &t)) {
		meson_vrtc_keep_at(vrtc, t);
		dev_info(dev, "kept time %lld\n", t);
	}
	smp_store_release(&vrtc->io_keep, io);
	mod_delayed_work(system_percpu_wq, &vrtc->keep_work, 0);
}

static void meson_vrtc_keep_unwatch(void *data)
{
	lc_scmi_vrtc_kept_unwatch(data);
}

static int meson_vrtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	guard(mutex)(&vrtc->keep_lock);
	rtc_time64_to_tm(meson_vrtc_rtc_now(vrtc), tm);
	return 0;
}

static int meson_vrtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);
	time64_t t = rtc_tm_to_time64(tm);
	bool is_clock, older;
	void __iomem *io;
	time64_t rec;
	ktime_t off;
	int ret;

	guard(mutex)(&vrtc->keep_lock);
	io = meson_vrtc_keep_io(vrtc);
	/* Nowhere to keep it until the SC's answer arrives, or on an SC without 0x84. */
	if (!io)
		return -EOPNOTSUPP;
	/* Before the clock is compared: a step made during the send is not in it. */
	off = vrtc->wall_offset();
	is_clock = abs(t - ktime_get_real_seconds()) <= MESON_VRTC_SET_SLACK;
	/*
	 * The record's own time, such as NTP's 11-minute write taken before a
	 * step: it is no set made after the step, which is still to be sent.
	 */
	older = !is_clock && meson_vrtc_keep_read_retry(vrtc, io, &rec) &&
		abs(t - rec) <= MESON_VRTC_SET_SLACK;
	/* An RTC write, the older one included: SET_TIME, known good. */
	ret = vrtc->sc_set_time(t);
	if (ret) {
		/*
		 * The caller sees it fail. Another time is not the clock's to send. The
		 * clock's is retried as what it is, an RTC write, or the retry would
		 * leave a record that is not known good as it is.
		 */
		if (is_clock) {
			vrtc->send_write = true;
			meson_vrtc_pend_send(vrtc, vrtc->send_retry);
		} else {
			vrtc->set_failed = true;
		}
		return ret;
	}
	vrtc->set_failed = false;
	if (!older) {
		/* This set is the record now: what was to be sent would overwrite it. */
		vrtc->send_pending = false;
		vrtc->send_write = false;
		vrtc->send_chip = false;
		vrtc->sent_offset = off;
	}
	meson_vrtc_keep_at(vrtc, t);
	return 0;
}

/*
 * Whether the record is kept and known good: invalid for no record, and for one
 * that is not known good ("VRTN", where the SC keeps the state), as an RK805
 * answers on its bit 7. Only an RTC write clears that, so RTC_VL_CLR is not
 * served. On an SC without bit 2 this is whether it is kept, not whether it is
 * right: a set there may have been systemd's floor. Read each time, so that a
 * set through rtc-efi, which steps no clock, is seen. Invalid too while no
 * record is mapped.
 */
static unsigned int meson_vrtc_vl(struct meson_vrtc_data *vrtc)
{
	void __iomem *io;
	time64_t t;
	bool good;

	guard(mutex)(&vrtc->keep_lock);
	io = meson_vrtc_keep_io(vrtc);
	return io && meson_vrtc_keep_read_good(vrtc, io, &t, &good) && good ?
		0 : RTC_VL_DATA_INVALID;
}

static int meson_vrtc_ioctl(struct device *dev, unsigned int cmd, unsigned long arg)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	switch (cmd) {
	case RTC_VL_READ:
		return put_user(meson_vrtc_vl(vrtc), (unsigned int __user *)arg);
	default:
		return -ENOIOCTLCMD;
	}
}

static void meson_vrtc_set_wakeup_time(struct meson_vrtc_data *vrtc,
				       unsigned long time)
{
	writel_relaxed(time, vrtc->io_alarm);
}

static bool meson_vrtc_alarm_passed(struct meson_vrtc_data *vrtc, time64_t now)
{
	return vrtc->alarm_time && (time64_t)vrtc->alarm_time <= now;
}

/*
 * The alarm's interrupt while the board is awake. The vRTC has no interrupt:
 * the firmware wakes a sleeping board at the alarm, and nothing tells the RTC
 * core an alarm passed while awake, so the core would never retire its timer
 * (a sysfs wakealarm stays set and answers EBUSY; a stale timer heads the core's
 * queue and the next suspend wakes in 1 s). This work stands in for that
 * interrupt: once per alarm, when it has passed, rtc_update_irq().
 */
static void meson_vrtc_alarm_queue(struct meson_vrtc_data *vrtc, long delay)
{
	if (delay < 0)
		cancel_delayed_work(&vrtc->alarm_work);
	else
		mod_delayed_work(system_percpu_wq, &vrtc->alarm_work, delay);
}

static void meson_vrtc_alarm_irq(struct meson_vrtc_data *vrtc)
{
	if (vrtc->rtc)
		rtc_update_irq(vrtc->rtc, 1, RTC_IRQF | RTC_AF);
}

/*
 * Under keep_lock: queue the work for when the alarm passes, now for an
 * interrupt owed, or not at all. Not while suspended: .prepare cancelled it,
 * the firmware has the alarm, and .complete queues it again.
 */
static void meson_vrtc_alarm_arm(struct meson_vrtc_data *vrtc)
{
	time64_t left;

	/*
	 * Nor inside a hibernation (PM_HIBERNATION_PREPARE to
	 * PM_POST_HIBERNATION): its alarm is the poweroff's, and an interrupt
	 * there would be a wakeup event the cycle may roll back on. An
	 * interrupt owed is given at PM_POST_HIBERNATION.
	 */
	if (vrtc->suspended || vrtc->hibernating)
		return;
	if (vrtc->alarm_irq_owed) {
		vrtc->alarm_queue(vrtc, 0);
		return;
	}
	if (!vrtc->alarm_time || vrtc->alarm_fired == vrtc->alarm_time) {
		vrtc->alarm_queue(vrtc, -1);
		return;
	}
	left = (time64_t)vrtc->alarm_time - meson_vrtc_rtc_now(vrtc);
	left = clamp_t(time64_t, left, 0, MAX_JIFFY_OFFSET / HZ);
	vrtc->alarm_queue(vrtc, (long)left * HZ);
}

static void meson_vrtc_alarm_work(struct work_struct *work)
{
	struct meson_vrtc_data *vrtc = container_of(to_delayed_work(work),
						    struct meson_vrtc_data, alarm_work);
	bool fire = false;

	scoped_guard(mutex, &vrtc->keep_lock) {
		/* Queued before either began: it is queued again after (alarm_arm). */
		if (vrtc->suspended || vrtc->hibernating)
			return;
		if (vrtc->alarm_irq_owed) {
			vrtc->alarm_irq_owed = false;
			fire = true;
		} else if (vrtc->alarm_fired != vrtc->alarm_time &&
			   meson_vrtc_alarm_passed(vrtc, meson_vrtc_rtc_now(vrtc))) {
			vrtc->alarm_fired = vrtc->alarm_time;
			fire = true;
		} else {
			meson_vrtc_alarm_arm(vrtc);	/* the clock moved: wait again */
		}
	}
	/* Unlocked: the core's work calls set_alarm or alarm_irq_enable back. */
	if (fire)
		vrtc->alarm_irq(vrtc);
}

/* Under keep_lock: the alarm becomes @alarm_time (0: none). */
static void meson_vrtc_store_alarm(struct meson_vrtc_data *vrtc, unsigned long alarm_time)
{
	if (vrtc->hibernating && meson_vrtc_alarm_passed(vrtc, meson_vrtc_rtc_now(vrtc)))
		vrtc->alarm_due = true;
	if (alarm_time != vrtc->alarm_time)
		vrtc->alarm_fired = 0;
	vrtc->alarm_time = alarm_time;
	meson_vrtc_alarm_arm(vrtc);
}

/* Under keep_lock: the seconds a poweroff hands the firmware, 0 for no wake. */
static unsigned long meson_vrtc_poweroff_secs(struct meson_vrtc_data *vrtc, time64_t now,
					      bool hibernation)
{
	if (hibernation && (vrtc->alarm_due || meson_vrtc_alarm_passed(vrtc, now)))
		return 1;
	if (vrtc->alarm_time && (time64_t)vrtc->alarm_time > now)
		return vrtc->alarm_time - now;
	return 0;
}

static int meson_vrtc_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct meson_vrtc_data *vrtc = container_of(nb, struct meson_vrtc_data, pm_nb);

	if (action != PM_HIBERNATION_PREPARE && action != PM_POST_HIBERNATION)
		return NOTIFY_DONE;

	guard(mutex)(&vrtc->keep_lock);
	vrtc->hibernating = action == PM_HIBERNATION_PREPARE;
	meson_vrtc_image_cookie = vrtc->hibernating ? get_random_u64() | 1 : 0;
	meson_vrtc_nosave_cookie = meson_vrtc_image_cookie;
	vrtc->alarm_due = false;
	if (meson_vrtc_alarm_passed(vrtc, meson_vrtc_rtc_now(vrtc))) {
		vrtc->alarm_time = 0;
		/* The core's timer for it is retired only by an interrupt. */
		vrtc->alarm_fired = 0;
		vrtc->alarm_irq_owed = true;
	}
	/* Failed or woken: no restore can follow, so what was held goes now. */
	if (vrtc->hold && !vrtc->hibernating) {
		vrtc->hold = false;
		if (vrtc->send_pending)
			meson_vrtc_pend_send(vrtc, 0);
		mod_delayed_work(system_percpu_wq, &vrtc->keep_work, 0);
	}
	/* At PM_POST_HIBERNATION: the alarm's wait, or the interrupt owed. */
	meson_vrtc_alarm_arm(vrtc);
	return NOTIFY_OK;
}

static void meson_vrtc_pm_unregister(void *data)
{
	unregister_pm_notifier(data);
}

static int meson_vrtc_set_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	dev_dbg(dev, "%s: alarm->enabled=%d\n", __func__, alarm->enabled);
	guard(mutex)(&vrtc->keep_lock);
	/*
	 * Every set is a new request: the core never hands over an alarm that
	 * has passed. The same time again (the clock stepped back between an
	 * interrupt and the core's look at its timers) is told again.
	 */
	if (alarm->enabled)
		vrtc->alarm_fired = 0;
	meson_vrtc_store_alarm(vrtc, alarm->enabled ? rtc_tm_to_time64(&alarm->time) : 0);

	return 0;
}

static int meson_vrtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	guard(mutex)(&vrtc->keep_lock);
	vrtc->enabled = enabled;
	/*
	 * The RTC core cancels an alarm (wakealarm 0, RTC_AIE_OFF, the last
	 * rtc_timer removed) with this call alone, not with set_alarm(): drop
	 * the alarm here, or the next suspend still arms the firmware with it.
	 */
	if (!enabled)
		meson_vrtc_store_alarm(vrtc, 0);
	return 0;
}

/*
 * One set of ops whether or not kept time exists: it can arrive after the RTC
 * is registered. set_time (hwclock -w, RTC_SYSTOHC) refuses while there is none.
 */
static const struct rtc_class_ops meson_vrtc_ops = {
	.read_time = meson_vrtc_read_time,
	.set_time = meson_vrtc_set_time,
	.set_alarm = meson_vrtc_set_alarm,
	.alarm_irq_enable = meson_vrtc_alarm_irq_enable,
	.ioctl = meson_vrtc_ioctl,
};

/*
 * The ops, and no update interrupt: the vRTC has no interrupt of its own, so
 * RTC_UIE_ON would queue a timer that a once-a-second interrupt never fires,
 * and a reader (hwclock) would block on /dev/rtc0 for nothing. Without the
 * feature the core refuses UIE (or emulates it by polling), and hwclock
 * busy-waits for the second instead.
 */
static void meson_vrtc_rtc_setup(struct rtc_device *rtc)
{
	rtc->ops = &meson_vrtc_ops;
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, rtc->features);
}

static struct rtc_device *meson_vrtc_rtc0_open(void)
{
	return rtc_class_open("rtc0");
}

static int meson_vrtc_hctosys_ret(void)
{
	return rtc_hctosys_ret;
}

static int meson_vrtc_probe(struct platform_device *pdev)
{
	struct meson_vrtc_data *vrtc;
	struct rtc_device *rtc;
	int ret;

	vrtc = devm_kzalloc(&pdev->dev, sizeof(*vrtc), GFP_KERNEL);
	if (!vrtc)
		return -ENOMEM;
	vrtc->dev = &pdev->dev;
	/*
	 * Before anything this probe sets: a battery chip's or rtc-efi's HCTOSYS,
	 * or userspace, already set a real time. A threshold, not a moved offset:
	 * an earlier RTC that reads the epoch moves it by about the boot time.
	 */
	vrtc->pre_set = ktime_get_real_seconds() > MESON_VRTC_REAL_TIME;
	ret = devm_mutex_init(&pdev->dev, &vrtc->keep_lock);
	if (ret)
		return ret;
	vrtc->send_retry = MESON_VRTC_SEND_RETRY_MIN;
	vrtc->sc_set_time = lc_scmi_vrtc_set_time;
	vrtc->sc_move_time = lc_scmi_vrtc_move_time;
	vrtc->wall_offset = meson_vrtc_wall_offset;
	vrtc->powering_off = meson_vrtc_powering_off;
	vrtc->sc_refresh = lc_scmi_vrtc_refresh;
	vrtc->set_clock = do_settimeofday64;
	vrtc->rtc0_open = meson_vrtc_rtc0_open;
	vrtc->hctosys_ret = meson_vrtc_hctosys_ret;
	vrtc->suspend_diff = rtc_suspend_diff;
	vrtc->boottime = ktime_get_boottime;
	vrtc->alarm_queue = meson_vrtc_alarm_queue;
	vrtc->alarm_irq = meson_vrtc_alarm_irq;
	/*
	 * One compatible on both families, and 0x84 does not tell them apart
	 * (its bit 1, the poweroff wake, is read only on GXL).
	 */
	vrtc->gxl = of_machine_is_compatible("amlogic,meson-gxl") ||
		    of_machine_is_compatible("amlogic,meson-gxm");
	INIT_DELAYED_WORK(&vrtc->keep_work, meson_vrtc_keep_work);
	INIT_DELAYED_WORK(&vrtc->send_work, meson_vrtc_send_work);
	INIT_DELAYED_WORK(&vrtc->alarm_work, meson_vrtc_alarm_work);
	init_irq_work(&vrtc->set_irq_work, meson_vrtc_set_irq_work);
	vrtc->set_nb.notifier_call = meson_vrtc_clock_notify;

	vrtc->io_alarm = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vrtc->io_alarm))
		return PTR_ERR(vrtc->io_alarm);
	/*
	 * No alarm is set yet. The word may still hold what an earlier kernel
	 * wrote at shutdown (it survives a kexec), and the firmware would read
	 * it as the next suspend's alarm.
	 */
	meson_vrtc_set_wakeup_time(vrtc, 0);

	device_init_wakeup(&pdev->dev, true);

	platform_set_drvdata(pdev, vrtc);

	/* Until the SC's answer, keep_work finds no record and returns. */
	ret = pvclock_gtod_register_notifier(&vrtc->set_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&pdev->dev, meson_vrtc_keep_stop, vrtc);
	if (ret)
		return ret;

	/* After keep_stop, so that it goes first: it queues keep_work. */
	vrtc->pm_nb.notifier_call = meson_vrtc_pm_notify;
	ret = register_pm_notifier(&vrtc->pm_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&pdev->dev, meson_vrtc_pm_unregister, &vrtc->pm_nb);
	if (ret)
		return ret;

	rtc = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(rtc))
		return PTR_ERR(rtc);

	meson_vrtc_rtc_setup(rtc);
	vrtc->rtc = rtc;
	ret = devm_rtc_register_device(rtc);
	if (ret)
		return ret;
	/*
	 * After the registration, so that it runs before the unregistration: a
	 * fire after the ops are gone would leave the core's wakeup source held
	 * (rtc_update_irq() stays awake; its work returns before it relaxes).
	 */
	ret = devm_add_action_or_reset(&pdev->dev, meson_vrtc_alarm_stop, vrtc);
	if (ret)
		return ret;
	/* After this RTC's own HCTOSYS, so that set is never taken for a user's. */
	vrtc->base_offset = vrtc->wall_offset();

	/*
	 * Kept time is where the SC says (lc-vrtc), now or once that device
	 * binds. -ENODEV: no lc-vrtc in this kernel, so no kept time.
	 */
	ret = lc_scmi_vrtc_kept_watch(meson_vrtc_keep_attach, vrtc);
	if (!ret)
		ret = devm_add_action_or_reset(&pdev->dev, meson_vrtc_keep_unwatch, vrtc);
	else if (ret == -ENODEV)
		ret = 0;
	return ret;
}

/*
 * A poweroff wakes on the alarm too, where the firmware counts it (the open
 * SM1 and G12B SCs; the design notes
 * Hibernation): hand it the seconds to the alarm
 * as suspend does, or 0, so a value left from earlier never arms it. Only
 * hibernation's poweroff wakes at once on an alarm that has passed: it passed
 * while the image was written.
 *
 * A GXL SC wakes from a poweroff only where it is built to (SCP_GXL_POWEROFF_WAKE)
 * and says so (lc-vrtc attribute bit 1, the design notes):
 * elsewhere on GXL nothing is handed and nothing is logged, as the board stays off.
 */
static void meson_vrtc_shutdown(struct platform_device *pdev)
{
	struct meson_vrtc_data *vrtc = platform_get_drvdata(pdev);
	unsigned long secs;
	void __iomem *io;
	time64_t now;
	int ret;

	guard(mutex)(&vrtc->keep_lock);
	io = meson_vrtc_keep_io(vrtc);
	/* Not a send from before the first run: the next boot decides afresh. */
	if (io && !vrtc->hold && meson_vrtc_unsent(vrtc)) {
		ret = meson_vrtc_send_clock(vrtc);
		if (ret) {
			vrtc->send_pending = true;
			dev_warn(&pdev->dev, "clock not sent to the SC at shutdown: %d\n", ret);
		}
	}
	/*
	 * The alarm was set on read_time()'s clock: count to it on that clock,
	 * which is the system's where the send failed. The SC counts seconds, so
	 * they are right whatever its record says.
	 */
	now = meson_vrtc_rtc_now(vrtc);
	/* Nothing sends or stores after this. */
	vrtc->suspended = true;
	secs = meson_vrtc_poweroff_secs(vrtc, now, system_entering_hibernation());
	if (vrtc->gxl && !(io && vrtc->sc_wakes))
		secs = 0;
	/* A restart or kexec: 0, so no firmware wakes the next boot at this alarm. */
	if (!vrtc->powering_off())
		secs = 0;
	meson_vrtc_set_wakeup_time(vrtc, secs);
	if (secs)
		dev_info(&pdev->dev, "poweroff wakes in %lus\n", secs);
}

/* HCTOSYS's result, where rtc0 is registered and no run has seen it yet. */
static void meson_vrtc_latch_rtc0(struct meson_vrtc_data *vrtc)
{
	struct rtc_device *rtc0;
	ktime_t off;

	scoped_guard(mutex, &vrtc->keep_lock) {
		if (vrtc->hctosys_latched || vrtc->first_done || vrtc->restore_run)
			return;
	}
	rtc0 = vrtc->rtc0_open();
	if (!rtc0)
		return;
	off = vrtc->wall_offset();
	scoped_guard(mutex, &vrtc->keep_lock)
		meson_vrtc_latch(vrtc, vrtc->hctosys_ret(), off);
	rtc_class_close(rtc0);
}

/* Also .poweroff, for hibernation. */
static int meson_vrtc_suspend(struct device *dev)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	dev_dbg(dev, "%s\n", __func__);
	/* Before any rtc_resume(), which writes over it. */
	meson_vrtc_latch_rtc0(vrtc);
	scoped_guard(mutex, &vrtc->keep_lock) {
		void __iomem *io = meson_vrtc_keep_io(vrtc);
		/* The alarm was set on read_time()'s clock: compare on it too. */
		time64_t local_time = meson_vrtc_rtc_now(vrtc);
		time64_t rec;
		long alarm_secs;

		/*
		 * Not at .prepare: a send that timed out there may have landed since,
		 * and the record then holds the step already.
		 */
		vrtc->sleep_offset = 0;
		if (io && meson_vrtc_unsent(vrtc) &&
		    meson_vrtc_record(vrtc, io, &rec))
			vrtc->sleep_offset = local_time - rec;
		vrtc->sleeping = true;
		vrtc->suspended = true;
		/* A send, or a set, that failed may land yet: its step is no sleep. */
		vrtc->sleep_noted = io && !vrtc->send_pending &&
				    !vrtc->set_failed &&
				    meson_vrtc_keep_read_retry(vrtc, io, &vrtc->sleep_rec);
		vrtc->sleep_boot = vrtc->boottime();
		if (vrtc->alarm_due) {
			meson_vrtc_set_wakeup_time(vrtc, 1);
			dev_warn(dev, "an alarm passed during the hibernate, waking in 1s\n");
		} else if (vrtc->alarm_time) {
			dev_dbg(dev, "alarm_time = %lus, local_time=%llds\n",
				vrtc->alarm_time, local_time);
			alarm_secs = vrtc->alarm_time - local_time;
			if (alarm_secs > 0) {
				meson_vrtc_set_wakeup_time(vrtc, alarm_secs);
				dev_dbg(dev, "system will wakeup in %lds.\n",
					alarm_secs);
			} else {
				/*
				 * The alarm is due already: it came due while
				 * devices were suspending (a slow suspend
				 * callback), or before the suspend began, with no
				 * interrupt here to have fired it. Skipping it
				 * would leave the system asleep until some other
				 * wake source fires, so ask the firmware for the
				 * shortest wake it counts.
				 */
				meson_vrtc_set_wakeup_time(vrtc, 1);
				dev_warn(dev, "alarm passed %lds ago during suspend, waking in 1s\n",
					 -alarm_secs);
			}
		}
	}
	/* Not under keep_lock: the send takes it. A pending send stays pending. */
	cancel_delayed_work_sync(&vrtc->send_work);

	return 0;
}

static int meson_vrtc_resume(struct device *dev)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	dev_dbg(dev, "%s\n", __func__);

	guard(mutex)(&vrtc->keep_lock);
	meson_vrtc_set_wakeup_time(vrtc, 0);
	/*
	 * The wake does not decide the alarm. Nothing here is an interrupt to say the
	 * alarm fired, and at this callback the system clock still lacks the sleep:
	 * rtc_resume() adds it for rtc0, and .complete runs after every device's
	 * resume, so .complete is where the clock first holds the whole sleep and can
	 * say whether the alarm has come due -- and it is decided there, once.
	 * Clearing the alarm here lost a wakealarm still in the future: the caller set
	 * it through the RTC core once, which never calls set_alarm() again, so the
	 * next suspend armed the firmware with nothing.
	 */
	return 0;
}

/* The boot kernel freezes too, before a restore; nothing is held there. */
static int meson_vrtc_freeze(struct device *dev)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	scoped_guard(mutex, &vrtc->keep_lock)
		vrtc->hold = vrtc->hibernating;
	return meson_vrtc_suspend(dev);
}

static int meson_vrtc_thaw(struct device *dev)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	scoped_guard(mutex, &vrtc->keep_lock)
		meson_vrtc_nosave_cookie = 0;
	return meson_vrtc_resume(dev);
}

/*
 * Under keep_lock, in a restored kernel: drop what the image held, whose clock
 * lacks the off time and whose SC is gone, and ask the SC there is now.
 */
static void meson_vrtc_drop_image(struct meson_vrtc_data *vrtc)
{
	int ret;

	/*
	 * What the freeze noted of rtc0 says by how much the clock was set apart
	 * from it, if that clock was one to trust; read once, as the next suspend
	 * notes anew. Frozen again before that restore's first run: the one kept.
	 * Whether a step was unsent then, before anything here clears it, with it.
	 */
	if (vrtc->first_done || (vrtc->hctosys_latched && !vrtc->hctosys)) {
		if (!vrtc->suspend_diff(&vrtc->restore_diff))
			vrtc->restore_diff = 0;
		vrtc->restore_unsent = meson_vrtc_unsent(vrtc);
	} else if (!vrtc->restore_run) {
		vrtc->restore_diff = 0;
		vrtc->restore_unsent = false;
	}
	vrtc->restore_run = true;
	vrtc->hctosys_latched = false;
	vrtc->chip_late = false;
	vrtc->chip_watch = false;
	vrtc->chip_wait = 0;
	vrtc->send_chip = false;
	vrtc->hold = false;
	vrtc->restored = true;
	vrtc->pre_set = false;
	vrtc->base_offset = 0;
	vrtc->first_done = false;
	vrtc->keep_valid = false;
	vrtc->send_pending = false;
	vrtc->send_write = false;
	vrtc->set_failed = false;
	vrtc->send_retry = MESON_VRTC_SEND_RETRY_MIN;
	ret = meson_vrtc_refresh(vrtc);
	/*
	 * -ENODEV: the image had no answer either, and the watch is still armed,
	 * or this SC keeps no record; -EOPNOTSUPP: it refuses the protocol. None is
	 * an answer that a retry would change.
	 */
	vrtc->refresh_pending = ret && !meson_vrtc_refresh_final(ret);
	vrtc->refresh_at = jiffies;
	if (vrtc->refresh_pending)
		dev_warn(vrtc->dev, "no answer from the SC at the restore: %d\n", ret);
}

/*
 * Before the RTC class device's rtc_resume(). Also delivered, with no image, for
 * a hibernate aborted before its snapshot: that one is a .thaw.
 */
static int meson_vrtc_restore(struct device *dev)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	scoped_guard(mutex, &vrtc->keep_lock) {
		if (meson_vrtc_image_cookie == meson_vrtc_nosave_cookie)
			meson_vrtc_nosave_cookie = 0;
		else
			meson_vrtc_drop_image(vrtc);
	}
	return meson_vrtc_resume(dev);
}

/*
 * Before any device suspends, rtc0 included: rtc_suspend() notes this RTC's
 * time, and a send landing between that note and the vRTC's own suspend moves
 * the record under it, so that rtc_resume() would take the step for sleep and
 * add it to the clock again. Send the step now, and keep the keeper still until
 * .complete, which the PM core calls wherever .prepare was. A failed send does
 * not stop the suspend: it stays pending for after it.
 */
static int meson_vrtc_prepare(struct device *dev)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);
	int ret;

	scoped_guard(mutex, &vrtc->keep_lock) {
		vrtc->prepare_alarm = vrtc->alarm_time;
		if (meson_vrtc_keep_io(vrtc) && !vrtc->hold &&
		    meson_vrtc_unsent(vrtc)) {
			ret = meson_vrtc_send_clock(vrtc);
			if (ret) {
				vrtc->send_pending = true;
				dev_warn(dev, "clock not sent to the SC before the suspend: %d\n",
					 ret);
			}
		}
		vrtc->suspended = true;
	}
	/*
	 * Not under keep_lock: both take it. keep_work too, which may be reading
	 * rtc0 over a bus that is about to suspend; .complete queues it again.
	 */
	cancel_delayed_work_sync(&vrtc->keep_work);
	cancel_delayed_work_sync(&vrtc->send_work);
	/* The firmware has the alarm now; .complete queues this again. */
	cancel_delayed_work_sync(&vrtc->alarm_work);

	return 0;
}

/*
 * Under keep_lock, at a restore's .complete: the clock has what rtc_resume()
 * added, and what it holds is not a set until this is over.
 */
static void meson_vrtc_restored(struct meson_vrtc_data *vrtc)
{
	struct timespec64 ts;
	int ret;

	vrtc->restored = false;
	/* Not NTP-synced: no 11-minute write before the first run has decided. */
	ktime_get_real_ts64(&ts);
	ret = vrtc->set_clock(&ts);
	if (ret)
		dev_warn(vrtc->dev, "clock not set to itself after the restore: %d\n", ret);
	vrtc->base_offset = vrtc->wall_offset();
}

/*
 * Under keep_lock, at .complete: add to the clock the sleep that rtc_resume()
 * missed, as with a chip as rtc0 whose read failed, or no rtc0 at all. The record
 * counted it. The clock's own advance is boottime's, which a set of the clock
 * does not move: an unsent step, or one made in the sleep, is neither taken for
 * sleep nor undone. Two crystals differ by less than a thousandth.
 */
static void meson_vrtc_add_missed_sleep(struct meson_vrtc_data *vrtc)
{
	void __iomem *io = meson_vrtc_keep_io(vrtc);
	s64 slept, missed;	/* s, ms */
	struct timespec64 ts;
	ktime_t off, moved;
	time64_t rec;
	int ret;

	if (!vrtc->sleep_noted || !io ||
	    !meson_vrtc_keep_read_retry(vrtc, io, &rec))
		return;
	slept = rec - vrtc->sleep_rec;
	missed = slept * MSEC_PER_SEC - ktime_ms_delta(vrtc->boottime(), vrtc->sleep_boot);
	/* A thousandth of slept seconds is as many ms. */
	if (missed <= MESON_VRTC_SET_SLACK * MSEC_PER_SEC || missed <= slept)
		return;

	off = vrtc->wall_offset();
	ts = ktime_to_timespec64(ktime_add_ms(ktime_get_real(), missed));
	ret = vrtc->set_clock(&ts);
	if (ret) {
		dev_warn(vrtc->dev, "%lld ms of sleep not added to the clock: %d\n", missed, ret);
		return;
	}
	dev_info(vrtc->dev, "%lld ms of sleep added to the clock\n", missed);
	/* It is no set to send, nor one made since the boot or since HCTOSYS. */
	moved = ktime_sub(vrtc->wall_offset(), off);
	vrtc->sent_offset = ktime_add(vrtc->sent_offset, moved);
	vrtc->base_offset = ktime_add(vrtc->base_offset, moved);
	vrtc->hctosys_offset = ktime_add(vrtc->hctosys_offset, moved);
}

/*
 * After every device's resume, rtc_resume() included, on suspend, s2idle and
 * every hibernation exit (PM_POST_SUSPEND is not sent for hibernation): the
 * sleep is in the clock, so a pending send may go and a set made while
 * suspended is looked at.
 */
static void meson_vrtc_complete(struct device *dev)
{
	struct meson_vrtc_data *vrtc = dev_get_drvdata(dev);

	scoped_guard(mutex, &vrtc->keep_lock) {
		if (vrtc->restored)
			meson_vrtc_restored(vrtc);
		else
			meson_vrtc_add_missed_sleep(vrtc);
		/* Not for a .complete whose suspend does not get to this device. */
		vrtc->sleep_noted = false;
		vrtc->suspended = false;
		/* The system clock has the sleep now, from rtc_resume() or from here. */
		vrtc->sleeping = false;
		vrtc->sleep_offset = 0;
		/* After alarmtimer_resume(): its timer for the sleep goes with it. */
		if (vrtc->hibernating) {
			vrtc->alarm_time = vrtc->prepare_alarm;
			vrtc->alarm_due = false;
		} else if (meson_vrtc_alarm_passed(vrtc, meson_vrtc_rtc_now(vrtc))) {
			/*
			 * Outside a hibernate, the one wake this callback can speak of
			 * is an alarm that has passed: it is spent, and a suspend after
			 * it must not arm the firmware with the shortest wake again. One
			 * still in the future was not the wake -- something else woke the
			 * board -- so it stays for the next suspend to arm, as the RTC
			 * core set it once and does not set it again.
			 *
			 * The core still holds its timer for it, and only an
			 * interrupt retires that: owe it one, so the core expires
			 * the timer and arms the next or none.
			 */
			vrtc->alarm_time = 0;
			vrtc->alarm_fired = 0;
			vrtc->alarm_irq_owed = true;
		}
		if (vrtc->send_pending)
			meson_vrtc_pend_send(vrtc, 0);
		meson_vrtc_alarm_arm(vrtc);
	}
	mod_delayed_work(system_percpu_wq, &vrtc->keep_work, 0);
}

static const struct dev_pm_ops meson_vrtc_pm_ops = {
	.suspend = pm_sleep_ptr(meson_vrtc_suspend),
	.resume = pm_sleep_ptr(meson_vrtc_resume),
	.freeze = pm_sleep_ptr(meson_vrtc_freeze),
	.thaw = pm_sleep_ptr(meson_vrtc_thaw),
	.poweroff = pm_sleep_ptr(meson_vrtc_suspend),
	.restore = pm_sleep_ptr(meson_vrtc_restore),
	.prepare = meson_vrtc_prepare,
	.complete = meson_vrtc_complete,
};

static const struct of_device_id meson_vrtc_dt_match[] = {
	{ .compatible = "amlogic,meson-vrtc"},
	{},
};
MODULE_DEVICE_TABLE(of, meson_vrtc_dt_match);

static struct platform_driver meson_vrtc_driver = {
	.probe = meson_vrtc_probe,
	.shutdown = meson_vrtc_shutdown,
	.driver = {
		.name = "meson-vrtc",
		.of_match_table = meson_vrtc_dt_match,
		.pm = &meson_vrtc_pm_ops,
		/*
		 * No unbind: the record mapping is a devres taken after the RTC
		 * was registered, so an unbind would release it while the RTC and
		 * the works still read it. The driver is built in, so nothing
		 * else removes it.
		 */
		.suppress_bind_attrs = true,
	},
};

module_platform_driver(meson_vrtc_driver);

#if IS_ENABLED(CONFIG_RTC_DRV_MESON_VRTC_KUNIT_TEST)
#include "rtc-meson-vrtc-test.c"
#endif

MODULE_DESCRIPTION("Amlogic Virtual Wakeup RTC Timer driver");
MODULE_LICENSE("GPL");
