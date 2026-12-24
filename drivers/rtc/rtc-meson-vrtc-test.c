// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests of the vRTC's wake alarm across suspend and hibernate, included
 * by rtc-meson-vrtc.c. The driver's own callbacks run on a device with no
 * kept time, so its clock is the system clock, and the firmware's alarm word
 * is a word of memory. The alarms are ALARM_AWAY seconds from now, so the
 * test's own run time decides nothing.
 *
 * The cases from vrtc_test_prepare_unseen() on have a kept time: the record is
 * four words of memory and the SC's SET_TIME is vrtc_test_sc_set_time(), so a
 * send never reaches a real SC, from whatever thread it is made. The record is
 * the SC's to write, so it is the fake SC that writes it: vrtc_test_rec_write()
 * is the test's stand for the keeper, and nothing in the driver does. Its
 * MOVE_TIME is vrtc_test_sc_move_time(), which keeps the record's state, as an SC
 * that claims bit 2 does (the vrtc_test_ks_ cases).
 */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/debug_locks.h>
#include <linux/lockdep.h>
#include <linux/mman.h>

#define ALARM_AWAY	1000
#define ALARM_SOON	60	/* s: the wakealarm of step 22's reproduction */
#define CLOCK_STEP	600	/* s: the clock step the SC has not been sent */

struct meson_vrtc_test {
	struct meson_vrtc_data vrtc;
	struct device *dev;
	u32 word;
	u32 rec[MESON_VRTC_KEEP_SIZE / sizeof(u32)];
	int sc_ret;		/* what SET_TIME answers */
	int sc_calls;
	bool sc_steps;		/* the clock is stepped while SET_TIME is made */
	bool restarting;	/* the shutdown is a restart or kexec, not a poweroff */
	int alarm_irqs;		/* rtc_update_irq() calls the alarm's work made */
	int alarm_queues;	/* the alarm's work queued, and the last delay */
	long alarm_delay;	/* -1: cancelled */
	ktime_t wall_step;	/* what that step moved the wall offset by */
	int refresh_ret;	/* what the SC's refresh answers */
	int refresh_calls;
	int set_calls;		/* sets of the system clock, and the last one */
	time64_t set_last;
	struct platform_device pdev;	/* for the shutdown callback */
	struct rtc_device *chip;	/* the stub that is rtc0, or NULL */
	int chip_ret;			/* what its read answers */
	time64_t chip_ahead;		/* its time less the system clock */
	int chip_reads;
	bool chip_suspends;		/* .prepare comes while it is read */
	bool chip_locked;		/* it was read with keep_lock held */
	int opens;			/* lookups of rtc0 */
	int open_from;			/* those that come before it registers */
	int hctosys;			/* rtc_hctosys_ret */
	bool diff_read;			/* rtc_suspend_diff(), and what it says */
	time64_t diff;
	int diff_calls;
	ktime_t boot_step;		/* the sleep in boottime: what rtc_resume() added */
	bool set_moves;			/* a set of the clock moves the wall offset */
	int set_ret;			/* what it answers */
	bool sc_lands;			/* a SET_TIME that fails lands all the same */
	u32 rec_magic;			/* the fake SC's state: "VRTK", or "VRTN" */
	int sc_moves;			/* of sc_calls, the MOVE_TIMEs */
	bool sc_last_write;		/* the last send was a SET_TIME */
	bool refresh_sync;		/* the SC after a restore claims bit 2 */
};

/* The case running: SET_TIME has no argument to find it by. */
static struct meson_vrtc_test *vrtc_test_sc;

/*
 * The fake SC's writer, as the SC stores a record: the magic gone first and
 * back last, so a reader that meets it mid-store retries (step 20's reader).
 * The kernel has none: the SC is the record's only writer.
 */
static void vrtc_test_rec_write(struct meson_vrtc_test *t, time64_t time)
{
	u32 lo = lower_32_bits(time), hi = upper_32_bits(time);

	t->rec[MESON_VRTC_KEEP_WORD_MAGIC / 4] = 0;
	t->rec[MESON_VRTC_KEEP_WORD_LO / 4] = lo;
	t->rec[MESON_VRTC_KEEP_WORD_HI / 4] = hi;
	t->rec[MESON_VRTC_KEEP_WORD_CHECK / 4] = ~(t->rec_magic ^ lo ^ hi);
	t->rec[MESON_VRTC_KEEP_WORD_MAGIC / 4] = t->rec_magic;
}

/* The record as the driver reads it, on the SC it has. */
static bool vrtc_test_keep_read(struct meson_vrtc_test *t, time64_t *rec)
{
	return meson_vrtc_keep_read((void __iomem *)t->rec, t->vrtc.sc_sync, rec, NULL);
}

/* The SC's state as the record holds it: valid and known good, or not. */
static bool vrtc_test_rec_good(struct meson_vrtc_test *t)
{
	time64_t rec;
	bool good = false;

	return meson_vrtc_keep_read((void __iomem *)t->rec, true, &rec, &good) && good;
}

static bool vrtc_test_rec_not_good(struct meson_vrtc_test *t)
{
	time64_t rec;
	bool good = true;

	return meson_vrtc_keep_read((void __iomem *)t->rec, true, &rec, &good) && !good;
}

static int vrtc_test_sc_send(time64_t time, bool write)
{
	struct meson_vrtc_test *t = vrtc_test_sc;
	time64_t rec;

	t->sc_calls++;
	t->sc_last_write = write;
	if (!write)
		t->sc_moves++;
	if (t->sc_steps)
		t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	if (!t->sc_ret || t->sc_lands) {
		/* SET_TIME marks it good; MOVE_TIME keeps the state, "VRTN" over none. */
		if (write)
			t->rec_magic = MESON_VRTC_KEEP_MAGIC;
		else if (!meson_vrtc_keep_read((void __iomem *)t->rec, true, &rec, NULL))
			t->rec_magic = MESON_VRTC_KEEP_MAGIC_NOT_GOOD;
		vrtc_test_rec_write(t, time);
	}
	return t->sc_ret;
}

static int vrtc_test_sc_set_time(time64_t time)
{
	return vrtc_test_sc_send(time, true);
}

/* An SC without bit 2 has no MOVE_TIME: the driver never sends one there. */
static int vrtc_test_sc_move_time(time64_t time)
{
	return vrtc_test_sc_send(time, false);
}

/* The real wall offset, with a step no test may make to the real clock. */
static ktime_t vrtc_test_wall_offset(void)
{
	return ktime_add(meson_vrtc_wall_offset(), vrtc_test_sc->wall_step);
}

/* Where the record is, to the SC: nothing is mapped there, keep_map is the record. */
#define TEST_KEEP_ADDR	0x1000

static int vrtc_test_sc_refresh(struct lc_scmi_vrtc_kept *kept)
{
	vrtc_test_sc->refresh_calls++;
	if (vrtc_test_sc->refresh_ret)
		return vrtc_test_sc->refresh_ret;
	kept->addr = TEST_KEEP_ADDR;
	kept->size = MESON_VRTC_KEEP_SIZE;
	kept->sc_sync = vrtc_test_sc->refresh_sync;
	return 0;
}

/* The real clock is never set. */
static int vrtc_test_set_clock(const struct timespec64 *ts)
{
	vrtc_test_sc->set_calls++;
	vrtc_test_sc->set_last = ts->tv_sec;
	if (vrtc_test_sc->set_ret)
		return vrtc_test_sc->set_ret;
	if (vrtc_test_sc->set_moves)
		vrtc_test_sc->wall_step = ktime_add(vrtc_test_sc->wall_step,
						    ktime_sub(timespec64_to_ktime(*ts),
							      ktime_get_real()));
	return 0;
}

static ktime_t vrtc_test_boottime(void)
{
	return ktime_add(ktime_get_boottime(), vrtc_test_sc->boot_step);
}

static time64_t vrtc_test_now(void)
{
	return ktime_get_real_seconds();
}

static int vrtc_test_chip_read(struct device *dev, struct rtc_time *tm)
{
	struct meson_vrtc_test *t = vrtc_test_sc;

	t->chip_reads++;
#ifdef CONFIG_LOCKDEP
	if (lockdep_is_held(&t->vrtc.keep_lock) == LOCK_STATE_HELD)
		t->chip_locked = true;
#endif
	if (t->chip_suspends)
		t->vrtc.suspended = true;
	if (t->chip_ret)
		return t->chip_ret;
	rtc_time64_to_tm(vrtc_test_now() + t->chip_ahead, tm);
	return 0;
}

static const struct rtc_class_ops vrtc_test_chip_ops = {
	.read_time = vrtc_test_chip_read,
};

static struct rtc_device *vrtc_test_rtc0_open(void)
{
	struct meson_vrtc_test *t = vrtc_test_sc;

	t->opens++;
	if (!t->chip || t->opens <= t->open_from)
		return NULL;
	return rtc_class_open(dev_name(&t->chip->dev));
}

static int vrtc_test_hctosys_ret(void)
{
	return vrtc_test_sc->hctosys;
}

static bool vrtc_test_suspend_diff(time64_t *diff)
{
	vrtc_test_sc->diff_calls++;
	if (vrtc_test_sc->diff_read)
		*diff = vrtc_test_sc->diff;
	return vrtc_test_sc->diff_read;
}

/* The alarm's work is never queued for real: a case runs it by hand. */
static void vrtc_test_alarm_queue(struct meson_vrtc_data *vrtc, long delay)
{
	vrtc_test_sc->alarm_queues++;
	vrtc_test_sc->alarm_delay = delay;
}

static void vrtc_test_alarm_irq(struct meson_vrtc_data *vrtc)
{
	vrtc_test_sc->alarm_irqs++;
}

/* Every shutdown here is a poweroff unless a case says it restarts. */
static bool vrtc_test_powering_off(void)
{
	return !vrtc_test_sc->restarting;
}

static int vrtc_test_init(struct kunit *test)
{
	struct meson_vrtc_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	/*
	 * With RTC_BUILD_FLOOR the kernel's clock is never behind its build
	 * (HCTOSYS starts it there), and a chip reading behind the build is
	 * refused as lost. A test's chip may read CLOCK_STEP behind the clock,
	 * so the clock starts at least two steps past the floor; a forward step
	 * only, and none where the clock already is.
	 */
	if (rtc_build_floor() && vrtc_test_now() < rtc_build_floor() + 2 * CLOCK_STEP) {
		struct timespec64 ts = { .tv_sec = rtc_build_floor() + 2 * CLOCK_STEP };

		KUNIT_ASSERT_EQ(test, do_settimeofday64(&ts), 0);
	}
	/* A passed alarm is at 1 or later (0 is no alarm), so now has to be too. */
	KUNIT_ASSERT_GE(test, vrtc_test_now(), (time64_t)1);
	t->dev = kunit_device_register(test, "meson-vrtc-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->dev);
	t->vrtc.dev = t->dev;
	t->vrtc.io_alarm = (void __iomem *)&t->word;
	mutex_init(&t->vrtc.keep_lock);
	t->vrtc.sc_set_time = vrtc_test_sc_set_time;
	t->vrtc.sc_move_time = vrtc_test_sc_move_time;
	t->rec_magic = MESON_VRTC_KEEP_MAGIC;
	t->vrtc.wall_offset = vrtc_test_wall_offset;
	t->vrtc.powering_off = vrtc_test_powering_off;
	t->vrtc.alarm_queue = vrtc_test_alarm_queue;
	t->vrtc.alarm_irq = vrtc_test_alarm_irq;
	INIT_DELAYED_WORK(&t->vrtc.alarm_work, meson_vrtc_alarm_work);
	t->vrtc.sc_refresh = vrtc_test_sc_refresh;
	t->vrtc.set_clock = vrtc_test_set_clock;
	t->vrtc.rtc0_open = vrtc_test_rtc0_open;
	t->vrtc.hctosys_ret = vrtc_test_hctosys_ret;
	t->vrtc.suspend_diff = vrtc_test_suspend_diff;
	t->vrtc.boottime = vrtc_test_boottime;
	t->hctosys = -ENODEV;
	t->vrtc.keep_map = (void __iomem *)t->rec;
	t->vrtc.keep_addr = TEST_KEEP_ADDR;
	t->vrtc.send_retry = MESON_VRTC_SEND_RETRY_MIN;
	vrtc_test_sc = t;
	INIT_DELAYED_WORK(&t->vrtc.keep_work, meson_vrtc_keep_work);
	INIT_DELAYED_WORK(&t->vrtc.send_work, meson_vrtc_send_work);
	dev_set_drvdata(t->dev, &t->vrtc);
	t->pdev.dev.init_name = "meson-vrtc-test";
	platform_set_drvdata(&t->pdev, &t->vrtc);
	test->priv = t;
	return 0;
}

static void vrtc_test_exit(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	if (!t)
		return;
	cancel_delayed_work_sync(&t->vrtc.keep_work);
	cancel_delayed_work_sync(&t->vrtc.send_work);
	cancel_delayed_work_sync(&t->vrtc.alarm_work);
	/*
	 * Every case on an SC without bit 2 (all but the known-good ones) is the
	 * old-SC fallback: no MOVE_TIME is ever sent there.
	 */
	if (!t->vrtc.sc_sync)
		KUNIT_EXPECT_EQ(test, t->sc_moves, 0);
	meson_vrtc_image_cookie = 0;
	meson_vrtc_nosave_cookie = 0;
}

/* An alarm @away seconds from now; negative: one that has passed. */
static unsigned long vrtc_test_alarm(long away)
{
	time64_t now = vrtc_test_now();

	/* A clock near the epoch still has a passed alarm: 1 is before any now. */
	return now + away > 0 ? now + away : 1;
}

static void vrtc_test_set_alarm(struct meson_vrtc_test *t, unsigned long at)
{
	struct rtc_wkalrm alarm = { .enabled = !!at };

	rtc_time64_to_tm(at, &alarm.time);
	meson_vrtc_set_alarm(t->dev, &alarm);
}

static void vrtc_test_notify(struct meson_vrtc_test *t, unsigned long action)
{
	meson_vrtc_pm_notify(&t->vrtc.pm_nb, action, NULL);
}

/* The devices' way to the snapshot and back: .prepare .freeze .thaw .complete */
static void vrtc_test_snapshot(struct meson_vrtc_test *t)
{
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	meson_vrtc_resume(t->dev);
	meson_vrtc_complete(t->dev);
}

static unsigned long vrtc_test_poweroff(struct meson_vrtc_test *t, bool hibernation)
{
	return meson_vrtc_poweroff_secs(&t->vrtc, vrtc_test_now(), hibernation);
}

/* Seconds to an alarm set ALARM_AWAY ahead, give or take the test's run. */
#define EXPECT_AWAY(test, secs) do {					\
	unsigned long __s = (secs);					\
	KUNIT_EXPECT_LE(test, __s, (unsigned long)ALARM_AWAY);		\
	KUNIT_EXPECT_GT(test, __s, (unsigned long)ALARM_AWAY - 60);	\
} while (0)

/* The same for the 60 s alarm, whose run-time allowance is its own tenth. */
#define EXPECT_SOON(test, secs) do {					\
	unsigned long __s = (secs);					\
	KUNIT_EXPECT_LE(test, __s, (unsigned long)ALARM_SOON);		\
	KUNIT_EXPECT_GT(test, __s, (unsigned long)ALARM_SOON - 10);	\
} while (0)

/*
 * Outside a hibernate: the resume clears the firmware's word, and .complete
 * keeps an alarm still in the future, which woke nothing, for the next suspend.
 */
static void vrtc_test_plain_suspend(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_alarm(ALARM_AWAY);

	vrtc_test_set_alarm(t, at);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	EXPECT_AWAY(test, t->word);
	meson_vrtc_resume(t->dev);
	KUNIT_EXPECT_EQ(test, t->word, 0);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, at);
}

/* A plain suspend on a passed alarm wakes in 1 s, and no due flag is set outside a hibernate. */
static void vrtc_test_plain_passed(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_alarm(-ALARM_AWAY));
	meson_vrtc_suspend(t->dev);
	KUNIT_EXPECT_EQ(test, t->word, 1);
	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	KUNIT_EXPECT_FALSE(test, t->vrtc.alarm_due);
}

/* A plain poweroff wakes on a coming alarm only. */
static void vrtc_test_plain_poweroff(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	KUNIT_EXPECT_EQ(test, vrtc_test_poweroff(t, false), 0);
	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	EXPECT_AWAY(test, vrtc_test_poweroff(t, false));
	vrtc_test_set_alarm(t, vrtc_test_alarm(-ALARM_AWAY));
	KUNIT_EXPECT_EQ(test, vrtc_test_poweroff(t, false), 0);
}

/*
 * Step 22, the bug: echo +60 > wakealarm, a suspend, a wake that is not the
 * alarm's, then a second suspend. The RTC core was told the alarm once and is
 * never told it again, so the driver has to keep one that has not come due.
 */
static void vrtc_test_plain_rearm(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_alarm(ALARM_SOON);

	vrtc_test_set_alarm(t, at);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	EXPECT_SOON(test, t->word);
	/* Some other wake source ended the sleep, with the alarm still to come. */
	meson_vrtc_resume(t->dev);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, at);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	EXPECT_SOON(test, t->word);
}

/* The wake was the alarm's: by the .complete that ends the sleep it has passed. */
static void vrtc_test_plain_fired(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	EXPECT_AWAY(test, t->word);
	/* The firmware woke the board at it: the clock has reached it by the wake. */
	t->vrtc.alarm_time = vrtc_test_alarm(-ALARM_AWAY);
	meson_vrtc_resume(t->dev);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, 0);
	/* A suspend after a spent alarm arms nothing, rather than a 1 s wake. */
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	KUNIT_EXPECT_EQ(test, t->word, 0);
}

/* The landed bug: rtcwake -m disk. The alarm outlives the thaw; the word does not. */
static void vrtc_test_hibernate_alarm(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	vrtc_test_snapshot(t);
	KUNIT_EXPECT_EQ(test, t->word, 0);
	EXPECT_AWAY(test, vrtc_test_poweroff(t, true));
}

/* No alarm: hibernation's poweroff arms nothing. */
static void vrtc_test_hibernate_none(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	vrtc_test_snapshot(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_poweroff(t, true), 0);
}

/* An alarm that passed before the hibernate is dropped at its start. */
static void vrtc_test_hibernate_stale(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_alarm(-ALARM_AWAY));
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, 0);
	vrtc_test_snapshot(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_poweroff(t, true), 0);
}

/* One that passes while the image is written wakes at once, and only hibernation's poweroff. */
static void vrtc_test_hibernate_passes(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	vrtc_test_snapshot(t);
	t->vrtc.alarm_time = vrtc_test_alarm(-ALARM_AWAY);
	KUNIT_EXPECT_EQ(test, vrtc_test_poweroff(t, true), 1);
	KUNIT_EXPECT_EQ(test, vrtc_test_poweroff(t, false), 0);
}

/* alarmtimer_suspend()'s own timer does not outlive the sleep it was armed for. */
static void vrtc_test_hibernate_alarmtimer(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_alarm(ALARM_AWAY);

	vrtc_test_set_alarm(t, at);
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	meson_vrtc_prepare(t->dev);
	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY / 10));
	meson_vrtc_suspend(t->dev);
	meson_vrtc_resume(t->dev);
	meson_vrtc_alarm_irq_enable(t->dev, 0);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, at);
	KUNIT_EXPECT_FALSE(test, t->vrtc.alarm_due);
	EXPECT_AWAY(test, vrtc_test_poweroff(t, true));
}

/* Hybrid: alarmtimer arms over an alarm that has passed, and the suspend still wakes in 1 s. */
static void vrtc_test_hybrid_due(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long passed = vrtc_test_alarm(-ALARM_AWAY);

	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	t->vrtc.alarm_time = passed;
	meson_vrtc_prepare(t->dev);
	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	KUNIT_EXPECT_TRUE(test, t->vrtc.alarm_due);
	meson_vrtc_suspend(t->dev);
	KUNIT_EXPECT_EQ(test, t->word, 1);
	meson_vrtc_resume(t->dev);
	KUNIT_EXPECT_EQ(test, t->word, 0);
	meson_vrtc_complete(t->dev);
	/* The suspend failed and falls through to the poweroff: the alarm is back. */
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, passed);
	KUNIT_EXPECT_FALSE(test, t->vrtc.alarm_due);
	KUNIT_EXPECT_EQ(test, vrtc_test_poweroff(t, true), 1);
}

/* A suspend that never reached this device: .prepare and .complete alone put it back. */
static void vrtc_test_hybrid_not_reached(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_alarm(ALARM_AWAY);

	vrtc_test_set_alarm(t, at);
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	meson_vrtc_prepare(t->dev);
	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY / 10));
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, at);
}

/* alarmtimer_resume()'s work late, after .complete: the passed alarm it drops is still due. */
static void vrtc_test_due_after_complete(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	t->vrtc.alarm_time = vrtc_test_alarm(-ALARM_AWAY);
	vrtc_test_snapshot(t);
	meson_vrtc_alarm_irq_enable(t->dev, 0);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, 0);
	KUNIT_EXPECT_EQ(test, vrtc_test_poweroff(t, true), 1);
}

/* The end, a failed image write and the restored kernel's return included. */
static void vrtc_test_post(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_alarm(ALARM_AWAY);

	/* One that passed is dropped, with the due flag. */
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	t->vrtc.alarm_time = vrtc_test_alarm(-ALARM_AWAY);
	t->vrtc.alarm_due = true;
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.alarm_due);
	KUNIT_EXPECT_FALSE(test, t->vrtc.hibernating);
	meson_vrtc_suspend(t->dev);
	KUNIT_EXPECT_EQ(test, t->word, 0);

	/* A coming one is kept, and the next resume is a plain one. */
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	vrtc_test_set_alarm(t, at);
	vrtc_test_snapshot(t);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, at);
	meson_vrtc_resume(t->dev);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, at);
}

/* Suspend's and restore's notifications are not a hibernate. */
static void vrtc_test_other_notifications(struct kunit *test)
{
	static const unsigned long actions[] = {
		PM_SUSPEND_PREPARE, PM_POST_SUSPEND, PM_RESTORE_PREPARE, PM_POST_RESTORE,
	};
	struct meson_vrtc_test *t = test->priv;
	unsigned long passed = vrtc_test_alarm(-ALARM_AWAY);
	int i;

	for (i = 0; i < ARRAY_SIZE(actions); i++) {
		t->vrtc.alarm_time = passed;
		vrtc_test_notify(t, actions[i]);
		KUNIT_EXPECT_FALSE(test, t->vrtc.hibernating);
		KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, passed);
	}
}

/*
 * An SC whose record is @step seconds behind the system clock, as a step
 * leaves it: not yet seen by the keeper, or seen and @pending.
 */
static void vrtc_test_stepped_by(struct meson_vrtc_test *t, time64_t step, bool pending)
{
	time64_t rec = vrtc_test_now() - step;

	vrtc_test_rec_write(t, rec);
	t->vrtc.first_done = true;
	t->vrtc.sent_offset = vrtc_test_wall_offset();
	if (pending)
		t->vrtc.send_pending = true;
	else
		t->vrtc.sent_offset = ktime_sub(t->vrtc.sent_offset,
						ms_to_ktime(step * MSEC_PER_SEC));
	meson_vrtc_keep_at(&t->vrtc, rec);
	t->vrtc.io_keep = (void __iomem *)t->rec;
}

static void vrtc_test_stepped(struct meson_vrtc_test *t, bool pending)
{
	vrtc_test_stepped_by(t, CLOCK_STEP, pending);
}

/* This RTC's time, as rtc_suspend() and rtc_resume() read it. */
static time64_t vrtc_test_read(struct meson_vrtc_test *t)
{
	struct rtc_time tm;

	meson_vrtc_read_time(t->dev, &tm);
	return rtc_tm_to_time64(&tm);
}

/* How far the record is behind the system clock. */
static time64_t vrtc_test_behind(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t rec = 0;

	KUNIT_EXPECT_TRUE(test, vrtc_test_keep_read(t, &rec));
	return vrtc_test_now() - rec;
}

#define EXPECT_SENT(test) do {						\
	time64_t __b = vrtc_test_behind(test);				\
	KUNIT_EXPECT_LE(test, __b, (time64_t)MESON_VRTC_SET_SLACK);	\
	KUNIT_EXPECT_GE(test, __b, (time64_t)-MESON_VRTC_SET_SLACK);	\
} while (0)

#define EXPECT_NOT_SENT(test)						\
	KUNIT_EXPECT_GE(test, vrtc_test_behind(test),			\
			(time64_t)CLOCK_STEP - MESON_VRTC_SET_SLACK)

/* .prepare sends a clock step the keeper has not seen yet. */
static void vrtc_test_prepare_unseen(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, false);
	KUNIT_EXPECT_EQ(test, meson_vrtc_prepare(t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_TRUE(test, t->vrtc.suspended);
	/* Sent: nothing is left to send again after the sleep. */
	KUNIT_EXPECT_EQ(test, t->vrtc.sent_offset, meson_vrtc_wall_offset());
}

/* And one the keeper has seen, whose send is queued. */
static void vrtc_test_prepare_pending(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	mod_delayed_work(system_percpu_wq, &t->vrtc.send_work, 100 * HZ);
	KUNIT_EXPECT_EQ(test, meson_vrtc_prepare(t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->vrtc.send_work));
}

/* With nothing to send it sends nothing, and suspends the keeper all the same. */
static void vrtc_test_prepare_nothing(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->vrtc.send_pending = false;
	meson_vrtc_prepare(t->dev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	KUNIT_EXPECT_TRUE(test, t->vrtc.suspended);
}

/* Before the first run the record is the better time: no send, whatever looks like a step. */
static void vrtc_test_prepare_before_first(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, false);
	t->vrtc.first_done = false;
	t->vrtc.send_pending = true;
	meson_vrtc_prepare(t->dev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NOT_SENT(test);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_TRUE(test, t->vrtc.suspended);
}

/* A send that fails there is pending for after the sleep, an unseen step's too. */
static void vrtc_test_prepare_fails(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, false);
	t->sc_ret = -ETIMEDOUT;
	/* It does not fail the suspend. */
	KUNIT_EXPECT_EQ(test, meson_vrtc_prepare(t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_NOT_SENT(test);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_TRUE(test, t->vrtc.suspended);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->vrtc.send_work));
}

/* send_work does nothing from .prepare on, and is not queued again either. */
static void vrtc_test_prepare_holds_send(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	meson_vrtc_prepare(t->dev);
	t->sc_ret = 0;
	t->sc_calls = 0;
	meson_vrtc_send_work(&t->vrtc.send_work.work);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NOT_SENT(test);
	scoped_guard(mutex, &t->vrtc.keep_lock)
		meson_vrtc_pend_send(&t->vrtc, 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->vrtc.send_work));
}

/* A suspend aborted before the vRTC's own callback: .complete undoes it. */
static void vrtc_test_prepare_aborted(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	meson_vrtc_prepare(t->dev);
	KUNIT_EXPECT_TRUE(test, t->vrtc.suspended);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_FALSE(test, t->vrtc.suspended);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	/* Queued, or at it: it fails and queues itself again until the case ends. */
	KUNIT_EXPECT_NE(test, work_busy(&t->vrtc.send_work.work), 0U);
}

/*
 * The step is in the record once. rtc_suspend() notes this RTC's time, then
 * the queued send comes due, then the vRTC suspends; rtc_resume() takes what
 * this RTC gained for the sleep, and adds it to the clock.
 */
static void vrtc_test_step_added_once(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t old;

	vrtc_test_stepped(t, true);
	meson_vrtc_prepare(t->dev);
	old = vrtc_test_read(t);
	meson_vrtc_send_work(&t->vrtc.send_work.work);
	meson_vrtc_suspend(t->dev);
	meson_vrtc_resume(t->dev);
	KUNIT_EXPECT_LE(test, vrtc_test_read(t) - old, (time64_t)MESON_VRTC_SET_SLACK);
}

/* The same where .prepare's send fails: the record does not move until .complete. */
static void vrtc_test_step_failed_once(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t old;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	meson_vrtc_prepare(t->dev);
	old = vrtc_test_read(t);
	t->sc_ret = 0;
	meson_vrtc_send_work(&t->vrtc.send_work.work);
	meson_vrtc_suspend(t->dev);
	meson_vrtc_resume(t->dev);
	KUNIT_EXPECT_LE(test, vrtc_test_read(t) - old, (time64_t)MESON_VRTC_SET_SLACK);
}

/*
 * An alarm 20 s after this RTC's time, as rtcwake -s sets it, with a clock step
 * the SC has not been sent: the sleep is 20 s, whichever way the step went.
 */
static void vrtc_test_alarm_over_step(struct kunit *test, time64_t step)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, step, true);
	vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	KUNIT_EXPECT_GE(test, t->word, 18U);
	KUNIT_EXPECT_LE(test, t->word, 22U);
}

static void vrtc_test_alarm_step_forward(struct kunit *test)
{
	vrtc_test_alarm_over_step(test, CLOCK_STEP);
}

static void vrtc_test_alarm_step_back(struct kunit *test)
{
	vrtc_test_alarm_over_step(test, -CLOCK_STEP);
}

/* @a and @b are the same second, give or take the driver's own slack. */
#define EXPECT_NEAR(test, a, b) do {					\
	time64_t __d = (a) - (b);					\
	KUNIT_EXPECT_LE(test, __d, (time64_t)MESON_VRTC_SET_SLACK);	\
	KUNIT_EXPECT_GE(test, __d, (time64_t)-MESON_VRTC_SET_SLACK);	\
} while (0)

#define EXPECT_20S(test, word) do {					\
	KUNIT_EXPECT_GE(test, word, 18U);				\
	KUNIT_EXPECT_LE(test, word, 22U);				\
} while (0)

/* A pending step: this RTC's clock is the system's, and reading it sends nothing. */
static void vrtc_test_read_pending(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	EXPECT_NOT_SENT(test);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
}

/* A step the keeper has not seen yet: the same, from the moment of the step. */
static void vrtc_test_read_unseen(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, false);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	EXPECT_NOT_SENT(test);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
}

/* Nothing unsent, or the first run not made: the record, whatever the clock says. */
static void vrtc_test_read_record(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->vrtc.send_pending = false;
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() - CLOCK_STEP);

	vrtc_test_stepped(t, true);
	t->vrtc.first_done = false;
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() - CLOCK_STEP);
}

/* A step made while the send is made is not in what was sent: it is unsent. */
static void vrtc_test_step_in_send(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_steps = true;
	meson_vrtc_send_work(&t->vrtc.send_work.work);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_TRUE(test, meson_vrtc_unsent(&t->vrtc));
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	/* And is sent next, which leaves nothing. */
	t->sc_steps = false;
	meson_vrtc_prepare(t->dev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 2);
	KUNIT_EXPECT_FALSE(test, meson_vrtc_unsent(&t->vrtc));
}

/* Shutdown sends an unsent step, seen or not, and counts to the alarm on it. */
static void vrtc_test_shutdown_sends(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	int i;

	for (i = 0; i < 2; i++) {
		t->vrtc.suspended = false;
		t->vrtc.send_pending = false;
		t->sc_calls = 0;
		vrtc_test_stepped(t, i == 0);
		vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
		meson_vrtc_shutdown(&t->pdev);
		KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
		EXPECT_SENT(test);
		EXPECT_20S(test, t->word);
	}
}

/*
 * A restart or kexec hands the firmware 0, so no firmware wakes the next boot at
 * this boot's alarm; it still sends the unsent step, as a poweroff does.
 */
static void vrtc_test_shutdown_restart(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	t->restarting = true;
	t->word = 0xdeadbeef;
	vrtc_test_stepped(t, true);
	vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
	KUNIT_EXPECT_EQ(test, t->word, 0U);
}

/* The control: the same shutdown as a poweroff hands the alarm's seconds. */
static void vrtc_test_shutdown_poweroff_control(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	t->restarting = false;
	vrtc_test_stepped(t, true);
	vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
	meson_vrtc_shutdown(&t->pdev);
	EXPECT_20S(test, t->word);
}

static void vrtc_test_run_alarm_work(struct meson_vrtc_test *t)
{
	meson_vrtc_alarm_work(&t->vrtc.alarm_work.work);
}

/* Awake, an alarm that has passed is told to the RTC core once, at once. */
static void vrtc_test_alarm_awake_passed(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_read(t) - 5;

	vrtc_test_set_alarm(t, at);
	KUNIT_EXPECT_EQ(test, t->alarm_delay, 0L);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 1);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_fired, at);
	/* Not again for the same alarm: the work stops queueing itself. */
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 1);
	KUNIT_EXPECT_EQ(test, t->alarm_delay, -1L);
}

/* Awake, an alarm still ahead waits for its time and is not told early. */
static void vrtc_test_alarm_awake_future(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	KUNIT_EXPECT_GT(test, t->alarm_delay, 0L);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 0);
	KUNIT_EXPECT_GT(test, t->alarm_delay, 0L);
}

/* A cancelled alarm cancels its work, and a work that runs anyway tells nothing. */
static void vrtc_test_alarm_awake_cancel(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	meson_vrtc_alarm_irq_enable(t->dev, 0);
	KUNIT_EXPECT_EQ(test, t->alarm_delay, -1L);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 0);
}

/* Suspended, the firmware has the alarm: the work tells the core nothing. */
static void vrtc_test_alarm_suspended_silent(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_read(t) - 5);
	t->vrtc.suspended = true;
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 0);
}

/* A new alarm, also passed, is told again. */
static void vrtc_test_alarm_new_alarm_refires(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_read(t) - 5);
	vrtc_test_run_alarm_work(t);
	vrtc_test_set_alarm(t, vrtc_test_read(t) - 3);
	KUNIT_EXPECT_EQ(test, t->alarm_delay, 0L);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 2);
}

/*
 * An alarm the sleep spent: .complete drops it, as before, and owes the core one
 * interrupt so that the core's timer for it is retired (no EBUSY, no stale head).
 */
static void vrtc_test_alarm_complete_owes(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_read(t) - 5);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	meson_vrtc_resume(t->dev);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, 0UL);
	KUNIT_EXPECT_TRUE(test, t->vrtc.alarm_irq_owed);
	KUNIT_EXPECT_EQ(test, t->alarm_delay, 0L);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.alarm_irq_owed);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 1);
}

/* An alarm still ahead after an early wake is kept, and its work waits for it. */
static void vrtc_test_alarm_complete_future(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_alarm(ALARM_AWAY);

	vrtc_test_set_alarm(t, at);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	meson_vrtc_resume(t->dev);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, at);
	KUNIT_EXPECT_FALSE(test, t->vrtc.alarm_irq_owed);
	KUNIT_EXPECT_GT(test, t->alarm_delay, 0L);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 0);
}

/* A hibernate's .complete restores the alarm and owes nothing. */
static void vrtc_test_alarm_hibernate_owes_nothing(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	vrtc_test_snapshot(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.alarm_irq_owed);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 0);
}

/*
 * The same alarm set again after its interrupt (the clock stepped back before the
 * core looked at its timers) is told again, or the core's timer would stay.
 */
static void vrtc_test_alarm_same_again_refires(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_read(t) - 5;

	vrtc_test_set_alarm(t, at);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 1);
	vrtc_test_set_alarm(t, at);
	KUNIT_EXPECT_EQ(test, t->alarm_delay, 0L);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 2);
}

/*
 * An alarm passed when a hibernate begins is dropped there, and the core owed an
 * interrupt for it: not inside the cycle, but once it is over.
 */
static void vrtc_test_alarm_hibernate_passed_owed_after(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_alarm(t, vrtc_test_read(t) - 5);
	t->alarm_delay = -2;	/* not queued since */
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, 0UL);
	KUNIT_EXPECT_TRUE(test, t->vrtc.alarm_irq_owed);
	KUNIT_EXPECT_EQ(test, t->alarm_delay, -2L);
	vrtc_test_snapshot(t);
	/* the work, had it run inside the cycle, tells nothing */
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 0);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	KUNIT_EXPECT_EQ(test, t->alarm_delay, 0L);
	vrtc_test_run_alarm_work(t);
	KUNIT_EXPECT_EQ(test, t->alarm_irqs, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.alarm_irq_owed);
}

/* No update interrupt: hwclock must busy-wait, not block on a UIE never raised. */
static void vrtc_test_no_uie(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	struct rtc_device *rtc = devm_rtc_allocate_device(t->dev);

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, rtc);
	/* the control: the core gives every new RTC the feature */
	KUNIT_EXPECT_TRUE(test, test_bit(RTC_FEATURE_UPDATE_INTERRUPT, rtc->features));
	meson_vrtc_rtc_setup(rtc);
	KUNIT_EXPECT_FALSE(test, test_bit(RTC_FEATURE_UPDATE_INTERRUPT, rtc->features));
	KUNIT_EXPECT_PTR_EQ(test, rtc->ops, &meson_vrtc_ops);
}

/* No unbind through sysfs: it would release the record mapping under live readers. */
static void vrtc_test_no_unbind(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, meson_vrtc_driver.driver.suppress_bind_attrs);
}

/* Where that send fails the seconds are right all the same, for a step each way. */
static void vrtc_test_shutdown_fails(struct kunit *test)
{
	static const struct {
		int step;
		bool pending;
	} c[] = {
		{ CLOCK_STEP, true }, { -CLOCK_STEP, true },
		{ CLOCK_STEP, false }, { -CLOCK_STEP, false },
	};
	struct meson_vrtc_test *t = test->priv;
	int i;

	t->sc_ret = -ETIMEDOUT;
	for (i = 0; i < ARRAY_SIZE(c); i++) {
		t->vrtc.suspended = false;
		t->vrtc.send_pending = false;
		t->sc_calls = 0;
		vrtc_test_stepped_by(t, c[i].step, c[i].pending);
		vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
		meson_vrtc_shutdown(&t->pdev);
		KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
		KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
		EXPECT_NEAR(test, vrtc_test_behind(test), (time64_t)c[i].step);
		EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
		EXPECT_20S(test, t->word);
	}
}

/*
 * A step whose .prepare send fails, with the record not moving or, where the
 * send timed out and landed late, @moved before the vRTC's suspend. One clock
 * for the alarm set then, its seconds, the sleep and after.
 */
static void vrtc_test_sleep(struct kunit *test, int step, bool moved)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t before, rec = 0;

	vrtc_test_stepped_by(t, step, true);
	t->sc_ret = -ETIMEDOUT;
	meson_vrtc_prepare(t->dev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	if (moved)
		vrtc_test_rec_write(t, vrtc_test_now());
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
	/* As rtc_suspend() notes it. */
	before = vrtc_test_read(t);
	meson_vrtc_suspend(t->dev);
	EXPECT_20S(test, t->word);
	EXPECT_NEAR(test, vrtc_test_read(t), before);
	/* The SC counts a sleep the system clock does not have. */
	KUNIT_EXPECT_TRUE(test, vrtc_test_keep_read(t, &rec));
	vrtc_test_rec_write(t, rec + 100);
	EXPECT_NEAR(test, vrtc_test_read(t), before + 100);
	meson_vrtc_resume(t->dev);
	/* As rtc_resume() reads it. */
	EXPECT_NEAR(test, vrtc_test_read(t), before + 100);
	meson_vrtc_complete(t->dev);
	/* Still unsent: the system clock, to which nothing here added the sleep. */
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	KUNIT_EXPECT_FALSE(test, t->vrtc.sleeping);
}

static void vrtc_test_sleep_forward(struct kunit *test)
{
	vrtc_test_sleep(test, CLOCK_STEP, false);
}

static void vrtc_test_sleep_back(struct kunit *test)
{
	vrtc_test_sleep(test, -CLOCK_STEP, false);
}

static void vrtc_test_sleep_forward_moved(struct kunit *test)
{
	vrtc_test_sleep(test, CLOCK_STEP, true);
}

static void vrtc_test_sleep_back_moved(struct kunit *test)
{
	vrtc_test_sleep(test, -CLOCK_STEP, true);
}

/*
 * A hibernate restore. The image is what .prepare and .freeze left, the boot
 * kernel is a nosave word of 0, and the sleep is the record moved by hand: the
 * clock stays as it is, as rtc_resume() is not run.
 */
static void vrtc_test_put_record(struct meson_vrtc_test *t, time64_t behind)
{
	vrtc_test_rec_write(t, vrtc_test_now() - behind);
}

static void vrtc_test_freeze(struct meson_vrtc_test *t)
{
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_freeze(t->dev);
}

/* A hibernate up to its poweroff: the image was written with the devices awake. */
static void vrtc_test_frozen_and_thawed(struct meson_vrtc_test *t)
{
	vrtc_test_freeze(t);
	meson_vrtc_thaw(t->dev);
	meson_vrtc_complete(t->dev);
	flush_delayed_work(&t->vrtc.keep_work);
}

static void vrtc_test_restore(struct meson_vrtc_test *t)
{
	meson_vrtc_nosave_cookie = 0;
	meson_vrtc_restore(t->dev);
}

static void vrtc_test_complete(struct meson_vrtc_test *t)
{
	meson_vrtc_complete(t->dev);
	flush_delayed_work(&t->vrtc.keep_work);
}

/* Runs a send, unless the queued one has come due and made it. */
static void vrtc_test_run_send(struct meson_vrtc_test *t)
{
	meson_vrtc_send_work(&t->vrtc.send_work.work);
}

/* Until _answers the queued send, which can come due at any moment, stays pending. */
static void vrtc_test_sc_stalls(struct meson_vrtc_test *t)
{
	scoped_guard(mutex, &t->vrtc.keep_lock)
		t->sc_ret = -ETIMEDOUT;
}

static void vrtc_test_sc_answers(struct meson_vrtc_test *t)
{
	scoped_guard(mutex, &t->vrtc.keep_lock) {
		t->sc_ret = 0;
		t->sc_calls = 0;
	}
}

static bool vrtc_test_send_queued(struct meson_vrtc_test *t)
{
	return delayed_work_pending(&t->vrtc.send_work);
}

/* PM_HIBERNATION_PREPARE to PM_POST_HIBERNATION, and what tells a restore apart. */
static void vrtc_test_cookie(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	KUNIT_EXPECT_NE(test, meson_vrtc_image_cookie, 0ULL);
	KUNIT_EXPECT_EQ(test, meson_vrtc_image_cookie, meson_vrtc_nosave_cookie);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_freeze(t->dev);
	KUNIT_EXPECT_EQ(test, meson_vrtc_image_cookie, meson_vrtc_nosave_cookie);
	meson_vrtc_thaw(t->dev);
	KUNIT_EXPECT_NE(test, meson_vrtc_image_cookie, 0ULL);
	KUNIT_EXPECT_EQ(test, meson_vrtc_nosave_cookie, 0ULL);
	meson_vrtc_complete(t->dev);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	KUNIT_EXPECT_EQ(test, meson_vrtc_image_cookie, 0ULL);
	KUNIT_EXPECT_EQ(test, meson_vrtc_nosave_cookie, 0ULL);
}

/* A restore asks the SC, sets the clock to itself, and a record that agrees is left. */
static void vrtc_test_restore_within(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	t->vrtc.pre_set = true;
	vrtc_test_freeze(t);
	vrtc_test_restore(t);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.suspended);
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	KUNIT_EXPECT_FALSE(test, t->vrtc.pre_set);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now());
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 1);
}

/* A record ahead of the restored clock carries it forward. */
static void vrtc_test_restore_ahead(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, -CLOCK_STEP);
	vrtc_test_restore(t);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + CLOCK_STEP);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
}

/* A record behind it gets the clock, once the first run has looked. */
static void vrtc_test_restore_behind(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, CLOCK_STEP);
	vrtc_test_restore(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	vrtc_test_sc_stalls(t);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
}

/* An invalid record gets nothing until the clock is set after .complete. */
static void vrtc_test_restore_invalid(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	t->vrtc.pre_set = true;
	vrtc_test_freeze(t);
	memset(t->rec, 0, sizeof(t->rec));
	vrtc_test_restore(t);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	vrtc_test_complete(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	/* What rtc-efi sets in it is what this RTC reads. */
	vrtc_test_put_record(t, CLOCK_STEP);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() - CLOCK_STEP);
	memset(t->rec, 0, sizeof(t->rec));
	/* A set. */
	vrtc_test_sc_stalls(t);
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
}

/* .complete takes base_offset: what moved the clock before it was no set of a user's. */
static void vrtc_test_restore_base(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	memset(t->rec, 0, sizeof(t->rec));
	vrtc_test_restore(t);
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->vrtc.base_offset, vrtc_test_wall_offset());
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
}

/* A set by the boot kernel: the record is read afresh, and the clock follows it. */
static void vrtc_test_restore_boot_set(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	/* The boot kernel's send, with nothing of it in the image. */
	vrtc_test_put_record(t, -2 * CLOCK_STEP);
	vrtc_test_restore(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.keep_valid);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + 2 * CLOCK_STEP);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 2 * CLOCK_STEP);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
}

/* A send the image had pending is dropped: that clock lacks the off time. */
static void vrtc_test_restore_drops_pending(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_freeze(t);
	t->sc_ret = 0;
	t->sc_calls = 0;
	vrtc_test_put_record(t, 0);
	vrtc_test_restore(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	vrtc_test_complete(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	KUNIT_EXPECT_FALSE(test, vrtc_test_send_queued(t));
}

/* A step that could not be sent: one clock over the restore, then the first run sends it. */
static void vrtc_test_restore_unsent(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t note;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_notify(t, PM_HIBERNATION_PREPARE);
	meson_vrtc_prepare(t->dev);
	note = vrtc_test_read(t);
	meson_vrtc_freeze(t->dev);
	t->sc_ret = 0;
	t->sc_calls = 0;
	/* 100 s off. */
	vrtc_test_put_record(t, CLOCK_STEP - 100);
	vrtc_test_restore(t);
	EXPECT_NEAR(test, vrtc_test_read(t), note + 100);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	vrtc_test_sc_stalls(t);
	vrtc_test_complete(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
}

/* No image: what .thaw does, and no more, though it is .restore. */
static void vrtc_test_restore_aborted(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	u64 image;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_set_alarm(t, vrtc_test_alarm(ALARM_AWAY));
	vrtc_test_freeze(t);
	image = meson_vrtc_image_cookie;
	meson_vrtc_restore(t->dev);
	KUNIT_EXPECT_EQ(test, t->word, 0U);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 0);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_TRUE(test, t->vrtc.keep_valid);
	KUNIT_EXPECT_EQ(test, meson_vrtc_image_cookie, image);
	KUNIT_EXPECT_EQ(test, meson_vrtc_nosave_cookie, 0ULL);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_AWAY(test, vrtc_test_poweroff(t, true));
}

/* And its step, which could not be sent, is held until PM_POST_HIBERNATION. */
static void vrtc_test_restore_aborted_hold(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_freeze(t);
	t->sc_ret = 0;
	t->sc_calls = 0;
	meson_vrtc_restore(t->dev);
	vrtc_test_complete(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NOT_SENT(test);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
}

/* The SC does not answer: no record, the system clock, nothing sent or stored. */
static void vrtc_test_refresh_fails(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	struct rtc_time tm;
	u32 rec[ARRAY_SIZE(t->rec)];

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, CLOCK_STEP);
	memcpy(rec, t->rec, sizeof(rec));
	t->refresh_ret = -ETIMEDOUT;
	vrtc_test_restore(t);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 1);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	/* Not while suspended. */
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 1);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 2);
	/* Again, after the backoff and not before it. */
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->vrtc.keep_work));
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 2);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	rtc_time64_to_tm(vrtc_test_now(), &tm);
	KUNIT_EXPECT_EQ(test, meson_vrtc_set_time(t->dev, &tm), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	KUNIT_EXPECT_MEMEQ(test, rec, t->rec, sizeof(rec));
	/* Not after shutdown. */
	meson_vrtc_shutdown(&t->pdev);
	t->refresh_ret = 0;
	msleep(1100);
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 2);
	KUNIT_EXPECT_MEMEQ(test, rec, t->rec, sizeof(rec));
}

/* The retry from .complete that succeeds runs the first run. */
static void vrtc_test_refresh_retried(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, -CLOCK_STEP);
	t->refresh_ret = -ETIMEDOUT;
	vrtc_test_restore(t);
	t->refresh_ret = 0;
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 2);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + CLOCK_STEP);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	/* Once. */
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 2);
}

/* The image had no SC's answer: the watch is still armed, and nothing is retried. */
static void vrtc_test_refresh_no_answer(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	t->vrtc.keep_map = NULL;
	t->refresh_ret = -ENODEV;
	vrtc_test_freeze(t);
	vrtc_test_restore(t);
	vrtc_test_complete(t);
	KUNIT_EXPECT_LE(test, t->refresh_calls, 1);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->vrtc.keep_work));
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
}

/*
 * After the restore the SC keeps no record (-ENODEV, lc-vrtc's refusal) or refuses
 * the protocol (-EOPNOTSUPP): no record, and not asked again.
 */
static void vrtc_test_refresh_refused_by(struct kunit *test, int refusal)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, CLOCK_STEP);
	t->refresh_ret = refusal;
	vrtc_test_restore(t);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.refresh_pending);
	KUNIT_EXPECT_NULL(test, meson_vrtc_keep_io(&t->vrtc));
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	msleep(1100);
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 1);
}

static void vrtc_test_refresh_keeps_none(struct kunit *test)
{
	vrtc_test_refresh_refused_by(test, -ENODEV);
}

static void vrtc_test_refresh_unsupported(struct kunit *test)
{
	vrtc_test_refresh_refused_by(test, -EOPNOTSUPP);
}

/* A retry that finds the refusal stops there: the backoff does not go on. */
static void vrtc_test_refresh_retry_refused(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, CLOCK_STEP);
	t->refresh_ret = -ETIMEDOUT;
	vrtc_test_restore(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.refresh_pending);
	t->refresh_ret = -ENODEV;
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 2);
	KUNIT_EXPECT_FALSE(test, t->vrtc.refresh_pending);
	msleep(1100);
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 2);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
}

/* The hold: from a hibernate's .freeze nothing is sent, at the thaw's .complete first. */
static void vrtc_test_hold_thaw(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_freeze(t);
	t->sc_ret = 0;
	t->sc_calls = 0;
	meson_vrtc_thaw(t->dev);
	vrtc_test_complete(t);
	KUNIT_EXPECT_FALSE(test, vrtc_test_send_queued(t));
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NOT_SENT(test);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	/* The clock it is read on is the system's all the while. */
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
}

/* Nor at the poweroff, whose seconds are right all the same. */
static void vrtc_test_hold_shutdown(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
	vrtc_test_frozen_and_thawed(t);
	t->sc_ret = 0;
	t->sc_calls = 0;
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NOT_SENT(test);
	EXPECT_20S(test, t->word);
}

/* A hibernate that fails, or is woken, sends it at its end. */
static void vrtc_test_hold_post(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_frozen_and_thawed(t);
	t->sc_ret = 0;
	t->sc_calls = 0;
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	vrtc_test_sc_stalls(t);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	KUNIT_EXPECT_NE(test, work_busy(&t->vrtc.send_work.work), 0U);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
}

/* So does a step made while it is held. */
static void vrtc_test_hold_step(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_frozen_and_thawed(t);
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_FALSE(test, vrtc_test_send_queued(t));
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
}

/* The hybrid suspend: its .prepare does not send, and step 21's one clock holds over it. */
static void vrtc_test_hold_hybrid(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t before, rec = 0;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_frozen_and_thawed(t);
	t->sc_ret = 0;
	t->sc_calls = 0;
	meson_vrtc_prepare(t->dev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
	before = vrtc_test_read(t);
	EXPECT_NEAR(test, before, vrtc_test_now());
	meson_vrtc_suspend(t->dev);
	EXPECT_20S(test, t->word);
	EXPECT_NEAR(test, vrtc_test_read(t), before);
	KUNIT_EXPECT_TRUE(test, vrtc_test_keep_read(t, &rec));
	vrtc_test_rec_write(t, rec + 100);
	EXPECT_NEAR(test, vrtc_test_read(t), before + 100);
	meson_vrtc_resume(t->dev);
	vrtc_test_complete(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
}

/* A real restore ends the hold: its first run's send goes before PM_POST_HIBERNATION. */
static void vrtc_test_hold_restore(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, CLOCK_STEP);
	vrtc_test_restore(t);
	vrtc_test_sc_stalls(t);
	vrtc_test_complete(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_NE(test, work_busy(&t->vrtc.send_work.work), 0U);
}

/* The boot kernel's freeze, before a restore, holds nothing. */
static void vrtc_test_hold_not_boot(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, true);
	t->sc_ret = -ETIMEDOUT;
	meson_vrtc_prepare(t->dev);
	meson_vrtc_freeze(t->dev);
	t->sc_ret = 0;
	t->sc_calls = 0;
	meson_vrtc_thaw(t->dev);
	vrtc_test_complete(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_SENT(test);
}

/*
 * A chip as rtc0: a stub RTC, registered under whatever number is free, that
 * rtc0_open() finds. It refuses its time while it is registered, in case that
 * number is 0 and HCTOSYS runs on it.
 */
static void vrtc_test_add_rtc0(struct kunit *test, struct device *parent)
{
	struct meson_vrtc_test *t = test->priv;
	struct rtc_device *rtc;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, parent);
	t->chip_ret = -EINVAL;
	rtc = devm_rtc_allocate_device(parent);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, rtc);
	rtc->ops = &vrtc_test_chip_ops;
	KUNIT_ASSERT_EQ(test, devm_rtc_register_device(rtc), 0);
	t->chip = rtc;
	t->chip_ret = 0;
	t->chip_reads = 0;
}

/* The chip @chip seconds ahead of the clock, and HCTOSYS's result @hctosys. */
static void vrtc_test_chip(struct kunit *test, time64_t chip, int hctosys)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_add_rtc0(test, kunit_device_register(test, "vrtc-test-chip"));
	t->chip_ahead = chip;
	t->hctosys = hctosys;
}

/* CLOCK_STEP behind the clock, or the epoch: a chip's time before that is none. */
static time64_t vrtc_test_chip_behind(void)
{
	return -min_t(time64_t, CLOCK_STEP, vrtc_test_now());
}

/* An SC whose record is @ahead of the clock, before the first run. */
static void vrtc_test_boot(struct meson_vrtc_test *t, time64_t ahead)
{
	vrtc_test_put_record(t, -ahead);
	meson_vrtc_keep_at(&t->vrtc, vrtc_test_now() + ahead);
	t->vrtc.base_offset = vrtc_test_wall_offset();
	t->vrtc.io_keep = (void __iomem *)t->rec;
}

/* The keeper runs, with no send going out until _answers. */
static void vrtc_test_run_keep(struct meson_vrtc_test *t)
{
	vrtc_test_sc_stalls(t);
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
}

/* The same, with the wait for the chip over. */
static void vrtc_test_run_waited(struct meson_vrtc_test *t)
{
	t->vrtc.chip_at = jiffies;
	vrtc_test_run_keep(t);
}

/* A pending send goes out, once, and the record is then @ahead of the clock. */
static void vrtc_test_sends(struct kunit *test, time64_t ahead)
{
	struct meson_vrtc_test *t = test->priv;

	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_NEAR(test, -vrtc_test_behind(test), ahead);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
}

static void vrtc_test_sends_nothing(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
}

/* HCTOSYS has not run: the chip's reading is sent, and a record ahead carries nothing. */
static void vrtc_test_chip_not_run(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 2 * CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	/* Not a clock set that is unsent: this RTC's time is the record. */
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + 2 * CLOCK_STEP);
	vrtc_test_sends(test, CLOCK_STEP);
}

/* The same where the record is invalid. */
static void vrtc_test_chip_invalid(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 0);
	t->vrtc.keep_valid = false;
	memset(t->rec, 0, sizeof(t->rec));
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, CLOCK_STEP);
}

/* HCTOSYS ran: the system clock is the chip's time, or a later set, and is sent. */
static void vrtc_test_chip_hctosys(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, vrtc_test_chip_behind(), 0);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, 0);
}

/* A record that agrees is left, whichever of the two it would get. */
static void vrtc_test_chip_agrees(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends_nothing(test);
}

static void vrtc_test_chip_hctosys_agrees(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, 0);
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends_nothing(test);
}

/* HCTOSYS failed and the keeper's read does not: the chip sets the clock, and is sent. */
static void vrtc_test_chip_failed(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -EIO);
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
}

/* But not over a set made since, to a time ahead of the chip's. */
static void vrtc_test_chip_failed_set(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, vrtc_test_chip_behind(), -EIO);
	vrtc_test_boot(t, CLOCK_STEP);
	t->chip_ret = -EIO;
	vrtc_test_run_keep(t);
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	t->chip_ret = 0;
	vrtc_test_run_waited(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, 0);
}

/* A set behind the chip's time loses to it: a floor, which only moves a failed clock. */
static void vrtc_test_chip_failed_floor(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -EIO);
	vrtc_test_boot(t, 0);
	t->chip_ret = -EIO;
	vrtc_test_run_keep(t);
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	t->chip_ret = 0;
	vrtc_test_run_waited(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
}

/* The result is latched at the suspend: a later rtc_resume() overwrites it. */
static void vrtc_test_chip_latch(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, 0);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	t->hctosys = -ENODEV;
	meson_vrtc_resume(t->dev);
	vrtc_test_complete(t);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, 0);
}

/* A chip that refuses its time: the record is the best there is. */
static void vrtc_test_chip_refuses(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, 0, -EINVAL);
	vrtc_test_boot(t, CLOCK_STEP);
	t->chip_ret = -EINVAL;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	vrtc_test_sends_nothing(test);
}

/* A read that fails otherwise is waited for, and a send is left pending until then. */
static void vrtc_test_chip_transient(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, 0, 0);
	vrtc_test_boot(t, CLOCK_STEP);
	t->chip_ret = -EIO;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->vrtc.keep_work));
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	/* Not before its time, though a clock set wakes the keeper. */
	meson_vrtc_keep_work(&t->vrtc.keep_work.work);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	scoped_guard(mutex, &t->vrtc.keep_lock)
		meson_vrtc_pend_send(&t->vrtc, 0);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	t->chip_ret = 0;
	vrtc_test_run_waited(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 2);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	/* What was left is queued again. */
	KUNIT_EXPECT_NE(test, work_busy(&t->vrtc.send_work.work), 0U);
	vrtc_test_sends(test, 0);
}

/* After waits of 1 to 64 s it is taken as refusing. */
static void vrtc_test_chip_gives_up(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long wait = HZ;
	int i;

	vrtc_test_chip(test, 0, 0);
	vrtc_test_boot(t, CLOCK_STEP);
	t->chip_ret = -EIO;
	for (i = 1; i <= 7; i++, wait *= 2) {
		vrtc_test_run_waited(t);
		KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
		KUNIT_EXPECT_EQ(test, t->chip_reads, i);
		KUNIT_EXPECT_EQ(test, t->vrtc.chip_wait, wait);
	}
	vrtc_test_run_waited(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 8);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
}

/*
 * A chip that registers after the first run (a module): the first run saw no
 * rtc0 at all and watches; the chip's HCTOSYS then steps the clock.
 */
static void vrtc_test_late_chip_setup(struct kunit *test, time64_t chip, int hctosys)
{
	struct meson_vrtc_test *t = test->priv;

	/* An SC with bit 2: elsewhere every send is SET_TIME and nothing is told apart. */
	t->vrtc.sc_sync = true;
	vrtc_test_chip(test, chip, -ENODEV);
	t->open_from = 1000;		/* not yet registered */
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_ASSERT_TRUE(test, t->vrtc.first_done);
	KUNIT_ASSERT_TRUE(test, t->vrtc.chip_watch);
	/* It registers, its HCTOSYS runs and steps the clock. */
	t->open_from = 0;
	t->hctosys = hctosys;
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	vrtc_test_run_keep(t);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
}

/* Its step is its own time, which it says is not lost: an RTC write, SET_TIME. */
static void vrtc_test_late_chip_writes(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_late_chip_setup(test, 0, 0);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	KUNIT_EXPECT_FALSE(test, t->vrtc.chip_watch);
}

/* A clock away from the chip is a user's set made meanwhile: a step, MOVE_TIME. */
static void vrtc_test_late_chip_user_set_moves(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_late_chip_setup(test, 2 * CLOCK_STEP, 0);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->sc_last_write);
	KUNIT_EXPECT_FALSE(test, t->vrtc.chip_watch);
}

/* A chip that reads but whose HCTOSYS failed set no clock: the step is MOVE_TIME. */
static void vrtc_test_late_chip_hctosys_failed_moves(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_late_chip_setup(test, 0, -EINVAL);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->sc_last_write);
	KUNIT_EXPECT_FALSE(test, t->vrtc.chip_watch);
}

/* A late rtc0 that reads this record (rtc-efi) is no chip: MOVE_TIME, the watch ends. */
static void vrtc_test_late_efi_moves(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	struct device_driver *drv = kunit_driver_create(test, "rtc-efi");
	struct device *dev = kunit_device_register(test, "vrtc-test-late-efi");

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, drv);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t->vrtc.sc_sync = true;
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_ASSERT_TRUE(test, t->vrtc.first_done);
	KUNIT_ASSERT_TRUE(test, t->vrtc.chip_watch);
	/* KUnit's bus matches any driver: that one, not the first there. */
	device_release_driver(dev);
	KUNIT_ASSERT_EQ(test, device_driver_attach(drv, dev), 0);
	vrtc_test_add_rtc0(test, dev);
	t->hctosys = 0;
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	vrtc_test_run_keep(t);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 0);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->sc_last_write);
	KUNIT_EXPECT_FALSE(test, t->vrtc.chip_watch);
}

/* No chip ever: a step stays a step, and the watch goes on. */
static void vrtc_test_late_chip_none_moves(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	t->vrtc.sc_sync = true;
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_ASSERT_TRUE(test, t->vrtc.chip_watch);
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	vrtc_test_run_keep(t);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->sc_last_write);
	KUNIT_EXPECT_TRUE(test, t->vrtc.chip_watch);
}

/* It registers before the check under the lock: the run begins again with the chip. */
static void vrtc_test_chip_before_check(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, 0, 0);
	vrtc_test_boot(t, CLOCK_STEP);
	t->open_from = 1;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, 0);
}

/* After it: the record was carried forward, and the chip's time replaces that. */
static void vrtc_test_chip_after_check(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, 2 * CLOCK_STEP, 0);
	vrtc_test_boot(t, CLOCK_STEP);
	t->open_from = 2;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 2 * CLOCK_STEP);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
}

/* It is behind a record that is wrong, and nothing has been set since: the chip's. */
static void vrtc_test_chip_after_check_behind(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t behind = vrtc_test_chip_behind();

	vrtc_test_chip(test, behind, 0);
	vrtc_test_boot(t, CLOCK_STEP);
	t->open_from = 2;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + behind);
}

/* rtc-efi reads this record: the rule of the record is unchanged. */
static void vrtc_test_chip_efi(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	struct device_driver *drv = kunit_driver_create(test, "rtc-efi");
	struct device *dev = kunit_device_register(test, "vrtc-test-efi");

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, drv);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	/* KUnit's bus matches any driver: that one, not the first there. */
	device_release_driver(dev);
	KUNIT_ASSERT_EQ(test, device_driver_attach(drv, dev), 0);
	KUNIT_ASSERT_STREQ(test, dev->driver->name, "rtc-efi");
	vrtc_test_add_rtc0(test, dev);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 0);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	vrtc_test_sends_nothing(test);
}

/* So it is where the vRTC is rtc0 itself. */
static void vrtc_test_chip_self(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_add_rtc0(test, t->dev);
	vrtc_test_boot(t, -CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 0);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, 0);
}

/* Not while suspended, and not where the suspend comes while the chip is read. */
static void vrtc_test_chip_suspended(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, 0, 0);
	vrtc_test_boot(t, CLOCK_STEP);
	t->vrtc.suspended = true;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	t->vrtc.suspended = false;
	t->chip_suspends = true;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	t->chip_suspends = false;
	vrtc_test_complete(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 2);
	vrtc_test_sends(test, 0);
}

/* A send of the chip's reading that fails is made again with the chip read again. */
static void vrtc_test_chip_send_fails(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_GE(test, t->sc_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	t->chip_ahead = 2 * CLOCK_STEP;
	vrtc_test_sends(test, 2 * CLOCK_STEP);
}

/* A clock step seen meanwhile makes it a send of the system clock, seen or not. */
static void vrtc_test_chip_send_step(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	int i;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	for (i = 0; i < 2; i++) {
		t->vrtc.first_done = false;
		vrtc_test_boot(t, -CLOCK_STEP);
		/* The send is not queued: it would read the chip at the next second. */
		t->vrtc.hold = true;
		vrtc_test_run_keep(t);
		KUNIT_EXPECT_EQ(test, t->chip_reads, i + 1);
		t->wall_step = ktime_add_ms(t->wall_step, CLOCK_STEP * MSEC_PER_SEC);
		if (i)
			meson_vrtc_keep_work(&t->vrtc.keep_work.work);
		t->vrtc.hold = false;
		t->chip_reads = i + 1;
		vrtc_test_sends(test, 0);
		t->chip_reads = i + 1;
	}
}

/* A chip that refuses by the time of the send leaves the record's rule. */
static void vrtc_test_chip_send_refused(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, 2 * CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	t->chip_ret = -EINVAL;
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
}

/* A set of this RTC is the record: the chip's reading is not sent over it. */
static void vrtc_test_chip_set_time(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	struct rtc_time tm;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	rtc_time64_to_tm(vrtc_test_now() + 2 * CLOCK_STEP, &tm);
	KUNIT_EXPECT_EQ(test, meson_vrtc_set_time(t->dev, &tm), 0);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	EXPECT_NEAR(test, -vrtc_test_behind(test), (time64_t)2 * CLOCK_STEP);
}

/* Shutdown does not send a chip's reading, nor the clock in its place. */
static void vrtc_test_chip_shutdown(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 2 * CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NEAR(test, -vrtc_test_behind(test), (time64_t)2 * CLOCK_STEP);
}

/* Nor a send that was pending before the first run. */
static void vrtc_test_shutdown_before_first(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, false);
	t->vrtc.first_done = false;
	t->vrtc.send_pending = true;
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NOT_SENT(test);
}

/* A restored image whose first run had decided, with the chip @diff ahead then. */
static void vrtc_test_chip_restore(struct kunit *test, time64_t diff, time64_t chip)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, chip, 0);
	vrtc_test_stepped_by(t, 0, false);
	t->diff_read = true;
	t->diff = diff;
	vrtc_test_freeze(t);
	vrtc_test_sc_stalls(t);
	vrtc_test_restore(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 0);
}

/* An offset that date -s gave the clock is no missed off time, and is read once. */
static void vrtc_test_restore_chip_offset(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip_restore(test, CLOCK_STEP, CLOCK_STEP);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_EQ(test, t->diff_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	/* Its set to itself only. */
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	vrtc_test_sends_nothing(test);
}

/* Nor is one to a clock ahead of its chip, whose record is lost: the clock is sent. */
static void vrtc_test_restore_chip_invalid(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t behind = vrtc_test_chip_behind();

	vrtc_test_chip_restore(test, behind, behind);
	memset(t->rec, 0, sizeof(t->rec));
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	vrtc_test_sends(test, 0);
}

/* rtc_resume() missed the off time: the chip less that offset sets the clock. */
static void vrtc_test_restore_chip_missed(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip_restore(test, 2 * CLOCK_STEP, 3 * CLOCK_STEP);
	memset(t->rec, 0, sizeof(t->rec));
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
}

/* A record ahead does not carry the clock forward where the chip says it is right. */
static void vrtc_test_restore_chip_ahead(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip_restore(test, 0, 0);
	vrtc_test_put_record(t, -CLOCK_STEP);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	vrtc_test_sends(test, 0);
}

/* The freeze's read of the chip failed: no offset is known. */
static void vrtc_test_restore_chip_unread(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, 0);
	vrtc_test_stepped_by(t, 0, false);
	t->diff = CLOCK_STEP;
	vrtc_test_freeze(t);
	vrtc_test_sc_stalls(t);
	vrtc_test_restore(t);
	memset(t->rec, 0, sizeof(t->rec));
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->diff_calls, 1);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
}

/* The chip's read fails after the restore: nothing is decided until it answers. */
static void vrtc_test_restore_chip_fails(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip_restore(test, CLOCK_STEP, CLOCK_STEP);
	t->chip_ret = -EIO;
	vrtc_test_put_record(t, -CLOCK_STEP);
	vrtc_test_complete(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	t->chip_ret = 0;
	vrtc_test_run_waited(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->diff_calls, 1);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	vrtc_test_sends(test, 0);
}

/* A refusal leaves the rule of the record. */
static void vrtc_test_restore_chip_refuses(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip_restore(test, 0, 0);
	t->chip_ret = -EINVAL;
	vrtc_test_put_record(t, -CLOCK_STEP);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	vrtc_test_sends_nothing(test);
}

/* An image frozen before its first run decided: its clock is not trusted. */
static void vrtc_test_restore_chip_undecided(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 0);
	t->diff_read = true;
	t->diff = CLOCK_STEP;
	vrtc_test_freeze(t);
	vrtc_test_sc_stalls(t);
	vrtc_test_restore(t);
	memset(t->rec, 0, sizeof(t->rec));
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
}

/* But it is where HCTOSYS had succeeded; what rtc_resume() left is not looked at. */
static void vrtc_test_restore_chip_latched(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, 0);
	vrtc_test_boot(t, 0);
	t->diff_read = true;
	t->diff = CLOCK_STEP;
	vrtc_test_freeze(t);
	vrtc_test_sc_stalls(t);
	vrtc_test_restore(t);
	t->hctosys = -ENODEV;
	memset(t->rec, 0, sizeof(t->rec));
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	KUNIT_EXPECT_EQ(test, t->diff_calls, 1);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	vrtc_test_sends(test, 0);
}

/* Frozen again before the first run of a restore decided: the offset is kept. */
static void vrtc_test_restore_chip_kept(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip_restore(test, CLOCK_STEP, CLOCK_STEP);
	t->chip_ret = -EIO;
	vrtc_test_complete(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	/* rtc_resume() wrote this; it is no HCTOSYS. */
	t->hctosys = 0;
	t->diff = 5 * CLOCK_STEP;
	vrtc_test_freeze(t);
	vrtc_test_restore(t);
	t->chip_ret = 0;
	memset(t->rec, 0, sizeof(t->rec));
	t->set_calls = 0;
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->diff_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	vrtc_test_sends(test, 0);
}

/*
 * ops_lock before keep_lock, as reading this RTC takes them: lockdep knows the
 * two by class, so the chip read with keep_lock held is reported.
 */
static void vrtc_test_chip_lock_order(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	struct rtc_device *rtc;
	struct rtc_time tm;

	if (!IS_ENABLED(CONFIG_PROVE_LOCKING))
		kunit_skip(test, "needs CONFIG_PROVE_LOCKING");
	KUNIT_ASSERT_TRUE(test, debug_locks);
	rtc = devm_rtc_allocate_device(t->dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, rtc);
	rtc->ops = &meson_vrtc_ops;
	KUNIT_ASSERT_EQ(test, devm_rtc_register_device(rtc), 0);
	KUNIT_EXPECT_EQ(test, rtc_read_time(rtc, &tm), 0);

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 0);
	t->open_from = 1;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 1);
	vrtc_test_sends(test, CLOCK_STEP);
	KUNIT_EXPECT_GE(test, t->chip_reads, 2);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	meson_vrtc_resume(t->dev);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, rtc_read_time(rtc, &tm), 0);
	KUNIT_EXPECT_FALSE(test, t->chip_locked);
	KUNIT_EXPECT_TRUE(test, debug_locks);
}

/*
 * A restore with rtc0 that reads the record, set @diff seconds ahead of the clock
 * at the freeze (a user's hwclock --set) and @ahead more by now.
 */
static void vrtc_test_restore_set(struct kunit *test, struct device *parent, time64_t diff,
				  time64_t ahead)
{
	struct meson_vrtc_test *t = test->priv;

	if (parent)
		vrtc_test_add_rtc0(test, parent);
	t->diff_read = true;
	t->diff = diff;
	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, -(diff + ahead));
	/* So that a queued send does not decide what the case sees. */
	vrtc_test_sc_stalls(t);
	vrtc_test_restore(t);
	vrtc_test_complete(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
}

static struct device *vrtc_test_efi_dev(struct kunit *test)
{
	struct device_driver *drv = kunit_driver_create(test, "rtc-efi");
	struct device *dev = kunit_device_register(test, "vrtc-test-efi");

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, drv);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	/* KUnit's bus matches any driver: that one, not the first there. */
	device_release_driver(dev);
	KUNIT_ASSERT_EQ(test, device_driver_attach(drv, dev), 0);
	return dev;
}

/* A set ahead or back, kept as it was: no sleep was missed, and nothing is sent. */
static void vrtc_test_restore_set_ahead(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_restore_set(test, t->dev, 3600, 0);
	/* Its set to itself only. */
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NEAR(test, -vrtc_test_behind(test), (time64_t)3600);
}

static void vrtc_test_restore_set_back(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	/* No record is before the epoch. */
	time64_t diff = -min_t(time64_t, 3600, vrtc_test_now());

	vrtc_test_restore_set(test, t->dev, diff, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_NEAR(test, -vrtc_test_behind(test), diff);
}

static void vrtc_test_restore_set_efi(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_restore_set(test, vrtc_test_efi_dev(test), 3600, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
}

/* The off time that rtc_resume() missed is added, to the clock the set was off. */
static void vrtc_test_restore_set_missed(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_restore_set(test, t->dev, 3600, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 100);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
}

/* A clock ahead of that is sent. */
static void vrtc_test_restore_set_send(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_restore_set(test, t->dev, 3600, -100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
}

/*
 * A restore with rtc-efi as rtc0, which reads the record: the record @behind the
 * clock at the freeze, as the freeze noted rtc0. @unsent: by a forward step not
 * sent, @pending or not yet seen; else by a user's hwclock --set, nothing unsent.
 */
static void vrtc_test_restore_efi(struct kunit *test, time64_t behind, bool unsent,
				  bool pending)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_add_rtc0(test, vrtc_test_efi_dev(test));
	t->diff_read = true;
	t->diff = -behind;
	vrtc_test_stepped_by(t, unsent ? behind : 0, pending);
	if (!unsent)
		vrtc_test_put_record(t, behind);
	/* .prepare's send fails, and the first run's: what it pends stays in sight. */
	vrtc_test_sc_stalls(t);
	vrtc_test_freeze(t);
	KUNIT_EXPECT_EQ(test, meson_vrtc_unsent(&t->vrtc), unsent);
	vrtc_test_put_record(t, behind);
	vrtc_test_restore(t);
	vrtc_test_complete(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	/* Its set to itself only. */
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, vrtc_test_behind(test), behind);
}

/* A step unsent at the freeze is no set of the user's: the first run sends it. */
static void vrtc_test_restore_efi_pending(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_restore_efi(test, CLOCK_STEP, true, true);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	EXPECT_SENT(test);
}

static void vrtc_test_restore_efi_unseen(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_restore_efi(test, CLOCK_STEP, true, false);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	EXPECT_SENT(test);
}

/* With nothing unsent, a hwclock --set ahead is kept, and nothing is sent. */
static void vrtc_test_restore_efi_set(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_restore_efi(test, -3600, false, false);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
}

/* With no rtc0 there is nothing that reads the record: the record as it is. */
static void vrtc_test_restore_set_no_rtc0(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_restore_set(test, NULL, 3600, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 3600);
}

/* A difference left from a restore is no restore's: a boot is as ever. */
static void vrtc_test_boot_set_old_diff(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_add_rtc0(test, t->dev);
	vrtc_test_boot(t, CLOCK_STEP);
	t->vrtc.restore_diff = CLOCK_STEP;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
}

/* An rtc0 that is unregistered is none of the record's readers, whatever its parent. */
static void vrtc_test_chip_going(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_add_rtc0(test, vrtc_test_efi_dev(test));
	vrtc_test_boot(t, CLOCK_STEP);
	/* As rtc_device's own release leaves it, before its parent can go. */
	scoped_guard(mutex, &t->chip->ops_lock)
		t->chip->ops = NULL;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 0);
	/* Its read fails, so it is waited for. */
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
}

/* A sleep: @rec seconds of it in the record, @boot in the clock. */
static void vrtc_test_asleep(struct kunit *test, time64_t rec, time64_t boot)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t r = 0;

	KUNIT_EXPECT_TRUE(test, vrtc_test_keep_read(t, &r));
	vrtc_test_rec_write(t, r + rec);
	t->boot_step = ktime_add_ms(t->boot_step, boot * MSEC_PER_SEC);
}

static void vrtc_test_suspend_resume(struct kunit *test, time64_t rec, time64_t boot)
{
	struct meson_vrtc_test *t = test->priv;

	t->set_moves = true;
	t->set_calls = 0;
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	vrtc_test_asleep(test, rec, boot);
	meson_vrtc_resume(t->dev);
	vrtc_test_sc_stalls(t);
	vrtc_test_complete(t);
}

/* rtc_resume() added nothing: the chip's read fails. The sleep is added, and not sent. */
static void vrtc_test_missed_chip(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, 0, 0);
	vrtc_test_stepped_by(t, 0, false);
	t->chip_ret = -EIO;
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 100);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 0);
	KUNIT_EXPECT_EQ(test, t->vrtc.sent_offset, vrtc_test_wall_offset());
	vrtc_test_sends_nothing(test);
}

/* The same with no rtc0 device. */
static void vrtc_test_missed_no_rtc0(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 100);
	vrtc_test_sends_nothing(test);
}

/* The chip read right, though its own time is elsewhere: nothing is done. */
static void vrtc_test_missed_chip_right(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, 0);
	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_suspend_resume(test, 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	KUNIT_EXPECT_EQ(test, t->chip_reads, 0);
	vrtc_test_sends_nothing(test);
}

/* This RTC as rtc0: rtc_resume() added the record's advance. */
static void vrtc_test_missed_self(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_add_rtc0(test, t->dev);
	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_suspend_resume(test, 100, 99);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends_nothing(test);
}

/* A boot counter that carried the sleep, and a clock that gained on the record. */
static void vrtc_test_missed_counter(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_suspend_resume(test, 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_suspend_resume(test, 100, 200);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends_nothing(test);
}

/* More than 2 s, and more than a thousandth of a long sleep. */
static void vrtc_test_missed_bounds(struct kunit *test)
{
	static const struct {
		int rec, boot, sets;
	} c[] = {
		{ 102, 100, 0 }, { 104, 100, 1 },
		{ 10000, 9991, 0 }, { 10000, 9985, 1 },
	};
	struct meson_vrtc_test *t = test->priv;
	int i;

	for (i = 0; i < ARRAY_SIZE(c); i++) {
		t->boot_step = 0;
		t->wall_step = 0;
		vrtc_test_stepped_by(t, 0, false);
		vrtc_test_suspend_resume(test, c[i].rec, c[i].boot);
		KUNIT_EXPECT_EQ(test, t->set_calls, c[i].sets);
		if (c[i].sets)
			EXPECT_NEAR(test, t->set_last, vrtc_test_now() + c[i].rec - c[i].boot);
	}
}

/* A record invalid at the suspend, or after it, measures nothing. */
static void vrtc_test_missed_invalid(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	u32 rec[ARRAY_SIZE(t->rec)];

	vrtc_test_stepped_by(t, 0, false);
	meson_vrtc_prepare(t->dev);
	memcpy(rec, t->rec, sizeof(rec));
	memset(t->rec, 0, sizeof(t->rec));
	meson_vrtc_suspend(t->dev);
	memcpy(t->rec, rec, sizeof(rec));
	vrtc_test_asleep(test, 100, 0);
	meson_vrtc_resume(t->dev);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);

	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	memset(t->rec, 0, sizeof(t->rec));
	meson_vrtc_resume(t->dev);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
}

/* A suspend that never reached the vRTC does not use an older one's note. */
static void vrtc_test_missed_aborted(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_suspend_resume(test, 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	meson_vrtc_prepare(t->dev);
	vrtc_test_asleep(test, 100, 0);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
}

/* A step made in the sleep, either way: the sleep is added, and the step is still sent. */
static void vrtc_test_missed_step(struct kunit *test, int step)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	t->set_moves = true;
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	vrtc_test_asleep(test, 100, 0);
	t->wall_step = ktime_add_ms(t->wall_step, step * MSEC_PER_SEC);
	meson_vrtc_resume(t->dev);
	vrtc_test_sc_stalls(t);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 100);
	vrtc_test_sends(test, 0);
}

static void vrtc_test_missed_step_forward(struct kunit *test)
{
	vrtc_test_missed_step(test, CLOCK_STEP);
}

static void vrtc_test_missed_step_back(struct kunit *test)
{
	vrtc_test_missed_step(test, -CLOCK_STEP);
}

/* With a send pending at the suspend nothing is added, and the step stays unsent. */
static void vrtc_test_missed_unsent(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, false);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	KUNIT_EXPECT_TRUE(test, meson_vrtc_unsent(&t->vrtc));
	vrtc_test_sends(test, 0);
}

/* As it may have timed out, and landed in the sleep: the record has the step then. */
static void vrtc_test_missed_late_send(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped(t, false);
	t->sc_ret = -ETIMEDOUT;
	vrtc_test_suspend_resume(test, CLOCK_STEP + 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
}

/* The same with a pending send of a chip's reading. */
static void vrtc_test_missed_chip_send(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_chip);
	vrtc_test_suspend_resume(test, CLOCK_STEP + 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, CLOCK_STEP);
}

/* After a restore the first run decides, and nothing is added besides. */
static void vrtc_test_missed_restore(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	vrtc_test_put_record(t, -100);
	vrtc_test_restore(t);
	vrtc_test_complete(t);
	/* Its set to itself, and the record's carry. */
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 100);
	vrtc_test_sends_nothing(test);
	/* The image's note is gone with it. */
	meson_vrtc_prepare(t->dev);
	vrtc_test_asleep(test, 100, 0);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
}

/* A hibernate's thaw is a resume like another; nothing is sent, as it holds. */
static void vrtc_test_missed_thaw(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	t->set_moves = true;
	vrtc_test_freeze(t);
	vrtc_test_asleep(test, 100, 0);
	meson_vrtc_thaw(t->dev);
	vrtc_test_complete(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + 100);
	vrtc_test_sends_nothing(test);
}

/*
 * Step 22's decision on the SC's clock alone: a wakealarm the sleep takes the
 * record past while the system clock still lacks the sleep. .resume may not tell
 * and may not drop it; .complete, the first callback where one clock holds all
 * of the sleep, drops the spent alarm, so the next suspend arms nothing.
 */
static void vrtc_test_alarm_passed_by_record(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned long at = vrtc_test_alarm(ALARM_AWAY);

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_set_alarm(t, at);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	EXPECT_AWAY(test, t->word);
	/* The SC counted the whole sleep into its record; the clock into none. */
	vrtc_test_asleep(test, ALARM_AWAY + 10, ALARM_AWAY + 10);
	meson_vrtc_resume(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, at);
	meson_vrtc_complete(t->dev);
	KUNIT_EXPECT_EQ(test, t->vrtc.alarm_time, 0UL);
	/* Spent: a suspend after it arms nothing, rather than a 1 s wake. */
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	KUNIT_EXPECT_EQ(test, t->word, 0U);
}

/* Before the first run: what was added is no set made since HCTOSYS failed. */
static void vrtc_test_missed_before_first(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, vrtc_test_chip_behind(), -EIO);
	vrtc_test_boot(t, 0);
	t->chip_ret = -EIO;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->vrtc.base_offset, vrtc_test_wall_offset());
	t->chip_ret = 0;
	vrtc_test_run_waited(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.first_done);
	KUNIT_EXPECT_EQ(test, t->set_calls, 2);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + t->chip_ahead);
}

#define EXPECT_VALID(test)						\
	KUNIT_EXPECT_EQ(test, meson_vrtc_vl(&((struct meson_vrtc_test *)(test)->priv)->vrtc), 0U)
#define EXPECT_INVALID(test)						\
	KUNIT_EXPECT_EQ(test, meson_vrtc_vl(&((struct meson_vrtc_test *)(test)->priv)->vrtc),	\
			(unsigned int)RTC_VL_DATA_INVALID)

/* No valid record, and a clock that nothing has set. */
static void vrtc_test_unset(struct meson_vrtc_test *t)
{
	memset(t->rec, 0, sizeof(t->rec));
	t->vrtc.keep_valid = false;
	t->vrtc.pre_set = false;
	t->vrtc.base_offset = vrtc_test_wall_offset();
	t->vrtc.io_keep = (void __iomem *)t->rec;
}

/* The record as it is stored: 0 where it is invalid. */
static time64_t vrtc_test_rec(struct meson_vrtc_test *t)
{
	time64_t rec;

	return vrtc_test_keep_read(t, &rec) ? rec : 0;
}

static void vrtc_test_step(struct meson_vrtc_test *t)
{
	t->wall_step = ktime_add_ms(t->wall_step, CLOCK_STEP * MSEC_PER_SEC);
}

static int vrtc_test_set(struct meson_vrtc_test *t, time64_t time)
{
	struct rtc_time tm;

	rtc_time64_to_tm(time, &tm);
	return meson_vrtc_set_time(t->dev, &tm);
}

/* RTC_VL_READ is the record's validity: the SC's, or a store in progress. */
static void vrtc_test_vl_valid(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	EXPECT_VALID(test);
}

static void vrtc_test_vl_invalid(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	/* A store in progress, or torn; and nothing at all. */
	t->rec[MESON_VRTC_KEEP_WORD_MAGIC / 4] = 0;
	EXPECT_INVALID(test);
	vrtc_test_put_record(t, 0);
	EXPECT_VALID(test);
	t->rec[MESON_VRTC_KEEP_WORD_LO / 4] ^= 1;
	EXPECT_INVALID(test);
	memset(t->rec, 0, sizeof(t->rec));
	EXPECT_INVALID(test);
	/* A copy of one that was valid is none. */
	t->vrtc.keep_valid = true;
	EXPECT_INVALID(test);
}

/* No record is mapped: the SC has not answered, or has none. */
static void vrtc_test_vl_no_record(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_put_record(t, 0);
	EXPECT_INVALID(test);
	/* The time is still read. */
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
}

/* The ioctl: to userspace, and no other command. */
static void vrtc_test_vl_ioctl(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	unsigned int __user *arg;
	unsigned int vl = ~0U;

	KUNIT_ASSERT_NOT_NULL(test, meson_vrtc_ops.ioctl);
	arg = (unsigned int __user *)kunit_vm_mmap(test, NULL, 0, PAGE_SIZE, PROT_READ | PROT_WRITE,
						   MAP_ANONYMOUS | MAP_PRIVATE, 0);
	KUNIT_ASSERT_NE_MSG(test, (unsigned long)arg, 0UL, "no user memory");
	KUNIT_ASSERT_FALSE(test, IS_ERR_VALUE((unsigned long)arg));
	KUNIT_EXPECT_EQ(test, meson_vrtc_ops.ioctl(t->dev, RTC_VL_READ, (unsigned long)arg), 0);
	KUNIT_EXPECT_EQ(test, get_user(vl, arg), 0);
	KUNIT_EXPECT_EQ(test, vl, (unsigned int)RTC_VL_DATA_INVALID);
	vrtc_test_stepped_by(t, 0, false);
	KUNIT_EXPECT_EQ(test, meson_vrtc_ops.ioctl(t->dev, RTC_VL_READ, (unsigned long)arg), 0);
	KUNIT_EXPECT_EQ(test, get_user(vl, arg), 0);
	KUNIT_EXPECT_EQ(test, vl, 0U);
	KUNIT_EXPECT_EQ(test, meson_vrtc_ops.ioctl(t->dev, RTC_VL_CLR, 0), -ENOIOCTLCMD);
}

/*
 * A set through rtc-efi steps no clock: the record is read afresh, and a send
 * that fails leaves it as the SC left it: this driver writes nothing.
 */
static void vrtc_test_vl_efi(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t rec;

	vrtc_test_unset(t);
	EXPECT_INVALID(test);
	vrtc_test_put_record(t, CLOCK_STEP);
	rec = vrtc_test_rec(t);
	EXPECT_VALID(test);
	vrtc_test_run_keep(t);
	meson_vrtc_prepare(t->dev);
	meson_vrtc_suspend(t->dev);
	meson_vrtc_resume(t->dev);
	meson_vrtc_complete(t->dev);
	flush_delayed_work(&t->vrtc.keep_work);
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, vrtc_test_rec(t), rec);
	EXPECT_VALID(test);

	t->vrtc.suspended = false;
	vrtc_test_stepped_by(t, 0, false);
	memset(t->rec, 0, sizeof(t->rec));
	EXPECT_INVALID(test);
	vrtc_test_put_record(t, 0);
	EXPECT_VALID(test);
}

/* systemd's floor is a set: the record is kept from then on, right or not. */
static void vrtc_test_vl_floor(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	/*
	 * The floor is a set of the clock that nothing has sent: with an invalid
	 * record the first run sees that set and asks the SC, whose SET_TIME is
	 * what makes the record valid -- the driver writes nothing.
	 */
	vrtc_test_unset(t);
	t->vrtc.first_done = false;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	EXPECT_INVALID(test);
	vrtc_test_step(t);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	EXPECT_INVALID(test);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	EXPECT_VALID(test);
}

/* With a clock that nothing set there is no SET_TIME, so it stays invalid. */
static void vrtc_test_vl_unset(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_unset(t);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	EXPECT_INVALID(test);
}

/* No answer to the refresh: what the record holds is not looked at. */
static void vrtc_test_vl_restore_unanswered(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_freeze(t);
	t->refresh_ret = -ETIMEDOUT;
	vrtc_test_restore(t);
	EXPECT_INVALID(test);
	t->refresh_ret = 0;
	vrtc_test_complete(t);
	EXPECT_VALID(test);
}

/*
 * A poweroff hands the SC the clock, if it has a step to send, and writes the
 * record nothing: the SC keeps it. A set after the poweroff is refused, as
 * nothing sends or stores any more.
 */
static void vrtc_test_poweroff_leaves_record(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t rec;

	vrtc_test_stepped_by(t, 0, false);
	rec = vrtc_test_rec(t);
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	KUNIT_EXPECT_EQ(test, vrtc_test_rec(t), rec);
	EXPECT_VALID(test);
}

/* A 1.1 GXL SC is handed the alarm only where it says it wakes (bit 1). */
static void vrtc_test_gxl_poweroff_wakes(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	t->vrtc.gxl = true;
	vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, t->word, 0U);

	t->vrtc.suspended = false;
	t->vrtc.sc_wakes = true;
	meson_vrtc_shutdown(&t->pdev);
	EXPECT_20S(test, t->word);
}

/* Another SoC's SC is handed it whatever bit 1 says. */
static void vrtc_test_poweroff_wakes_not_gxl(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_set_alarm(t, vrtc_test_read(t) + 20);
	meson_vrtc_shutdown(&t->pdev);
	EXPECT_20S(test, t->word);
}

/* A step not sent, the clock CLOCK_STEP behind the record: so no time here is before 1970. */
static void vrtc_test_set_step(struct meson_vrtc_test *t, bool pending)
{
	vrtc_test_stepped_by(t, -CLOCK_STEP, pending);
}

/* hwclock -w refused: the clock is sent later. */
static void vrtc_test_set_refused_clock(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), -ETIMEDOUT);
	vrtc_test_sends(test, 0);
}

/* Another time refused is not the clock's to send, and its retry lands and stays. */
static void vrtc_test_set_refused_other(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + CLOCK_STEP), -ETIMEDOUT);
	vrtc_test_sends_nothing(test);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + CLOCK_STEP), 0);
	EXPECT_NEAR(test, vrtc_test_rec(t), vrtc_test_now() + CLOCK_STEP);
	vrtc_test_run_keep(t);
	vrtc_test_sends_nothing(test);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + CLOCK_STEP);
}

/* One that timed out and then landed is kept too. */
static void vrtc_test_set_timed_out_lands(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	t->sc_lands = true;
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + CLOCK_STEP), -ETIMEDOUT);
	vrtc_test_run_keep(t);
	vrtc_test_sends_nothing(test);
	EXPECT_NEAR(test, vrtc_test_rec(t), vrtc_test_now() + CLOCK_STEP);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + CLOCK_STEP);
}

/* An older value than a step that is pending lands, and the step is still sent. */
static void vrtc_test_set_older_pending(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t rec;

	vrtc_test_set_step(t, true);
	rec = vrtc_test_rec(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, rec + 1), 0);
	KUNIT_EXPECT_EQ(test, vrtc_test_rec(t), rec + 1);
	vrtc_test_sends(test, 0);
}

/* And than one that is not seen yet. */
static void vrtc_test_set_older_unseen(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	ktime_t sent;

	vrtc_test_set_step(t, false);
	sent = t->vrtc.sent_offset;
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_rec(t)), 0);
	KUNIT_EXPECT_EQ(test, t->vrtc.sent_offset, sent);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
}

/* An invalid record has no older time: the value lands, is kept, and nothing is sent. */
static void vrtc_test_set_invalid_record(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	int i;

	for (i = 0; i < 2; i++) {
		t->wall_step = 0;
		vrtc_test_sc_answers(t);
		vrtc_test_set_step(t, i == 0);
		memset(t->rec, 0, sizeof(t->rec));
		t->vrtc.keep_valid = false;
		KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + 2 * CLOCK_STEP), 0);
		vrtc_test_run_keep(t);
		vrtc_test_sends_nothing(test);
		EXPECT_NEAR(test, vrtc_test_rec(t), vrtc_test_now() + 2 * CLOCK_STEP);
	}
}

/* A new time, neither the clock's nor the record's, replaces a step either way. */
static void vrtc_test_set_new(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	int i;

	for (i = 0; i < 2; i++) {
		vrtc_test_sc_answers(t);
		vrtc_test_set_step(t, i == 0);
		KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + 2 * CLOCK_STEP), 0);
		KUNIT_EXPECT_EQ(test, t->vrtc.sent_offset, vrtc_test_wall_offset());
		vrtc_test_run_keep(t);
		vrtc_test_sends_nothing(test);
		EXPECT_NEAR(test, vrtc_test_rec(t), vrtc_test_now() + 2 * CLOCK_STEP);
		EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + 2 * CLOCK_STEP);
	}
}

/* The clock's own time is the step that was to be sent. */
static void vrtc_test_set_clock_steps(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	int i;

	for (i = 0; i < 2; i++) {
		vrtc_test_sc_answers(t);
		vrtc_test_set_step(t, i == 0);
		KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), 0);
		vrtc_test_run_keep(t);
		vrtc_test_sends_nothing(test);
		EXPECT_NEAR(test, vrtc_test_rec(t), vrtc_test_now());
	}
}

/* Within 2 s of the clock and of the record: the clock's, not an older one. */
static void vrtc_test_set_near_both(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 1, true);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), 0);
	vrtc_test_run_keep(t);
	vrtc_test_sends_nothing(test);
	EXPECT_NEAR(test, vrtc_test_rec(t), vrtc_test_now());
}

/* A step made during the send is not in what was sent, and stays unsent. */
static void vrtc_test_set_step_in_send(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	t->sc_steps = true;
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), 0);
	t->sc_steps = false;
	KUNIT_EXPECT_TRUE(test, meson_vrtc_unsent(&t->vrtc));
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
}

static void vrtc_test_set_chip_pending(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_chip);
}

/* A refused set does not turn a chip's pending send into one of the clock. */
static void vrtc_test_set_chip_refused(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_chip_pending(test);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_chip);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + 3 * CLOCK_STEP), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_chip);
	vrtc_test_sends(test, CLOCK_STEP);
}

/* A value that lands replaces it; an older one does not. */
static void vrtc_test_set_chip_lands(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_set_chip_pending(test);
	vrtc_test_sc_answers(t);
	/* The record is the clock's here, and the value is neither. */
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + 3 * CLOCK_STEP), 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_chip);
	vrtc_test_run_keep(t);
	vrtc_test_sends_nothing(test);
	EXPECT_NEAR(test, vrtc_test_rec(t), vrtc_test_now() + 3 * CLOCK_STEP);
}

static void vrtc_test_set_chip_older(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_chip(test, 2 * CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_chip);
	vrtc_test_sc_answers(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_rec(t)), 0);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_chip);
	vrtc_test_sends(test, 2 * CLOCK_STEP);
}

/* Before the first run: a set ahead of the clock is what the first run carries forward. */
static void vrtc_test_set_before_first(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_boot(t, 0);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + CLOCK_STEP), 0);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	vrtc_test_sends_nothing(test);
	EXPECT_NEAR(test, vrtc_test_rec(t), vrtc_test_now() + CLOCK_STEP);
}

/* And a refused one is sent after it, not before. */
static void vrtc_test_set_before_first_refused(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_boot(t, 0);
	vrtc_test_sc_stalls(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), -ETIMEDOUT);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 0);
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
}

static void vrtc_test_fail_set(struct kunit *test, time64_t ahead)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + ahead), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_pending);
}

/* A set of another time that failed lands in the sleep, either way: it is no sleep. */
static void vrtc_test_set_failed_lands_asleep(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_fail_set(test, CLOCK_STEP);
	vrtc_test_suspend_resume(test, CLOCK_STEP + 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);

	vrtc_test_fail_set(test, -5);
	vrtc_test_suspend_resume(test, 100 - 5, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
}

/* It does not land, and the price: a sleep that rtc_resume() missed is not added. */
static void vrtc_test_set_failed_missed(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_fail_set(test, CLOCK_STEP);
	vrtc_test_suspend_resume(test, 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	KUNIT_EXPECT_TRUE(test, t->vrtc.set_failed);
}

/* It has landed before the suspend, but the SC has not said so. */
static void vrtc_test_set_failed_lands_before(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	t->sc_lands = true;
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + CLOCK_STEP), -ETIMEDOUT);
	t->sc_lands = false;
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
}

/* Any error: which of them the SC may still carry out is not known. */
static void vrtc_test_set_failed_errors(struct kunit *test)
{
	static const int err[] = { -ETIMEDOUT, -EIO, -EBUSY, -EOPNOTSUPP, -EINVAL };
	struct meson_vrtc_test *t = test->priv;
	int i;

	for (i = 0; i < ARRAY_SIZE(err); i++) {
		vrtc_test_stepped_by(t, 0, false);
		t->vrtc.set_failed = false;
		t->sc_ret = err[i];
		KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + CLOCK_STEP), err[i]);
		KUNIT_EXPECT_TRUE(test, t->vrtc.set_failed);
	}
}

/* An answered set ends it, an older one too. */
static void vrtc_test_set_failed_answered(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_fail_set(test, CLOCK_STEP);
	vrtc_test_sc_answers(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + 2 * CLOCK_STEP), 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.set_failed);
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);

	t->wall_step = 0;
	vrtc_test_fail_set(test, CLOCK_STEP);
	vrtc_test_sc_answers(t);
	vrtc_test_set_step(t, false);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_rec(t)), 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.set_failed);
}

/* So does an answered send; one that fails does not. */
static void vrtc_test_set_failed_sent(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_fail_set(test, CLOCK_STEP);
	vrtc_test_step(t);
	vrtc_test_run_keep(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.set_failed);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.set_failed);
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
}

/* It outlives a suspend that the value did not land in. */
static void vrtc_test_set_failed_survives(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_fail_set(test, CLOCK_STEP);
	vrtc_test_suspend_resume(test, 100, 100);
	vrtc_test_suspend_resume(test, CLOCK_STEP + 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
}

/* A restore drops it: that SC is gone. */
static void vrtc_test_set_failed_restore(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_fail_set(test, CLOCK_STEP);
	KUNIT_EXPECT_TRUE(test, t->vrtc.set_failed);
	vrtc_test_freeze(t);
	vrtc_test_restore(t);
	KUNIT_EXPECT_FALSE(test, t->vrtc.set_failed);
	vrtc_test_complete(t);
	vrtc_test_notify(t, PM_POST_HIBERNATION);
	flush_delayed_work(&t->vrtc.keep_work);
	vrtc_test_suspend_resume(test, 100, 0);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
}

/* The clock's own value refused pends it, as ever, and that is all. */
static void vrtc_test_set_failed_clock(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_FALSE(test, t->vrtc.set_failed);
	vrtc_test_suspend_resume(test, CLOCK_STEP + 100, 100);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, 0);
}

/*
 * Known good: an SC that claims bit 2, whose record is
 * "VRTK" (@good) or "VRTN". Every case before these runs on an SC without it,
 * the old-SC fallback, and vrtc_test_exit() checks that none sent a MOVE_TIME.
 */
static void vrtc_test_sync(struct meson_vrtc_test *t, bool good)
{
	t->vrtc.sc_sync = true;
	t->rec_magic = good ? MESON_VRTC_KEEP_MAGIC : MESON_VRTC_KEEP_MAGIC_NOT_GOOD;
}

#define EXPECT_GOOD(test)						\
	KUNIT_EXPECT_TRUE(test, vrtc_test_rec_good((test)->priv))
#define EXPECT_NOT_GOOD(test)						\
	KUNIT_EXPECT_TRUE(test, vrtc_test_rec_not_good((test)->priv))

/* §3: an RTC write (hwclock -w, NTP's 11-minute write) is a SET_TIME: known good. */
static void vrtc_test_ks_set_time(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_stepped_by(t, 0, false);
	EXPECT_NOT_GOOD(test);
	EXPECT_INVALID(test);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), 0);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 0);
	EXPECT_GOOD(test);
	EXPECT_VALID(test);
}

/* The older branch is an RTC write too; the step still to send goes as a move, after it. */
static void vrtc_test_ks_set_older(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_set_step(t, true);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now() + CLOCK_STEP), 0);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 0);
	EXPECT_GOOD(test);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 1);
	/* Sticky: the move keeps what the write marked. */
	EXPECT_GOOD(test);
}

/* A failed set_time of the clock's own time is retried as an RTC write, not downgraded. */
static void vrtc_test_ks_set_failed_retry(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), -ETIMEDOUT);
	EXPECT_NOT_GOOD(test);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_write);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 0);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_write);
	EXPECT_GOOD(test);
}

/* And a step made before the retry lands keeps it one: SET then MOVE would mark it too. */
static void vrtc_test_ks_set_failed_step(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), -ETIMEDOUT);
	vrtc_test_step(t);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_write);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	EXPECT_GOOD(test);
}

/* §3: a send of a chip's reading is an RTC write: the chip said it is not lost. */
static void vrtc_test_ks_chip_reading(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, 2 * CLOCK_STEP);
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, CLOCK_STEP);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 0);
	EXPECT_GOOD(test);
}

/* §3: the clock HCTOSYS set from the chip, with no set since, is an RTC write. */
static void vrtc_test_ks_chip_hctosys(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_chip(test, vrtc_test_chip_behind(), 0);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_write);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	EXPECT_GOOD(test);
}

/* The clock the bridge set from the chip is an RTC write too. */
static void vrtc_test_ks_chip_bridge(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_chip(test, CLOCK_STEP, -EIO);
	vrtc_test_boot(t, 0);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_pending);
	KUNIT_EXPECT_TRUE(test, t->vrtc.send_write);
	vrtc_test_sc_answers(t);
	vrtc_test_run_send(t);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	EXPECT_GOOD(test);
}

/*
 * A record that agrees with a chip that reads, but is not known good, is sent
 * all the same, by an RTC write (T13). On an SC without bit 2 it is left, as
 * vrtc_test_chip_agrees() shows.
 */
static void vrtc_test_ks_chip_agrees(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, CLOCK_STEP);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	EXPECT_GOOD(test);
}

/* One that is known good already is left. */
static void vrtc_test_ks_chip_agrees_good(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, true);
	vrtc_test_chip(test, CLOCK_STEP, -ENODEV);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	vrtc_test_sends_nothing(test);
	EXPECT_GOOD(test);
}

/* §3: a set made since that wins over the chip's time is a step: MOVE_TIME. */
static void vrtc_test_ks_chip_set_wins(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_chip(test, vrtc_test_chip_behind(), -EIO);
	vrtc_test_boot(t, CLOCK_STEP);
	t->chip_ret = -EIO;
	vrtc_test_run_keep(t);
	t->wall_step = ms_to_ktime(CLOCK_STEP * MSEC_PER_SEC);
	t->chip_ret = 0;
	vrtc_test_run_waited(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_FALSE(test, t->sc_last_write);
	EXPECT_NOT_GOOD(test);
}

/* A chip that refuses its time (flat) leaves the floor's move: "VRTN". */
static void vrtc_test_ks_chip_refuses(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, true);
	vrtc_test_chip(test, 0, -EINVAL);
	t->chip_ret = -EINVAL;
	vrtc_test_unset(t);
	t->vrtc.pre_set = true;
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 1);
	EXPECT_NOT_GOOD(test);
	EXPECT_INVALID(test);
}

/*
 * §3 and §5: after a power cut the floor (or a set before probe) is a MOVE_TIME
 * over no record, so "VRTN": RTC_VL_READ invalid, and the time still read.
 */
static void vrtc_test_ks_power_cut(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, true);
	vrtc_test_unset(t);
	t->vrtc.pre_set = true;
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 1);
	EXPECT_NOT_GOOD(test);
	EXPECT_INVALID(test);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	/* Then hwclock -w marks it known good. */
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), 0);
	EXPECT_GOOD(test);
	EXPECT_VALID(test);
}

/*
 * N14: the same with nothing set, no floor and no set before probe. The clock
 * goes all the same as a move, so "VRTN": the SC holds a time to count a
 * suspend from, and readers still see it as invalid.
 */
static void vrtc_test_ks_power_cut_unset(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, true);
	vrtc_test_unset(t);
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 1);
	KUNIT_EXPECT_TRUE(test, t->vrtc.keep_valid);
	EXPECT_NOT_GOOD(test);
	EXPECT_INVALID(test);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
}

/* And on an SC without bit 2 it sends nothing: a SET_TIME would make the epoch good. */
static void vrtc_test_ks_old_sc_power_cut_unset(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t rec;

	vrtc_test_unset(t);
	vrtc_test_run_keep(t);
	vrtc_test_sends_nothing(test);
	KUNIT_EXPECT_FALSE(test, vrtc_test_keep_read(t, &rec));
	EXPECT_INVALID(test);
}

/* The old-SC fallback of the same: SET_TIME, and the floor is valid, as today. */
static void vrtc_test_ks_old_sc_power_cut(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_unset(t);
	t->vrtc.pre_set = true;
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	EXPECT_GOOD(test);
	EXPECT_VALID(test);
}

/* §3: the first run with the clock ahead of a valid record sends a move. */
static void vrtc_test_ks_first_ahead(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_boot(t, -CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 1);
	EXPECT_NOT_GOOD(test);
}

/* §3: a later step (date -s, NTP) is a move, and sticky: it keeps either state. */
static void vrtc_test_ks_step(struct kunit *test, bool good)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, good);
	vrtc_test_stepped(t, false);
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 1);
	if (good) {
		EXPECT_GOOD(test);
		EXPECT_VALID(test);
	} else {
		EXPECT_NOT_GOOD(test);
		EXPECT_INVALID(test);
	}
}

static void vrtc_test_ks_step_good(struct kunit *test)
{
	vrtc_test_ks_step(test, true);
}

static void vrtc_test_ks_step_not_good(struct kunit *test)
{
	vrtc_test_ks_step(test, false);
}

/* §3: .prepare's and shutdown's sends of a step are moves. */
static void vrtc_test_ks_prepare_moves(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_stepped(t, false);
	meson_vrtc_prepare(t->dev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 1);
	EXPECT_SENT(test);
	EXPECT_NOT_GOOD(test);
}

static void vrtc_test_ks_shutdown_moves(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_stepped(t, true);
	meson_vrtc_shutdown(&t->pdev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_EQ(test, t->sc_moves, 1);
	EXPECT_SENT(test);
	EXPECT_NOT_GOOD(test);
}

/* But a pending RTC write that .prepare sends stays a write. */
static void vrtc_test_ks_prepare_write(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_stepped_by(t, 0, false);
	vrtc_test_sc_stalls(t);
	KUNIT_EXPECT_EQ(test, vrtc_test_set(t, vrtc_test_now()), -ETIMEDOUT);
	vrtc_test_sc_answers(t);
	meson_vrtc_prepare(t->dev);
	KUNIT_EXPECT_EQ(test, t->sc_calls, 1);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	EXPECT_GOOD(test);
}

/* §3: the bridge sets the clock from a "VRTN" record and sends nothing; its state stays. */
static void vrtc_test_ks_bridge(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_boot(t, CLOCK_STEP);
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 1);
	EXPECT_NEAR(test, t->set_last, vrtc_test_now() + CLOCK_STEP);
	vrtc_test_sends_nothing(test);
	EXPECT_NOT_GOOD(test);
}

/*
 * §4: RTC_VL_READ answers invalid for "VRTN", 0 for "VRTK"; read_time serves
 * either record's time; RTC_VL_CLR is not served, so only a write clears it.
 */
static void vrtc_test_ks_readers(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	vrtc_test_sync(t, false);
	vrtc_test_stepped_by(t, 0, false);
	EXPECT_INVALID(test);
	vrtc_test_rec_write(t, vrtc_test_now() + CLOCK_STEP);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + CLOCK_STEP);
	KUNIT_EXPECT_EQ(test, meson_vrtc_ioctl(t->dev, RTC_VL_CLR, 0), -ENOIOCTLCMD);
	EXPECT_NOT_GOOD(test);
	EXPECT_INVALID(test);
	t->rec_magic = MESON_VRTC_KEEP_MAGIC;
	vrtc_test_rec_write(t, vrtc_test_now() + CLOCK_STEP);
	EXPECT_VALID(test);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now() + CLOCK_STEP);
}

/*
 * The old-SC fallback with a "VRTN" an earlier SC left in this power session
 * (T11): no record to this SC. Not carried, not bridged, VL invalid, the clock
 * is read; the next send is a SET_TIME and writes "VRTK", as today.
 */
static void vrtc_test_ks_old_sc_vrtn(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;

	t->rec_magic = MESON_VRTC_KEEP_MAGIC_NOT_GOOD;
	vrtc_test_boot(t, CLOCK_STEP);
	t->rec_magic = MESON_VRTC_KEEP_MAGIC;
	vrtc_test_run_keep(t);
	KUNIT_EXPECT_EQ(test, t->set_calls, 0);
	KUNIT_EXPECT_FALSE(test, t->vrtc.keep_valid);
	EXPECT_INVALID(test);
	EXPECT_NEAR(test, vrtc_test_read(t), vrtc_test_now());
	vrtc_test_step(t);
	vrtc_test_run_keep(t);
	vrtc_test_sends(test, 0);
	KUNIT_EXPECT_TRUE(test, t->sc_last_write);
	EXPECT_GOOD(test);
	EXPECT_VALID(test);
}

/* The SC's answer carries bit 2 to the reader: set before the record is read. */
static void vrtc_test_ks_attach(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	struct lc_scmi_vrtc_kept kept = {
		.addr = TEST_KEEP_ADDR,
		.size = MESON_VRTC_KEEP_SIZE,
		.sc_sync = true,
	};

	/* keep_work, which the attach queues, does nothing. */
	t->vrtc.suspended = true;
	t->rec_magic = MESON_VRTC_KEEP_MAGIC_NOT_GOOD;
	vrtc_test_rec_write(t, vrtc_test_now());
	meson_vrtc_keep_attach(&t->vrtc, &kept);
	KUNIT_EXPECT_TRUE(test, t->vrtc.sc_sync);
	KUNIT_EXPECT_TRUE(test, t->vrtc.keep_valid);
	t->vrtc.keep_valid = false;
	kept.sc_sync = false;
	meson_vrtc_keep_attach(&t->vrtc, &kept);
	KUNIT_EXPECT_FALSE(test, t->vrtc.sc_sync);
	KUNIT_EXPECT_FALSE(test, t->vrtc.keep_valid);
}

/* A restore asks again: an SC without bit 2 there drops "VRTN", and the image's write. */
static void vrtc_test_ks_restore(struct kunit *test)
{
	struct meson_vrtc_test *t = test->priv;
	time64_t rec;

	vrtc_test_sync(t, false);
	vrtc_test_stepped_by(t, 0, false);
	t->vrtc.send_pending = true;
	t->vrtc.send_write = true;
	t->refresh_sync = false;
	scoped_guard(mutex, &t->vrtc.keep_lock)
		meson_vrtc_drop_image(&t->vrtc);
	KUNIT_EXPECT_EQ(test, t->refresh_calls, 1);
	KUNIT_EXPECT_FALSE(test, t->vrtc.sc_sync);
	KUNIT_EXPECT_FALSE(test, t->vrtc.send_write);
	KUNIT_EXPECT_FALSE(test, vrtc_test_keep_read(t, &rec));
	EXPECT_INVALID(test);
	t->refresh_sync = true;
	scoped_guard(mutex, &t->vrtc.keep_lock)
		KUNIT_EXPECT_EQ(test, meson_vrtc_refresh(&t->vrtc), 0);
	KUNIT_EXPECT_TRUE(test, t->vrtc.sc_sync);
	KUNIT_EXPECT_TRUE(test, vrtc_test_keep_read(t, &rec));
	EXPECT_INVALID(test);
}

/* Bit 2 is no claim to keep: bit 0 still decides whether the SC is served. */
static void vrtc_test_ks_attr(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, LC_VRTC_ATTR_SC_SYNC, BIT(2));
	KUNIT_EXPECT_TRUE(test, lc_vrtc_keeps_record(0x10001,
						     LC_VRTC_ATTR_SC_KEEPS | LC_VRTC_ATTR_SC_SYNC));
	KUNIT_EXPECT_FALSE(test, lc_vrtc_keeps_record(0x10001, LC_VRTC_ATTR_SC_SYNC));
	KUNIT_EXPECT_NE(test, MESON_VRTC_KEEP_MAGIC, MESON_VRTC_KEEP_MAGIC_NOT_GOOD);
}

/*
 * The gate lc-vrtc.c applies before it reports a record at all, read off the
 * two protocol words it asks the SC for. It is the whole of the kernel's side
 * of "an SC that keeps the record": nothing else asks, and nothing else can
 * tell a 1.0 answer from a 1.1 that declines to keep.
 */
static void vrtc_test_keeps_record_11(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, lc_vrtc_keeps_record(0x10001, LC_VRTC_ATTR_SC_KEEPS));
}

/* A 1.0 answer keeps nothing, whatever bits it sets: no SC shipped it. */
static void vrtc_test_keeps_record_10(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, lc_vrtc_keeps_record(0x10000, 0));
	KUNIT_EXPECT_FALSE(test, lc_vrtc_keeps_record(0x10000, LC_VRTC_ATTR_SC_KEEPS));
}

/* 1.1 with the version and not the claim: bit 0 is the half that answers. */
static void vrtc_test_keeps_record_no_bit(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, lc_vrtc_keeps_record(0x10001, 0));
	/* Bit 1 alone is the poweroff wake, and never a claim to keep. */
	KUNIT_EXPECT_FALSE(test, lc_vrtc_keeps_record(0x10001, LC_VRTC_ATTR_SC_WAKES));
}

/* The version is a floor, not an equality: a future 1.2 is served on its bit 0. */
static void vrtc_test_keeps_record_ahead(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, lc_vrtc_keeps_record(0x10002, LC_VRTC_ATTR_SC_KEEPS));
	KUNIT_EXPECT_FALSE(test, lc_vrtc_keeps_record(0x10002, 0));
}

static struct kunit_case vrtc_test_cases[] = {
	KUNIT_CASE(vrtc_test_plain_suspend),
	KUNIT_CASE(vrtc_test_plain_passed),
	KUNIT_CASE(vrtc_test_plain_poweroff),
	KUNIT_CASE(vrtc_test_plain_rearm),
	KUNIT_CASE(vrtc_test_plain_fired),
	KUNIT_CASE(vrtc_test_hibernate_alarm),
	KUNIT_CASE(vrtc_test_hibernate_none),
	KUNIT_CASE(vrtc_test_hibernate_stale),
	KUNIT_CASE(vrtc_test_hibernate_passes),
	KUNIT_CASE(vrtc_test_hibernate_alarmtimer),
	KUNIT_CASE(vrtc_test_hybrid_due),
	KUNIT_CASE(vrtc_test_hybrid_not_reached),
	KUNIT_CASE(vrtc_test_due_after_complete),
	KUNIT_CASE(vrtc_test_post),
	KUNIT_CASE(vrtc_test_other_notifications),
	KUNIT_CASE(vrtc_test_prepare_unseen),
	KUNIT_CASE(vrtc_test_prepare_pending),
	KUNIT_CASE(vrtc_test_prepare_nothing),
	KUNIT_CASE(vrtc_test_prepare_before_first),
	KUNIT_CASE(vrtc_test_prepare_fails),
	KUNIT_CASE(vrtc_test_prepare_holds_send),
	KUNIT_CASE(vrtc_test_prepare_aborted),
	KUNIT_CASE(vrtc_test_step_added_once),
	KUNIT_CASE(vrtc_test_step_failed_once),
	KUNIT_CASE(vrtc_test_alarm_step_forward),
	KUNIT_CASE(vrtc_test_alarm_step_back),
	KUNIT_CASE(vrtc_test_read_pending),
	KUNIT_CASE(vrtc_test_read_unseen),
	KUNIT_CASE(vrtc_test_read_record),
	KUNIT_CASE(vrtc_test_step_in_send),
	KUNIT_CASE(vrtc_test_shutdown_sends),
	KUNIT_CASE(vrtc_test_shutdown_restart),
	KUNIT_CASE(vrtc_test_shutdown_poweroff_control),
	KUNIT_CASE(vrtc_test_no_unbind),
	KUNIT_CASE(vrtc_test_no_uie),
	KUNIT_CASE(vrtc_test_alarm_awake_passed),
	KUNIT_CASE(vrtc_test_alarm_awake_future),
	KUNIT_CASE(vrtc_test_alarm_awake_cancel),
	KUNIT_CASE(vrtc_test_alarm_suspended_silent),
	KUNIT_CASE(vrtc_test_alarm_new_alarm_refires),
	KUNIT_CASE(vrtc_test_alarm_complete_owes),
	KUNIT_CASE(vrtc_test_alarm_complete_future),
	KUNIT_CASE(vrtc_test_alarm_hibernate_owes_nothing),
	KUNIT_CASE(vrtc_test_alarm_same_again_refires),
	KUNIT_CASE(vrtc_test_alarm_hibernate_passed_owed_after),
	KUNIT_CASE(vrtc_test_shutdown_fails),
	KUNIT_CASE(vrtc_test_sleep_forward),
	KUNIT_CASE(vrtc_test_sleep_back),
	KUNIT_CASE(vrtc_test_sleep_forward_moved),
	KUNIT_CASE(vrtc_test_sleep_back_moved),
	KUNIT_CASE(vrtc_test_cookie),
	KUNIT_CASE(vrtc_test_restore_within),
	KUNIT_CASE(vrtc_test_restore_ahead),
	KUNIT_CASE(vrtc_test_restore_behind),
	KUNIT_CASE(vrtc_test_restore_invalid),
	KUNIT_CASE(vrtc_test_restore_base),
	KUNIT_CASE(vrtc_test_restore_boot_set),
	KUNIT_CASE(vrtc_test_restore_drops_pending),
	KUNIT_CASE(vrtc_test_restore_unsent),
	KUNIT_CASE(vrtc_test_restore_aborted),
	KUNIT_CASE(vrtc_test_restore_aborted_hold),
	KUNIT_CASE(vrtc_test_refresh_fails),
	KUNIT_CASE(vrtc_test_refresh_retried),
	KUNIT_CASE(vrtc_test_refresh_no_answer),
	KUNIT_CASE(vrtc_test_refresh_keeps_none),
	KUNIT_CASE(vrtc_test_refresh_unsupported),
	KUNIT_CASE(vrtc_test_refresh_retry_refused),
	KUNIT_CASE(vrtc_test_hold_thaw),
	KUNIT_CASE(vrtc_test_hold_shutdown),
	KUNIT_CASE(vrtc_test_hold_post),
	KUNIT_CASE(vrtc_test_hold_step),
	KUNIT_CASE(vrtc_test_hold_hybrid),
	KUNIT_CASE(vrtc_test_hold_restore),
	KUNIT_CASE(vrtc_test_hold_not_boot),
	KUNIT_CASE(vrtc_test_chip_not_run),
	KUNIT_CASE(vrtc_test_chip_invalid),
	KUNIT_CASE(vrtc_test_chip_hctosys),
	KUNIT_CASE(vrtc_test_chip_agrees),
	KUNIT_CASE(vrtc_test_chip_hctosys_agrees),
	KUNIT_CASE(vrtc_test_chip_failed),
	KUNIT_CASE(vrtc_test_chip_failed_set),
	KUNIT_CASE(vrtc_test_chip_failed_floor),
	KUNIT_CASE(vrtc_test_chip_latch),
	KUNIT_CASE(vrtc_test_chip_refuses),
	KUNIT_CASE(vrtc_test_chip_transient),
	KUNIT_CASE(vrtc_test_chip_gives_up),
	KUNIT_CASE(vrtc_test_late_chip_writes),
	KUNIT_CASE(vrtc_test_late_chip_user_set_moves),
	KUNIT_CASE(vrtc_test_late_chip_hctosys_failed_moves),
	KUNIT_CASE(vrtc_test_late_efi_moves),
	KUNIT_CASE(vrtc_test_late_chip_none_moves),
	KUNIT_CASE(vrtc_test_chip_before_check),
	KUNIT_CASE(vrtc_test_chip_after_check),
	KUNIT_CASE(vrtc_test_chip_after_check_behind),
	KUNIT_CASE(vrtc_test_chip_efi),
	KUNIT_CASE(vrtc_test_chip_self),
	KUNIT_CASE(vrtc_test_chip_suspended),
	KUNIT_CASE(vrtc_test_chip_send_fails),
	KUNIT_CASE(vrtc_test_chip_send_step),
	KUNIT_CASE(vrtc_test_chip_send_refused),
	KUNIT_CASE(vrtc_test_chip_set_time),
	KUNIT_CASE(vrtc_test_chip_shutdown),
	KUNIT_CASE(vrtc_test_shutdown_before_first),
	KUNIT_CASE(vrtc_test_restore_chip_offset),
	KUNIT_CASE(vrtc_test_restore_chip_invalid),
	KUNIT_CASE(vrtc_test_restore_chip_missed),
	KUNIT_CASE(vrtc_test_restore_chip_ahead),
	KUNIT_CASE(vrtc_test_restore_chip_unread),
	KUNIT_CASE(vrtc_test_restore_chip_fails),
	KUNIT_CASE(vrtc_test_restore_chip_refuses),
	KUNIT_CASE(vrtc_test_restore_chip_undecided),
	KUNIT_CASE(vrtc_test_restore_chip_latched),
	KUNIT_CASE(vrtc_test_restore_chip_kept),
	KUNIT_CASE(vrtc_test_restore_set_ahead),
	KUNIT_CASE(vrtc_test_restore_set_back),
	KUNIT_CASE(vrtc_test_restore_set_efi),
	KUNIT_CASE(vrtc_test_restore_set_missed),
	KUNIT_CASE(vrtc_test_restore_set_send),
	KUNIT_CASE(vrtc_test_restore_efi_pending),
	KUNIT_CASE(vrtc_test_restore_efi_unseen),
	KUNIT_CASE(vrtc_test_restore_efi_set),
	KUNIT_CASE(vrtc_test_restore_set_no_rtc0),
	KUNIT_CASE(vrtc_test_boot_set_old_diff),
	KUNIT_CASE(vrtc_test_chip_going),
	KUNIT_CASE(vrtc_test_chip_lock_order),
	KUNIT_CASE(vrtc_test_missed_chip),
	KUNIT_CASE(vrtc_test_missed_no_rtc0),
	KUNIT_CASE(vrtc_test_missed_chip_right),
	KUNIT_CASE(vrtc_test_missed_self),
	KUNIT_CASE(vrtc_test_missed_counter),
	KUNIT_CASE(vrtc_test_missed_bounds),
	KUNIT_CASE(vrtc_test_missed_invalid),
	KUNIT_CASE(vrtc_test_missed_aborted),
	KUNIT_CASE(vrtc_test_missed_step_forward),
	KUNIT_CASE(vrtc_test_missed_step_back),
	KUNIT_CASE(vrtc_test_missed_unsent),
	KUNIT_CASE(vrtc_test_missed_late_send),
	KUNIT_CASE(vrtc_test_missed_chip_send),
	KUNIT_CASE(vrtc_test_missed_restore),
	KUNIT_CASE(vrtc_test_missed_thaw),
	KUNIT_CASE(vrtc_test_alarm_passed_by_record),
	KUNIT_CASE(vrtc_test_missed_before_first),
	KUNIT_CASE(vrtc_test_vl_valid),
	KUNIT_CASE(vrtc_test_vl_invalid),
	KUNIT_CASE(vrtc_test_vl_no_record),
	KUNIT_CASE(vrtc_test_vl_ioctl),
	KUNIT_CASE(vrtc_test_vl_efi),
	KUNIT_CASE(vrtc_test_vl_floor),
	KUNIT_CASE(vrtc_test_vl_unset),
	KUNIT_CASE(vrtc_test_vl_restore_unanswered),
	KUNIT_CASE(vrtc_test_poweroff_leaves_record),
	KUNIT_CASE(vrtc_test_gxl_poweroff_wakes),
	KUNIT_CASE(vrtc_test_poweroff_wakes_not_gxl),
	KUNIT_CASE(vrtc_test_set_refused_clock),
	KUNIT_CASE(vrtc_test_set_refused_other),
	KUNIT_CASE(vrtc_test_set_timed_out_lands),
	KUNIT_CASE(vrtc_test_set_older_pending),
	KUNIT_CASE(vrtc_test_set_older_unseen),
	KUNIT_CASE(vrtc_test_set_invalid_record),
	KUNIT_CASE(vrtc_test_set_new),
	KUNIT_CASE(vrtc_test_set_clock_steps),
	KUNIT_CASE(vrtc_test_set_near_both),
	KUNIT_CASE(vrtc_test_set_step_in_send),
	KUNIT_CASE(vrtc_test_set_chip_refused),
	KUNIT_CASE(vrtc_test_set_chip_lands),
	KUNIT_CASE(vrtc_test_set_chip_older),
	KUNIT_CASE(vrtc_test_set_before_first),
	KUNIT_CASE(vrtc_test_set_before_first_refused),
	KUNIT_CASE(vrtc_test_set_failed_lands_asleep),
	KUNIT_CASE(vrtc_test_set_failed_missed),
	KUNIT_CASE(vrtc_test_set_failed_lands_before),
	KUNIT_CASE(vrtc_test_set_failed_errors),
	KUNIT_CASE(vrtc_test_set_failed_answered),
	KUNIT_CASE(vrtc_test_set_failed_sent),
	KUNIT_CASE(vrtc_test_set_failed_survives),
	KUNIT_CASE(vrtc_test_set_failed_restore),
	KUNIT_CASE(vrtc_test_set_failed_clock),
	KUNIT_CASE(vrtc_test_keeps_record_11),
	KUNIT_CASE(vrtc_test_keeps_record_10),
	KUNIT_CASE(vrtc_test_keeps_record_no_bit),
	KUNIT_CASE(vrtc_test_keeps_record_ahead),
	KUNIT_CASE(vrtc_test_ks_set_time),
	KUNIT_CASE(vrtc_test_ks_set_older),
	KUNIT_CASE(vrtc_test_ks_set_failed_retry),
	KUNIT_CASE(vrtc_test_ks_set_failed_step),
	KUNIT_CASE(vrtc_test_ks_chip_reading),
	KUNIT_CASE(vrtc_test_ks_chip_hctosys),
	KUNIT_CASE(vrtc_test_ks_chip_bridge),
	KUNIT_CASE(vrtc_test_ks_chip_agrees),
	KUNIT_CASE(vrtc_test_ks_chip_agrees_good),
	KUNIT_CASE(vrtc_test_ks_chip_set_wins),
	KUNIT_CASE(vrtc_test_ks_chip_refuses),
	KUNIT_CASE(vrtc_test_ks_power_cut),
	KUNIT_CASE(vrtc_test_ks_power_cut_unset),
	KUNIT_CASE(vrtc_test_ks_old_sc_power_cut_unset),
	KUNIT_CASE(vrtc_test_ks_old_sc_power_cut),
	KUNIT_CASE(vrtc_test_ks_first_ahead),
	KUNIT_CASE(vrtc_test_ks_step_good),
	KUNIT_CASE(vrtc_test_ks_step_not_good),
	KUNIT_CASE(vrtc_test_ks_prepare_moves),
	KUNIT_CASE(vrtc_test_ks_shutdown_moves),
	KUNIT_CASE(vrtc_test_ks_prepare_write),
	KUNIT_CASE(vrtc_test_ks_bridge),
	KUNIT_CASE(vrtc_test_ks_readers),
	KUNIT_CASE(vrtc_test_ks_old_sc_vrtn),
	KUNIT_CASE(vrtc_test_ks_attach),
	KUNIT_CASE(vrtc_test_ks_restore),
	KUNIT_CASE(vrtc_test_ks_attr),
	{}
};

static struct kunit_suite vrtc_test_suite = {
	.name = "meson-vrtc",
	.init = vrtc_test_init,
	.exit = vrtc_test_exit,
	.test_cases = vrtc_test_cases,
};
kunit_test_suite(vrtc_test_suite);
