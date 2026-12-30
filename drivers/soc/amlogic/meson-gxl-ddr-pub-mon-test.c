// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the SC-mode reader of meson-gxl-ddr-pub-mon.c.
 *
 * Included at the end of that file (the functions under test are static)
 * when CONFIG_MESON_GXL_DDR_PUB_MON_KUNIT_TEST is set. The SC block -- the
 * KiB the AO Cortex-M3 publishes -- is built in kernel memory with the
 * layout the SC writes (SC_OFF_*, little-endian), and the reader runs
 * against it through pub->sc.
 *
 * Run: tools/testing/kunit/kunit.py run --kunitconfig=drivers/soc/amlogic \
 *          --arch=x86_64
 *
 * The re-prove cases at the end need a struct device (dev_warn, and the
 * fallback's devm teardown), so they register one on KUnit's own bus.
 */

#include <kunit/device.h>
#include <kunit/test.h>

static u32 *pubmon_blk(struct meson_ddr_pub *pub)
{
	return (u32 __force *)pub->sc;
}

static void pubmon_w(struct meson_ddr_pub *pub, unsigned int off, u32 v)
{
	pubmon_blk(pub)[off / 4] = v;
}

/* A pub in SC mode over a valid, consistent block (seq 2, 10 ms rate). */
static struct meson_ddr_pub *pubmon_test_pub(struct kunit *test)
{
	struct meson_ddr_pub *pub;
	u32 *blk;

	pub = kunit_kzalloc(test, sizeof(*pub), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pub);
	blk = kunit_kzalloc(test, MESON_DDR_PUB_SC_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, blk);
	pub->sc_live = kunit_kzalloc(test, sizeof(*pub->sc_live), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pub->sc_live);
	pub->sc_scratch = kunit_kzalloc(test, sizeof(*pub->sc_scratch),
					GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pub->sc_scratch);

	pub->sc = (void __iomem __force *)blk;
	pub->sc_mode = true;
	mutex_init(&pub->sc_lock);

	pubmon_w(pub, SC_OFF_MAGIC, MESON_DDR_PUB_SC_MAGIC);
	pubmon_w(pub, SC_OFF_VERSION, (MESON_DDR_PUB_SC_HDR_LEN << 16) |
				      MESON_DDR_PUB_SC_VERSION);
	pubmon_w(pub, SC_OFF_SEQ, 2);
	pubmon_w(pub, SC_OFF_PERIOD_US, 10000);
	return pub;
}

static void pubmon_rate_clamp(struct kunit *test)
{
	/* 0 = not stated yet: the default, never a zero-width window */
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_rate_us(0),
			MESON_DDR_PUB_DEFAULT_PERIOD_MS * USEC_PER_MSEC);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_rate_us(500),
			MESON_DDR_PUB_SC_MIN_PERIOD_US);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_rate_us(20000000),
			MESON_DDR_PUB_SC_MAX_PERIOD_US);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_rate_us(20000), 20000);
}

static void pubmon_copy_parses_the_block(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);
	unsigned int f = SC_OFF_FIELDS + 3 * SC_FIELD_SIZE;
	unsigned int r = SC_OFF_RING + 2 * SC_RING_SIZE;
	const struct pubmon_sc_data *d;

	pubmon_w(pub, SC_OFF_SAMPLES, 5);
	pubmon_w(pub, SC_OFF_SAMPLES_HI, 1);
	pubmon_w(pub, SC_OFF_PERIOD_US, 0);	/* clamped to the default */
	pubmon_w(pub, SC_OFF_SLEEP_COUNT, 2);
	pubmon_w(pub, SC_OFF_STATE, 1);
	pubmon_w(pub, SC_OFF_ISR_MAX_CYCLES, 1234);
	pubmon_w(pub, SC_OFF_RING_HEAD, 11);	/* taken modulo the slots */
	pubmon_w(pub, f, (12 << 16) | 10);	/* cur:base */
	pubmon_w(pub, f + 4, (14 << 16) | 9);	/* max:min */
	pubmon_w(pub, f + 8, 3);		/* changes */
	pubmon_w(pub, f + 16, 1000);		/* sum low */
	pubmon_w(pub, f + 20, 2);		/* sum high */
	pubmon_w(pub, r, (1 << 8) | 4);		/* field 1, word 4 */
	pubmon_w(pub, r + 4, (9 << 16) | 7);	/* new:old */
	pubmon_w(pub, r + 8, 77);		/* samples at the change */

	KUNIT_ASSERT_EQ(test, meson_ddr_pub_sc_copy(pub, false), 0);
	d = pub->sc_live;

	KUNIT_EXPECT_TRUE(test, pub->have_copy);
	KUNIT_EXPECT_EQ(test, d->seq, 2);
	KUNIT_EXPECT_EQ(test, d->samples, 0x100000005ULL);
	KUNIT_EXPECT_EQ(test, d->period_us,
			MESON_DDR_PUB_DEFAULT_PERIOD_MS * USEC_PER_MSEC);
	KUNIT_EXPECT_EQ(test, d->sleeps, 2);
	KUNIT_EXPECT_EQ(test, d->state, 1);
	KUNIT_EXPECT_EQ(test, d->isr_max_cycles, 1234);
	KUNIT_EXPECT_EQ(test, d->ring_head, 3);
	KUNIT_EXPECT_EQ(test, d->fields[3].base, 10);
	KUNIT_EXPECT_EQ(test, d->fields[3].cur, 12);
	KUNIT_EXPECT_EQ(test, d->fields[3].min, 9);
	KUNIT_EXPECT_EQ(test, d->fields[3].max, 14);
	KUNIT_EXPECT_EQ(test, d->fields[3].changes, 3);
	KUNIT_EXPECT_EQ(test, d->fields[3].sum, (2ULL << 32) | 1000);
	KUNIT_EXPECT_EQ(test, d->ring[2].word, 4);
	KUNIT_EXPECT_EQ(test, d->ring[2].field, 1);
	KUNIT_EXPECT_EQ(test, d->ring[2].old, 7);
	KUNIT_EXPECT_EQ(test, d->ring[2].new, 9);
	KUNIT_EXPECT_EQ(test, d->ring[2].samples, 77);
}

/* A copy that cannot validate is -EBUSY and never replaces the kept copy. */
static void pubmon_copy_refusal_keeps_the_kept_copy(struct kunit *test,
						    unsigned int off, u32 v)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);

	pubmon_w(pub, SC_OFF_SAMPLES, 41);
	KUNIT_ASSERT_EQ(test, meson_ddr_pub_sc_copy(pub, false), 0);

	pubmon_w(pub, SC_OFF_SAMPLES, 99);
	pubmon_w(pub, off, v);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_copy(pub, false), -EBUSY);
	KUNIT_EXPECT_EQ(test, pub->sc_live->seq, 2);
	KUNIT_EXPECT_EQ(test, pub->sc_live->samples, 41);
}

static void pubmon_copy_odd_seq_is_busy(struct kunit *test)
{
	pubmon_copy_refusal_keeps_the_kept_copy(test, SC_OFF_SEQ, 3);
}

static void pubmon_copy_zero_seq_is_busy(struct kunit *test)
{
	pubmon_copy_refusal_keeps_the_kept_copy(test, SC_OFF_SEQ, 0);
}

static void pubmon_copy_lost_magic_is_busy(struct kunit *test)
{
	pubmon_copy_refusal_keeps_the_kept_copy(test, SC_OFF_MAGIC, 0);
}

static void pubmon_validate(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);

	pubmon_w(pub, SC_OFF_MAGIC, 0);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_validate(pub), -ENODEV);
	pubmon_w(pub, SC_OFF_MAGIC, MESON_DDR_PUB_SC_MAGIC);

	pubmon_w(pub, SC_OFF_VERSION, (MESON_DDR_PUB_SC_HDR_LEN << 16) | 2);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_validate(pub), -ENODEV);
	pubmon_w(pub, SC_OFF_VERSION, (0x80 << 16) | MESON_DDR_PUB_SC_VERSION);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_validate(pub), -ENODEV);
	KUNIT_EXPECT_FALSE(test, pub->have_copy);

	pubmon_w(pub, SC_OFF_VERSION, (MESON_DDR_PUB_SC_HDR_LEN << 16) |
				      MESON_DDR_PUB_SC_VERSION);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_validate(pub), 0);
	KUNIT_EXPECT_TRUE(test, pub->have_copy);
}

static void pubmon_wait_gen(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);

	pubmon_w(pub, SC_OFF_RESET_ACK, 7);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_wait_gen(pub, 7, false), 0);
	/* an ack that never lands times out, bounded */
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_wait_gen(pub, 8, false),
			-ETIMEDOUT);
}

static void pubmon_gate_reset_pending_is_busy(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);

	KUNIT_ASSERT_EQ(test, meson_ddr_pub_sc_copy(pub, false), 0);
	pub->reset_pending = true;
	pub->live_at = ktime_get_boottime();
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_gate(pub), -EBUSY);
}

/*
 * L3: every system resume -- s2idle included, which never reaches the SC --
 * is counted by the kernel in SC mode too, and the SC's own sleep count is
 * left alone.
 */
static void pubmon_sc_resume_is_counted(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);
	struct device *dev;

	dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	spin_lock_init(&pub->lock);
	dev_set_drvdata(dev, pub);

	KUNIT_EXPECT_EQ(test, meson_ddr_pub_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_resume(dev), 0);
	KUNIT_EXPECT_EQ(test, pub->resumes, 2ULL);
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_SLEEP_COUNT / 4], 0U);
}

/*
 * L3: the SC-mode stats header carries the kernel's resumes=, not the SC's
 * sleep-path count -- here the two disagree (3 vs 7), as they do after an
 * s2idle cycle.
 */
static void pubmon_sc_stats_resumes_is_the_kernel_count(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);
	struct seq_file *m;

	m = kunit_kzalloc(test, sizeof(*m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m);
	m->size = 512;
	m->buf = kunit_kzalloc(test, m->size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m->buf);
	spin_lock_init(&pub->lock);
	pub->resumes = 3;
	pubmon_w(pub, SC_OFF_SLEEP_COUNT, 7);
	pub->start = ktime_get_boottime();

	/* make the gate pass: the block was seen live just now */
	KUNIT_ASSERT_EQ(test, meson_ddr_pub_sc_copy(pub, false), 0);
	pub->last_seq = pub->sc_live->seq;
	pub->last_obs = pub->sc_live->t_obs;
	pub->live_at = ktime_get_boottime();

	KUNIT_ASSERT_EQ(test, meson_ddr_pub_sc_stats_show(m, pub), 0);
	m->buf[min_t(size_t, m->count, m->size - 1)] = '\0';
	KUNIT_EXPECT_NOT_NULL(test, strstr(m->buf, " resumes=3 source=sc"));
	KUNIT_EXPECT_NULL(test, strstr(m->buf, " resumes=7 "));
}

static void pubmon_gate_recently_live_passes(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);

	KUNIT_ASSERT_EQ(test, meson_ddr_pub_sc_copy(pub, false), 0);
	pub->last_seq = pub->sc_live->seq;
	pub->last_obs = pub->sc_live->t_obs;
	pub->live_at = ktime_get_boottime();
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_gate(pub), 0);
}

/* A seq that moved since the previous copy, inside the window, proves a
 * write and dates liveness to the previous copy's timestamp. */
static void pubmon_gate_movement_proves_liveness(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);
	ktime_t prev = ktime_sub_ms(ktime_get_boottime(), 10);

	pub->last_seq = 0;		/* the previous copy saw seq 0 */
	pub->last_obs = prev;
	pub->live_at = 0;		/* never proved live */
	KUNIT_ASSERT_EQ(test, meson_ddr_pub_sc_copy(pub, false), 0); /* seq 2 */

	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_gate(pub), 0);
	KUNIT_EXPECT_EQ(test, ktime_to_ns(pub->live_at), ktime_to_ns(prev));
	KUNIT_EXPECT_EQ(test, pub->last_seq, 2);
}

/* A block whose seq never moves is a dead SC: -ESTALE, bounded by the
 * window (2 * period + 200 ms), never its last data as current. */
static void pubmon_gate_silent_block_is_stale(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);
	ktime_t t0;

	pubmon_w(pub, SC_OFF_PERIOD_US, 1000);	/* window 202 ms */
	KUNIT_ASSERT_EQ(test, meson_ddr_pub_sc_copy(pub, false), 0);
	pub->last_seq = pub->sc_live->seq;
	pub->last_obs = pub->sc_live->t_obs;
	pub->live_at = 0;

	t0 = ktime_get_boottime();
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_gate(pub), -ESTALE);
	KUNIT_EXPECT_LT(test, ktime_ms_delta(ktime_get_boottime(), t0), 1000);
}

/*
 * ---------------------------------------------------------------------------
 * The re-prove a hibernate restore owes.
 *
 *
 * .restore arms it; PM_POST_HIBERNATION in the restored kernel runs it. The SC
 * here is whatever the answer says it is -- these cases hand
 * meson_ddr_pub_sc_reprove_decide() an answer and check what it does with it,
 * which is the whole of the decision. The one case that runs the real query is
 * the last, and it reads which target it is on off that query's own answer.
 */

/* The block probe was given, as this boot's answer still names it. Compared
 * everywhere, and used as an address by one case only: the fallback's teardown
 * needs a mapping devm really made, and this is the window the driver itself
 * maps -- device memory on GXL, so devm_ioremap() of it does not WARN the way
 * a DRAM address does. qemu's virt machine bases its RAM at 0x40000000, so the
 * qemu arm of that case runs with -m 1G: below this address, and off the WARN.
 */
#define PUBMON_TEST_BLOCK_ADDR		0xc8836000ULL

struct pubmon_ack {
	struct delayed_work dwork;
	struct meson_ddr_pub *pub;
	u32 ack;
};

static void pubmon_ack_work(struct work_struct *work)
{
	struct pubmon_ack *a = container_of(to_delayed_work(work),
					    struct pubmon_ack, dwork);

	pubmon_w(a->pub, SC_OFF_RESET_ACK, a->ack);
}

static void pubmon_ack_cancel(void *data)
{
	struct pubmon_ack *a = data;

	cancel_delayed_work_sync(&a->dwork);
}

/*
 * The SC acknowledging a generation some milliseconds later, which is what it
 * does with a real block: the handshake's bounded wait then ends before its
 * timeout. Without this the wait could only ever take the timeout arm.
 */
static void pubmon_ack_later(struct kunit *test, struct meson_ddr_pub *pub,
			     u32 ack)
{
	struct pubmon_ack *a;

	a = kunit_kzalloc(test, sizeof(*a), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, a);
	INIT_DELAYED_WORK(&a->dwork, pubmon_ack_work);
	a->pub = pub;
	a->ack = ack;
	kunit_add_action(test, pubmon_ack_cancel, a);
	queue_delayed_work(system_dfl_wq, &a->dwork, msecs_to_jiffies(50));
}

static void pubmon_dwork_cancel(void *data)
{
	struct meson_ddr_pub *pub = data;

	cancel_delayed_work_sync(&pub->dwork);
}

/* A pub the way meson_ddr_pub_restore() leaves it: SC mode kept, the sampler
 * stopped, the re-prove armed, everything answering -EBUSY until the answer.
 */
static struct meson_ddr_pub *pubmon_reprove_pub(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_test_pub(test);
	struct device *dev;

	dev = kunit_device_register(test, "meson-gxl-ddr-pub-mon");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev_set_drvdata(dev, pub);
	pub->dev = dev;

	spin_lock_init(&pub->lock);
	INIT_DELAYED_WORK(&pub->dwork, meson_ddr_pub_sample);
	kunit_add_action(test, pubmon_dwork_cancel, pub);
	/* Far enough out that a re-armed sampler never runs inside a case. */
	pub->period_ms = MESON_DDR_PUB_MAX_PERIOD_MS;

	pub->sc_blk.addr = PUBMON_TEST_BLOCK_ADDR;
	pub->sc_blk.size = MESON_DDR_PUB_SC_SIZE;
	pub->sc_blk.version = MESON_DDR_PUB_SC_VERSION;
	pub->sc_blk.flags = SCMI_LC_PUBMON_F_RUNNING;

	pub->sc_stop = true;
	WRITE_ONCE(pub->reprove_pending, true);

	return pub;
}

/* The pub of the device this driver really probed, or NULL if none is bound.
 * The one record of what this boot's SC said at bind is that device's
 * pub->sc_blk, and it is the yardstick a fresh answer is measured against.
 */
static int pubmon_match_driver(struct device *dev, const void *data)
{
	return dev->driver == (const struct device_driver *)data;
}

static struct meson_ddr_pub *pubmon_probed_pub(struct device **pdev)
{
	struct device *dev;

	dev = bus_find_device(&platform_bus_type, NULL, &meson_ddr_pub_driver.driver,
			      pubmon_match_driver);
	if (!dev)
		return NULL;
	*pdev = dev;
	return dev_get_drvdata(dev);
}

/* The answer this boot's probe took, handed back as this boot's answer. */
static struct lc_scmi_pubmon_block pubmon_sc_answer(const struct meson_ddr_pub *pub)
{
	return pub->sc_blk;
}

/*
 * One refused arm of the answer. What it must not do is touch the block, so
 * the block is poisoned first: a magic that would fail validate, and both
 * control words still zero, none of which a refused re-prove may disturb.
 */
static void pubmon_expect_fallback(struct kunit *test, struct meson_ddr_pub *pub,
				   int qerr, struct lc_scmi_pubmon_block blk)
{
	pubmon_w(pub, SC_OFF_MAGIC, 0);
	pub->have_copy = false;

	KUNIT_EXPECT_FALSE(test, meson_ddr_pub_sc_reprove_decide(pub, qerr, blk));
	KUNIT_EXPECT_FALSE(test, pub->have_copy);
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_CTRL_PERIOD_US / 4], 0U);
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_CTRL_RESET_GEN / 4], 0U);
}

/* (a) While the answer is outstanding the block is nobody's: every way into it
 * answers -EBUSY, and none of them writes it. Then the same four with the
 * answer in: they must pass, or the guard below is just an always-EBUSY stub.
 */
static void pubmon_reprove_pending_blocks_every_way_in(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);

	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_copy(pub, false), -EBUSY);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_gate(pub), -EBUSY);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_set_period(pub, 20), -EBUSY);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_reset_now(pub), -EBUSY);
	KUNIT_EXPECT_FALSE(test, pub->have_copy);
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_CTRL_PERIOD_US / 4], 0U);
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_CTRL_RESET_GEN / 4], 0U);

	pub->reprove_pending = false;
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_copy(pub, false), 0);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_sc_set_period(pub, 20), 0);
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_CTRL_PERIOD_US / 4],
			(u32)(20 * USEC_PER_MSEC));
}

/* (b) A refusal of the query itself: nothing was ever read. */
static void pubmon_reprove_query_refused_falls_back(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);

	pubmon_expect_fallback(test, pub, -ENODEV, pubmon_sc_answer(pub));
}

/* (b) An SCMI transport that fails the call: the same, and the same -EBUSY the
 * block would have answered for a dead SC is not what this path reports.
 */
static void pubmon_reprove_scmi_error_falls_back(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);

	pubmon_expect_fallback(test, pub, -EIO, pubmon_sc_answer(pub));
}

/* (b) It answers, and says its sampler is not running. */
static void pubmon_reprove_not_running_falls_back(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);
	struct lc_scmi_pubmon_block blk = pubmon_sc_answer(pub);

	blk.flags = 0;
	pubmon_expect_fallback(test, pub, 0, blk);
}

/* (b) It answers, running, but points somewhere else: the block this boot
 * mapped is not the one it is publishing now.
 */
static void pubmon_reprove_moved_block_falls_back(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);
	struct lc_scmi_pubmon_block blk = pubmon_sc_answer(pub);

	blk.addr += MESON_DDR_PUB_SC_SIZE;
	pubmon_expect_fallback(test, pub, 0, blk);
}

/* (b) Same address, a window this boot did not map. */
static void pubmon_reprove_moved_size_falls_back(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);
	struct lc_scmi_pubmon_block blk = pubmon_sc_answer(pub);

	blk.size = 2 * MESON_DDR_PUB_SC_SIZE;
	pubmon_expect_fallback(test, pub, 0, blk);
}

/* (c) The matching answer reaches the probe's handshake, in its order: the
 * default rate claimed before the generation, then one zeroing generation
 * above the ack the restored SC had already given, kept only when it is
 * acknowledged.
 */
static void pubmon_reprove_matching_answer_keeps_sc_mode(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);
	struct lc_scmi_pubmon_block blk = pubmon_sc_answer(pub);

	pubmon_w(pub, SC_OFF_RESET_ACK, 7);	/* last generation it acked */
	pubmon_ack_later(test, pub, 8);		/* and it answers the next one */

	KUNIT_EXPECT_TRUE(test, meson_ddr_pub_sc_reprove_decide(pub, 0, blk));
	KUNIT_EXPECT_TRUE(test, pub->have_copy);
	KUNIT_EXPECT_EQ(test, pub->reset_gen, 8U);
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_CTRL_PERIOD_US / 4],
			(u32)(MESON_DDR_PUB_DEFAULT_PERIOD_MS * USEC_PER_MSEC));
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_CTRL_RESET_GEN / 4], 8U);
	KUNIT_EXPECT_FALSE(test, pub->reset_pending);
}

/* (c) The matching answer, an SC that never acknowledges inside the wait
 * window: a failed check, and the fallback takes. This is the restored-
 * kernel wedged-SC case, the one no board run reaches either.
 */
static void pubmon_reprove_ack_timeout_falls_back(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);
	struct lc_scmi_pubmon_block blk = pubmon_sc_answer(pub);

	pubmon_w(pub, SC_OFF_RESET_ACK, 7);

	KUNIT_EXPECT_FALSE(test, meson_ddr_pub_sc_reprove_decide(pub, 0, blk));
	KUNIT_EXPECT_TRUE(test, pub->have_copy);	/* the copy preceded the ack */
	KUNIT_EXPECT_EQ(test, pubmon_blk(pub)[SC_OFF_CTRL_RESET_GEN / 4], 8U);
}

/* (d) The notifier fires on a hibernation that never got to suspending (the
 * create-side unwind runs it too): nothing armed, so nothing happens -- no
 * second resume, no sampler, no query.
 */
static void pubmon_reprove_notifier_idle_changes_nothing(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);

	pub->resumes = 7;
	pub->reprove_pending = false;

	KUNIT_EXPECT_EQ(test, meson_ddr_pub_reprove_notify(&pub->reprove_nb,
							   PM_POST_SUSPEND, NULL),
			NOTIFY_DONE);
	KUNIT_EXPECT_EQ(test, meson_ddr_pub_reprove_notify(&pub->reprove_nb,
							   PM_POST_HIBERNATION, NULL),
			NOTIFY_OK);
	KUNIT_EXPECT_EQ(test, pub->resumes, 7ULL);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&pub->dwork));
	KUNIT_EXPECT_TRUE(test, pub->sc_mode);
	KUNIT_EXPECT_TRUE(test, pub->sc_stop);
}

/*
 * The armed notifier end to end, query included -- the only arm that runs the
 * real lc_scmi_pubmon_requery(), so the only case whose SC is not invented. Its
 * premise is read off that answer and never off a config symbol: -ENODEV where
 * no SCMI vendor device is bound (qemu's virt machine has none), 0 and the
 * block this boot's probe was given on a board whose SC runs the sampler.
 */
static void pubmon_reprove_notifier_falls_back_and_rearms(struct kunit *test)
{
	struct meson_ddr_pub *pub = pubmon_reprove_pub(test);
	struct lc_scmi_pubmon_block blk = {};
	struct meson_ddr_pub *probed;
	struct device *pdev = NULL;
	void __iomem *io;
	int ret;

	ret = lc_scmi_pubmon_requery(&blk);
	if (ret == -ENODEV) {
		/*
		 * Nothing answers, so the fallback must take -- and it frees what
		 * it drops. devm_kfree() and devm_iounmap() both WARN_ON a pointer
		 * devm does not own, so hand it the three resources on this device
		 * and the teardown it runs here is the one it really runs. The
		 * window is mapped and never read: the fallback unmaps it and
		 * nothing else touches it.
		 */
		pub->sc_live = devm_kzalloc(pub->dev, sizeof(*pub->sc_live),
					    GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, pub->sc_live);
		pub->sc_scratch = devm_kzalloc(pub->dev,
						sizeof(*pub->sc_scratch),
						GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, pub->sc_scratch);
		io = devm_ioremap(pub->dev, PUBMON_TEST_BLOCK_ADDR,
				  MESON_DDR_PUB_SC_SIZE);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, io);
		pub->sc = io;
		/* Statistics SC mode left behind, on its CLOCK_BOOTTIME base. */
		pub->samples = 1470;
		pub->start = 0;

		KUNIT_EXPECT_EQ(test, meson_ddr_pub_reprove_notify(&pub->reprove_nb,
								   PM_POST_HIBERNATION,
								   NULL),
				NOTIFY_OK);
		/* The in-kernel sampler starts over on its own clock. */
		KUNIT_EXPECT_EQ(test, pub->samples, 0ULL);
		KUNIT_EXPECT_GT(test, ktime_to_ns(pub->start), 0LL);
		KUNIT_EXPECT_FALSE(test, ktime_after(pub->start, ktime_get()));
		KUNIT_EXPECT_FALSE(test, pub->sc_mode);
		KUNIT_EXPECT_NULL(test, pub->sc);
		KUNIT_EXPECT_FALSE(test, pub->have_copy);
		KUNIT_EXPECT_FALSE(test, READ_ONCE(pub->reprove_pending));
		KUNIT_EXPECT_FALSE(test, pub->sc_stop);
		KUNIT_EXPECT_EQ(test, pub->resumes, 1ULL);
		KUNIT_EXPECT_TRUE(test, delayed_work_pending(&pub->dwork));
		return;
	}

	/*
	 * The SC answered for itself. Its answer must name the block this boot's
	 * probe was given -- the condition the re-prove keeps SC mode on, read
	 * off the SC rather than off a handed-in copy -- and that record lives on
	 * the device the driver really probed, where one is bound.
	 */
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, blk.flags & SCMI_LC_PUBMON_F_RUNNING,
			SCMI_LC_PUBMON_F_RUNNING);
	probed = pubmon_probed_pub(&pdev);
	if (probed) {
		KUNIT_EXPECT_EQ(test, blk.addr, probed->sc_blk.addr);
		KUNIT_EXPECT_EQ(test, blk.size, probed->sc_blk.size);
		KUNIT_EXPECT_EQ(test, blk.version, probed->sc_blk.version);
		KUNIT_EXPECT_EQ(test, blk.flags, probed->sc_blk.flags);
	} else {
		/* An SC that answers with no device of ours bound: nothing to
		 * compare against, so the answer has to stand on its own terms.
		 */
		KUNIT_EXPECT_EQ(test, blk.size, (u32)MESON_DDR_PUB_SC_SIZE);
		KUNIT_EXPECT_EQ(test, blk.version, (u32)MESON_DDR_PUB_SC_VERSION);
	}
	if (pdev)
		put_device(pdev);

	/*
	 * Keep the handshake off the real window: this pub keeps the suite's own
	 * block, so the two control words the handshake writes land in memory the
	 * suite owns and the ack comes from the suite's own delayed work. The
	 * premise is the SC's answer, so a matching one is the SC's, not ours.
	 */
	pub->sc_blk = blk;
	pubmon_w(pub, SC_OFF_RESET_ACK, 7);	/* last generation it acked */
	pubmon_ack_later(test, pub, 8);		/* and it answers the next one */

	KUNIT_EXPECT_EQ(test, meson_ddr_pub_reprove_notify(&pub->reprove_nb,
							   PM_POST_HIBERNATION,
							   NULL),
			NOTIFY_OK);
	KUNIT_EXPECT_TRUE(test, pub->sc_mode);
	KUNIT_EXPECT_NOT_NULL(test, pub->sc);
	KUNIT_EXPECT_TRUE(test, pub->have_copy);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(pub->reprove_pending));
	KUNIT_EXPECT_TRUE(test, pub->sc_stop);
	KUNIT_EXPECT_EQ(test, pub->reset_gen, 8U);
	KUNIT_EXPECT_EQ(test, pub->resumes, 1ULL);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&pub->dwork));
}

static struct kunit_case meson_ddr_pub_sc_cases[] = {
	KUNIT_CASE(pubmon_rate_clamp),
	KUNIT_CASE(pubmon_copy_parses_the_block),
	KUNIT_CASE(pubmon_copy_odd_seq_is_busy),
	KUNIT_CASE(pubmon_copy_zero_seq_is_busy),
	KUNIT_CASE(pubmon_copy_lost_magic_is_busy),
	KUNIT_CASE(pubmon_validate),
	KUNIT_CASE(pubmon_wait_gen),
	KUNIT_CASE(pubmon_gate_reset_pending_is_busy),
	KUNIT_CASE(pubmon_gate_recently_live_passes),
	KUNIT_CASE(pubmon_gate_movement_proves_liveness),
	KUNIT_CASE(pubmon_gate_silent_block_is_stale),
	KUNIT_CASE(pubmon_sc_resume_is_counted),
	KUNIT_CASE(pubmon_sc_stats_resumes_is_the_kernel_count),
	KUNIT_CASE(pubmon_reprove_pending_blocks_every_way_in),
	KUNIT_CASE(pubmon_reprove_query_refused_falls_back),
	KUNIT_CASE(pubmon_reprove_scmi_error_falls_back),
	KUNIT_CASE(pubmon_reprove_not_running_falls_back),
	KUNIT_CASE(pubmon_reprove_moved_block_falls_back),
	KUNIT_CASE(pubmon_reprove_moved_size_falls_back),
	KUNIT_CASE(pubmon_reprove_matching_answer_keeps_sc_mode),
	KUNIT_CASE(pubmon_reprove_ack_timeout_falls_back),
	KUNIT_CASE(pubmon_reprove_notifier_idle_changes_nothing),
	KUNIT_CASE(pubmon_reprove_notifier_falls_back_and_rearms),
	{}
};

static struct kunit_suite meson_ddr_pub_sc_suite = {
	.name = "meson-gxl-ddr-pub-mon-sc",
	.test_cases = meson_ddr_pub_sc_cases,
};
kunit_test_suite(meson_ddr_pub_sc_suite);
