// SPDX-License-Identifier: GPL-2.0
/*
 * null2d: a twod backend with no engine behind it, so the core's timeout,
 * reset and power paths can be tested without a board.
 *
 *
 * A job "runs" for job_us microseconds on an hrtimer, whose callback is the
 * engine's completion interrupt. The engine is modelled as a power domain
 * (runtime PM), a gate clock (taken at precommit, given back at release_job,
 * the atomic ungate), a busy bit, a
 * completion count and a stuck (hung) state; every register access checks the
 * model and WARNs on an unpowered or gated engine, as a real register access
 * would fault. Faults are per engine, in debugfs (null2d/<engine>/fault_*):
 * 0 off, N for the next N occasions, 4294967295 for every one.
 *
 *   drop     the completion edge is lost; the status reads idle and done
 *   hang     the engine stays busy until a reset
 *   nostart  the kick starts nothing; the status reads idle, no edge ever
 *   resume   runtime_resume's clock enable fails
 *   ungate   the gate clock enable at precommit fails
 *   reset    reset() leaves the engine hung (reset is void: nobody is told)
 *
 * A "libre,twod-null" node with chain-depth = <N>, N > 1, is an atomic-chain
 * engine of that depth; without it, an atomic-slot engine.
 *
 * The test caller is a second platform driver, bound to
 * "libre,twod-null-client" nodes whose twod-engine phandle names a null2d
 * engine. It submits through the in-kernel client API (devm_twod_kclient_get,
 * twod_kclient_job_alloc, twod_job_submit_nowait) and writes one RESULT line
 * per arm to the kernel log; write an arm's name, or "all", to
 * /sys/kernel/debug/null2d/run.
 */
#include <linux/debug_locks.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-fence.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irq_sim.h>
#include <linux/irqdomain.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/panic.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>

#include <drm/twod.h>

static unsigned int job_us = 100;
module_param(job_us, uint, 0444);
MODULE_PARM_DESC(job_us, "how long a job runs, in microseconds (default 100)");

static unsigned int autosuspend_ms = 1000;
module_param(autosuspend_ms, uint, 0444);
MODULE_PARM_DESC(autosuspend_ms, "runtime-PM autosuspend delay (default 1000)");

enum null2d_fault {
	NULL2D_F_DROP,
	NULL2D_F_HANG,
	NULL2D_F_NOSTART,
	NULL2D_F_RESUME,
	NULL2D_F_UNGATE,
	NULL2D_F_RESET,
	NULL2D_F_VALIDATE,
	NULL2D_F_RESET_ERR,
	NULL2D_NR_FAULTS,
};

static const char *const null2d_fault_names[NULL2D_NR_FAULTS] = {
	[NULL2D_F_DROP] = "fault_drop",
	[NULL2D_F_HANG] = "fault_hang",
	[NULL2D_F_NOSTART] = "fault_nostart",
	[NULL2D_F_RESUME] = "fault_resume",
	[NULL2D_F_UNGATE] = "fault_ungate",
	[NULL2D_F_RESET] = "fault_reset",
	[NULL2D_F_VALIDATE] = "fault_validate",
	[NULL2D_F_RESET_ERR] = "fault_reset_err",
};

#define NULL2D_FOREVER	U32_MAX

struct null2d {
	struct device *dev;
	struct twod_engine *eng;
	struct twod_backend_ops ops;
	unsigned int depth;
	unsigned int ring_depth;
	u64 ring_sent_seq;
	u64 ring_done_seq;
	u64 ring_err_at_seq;
	u64 ring_err_unreported;	/* failed packet the core has not been told of */
	bool ring_step;			/* packets end one by one, job_us each */
	unsigned int ring_send_ms;	/* the next ring_send() returns this late (once) */
	struct dentry *dir;
	struct list_head node;		/* in null2d_engines */
	struct hrtimer timer;		/* the running job's end: the "interrupt" */
	/* the engine model, under lock */
	spinlock_t lock;
	bool powered;			/* the power domain: runtime PM */
	int gate_refs;			/* the gate clock (atomic class) */
	bool busy;			/* status: BUSY */
	bool stuck;			/* hung until a reset that takes */
	bool drop_pending;		/* the running job's edge will be lost */
	struct twod_job *running;	/* atomic class: the kicked job */
	unsigned int chain_n;		/* units in the running kick */
	unsigned int chain_done;	/* units of it finished (chain progress) */
	bool chain_err_pending;		/* D1 arm: next IRQ signals chain_error */
	unsigned int chain_err_at;
	int chain_err_status;
	u32 done_count;			/* status: completion count */
	u32 kick_done_count;		/* done_count at last kick (for F5 retire) */
	u64 loaded_table;		/* last table_id loaded by load_table */
	atomic_t table_loads;
	atomic_t prime_chunks;
	u32 fault[NULL2D_NR_FAULTS];
	u64 seq_us[4];			/* the next kicks run this long, in order */
	unsigned int seq_n, seq_i;	/* past seq_n: job_us per unit */
	unsigned int reset_ms;		/* reset() takes this long (0: at once) */
	bool resetting;			/* inside such a reset: a kick is wiped */
	/*
	 * The "interrupt": an irq_sim line with a threaded handler, raised by the
	 * hrtimer. edge is the latched status, cleared by the handler's read and
	 * by reset. irq_delay_ms preempts the next handler between its status
	 * read and its call into the core, as a threaded handler on PREEMPT_RT
	 * can be (X4).
	 */
	int virq;
	bool edge;
	unsigned int irq_delay_ms;
	u32 kick_no;			/* the kick on the engine (1, 2, ...) */
	unsigned int split_n;		/* strips of a job submitted now (0: unsplit) */
	/* counters, cleared by the test at each arm */
	atomic_t warns, kicks, kicks_gated, completions, dropped;
	atomic_t resets, resumes, resume_fails, ungate_fails;
	atomic_t kicks_in_reset;	/* kicks a reset in progress wiped (K2) */
	atomic_t ended_busy;		/* jobs ended while their own kick still ran (X4) */
	/* sleep_gap: a runtime resume runs the core's sched_work before the power is up */
	struct twod_bw_bucket *resume_poke;
	atomic_t resume_pokes;
};

static struct dentry *null2d_debugfs;
static DEFINE_MUTEX(null2d_list_lock);	/* null2d_engines, null2d_clients */
static LIST_HEAD(null2d_engines);
static LIST_HEAD(null2d_clients);

/* Under nd->lock: does fault @f fire on this occasion? */
static bool null2d_fault_take(struct null2d *nd, enum null2d_fault f)
{
	lockdep_assert_held(&nd->lock);
	if (!nd->fault[f])
		return false;
	if (nd->fault[f] != NULL2D_FOREVER)
		nd->fault[f]--;
	return true;
}

/* A register access: the engine must be powered and, atomic class, ungated */
static bool null2d_reg(struct null2d *nd, const char *what)
{
	bool gated = nd->depth == 1 && nd->gate_refs <= 0;

	lockdep_assert_held(&nd->lock);
	if (nd->powered && !gated)
		return true;
	if (atomic_inc_return(&nd->warns) == 1)
		WARN(1, "null2d %s: %s with the engine %s\n", dev_name(nd->dev), what,
		     nd->powered ? "gated" : "unpowered");
	else
		dev_warn(nd->dev, "%s with the engine %s\n", what,
			 nd->powered ? "gated" : "unpowered");
	return false;
}

/* Under nd->lock: the kick of @n units reaches the engine */
static void null2d_start(struct null2d *nd, unsigned int n)
{
	u64 us;

	atomic_inc(&nd->kicks);
	nd->kick_no++;
	nd->chain_n = n;
	nd->chain_done = 0;
	nd->kick_done_count = nd->done_count;
	if (nd->resetting) {
		/* the reset in progress wipes it: nothing runs, no edge comes */
		atomic_inc(&nd->kicks_in_reset);
		return;
	}
	if (!nd->powered || (nd->depth == 1 && nd->gate_refs <= 0)) {
		/* a write to a block with no clock: nothing starts */
		atomic_inc(&nd->kicks_gated);
		return;
	}
	if (nd->stuck || null2d_fault_take(nd, NULL2D_F_HANG)) {
		nd->busy = true;
		nd->stuck = true;
		return;
	}
	if (null2d_fault_take(nd, NULL2D_F_NOSTART))
		return;		/* idle, nothing running, no edge will come */
	nd->busy = true;
	nd->drop_pending = null2d_fault_take(nd, NULL2D_F_DROP);
	us = nd->seq_i < nd->seq_n ? nd->seq_us[nd->seq_i++] : (u64)job_us * n;
	hrtimer_start(&nd->timer, ns_to_ktime(us * NSEC_PER_USEC), HRTIMER_MODE_REL);
}

/* The running kick finished: its edge, unless the fault drops it */
static enum hrtimer_restart null2d_timer_fn(struct hrtimer *t)
{
	struct null2d *nd = container_of(t, struct null2d, timer);
	unsigned long flags;
	unsigned int n;
	bool drop, more = false;

	spin_lock_irqsave(&nd->lock, flags);
	nd->busy = false;
	if (nd->ring_depth && nd->ring_step) {
		nd->ring_done_seq++;
		nd->done_count++;
		more = nd->ring_done_seq < nd->ring_sent_seq;
		nd->busy = more;
		if (more)
			hrtimer_forward_now(t, ns_to_ktime((u64)job_us * NSEC_PER_USEC));
		drop = false;
	} else if (nd->ring_depth) {
		/*
		 * A ring does not finish a packet it failed. Until the core
		 * has the error, progress stops below that packet; after it,
		 * the counter runs on, and the core is the one to ignore it.
		 */
		nd->ring_done_seq = nd->ring_sent_seq;
		if (nd->ring_err_unreported &&
		    nd->ring_done_seq >= nd->ring_err_unreported)
			nd->ring_done_seq = nd->ring_err_unreported - 1;
		nd->done_count++;
		drop = nd->drop_pending;
		nd->drop_pending = false;
	} else {
		n = nd->chain_n;
		nd->chain_done = n;
		nd->done_count += n;
		drop = nd->drop_pending;
		nd->drop_pending = false;
	}
	spin_unlock_irqrestore(&nd->lock, flags);

	if (drop) {
		atomic_inc(&nd->dropped);
		return HRTIMER_NORESTART;
	}
	atomic_inc(&nd->completions);
	spin_lock_irqsave(&nd->lock, flags);
	nd->edge = true;
	spin_unlock_irqrestore(&nd->lock, flags);
	irq_set_irqchip_state(nd->virq, IRQCHIP_STATE_PENDING, true);
	return more ? HRTIMER_RESTART : HRTIMER_NORESTART;
}

/*
 * The engine's interrupt handler, threaded: read the status (the edge and
 * the chain progress), then end what it says. With irq_delay_ms set it is
 * preempted between the two, as on PREEMPT_RT.
 */
static irqreturn_t null2d_irq_thread(int irq, void *data)
{
	struct null2d *nd = data;
	unsigned long flags;
	unsigned int n, ms, err_at = 0;
	int err_status = 0;
	bool edge, chain_err = false;

	spin_lock_irqsave(&nd->lock, flags);
	edge = nd->edge;
	nd->edge = false;
	n = nd->chain_done;
	ms = nd->irq_delay_ms;
	if (edge) {
		nd->irq_delay_ms = 0;
		if (nd->chain_err_pending) {
			chain_err = true;
			err_at = nd->chain_err_at;
			err_status = nd->chain_err_status;
			nd->chain_err_pending = false;
		}
	}
	spin_unlock_irqrestore(&nd->lock, flags);
	if (!edge)
		return IRQ_HANDLED;
	if (ms)
		msleep(ms);
	if (nd->ring_depth)
		twod_engine_ring_done(nd->eng);
	else if (nd->depth > 1 && chain_err)
		twod_engine_chain_error(nd->eng, err_at, err_status);
	else if (nd->depth > 1)
		twod_engine_chain_done(nd->eng, n);
	else
		twod_engine_job_done(nd->eng);
	return IRQ_HANDLED;
}

static int null2d_ring_send(struct twod_engine *eng, struct twod_job *job,
			    u64 ring_seq)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;
	unsigned int late_ms = 0;
	bool fire_err = false;
	u64 us;

	spin_lock_irqsave(&nd->lock, flags);
	if (!nd->powered) {
		if (atomic_inc_return(&nd->warns) == 1)
			WARN(1, "null2d %s: ring_send while unpowered\n",
			     dev_name(nd->dev));
		spin_unlock_irqrestore(&nd->lock, flags);
		return -EIO;
	}
	atomic_inc(&nd->kicks);
	nd->kick_no++;
	*(u32 *)twod_job_priv(job) = nd->kick_no;
	nd->ring_sent_seq = ring_seq;
	if (nd->stuck || null2d_fault_take(nd, NULL2D_F_HANG)) {
		nd->busy = true;
		nd->stuck = true;
		spin_unlock_irqrestore(&nd->lock, flags);
		return 0;
	}
	if (nd->ring_err_at_seq && ring_seq == nd->ring_err_at_seq) {
		nd->ring_err_at_seq = 0;
		nd->ring_done_seq = ring_seq - 1;
		nd->ring_err_unreported = ring_seq;
		fire_err = true;
	} else {
		nd->busy = true;
		us = job_us;
		if (!hrtimer_active(&nd->timer))
			hrtimer_start(&nd->timer,
				      ns_to_ktime(us * NSEC_PER_USEC),
				      HRTIMER_MODE_REL);
		late_ms = nd->ring_send_ms;
		nd->ring_send_ms = 0;
	}
	spin_unlock_irqrestore(&nd->lock, flags);

	/* the sender is held here while the packet it sent runs and ends */
	if (late_ms)
		msleep(late_ms);

	if (fire_err) {
		twod_engine_ring_error(nd->eng, ring_seq, -EIO);
		spin_lock_irqsave(&nd->lock, flags);
		nd->ring_err_unreported = 0;
		spin_unlock_irqrestore(&nd->lock, flags);
	}
	return 0;
}

static u64 null2d_ring_progress(struct twod_engine *eng)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;
	u64 done;

	spin_lock_irqsave(&nd->lock, flags);
	done = nd->ring_done_seq;
	spin_unlock_irqrestore(&nd->lock, flags);
	return done;
}

/* Both classes, before the slot or the queue: the job is refused, -EINVAL */
static int null2d_validate(struct twod_engine *eng, struct twod_job *job)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;
	bool refuse;

	spin_lock_irqsave(&nd->lock, flags);
	refuse = null2d_fault_take(nd, NULL2D_F_VALIDATE);
	spin_unlock_irqrestore(&nd->lock, flags);
	return refuse ? -EINVAL : 0;
}

/* Atomic class: the s7_strips arm sets how many strips the next jobs run in */
static unsigned int null2d_split(struct twod_engine *eng, struct twod_job *job)
{
	struct null2d *nd = twod_engine_priv(eng);

	return READ_ONCE(nd->split_n) ?: 1;
}

/* Atomic class: the gate clock's enable, the one that can fail on the submit path */
static int null2d_precommit(struct twod_engine *eng, struct twod_job *job)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&nd->lock, flags);
	if (null2d_fault_take(nd, NULL2D_F_UNGATE)) {
		atomic_inc(&nd->ungate_fails);
		ret = -EIO;
	} else {
		nd->gate_refs++;
	}
	spin_unlock_irqrestore(&nd->lock, flags);
	return ret;
}

static void null2d_commit(struct twod_engine *eng, struct twod_job *job)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;

	spin_lock_irqsave(&nd->lock, flags);
	null2d_reg(nd, "commit");
	spin_unlock_irqrestore(&nd->lock, flags);
}

static void null2d_kick(struct twod_engine *eng, struct twod_job *job)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;

	spin_lock_irqsave(&nd->lock, flags);
	null2d_reg(nd, "kick");
	/* the slot holds one job: a second kick before its end is a core bug */
	if (WARN_ON_ONCE(nd->running))
		atomic_inc(&nd->warns);
	nd->running = job;
	*(u32 *)twod_job_priv(job) = nd->kick_no + 1;	/* the kick below */
	null2d_start(nd, 1);
	spin_unlock_irqrestore(&nd->lock, flags);
}

/* Chain class, under the engine's lock: memory writes only */
static void null2d_precommit_at(struct twod_engine *eng, struct twod_job *job,
				unsigned int idx)
{
	struct null2d *nd = twod_engine_priv(eng);

	if (WARN_ON_ONCE(idx >= nd->depth))
		atomic_inc(&nd->warns);
	/* the kick_chain that follows, under the same engine lock */
	*(u32 *)twod_job_priv(job) = READ_ONCE(nd->kick_no) + 1;
}

static void null2d_kick_chain(struct twod_engine *eng, unsigned int n)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;

	spin_lock_irqsave(&nd->lock, flags);
	null2d_reg(nd, "kick_chain");
	/* a chain kicked onto a running one is a core bug */
	if (WARN_ON_ONCE(nd->busy && !nd->stuck))
		atomic_inc(&nd->warns);
	null2d_start(nd, n);
	spin_unlock_irqrestore(&nd->lock, flags);
}

static unsigned int null2d_chain_progress(struct twod_engine *eng)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;
	unsigned int done;

	spin_lock_irqsave(&nd->lock, flags);
	null2d_reg(nd, "chain_progress");
	done = nd->chain_done;
	spin_unlock_irqrestore(&nd->lock, flags);
	return done;
}

static int null2d_retire(struct twod_engine *eng)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&nd->lock, flags);
	if (!nd->busy && !nd->stuck && nd->done_count == nd->kick_done_count)
		ret = -EIO;	/* F5: engine idle with zero progress (never started) */
	spin_unlock_irqrestore(&nd->lock, flags);
	return ret;
}

static int null2d_load_table(struct twod_engine *eng, u64 table_id,
			     const struct twod_state *state)
{
	struct null2d *nd = twod_engine_priv(eng);

	usleep_range(1000, 1500);
	WRITE_ONCE(nd->loaded_table, table_id);
	atomic_inc(&nd->table_loads);
	return 0;
}

static int null2d_prime_state(struct twod_engine *eng,
			      const struct twod_state *state,
			      unsigned int chunk)
{
	struct null2d *nd = twod_engine_priv(eng);

	atomic_inc(&nd->prime_chunks);
	return chunk < 2 ? 1 : 0;	/* 3 chunks: 0, 1 -> more; 2 -> done */
}

static void null2d_release_job(struct twod_engine *eng, struct twod_job *job)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;

	spin_lock_irqsave(&nd->lock, flags);
	/*
	 * Ended while the kick it went in is still running (X4: a late handler
	 * ended the job or chain started after a reset). Not a WARN: the arm
	 * counts it. A reset has stopped the engine before any watchdog end, and
	 * a completed kick is no longer busy.
	 */
	if (nd->busy && !nd->stuck && *(u32 *)twod_job_priv(job) == nd->kick_no)
		atomic_inc(&nd->ended_busy);
	if (nd->depth > 1 || nd->ring_depth) {
		spin_unlock_irqrestore(&nd->lock, flags);
		return;
	}
	if (nd->running == job)
		nd->running = NULL;
	/* the gate clock's disable: an underflow is a release without a precommit */
	if (WARN_ON_ONCE(nd->gate_refs <= 0))
		atomic_inc(&nd->warns);
	else
		nd->gate_refs--;
	spin_unlock_irqrestore(&nd->lock, flags);
}

/*
 * Process context, after a timeout. TEST adaptation to F2's int reset: it
 * still returns 0 whatever the fault, as the void reset told nobody, so the
 * reset_fail arm reads as before.
 */
static int null2d_reset(struct twod_engine *eng)
{
	struct null2d *nd = twod_engine_priv(eng);
	unsigned long flags;
	unsigned int ms;

	hrtimer_cancel(&nd->timer);
	/* a slow reset (K2's arm): a kick while it runs is wiped by its end */
	spin_lock_irqsave(&nd->lock, flags);
	ms = nd->reset_ms;
	nd->resetting = ms != 0;
	spin_unlock_irqrestore(&nd->lock, flags);
	if (ms) {
		msleep(ms);
		hrtimer_cancel(&nd->timer);
	}
	spin_lock_irqsave(&nd->lock, flags);
	nd->resetting = false;
	if (nd->ring_depth) {
		nd->ring_err_at_seq = 0;
		nd->ring_err_unreported = 0;
		nd->ring_done_seq = nd->ring_sent_seq;
	} else {
		null2d_reg(nd, "reset");
	}
	atomic_inc(&nd->resets);
	if (null2d_fault_take(nd, NULL2D_F_RESET)) {
		nd->busy = true;
		nd->stuck = true;
	} else {
		nd->busy = false;
		nd->stuck = false;
	}
	nd->drop_pending = false;
	nd->edge = false;		/* the reset clears the latched status */
	/* the k5 arm's fault: the reset says it failed, so the core marks the engine dead */
	if (null2d_fault_take(nd, NULL2D_F_RESET_ERR)) {
		nd->busy = true;
		nd->stuck = true;
		spin_unlock_irqrestore(&nd->lock, flags);
		return -EIO;
	}
	spin_unlock_irqrestore(&nd->lock, flags);
	return 0;
}

static int null2d_runtime_suspend(struct device *dev)
{
	struct null2d *nd = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&nd->lock, flags);
	/* the core holds the device while a job is on the engine */
	if (WARN_ON_ONCE(nd->running || (nd->busy && !nd->stuck)))
		atomic_inc(&nd->warns);
	nd->powered = false;
	spin_unlock_irqrestore(&nd->lock, flags);
	return 0;
}

static int null2d_runtime_resume(struct device *dev)
{
	struct null2d *nd = dev_get_drvdata(dev);
	struct twod_bw_bucket *poke = READ_ONCE(nd->resume_poke);
	unsigned long flags;
	int ret = 0;

	if (poke) {
		/* a bucket going inactive queues sched_work on its engines */
		twod_bw_bucket_set_active(poke, false, 1000000U);
		msleep(20);		/* the work runs here, the block still off */
		atomic_inc(&nd->resume_pokes);
	}
	spin_lock_irqsave(&nd->lock, flags);
	if (null2d_fault_take(nd, NULL2D_F_RESUME)) {
		atomic_inc(&nd->resume_fails);
		ret = -EIO;
	} else {
		atomic_inc(&nd->resumes);
		nd->powered = true;
	}
	spin_unlock_irqrestore(&nd->lock, flags);
	return ret;
}

static int null2d_state_show(struct seq_file *m, void *unused)
{
	struct null2d *nd = m->private;
	unsigned long flags;

	spin_lock_irqsave(&nd->lock, flags);
	seq_printf(m, "depth %u powered %d gate_refs %d busy %d stuck %d done_count %u\n",
		   nd->depth, nd->powered, nd->gate_refs, nd->busy, nd->stuck,
		   nd->done_count);
	spin_unlock_irqrestore(&nd->lock, flags);
	seq_printf(m, "warns %d kicks %d kicks_gated %d completions %d dropped %d\n",
		   atomic_read(&nd->warns), atomic_read(&nd->kicks),
		   atomic_read(&nd->kicks_gated), atomic_read(&nd->completions),
		   atomic_read(&nd->dropped));
	seq_printf(m, "resets %d resumes %d resume_fails %d ungate_fails %d\n",
		   atomic_read(&nd->resets), atomic_read(&nd->resumes),
		   atomic_read(&nd->resume_fails), atomic_read(&nd->ungate_fails));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(null2d_state);

static void null2d_stop(void *data)
{
	struct null2d *nd = data;

	mutex_lock(&null2d_list_lock);
	list_del(&nd->node);
	mutex_unlock(&null2d_list_lock);
	debugfs_remove_recursive(nd->dir);
	hrtimer_cancel(&nd->timer);
}

static void null2d_free_fwnode(void *data)
{
	irq_domain_free_fwnode(data);
}

static int null2d_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fwnode_handle *fwnode;
	struct irq_domain *domain;
	struct null2d *nd;
	u32 depth = 1, ring_depth = 0;
	int i, ret;

	nd = devm_kzalloc(dev, sizeof(*nd), GFP_KERNEL);
	if (!nd)
		return -ENOMEM;
	nd->dev = dev;
	spin_lock_init(&nd->lock);
	hrtimer_setup(&nd->timer, null2d_timer_fn, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	of_property_read_u32(dev->of_node, "chain-depth", &depth);
	of_property_read_u32(dev->of_node, "ring-depth", &ring_depth);
	nd->depth = max(depth, 1u);
	nd->ring_depth = ring_depth;

	nd->ops.job_priv_size = sizeof(u32);	/* the kick the job went in */
	nd->ops.reset = null2d_reset;
	nd->ops.retire = null2d_retire;
	nd->ops.load_table = null2d_load_table;
	nd->ops.prime_state = null2d_prime_state;
	nd->ops.release_job = null2d_release_job;
	nd->ops.validate = null2d_validate;
	if (nd->ring_depth) {
		nd->ops.ring_depth = nd->ring_depth;
		nd->ops.ring_send = null2d_ring_send;
		nd->ops.ring_progress = null2d_ring_progress;
	} else if (nd->depth > 1) {
		nd->ops.chain_depth = nd->depth;
		nd->ops.precommit_at = null2d_precommit_at;
		nd->ops.kick_chain = null2d_kick_chain;
		nd->ops.chain_progress = null2d_chain_progress;
	} else {
		nd->ops.precommit = null2d_precommit;
		nd->ops.commit = null2d_commit;
		nd->ops.kick = null2d_kick;
		nd->ops.split = null2d_split;
	}
	platform_set_drvdata(pdev, nd);

	nd->dir = debugfs_create_dir(dev_name(dev), null2d_debugfs);
	for (i = 0; i < NULL2D_NR_FAULTS; i++)
		debugfs_create_u32(null2d_fault_names[i], 0600, nd->dir, &nd->fault[i]);
	debugfs_create_file("state", 0400, nd->dir, nd, &null2d_state_fops);
	mutex_lock(&null2d_list_lock);
	list_add_tail(&nd->node, &null2d_engines);
	mutex_unlock(&null2d_list_lock);
	/* first, so it runs last: after the engine's shutdown and runtime PM's disable */
	ret = devm_add_action_or_reset(dev, null2d_stop, nd);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, autosuspend_ms);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	nd->eng = devm_twod_engine_create(dev, dev_name(dev), &nd->ops, nd);
	if (IS_ERR(nd->eng))
		return PTR_ERR(nd->eng);

	/* the engine's interrupt: one irq_sim line, threaded handler */
	fwnode = irq_domain_alloc_named_fwnode(dev_name(dev));
	if (!fwnode)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, null2d_free_fwnode, fwnode);
	if (ret)
		return ret;
	domain = devm_irq_domain_create_sim(dev, fwnode, 1);
	if (IS_ERR(domain))
		return PTR_ERR(domain);
	nd->virq = irq_create_mapping(domain, 0);
	if (!nd->virq)
		return -ENXIO;
	ret = devm_request_threaded_irq(dev, nd->virq, NULL, null2d_irq_thread,
					IRQF_ONESHOT, dev_name(dev), nd);
	if (ret)
		return ret;
	twod_engine_set_irq(nd->eng, nd->virq);
	twod_engine_add_client(nd->eng, "drm");
	twod_engine_publish(nd->eng);
	dev_info(dev, "null2d engine, %s class, depth %u\n",
		 nd->depth > 1 ? "atomic-chain" : "atomic-slot", nd->depth);
	return 0;
}

/* System sleep: the core drains the engine and powers it down */
static int null2d_suspend(struct device *dev)
{
	struct null2d *nd = dev_get_drvdata(dev);

	return twod_engine_suspend(nd->eng);
}

static int null2d_resume(struct device *dev)
{
	struct null2d *nd = dev_get_drvdata(dev);

	return twod_engine_resume(nd->eng);
}

static const struct dev_pm_ops null2d_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(null2d_suspend, null2d_resume)
	RUNTIME_PM_OPS(null2d_runtime_suspend, null2d_runtime_resume, NULL)
};

static const struct of_device_id null2d_of_match[] = {
	{ .compatible = "libre,twod-null" },
	{ }
};
MODULE_DEVICE_TABLE(of, null2d_of_match);

static struct platform_driver null2d_driver = {
	.probe = null2d_probe,
	.driver = {
		.name = "null2d",
		.of_match_table = null2d_of_match,
		.pm = pm_ptr(&null2d_pm_ops),
	},
};

/* --- the in-kernel test caller ------------------------------------------- */

#define NULL2D_TEST_CREDITS	8
#define NULL2D_FAULT_TIMEOUT_MS	50	/* the watchdog of a fault arm's jobs */
#define NULL2D_MAX_JOBS		100

struct null2d_client {
	struct device *dev;
	struct twod_kclient *kc;
	struct list_head node;		/* in null2d_clients */
};

/* One queue's view of its jobs' ends, from their done hook */
struct null2d_rec {
	spinlock_t lock;
	u64 last_seqno;
	unsigned int ends;
	unsigned int order_violations;	/* a fence signalled out of seqno order */
};

struct null2d_tjob {
	struct twod_job *job;
	int submit_ret;
	int status;			/* the fence's error; 1 if never signalled */
};

/* One arm on one engine */
struct null2d_arm {
	const char *name;
	struct null2d_client *cl;
	struct twod_engine *eng;
	struct null2d *nd;
	struct null2d_rec rec_a, rec_b;
	unsigned int stranded;
	unsigned int refs_held;		/* ended jobs something besides the arm still holds */
	bool taint_before;
	struct null2d_tjob t[NULL2D_MAX_JOBS];
	unsigned int n;
};

static void null2d_rec_init(struct null2d_rec *rec)
{
	spin_lock_init(&rec->lock);
	rec->last_seqno = 0;
	rec->ends = 0;
	rec->order_violations = 0;
}

/* The job's fence (K9 moves it out of the job: this is the one line that changes) */
static struct dma_fence *null2d_fence(struct twod_job *job)
{
	return job->fence;
}

/* The fence callback: atomic context, under the fence lock */
static void null2d_test_done(struct twod_job *job, int status)
{
	struct null2d_rec *rec = job->client;
	unsigned long flags;

	spin_lock_irqsave(&rec->lock, flags);
	if (null2d_fence(job)->seqno <= rec->last_seqno)
		rec->order_violations++;
	rec->last_seqno = null2d_fence(job)->seqno;
	rec->ends++;
	spin_unlock_irqrestore(&rec->lock, flags);
}

/* Submit one job on the client's queue (@q NULL) or on @q; its end is collected later */
static void null2d_submit(struct null2d_arm *a, struct twod_queue *q,
			  struct null2d_rec *rec, unsigned int timeout_ms)
{
	struct null2d_tjob *t = &a->t[a->n++];
	struct twod_job *job;
	unsigned int tries = 0;
	int ret;

	job = q ? twod_job_alloc(q, sizeof(u32), GFP_KERNEL) :
		  twod_kclient_job_alloc(a->cl->kc, GFP_KERNEL);
	t->job = job;
	if (!job) {
		t->submit_ret = -ENOMEM;
		return;
	}
	job->done = null2d_test_done;
	job->client = rec;
	job->timeout_ms = timeout_ms;
	/* every credit in use: -EAGAIN, the job untouched, to submit again */
	while ((ret = twod_job_submit_nowait(job)) == -EAGAIN && tries++ < 20000)
		usleep_range(200, 400);
	t->submit_ret = ret;
}

static void null2d_collect(struct null2d_arm *a)
{
	unsigned int i;
	long r;
	int st;

	for (i = 0; i < a->n; i++) {
		struct null2d_tjob *t = &a->t[i];

		if (!t->job) {
			t->status = t->submit_ret;
			continue;
		}
		r = dma_fence_wait_timeout(null2d_fence(t->job), false, msecs_to_jiffies(5000));
		st = dma_fence_get_status(null2d_fence(t->job));
		if (r <= 0 || st == 0) {
			a->stranded++;
			t->status = 1;
		} else {
			t->status = st < 0 ? st : 0;
		}
		/*
		 * An ended job is the arm's alone once its ender has dropped the
		 * engine's reference; the ender runs just after the signal, so
		 * give it a moment. A count still above one is a reference
		 * nobody will drop, or the leaked list's (k5).
		 */
		if (r > 0 && st != 0) {
			int tries;

			for (tries = 0; tries < 100 && kref_read(&t->job->ref) > 1; tries++)
				usleep_range(500, 1000);
			if (kref_read(&t->job->ref) > 1)
				a->refs_held++;
		}
		twod_job_put(t->job);
		t->job = NULL;
	}
}

static void null2d_arm_begin(struct null2d_arm *a, const char *name)
{
	struct null2d *nd = a->nd;
	unsigned long flags;
	int i;

	a->name = name;
	a->n = 0;
	a->stranded = 0;
	a->refs_held = 0;
	null2d_rec_init(&a->rec_a);
	null2d_rec_init(&a->rec_b);
	spin_lock_irqsave(&nd->lock, flags);
	for (i = 0; i < NULL2D_NR_FAULTS; i++)
		nd->fault[i] = 0;
	nd->seq_n = 0;
	nd->seq_i = 0;
	nd->reset_ms = 0;
	nd->irq_delay_ms = 0;
	nd->ring_step = false;
	nd->ring_send_ms = 0;
	spin_unlock_irqrestore(&nd->lock, flags);
	atomic_set(&nd->kicks_in_reset, 0);
	atomic_set(&nd->ended_busy, 0);
	atomic_set(&nd->warns, 0);
	atomic_set(&nd->kicks, 0);
	atomic_set(&nd->kicks_gated, 0);
	atomic_set(&nd->completions, 0);
	atomic_set(&nd->dropped, 0);
	atomic_set(&nd->resets, 0);
	atomic_set(&nd->resumes, 0);
	atomic_set(&nd->resume_fails, 0);
	atomic_set(&nd->ungate_fails, 0);
	a->taint_before = test_taint(TAINT_WARN);
}

static void null2d_set_fault(struct null2d *nd, enum null2d_fault f, u32 v)
{
	unsigned long flags;

	spin_lock_irqsave(&nd->lock, flags);
	nd->fault[f] = v;
	spin_unlock_irqrestore(&nd->lock, flags);
}

static void null2d_clear_faults(struct null2d *nd)
{
	int i;

	for (i = 0; i < NULL2D_NR_FAULTS; i++)
		null2d_set_fault(nd, i, 0);
}

/* "got=[s0,s1,...]" for up to 8 jobs, else a count of each outcome */
static void null2d_fmt_got(struct null2d_arm *a, char *buf, size_t len)
{
	unsigned int i, ok = 0, err = 0;
	size_t o = 0;
	int first_err = 0;

	if (a->n <= 8) {
		o += scnprintf(buf + o, len - o, "[");
		for (i = 0; i < a->n; i++)
			o += scnprintf(buf + o, len - o, "%s%d", i ? "," : "", a->t[i].status);
		scnprintf(buf + o, len - o, "]");
		return;
	}
	for (i = 0; i < a->n; i++) {
		if (a->t[i].status == 0) {
			ok++;
		} else {
			if (!err)
				first_err = a->t[i].status;
			err++;
		}
	}
	scnprintf(buf, len, "ok=%u/err=%u(first %d)", ok, err, first_err);
}

static void null2d_report(struct null2d_arm *a, const char *expected, const char *verdict)
{
	struct null2d *nd = a->nd;
	char got[128];

	null2d_fmt_got(a, got, sizeof(got));
	pr_info("null2d: RESULT %s engine=%s class=%s%u got=%s expected=%s verdict=%s kicks=%d gated_kicks=%d resets=%d resume_fails=%d ungate_fails=%d dropped=%d wiped=%d ended_busy=%d warns=%d order_violations=%u stranded=%u debug_locks=%d taint_warn=%d->%d raised=%d\n",
		a->name, dev_name(nd->dev),
		nd->ring_depth ? "ring" : (nd->depth > 1 ? "chain" : "atomic"),
		nd->ring_depth ? nd->ring_depth : nd->depth,
		got, expected, verdict, atomic_read(&nd->kicks),
		atomic_read(&nd->kicks_gated), atomic_read(&nd->resets),
		atomic_read(&nd->resume_fails), atomic_read(&nd->ungate_fails),
		atomic_read(&nd->dropped), atomic_read(&nd->kicks_in_reset),
		atomic_read(&nd->ended_busy), atomic_read(&nd->warns),
		a->rec_a.order_violations + a->rec_b.order_violations, a->stranded,
		debug_locks, a->taint_before, test_taint(TAINT_WARN),
		atomic_read(&nd->completions));
}

static bool null2d_clean(struct null2d_arm *a)
{
	return !a->stranded && !a->rec_a.order_violations && !a->rec_b.order_violations &&
	       !atomic_read(&a->nd->warns) && !atomic_read(&a->nd->ended_busy) && debug_locks;
}

/* Make sure the engine is runtime-suspended, so the next job resumes it */
static int null2d_force_suspend(struct null2d *nd)
{
	int i;

	for (i = 0; i < 100; i++) {
		pm_runtime_barrier(nd->dev);
		if (pm_runtime_suspended(nd->dev))
			return 0;
		pm_runtime_suspend(nd->dev);
		msleep(20);
	}
	return -EBUSY;
}

/* Clear a failed runtime resume's error, so the device resumes again */
static void null2d_pm_recover(struct null2d *nd)
{
	pm_runtime_disable(nd->dev);
	pm_runtime_set_suspended(nd->dev);
	pm_runtime_enable(nd->dev);
}

/* (plain) 100 jobs complete, each with status 0 */
static void null2d_arm_normal(struct null2d_arm *a)
{
	unsigned int i;
	bool ok;

	null2d_arm_begin(a, "normal");
	for (i = 0; i < NULL2D_MAX_JOBS; i++)
		null2d_submit(a, NULL, &a->rec_a, 0);
	null2d_collect(a);
	ok = null2d_clean(a) && !atomic_read(&a->nd->resets);
	for (i = 0; i < a->n; i++)
		ok &= a->t[i].submit_ret == 0 && a->t[i].status == 0;
	null2d_report(a, "ok=100/err=0", ok ? "PASS" : "FAIL");
}

/*
 * (plain) The first job's completion edge is lost with the status idle:
 * the watchdog fires, resets, and the next jobs complete.
 */
static void null2d_arm_lost(struct null2d_arm *a)
{
	bool ok;

	null2d_arm_begin(a, "lost_irq");
	null2d_set_fault(a->nd, NULL2D_F_DROP, 1);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_collect(a);
	ok = null2d_clean(a) && atomic_read(&a->nd->resets) == 1 &&
	     atomic_read(&a->nd->dropped) == 1 && !a->t[1].status && !a->t[2].status;
	null2d_report(a, "[timeout-or-retired,0,0]+1reset", ok ? "PASS" : "FAIL");
}

/* (plain) The first job hangs the engine: timeout, reset, the next jobs complete */
static void null2d_arm_hang(struct null2d_arm *a)
{
	bool ok;

	null2d_arm_begin(a, "hang");
	null2d_set_fault(a->nd, NULL2D_F_HANG, 1);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_collect(a);
	if (a->nd->ring_depth) {
		ok = null2d_clean(a) && atomic_read(&a->nd->resets) == 1 &&
		     a->t[0].status == -ETIMEDOUT &&
		     (a->t[1].status == -ECANCELED || a->t[1].status == 0) &&
		     (a->t[2].status == -ECANCELED || a->t[2].status == 0);
		null2d_report(a, "[-110,-125|0,-125|0]+1reset", ok ? "PASS" : "FAIL");
	} else {
		ok = null2d_clean(a) && atomic_read(&a->nd->resets) == 1 &&
		     a->t[0].status == -ETIMEDOUT && !a->t[1].status && !a->t[2].status;
		null2d_report(a, "[-110,0,0]+1reset", ok ? "PASS" : "FAIL");
	}
}

/*
 * F5: the first job is
 * never started and the engine reads idle at the timer. The design ends it
 * -EIO, cause unknown, never success.
 */
static void null2d_arm_f5(struct null2d_arm *a)
{
	const char *verdict;

	null2d_arm_begin(a, "f5_never_started");
	null2d_set_fault(a->nd, NULL2D_F_NOSTART, 1);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_collect(a);
	if (!null2d_clean(a) || a->t[1].status || a->t[2].status)
		verdict = "FAIL";
	else if (a->t[0].status == -EIO)
		verdict = "MATCH";
	else if (a->t[0].status < 0)
		verdict = "DIFF(never-0-holds,errno-differs)";
	else
		verdict = "DIFF(reported-success)";
	null2d_report(a, "[-5,0,0]", verdict);
}

/*
 * F12: the clock enable fails; no kick, and the
 * ready jobs fail as a failed resume fails them: each queue's first failed
 * job -EIO, the later ones of a sticky-error queue -ECANCELED. Two queues,
 * neither sticky, A (the client's) and B,
 * submit A1 B1 A2 B2. @resume: the clock enable is runtime_resume's (where
 * the landed backends enable their clocks); else the gate clock's at
 * precommit, the backend's only fallible hook on the submit path.
 */
static void null2d_arm_f12(struct null2d_arm *a, bool resume)
{
	struct null2d *nd = a->nd;
	/*
	 * TEST adaptation: the core cancels a queue's later jobs only on a
	 * sticky-error queue (twod_queue_mark_errored_locked()), which the DRM
	 * queues are and these in-kernel ones are not. Each job here meets the
	 * failed clock itself and ends -EIO.
	 */
	static const int expect_gate[4] = { -EIO, -EIO, -EIO, -EIO };
	/*
	 * TEST adaptation: every resume of the landed core runs inside the
	 * submit, so the core gives each job -EREMOTEIO, never
	 * queued, and no queue is marked.
	 */
	static const int expect_resume[4] = { -EREMOTEIO, -EREMOTEIO, -EREMOTEIO, -EREMOTEIO };
	const int *expect = resume ? expect_resume : expect_gate;
	struct twod_queue *qb;
	const char *verdict = "MATCH";
	char exp[128];
	int i, rec;

	null2d_arm_begin(a, resume ? "f12_resume_clk_fail" : "f12_ungate_clk_fail");
	if (!resume && nd->depth > 1) {
		null2d_report(a, "n/a", "SKIP(chain-class-has-no-fallible-hook-before-the-kick)");
		return;
	}
	if (resume && null2d_force_suspend(nd)) {
		null2d_report(a, "n/a", "FAIL(engine-would-not-suspend)");
		return;
	}
	qb = twod_queue_create(a->eng, "null2d-test-b", NULL2D_TEST_CREDITS);
	if (IS_ERR(qb)) {
		null2d_report(a, "n/a", "FAIL(queue-b)");
		return;
	}
	null2d_set_fault(nd, resume ? NULL2D_F_RESUME : NULL2D_F_UNGATE, NULL2D_FOREVER);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);	/* A1 */
	null2d_submit(a, qb, &a->rec_b, NULL2D_FAULT_TIMEOUT_MS);	/* B1 */
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);	/* A2 */
	null2d_submit(a, qb, &a->rec_b, NULL2D_FAULT_TIMEOUT_MS);	/* B2 */
	null2d_collect(a);
	for (i = 0; i < 4; i++)
		if (a->t[i].status != expect[i] ||
		    (resume && a->t[i].submit_ret != -EREMOTEIO))
			verdict = "DIFF";
	if (atomic_read(&nd->kicks) || atomic_read(&nd->warns))
		verdict = "DIFF";
	if (a->stranded)
		verdict = "FAIL(stranded)";
	scnprintf(exp, sizeof(exp), "%s+0kicks+0warns;submit_rets=[%d,%d,%d,%d]",
		  resume ? "[A1=-121,B1=-121,A2=-121,B2=-121],submit=-121" :
			   "[A1=-5,B1=-5,A2=-5,B2=-5]",
		  a->t[0].submit_ret, a->t[1].submit_ret, a->t[2].submit_ret,
		  a->t[3].submit_ret);
	null2d_report(a, exp, verdict);

	/* recovery: the clock works again; one job on each queue completes */
	null2d_clear_faults(nd);
	if (resume) {
		msleep(50);	/* the chain class's busy period ends */
		null2d_pm_recover(nd);
	}
	a->n = 0;
	a->stranded = 0;
	null2d_submit(a, NULL, &a->rec_a, 0);
	null2d_submit(a, qb, &a->rec_b, 0);
	null2d_collect(a);
	twod_queue_destroy(qb);		/* returns only with B's credits balanced */
	rec = a->t[0].status || a->t[1].status || a->stranded;
	pr_info("null2d: RESULT %s_recovery engine=%s got=[%d,%d] expected=[0,0] verdict=%s queue_b_destroyed=1 debug_locks=%d\n",
		a->name, dev_name(nd->dev), a->t[0].status, a->t[1].status,
		rec ? "FAIL" : "PASS", debug_locks);
}

/*
 * The first job hangs and its reset fails (reset() is void, so the core
 * cannot know): the second job, innocent, meets a hung engine.
 */
static void null2d_arm_reset_fail(struct null2d_arm *a)
{
	null2d_arm_begin(a, "reset_fail");
	null2d_set_fault(a->nd, NULL2D_F_HANG, 1);
	null2d_set_fault(a->nd, NULL2D_F_RESET, 1);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_collect(a);
	null2d_report(a, "n/a(void-reset;F2-int-reset-not-merged)",
		      null2d_clean(a) ? "READING" : "FAIL");
}

/*
 * K2 (review row K2): the first job hangs; its timeout resets the engine,
 * and the reset takes reset_ms. A job submitted while it runs must wait for
 * it: a kick inside the reset is wiped (counted as wiped), and its job then
 * times out too. Atomic-slot engines are covered by the slot already.
 */
static void null2d_arm_k2(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	unsigned long flags;
	bool seen = false;
	unsigned int i;
	bool ok;

	null2d_arm_begin(a, "k2_submit_in_reset");
	spin_lock_irqsave(&nd->lock, flags);
	nd->reset_ms = 300;
	spin_unlock_irqrestore(&nd->lock, flags);
	null2d_set_fault(nd, NULL2D_F_HANG, 1);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	for (i = 0; i < 3000 && !seen; i++) {
		seen = READ_ONCE(nd->resetting);
		if (!seen)
			msleep(1);
	}
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_collect(a);
	ok = seen && null2d_clean(a) && atomic_read(&nd->resets) == 1 &&
	     !atomic_read(&nd->kicks_in_reset) && a->t[0].status == -ETIMEDOUT &&
	     !a->t[1].status && !a->t[2].status;
	null2d_report(a, seen ? "[-110,0,0]+1reset+0wiped" : "reset-window-not-seen",
		      ok ? "PASS" : "FAIL");
}

/*
 * K3 (review row K3): the first job runs 120 ms against a 50 ms watchdog, so
 * the timer fires and queues its work, which the core's
 * twod_timeout_debug_delay (set by the runner's init, 300 ms) holds. The job
 * then completes, the second starts (400 ms, 1000 ms watchdog), and the late
 * work must leave it alone: both succeed, no reset.
 */
static void null2d_arm_k3(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	unsigned long flags;
	bool ok;

	null2d_arm_begin(a, "k3_late_timeout");
	spin_lock_irqsave(&nd->lock, flags);
	nd->seq_us[0] = 120000;
	nd->seq_us[1] = 400000;
	nd->seq_n = 2;
	spin_unlock_irqrestore(&nd->lock, flags);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, 1000);
	null2d_collect(a);
	ok = null2d_clean(a) && !atomic_read(&nd->resets) &&
	     !a->t[0].status && !a->t[1].status;
	null2d_report(a, "[0,0]+0reset(timeout_debug_delay=300)", ok ? "PASS" : "FAIL");
}

/*
 * K4 (review row K4): the first job runs 300 ms; the second is refused by
 * validate while it runs. Its fence must not signal before the first's
 * (early=0 once the submit returns), and it still ends -EINVAL.
 */
static void null2d_arm_k4(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	unsigned long flags;
	bool early = false;
	bool ok;

	null2d_arm_begin(a, "k4_refusal_in_order");
	spin_lock_irqsave(&nd->lock, flags);
	nd->seq_us[0] = 300000;
	nd->seq_n = 1;
	spin_unlock_irqrestore(&nd->lock, flags);
	null2d_submit(a, NULL, &a->rec_a, 1000);
	null2d_set_fault(nd, NULL2D_F_VALIDATE, 1);
	null2d_submit(a, NULL, &a->rec_a, 1000);
	if (a->t[0].job && a->t[1].job)
		early = dma_fence_is_signaled(null2d_fence(a->t[1].job)) &&
			!dma_fence_is_signaled(null2d_fence(a->t[0].job));
	null2d_collect(a);
	ok = null2d_clean(a) && !early && !a->t[0].submit_ret &&
	     a->t[1].submit_ret == -EINVAL && !a->t[0].status && a->t[1].status == -EINVAL;
	pr_info("null2d: RESULT k4_refusal_early engine=%s early=%d submit_rets=[%d,%d]\n",
		dev_name(nd->dev), early, a->t[0].submit_ret, a->t[1].submit_ret);
	null2d_report(a, "[0,-22]+early0", ok ? "PASS" : "FAIL");
}

/*
 * X4 (review row X4, K11): the first job (100 us) completes at once, but its
 * handler reads the status and is then preempted 600 ms. Its 50 ms watchdog
 * fires (the work held 300 ms by the runner's knob), times the job out and
 * resets; the second job (400 ms) starts after the reset. The late handler
 * must not end that second job while it runs (ended_busy=0): the core's
 * disable_irq() before reset() waits for it.
 */
static void null2d_arm_x4(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	bool chain = nd->depth > 1;
	unsigned long flags;
	bool ok;

	null2d_arm_begin(a, "x4_late_handler");
	spin_lock_irqsave(&nd->lock, flags);
	nd->irq_delay_ms = 600;
	nd->seq_us[0] = 100;
	nd->seq_us[1] = 400000;
	nd->seq_n = 2;
	spin_unlock_irqrestore(&nd->lock, flags);
	null2d_submit(a, NULL, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, NULL, &a->rec_a, 2000);
	null2d_collect(a);
	/* the timed-out job: atomic ends it -110; a chain counts it finished by its progress */
	ok = null2d_clean(a) && atomic_read(&nd->resets) == 1 &&
	     a->t[0].status == (chain ? 0 : -ETIMEDOUT) && !a->t[1].status;
	null2d_report(a, chain ? "[0,0]+1reset+ended_busy0" : "[-110,0]+1reset+ended_busy0",
		      ok ? "PASS" : "FAIL");
}

#define NULL2D_K9_JOBS	4

static atomic_t null2d_k9_unpinned;

/* a K9 surface's release (the core's work, process context) */
static void null2d_k9_unpin(void *pin)
{
	atomic_inc(&null2d_k9_unpinned);
}

/*
 * K9 (review row K9): a fence kept past its job -- in a dma_resv, in a
 * sync_file -- must not keep the job's surfaces. Four jobs of one surface
 * each; the arm keeps a reference on each fence and drops its job reference
 * at submit, waits for the fences, and 500 ms later, the fences still held,
 * counts the surfaces unpinned (held). Once the fences go every surface must
 * be unpinned (after). A fence of its own: held=4; a fence that is the job:
 * held=0.
 */
static void null2d_arm_k9(struct null2d_arm *a)
{
	struct dma_fence *f[NULL2D_K9_JOBS] = {};
	struct null2d *nd = a->nd;
	int held, after, i, ret, fails = 0;
	bool ok;

	null2d_arm_begin(a, "k9_fence_holds_no_surface");
	atomic_set(&null2d_k9_unpinned, 0);
	for (i = 0; i < NULL2D_K9_JOBS; i++) {
		struct twod_surface *s;
		struct twod_job *job;
		unsigned int tries = 0;

		job = twod_kclient_job_alloc(a->cl->kc, GFP_KERNEL);
		s = twod_surface_create(a->eng, 0x100000 + 0x1000 * i, 0x1000,
					null2d_k9_unpin, NULL, GFP_KERNEL);
		if (!job || !s) {
			twod_surface_put(s);
			twod_job_put(job);
			fails++;
			break;
		}
		job->done = null2d_test_done;
		job->client = &a->rec_a;
		job->timeout_ms = 1000;
		twod_job_set_surface(job, 0, s);
		twod_surface_put(s);		/* the job holds it now */
		f[i] = dma_fence_get(null2d_fence(job));
		while ((ret = twod_job_submit_nowait(job)) == -EAGAIN && tries++ < 20000)
			usleep_range(200, 400);
		if (ret)
			fails++;
		twod_job_put(job);		/* the arm keeps only the fence */
	}
	for (i = 0; i < NULL2D_K9_JOBS; i++)
		if (f[i] && dma_fence_wait_timeout(f[i], false, msecs_to_jiffies(5000)) <= 0)
			a->stranded++;
	msleep(500);
	held = atomic_read(&null2d_k9_unpinned);
	for (i = 0; i < NULL2D_K9_JOBS; i++)
		dma_fence_put(f[i]);
	for (i = 0; i < 200 && atomic_read(&null2d_k9_unpinned) < NULL2D_K9_JOBS; i++)
		msleep(10);
	after = atomic_read(&null2d_k9_unpinned);
	ok = null2d_clean(a) && !fails && held == NULL2D_K9_JOBS && after == NULL2D_K9_JOBS;
	pr_info("null2d: RESULT k9_unpinned engine=%s held=%d after=%d fails=%d\n",
		dev_name(nd->dev), held, after, fails);
	null2d_report(a, "held4+after4", ok ? "PASS" : "FAIL");
}

static atomic_t null2d_k63_hook;

static void null2d_k63_done(struct twod_job *job, int status)
{
	atomic_inc(&null2d_k63_hook);
}

/*
 * K63 (review row K63): a job's end returns its credit, then signals. The
 * core's TEST knob holds the end 100 ms between those two steps. (A) On a
 * one-credit queue a job is waited for, and the next is submitted no-wait the
 * moment its fence signals: credit first, it is taken (0); signal first, it is
 * refused -EAGAIN. Three rounds. (B) A one-credit queue is destroyed while its
 * one job runs: the destroy must not return before that job's done hook has
 * run (hook=1), whichever the order -- with the credit first only because the
 * destroy waits for the last signal too. Atomic-slot engines: the knob sits in
 * their end.
 */
static void null2d_arm_k63(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	int eagain = 0, other = 0, hook = -1, i, ret;
	struct twod_queue *q, *qd;
	struct twod_job *j;
	bool ok;

	null2d_arm_begin(a, "k63_credit_before_signal");
	if (nd->depth > 1) {
		null2d_report(a, "n/a", "SKIP(the-knob-is-in-the-atomic-slot-end)");
		return;
	}
	q = twod_queue_create(a->eng, "null2d-k63", 1);
	qd = twod_queue_create(a->eng, "null2d-k63-d", 1);
	if (IS_ERR(q) || IS_ERR(qd)) {
		if (!IS_ERR(q))
			twod_queue_destroy(q);
		if (!IS_ERR(qd))
			twod_queue_destroy(qd);
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	twod_test_set_end_delay(100);
	for (i = 0; i < 3; i++) {
		struct twod_job *j1, *j2;

		j1 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
		j2 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
		if (!j1 || !j2) {
			twod_job_put(j1);
			twod_job_put(j2);
			other++;
			break;
		}
		j1->timeout_ms = 2000;
		j2->timeout_ms = 2000;
		ret = twod_job_submit_nowait(j1);
		if (ret)
			other++;
		else if (dma_fence_wait_timeout(null2d_fence(j1), false,
						msecs_to_jiffies(5000)) <= 0)
			a->stranded++;
		/* at once: inside the knob's hold when the signal comes first */
		ret = twod_job_submit_nowait(j2);
		if (ret == -EAGAIN)
			eagain++;
		else if (ret)
			other++;
		else if (dma_fence_wait_timeout(null2d_fence(j2), false,
						msecs_to_jiffies(5000)) <= 0)
			a->stranded++;
		twod_job_put(j1);
		twod_job_put(j2);	/* a refused one was left untouched */
		msleep(300);		/* every hold over: the next round starts clean */
	}

	atomic_set(&null2d_k63_hook, 0);
	j = twod_job_alloc(qd, sizeof(u32), GFP_KERNEL);
	if (j) {
		j->done = null2d_k63_done;
		j->timeout_ms = 2000;
		if (twod_job_submit_nowait(j))
			other++;
	} else {
		other++;
	}
	twod_queue_destroy(qd);
	hook = atomic_read(&null2d_k63_hook);
	twod_job_put(j);

	twod_test_set_end_delay(0);
	twod_queue_destroy(q);
	ok = null2d_clean(a) && !other && !eagain && hook == 1;
	pr_info("null2d: RESULT k63_rows engine=%s eagain=%d other=%d hook_at_destroy=%d\n",
		dev_name(nd->dev), eagain, other, hook);
	null2d_report(a, "eagain0+hook1", ok ? "PASS" : "FAIL");
}

/*
 * K5: a hung job whose reset fails leaves the engine dead with the job on the
 * core's leaked list. twod_queue_leaked() must say so for that job's queue,
 * and not for a queue that never submitted, nor for the first queue before
 * the failure. The engine stays dead until rebind, so this arm runs last.
 */
static void null2d_arm_k5(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *ql, *qc;
	bool before = true, leak = false, clean = true, ok;
	unsigned int i, on_engine;

	null2d_arm_begin(a, "k5_queue_leaked");
	ql = twod_queue_create(a->eng, "null2d-k5-leak", 1);
	qc = twod_queue_create(a->eng, "null2d-k5-clean", 1);
	if (IS_ERR(ql) || IS_ERR(qc)) {
		if (!IS_ERR(ql))
			twod_queue_destroy(ql);
		if (!IS_ERR(qc))
			twod_queue_destroy(qc);
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	before = twod_queue_leaked(ql);
	null2d_set_fault(nd, NULL2D_F_HANG, 1);
	null2d_set_fault(nd, NULL2D_F_RESET_ERR, 1);
	null2d_submit(a, ql, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	/*
	 * Six more behind it on the client's queue. Those the engine has not
	 * taken when it dies are ended from its pending lists, and must end
	 * with nothing but the arm's reference left; those it has taken go to
	 * the leaked list, which keeps one each.
	 */
	for (i = 0; i < 6; i++)
		null2d_submit(a, NULL, &a->rec_b, NULL2D_FAULT_TIMEOUT_MS);
	null2d_collect(a);
	/* a slot or chain engine starts nothing behind a running job; a ring sends as it comes */
	on_engine = nd->ring_depth ? min(7U, nd->ring_depth) : 1;
	leak = twod_queue_leaked(ql);
	clean = twod_queue_leaked(qc);
	twod_queue_destroy(qc);
	twod_queue_destroy(ql);
	ok = !before && leak && !clean && !a->stranded && a->refs_held == on_engine;
	pr_info("null2d: RESULT k5_rows engine=%s before=%d leaked_queue=%d clean_queue=%d status=%d refs_held=%u on_engine=%u\n",
		dev_name(nd->dev), before, leak, clean, a->t[0].status,
		a->refs_held, on_engine);
	null2d_report(a, "before0+leaked1+clean0+refs_held==on_engine", ok ? "PASS" : "FAIL");
}

static atomic_t null2d_s3a_idx;
static int null2d_s3a_order[3];

static void null2d_s3a_prio_done(struct twod_job *job, int status)
{
	int cls = (int)(unsigned long)job->client;
	int idx = atomic_fetch_inc(&null2d_s3a_idx);

	if (idx >= 0 && idx < 3)
		null2d_s3a_order[idx] = cls;
}

/*
 * Step 3a: verify twod_engine_caps() and strict 3-class dispatch priority
 * (GRANTED > INTERACTIVE > BULK) when queued behind a busy engine.
 */
static void null2d_arm_s3a_prio(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	const struct twod_caps *caps = twod_engine_caps(a->eng);
	struct twod_queue *qh, *qb, *qi, *qg;
	struct twod_job *jh, *jb, *ji, *jg;
	unsigned int saved_us = job_us;
	bool caps_ok, prio_ok, ok;

	null2d_arm_begin(a, "s3a_class_prio");
	caps_ok = caps && caps->quantum_us == 500 &&
		  caps->dispatch_class == (nd->depth > 1 ?
					   TWOD_DISPATCH_ATOMIC_CHAIN :
					   TWOD_DISPATCH_ATOMIC_SLOT);
	qh = twod_queue_create(a->eng, "null2d-s3a-hold", 1);
	qb = twod_queue_create(a->eng, "null2d-s3a-bulk", 1);
	qi = twod_queue_create(a->eng, "null2d-s3a-inter", 1);
	qg = twod_queue_create(a->eng, "null2d-s3a-grant", 1);
	if (IS_ERR(qh) || IS_ERR(qb) || IS_ERR(qi) || IS_ERR(qg)) {
		if (!IS_ERR(qh)) twod_queue_destroy(qh);
		if (!IS_ERR(qb)) twod_queue_destroy(qb);
		if (!IS_ERR(qi)) twod_queue_destroy(qi);
		if (!IS_ERR(qg)) twod_queue_destroy(qg);
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	twod_queue_set_class(qh, TWOD_CLASS_BULK);
	twod_queue_set_class(qb, TWOD_CLASS_BULK);
	twod_queue_set_class(qi, TWOD_CLASS_INTERACTIVE);
	twod_queue_set_class(qg, TWOD_CLASS_GRANTED);

	atomic_set(&null2d_s3a_idx, 0);
	null2d_s3a_order[0] = null2d_s3a_order[1] = null2d_s3a_order[2] = -1;
	job_us = 20000;

	jh = twod_job_alloc(qh, sizeof(u32), GFP_KERNEL);
	jb = twod_job_alloc(qb, sizeof(u32), GFP_KERNEL);
	ji = twod_job_alloc(qi, sizeof(u32), GFP_KERNEL);
	jg = twod_job_alloc(qg, sizeof(u32), GFP_KERNEL);
	if (jh && jb && ji && jg) {
		jb->done = null2d_s3a_prio_done;
		jb->client = (void *)(unsigned long)TWOD_CLASS_BULK;
		ji->done = null2d_s3a_prio_done;
		ji->client = (void *)(unsigned long)TWOD_CLASS_INTERACTIVE;
		jg->done = null2d_s3a_prio_done;
		jg->client = (void *)(unsigned long)TWOD_CLASS_GRANTED;

		twod_job_submit(jh);
		/* submit in reverse priority order while jh holds the engine */
		twod_job_submit(jb);
		twod_job_submit(ji);
		twod_job_submit(jg);

		dma_fence_wait_timeout(jh->fence, false, msecs_to_jiffies(2000));
		dma_fence_wait_timeout(jg->fence, false, msecs_to_jiffies(2000));
		dma_fence_wait_timeout(ji->fence, false, msecs_to_jiffies(2000));
		dma_fence_wait_timeout(jb->fence, false, msecs_to_jiffies(2000));
	}
	twod_job_put(jh);
	twod_job_put(jb);
	twod_job_put(ji);
	twod_job_put(jg);
	job_us = saved_us;

	twod_queue_destroy(qg);
	twod_queue_destroy(qi);
	twod_queue_destroy(qb);
	twod_queue_destroy(qh);

	prio_ok = null2d_s3a_order[0] == TWOD_CLASS_GRANTED &&
		  null2d_s3a_order[1] == TWOD_CLASS_INTERACTIVE &&
		  null2d_s3a_order[2] == TWOD_CLASS_BULK;
	ok = null2d_clean(a) && caps_ok && prio_ok;
	pr_info("null2d: RESULT s3a_prio_rows engine=%s caps_ok=%d order=[%d,%d,%d]\n",
		dev_name(nd->dev), caps_ok,
		null2d_s3a_order[0], null2d_s3a_order[1], null2d_s3a_order[2]);
	null2d_report(a, "caps1+order[0,1,2]", ok ? "PASS" : "FAIL");
}

/*
 * Step 3a: sticky error epoch on a queue -- a hung job fails with -ETIMEDOUT,
 * queued jobs behind it cancel with -ECANCELED, a new submit while errored
 * returns -EIO, twod_queue_ack_error() clears ERRORED, and a post-ack submit
 * succeeds.
 */
static void null2d_arm_s3a_sticky(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *q;
	struct twod_job *j_err, *j_ok;
	int err_ret = 0, ack_ret = -1, ok_ret = -1, ok_status = -1;
	bool ok;

	null2d_arm_begin(a, "s3a_sticky_error");
	q = twod_queue_create(a->eng, "null2d-s3a-sticky", 4);
	if (IS_ERR(q)) {
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	twod_queue_set_sticky_error(q, true);
	null2d_set_fault(nd, NULL2D_F_HANG, 1);
	null2d_submit(a, q, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, q, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_submit(a, q, &a->rec_a, NULL2D_FAULT_TIMEOUT_MS);
	null2d_collect(a);

	j_err = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	if (j_err) {
		err_ret = twod_job_submit_nowait(j_err);
		twod_job_put(j_err);
	}
	ack_ret = twod_queue_ack_error(q);

	j_ok = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	if (j_ok) {
		ok_ret = twod_job_submit_nowait(j_ok);
		if (!ok_ret) {
			dma_fence_wait_timeout(j_ok->fence, false,
					       msecs_to_jiffies(2000));
			ok_status = j_ok->fence->error;
		}
		twod_job_put(j_ok);
	}

	twod_queue_destroy(q);
	ok = null2d_clean(a) && a->n == 3 &&
	     a->t[0].status == -ETIMEDOUT &&
	     a->t[1].status == -ECANCELED &&
	     a->t[2].status == -ECANCELED &&
	     err_ret == -EIO && ack_ret == 0 && ok_ret == 0 && ok_status == 0;
	pr_info("null2d: RESULT s3a_sticky_rows engine=%s statuses=[%d,%d,%d] err_ret=%d ack=%d post_ack=%d/%d\n",
		dev_name(nd->dev), a->t[0].status, a->t[1].status, a->t[2].status,
		err_ret, ack_ret, ok_ret, ok_status);
	null2d_report(a, "[-110,-125,-125]+eio-5+ack0+ok0", ok ? "PASS" : "FAIL");
}

static atomic_t null2d_s3b_idx;
static int null2d_s3b_order[2];

static void null2d_s3b_win_done(struct twod_job *job, int status)
{
	int cls = (int)(unsigned long)job->client;
	int idx = atomic_fetch_inc(&null2d_s3b_idx);

	if (idx >= 0 && idx < 2)
		null2d_s3b_order[idx] = cls;
}

/*
 * Step 3b: granted reservation window -- (1) bulk job whose estimate crosses
 * the early edge is held while a granted job bypasses and completes first;
 * (2) with no granted arrival, window_hold_timer wakes and dispatches the held
 * bulk job once the window closes.
 */
static void null2d_arm_s3b_window(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *qb, *qg;
	struct twod_job *jb, *jg, *jb2;
	bool held_before_grant = false, part1_ok = false, part2_ok = false, ok;
	ktime_t now, t0;
	s64 hold_ms = 0;

	null2d_arm_begin(a, "s3b_window");
	qb = twod_queue_create(a->eng, "null2d-s3b-bulk", 2);
	qg = twod_queue_create(a->eng, "null2d-s3b-grant", 2);
	if (IS_ERR(qb) || IS_ERR(qg)) {
		if (!IS_ERR(qb)) twod_queue_destroy(qb);
		if (!IS_ERR(qg)) twod_queue_destroy(qg);
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	twod_queue_set_class(qb, TWOD_CLASS_BULK);
	twod_queue_set_class(qg, TWOD_CLASS_GRANTED);

	/* Part 1: bulk held before early edge, granted bypasses and finishes first */
	atomic_set(&null2d_s3b_idx, 0);
	null2d_s3b_order[0] = null2d_s3b_order[1] = -1;
	now = ktime_get_mono_fast_ns();
	twod_engine_window_arm(a->eng, now + 20 * NSEC_PER_MSEC, 0,
			       15 * NSEC_PER_MSEC);

	jb = twod_job_alloc(qb, sizeof(u32), GFP_KERNEL);
	jg = twod_job_alloc(qg, sizeof(u32), GFP_KERNEL);
	if (jb && jg) {
		jb->estimate_us = 12000;
		jb->done = null2d_s3b_win_done;
		jb->client = (void *)(unsigned long)TWOD_CLASS_BULK;
		jg->estimate_us = 100;
		jg->done = null2d_s3b_win_done;
		jg->client = (void *)(unsigned long)TWOD_CLASS_GRANTED;

		twod_job_submit(jb);
		usleep_range(2000, 3000);
		held_before_grant = !dma_fence_is_signaled(jb->fence);
		twod_job_submit(jg);

		dma_fence_wait_timeout(jg->fence, false, msecs_to_jiffies(2000));
		dma_fence_wait_timeout(jb->fence, false, msecs_to_jiffies(2000));
		part1_ok = held_before_grant &&
			   null2d_s3b_order[0] == TWOD_CLASS_GRANTED &&
			   null2d_s3b_order[1] == TWOD_CLASS_BULK &&
			   !jb->fence->error && !jg->fence->error;
	}
	twod_job_put(jb);
	twod_job_put(jg);

	/* Part 2: hold-timer wakeup with no granted arrival */
	t0 = ktime_get_mono_fast_ns();
	twod_engine_window_arm(a->eng, t0 + 15 * NSEC_PER_MSEC, 0,
			       12 * NSEC_PER_MSEC);
	jb2 = twod_job_alloc(qb, sizeof(u32), GFP_KERNEL);
	if (jb2) {
		jb2->estimate_us = 12000;
		twod_job_submit(jb2);
		dma_fence_wait_timeout(jb2->fence, false, msecs_to_jiffies(2000));
		hold_ms = div_s64(ktime_get_mono_fast_ns() - t0, NSEC_PER_MSEC);
		part2_ok = !jb2->fence->error && hold_ms >= 10;
	}
	twod_job_put(jb2);
	twod_engine_window_disarm(a->eng);

	twod_queue_destroy(qg);
	twod_queue_destroy(qb);
	ok = null2d_clean(a) && part1_ok && part2_ok;
	pr_info("null2d: RESULT s3b_window_rows engine=%s held=%d order=[%d,%d] hold_ms=%lld\n",
		dev_name(nd->dev), held_before_grant,
		null2d_s3b_order[0], null2d_s3b_order[1], hold_ms);
	null2d_report(a, "held1+order[0,2]+hold>=10ms", ok ? "PASS" : "FAIL");
}

/*
 * Step 3b: single-balance SFQ bandwidth bucket -- 20% duty (200000 ppm) with
 * 5 ms capacity; a 5 ms job consumes 25 ms charge (-20 ms debt); a
 * refuse_over_budget submit returns -EBUSY (-16); a normal submit waits for
 * debt_timer refill and completes cleanly.
 */
static void null2d_arm_s3b_bucket(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_bw_bucket *b;
	struct twod_queue *q;
	struct twod_job *j1, *j2, *j3;
	int attach_ret, r1 = -1, r2 = 0, r3 = -1;
	int s1 = -1, s3 = -1;
	ktime_t t0;
	s64 refill_ms = 0;
	bool ok;

	null2d_arm_begin(a, "s3b_bucket");
	b = twod_bw_bucket_create(5ULL * NSEC_PER_MSEC);
	if (IS_ERR(b)) {
		null2d_report(a, "n/a", "FAIL(bucket)");
		return;
	}
	attach_ret = twod_bw_bucket_attach(a->eng, b);
	if (attach_ret) {
		twod_bw_bucket_destroy(b);
		null2d_report(a, "n/a", "FAIL(attach)");
		return;
	}
	twod_bw_bucket_set_active(b, true, 200000U);

	q = twod_queue_create(a->eng, "null2d-s3b-bw", 4);
	if (IS_ERR(q)) {
		twod_bw_bucket_detach(a->eng);
		twod_bw_bucket_destroy(b);
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}

	j1 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	j2 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	j3 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	if (j1 && j2 && j3) {
		j1->estimate_us = 5000;	/* 25 ms charge -> -20 ms debt */
		j2->estimate_us = 1000;
		j2->refuse_over_budget = true;
		j3->estimate_us = 1000;	/* 5 ms charge -> waits ~25 ms refill */

		t0 = ktime_get_mono_fast_ns();
		r1 = twod_job_submit(j1);
		r2 = twod_job_submit(j2);
		r3 = twod_job_submit(j3);

		dma_fence_wait_timeout(j1->fence, false, msecs_to_jiffies(2000));
		dma_fence_wait_timeout(j3->fence, false, msecs_to_jiffies(2000));
		refill_ms = div_s64(ktime_get_mono_fast_ns() - t0, NSEC_PER_MSEC);
		s1 = j1->fence->error;
		s3 = j3->fence->error;
	}
	twod_job_put(j1);
	twod_job_put(j2);
	twod_job_put(j3);
	twod_queue_destroy(q);
	twod_bw_bucket_set_active(b, false, 1000000U);
	twod_bw_bucket_detach(a->eng);
	twod_bw_bucket_destroy(b);

	ok = null2d_clean(a) && !r1 && !s1 && r2 == -EBUSY &&
	     !r3 && !s3 && refill_ms >= 15;
	pr_info("null2d: RESULT s3b_bucket_rows engine=%s r=[%d,%d,%d] s=[%d,%d] refill_ms=%lld\n",
		dev_name(nd->dev), r1, r2, r3, s1, s3, refill_ms);
	null2d_report(a, "r[0,-16,0]+s[0,0]+refill>=15ms", ok ? "PASS" : "FAIL");
}

/*
 * Step 3c: heavy-table LOADING -- 2 jobs on table 1 (1 load, 0 redundant),
 * then 1 job on table 2 (1 load) => total 2 loads, all 3 succeed.
 */
static void null2d_arm_s3c_loading(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *q;
	struct twod_job *j[3] = {};
	int i, loads;
	bool ok;

	null2d_arm_begin(a, "s3c_loading");
	atomic_set(&nd->table_loads, 0);
	q = twod_queue_create(a->eng, "null2d-s3c-load", 4);
	if (IS_ERR(q)) {
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	for (i = 0; i < 3; i++) {
		j[i] = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
		if (j[i]) {
			j[i]->table_id = (i < 2) ? 1 : 2;
			twod_job_submit(j[i]);
		}
	}
	for (i = 0; i < 3; i++)
		if (j[i])
			dma_fence_wait_timeout(j[i]->fence, false,
					       msecs_to_jiffies(2000));
	loads = atomic_read(&nd->table_loads);
	ok = null2d_clean(a) && loads == 2 &&
	     j[0] && !j[0]->fence->error &&
	     j[1] && !j[1]->fence->error &&
	     j[2] && !j[2]->fence->error &&
	     READ_ONCE(nd->loaded_table) == 2;
	for (i = 0; i < 3; i++)
		twod_job_put(j[i]);
	twod_queue_destroy(q);
	pr_info("null2d: RESULT s3c_loading_rows engine=%s loads=%d loaded=%llu\n",
		dev_name(nd->dev), loads, READ_ONCE(nd->loaded_table));
	null2d_report(a, "loads2+loaded2", ok ? "PASS" : "FAIL");
}

/*
 * Step 3c: state prime -- register a prime state on an idle engine, verify
 * all 3 chunks run via sched_work with lock dropped between chunks.
 */
static void null2d_arm_s3c_prime(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_state *st;
	u32 dummy = 0x12345678;
	int i, chunks;
	bool ok;

	null2d_arm_begin(a, "s3c_prime");
	atomic_set(&nd->prime_chunks, 0);
	st = twod_state_create(a->eng, &dummy, sizeof(dummy), GFP_KERNEL);
	if (IS_ERR(st)) {
		null2d_report(a, "n/a", "FAIL(state)");
		return;
	}
	twod_engine_set_prime_state(a->eng, st);
	for (i = 0; i < 100 && atomic_read(&nd->prime_chunks) < 3; i++)
		usleep_range(2000, 3000);
	chunks = atomic_read(&nd->prime_chunks);
	twod_engine_set_prime_state(a->eng, NULL);
	twod_state_put(st);
	ok = null2d_clean(a) && chunks == 3;
	pr_info("null2d: RESULT s3c_prime_rows engine=%s chunks=%d\n",
		dev_name(nd->dev), chunks);
	null2d_report(a, "chunks3", ok ? "PASS" : "FAIL");
}

/*
 * Step 3c: per-queue recycled job pool -- run 10 sequential jobs on a
 * 2-credit queue and verify steady-state pool hits >= 8.
 */
static void null2d_arm_s3c_pool(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *q;
	unsigned int i, hits;
	int errs = 0;
	bool ok;

	null2d_arm_begin(a, "s3c_pool");
	q = twod_queue_create(a->eng, "null2d-s3c-pool", 2);
	if (IS_ERR(q)) {
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	for (i = 0; i < 10; i++) {
		struct twod_job *j = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);

		if (!j) {
			errs++;
			break;
		}
		if (twod_job_submit(j))
			errs++;
		else {
			dma_fence_wait_timeout(j->fence, false,
					       msecs_to_jiffies(2000));
			if (j->fence->error)
				errs++;
		}
		twod_job_put(j);
	}
	hits = twod_queue_pool_hits(q);
	twod_queue_destroy(q);
	ok = null2d_clean(a) && !errs && hits >= 8;
	pr_info("null2d: RESULT s3c_pool_rows engine=%s hits=%u errs=%d\n",
		dev_name(nd->dev), hits, errs);
	null2d_report(a, "hits>=8+errs0", ok ? "PASS" : "FAIL");
}

static void null2d_arm_ring_dispatch(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *q;
	struct twod_job *jobs[6];
	int i, st[6], rec_st = -1, hang_st = -1, post_hang_st = -1;
	unsigned long flags;
	bool ok;

	null2d_arm_begin(a, "ring_dispatch");
	if (!nd->ring_depth) {
		null2d_report(a, "ring-only", "SKIP");
		return;
	}

	q = twod_queue_create(a->eng, "ring-test", 8);
	if (IS_ERR(q)) {
		null2d_report(a, "queue", "FAIL");
		return;
	}

	/* 1. 6-job concurrent burst on ring: all must succeed cleanly */
	for (i = 0; i < 6; i++) {
		jobs[i] = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
		jobs[i]->timeout_ms = 200;
		twod_job_submit(jobs[i]);
	}
	for (i = 0; i < 6; i++) {
		dma_fence_wait_timeout(jobs[i]->fence, false, msecs_to_jiffies(2000));
		st[i] = jobs[i]->fence->error;
		twod_job_put(jobs[i]);
	}
	ok = !st[0] && !st[1] && !st[2] && !st[3] && !st[4] && !st[5];

	/* 2. Mid-ring GCE error at seq + 2: prior succeeds, failing gets -EIO, recovery succeeds */
	spin_lock_irqsave(&nd->lock, flags);
	nd->ring_err_at_seq = nd->ring_sent_seq + 2;
	spin_unlock_irqrestore(&nd->lock, flags);
	for (i = 0; i < 3; i++) {
		jobs[i] = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
		jobs[i]->timeout_ms = 200;
		twod_job_submit(jobs[i]);
	}
	for (i = 0; i < 3; i++) {
		dma_fence_wait_timeout(jobs[i]->fence, false, msecs_to_jiffies(2000));
		st[i] = jobs[i]->fence->error;
		twod_job_put(jobs[i]);
	}
	ok = ok && st[0] == 0 && st[1] == -EIO;

	/* Recovery job after GCE error reset */
	jobs[0] = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	jobs[0]->timeout_ms = 200;
	twod_job_submit(jobs[0]);
	dma_fence_wait_timeout(jobs[0]->fence, false, msecs_to_jiffies(2000));
	rec_st = jobs[0]->fence->error;
	twod_job_put(jobs[0]);
	ok = ok && rec_st == 0;

	/* 3. Ring hang watchdog timeout (-ETIMEDOUT) + recovery */
	spin_lock_irqsave(&nd->lock, flags);
	nd->fault[NULL2D_F_HANG] = 1;
	spin_unlock_irqrestore(&nd->lock, flags);
	jobs[0] = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	jobs[0]->timeout_ms = 80;
	twod_job_submit(jobs[0]);
	dma_fence_wait_timeout(jobs[0]->fence, false, msecs_to_jiffies(2000));
	hang_st = jobs[0]->fence->error;
	twod_job_put(jobs[0]);

	jobs[0] = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	jobs[0]->timeout_ms = 200;
	twod_job_submit(jobs[0]);
	dma_fence_wait_timeout(jobs[0]->fence, false, msecs_to_jiffies(2000));
	post_hang_st = jobs[0]->fence->error;
	twod_job_put(jobs[0]);
	ok = ok && hang_st == -ETIMEDOUT && post_hang_st == 0 && null2d_clean(a);

	twod_queue_destroy(q);
	pr_info("null2d: RESULT ring_dispatch_rows engine=%s err=[%d,%d,%d] rec=%d hang=%d post=%d\n",
		dev_name(nd->dev), st[0], st[1], st[2], rec_st, hang_st, post_hang_st);
	null2d_report(a, "burst6+gce_err+hang_rec", ok ? "PASS" : "FAIL");
}

/*
 * ring_watchdog: the watchdog times the packet at the head of the ring.
 * First eight packets of 100 ms, each with 250 ms, sent together: the last ends
 * 800 ms after its send but none runs longer than 100 ms, so none times out.
 * Then a packet that hangs, with 200 ms, and one with 10 s sent behind it: the
 * hung one ends by its own time, not by that of the one behind.
 */
static void null2d_arm_ring_watchdog(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	unsigned int saved_us = job_us, i, ended = 0;
	unsigned long flags;
	int early_resets;
	ktime_t t0;
	s64 ms;
	bool ok;

	null2d_arm_begin(a, "ring_watchdog");
	if (!nd->ring_depth) {
		null2d_report(a, "ring-only", "SKIP");
		return;
	}

	job_us = 100000;
	spin_lock_irqsave(&nd->lock, flags);
	nd->ring_step = true;
	spin_unlock_irqrestore(&nd->lock, flags);
	for (i = 0; i < 8; i++)
		null2d_submit(a, NULL, &a->rec_a, 250);
	null2d_collect(a);
	for (i = 0; i < 8; i++)
		ended += !a->t[i].submit_ret && !a->t[i].status;
	early_resets = atomic_read(&nd->resets);
	spin_lock_irqsave(&nd->lock, flags);
	nd->ring_step = false;
	spin_unlock_irqrestore(&nd->lock, flags);
	job_us = saved_us;

	null2d_set_fault(nd, NULL2D_F_HANG, 1);
	t0 = ktime_get();
	null2d_submit(a, NULL, &a->rec_a, 200);
	null2d_submit(a, NULL, &a->rec_a, 10000);
	null2d_collect(a);
	ms = ktime_ms_delta(ktime_get(), t0);

	ok = null2d_clean(a) && ended == 8 && !early_resets &&
	     atomic_read(&nd->resets) == 1 && a->t[8].status == -ETIMEDOUT &&
	     a->t[9].status == -ECANCELED && ms >= 200 && ms < 2000;
	pr_info("null2d: RESULT ring_watchdog_rows engine=%s ok=%u/8 early_resets=%d hung=%d behind=%d hung_ms=%lld\n",
		dev_name(nd->dev), ended, early_resets, a->t[8].status,
		a->t[9].status, ms);
	null2d_report(a, "ok8+0resets,then[-110,-125]+1reset+0.2-2s", ok ? "PASS" : "FAIL");
}

/*
 * ring_send_slow: the sender is held inside ring_send() for 300 ms. In that
 * time the packet ends, the arm drops its job and destroys the queue, so the
 * job and the queue are freed before the send returns. What the dispatcher
 * does with the job after the send must not read freed memory: a memory
 * checker reports it here, and without one this arm proves little. A job on a
 * second queue then shows the ring still runs.
 */
static void null2d_arm_ring_send_slow(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *q;
	struct twod_job *job;
	unsigned long flags;
	int ret = -ENOMEM, st = 1, post_ret = -ENOMEM, post_st = 1;
	long r = 0, post_r = 0;
	bool ok;

	null2d_arm_begin(a, "ring_send_slow");
	if (!nd->ring_depth) {
		null2d_report(a, "ring-only", "SKIP");
		return;
	}
	q = twod_queue_create(a->eng, "ring-slow", 8);
	if (IS_ERR(q)) {
		null2d_report(a, "queue", "FAIL");
		return;
	}
	spin_lock_irqsave(&nd->lock, flags);
	nd->ring_send_ms = 300;
	spin_unlock_irqrestore(&nd->lock, flags);
	job = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	if (job) {
		job->timeout_ms = 2000;
		ret = twod_job_submit(job);
		r = dma_fence_wait_timeout(job->fence, false, msecs_to_jiffies(2000));
		st = job->fence->error;
		twod_job_put(job);
	}
	twod_queue_destroy(q);
	/* the held send returns into the dispatcher, the job and queue gone */
	msleep(600);

	q = twod_queue_create(a->eng, "ring-slow-post", 8);
	if (IS_ERR(q)) {
		null2d_report(a, "queue", "FAIL");
		return;
	}
	job = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	if (job) {
		job->timeout_ms = 2000;
		post_ret = twod_job_submit(job);
		post_r = dma_fence_wait_timeout(job->fence, false, msecs_to_jiffies(2000));
		post_st = job->fence->error;
		twod_job_put(job);
	}
	twod_queue_destroy(q);
	ok = !ret && r > 0 && !st && !post_ret && post_r > 0 && !post_st &&
	     null2d_clean(a);
	pr_info("null2d: RESULT ring_send_slow_rows engine=%s ret=%d ended=%d st=%d post_ret=%d post_ended=%d post_st=%d\n",
		dev_name(nd->dev), ret, r > 0, st, post_ret, post_r > 0, post_st);
	null2d_report(a, "[0]+destroy_in_send,then[0]", ok ? "PASS" : "FAIL");
}

static void null2d_arm_s6_deadline(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *q;
	struct twod_job *j0, *j1;
	u64 boost = 0;
	bool ok;

	null2d_arm_begin(a, "s6_deadline");
	q = twod_queue_create(a->eng, "s6-dl", 4);
	if (IS_ERR(q)) {
		null2d_report(a, "queue", "FAIL");
		return;
	}
	twod_queue_set_class(q, TWOD_CLASS_BULK);

	/* First job holds the engine for 15ms so second job stays queued */
	nd->seq_us[0] = 15000;
	nd->seq_n = 1;
	nd->seq_i = 0;

	j0 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	j1 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	j0->timeout_ms = 500;
	j1->timeout_ms = 500;
	twod_job_submit(j0);
	twod_job_submit(j1);

	/* Trigger dma_fence_set_deadline() on queued bulk job j1 */
	dma_fence_set_deadline(j1->fence, ktime_add_ms(ktime_get(), 5));

	dma_fence_wait_timeout(j1->fence, false, msecs_to_jiffies(2000));
	boost = twod_queue_boost_seqno(q);
	ok = null2d_clean(a) && !j0->fence->error && !j1->fence->error &&
	     boost >= j1->fence->seqno;

	twod_job_put(j0);
	twod_job_put(j1);
	twod_queue_destroy(q);
	nd->seq_n = 0;
	pr_info("null2d: RESULT s6_deadline_rows engine=%s boost_seqno=%llu\n",
		dev_name(nd->dev), boost);
	null2d_report(a, "boost>=j1_seqno", ok ? "PASS" : "FAIL");
}

static void null2d_arm_s6_decoder(struct null2d_arm *a)
{
	static DEFINE_SPINLOCK(report_lock);
	struct null2d *nd = a->nd;
	struct twod_bw_bucket *b;
	struct twod_decoder_reg *reg;
	struct twod_queue *q;
	struct twod_job *j0, *j1, *j2;
	int r0, r1, r2;
	unsigned long flags;
	bool ok;

	null2d_arm_begin(a, "s6_decoder");
	b = twod_bw_bucket_create(5000000ULL);	/* 5 ms capacity */
	/*
	 * 300 ms gap, 1% duty: the 2 ms job below is charged 200 ms against a
	 * 5 ms bucket, so the debt and the engagement both outlast the first
	 * job by far more than a slow or loaded test machine takes to run it.
	 */
	reg = twod_decoder_register(b, "null-vdec", 300, 10000);
	twod_bw_bucket_attach(a->eng, b);
	q = twod_queue_create(a->eng, "s6-dec", 4);

	/* Report the decode job as a driver's interrupt handler does */
	spin_lock_irqsave(&report_lock, flags);
	twod_decoder_report_job(reg);
	spin_unlock_irqrestore(&report_lock, flags);

	/* First job consumes > capacity -> bucket enters debt */
	j0 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	j0->estimate_us = 2000;	/* 2ms / 0.01 = 200ms charge > 5ms cap */
	j0->timeout_ms = 500;
	r0 = twod_job_submit(j0);
	dma_fence_wait_timeout(j0->fence, false, msecs_to_jiffies(2000));

	/* Second job with refuse_over_budget must be refused -EBUSY while active */
	j1 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	j1->estimate_us = 2000;
	j1->refuse_over_budget = true;
	j1->timeout_ms = 500;
	r1 = twod_job_submit(j1);

	/* Wait past gap_ms (300ms) -> decoder notifier auto-disengages bucket */
	msleep(400);

	j2 = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	j2->estimate_us = 2000;
	j2->refuse_over_budget = true;
	j2->timeout_ms = 500;
	r2 = twod_job_submit(j2);
	if (!r2)
		dma_fence_wait_timeout(j2->fence, false, msecs_to_jiffies(2000));

	ok = null2d_clean(a) && r0 == 0 && r1 == -EBUSY && r2 == 0;

	twod_job_put(j0);
	twod_job_put(j1);
	twod_job_put(j2);
	twod_queue_destroy(q);
	twod_decoder_unregister(reg);
	twod_bw_bucket_detach(a->eng);
	twod_bw_bucket_destroy(b);
	pr_info("null2d: RESULT s6_decoder_rows engine=%s r=[%d,%d,%d]\n",
		dev_name(nd->dev), r0, r1, r2);
	null2d_report(a, "r=[0,-16,0]+auto_disengage", ok ? "PASS" : "FAIL");
}

/* Queue a 10 ms charge (2 ms at 20% duty) on @q and wait for it: debt if engaged */
static int null2d_s6_charge(struct twod_queue *q, bool refuse)
{
	struct twod_job *j = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	int r;

	if (!j)
		return -ENOMEM;
	j->estimate_us = 2000;
	j->refuse_over_budget = refuse;
	j->timeout_ms = 500;
	r = twod_job_submit(j);
	if (!r)
		dma_fence_wait_timeout(j->fence, false, msecs_to_jiffies(2000));
	twod_job_put(j);
	return r;
}

/*
 * The global registry under report / idle interleaving. A report landing
 * between the idle timer (which clears the registration's active flag and
 * queues the state work) and that work used to count the registration a
 * second time, so the count never returned to 0 and the global buckets stayed
 * engaged after the decoder was gone. Each round reports, waits until just
 * past the gap plus a swept offset, and reports again; after the last round
 * the decoder unregisters and the bucket must be released: a charge puts an
 * engaged bucket in debt, and the refusing job after it then gets -EBUSY.
 * engaged=-16 before the rounds, reported only, says the bucket engaged. The gap
 * is longer than the two probe jobs take under QEMU (a 2 ms gap let the
 * bucket disengage between them); the race window, timer to state work, does
 * not depend on it.
 */
#define NULL2D_S6G_ROUNDS	400
#define NULL2D_S6G_GAP_MS	20
static void null2d_arm_s6_decoder_global(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_bw_bucket *b;
	struct twod_decoder_reg *reg;
	struct twod_queue *q;
	int r_engaged, r_released, i;
	ktime_t t;
	bool ok;

	null2d_arm_begin(a, "s6_decoder_global");
	b = twod_bw_bucket_create(5000000ULL);	/* 5 ms capacity */
	twod_bw_bucket_register_global(b);
	twod_bw_bucket_attach(a->eng, b);
	q = twod_queue_create(a->eng, "s6-decg", 4);
	reg = twod_decoder_register_global("null-vdec-g", NULL2D_S6G_GAP_MS, 200000);

	twod_decoder_report_job(reg);
	null2d_s6_charge(q, false);
	r_engaged = null2d_s6_charge(q, true);

	for (i = 0; i < NULL2D_S6G_ROUNDS; i++) {
		t = ktime_add_us(ktime_get(), NULL2D_S6G_GAP_MS * 1000 + (i % 200) * 2);
		twod_decoder_report_job(reg);
		while (ktime_before(ktime_get(), t))
			cpu_relax();
		twod_decoder_report_job(reg);
		msleep(4 * NULL2D_S6G_GAP_MS);
	}
	msleep(4 * NULL2D_S6G_GAP_MS);
	twod_decoder_unregister(reg);

	null2d_s6_charge(q, false);
	r_released = null2d_s6_charge(q, true);

	/*
	 * The verdict is the release. engaged is reported only: under QEMU the
	 * idle timer can still fire between the two probe jobs (1 of 6 on the
	 * fix, 3 of 6 on the control, at 20 ms).
	 */
	ok = null2d_clean(a) && r_released == 0;

	twod_queue_destroy(q);
	twod_bw_bucket_detach(a->eng);
	twod_bw_bucket_unregister_global(b);
	twod_bw_bucket_destroy(b);
	pr_info("null2d: RESULT s6_decoder_global_rows engine=%s rounds=%d engaged=%d released=%d\n",
		dev_name(nd->dev), NULL2D_S6G_ROUNDS, r_engaged, r_released);
	null2d_report(a, "released=0", ok ? "PASS" : "FAIL");
}

static void null2d_arm_d1_chain_err(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *q;
	struct twod_job *jobs[4] = {}, *post = NULL;
	unsigned long flags;
	int st[4] = { 1, 1, 1, 1 }, post_st = 1;
	int i, resets;
	bool ok;

	null2d_arm_begin(a, "d1_chain_err");
	if (nd->depth <= 1 || nd->ring_depth) {
		null2d_report(a, "chain_only", "PASS");
		return;
	}
	q = twod_queue_create(a->eng, "null2d-d1", 8);
	if (IS_ERR(q)) {
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	/* Fault at command index 1 with -EFAULT on the next chain IRQ */
	spin_lock_irqsave(&nd->lock, flags);
	nd->chain_err_pending = true;
	nd->chain_err_at = 1;
	nd->chain_err_status = -EFAULT;
	spin_unlock_irqrestore(&nd->lock, flags);

	for (i = 0; i < 4; i++) {
		jobs[i] = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
		if (!jobs[i] || twod_job_submit(jobs[i]))
			break;
	}
	for (i = 0; i < 4; i++) {
		if (jobs[i]) {
			dma_fence_wait_timeout(jobs[i]->fence, false,
					       msecs_to_jiffies(2000));
			st[i] = jobs[i]->fence->error;
			twod_job_put(jobs[i]);
		}
	}
	/* Follow-up job must run cleanly after process-context reset */
	post = twod_job_alloc(q, sizeof(u32), GFP_KERNEL);
	if (post && !twod_job_submit(post)) {
		dma_fence_wait_timeout(post->fence, false,
				       msecs_to_jiffies(2000));
		post_st = post->fence->error;
	}
	if (post)
		twod_job_put(post);
	twod_queue_destroy(q);

	resets = atomic_read(&nd->resets);
	ok = null2d_clean(a) && resets == 1 && st[0] == 0 &&
	     (st[1] == -EFAULT || st[1] == 0) && post_st == 0;
	pr_info("null2d: RESULT d1_chain_err_rows engine=%s st=[%d,%d,%d,%d] post=%d resets=%d\n",
		dev_name(nd->dev), st[0], st[1], st[2], st[3], post_st, resets);
	null2d_report(a, "resets==1+post==0", ok ? "PASS" : "FAIL");
}

static atomic_t null2d_s7_idx;
static int null2d_s7_order[2];
static u64 null2d_s7_end_ns[2];	/* 0: the interactive job, 1: the bulk job */

static void null2d_s7_done(struct twod_job *job, int status)
{
	int who = (int)(unsigned long)job->client;
	int idx = atomic_fetch_inc(&null2d_s7_idx);

	if (idx >= 0 && idx < 2)
		null2d_s7_order[idx] = who;
	if (who >= 0 && who < 2)
		null2d_s7_end_ns[who] = ktime_get_ns();
}

/*
 * Strips, atomic-slot engines: a bulk job split into 8 strips of
 * 5 ms holds the engine, and an interactive job submitted a few strips in
 * runs after the strip on the engine, not after the job. The bulk job then
 * finishes, every strip kicked once: 9 kicks, both jobs ending 0, the
 * interactive one first and within 20 ms of its submit (unsplit, it waits
 * the rest of 40 ms and then its own 5). With the core's strips parameter
 * off this arm fails, which is its control.
 */
static void null2d_arm_s7_strips(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	struct twod_queue *qb, *qi;
	struct twod_job *jb, *ji;
	unsigned int saved_us = job_us;
	u64 t_sub = 0, wait_us = 0;
	int sti = 0, stb = 0, kicks = 0;
	bool ok;

	null2d_arm_begin(a, "s7_strips");
	qb = twod_queue_create(a->eng, "null2d-s7-bulk", 1);
	qi = twod_queue_create(a->eng, "null2d-s7-inter", 1);
	if (IS_ERR(qb) || IS_ERR(qi)) {
		if (!IS_ERR(qb))
			twod_queue_destroy(qb);
		if (!IS_ERR(qi))
			twod_queue_destroy(qi);
		null2d_report(a, "n/a", "FAIL(queue)");
		return;
	}
	twod_queue_set_class(qb, TWOD_CLASS_BULK);
	twod_queue_set_class(qi, TWOD_CLASS_INTERACTIVE);

	atomic_set(&null2d_s7_idx, 0);
	null2d_s7_order[0] = null2d_s7_order[1] = -1;
	null2d_s7_end_ns[0] = null2d_s7_end_ns[1] = 0;
	job_us = 5000;

	jb = twod_job_alloc(qb, sizeof(u32), GFP_KERNEL);
	ji = twod_job_alloc(qi, sizeof(u32), GFP_KERNEL);
	if (jb && ji) {
		jb->done = null2d_s7_done;
		jb->client = (void *)1UL;
		ji->done = null2d_s7_done;
		ji->client = (void *)0UL;

		WRITE_ONCE(nd->split_n, 8);
		twod_job_submit(jb);
		WRITE_ONCE(nd->split_n, 0);
		usleep_range(7000, 8000);
		t_sub = ktime_get_ns();
		twod_job_submit(ji);

		dma_fence_wait_timeout(ji->fence, false, msecs_to_jiffies(2000));
		dma_fence_wait_timeout(jb->fence, false, msecs_to_jiffies(2000));
		sti = dma_fence_get_status(ji->fence);
		stb = dma_fence_get_status(jb->fence);
		if (null2d_s7_end_ns[0] > t_sub)
			wait_us = div_u64(null2d_s7_end_ns[0] - t_sub, 1000);
		kicks = atomic_read(&nd->kicks);
	}
	WRITE_ONCE(nd->split_n, 0);
	if (jb)
		twod_job_put(jb);
	if (ji)
		twod_job_put(ji);
	job_us = saved_us;

	twod_queue_destroy(qi);
	twod_queue_destroy(qb);

	ok = null2d_clean(a) && sti == 1 && stb == 1 && kicks == 9 &&
	     null2d_s7_order[0] == 0 && null2d_s7_order[1] == 1 &&
	     wait_us && wait_us < 20000;
	pr_info("null2d: RESULT s7_strips_rows engine=%s order=[%d,%d] status=[%d,%d] kicks=%d inter_wait_us=%llu\n",
		dev_name(nd->dev), null2d_s7_order[0], null2d_s7_order[1],
		sti, stb, kicks, wait_us);
	null2d_report(a, "order[0,1]+kicks9+wait<20ms", ok ? "PASS" : "FAIL");
}

/*
 * System sleep. The arms drive the device's own system-sleep
 * callbacks the way the PM core does around them -- a usage reference across
 * the cycle for device_prepare()/device_complete() -- and the engine model
 * stands in for the domain: an access to the block while it is down warns
 * (null2d_reg()), and a runtime suspend with a job on the engine warns too.
 */
static unsigned int null2d_ended(struct null2d_arm *a)
{
	unsigned int i, n = 0;

	for (i = 0; i < a->n; i++)
		if (!a->t[i].job || dma_fence_is_signaled(null2d_fence(a->t[i].job)))
			n++;
	return n;
}

static bool null2d_powered(struct null2d *nd)
{
	unsigned long flags;
	bool on;

	spin_lock_irqsave(&nd->lock, flags);
	on = nd->powered;
	spin_unlock_irqrestore(&nd->lock, flags);
	return on;
}

/*
 * Wait until the engine has been given @n jobs. A submit to a ring only queues
 * the work that sends, so a suspend right behind it can find nothing sent and
 * has nothing to drain.
 */
static bool null2d_wait_kicks(struct null2d *nd, int n)
{
	int tries;

	for (tries = 0; tries < 2000 && atomic_read(&nd->kicks) < n; tries++)
		usleep_range(500, 1000);
	return atomic_read(&nd->kicks) >= n;
}

/*
 * sleep_drain: six 20 ms jobs, then a system suspend. The suspend returns
 * with the engine drained and powered down, the jobs not yet started still
 * queued; two jobs submitted while asleep are queued without a kick; after the
 * resume all eight complete with 0.
 */
#define NULL2D_SLEEP_JOBS	6
static void null2d_arm_sleep_drain(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	const struct dev_pm_ops *pm = nd->dev->driver->pm;
	unsigned int saved_us = job_us, i, ended_before, ended_asleep;
	int sret, rret, kicks_suspend, kicks_asleep;
	bool off, sent, ok;

	null2d_arm_begin(a, "sleep_drain");
	job_us = 20000;
	for (i = 0; i < NULL2D_SLEEP_JOBS; i++)
		null2d_submit(a, NULL, &a->rec_a, 0);
	sent = null2d_wait_kicks(nd, nd->ring_depth ? NULL2D_SLEEP_JOBS : 1);
	pm_runtime_get_noresume(nd->dev);		/* device_prepare() */
	sret = pm->suspend(nd->dev);
	off = !null2d_powered(nd) && pm_runtime_status_suspended(nd->dev);
	ended_before = null2d_ended(a);
	kicks_suspend = atomic_read(&nd->kicks);
	null2d_submit(a, NULL, &a->rec_a, 0);
	null2d_submit(a, NULL, &a->rec_a, 0);
	msleep(100);
	kicks_asleep = atomic_read(&nd->kicks) - kicks_suspend;
	ended_asleep = null2d_ended(a) - ended_before;
	rret = pm->resume(nd->dev);
	pm_runtime_put(nd->dev);			/* device_complete() */
	null2d_collect(a);
	job_us = saved_us;

	/*
	 * A ring takes all six at once (its depth is the queue's credits), so it
	 * shows the drain of what is in flight, not a job kept queued: all six
	 * have ended. The two submitted asleep are the queued ones there.
	 */
	ok = null2d_clean(a) && !sret && !rret && off && sent && ended_before >= 1 &&
	     (nd->ring_depth ? ended_before == NULL2D_SLEEP_JOBS :
			       ended_before < NULL2D_SLEEP_JOBS) &&
	     !kicks_asleep && !ended_asleep && !atomic_read(&nd->kicks_gated);
	for (i = 0; i < a->n; i++)
		ok &= a->t[i].submit_ret == 0 && a->t[i].status == 0;
	pr_info("null2d: RESULT sleep_drain_detail engine=%s suspend=%d resume=%d off=%d ended_at_suspend=%u/%u asleep_kicks=%d asleep_ends=%u\n",
		dev_name(nd->dev), sret, rret, off, ended_before, NULL2D_SLEEP_JOBS,
		kicks_asleep, ended_asleep);
	null2d_report(a, "suspend=0+off+queued-kept+asleep-idle+ok=8", ok ? "PASS" : "FAIL");
}

/*
 * sleep_hang: the first job hangs the engine, with a watchdog (10 s) longer
 * than the suspend will wait. The drain takes it the watchdog's way after its
 * own budget: one reset, the job -ETIMEDOUT, the suspend returns 0 with the
 * engine powered down, and the jobs behind it complete after the resume (a
 * chain's jobs loaded behind the hung one end -ECANCELED with it). A much
 * shorter suspend did not find the hung job on the engine, or something else
 * ended it: the other jobs' 500 ms watchdog, plus the harness's 300 ms delay.
 * The floor lies between that and the core's 2000 ms (TWOD_SLEEP_DRAIN_MS),
 * which is counted in jiffies: in a guest whose ticks come late it can measure
 * a little short.
 */
#define NULL2D_SLEEP_HANG_MIN_MS	1500
static void null2d_arm_sleep_hang(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	const struct dev_pm_ops *pm = nd->dev->driver->pm;
	unsigned int saved_us = job_us, i;
	int sret, rret;
	ktime_t t0;
	s64 ms;
	bool off, sent, ok, rest;

	null2d_arm_begin(a, "sleep_hang");
	job_us = 20000;
	null2d_set_fault(nd, NULL2D_F_HANG, 1);
	null2d_submit(a, NULL, &a->rec_a, 10000);
	for (i = 0; i < 3; i++)
		null2d_submit(a, NULL, &a->rec_a, 0);
	sent = null2d_wait_kicks(nd, nd->ring_depth ? a->n : 1);
	pm_runtime_get_noresume(nd->dev);
	t0 = ktime_get();
	sret = pm->suspend(nd->dev);
	ms = ktime_ms_delta(ktime_get(), t0);
	off = !null2d_powered(nd) && pm_runtime_status_suspended(nd->dev);
	rret = pm->resume(nd->dev);
	pm_runtime_put(nd->dev);
	null2d_collect(a);
	job_us = saved_us;

	rest = true;
	for (i = 1; i < a->n; i++) {
		int st = a->t[i].status;

		if (nd->depth > 1 || nd->ring_depth)
			rest &= st == 0 || st == -ECANCELED;
		else
			rest &= st == 0;
	}
	ok = null2d_clean(a) && !sret && !rret && off && sent &&
	     ms >= NULL2D_SLEEP_HANG_MIN_MS && ms < 10000 &&
	     atomic_read(&nd->resets) == 1 && a->t[0].status == -ETIMEDOUT && rest;
	pr_info("null2d: RESULT sleep_hang_detail engine=%s suspend=%d resume=%d off=%d suspend_ms=%lld\n",
		dev_name(nd->dev), sret, rret, off, ms);
	null2d_report(a, nd->depth > 1 || nd->ring_depth ?
		      "[-110,0|-125,...]+1reset+suspend1.5-10s" :
		      "[-110,0,0,0]+1reset+suspend1.5-10s",
		      ok ? "PASS" : "FAIL");
}

/*
 * sleep_resume_fail: six 20 ms jobs, a suspend, then a resume whose power-up
 * fails. The job the drain ran ends 0; the queued ones end at once instead of
 * waiting on an engine nothing will start -- the queue's first -EIO, the rest
 * -ECANCELED -- each with the engine's reference dropped. With the fault gone
 * the next job resumes the engine and completes.
 */
static void null2d_arm_sleep_resume_fail(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	const struct dev_pm_ops *pm = nd->dev->driver->pm;
	unsigned int saved_us = job_us, i, failed = 0;
	int sret, rret, first_err = 0;
	bool order = true, ok;

	null2d_arm_begin(a, "sleep_resume_fail");
	job_us = 20000;
	/* more than a chain of four, so some are still queued at the suspend */
	for (i = 0; i < NULL2D_SLEEP_JOBS; i++)
		null2d_submit(a, NULL, &a->rec_a, 0);
	pm_runtime_get_noresume(nd->dev);
	sret = pm->suspend(nd->dev);
	null2d_set_fault(nd, NULL2D_F_RESUME, NULL2D_FOREVER);
	rret = pm->resume(nd->dev);
	pm_runtime_put(nd->dev);
	for (i = 0; i < a->n; i++)
		if (a->t[i].job)
			dma_fence_wait_timeout(null2d_fence(a->t[i].job), false,
					       msecs_to_jiffies(5000));
	null2d_set_fault(nd, NULL2D_F_RESUME, 0);
	null2d_pm_recover(nd);
	null2d_submit(a, NULL, &a->rec_a, 0);
	null2d_collect(a);
	job_us = saved_us;

	for (i = 0; i + 1 < a->n; i++) {
		int st = a->t[i].status;

		if (!st)
			continue;
		if (!failed++)
			first_err = st;
		else
			order &= st == -ECANCELED;
	}
	ok = null2d_clean(a) && !sret && !rret && a->t[0].status == 0 && failed >= 1 &&
	     first_err == -EIO && order && !a->refs_held && atomic_read(&nd->resume_fails) >= 1 &&
	     a->t[a->n - 1].status == 0;
	pr_info("null2d: RESULT sleep_resume_fail_detail engine=%s suspend=%d resume=%d failed=%u first_err=%d refs_held=%u\n",
		dev_name(nd->dev), sret, rret, failed, first_err, a->refs_held);
	null2d_report(a, "[0,-5,-125...]+refs_dropped+next_job_0", ok ? "PASS" : "FAIL");
}

/*
 * sleep_gap: two jobs submitted while asleep, then a resume during whose
 * power-up the core's sched_work runs, as a window hold's timer or a bucket
 * going inactive can make it. Nothing may reach the block before it is
 * powered: no access while it is off, no kick lost, both jobs end 0. The
 * device has to be runtime-suspended after the suspend: with a reference held
 * elsewhere pm_runtime_force_resume() powers it, and the work would run there,
 * before the window this arm is about.
 */
static void null2d_arm_sleep_gap(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	const struct dev_pm_ops *pm = nd->dev->driver->pm;
	struct twod_bw_bucket *b;
	int sret, rret, pokes;
	bool off, ok;

	null2d_arm_begin(a, "sleep_gap");
	b = twod_bw_bucket_create(5ULL * NSEC_PER_MSEC);
	if (IS_ERR(b)) {
		null2d_report(a, "n/a", "FAIL(bucket)");
		return;
	}
	if (twod_bw_bucket_attach(a->eng, b)) {
		twod_bw_bucket_destroy(b);
		null2d_report(a, "n/a", "FAIL(attach)");
		return;
	}
	pm_runtime_get_noresume(nd->dev);
	sret = pm->suspend(nd->dev);
	off = !null2d_powered(nd) && pm_runtime_status_suspended(nd->dev);
	null2d_submit(a, NULL, &a->rec_a, 0);
	null2d_submit(a, NULL, &a->rec_a, 0);
	atomic_set(&nd->resume_pokes, 0);
	WRITE_ONCE(nd->resume_poke, b);
	rret = pm->resume(nd->dev);
	WRITE_ONCE(nd->resume_poke, NULL);
	pokes = atomic_read(&nd->resume_pokes);
	pm_runtime_put(nd->dev);
	null2d_collect(a);
	twod_bw_bucket_detach(a->eng);
	twod_bw_bucket_destroy(b);

	ok = null2d_clean(a) && !sret && !rret && off && pokes == 1 &&
	     !atomic_read(&nd->kicks_gated) && !atomic_read(&nd->resets) &&
	     a->t[0].status == 0 && a->t[1].status == 0;
	pr_info("null2d: RESULT sleep_gap_detail engine=%s suspend=%d resume=%d off=%d pokes=%d kicks_unpowered=%d resets=%d\n",
		dev_name(nd->dev), sret, rret, off, pokes,
		atomic_read(&nd->kicks_gated), atomic_read(&nd->resets));
	null2d_report(a, "[0,0]+poke1+0unpowered+0reset", ok ? "PASS" : "FAIL");
}

/*
 * sleep_strips (atomic slot): a system suspend while a job split into eight
 * 20 ms strips runs. The drain waits for the strip on the engine, not for the
 * job, which parks between two strips over the sleep and runs its remaining
 * strips after the resume: eight kicks in all, none repeated, and it ends 0.
 */
#define NULL2D_SLEEP_STRIPS	8
static void null2d_arm_sleep_strips(struct null2d_arm *a)
{
	struct null2d *nd = a->nd;
	const struct dev_pm_ops *pm = nd->dev->driver->pm;
	unsigned int saved_us = job_us, ended_before;
	int sret, rret, kicks_suspend, kicks_asleep;
	bool off, ok;

	null2d_arm_begin(a, "sleep_strips");
	job_us = 20000;
	WRITE_ONCE(nd->split_n, NULL2D_SLEEP_STRIPS);
	null2d_submit(a, NULL, &a->rec_a, 0);
	WRITE_ONCE(nd->split_n, 0);
	msleep(30);			/* into the second strip */
	pm_runtime_get_noresume(nd->dev);
	sret = pm->suspend(nd->dev);
	off = !null2d_powered(nd);
	kicks_suspend = atomic_read(&nd->kicks);
	ended_before = null2d_ended(a);
	msleep(60);
	kicks_asleep = atomic_read(&nd->kicks) - kicks_suspend;
	rret = pm->resume(nd->dev);
	pm_runtime_put(nd->dev);
	null2d_collect(a);
	job_us = saved_us;

	ok = null2d_clean(a) && !sret && !rret && off && !ended_before &&
	     kicks_suspend >= 1 && kicks_suspend < NULL2D_SLEEP_STRIPS &&
	     !kicks_asleep && atomic_read(&nd->kicks) == NULL2D_SLEEP_STRIPS &&
	     !atomic_read(&nd->kicks_gated) && !atomic_read(&nd->resets) &&
	     a->t[0].status == 0;
	pr_info("null2d: RESULT sleep_strips_detail engine=%s suspend=%d resume=%d off=%d strips_at_suspend=%d/%d asleep_kicks=%d total_kicks=%d\n",
		dev_name(nd->dev), sret, rret, off, kicks_suspend,
		NULL2D_SLEEP_STRIPS, kicks_asleep, atomic_read(&nd->kicks));
	null2d_report(a, "[0]+parked-between-strips+kicks8", ok ? "PASS" : "FAIL");
}

/*
 * shutdown_queued: the engine's driver is unbound with one job running (hung)
 * and six queued behind it, on a queue of the arm's own. The shutdown ends all
 * seven with -EIO, and each must end with only the arm's reference left: a
 * queued job holds the engine's reference from its submit, and its ender drops
 * that one. The driver is then bound again, so the arms after this one run on
 * a new engine.
 *
 * It runs outside the client loop: the shutdown waits for the client's lock
 * and the engine's teardown for the list's, so the arm lets go of both before
 * the unbind. Not on the ring engine, whose jobs are not queued behind a
 * hung one.
 */
static struct null2d *null2d_find(struct twod_engine *eng);

static void null2d_shutdown_queued(struct null2d_arm *a)
{
	struct null2d_client *cl;
	struct twod_engine *eng;
	struct twod_queue *q;
	struct device *dev;
	struct null2d *nd;
	unsigned int idx, n, i, eio;
	int bound;
	bool ok;

	for (idx = 0; ; idx++) {
		n = 0;
		dev = NULL;
		mutex_lock(&null2d_list_lock);
		list_for_each_entry(cl, &null2d_clients, node)
			if (n++ == idx)
				break;
		if (n <= idx) {
			mutex_unlock(&null2d_list_lock);
			break;
		}
		eng = twod_kclient_lock(cl->kc);
		if (IS_ERR(eng)) {
			mutex_unlock(&null2d_list_lock);
			pr_info("null2d: RESULT bind client=%s verdict=FAIL(%ld)\n",
				dev_name(cl->dev), PTR_ERR(eng));
			continue;
		}
		nd = null2d_find(eng);
		if (!nd || nd->ring_depth) {
			twod_kclient_unlock(cl->kc);
			mutex_unlock(&null2d_list_lock);
			continue;
		}
		a->cl = cl;
		a->eng = eng;
		a->nd = nd;
		null2d_arm_begin(a, "shutdown_queued");
		q = twod_queue_create(eng, "null2d-shutdown", 8);
		if (IS_ERR(q)) {
			null2d_report(a, "n/a", "FAIL(queue)");
			twod_kclient_unlock(cl->kc);
			mutex_unlock(&null2d_list_lock);
			continue;
		}
		null2d_set_fault(nd, NULL2D_F_HANG, 1);
		/* the watchdog must not end the hung job before the shutdown does */
		for (i = 0; i < 7; i++)
			null2d_submit(a, q, &a->rec_a, 30000);
		dev = get_device(nd->dev);
		twod_kclient_unlock(cl->kc);
		mutex_unlock(&null2d_list_lock);

		/* nd and the engine's backend go here; neither is read until the rebind */
		device_release_driver(dev);
		null2d_collect(a);
		twod_queue_destroy(q);
		eio = 0;
		for (i = 0; i < a->n; i++)
			if (a->t[i].status == -EIO)
				eio++;

		bound = device_attach(dev);
		nd = bound == 1 ? dev_get_drvdata(dev) : NULL;
		if (!nd) {
			pr_info("null2d: RESULT shutdown_queued engine=%s eio=%u/%u stranded=%u refs_held=%u rebound=%d verdict=FAIL(rebind)\n",
				dev_name(dev), eio, a->n, a->stranded, a->refs_held, bound);
			put_device(dev);
			continue;
		}
		a->nd = nd;
		a->eng = nd->eng;
		ok = eio == 7 && a->n == 7 && !a->stranded && !a->refs_held &&
		     !a->rec_a.order_violations && debug_locks;
		pr_info("null2d: RESULT shutdown_queued_rows engine=%s eio=%u/%u stranded=%u refs_held=%u rebound=%d\n",
			dev_name(dev), eio, a->n, a->stranded, a->refs_held, bound);
		null2d_report(a, "eio7+refs_held0+rebound1", ok ? "PASS" : "FAIL");
		put_device(dev);
	}
}

static const char *const null2d_arm_names[] = {
	"shutdown_queued",
	"normal", "lost_irq", "hang", "f5", "f12_resume", "f12_ungate", "reset_fail",
	"k2", "k3", "k4", "x4", "k9", "k63", "s3a_prio", "s3a_sticky",
	"s3b_window", "s3b_bucket", "s3c_loading", "s3c_prime", "s3c_pool",
	"ring_dispatch", "ring_watchdog", "ring_send_slow", "s6_deadline", "s6_decoder", "s6_decoder_global",
	"s7_strips", "d1_chain_err", "sleep_drain", "sleep_hang", "sleep_resume_fail",
	"sleep_gap", "sleep_strips", "k5",
};

static void null2d_run_arm(struct null2d_arm *a, const char *name)
{
	if (a->nd->ring_depth && strcmp(name, "normal") &&
	    strcmp(name, "hang") && strcmp(name, "ring_dispatch") &&
	    strcmp(name, "ring_watchdog") && strcmp(name, "ring_send_slow") &&
	    strcmp(name, "sleep_drain") && strcmp(name, "sleep_hang") &&
	    strcmp(name, "sleep_gap"))
		return;
	if (!strcmp(name, "normal"))
		null2d_arm_normal(a);
	else if (!strcmp(name, "lost_irq"))
		null2d_arm_lost(a);
	else if (!strcmp(name, "hang"))
		null2d_arm_hang(a);
	else if (!strcmp(name, "f5"))
		null2d_arm_f5(a);
	else if (!strcmp(name, "f12_resume"))
		null2d_arm_f12(a, true);
	else if (!strcmp(name, "f12_ungate"))
		null2d_arm_f12(a, false);
	else if (!strcmp(name, "reset_fail"))
		null2d_arm_reset_fail(a);
	else if (!strcmp(name, "k2"))
		null2d_arm_k2(a);
	else if (!strcmp(name, "k3"))
		null2d_arm_k3(a);
	else if (!strcmp(name, "k4"))
		null2d_arm_k4(a);
	else if (!strcmp(name, "x4"))
		null2d_arm_x4(a);
	else if (!strcmp(name, "k9"))
		null2d_arm_k9(a);
	else if (!strcmp(name, "k63"))
		null2d_arm_k63(a);
	else if (!strcmp(name, "s3a_prio"))
		null2d_arm_s3a_prio(a);
	else if (!strcmp(name, "s3a_sticky"))
		null2d_arm_s3a_sticky(a);
	else if (!strcmp(name, "s3b_window"))
		null2d_arm_s3b_window(a);
	else if (!strcmp(name, "s3b_bucket"))
		null2d_arm_s3b_bucket(a);
	else if (!strcmp(name, "s3c_loading"))
		null2d_arm_s3c_loading(a);
	else if (!strcmp(name, "s3c_prime"))
		null2d_arm_s3c_prime(a);
	else if (!strcmp(name, "s3c_pool"))
		null2d_arm_s3c_pool(a);
	else if (!strcmp(name, "ring_dispatch"))
		null2d_arm_ring_dispatch(a);
	else if (!strcmp(name, "ring_watchdog"))
		null2d_arm_ring_watchdog(a);
	else if (!strcmp(name, "ring_send_slow"))
		null2d_arm_ring_send_slow(a);
	else if (!strcmp(name, "s6_deadline"))
		null2d_arm_s6_deadline(a);
	else if (!strcmp(name, "s6_decoder"))
		null2d_arm_s6_decoder(a);
	else if (!strcmp(name, "s6_decoder_global"))
		null2d_arm_s6_decoder_global(a);
	else if (!strcmp(name, "s7_strips") && a->nd->depth == 1)
		null2d_arm_s7_strips(a);
	else if (!strcmp(name, "d1_chain_err"))
		null2d_arm_d1_chain_err(a);
	else if (!strcmp(name, "sleep_drain"))
		null2d_arm_sleep_drain(a);
	else if (!strcmp(name, "sleep_hang"))
		null2d_arm_sleep_hang(a);
	else if (!strcmp(name, "sleep_resume_fail"))
		null2d_arm_sleep_resume_fail(a);
	else if (!strcmp(name, "sleep_gap"))
		null2d_arm_sleep_gap(a);
	else if (!strcmp(name, "sleep_strips") && a->nd->depth == 1)
		null2d_arm_sleep_strips(a);
	else if (!strcmp(name, "k5"))
		null2d_arm_k5(a);
	null2d_clear_faults(a->nd);
}

static struct null2d *null2d_find(struct twod_engine *eng)
{
	struct null2d *nd;

	list_for_each_entry(nd, &null2d_engines, node)
		if (nd->eng == eng)
			return nd;
	return NULL;
}

static ssize_t null2d_run_write(struct file *file, const char __user *ubuf,
				size_t len, loff_t *ppos)
{
	struct null2d_client *cl;
	struct null2d_arm *a;
	struct twod_engine *eng;
	char buf[32], *name;
	unsigned int i;
	bool all;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	name = strim(buf);
	all = !strcmp(name, "all");
	if (!all) {
		for (i = 0; i < ARRAY_SIZE(null2d_arm_names); i++)
			if (!strcmp(name, null2d_arm_names[i]))
				break;
		if (i == ARRAY_SIZE(null2d_arm_names))
			return -EINVAL;
	}
	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;

	/* first of all: it leaves every engine new, and takes its own locks */
	if (all || !strcmp(name, "shutdown_queued"))
		null2d_shutdown_queued(a);

	mutex_lock(&null2d_list_lock);
	list_for_each_entry(cl, &null2d_clients, node) {
		if (!all && !strcmp(name, "shutdown_queued"))
			break;
		eng = twod_kclient_lock(cl->kc);
		if (IS_ERR(eng)) {
			pr_info("null2d: RESULT bind client=%s verdict=FAIL(%ld)\n",
				dev_name(cl->dev), PTR_ERR(eng));
			continue;
		}
		a->cl = cl;
		a->eng = eng;
		a->nd = null2d_find(eng);
		if (!a->nd) {
			pr_info("null2d: RESULT bind client=%s verdict=FAIL(not-a-null2d-engine)\n",
				dev_name(cl->dev));
		} else if (all) {
			for (i = 0; i < ARRAY_SIZE(null2d_arm_names); i++)
				null2d_run_arm(a, null2d_arm_names[i]);
		} else {
			null2d_run_arm(a, name);
		}
		twod_kclient_unlock(cl->kc);
	}
	mutex_unlock(&null2d_list_lock);
	pr_info("null2d: RESULT done debug_locks=%d taint_warn=%d\n", debug_locks,
		test_taint(TAINT_WARN));
	kfree(a);
	return len;
}

static const struct file_operations null2d_run_fops = {
	.owner = THIS_MODULE,
	.write = null2d_run_write,
	.llseek = noop_llseek,
};

static int null2d_client_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct null2d_client *cl;

	cl = devm_kzalloc(dev, sizeof(*cl), GFP_KERNEL);
	if (!cl)
		return -ENOMEM;
	cl->dev = dev;
	cl->kc = devm_twod_kclient_get(dev, "twod-engine", dev_name(dev), NULL2D_TEST_CREDITS);
	if (IS_ERR(cl->kc))
		return PTR_ERR(cl->kc);
	platform_set_drvdata(pdev, cl);
	mutex_lock(&null2d_list_lock);
	list_add_tail(&cl->node, &null2d_clients);
	mutex_unlock(&null2d_list_lock);
	return 0;
}

static void null2d_client_remove(struct platform_device *pdev)
{
	struct null2d_client *cl = platform_get_drvdata(pdev);

	mutex_lock(&null2d_list_lock);
	list_del(&cl->node);
	mutex_unlock(&null2d_list_lock);
}

static const struct of_device_id null2d_client_of_match[] = {
	{ .compatible = "libre,twod-null-client" },
	{ }
};
MODULE_DEVICE_TABLE(of, null2d_client_of_match);

static struct platform_driver null2d_client_driver = {
	.probe = null2d_client_probe,
	.remove = null2d_client_remove,
	.driver = {
		.name = "null2d-client",
		.of_match_table = null2d_client_of_match,
	},
};

static int __init null2d_init(void)
{
	int ret;

	null2d_debugfs = debugfs_create_dir("null2d", NULL);
	debugfs_create_file("run", 0200, null2d_debugfs, NULL, &null2d_run_fops);
	ret = platform_driver_register(&null2d_driver);
	if (ret)
		goto err_debugfs;
	ret = platform_driver_register(&null2d_client_driver);
	if (ret)
		goto err_driver;
	return 0;

err_driver:
	platform_driver_unregister(&null2d_driver);
err_debugfs:
	debugfs_remove_recursive(null2d_debugfs);
	return ret;
}
module_init(null2d_init);

static void __exit null2d_exit(void)
{
	platform_driver_unregister(&null2d_client_driver);
	platform_driver_unregister(&null2d_driver);
	debugfs_remove_recursive(null2d_debugfs);
}
module_exit(null2d_exit);

MODULE_DESCRIPTION("twod null2d: a software 2D engine with fault injection, and its test caller");
MODULE_LICENSE("GPL");
