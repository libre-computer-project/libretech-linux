// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Linaro, Ltd, Rob Herring <robh@kernel.org> */
/* Copyright 2019 Collabora ltd. */
#include <linux/cpu.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/dma-resv.h>
#include <drm/gpu_scheduler.h>
#include <drm/panfrost_drm.h>

#include "panfrost_device.h"
#include "panfrost_devfreq.h"
#include "panfrost_job.h"
#include "panfrost_features.h"
#include "panfrost_issues.h"
#include "panfrost_gem.h"
#include "panfrost_regs.h"
#include "panfrost_gpu.h"
#include "panfrost_mmu.h"
#include "panfrost_dump.h"

#define MAX_JM_CTX_PER_FILE 64
#define JOB_TIMEOUT_MS 10000

static unsigned int irq_latency_us = 100;
module_param(irq_latency_us, uint, 0644);
MODULE_PARM_DESC(irq_latency_us,
		 "Longest wake-up time in us of the CPU that takes the job interrupt, while the GPU is on (0: no limit)");

#define job_write(dev, reg, data) writel(data, dev->iomem + (reg))
#define job_read(dev, reg) readl(dev->iomem + (reg))

struct panfrost_queue_state {
	struct drm_gpu_scheduler sched;
	u64 fence_context;
	u64 emit_seqno;
};

/*
 * Every slot has two schedulers, so that jobs of high priority contexts do not
 * wait for a credit that the other contexts hold.
 */
enum panfrost_queue_prio {
	PANFROST_QUEUE_HIGH,
	PANFROST_QUEUE_NORMAL,	/* and low */
	NUM_QUEUE_PRIOS,
};

static const char * const panfrost_queue_names[NUM_JOB_SLOTS][NUM_QUEUE_PRIOS] = {
	{ "fragment-high", "fragment" },
	{ "vertex-tiler-high", "vertex-tiler" },
	{ "compute-only-high", "compute-only" },
};

/* One credit of the high priority scheduler and two of the other one */
#define MAX_WAITING_JOBS 3

struct panfrost_job_slot {
	struct panfrost_queue_state queue[NUM_JOB_SLOTS][NUM_QUEUE_PRIOS];
	/*
	 * Jobs the schedulers handed over that are not in the hardware slot, in
	 * the order they will run: a high priority job first, then jobs that
	 * were taken off the slot for one. They hold a runtime PM reference but
	 * no address space. Protected by job_lock, as is panfrost_device.jobs.
	 */
	struct panfrost_job *waiting[NUM_JOB_SLOTS][MAX_WAITING_JOBS];
	spinlock_t job_lock;
	int irq;
	/* On the CPU that takes irq. Only runtime PM callbacks change it. */
	struct dev_pm_qos_request irq_cpu_qos;
};

#define for_each_queue(js, q) \
	for ((q) = &(js)->queue[0][0]; \
	     (q) < &(js)->queue[0][0] + NUM_JOB_SLOTS * NUM_QUEUE_PRIOS; (q)++)

static struct panfrost_job *
to_panfrost_job(struct drm_sched_job *sched_job)
{
	return container_of(sched_job, struct panfrost_job, base);
}

struct panfrost_fence {
	struct dma_fence base;
	struct drm_device *dev;
	/* panfrost seqno for signaled() test */
	u64 seqno;
	int queue;
};

static inline struct panfrost_fence *
to_panfrost_fence(struct dma_fence *fence)
{
	return (struct panfrost_fence *)fence;
}

static const char *panfrost_fence_get_driver_name(struct dma_fence *fence)
{
	return "panfrost";
}

static const char *panfrost_fence_get_timeline_name(struct dma_fence *fence)
{
	struct panfrost_fence *f = to_panfrost_fence(fence);

	switch (f->queue) {
	case 0:
		return "panfrost-js-0";
	case 1:
		return "panfrost-js-1";
	case 2:
		return "panfrost-js-2";
	default:
		return NULL;
	}
}

static const struct dma_fence_ops panfrost_fence_ops = {
	.get_driver_name = panfrost_fence_get_driver_name,
	.get_timeline_name = panfrost_fence_get_timeline_name,
};

static struct dma_fence *panfrost_fence_create(struct panfrost_device *pfdev, int js_num,
					       struct panfrost_queue_state *queue)
{
	struct panfrost_fence *fence;

	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence)
		return ERR_PTR(-ENOMEM);

	fence->dev = pfdev->ddev;
	fence->queue = js_num;
	fence->seqno = ++queue->emit_seqno;
	dma_fence_init(&fence->base, &panfrost_fence_ops, &pfdev->js->job_lock,
		       queue->fence_context, fence->seqno);

	return &fence->base;
}

int panfrost_job_get_slot(struct panfrost_job *job)
{
	/* JS0: fragment jobs.
	 * JS1: vertex/tiler jobs
	 * JS2: compute jobs
	 */
	if (job->requirements & PANFROST_JD_REQ_FS)
		return 0;

/* Not exposed to userspace yet */
#if 0
	if (job->requirements & PANFROST_JD_REQ_ONLY_COMPUTE) {
		if ((job->requirements & PANFROST_JD_REQ_CORE_GRP_MASK) &&
		    (job->pfdev->features.nr_core_groups == 2))
			return 2;
		if (panfrost_has_hw_issue(job->pfdev, HW_ISSUE_8987))
			return 2;
	}
#endif
	return 1;
}

static void panfrost_job_write_affinity(struct panfrost_device *pfdev,
					u32 requirements,
					int js)
{
	u64 affinity;

	/*
	 * Use all cores for now.
	 * Eventually we may need to support tiler only jobs and h/w with
	 * multiple (2) coherent core groups
	 */
	affinity = pfdev->features.shader_present;

	job_write(pfdev, JS_AFFINITY_NEXT_LO(js), lower_32_bits(affinity));
	job_write(pfdev, JS_AFFINITY_NEXT_HI(js), upper_32_bits(affinity));
}

static u32
panfrost_get_job_chain_flag(const struct panfrost_job *job)
{
	return job->chain_flag ? JS_CONFIG_JOB_CHAIN_FLAG : 0;
}

static struct panfrost_job *
panfrost_dequeue_job(struct panfrost_device *pfdev, int slot)
{
	struct panfrost_job *job = pfdev->jobs[slot][0];

	WARN_ON(!job);

	if (job->is_profiled && job->engine_usage) {
		job->engine_usage->elapsed_ns[slot] +=
			ktime_to_ns(ktime_sub(ktime_get(), job->start_time));
		job->engine_usage->cycles[slot] +=
			panfrost_cycle_counter_read(pfdev) - job->start_cycles;
	}

	if (job->requirements & PANFROST_JD_REQ_CYCLE_COUNT || job->is_profiled)
		panfrost_cycle_counter_put(pfdev);

	pfdev->jobs[slot][0] = pfdev->jobs[slot][1];
	pfdev->jobs[slot][1] = NULL;
	if (pfdev->jobs[slot][0])
		pfdev->jobs[slot][0]->start_jiffies = jiffies;

	return job;
}

/* Put a job in front of (or behind) the waiting jobs of its own priority. */
static void panfrost_wait_job(struct panfrost_device *pfdev, int slot,
			      struct panfrost_job *job, bool front)
{
	struct panfrost_job **waiting = pfdev->js->waiting[slot];
	int pos = 0, i;

	while (pos < MAX_WAITING_JOBS && waiting[pos] &&
	       (waiting[pos]->high_prio > job->high_prio ||
		(!front && waiting[pos]->high_prio == job->high_prio)))
		pos++;

	if (WARN_ON(pos == MAX_WAITING_JOBS || waiting[MAX_WAITING_JOBS - 1]))
		return;

	for (i = MAX_WAITING_JOBS - 1; i > pos; i--)
		waiting[i] = waiting[i - 1];
	waiting[pos] = job;
}

static struct panfrost_job *
panfrost_unwait_job(struct panfrost_device *pfdev, int slot, int pos)
{
	struct panfrost_job **waiting = pfdev->js->waiting[slot];
	struct panfrost_job *job = waiting[pos];

	for (; pos < MAX_WAITING_JOBS - 1; pos++)
		waiting[pos] = waiting[pos + 1];
	waiting[pos] = NULL;

	return job;
}

/*
 * A job can use up its time because of another one: it is behind that one in
 * its slot, was stopped for it, or shares the shader cores with it. Resetting
 * the GPU for such a job cancels the wrong one, and the one that hangs is
 * submitted again. Only the job that has been running for the longest is
 * blamed. The timeout of the others starts again, and that one has its own.
 */
static bool panfrost_job_is_held_up(struct panfrost_device *pfdev, int slot,
				    struct panfrost_job *job)
{
	struct panfrost_job *running = pfdev->jobs[slot][0];
	int i;

	lockdep_assert_held(&pfdev->js->job_lock);

	if (running != job) {
		if (!running)
			return false;
		if (pfdev->jobs[slot][1] == job)
			return true;
		for (i = 0; i < MAX_WAITING_JOBS; i++)
			if (pfdev->js->waiting[slot][i] == job)
				return true;
		return false;
	}

	if (job->was_stopped &&
	    time_before(jiffies, job->start_jiffies + msecs_to_jiffies(JOB_TIMEOUT_MS)))
		return true;

	for (i = 0; i < NUM_JOB_SLOTS; i++) {
		running = pfdev->jobs[i][0];
		if (running && time_before(running->start_jiffies, job->start_jiffies))
			return true;
	}

	return false;
}

/* Give a job to the slot: it runs now, or after the one that is running. */
static int panfrost_job_hw_submit(struct panfrost_job *job, int js)
{
	struct panfrost_device *pfdev = job->pfdev;
	struct panfrost_job *running = pfdev->jobs[js][0];
	u64 jc_head = job->jc;
	u32 cfg;
	int ret;

	ret = panfrost_mmu_as_get(pfdev, job->mmu);
	if (ret < 0)
		return ret;

	cfg = ret;

	panfrost_devfreq_record_busy(&pfdev->pfdevfreq);

	job_write(pfdev, JS_HEAD_NEXT_LO(js), lower_32_bits(jc_head));
	job_write(pfdev, JS_HEAD_NEXT_HI(js), upper_32_bits(jc_head));

	panfrost_job_write_affinity(pfdev, job->requirements, js);

	/* The two jobs of a slot must differ in it, or a stop can hit the wrong one */
	job->chain_flag = panfrost_has_hw_feature(pfdev, HW_FEATURE_JOBCHAIN_DISAMBIGUATION) &&
			  !(running && running->chain_flag);
	job->stopping = false;

	/* start MMU, medium priority, cache clean/flush on end, clean/flush on
	 * start */
	cfg |= JS_CONFIG_THREAD_PRI(8) |
		JS_CONFIG_START_FLUSH_CLEAN_INVALIDATE |
		JS_CONFIG_END_FLUSH_CLEAN_INVALIDATE |
		panfrost_get_job_chain_flag(job);

	if (panfrost_has_hw_feature(pfdev, HW_FEATURE_FLUSH_REDUCTION))
		cfg |= JS_CONFIG_ENABLE_FLUSH_REDUCTION;

	if (panfrost_has_hw_issue(pfdev, HW_ISSUE_10649))
		cfg |= JS_CONFIG_START_MMU;

	job_write(pfdev, JS_CONFIG_NEXT(js), cfg);

	if (panfrost_has_hw_feature(pfdev, HW_FEATURE_FLUSH_REDUCTION))
		job_write(pfdev, JS_FLUSH_ID_NEXT(js), job->flush_id);

	/* GO ! */

	pfdev->jobs[js][running ? 1 : 0] = job;
	job->is_profiled = pfdev->profile_mode;

	if (job->requirements & PANFROST_JD_REQ_CYCLE_COUNT ||
	    job->is_profiled)
		panfrost_cycle_counter_get(pfdev);

	if (job->is_profiled) {
		job->start_time = ktime_get();
		job->start_cycles = panfrost_cycle_counter_read(pfdev);
	}

	job->start_jiffies = jiffies;
	job_write(pfdev, JS_COMMAND_NEXT(js), JS_COMMAND_START);
	dev_dbg(pfdev->dev,
		"JS: Submitting atom %p to js[%d][%d] with head=0x%llx AS %d",
		job, js, running ? 1 : 0, jc_head, cfg & 0xf);

	return 0;
}

/*
 * Fill the slot from the waiting jobs, and if a high priority job is behind one
 * that is not, stop that one. The stopped job comes back as a failed job with
 * status STOPPED, and panfrost_job_handle_err() makes it wait to be resumed.
 */
static void panfrost_slot_update(struct panfrost_device *pfdev, int js)
{
	struct panfrost_job **waiting = pfdev->js->waiting[js];
	struct panfrost_job **jobs = pfdev->jobs[js];
	bool two = panfrost_has_hw_feature(pfdev, HW_FEATURE_JOBCHAIN_DISAMBIGUATION);
	u32 cmd;

	lockdep_assert_held(&pfdev->js->job_lock);

	/* The schedulers submit all jobs again after the reset */
	if (atomic_read(&pfdev->reset.pending))
		return;

	while (waiting[0] && (!jobs[0] || (two && !jobs[1]))) {
		struct panfrost_job *job;
		int ret;

		/*
		 * The slot takes a job from the NEXT registers as soon as it has
		 * none. If it is still busy with that, the interrupt of the job
		 * it is taking brings us back here.
		 */
		if (readl_poll_timeout_atomic(pfdev->iomem + JS_COMMAND_NEXT(js),
					      cmd, !cmd, 1, 100)) {
			WARN_ON(!jobs[0]);
			break;
		}

		job = panfrost_unwait_job(pfdev, js, 0);
		ret = panfrost_job_hw_submit(job, js);
		if (ret) {
			dma_fence_set_error(job->done_fence, ret);
			dma_fence_signal_locked(job->done_fence);
			pm_runtime_put_autosuspend(pfdev->dev);
		}
	}

	if (!jobs[0] || jobs[0]->high_prio || jobs[0]->stopping)
		return;

	if (!(jobs[1] && jobs[1]->high_prio) &&
	    !(waiting[0] && waiting[0]->high_prio))
		return;

	if (!two)
		cmd = JS_COMMAND_SOFT_STOP;
	else if (jobs[0]->chain_flag)
		cmd = JS_COMMAND_SOFT_STOP_1;
	else
		cmd = JS_COMMAND_SOFT_STOP_0;

	jobs[0]->stopping = true;
	job_write(pfdev, JS_COMMAND(js), cmd);
}

static int panfrost_acquire_object_fences(struct drm_gem_object **bos,
					  int bo_count, int bo_write_count,
					  struct drm_sched_job *job)
{
	int i, ret;

	for (i = 0; i < bo_count; i++) {
		ret = dma_resv_reserve_fences(bos[i]->resv, 1);
		if (ret)
			return ret;

		/* a written BO waits on every fence, a read-only one on writers */
		ret = drm_sched_job_add_implicit_dependencies(job, bos[i],
							      i < bo_write_count);
		if (ret)
			return ret;
	}

	return 0;
}

static void panfrost_attach_object_fences(struct drm_gem_object **bos,
					  int bo_count, int bo_write_count,
					  struct dma_fence *fence)
{
	int i;

	for (i = 0; i < bo_count; i++)
		dma_resv_add_fence(bos[i]->resv, fence,
				   i < bo_write_count ? DMA_RESV_USAGE_WRITE :
							DMA_RESV_USAGE_READ);
}

int panfrost_job_push(struct panfrost_job *job)
{
	struct panfrost_device *pfdev = job->pfdev;
	struct ww_acquire_ctx acquire_ctx;
	int ret = 0;

	ret = drm_gem_lock_reservations(job->bos, job->bo_count,
					    &acquire_ctx);
	if (ret)
		return ret;

	mutex_lock(&pfdev->sched_lock);
	drm_sched_job_arm(&job->base);

	job->render_done_fence = dma_fence_get(&job->base.s_fence->finished);

	ret = panfrost_acquire_object_fences(job->bos, job->bo_count,
					     job->bo_write_count, &job->base);
	if (ret) {
		mutex_unlock(&pfdev->sched_lock);
		goto unlock;
	}

	kref_get(&job->refcount); /* put by scheduler job completion */

	drm_sched_entity_push_job(&job->base);

	mutex_unlock(&pfdev->sched_lock);

	panfrost_attach_object_fences(job->bos, job->bo_count,
				      job->bo_write_count,
				      job->render_done_fence);

unlock:
	drm_gem_unlock_reservations(job->bos, job->bo_count, &acquire_ctx);

	return ret;
}

/*
 * Push the jobs of one SUBMIT_BATCH, all or none. They share jobs[0]'s BO
 * list, so its reservations are locked once. Every job is armed and given its
 * dependencies before any is pushed: the implicit fences of the BOs, and the
 * previous job's finished fence, which keeps the order separate pushes had,
 * where each job's fence was attached to the BOs before the next one read
 * them. A failure therefore leaves no job with the scheduler, and the caller
 * cleans up every one of them; an interrupted lock (-ERESTARTSYS) can restart
 * the ioctl without running any job twice.
 */
int panfrost_job_push_batch(struct panfrost_job **jobs, unsigned int count)
{
	struct panfrost_device *pfdev = jobs[0]->pfdev;
	struct drm_gem_object **bos = jobs[0]->bos;
	unsigned int bo_count = jobs[0]->bo_count;
	unsigned int bo_write_count = jobs[0]->bo_write_count;
	struct ww_acquire_ctx acquire_ctx;
	unsigned int i;
	int ret;

	ret = drm_gem_lock_reservations(bos, bo_count, &acquire_ctx);
	if (ret)
		return ret;

	/*
	 * Every job's finished fence is added to every BO, and the jobs run on
	 * different scheduler entities, so no job's fence replaces another's.
	 * Reserve a slot per job now: dma_resv_reserve_fences() does not add up
	 * across calls, so the per-job reservation below guarantees one slot,
	 * not count, and dma_resv_add_fence() BUGs when the list runs out.
	 */
	for (i = 0; i < bo_count; i++) {
		ret = dma_resv_reserve_fences(bos[i]->resv, count);
		if (ret)
			goto unlock;
	}

	mutex_lock(&pfdev->sched_lock);
	for (i = 0; i < count; i++) {
		drm_sched_job_arm(&jobs[i]->base);
		jobs[i]->render_done_fence =
			dma_fence_get(&jobs[i]->base.s_fence->finished);

		ret = panfrost_acquire_object_fences(bos, bo_count,
						     bo_write_count,
						     &jobs[i]->base);
		if (!ret && i)
			ret = drm_sched_job_add_dependency(&jobs[i]->base,
				dma_fence_get(jobs[i - 1]->render_done_fence));
		if (ret) {
			mutex_unlock(&pfdev->sched_lock);
			goto unlock;
		}
	}

	for (i = 0; i < count; i++) {
		kref_get(&jobs[i]->refcount); /* put by scheduler job completion */
		drm_sched_entity_push_job(&jobs[i]->base);
	}
	mutex_unlock(&pfdev->sched_lock);

	for (i = 0; i < count; i++)
		panfrost_attach_object_fences(bos, bo_count, bo_write_count,
					      jobs[i]->render_done_fence);

unlock:
	drm_gem_unlock_reservations(bos, bo_count, &acquire_ctx);

	return ret;
}

static void panfrost_job_cleanup(struct kref *ref)
{
	struct panfrost_job *job = container_of(ref, struct panfrost_job,
						refcount);
	unsigned int i;

	dma_fence_put(job->done_fence);
	dma_fence_put(job->render_done_fence);

	/* shared_bos: another job in the batch (SUBMIT_BATCH) owns
	 * bos/mappings -- only the owning job frees them. */
	if (!job->shared_bos) {
		if (job->mappings) {
			for (i = 0; i < job->bo_count; i++) {
				if (!job->mappings[i])
					break;

				atomic_dec(&job->mappings[i]->obj->gpu_usecount);
				panfrost_gem_mapping_put(job->mappings[i]);
			}
			kvfree(job->mappings);
		}

		if (job->bos) {
			for (i = 0; i < job->bo_count; i++)
				drm_gem_object_put(job->bos[i]);

			kvfree(job->bos);
		}
	}

	/*
	 * Release the ref taken on the SUBMIT_BATCH owner (see
	 * panfrost_ioctl_submit_batch): now that this secondary is gone, the
	 * owner (and the shared bos/mappings arrays) may be freed.  Done after
	 * this job's own teardown; the put may recursively clean up the owner.
	 */
	if (job->shared_owner)
		panfrost_job_put(job->shared_owner);

	/*
	 * The job's own reference on its address space. BO mappings hold one
	 * each, but a job that names no BO has none, and the file can close
	 * while the job is still queued or on the hardware.
	 */
	if (job->mmu)
		panfrost_mmu_ctx_put(job->mmu);

	panfrost_jm_ctx_put(job->ctx);
	kfree(job);
}

void panfrost_job_put(struct panfrost_job *job)
{
	kref_put(&job->refcount, panfrost_job_cleanup);
}

static void panfrost_job_free(struct drm_sched_job *sched_job)
{
	struct panfrost_job *job = to_panfrost_job(sched_job);

	drm_sched_job_cleanup(sched_job);

	panfrost_job_put(job);
}

static struct dma_fence *panfrost_job_run(struct drm_sched_job *sched_job)
{
	struct panfrost_job *job = to_panfrost_job(sched_job);
	struct panfrost_device *pfdev = job->pfdev;
	int slot = panfrost_job_get_slot(job);
	struct panfrost_queue_state *queue =
		container_of(sched_job->sched, struct panfrost_queue_state, sched);
	struct dma_fence *fence = NULL;
	int ret;

	if (job->ctx->destroyed)
		return ERR_PTR(-ECANCELED);

	if (unlikely(job->base.s_fence->finished.error))
		return NULL;

	/* Nothing to execute: can happen if the job has finished while
	 * we were resetting the GPU.
	 */
	if (!job->jc)
		return NULL;

	fence = panfrost_fence_create(pfdev, slot, queue);
	if (IS_ERR(fence))
		return fence;

	if (job->done_fence)
		dma_fence_put(job->done_fence);
	job->done_fence = dma_fence_get(fence);

	ret = pm_runtime_get_sync(pfdev->dev);
	if (ret < 0) {
		pm_runtime_put_autosuspend(pfdev->dev);
		dma_fence_put(fence);
		return ERR_PTR(ret);
	}

	job->high_prio = queue == &pfdev->js->queue[slot][PANFROST_QUEUE_HIGH];
	job->was_stopped = false;

	spin_lock(&pfdev->js->job_lock);
	panfrost_wait_job(pfdev, slot, job, false);
	panfrost_slot_update(pfdev, slot);
	spin_unlock(&pfdev->js->job_lock);

	return fence;
}

void panfrost_job_enable_interrupts(struct panfrost_device *pfdev)
{
	int j;
	u32 irq_mask = 0;

	clear_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended);

	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		irq_mask |= MK_JS_MASK(j);
	}

	job_write(pfdev, JOB_INT_CLEAR, irq_mask);
	job_write(pfdev, JOB_INT_MASK, irq_mask);
}

void panfrost_job_suspend_irq(struct panfrost_device *pfdev)
{
	set_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended);

	job_write(pfdev, JOB_INT_MASK, 0);
	synchronize_irq(pfdev->js->irq);
}

static void panfrost_job_handle_err(struct panfrost_device *pfdev,
				    struct panfrost_job *job,
				    unsigned int js)
{
	u32 js_status = job_read(pfdev, JS_STATUS(js));
	const char *exception_name = panfrost_exception_name(js_status);
	bool signal_fence = true;

	if (!panfrost_exception_is_fault(js_status)) {
		dev_dbg(pfdev->dev, "js event, js=%d, status=%s, head=0x%x, tail=0x%x",
			js, exception_name,
			job_read(pfdev, JS_HEAD_LO(js)),
			job_read(pfdev, JS_TAIL_LO(js)));
	} else {
		dev_err(pfdev->dev, "js fault, js=%d, status=%s, head=0x%x, tail=0x%x",
			js, exception_name,
			job_read(pfdev, JS_HEAD_LO(js)),
			job_read(pfdev, JS_TAIL_LO(js)));

		/* The two words above are JS_HEAD_LO/JS_TAIL_LO -- the job descriptor we submitted -- so
		 * they cannot say which access faulted. The MMU latched that address; its own handler prints
		 * it once and then sets as_faulty_mask and disables the AS, so every later job on that AS
		 * faults with no address printed anywhere. Read the latched pair here (read-only: no lock,
		 * no interrupt clear, no AS state) and print it beside head, so a reader can tie the access
		 * to THIS job by head == jc rather than by where the line landed in the console.
		 */
		u32 fault_status = 0;
		u64 fault_addr = 0;
		int as = job->mmu ? job->mmu->as : -1;

		panfrost_mmu_read_latched_fault(pfdev, as, &fault_status, &fault_addr);
		dev_err(pfdev->dev, "js fault addr, js=%d, as=%d, status=%s, fault_status=0x%x, fault_addr=0x%016llx, head_eq_jc=%d",
			js, as, exception_name, fault_status, fault_addr,
			job_read(pfdev, JS_HEAD_LO(js)) == (u32)job->jc ? 1 : 0);
	}

	if (js_status == DRM_PANFROST_EXCEPTION_STOPPED && job->ctx->destroyed) {
		/* Stopped for another job before the hard stop could reach it */
		dma_fence_set_error(job->done_fence, -ECANCELED);
		job->jc = 0;
	} else if (js_status == DRM_PANFROST_EXCEPTION_STOPPED &&
		   job_read(pfdev, JS_HEAD_LO(js)) != job_read(pfdev, JS_TAIL_LO(js))) {
		/* A job that can be resumed has both on the job it stopped at */
		dev_err(pfdev->dev, "js=%d stopped at 0x%x with tail 0x%x, cannot resume\n",
			js, job_read(pfdev, JS_HEAD_LO(js)),
			job_read(pfdev, JS_TAIL_LO(js)));
		dma_fence_set_error(job->done_fence, -EINVAL);
		job->jc = 0;
	} else if (js_status == DRM_PANFROST_EXCEPTION_STOPPED) {
		/* Update the job head so we can resume */
		job->jc = job_read(pfdev, JS_TAIL_LO(js)) |
			  ((u64)job_read(pfdev, JS_TAIL_HI(js)) << 32);

		/* The job will be resumed, don't signal the fence */
		signal_fence = false;
	} else if (js_status == DRM_PANFROST_EXCEPTION_TERMINATED) {
		/* Job has been hard-stopped, flag it as canceled */
		dma_fence_set_error(job->done_fence, -ECANCELED);
		job->jc = 0;
	} else if (panfrost_exception_is_fault(js_status)) {
		/* We might want to provide finer-grained error code based on
		 * the exception type, but unconditionally setting to EINVAL
		 * is good enough for now.
		 */
		dma_fence_set_error(job->done_fence, -EINVAL);
		job->jc = 0;
	}

	panfrost_mmu_as_put(pfdev, job->mmu);
	panfrost_devfreq_record_idle(&pfdev->pfdevfreq);

	if (!signal_fence && !atomic_read(&pfdev->reset.pending)) {
		/* It keeps its runtime PM reference until it is done */
		job->was_stopped = true;
		panfrost_wait_job(pfdev, js, job, true);
		return;
	}

	if (signal_fence)
		dma_fence_signal_locked(job->done_fence);

	pm_runtime_put_autosuspend(pfdev->dev);

	if (panfrost_exception_needs_reset(pfdev, js_status))
		panfrost_device_schedule_reset(pfdev);
}

static void panfrost_job_handle_done(struct panfrost_device *pfdev,
				     struct panfrost_job *job)
{
	/* Set ->jc to 0 to avoid re-submitting an already finished job (can
	 * happen when we receive the DONE interrupt while doing a GPU reset).
	 */
	job->jc = 0;
	panfrost_mmu_as_put(pfdev, job->mmu);
	panfrost_devfreq_record_idle(&pfdev->pfdevfreq);

	dma_fence_signal_locked(job->done_fence);
	pm_runtime_put_autosuspend(pfdev->dev);
}

/*
 * Has the job that is left in the slot ended without an interrupt? A job that
 * ends just as the interrupt of the one before it is cleared can lose its own
 * to that clear, while JOB_INT_JS_STATE was sampled with the job still active.
 * So look at the slot itself: it has nothing to take, runs nothing and has
 * nothing to report. The slot may be about to start the job, so it has to stay
 * like that for a while.
 */
static bool panfrost_job_end_is_lost(struct panfrost_device *pfdev, int js)
{
	int i;

	/* The jobs that were taken off the slot are idle, but have not ended */
	if (atomic_read(&pfdev->reset.pending))
		return false;

	for (i = 0; i < 10; i++) {
		if (job_read(pfdev, JS_COMMAND_NEXT(js)) ||
		    job_read(pfdev, JS_STATUS(js)) == DRM_PANFROST_EXCEPTION_ACTIVE ||
		    job_read(pfdev, JOB_INT_RAWSTAT) & MK_JS_MASK(js))
			return false;
		udelay(1);
	}

	dev_dbg(pfdev->dev, "js=%d lost the end of a job, status=0x%x\n",
		js, job_read(pfdev, JS_STATUS(js)));

	return true;
}

static void panfrost_job_handle_irq(struct panfrost_device *pfdev, u32 status)
{
	struct panfrost_job *done[NUM_JOB_SLOTS][2] = {};
	struct panfrost_job *failed[NUM_JOB_SLOTS] = {};
	u32 js_state = 0, js_events = 0;
	unsigned int i, j;

	/* First we collect all failed/done jobs. */
	while (status) {
		u32 js_state_mask = 0;

		for (j = 0; j < NUM_JOB_SLOTS; j++) {
			if (status & MK_JS_MASK(j))
				js_state_mask |= MK_JS_MASK(j);

			if (status & JOB_INT_MASK_DONE(j)) {
				if (done[j][0])
					done[j][1] = panfrost_dequeue_job(pfdev, j);
				else
					done[j][0] = panfrost_dequeue_job(pfdev, j);
			}

			if (status & JOB_INT_MASK_ERR(j)) {
				/* Cancel the next submission. Will be submitted
				 * after we're done handling this failure if
				 * there's no reset pending.
				 */
				job_write(pfdev, JS_COMMAND_NEXT(j), JS_COMMAND_NOP);
				failed[j] = panfrost_dequeue_job(pfdev, j);
			}
		}

		/* JS_STATE is sampled when JOB_INT_CLEAR is written.
		 * For each BIT(slot) or BIT(slot + 16) bit written to
		 * JOB_INT_CLEAR, the corresponding bits in JS_STATE
		 * (BIT(slot) and BIT(slot + 16)) are updated, but this
		 * is racy. If we only have one job done at the time we
		 * read JOB_INT_RAWSTAT but the second job fails before we
		 * clear the status, we end up with a status containing
		 * only the DONE bit and consider both jobs as DONE since
		 * JS_STATE reports both NEXT and CURRENT as inactive.
		 * To prevent that, let's repeat this clear+read steps
		 * until status is 0.
		 */
		job_write(pfdev, JOB_INT_CLEAR, status);
		js_state &= ~js_state_mask;
		js_state |= job_read(pfdev, JOB_INT_JS_STATE) & js_state_mask;
		js_events |= status;
		status = job_read(pfdev, JOB_INT_RAWSTAT);
	}

	/* Then we handle the dequeued jobs. */
	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		if (!(js_events & MK_JS_MASK(j)))
			continue;

		if (failed[j]) {
			panfrost_job_handle_err(pfdev, failed[j], j);
		} else if (pfdev->jobs[j][0] &&
			   (!(js_state & MK_JS_MASK(j)) ||
			    panfrost_job_end_is_lost(pfdev, j))) {
			/* When the current job doesn't fail, the JM dequeues
			 * the next job without waiting for an ACK, this means
			 * we can have 2 jobs dequeued and only catch the
			 * interrupt when the second one is done. If both slots
			 * are inactive, but one job remains in pfdev->jobs[j],
			 * consider it done. Of course that doesn't apply if a
			 * failure happened since we cancelled execution of the
			 * job in _NEXT (see above).
			 */
			if (WARN_ON(!done[j][0]))
				done[j][0] = panfrost_dequeue_job(pfdev, j);
			else
				done[j][1] = panfrost_dequeue_job(pfdev, j);
		}

		for (i = 0; i < ARRAY_SIZE(done[0]) && done[j][i]; i++)
			panfrost_job_handle_done(pfdev, done[j][i]);
	}

	/* And finally we requeue jobs that were waiting in the second slot
	 * and have been stopped if we detected a failure on the first slot,
	 * and give the slot its next jobs.
	 */
	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		struct panfrost_job *next = pfdev->jobs[j][0];

		if (!(js_events & MK_JS_MASK(j)))
			continue;

		if (failed[j] && next) {
			struct panfrost_job *first = pfdev->js->waiting[j][0];

			if (next->jc == 0) {
				/* The job was cancelled, signal the fence now */
				struct panfrost_job *canceled = panfrost_dequeue_job(pfdev, j);

				dma_fence_set_error(canceled->done_fence, -ECANCELED);
				panfrost_job_handle_done(pfdev, canceled);
			} else if (atomic_read(&pfdev->reset.pending)) {
				/* The schedulers submit it again after the reset */
			} else if (first && (first->high_prio || first->was_stopped) &&
				   !next->high_prio) {
				/* It did not start, and it is not its turn now */
				if (next->requirements & PANFROST_JD_REQ_CYCLE_COUNT ||
				    next->is_profiled)
					panfrost_cycle_counter_put(pfdev);
				panfrost_mmu_as_put(pfdev, next->mmu);
				panfrost_devfreq_record_idle(&pfdev->pfdevfreq);
				pfdev->jobs[j][0] = NULL;
				panfrost_wait_job(pfdev, j, next, false);
			} else {
				/* Requeue the job we removed */
				job_write(pfdev, JS_COMMAND_NEXT(j), JS_COMMAND_START);
			}
		}

		panfrost_slot_update(pfdev, j);
	}
}

static void panfrost_job_handle_irqs(struct panfrost_device *pfdev)
{
	u32 status = job_read(pfdev, JOB_INT_RAWSTAT);

	while (status) {
		pm_runtime_mark_last_busy(pfdev->dev);

		spin_lock(&pfdev->js->job_lock);
		panfrost_job_handle_irq(pfdev, status);
		spin_unlock(&pfdev->js->job_lock);
		status = job_read(pfdev, JOB_INT_RAWSTAT);
	}
}

/*
 * The slots with a job that is still running. JOB_INT_JS_STATE cannot tell: a
 * slot's bits in it only change when an interrupt of that slot is cleared, so a
 * job that started after that looks idle.
 */
static u32 panfrost_active_slots(struct panfrost_device *pfdev)
{
	u32 active = 0;
	unsigned int i;

	for (i = 0; i < NUM_JOB_SLOTS; i++) {
		if (job_read(pfdev, JS_STATUS(i)) == DRM_PANFROST_EXCEPTION_ACTIVE)
			active |= BIT(i);
	}

	return active;
}

/*
 * The job that timed out may only have waited for the shader cores, behind a
 * job of another slot that does not end. Neither of them stops when it is told
 * to: the one that waits has to get the cores first. So take the jobs of the
 * other slots off the GPU, one after the other. If that lets the job that timed
 * out stop, the job that was taken off is the one that hangs.
 *
 * A job that was taken off for nothing is not lost: its interrupt is dropped,
 * so it stays in pfdev->jobs and is submitted again after the reset.
 */
static struct drm_sched_job *
panfrost_hanging_job(struct panfrost_device *pfdev, struct drm_sched_job *bad,
		     u32 active)
{
	int slot = panfrost_job_get_slot(to_panfrost_job(bad));
	struct drm_sched_job *hanging = bad;
	unsigned int i;
	u32 status;

	if (!(active & BIT(slot)))
		return bad;

	for (i = 0; i < NUM_JOB_SLOTS && hanging == bad; i++) {
		if (i == slot || !(active & BIT(i)) || !pfdev->jobs[i][0])
			continue;

		job_write(pfdev, JS_COMMAND(i), JS_COMMAND_HARD_STOP);
		if (!readl_poll_timeout(pfdev->iomem + JS_STATUS(slot), status,
					status != DRM_PANFROST_EXCEPTION_ACTIVE,
					10, 20000)) {
			hanging = &pfdev->jobs[i][0]->base;
			dev_err(pfdev->dev, "js=%d only waited for the job of js=%d, which hangs\n",
				slot, i);
		}

		if (job_read(pfdev, JS_STATUS(i)) == DRM_PANFROST_EXCEPTION_TERMINATED)
			job_write(pfdev, JOB_INT_CLEAR, MK_JS_MASK(i));
	}

	return hanging;
}

static void
panfrost_reset(struct panfrost_device *pfdev,
	       struct drm_sched_job *bad)
{
	struct panfrost_queue_state *q;
	u32 active;
	unsigned int i, j;
	bool cookie;
	int ret;

	if (!atomic_read(&pfdev->reset.pending))
		return;

	/* Stop the schedulers.
	 *
	 * FIXME: We temporarily get out of the dma_fence_signalling section
	 * because the cleanup path generate lockdep splats when taking locks
	 * to release job resources. We should rework the code to follow this
	 * pattern:
	 *
	 *	try_lock
	 *	if (locked)
	 *		release
	 *	else
	 *		schedule_work_to_release_later
	 */
	for_each_queue(pfdev->js, q)
		drm_sched_stop(&q->sched, bad);

	cookie = dma_fence_begin_signalling();

	/* Mask job interrupts and synchronize to make sure we won't be
	 * interrupted during our reset.
	 */
	job_write(pfdev, JOB_INT_MASK, 0);
	synchronize_irq(pfdev->js->irq);

	for (i = 0; i < NUM_JOB_SLOTS; i++) {
		/* Cancel the next job and soft-stop the running job. */
		job_write(pfdev, JS_COMMAND_NEXT(i), JS_COMMAND_NOP);
		job_write(pfdev, JS_COMMAND(i), JS_COMMAND_SOFT_STOP);
	}

	/* Wait at most 10ms for soft-stops to complete */
	ret = read_poll_timeout(panfrost_active_slots, active, !active, 10, 10000,
				false, pfdev);

	if (ret)
		dev_err(pfdev->dev, "Soft-stop failed\n");

	/* Handle the remaining interrupts before we reset. */
	panfrost_job_handle_irqs(pfdev);

	if (bad) {
		bad = panfrost_hanging_job(pfdev, bad, active);
		panfrost_job_handle_irqs(pfdev);
	}

	/* Remaining interrupts have been handled, but we might still have
	 * stuck jobs. Let's make sure the PM counters stay balanced by
	 * manually calling pm_runtime_put_noidle() and
	 * panfrost_devfreq_record_idle() for each stuck job.
	 * Let's also make sure the cycle counting register's refcnt is
	 * kept balanced to prevent it from running forever
	 */
	spin_lock(&pfdev->js->job_lock);
	for (i = 0; i < NUM_JOB_SLOTS; i++) {
		for (j = 0; j < ARRAY_SIZE(pfdev->jobs[0]) && pfdev->jobs[i][j]; j++) {
			if (pfdev->jobs[i][j]->requirements & PANFROST_JD_REQ_CYCLE_COUNT ||
			    pfdev->jobs[i][j]->is_profiled)
				panfrost_cycle_counter_put(pfdev->jobs[i][j]->pfdev);
			pm_runtime_put_noidle(pfdev->dev);
			panfrost_devfreq_record_idle(&pfdev->pfdevfreq);
		}
		for (j = 0; j < MAX_WAITING_JOBS && pfdev->js->waiting[i][j]; j++)
			pm_runtime_put_noidle(pfdev->dev);
	}
	memset(pfdev->jobs, 0, sizeof(pfdev->jobs));
	memset(pfdev->js->waiting, 0, sizeof(pfdev->js->waiting));
	spin_unlock(&pfdev->js->job_lock);

	/* Before the jobs are submitted again, or this one is as well */
	if (bad)
		drm_sched_increase_karma(bad);

	/* Proceed with reset now. */
	panfrost_device_reset(pfdev);

	/* panfrost_device_reset() unmasks job interrupts, but we want to
	 * keep them masked a bit longer.
	 */
	job_write(pfdev, JOB_INT_MASK, 0);

	/* GPU has been reset, we can clear the reset pending bit. */
	atomic_set(&pfdev->reset.pending, 0);

	/* Now resubmit jobs that were previously queued but didn't have a
	 * chance to finish.
	 * FIXME: We temporarily get out of the DMA fence signalling section
	 * while resubmitting jobs because the job submission logic will
	 * allocate memory with the GFP_KERNEL flag which can trigger memory
	 * reclaim and exposes a lock ordering issue.
	 */
	dma_fence_end_signalling(cookie);
	for_each_queue(pfdev->js, q)
		drm_sched_resubmit_jobs(&q->sched);
	cookie = dma_fence_begin_signalling();

	/* Restart the schedulers */
	for_each_queue(pfdev->js, q)
		drm_sched_start(&q->sched, 0);

	/* Re-enable job interrupts now that everything has been restarted. */
	job_write(pfdev, JOB_INT_MASK,
		  GENMASK(16 + NUM_JOB_SLOTS - 1, 16) |
		  GENMASK(NUM_JOB_SLOTS - 1, 0));

	dma_fence_end_signalling(cookie);
}

static enum drm_gpu_sched_stat panfrost_job_timedout(struct drm_sched_job
						     *sched_job)
{
	struct panfrost_job *job = to_panfrost_job(sched_job);
	struct panfrost_device *pfdev = job->pfdev;
	int js = panfrost_job_get_slot(job);
	bool held_up;

	/*
	 * If the GPU managed to complete this jobs fence, the timeout has
	 * fired before free-job worker. The timeout is spurious, so bail out.
	 */
	if (dma_fence_is_signaled(job->done_fence))
		return DRM_GPU_SCHED_STAT_NO_HANG;

	/*
	 * Panfrost IRQ handler may take a long time to process an interrupt
	 * if there is another IRQ handler hogging the processing.
	 * For example, the HDMI encoder driver might be stuck in the IRQ
	 * handler for a significant time in a case of bad cable connection.
	 * In order to catch such cases and not report spurious Panfrost
	 * job timeouts, synchronize the IRQ handler and re-check the fence
	 * status.
	 */
	synchronize_irq(pfdev->js->irq);

	if (dma_fence_is_signaled(job->done_fence)) {
		dev_warn(pfdev->dev, "unexpectedly high interrupt latency\n");
		return DRM_GPU_SCHED_STAT_NO_HANG;
	}

	spin_lock(&pfdev->js->job_lock);
	held_up = panfrost_job_is_held_up(pfdev, js, job);
	spin_unlock(&pfdev->js->job_lock);
	if (held_up)
		return DRM_GPU_SCHED_STAT_NO_HANG;

	dev_err(pfdev->dev, "gpu sched timeout, js=%d, config=0x%x, status=0x%x, head=0x%x, tail=0x%x, sched_job=%p",
		js,
		job_read(pfdev, JS_CONFIG(js)),
		job_read(pfdev, JS_STATUS(js)),
		job_read(pfdev, JS_HEAD_LO(js)),
		job_read(pfdev, JS_TAIL_LO(js)),
		sched_job);

	panfrost_core_dump(job);

	atomic_set(&pfdev->reset.pending, 1);
	panfrost_reset(pfdev, sched_job);

	return DRM_GPU_SCHED_STAT_RESET;
}

static void panfrost_reset_work(struct work_struct *work)
{
	struct panfrost_device *pfdev;

	pfdev = container_of(work, struct panfrost_device, reset.work);
	panfrost_reset(pfdev, NULL);
}

static const struct drm_sched_backend_ops panfrost_sched_ops = {
	.run_job = panfrost_job_run,
	.timedout_job = panfrost_job_timedout,
	.free_job = panfrost_job_free
};

static irqreturn_t panfrost_job_irq_handler_thread(int irq, void *data)
{
	struct panfrost_device *pfdev = data;

	panfrost_job_handle_irqs(pfdev);

	/* Enable interrupts only if we're not about to get suspended */
	if (!test_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended))
		job_write(pfdev, JOB_INT_MASK,
			  GENMASK(16 + NUM_JOB_SLOTS - 1, 16) |
			  GENMASK(NUM_JOB_SLOTS - 1, 0));

	return IRQ_HANDLED;
}

static irqreturn_t panfrost_job_irq_handler(int irq, void *data)
{
	struct panfrost_device *pfdev = data;
	u32 status;

	if (test_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended))
		return IRQ_NONE;

	status = job_read(pfdev, JOB_INT_STAT);
	if (!status)
		return IRQ_NONE;

	job_write(pfdev, JOB_INT_MASK, 0);
	return IRQ_WAKE_THREAD;
}

int panfrost_job_init(struct panfrost_device *pfdev)
{
	struct drm_sched_init_args args = {
		.ops = &panfrost_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.timeout = msecs_to_jiffies(JOB_TIMEOUT_MS),
		.dev = pfdev->dev,
	};
	struct panfrost_queue_state *q;
	struct panfrost_job_slot *js;
	int ret, j;

	pfdev->js = js = devm_kzalloc(pfdev->dev, sizeof(*js), GFP_KERNEL);
	if (!js)
		return -ENOMEM;

	INIT_WORK(&pfdev->reset.work, panfrost_reset_work);
	spin_lock_init(&js->job_lock);
	init_rwsem(&pfdev->reset.lock);

	js->irq = platform_get_irq_byname(to_platform_device(pfdev->dev), "job");
	if (js->irq < 0)
		return js->irq;

	ret = devm_request_threaded_irq(pfdev->dev, js->irq,
					panfrost_job_irq_handler,
					panfrost_job_irq_handler_thread,
					IRQF_SHARED, KBUILD_MODNAME "-job",
					pfdev);
	if (ret) {
		dev_err(pfdev->dev, "failed to request job irq");
		return ret;
	}

	pfdev->reset.wq = alloc_ordered_workqueue("panfrost-reset", 0);
	if (!pfdev->reset.wq)
		return -ENOMEM;
	args.timeout_wq = pfdev->reset.wq;

	for_each_queue(js, q) {
		j = q - &js->queue[0][0];
		q->fence_context = dma_fence_context_alloc(1);
		args.name = panfrost_queue_names[j / NUM_QUEUE_PRIOS][j % NUM_QUEUE_PRIOS];

		/* All GPUs have two entries per queue, but without jobchain
		 * disambiguation stopping the right job in the close path is
		 * tricky, so let's just advertise one entry in that case.
		 */
		args.credit_limit = 1;
		if (j % NUM_QUEUE_PRIOS == PANFROST_QUEUE_NORMAL &&
		    panfrost_has_hw_feature(pfdev, HW_FEATURE_JOBCHAIN_DISAMBIGUATION))
			args.credit_limit = 2;

		ret = drm_sched_init(&q->sched, &args);
		if (ret) {
			dev_err(pfdev->dev, "Failed to create scheduler: %d.", ret);
			goto err_sched;
		}
	}

	panfrost_job_enable_interrupts(pfdev);

	return 0;

err_sched:
	while (q-- > &js->queue[0][0])
		drm_sched_fini(&q->sched);

	destroy_workqueue(pfdev->reset.wq);
	return ret;
}

/*
 * A job's end is an interrupt, and what follows it (the next job, a program that
 * waits) starts on the CPU that takes it. If that CPU is in a deep idle state,
 * the wake-up can cost as much time as a whole frame. The idle governor cannot
 * see the interrupt coming, so set a limit for as long as the GPU is on.
 */
void panfrost_job_hold_irq_cpu(struct panfrost_device *pfdev)
{
	struct dev_pm_qos_request *req = &pfdev->js->irq_cpu_qos;
	unsigned int us = min_t(unsigned int, READ_ONCE(irq_latency_us), S32_MAX);
	const struct cpumask *mask;
	struct device *cpu = NULL;

	if (!us)
		return;

	mask = irq_get_effective_affinity_mask(pfdev->js->irq);
	if (mask && !cpumask_empty(mask))
		cpu = get_cpu_device(cpumask_first(mask));

	if (dev_pm_qos_request_active(req)) {
		if (req->dev == cpu) {
			dev_pm_qos_update_request(req, us);
			return;
		}
		dev_pm_qos_remove_request(req);
	}

	if (cpu)
		dev_pm_qos_add_request(cpu, req, DEV_PM_QOS_RESUME_LATENCY, us);
}

void panfrost_job_release_irq_cpu(struct panfrost_device *pfdev)
{
	struct dev_pm_qos_request *req = &pfdev->js->irq_cpu_qos;

	if (dev_pm_qos_request_active(req))
		dev_pm_qos_update_request(req, PM_QOS_RESUME_LATENCY_NO_CONSTRAINT);
}

void panfrost_job_fini(struct panfrost_device *pfdev)
{
	struct panfrost_queue_state *q;

	job_write(pfdev, JOB_INT_MASK, 0);

	for_each_queue(pfdev->js, q)
		drm_sched_fini(&q->sched);

	cancel_work_sync(&pfdev->reset.work);
	destroy_workqueue(pfdev->reset.wq);

	if (dev_pm_qos_request_active(&pfdev->js->irq_cpu_qos))
		dev_pm_qos_remove_request(&pfdev->js->irq_cpu_qos);
}

int panfrost_job_open(struct drm_file *file)
{
	struct panfrost_file_priv *panfrost_priv = file->driver_priv;
	int ret;

	struct drm_panfrost_jm_ctx_create default_jm_ctx = {
		.priority = PANFROST_JM_CTX_PRIORITY_MEDIUM,
	};

	xa_init_flags(&panfrost_priv->jm_ctxs, XA_FLAGS_ALLOC);

	ret = panfrost_jm_ctx_create(file, &default_jm_ctx);
	if (ret)
		return ret;

	/* We expect the default context to be assigned handle 0. */
	if (WARN_ON(default_jm_ctx.handle))
		return -EINVAL;

	return 0;
}

void panfrost_job_close(struct drm_file *file)
{
	struct panfrost_file_priv *panfrost_priv = file->driver_priv;
	struct panfrost_jm_ctx *jm_ctx;
	unsigned long i;

	xa_for_each(&panfrost_priv->jm_ctxs, i, jm_ctx)
		panfrost_jm_ctx_destroy(file, i);

	xa_destroy(&panfrost_priv->jm_ctxs);
}

int panfrost_job_is_idle(struct panfrost_device *pfdev)
{
	struct panfrost_queue_state *q;

	for_each_queue(pfdev->js, q) {
		/* If there are any jobs in the HW queue, we're not idle */
		if (atomic_read(&q->sched.credit_count))
			return false;
	}

	return true;
}

void panfrost_job_resume_queues(struct panfrost_device *pfdev)
{
	struct panfrost_queue_state *q;

	for_each_queue(pfdev->js, q)
		drm_sched_wqueue_start(&q->sched);
}

/*
 * Stop pushing jobs to the slots and wait for the ones already there
 * (at most credit_limit a slot); the jobs still queued stay queued. A
 * job that never finishes is the scheduler's to time out and reset
 * within JOB_TIMEOUT_MS, so wait a second past that, then restart the
 * queues and give up.
 */
int panfrost_job_suspend_queues(struct panfrost_device *pfdev)
{
	struct panfrost_queue_state *q;
	int idle, ret;

	for_each_queue(pfdev->js, q)
		drm_sched_wqueue_stop(&q->sched);

	ret = read_poll_timeout(panfrost_job_is_idle, idle, idle,
				USEC_PER_MSEC, (JOB_TIMEOUT_MS + 1000) * USEC_PER_MSEC,
				false, pfdev);
	if (ret)
		panfrost_job_resume_queues(pfdev);

	return ret;
}

static void panfrost_jm_ctx_release(struct kref *kref)
{
	struct panfrost_jm_ctx *jm_ctx = container_of(kref, struct panfrost_jm_ctx, refcnt);

	WARN_ON(!jm_ctx->destroyed);

	for (u32 i = 0; i < ARRAY_SIZE(jm_ctx->slot_entity); i++)
		drm_sched_entity_destroy(&jm_ctx->slot_entity[i]);

	kfree(jm_ctx);
}

void
panfrost_jm_ctx_put(struct panfrost_jm_ctx *jm_ctx)
{
	if (jm_ctx)
		kref_put(&jm_ctx->refcnt, panfrost_jm_ctx_release);
}

struct panfrost_jm_ctx *
panfrost_jm_ctx_get(struct panfrost_jm_ctx *jm_ctx)
{
	if (jm_ctx)
		kref_get(&jm_ctx->refcnt);

	return jm_ctx;
}

struct panfrost_jm_ctx *
panfrost_jm_ctx_from_handle(struct drm_file *file, u32 handle)
{
	struct panfrost_file_priv *priv = file->driver_priv;
	struct panfrost_jm_ctx *jm_ctx;

	xa_lock(&priv->jm_ctxs);
	jm_ctx = panfrost_jm_ctx_get(xa_load(&priv->jm_ctxs, handle));
	xa_unlock(&priv->jm_ctxs);

	return jm_ctx;
}

static int jm_ctx_prio_to_drm_sched_prio(struct drm_file *file,
					 enum drm_panfrost_jm_ctx_priority in,
					 enum drm_sched_priority *out)
{
	switch (in) {
	case PANFROST_JM_CTX_PRIORITY_LOW:
		*out = DRM_SCHED_PRIORITY_LOW;
		return 0;
	case PANFROST_JM_CTX_PRIORITY_MEDIUM:
		*out = DRM_SCHED_PRIORITY_NORMAL;
		return 0;
	case PANFROST_JM_CTX_PRIORITY_HIGH:
		if (!panfrost_high_prio_allowed(file))
			return -EACCES;

		*out = DRM_SCHED_PRIORITY_HIGH;
		return 0;
	default:
		return -EINVAL;
	}
}

int panfrost_jm_ctx_create(struct drm_file *file,
			   struct drm_panfrost_jm_ctx_create *args)
{
	struct panfrost_file_priv *priv = file->driver_priv;
	struct panfrost_device *pfdev = priv->pfdev;
	enum drm_sched_priority sched_prio;
	struct panfrost_jm_ctx *jm_ctx;
	int ret;

	jm_ctx = kzalloc(sizeof(*jm_ctx), GFP_KERNEL);
	if (!jm_ctx)
		return -ENOMEM;

	kref_init(&jm_ctx->refcnt);

	ret = jm_ctx_prio_to_drm_sched_prio(file, args->priority, &sched_prio);
	if (ret)
		goto err_put_jm_ctx;

	for (u32 i = 0; i < NUM_JOB_SLOTS; i++) {
		int q = sched_prio == DRM_SCHED_PRIORITY_HIGH ?
			PANFROST_QUEUE_HIGH : PANFROST_QUEUE_NORMAL;
		struct drm_gpu_scheduler *sched = &pfdev->js->queue[i][q].sched;

		ret = drm_sched_entity_init(&jm_ctx->slot_entity[i], sched_prio,
					    &sched, 1, NULL);
		if (ret)
			goto err_put_jm_ctx;
	}

	ret = xa_alloc(&priv->jm_ctxs, &args->handle, jm_ctx,
		       XA_LIMIT(0, MAX_JM_CTX_PER_FILE), GFP_KERNEL);
	if (ret)
		goto err_put_jm_ctx;

	return 0;

err_put_jm_ctx:
	jm_ctx->destroyed = true;
	panfrost_jm_ctx_put(jm_ctx);
	return ret;
}

int panfrost_jm_ctx_destroy(struct drm_file *file, u32 handle)
{
	struct panfrost_file_priv *priv = file->driver_priv;
	struct panfrost_device *pfdev = priv->pfdev;
	struct panfrost_jm_ctx *jm_ctx;

	jm_ctx = xa_erase(&priv->jm_ctxs, handle);
	if (!jm_ctx)
		return -EINVAL;

	jm_ctx->destroyed = true;

	/* Kill in-flight jobs */
	spin_lock(&pfdev->js->job_lock);
	for (u32 i = 0; i < ARRAY_SIZE(jm_ctx->slot_entity); i++) {
		for (int j = ARRAY_SIZE(pfdev->jobs[0]) - 1; j >= 0; j--) {
			struct panfrost_job *job = pfdev->jobs[i][j];
			u32 cmd;

			if (!job || job->ctx != jm_ctx)
				continue;

			if (j == 1) {
				/* Try to cancel the job before it starts */
				job_write(pfdev, JS_COMMAND_NEXT(i), JS_COMMAND_NOP);
				/* Reset the job head so it doesn't get restarted if
				 * the job in the first slot failed.
				 */
				job->jc = 0;
			}

			if (panfrost_has_hw_feature(pfdev, HW_FEATURE_JOBCHAIN_DISAMBIGUATION)) {
				cmd = panfrost_get_job_chain_flag(job) ?
				      JS_COMMAND_HARD_STOP_1 :
				      JS_COMMAND_HARD_STOP_0;
			} else {
				cmd = JS_COMMAND_HARD_STOP;
			}

			job_write(pfdev, JS_COMMAND(i), cmd);

			/* Jobs can outlive their file context */
			job->engine_usage = NULL;
		}

		for (int j = MAX_WAITING_JOBS - 1; j >= 0; j--) {
			struct panfrost_job *job = pfdev->js->waiting[i][j];

			if (!job || job->ctx != jm_ctx)
				continue;

			panfrost_unwait_job(pfdev, i, j);
			job->engine_usage = NULL;
			job->jc = 0;
			dma_fence_set_error(job->done_fence, -ECANCELED);
			dma_fence_signal_locked(job->done_fence);
			pm_runtime_put_autosuspend(pfdev->dev);
		}
	}
	spin_unlock(&pfdev->js->job_lock);

	panfrost_jm_ctx_put(jm_ctx);
	return 0;
}
