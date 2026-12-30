// SPDX-License-Identifier: GPL-2.0-only
/*
 * Jobs of the ADLA command parser
 *
 * Copyright (C) 2026 Libre Computer
 *
 * The parser reads 32-bit words, each with its opcode in the top byte. There
 * are two kinds of jobs. For one, user space passes words, but only opcodes
 * that touch neither memory nor a compute unit. For the other it passes the
 * registers of one layer, and the kernel writes all the command words. Both
 * end with a time stamp, which raises the interrupt.
 */

#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/ratelimit.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait_bit.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/drm_syncobj.h>

#include "adla_drv.h"

#define ADLA_JOB_TIMEOUT_MS	1000

/* The write pointer moves in steps of 16 bytes. */
#define ADLA_CMD_ALIGN		4
/* The time stamp command and its value */
#define ADLA_STAMP_WORDS	2

/* No-operation words after the last command of a layer, as the vendor has */
#define ADLA_QUEUE_TAIL		6
#define ADLA_QUEUE_EXTRA	(8 + ADLA_STAMP_WORDS + ADLA_QUEUE_TAIL)

static_assert(ALIGN(DRM_ADLA_LAYER_MAX_REGS + ADLA_QUEUE_EXTRA,
		    ADLA_CMD_ALIGN) * sizeof(u32) <= ADLA_QUEUE_SIZE);

/* Words in the ring that run the queue of a layer */
#define ADLA_LAYER_RING_WORDS	12

/* A full ring would have equal pointers and look empty. */
static_assert(ALIGN(DRM_ADLA_SUBMIT_MAX_CMDS + ADLA_STAMP_WORDS,
		    ADLA_CMD_ALIGN) * sizeof(u32) < ADLA_RING_SIZE);

#define to_adla_job(j)	container_of(j, struct adla_job, base)

#define ADLA_STATE(field, reg) \
	{ #field, reg, offsetof(struct drm_adla_job_state, field) }

static const struct {
	const char *name;
	u32 reg;
	u32 field;
} adla_state_regs[] = {
	ADLA_STATE(time_stamp, ADLA_MASTER + ADLA_PS_TIME_STAMP),
	ADLA_STATE(sw_group_id, ADLA_MASTER + ADLA_MASTER_PS_DBG_SW_GID),
	ADLA_STATE(ring_read, ADLA_MASTER + ADLA_MASTER_PS_RBF_RPT),
	ADLA_STATE(ring_parse, ADLA_MASTER + ADLA_MASTER_PS_RBF_PPT),
	ADLA_STATE(ring_write, ADLA_MASTER + ADLA_MASTER_PS_RBF_WPT),
	ADLA_STATE(status, ADLA_MASTER + ADLA_PS_STS),
	ADLA_STATE(error_word, ADLA_MASTER + ADLA_PS_ERR_DAT),
	ADLA_STATE(irq_raw, ADLA_MASTER + ADLA_IRQ_RAW),
	ADLA_STATE(idle, ADLA_MASTER + ADLA_PS_M_IDLE_STS),
	ADLA_STATE(core_status, ADLA_CORE + ADLA_PS_STS),
	ADLA_STATE(core_irq_raw, ADLA_CORE + ADLA_IRQ_RAW),
	ADLA_STATE(core_idle, ADLA_CORE + ADLA_PS_M_IDLE_STS),
	ADLA_STATE(core_bus_error, ADLA_CORE + ADLA_CORE_AB_RESP_ERR),
	ADLA_STATE(mmu_fault_unit, ADLA_CORE + ADLA_CORE_SMMU_IVD_MDL),
	ADLA_STATE(mmu_fault_addr, ADLA_CORE + ADLA_CORE_SMMU_IVD_VA),
	ADLA_STATE(mmu_fault_addr_hi, ADLA_CORE + ADLA_CORE_SMMU_IVD_VA_MSB),
	ADLA_STATE(core_error_word, ADLA_CORE + ADLA_PS_ERR_DAT),
	ADLA_STATE(core_report, ADLA_CORE + ADLA_STS_REPORT),
};

static const char * const adla_result_names[] = {
	[DRM_ADLA_JOB_NONE] = "none",
	[DRM_ADLA_JOB_RUNNING] = "running",
	[DRM_ADLA_JOB_DONE] = "done",
	[DRM_ADLA_JOB_ERROR] = "error",
	[DRM_ADLA_JOB_TIMEOUT] = "timeout",
};

/* The interrupt handler saw an error, and the reset has not been done yet. */
static bool adla_job_has_error(struct adla_job *job)
{
	return job->vm->last_job.result == DRM_ADLA_JOB_ERROR &&
	       job->vm->last_job.seqno == job->seqno;
}

static u32 *adla_state_field(struct drm_adla_job_state *state, int i)
{
	return (void *)state + adla_state_regs[i].field;
}

/* The job must be in flight, which keeps the engine powered. */
static void adla_job_save_state(struct adla_device *adla, struct adla_job *job,
				enum drm_adla_job_result result)
{
	struct drm_adla_job_state *state = &job->vm->last_job;
	int i;

	lockdep_assert_held(&adla->job_lock);

	state->result = result;
	state->seqno = job->seqno;
	for (i = 0; i < ARRAY_SIZE(adla_state_regs); i++)
		*adla_state_field(state, i) = readl(adla->regs +
						    adla_state_regs[i].reg);
	adla->last_job = *state;
}

void adla_job_print_state(struct adla_device *adla, struct seq_file *m)
{
	struct drm_adla_job_state state;
	int i;

	spin_lock_irq(&adla->job_lock);
	state = adla->last_job;
	spin_unlock_irq(&adla->job_lock);

	seq_printf(m, "%-17s %s\n", "result", adla_result_names[state.result]);
	if (state.result == DRM_ADLA_JOB_NONE)
		return;

	seq_printf(m, "%-17s %#010x\n", "seqno", state.seqno);
	for (i = 0; i < ARRAY_SIZE(adla_state_regs); i++)
		seq_printf(m, "%-17s %#010x\n", adla_state_regs[i].name,
			   *adla_state_field(&state, i));
}

void adla_job_print_lost_irqs(struct adla_device *adla, struct seq_file *m)
{
	seq_printf(m, "%u\n", READ_ONCE(adla->lost_irqs));
}

int adla_ioctl_job_state(struct drm_device *drm, void *data,
			 struct drm_file *file)
{
	struct adla_device *adla = to_adla_device(drm);
	struct adla_file *afile = file->driver_priv;
	struct adla_vm *vm = afile->vm;
	struct adla_job *job;

	spin_lock_irq(&adla->job_lock);
	job = list_first_entry_or_null(&adla->in_flight, struct adla_job, node);
	if (job && job->vm == vm && !adla_job_has_error(job))
		adla_job_save_state(adla, job, DRM_ADLA_JOB_RUNNING);
	*(struct drm_adla_job_state *)data = vm->last_job;
	spin_unlock_irq(&adla->job_lock);

	return 0;
}

static const char *adla_fence_get_driver_name(struct dma_fence *fence)
{
	return "adla";
}

static const char *adla_fence_get_timeline_name(struct dma_fence *fence)
{
	return "adla-parser";
}

static const struct dma_fence_ops adla_fence_ops = {
	.get_driver_name = adla_fence_get_driver_name,
	.get_timeline_name = adla_fence_get_timeline_name,
};

/*
 * A unit that only reads can go past the end of a buffer of the job, into any
 * other buffer of the file. If such a buffer is freed during the job, its
 * translation may still be in the TLB. The job then keeps the memory, so that
 * nobody else gets it. Returns false if the memory can be freed now.
 */
bool adla_job_keep_bo(struct adla_vm *vm, struct list_head *node)
{
	struct adla_device *adla = vm->adla;
	bool keep;

	spin_lock_irq(&adla->job_lock);
	keep = adla->hw_job && adla->hw_job->vm == vm;
	if (keep)
		list_add_tail(node, &adla->hw_job->dead_bos);
	spin_unlock_irq(&adla->job_lock);

	return keep;
}

/* An error that the engine has seen, whether or not it raised the interrupt */
static bool adla_job_hw_error(struct adla_device *adla)
{
	return adla_master_read(adla, ADLA_IRQ_RAW) & ADLA_MASTER_IRQ_ERRORS ||
	       adla_core_read(adla, ADLA_IRQ_RAW) & ADLA_CORE_IRQ_ERRORS;
}

/*
 * The parser has read all words of the job. The last of them is the time stamp,
 * which waits for the core.
 */
static bool adla_job_hw_done(struct adla_device *adla, struct adla_job *job)
{
	return adla_master_read(adla, ADLA_MASTER_PS_RBF_PPT) >= job->ring_end &&
	       (adla_master_read(adla, ADLA_PS_M_IDLE_STS) &
		ADLA_MASTER_IDLE) == ADLA_MASTER_IDLE &&
	       (adla_core_read(adla, ADLA_PS_M_IDLE_STS) &
		ADLA_CORE_IDLE) == ADLA_CORE_IDLE;
}

static bool adla_in_flight_empty(struct adla_device *adla)
{
	unsigned long flags;
	bool empty;

	spin_lock_irqsave(&adla->job_lock, flags);
	empty = list_empty(&adla->in_flight);
	spin_unlock_irqrestore(&adla->job_lock, flags);

	return empty;
}

/* The engine has finished the job, was reset, or never had it. */
static void adla_job_destroy(struct adla_job *job)
{
	struct adla_device *adla = job->adla;
	u32 i;

	spin_lock_irq(&adla->job_lock);
	if (adla->hw_job == job)
		adla->hw_job = NULL;
	spin_unlock_irq(&adla->job_lock);
	/* Nothing can be added any more. */
	adla_bo_release_list(&job->dead_bos);

	if (job->done_fence) {
		if (dma_fence_was_initialized(job->done_fence))
			dma_fence_put(job->done_fence);
		else
			dma_fence_free(job->done_fence);
	}
	for (i = 0; i < job->bo_count; i++)
		drm_gem_object_put(job->bos[i]);
	kvfree(job->bos);
	adla_vm_put(job->vm);
	kvfree(job);
}

static void adla_job_free(struct drm_sched_job *sched_job)
{
	struct adla_job *job = to_adla_job(sched_job);
	struct adla_device *adla = job->adla;

	drm_sched_job_cleanup(sched_job);
	pm_runtime_put_autosuspend(adla->drm.dev);
	adla_job_destroy(job);

	/* The driver stays bound, and the device alive, until this is zero. */
	if (atomic_dec_and_test(&adla->num_jobs))
		wake_up_var(&adla->num_jobs);
}

/* The number of words that the job takes in the ring */
static u32 adla_job_ring_words(struct adla_job *job)
{
	if (job->units)
		return ADLA_LAYER_RING_WORDS;

	return ALIGN(job->cmd_count + ADLA_STAMP_WORDS, ADLA_CMD_ALIGN);
}

static void adla_job_fill_ring(struct adla_job *job, u32 *ring, u32 words,
			       u32 stamp)
{
	u32 i;

	memcpy(ring, job->cmds, job->cmd_count * sizeof(u32));
	for (i = job->cmd_count; i < words - ADLA_STAMP_WORDS; i++)
		ring[i] = ADLA_CMD_NOP;
	ring[i++] = stamp;
	ring[i++] = job->stamp;
}

/*
 * The ring points to a queue that the core parses. That queue sets the
 * registers of the units and starts them.
 */
static void adla_job_fill_layer(struct adla_device *adla, struct adla_job *job,
				u32 *ring, u32 stamp)
{
	const u32 all_units = ADLA_CMD_PW_X | ADLA_CMD_PW_E | ADLA_CMD_RS;
	u32 exec_units = 0;
	u32 slot = adla->queue_slot;
	u32 *queue = adla->ring +
		     (ADLA_RING_SIZE + slot * ADLA_QUEUE_SIZE) / sizeof(u32);
	u32 queue_iova = ADLA_QUEUE_IOVA + slot * ADLA_QUEUE_SIZE;
	u32 n = 0, i = 0;

	if (job->units & DRM_ADLA_UNIT_PW_X)
		exec_units |= ADLA_CMD_PW_X;
	if (job->units & DRM_ADLA_UNIT_PW_E)
		exec_units |= ADLA_CMD_PW_E;
	if (job->units & DRM_ADLA_UNIT_RS)
		exec_units |= ADLA_CMD_RS;

	adla->queue_slot = (slot + 1) % ADLA_QUEUE_SLOTS;

	queue[n++] = ADLA_CMD_NOP;
	queue[n++] = ADLA_CMD_NOP;
	queue[n++] = ADLA_CMD_FENCE | all_units;
	queue[n++] = ADLA_CMD_RESET_ID;
	queue[n++] = ADLA_CMD_SET_SW_ID;
	queue[n++] = ADLA_CMD_DEPENDENCY;
	queue[n++] = ADLA_CMD_EXECUTE | exec_units;
	queue[n++] = ADLA_CMD_CONFIG | job->units;
	memcpy(&queue[n], job->cmds, job->cmd_count * sizeof(u32));
	n += job->cmd_count;
	queue[n++] = ADLA_CMD_TIME_STAMP | ADLA_CMD_TIME_STAMP_CORE;
	queue[n++] = 0;
	memset32(&queue[n], ADLA_CMD_NOP, ADLA_QUEUE_TAIL);
	n += ADLA_QUEUE_TAIL;
	while (n % ADLA_CMD_ALIGN)
		queue[n++] = ADLA_CMD_NOP;

	ring[i++] = ADLA_CMD_FENCE | ADLA_CMD_ALL_CORES;
	ring[i++] = ADLA_CMD_RESET_ID | ADLA_CMD_ALL_CORES;
	ring[i++] = ADLA_CMD_NOP;
	ring[i++] = ADLA_CMD_NOP;
	ring[i++] = ADLA_CMD_SET_SW_ID;
	ring[i++] = ADLA_CMD_RUN_QUEUE | ADLA_CMD_CORE0;
	ring[i++] = queue_iova;
	ring[i++] = n * sizeof(u32);
	/* The stamp must wait until the core has written its result. */
	ring[i++] = ADLA_CMD_FENCE | ADLA_CMD_ALL_CORES;
	ring[i++] = ADLA_CMD_NOP;
	ring[i++] = stamp;
	ring[i++] = job->stamp;
	WARN_ON_ONCE(i != ADLA_LAYER_RING_WORDS);
}

/*
 * Once started, the parser stays so: at the write pointer it waits for more,
 * and PS_STS still says busy. If the read pointer went back to the start of the
 * ring, it would run the next job at once, up to the old write pointer. So the
 * pointers only go forward, and the parser is reset before the end of the ring.
 */
static bool adla_job_ring_usable(struct adla_device *adla, u32 base, u32 size)
{
	if (!adla->ring_base)
		return true;

	return base == adla->ring_base &&
	       adla->ring_pos + size < ADLA_RING_SIZE &&
	       adla_master_read(adla, ADLA_MASTER_PS_RBF_PPT) == adla->ring_pos;
}

static int adla_job_hw_start(struct adla_device *adla, struct adla_job *job)
{
	int test_mode = READ_ONCE(adla_test_mode);
	u32 words = adla_job_ring_words(job);
	u32 size = words * sizeof(u32);
	u32 stamp = ADLA_CMD_TIME_STAMP;
	u32 base = ADLA_RING_IOVA;
	bool can_pipeline;
	u64 vm_gen;
	u32 *ring;
	int ret;

	/* Without the MMU, the addresses of a layer would be physical. */
	if (job->units && (test_mode & ADLA_TEST_NO_MMU))
		return -EINVAL;

	if (test_mode & ADLA_TEST_NO_MMU)
		base = lower_32_bits(adla->ring_dma);
	else if (test_mode & ADLA_TEST_BAD_ADDR)
		base = ADLA_BAD_IOVA;

	vm_gen = READ_ONCE(job->vm->tlbi_gen);
	can_pipeline = !adla->needs_reset &&
		       adla->ring_base == base &&
		       adla->ring_pos + size < ADLA_RING_SIZE &&
		       ((test_mode & ADLA_TEST_NO_MMU) ||
			(adla->active_vm_id == job->vm->id &&
			 adla->active_vm_gen == vm_gen)) &&
		       (!job->units || adla->buffers_owner == job->vm->id) &&
		       !(test_mode & ADLA_TEST_NO_IRQ);

	if (!can_pipeline) {
		wait_event_timeout(adla->idle_wq, adla_in_flight_empty(adla),
				   msecs_to_jiffies(ADLA_JOB_TIMEOUT_MS));

		if (adla->needs_reset || adla_hw_wait_idle(adla) ||
		    !adla_job_ring_usable(adla, base, size)) {
			ret = adla_hw_reset(adla);
			if (ret)
				return ret;
		}

		if (test_mode & ADLA_TEST_NO_MMU) {
			adla_mmu_disable(adla);
		} else {
			ret = adla_mmu_enable(adla, job->vm);
			if (ret) {
				/* This job is lost, but the next one can run. */
				adla_hw_reset(adla);
				return ret;
			}
			adla->active_vm_id = job->vm->id;
			adla->active_vm_gen = vm_gen;
		}
	}

	job->has_irq = !(test_mode & ADLA_TEST_NO_IRQ);
	if (job->has_irq)
		stamp |= ADLA_CMD_TIME_STAMP_IRQ;

	ring = adla->ring + adla->ring_pos / sizeof(u32);
	if (job->units) {
		if (adla->buffers_owner != job->vm->id)
			adla_hw_clear_buffers(adla);
		adla->buffers_owner = job->vm->id;
		adla_job_fill_layer(adla, job, ring, stamp);
	} else {
		adla_job_fill_ring(job, ring, words, stamp);
	}
	dma_wmb();

	if (!adla->ring_base) {
		adla_master_write(adla, ADLA_MASTER_PS_RBF_BASE, base);
		adla_master_write(adla, ADLA_MASTER_PS_RBF_SIZE, ADLA_RING_SIZE);
		adla_master_write(adla, ADLA_MASTER_PS_RBF_RPT, 0);
		adla_master_write(adla, ADLA_MASTER_PS_RBF_PPT, 0);
		adla->ring_base = base;
	}

	/* Must be complete before the write pointer moves, see below. */
	spin_lock_irq(&adla->job_lock);
	if (!can_pipeline) {
		adla_hw_mask_irqs(adla);
		adla_master_write(adla, ADLA_IRQ_MASK, ADLA_MASTER_IRQS);
		adla_core_write(adla, ADLA_IRQ_MASK, ADLA_CORE_IRQ_ERRORS);
	}
	adla->ring_pos += size;
	job->ring_end = adla->ring_pos;
	list_add_tail(&job->node, &adla->in_flight);
	adla->hw_job = job;
	/*
	 * A started parser begins here, so the job can end before the next
	 * line. The write also orders the ring contents before the pointer.
	 */
	adla_master_write(adla, ADLA_MASTER_PS_RBF_WPT, adla->ring_pos);
	if (!can_pipeline)
		adla_master_write(adla, ADLA_PS_CTRL, ADLA_PS_CTRL_START);
	spin_unlock_irq(&adla->job_lock);

	return 0;
}

static struct dma_fence *adla_job_run(struct drm_sched_job *sched_job)
{
	struct adla_job *job = to_adla_job(sched_job);
	struct adla_device *adla = job->adla;
	int ret;

	if (job->base.s_fence->finished.error)
		return NULL;

	if (adla->dead)
		return ERR_PTR(-EIO);

	dma_fence_init(job->done_fence, &adla_fence_ops, &adla->fence_lock,
		       adla->fence_context, ++adla->emit_seqno);
	job->seqno = lower_32_bits(job->done_fence->seqno);

	ret = adla_job_hw_start(adla, job);
	if (ret) {
		if (__ratelimit(&adla->fault_msgs))
			drm_err(&adla->drm, "failed to start a job: %d\n", ret);
		dma_fence_set_error(job->done_fence, ret);
		dma_fence_signal(job->done_fence);
	}

	return dma_fence_get(job->done_fence);
}

static irqreturn_t adla_job_irq(int irq, void *data)
{
	struct adla_device *adla = data;
	struct adla_job *job, *tmp;
	u32 master, core, ppt;

	/* Under the lock, so that the bits belong to the job in flight */
	spin_lock(&adla->job_lock);
	master = adla_master_read(adla, ADLA_IRQ_MASKED);
	core = adla_core_read(adla, ADLA_IRQ_MASKED);
	if (!master && !core) {
		spin_unlock(&adla->job_lock);
		return IRQ_NONE;
	}

	if ((master & ADLA_MASTER_IRQ_ERRORS) || core) {
		job = list_first_entry_or_null(&adla->in_flight,
					       struct adla_job, node);
		if (job)
			adla_job_save_state(adla, job, DRM_ADLA_JOB_ERROR);
		else if (__ratelimit(&adla->fault_msgs))
			drm_err(&adla->drm,
				"error interrupt without a job, master %#010x core %#010x, word %#010x, ring parse %#x write %#x\n",
				master, core,
				adla_master_read(adla, ADLA_PS_ERR_DAT),
				adla_master_read(adla, ADLA_MASTER_PS_RBF_PPT),
				adla_master_read(adla, ADLA_MASTER_PS_RBF_WPT));
		/* Stay quiet until the reset. */
		adla_hw_mask_irqs(adla);
		/* Runs the timeout handler now, which prints the error. */
		if (job)
			drm_sched_fault(&adla->sched);
	} else {
		adla_master_write(adla, ADLA_IRQ_RAW, master);
		/* Arrives before another CPU can start the next job. */
		adla_master_read(adla, ADLA_IRQ_RAW);
		ppt = adla_master_read(adla, ADLA_MASTER_PS_RBF_PPT);
		list_for_each_entry_safe(job, tmp, &adla->in_flight, node) {
			if (ppt < job->ring_end)
				break;
			adla_job_save_state(adla, job, DRM_ADLA_JOB_DONE);
			list_del_init(&job->node);
			dma_fence_signal(job->done_fence);
		}
		if (list_empty(&adla->in_flight))
			wake_up(&adla->idle_wq);
	}

	spin_unlock(&adla->job_lock);

	return IRQ_HANDLED;
}

static enum drm_gpu_sched_stat adla_job_timedout(struct drm_sched_job *bad)
{
	struct adla_job *job = to_adla_job(bad);
	struct adla_device *adla = job->adla;
	struct device *dev = adla->drm.dev;
	bool hung, error = false, lost = false;
	struct drm_adla_job_state state = {};
	int ret, result;

	/* From here on the interrupt handler cannot complete the job. */
	spin_lock_irq(&adla->job_lock);
	hung = !list_empty(&job->node);
	if (hung) {
		/* The interrupt handler has saved the state of an error. */
		error = adla_job_has_error(job);
		if (!error) {
			error = adla_job_hw_error(adla);
			lost = !error && job->has_irq &&
			       adla_job_hw_done(adla, job);
			adla_job_save_state(adla, job,
					    error ? DRM_ADLA_JOB_ERROR :
					    lost ? DRM_ADLA_JOB_DONE :
					    DRM_ADLA_JOB_TIMEOUT);
		}
		state = job->vm->last_job;
		list_del_init(&job->node);
		if (lost) {
			adla->lost_irqs++;
			dma_fence_signal(job->done_fence);
			if (list_empty(&adla->in_flight))
				wake_up(&adla->idle_wq);
		}
	}
	spin_unlock_irq(&adla->job_lock);

	/* Bit 5 tells whether the engine still has the interrupt pending. */
	if (lost && __ratelimit(&adla->lost_msgs))
		drm_warn(&adla->drm,
			 "job %#x had ended, but its interrupt was lost, raw %#010x\n",
			 job->seqno, state.irq_raw);

	/* It has finished. */
	if (!hung || lost)
		return DRM_GPU_SCHED_STAT_NO_HANG;

	/* Waits for a run_job() that is still going on. */
	drm_sched_stop(&adla->sched, bad);

	result = error ? -EIO : -ETIMEDOUT;
	if (__ratelimit(&adla->job_msgs))
		drm_err(&adla->drm,
			"job %#x failed (%s), irq master %#010x core %#010x, word master %#010x core %#010x, ring parse %#x write %#x, resetting\n",
			job->seqno, error ? "error" : "timeout",
			state.irq_raw, state.core_irq_raw, state.error_word,
			state.core_error_word, state.ring_parse,
			state.ring_write);

	dma_fence_set_error(job->done_fence, result);
	dma_fence_signal(job->done_fence);

	adla_hw_mask_irqs(adla);
	synchronize_irq(adla->irq);

	/* Drop any pipelined jobs behind the failed one; drm_sched_start re-runs them. */
	spin_lock_irq(&adla->job_lock);
	{
		struct adla_job *j, *tmp;

		list_for_each_entry_safe(j, tmp, &adla->in_flight, node)
			list_del_init(&j->node);
		wake_up(&adla->idle_wq);
	}
	spin_unlock_irq(&adla->job_lock);

	ret = adla_hw_reset(adla);
	if (ret) {
		/* Take the power away, which resets everything. */
		pm_runtime_force_suspend(dev);
		ret = pm_runtime_force_resume(dev);
	}
	if (ret) {
		drm_err(&adla->drm, "reset failed: %d, giving up\n", ret);
		adla->dead = true;
	}

	drm_sched_start(&adla->sched, result);

	return DRM_GPU_SCHED_STAT_RESET;
}

/* Called for each job that is left when the driver goes away. */
static void adla_job_cancel(struct drm_sched_job *sched_job)
{
	struct adla_job *job = to_adla_job(sched_job);
	struct adla_device *adla = job->adla;
	bool running;

	spin_lock_irq(&adla->job_lock);
	running = !list_empty(&job->node);
	if (running) {
		list_del_init(&job->node);
		if (list_empty(&adla->in_flight))
			wake_up(&adla->idle_wq);
	}
	spin_unlock_irq(&adla->job_lock);

	/* Its memory is about to go away. The job still holds the power on. */
	if (running) {
		adla_hw_mask_irqs(adla);
		adla_hw_reset(adla);
	}

	/* A job that never started has no fence yet. */
	if (dma_fence_was_initialized(job->done_fence) &&
	    !dma_fence_is_signaled(job->done_fence)) {
		dma_fence_set_error(job->done_fence, -ECANCELED);
		dma_fence_signal(job->done_fence);
	}
}

static const struct drm_sched_backend_ops adla_sched_ops = {
	.run_job = adla_job_run,
	.timedout_job = adla_job_timedout,
	.free_job = adla_job_free,
	.cancel_job = adla_job_cancel,
};

int adla_job_init(struct adla_device *adla)
{
	struct device *dev = adla->drm.dev;
	struct drm_sched_init_args args = {
		.ops = &adla_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.credit_limit = ADLA_QUEUE_SLOTS,
		.timeout = msecs_to_jiffies(ADLA_JOB_TIMEOUT_MS),
		.name = dev_name(dev),
		.dev = dev,
	};
	int ret;

	INIT_LIST_HEAD(&adla->in_flight);
	init_waitqueue_head(&adla->idle_wq);
	adla->fence_context = dma_fence_context_alloc(1);
	INIT_LIST_HEAD(&adla->files);
	mutex_init(&adla->files_lock);

	adla->ring = dmam_alloc_coherent(dev, ADLA_CMD_MEM_SIZE,
					 &adla->ring_dma, GFP_KERNEL);
	if (!adla->ring)
		return -ENOMEM;

	adla->irq = platform_get_irq(to_platform_device(dev), 0);
	if (adla->irq < 0)
		return adla->irq;

	ret = devm_request_irq(dev, adla->irq, adla_job_irq, 0, dev_name(dev),
			       adla);
	if (ret)
		return ret;

	return drm_sched_init(&adla->sched, &args);
}

void adla_job_fini(struct adla_device *adla)
{
	struct adla_file *afile, *tmp;

	/*
	 * Files can stay open. Their entities must go before the scheduler,
	 * which frees the run queues that the entities point to.
	 */
	mutex_lock(&adla->files_lock);
	adla->gone = true;
	list_for_each_entry_safe(afile, tmp, &adla->files, node) {
		list_del_init(&afile->node);
		drm_sched_entity_fini(&afile->entity);
	}
	mutex_unlock(&adla->files_lock);

	/* Cancels the job on the engine. Those behind it then end as well. */
	drm_sched_fini(&adla->sched);
	wait_var_event(&adla->num_jobs, !atomic_read(&adla->num_jobs));
}

int adla_job_open(struct adla_device *adla, struct adla_file *afile)
{
	struct drm_gpu_scheduler *sched = &adla->sched;
	int ret = -ENODEV;

	mutex_lock(&adla->files_lock);
	if (!adla->gone)
		ret = drm_sched_entity_init(&afile->entity,
					    DRM_SCHED_PRIORITY_NORMAL,
					    &sched, 1, NULL);
	if (!ret)
		list_add(&afile->node, &adla->files);
	mutex_unlock(&adla->files_lock);

	return ret;
}

/* Drops the jobs that have not started. One that runs goes on to its end. */
void adla_job_close(struct adla_device *adla, struct adla_file *afile)
{
	mutex_lock(&adla->files_lock);
	if (!list_empty(&afile->node)) {
		list_del_init(&afile->node);
		drm_sched_entity_fini(&afile->entity);
	}
	mutex_unlock(&adla->files_lock);
}

/* User space is frozen, but jobs it left behind may still run. */
int adla_job_suspend(struct adla_device *adla)
{
	drm_sched_wqueue_stop(&adla->sched);

	if (!adla_in_flight_empty(adla)) {
		drm_sched_wqueue_start(&adla->sched);
		return -EBUSY;
	}

	return 0;
}

void adla_job_resume(struct adla_device *adla)
{
	drm_sched_wqueue_start(&adla->sched);
}

static int adla_job_check_cmds(struct adla_job *job)
{
	u32 i;

	for (i = 0; i < job->cmd_count; i++) {
		switch (job->cmds[i] & ADLA_CMD_OPCODE) {
		case ADLA_CMD_NOP:
			if (job->cmds[i] != ADLA_CMD_NOP)
				return -EINVAL;
			break;
		case ADLA_CMD_SET_SW_ID:
			break;
		default:
			return -EINVAL;
		}
	}

	return 0;
}

/* Copies the words, so that they cannot change after the check. */
static struct adla_job *adla_job_create(struct adla_device *adla,
					struct adla_vm *vm, u64 cmds,
					u32 cmd_count, u32 stamp)
{
	struct adla_job *job;

	job = kvzalloc_flex(*job, cmds, cmd_count);
	if (!job)
		return ERR_PTR(-ENOMEM);
	job->cmd_count = cmd_count;
	job->stamp = stamp;
	job->adla = adla;
	job->vm = adla_vm_get(vm);
	INIT_LIST_HEAD(&job->node);
	INIT_LIST_HEAD(&job->dead_bos);

	if (copy_from_user(job->cmds, u64_to_user_ptr(cmds),
			   cmd_count * sizeof(u32))) {
		adla_job_destroy(job);
		return ERR_PTR(-EFAULT);
	}

	return job;
}

/* Takes the job over, also when it fails. */
static int adla_job_queue(struct adla_job *job, struct drm_file *file,
			  u32 out_sync)
{
	struct adla_file *afile = file->driver_priv;
	struct adla_device *adla = job->adla;
	struct drm_device *drm = &adla->drm;
	struct drm_syncobj *syncobj;
	struct dma_fence *fence;
	int ret, cookie;

	syncobj = drm_syncobj_find(file, out_sync);
	if (!syncobj) {
		ret = -ENOENT;
		goto err_destroy_job;
	}

	job->done_fence = kzalloc_obj(*job->done_fence);
	if (!job->done_fence) {
		ret = -ENOMEM;
		goto err_put_syncobj;
	}

	if (!drm_dev_enter(drm, &cookie)) {
		ret = -ENODEV;
		goto err_put_syncobj;
	}

	/* Dropped in adla_job_free() */
	ret = pm_runtime_resume_and_get(drm->dev);
	if (ret)
		goto err_dev_exit;

	ret = drm_sched_job_init(&job->base, &afile->entity, 1, NULL,
				 file->client_id);
	if (ret)
		goto err_pm_put;

	atomic_inc(&adla->num_jobs);
	mutex_lock(&afile->submit_lock);
	drm_sched_job_arm(&job->base);
	fence = dma_fence_get(&job->base.s_fence->finished);
	/* From here on the scheduler owns the job. */
	drm_sched_entity_push_job(&job->base);
	drm_syncobj_replace_fence(syncobj, fence);
	mutex_unlock(&afile->submit_lock);

	dma_fence_put(fence);
	drm_dev_exit(cookie);
	drm_syncobj_put(syncobj);

	return 0;

err_pm_put:
	pm_runtime_put_autosuspend(drm->dev);
err_dev_exit:
	drm_dev_exit(cookie);
err_put_syncobj:
	drm_syncobj_put(syncobj);
err_destroy_job:
	adla_job_destroy(job);
	return ret;
}

int adla_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct adla_file *afile = file->driver_priv;
	struct drm_adla_submit *args = data;
	struct adla_job *job;
	int ret;

	if (args->flags || !args->cmd_count ||
	    args->cmd_count > DRM_ADLA_SUBMIT_MAX_CMDS)
		return -EINVAL;

	job = adla_job_create(to_adla_device(drm), afile->vm, args->cmds,
			      args->cmd_count, args->stamp);
	if (IS_ERR(job))
		return PTR_ERR(job);

	ret = adla_job_check_cmds(job);
	if (ret) {
		adla_job_destroy(job);
		return ret;
	}

	return adla_job_queue(job, file, args->out_sync);
}

int adla_ioctl_submit_layer(struct drm_device *drm, void *data,
			    struct drm_file *file)
{
	struct adla_file *afile = file->driver_priv;
	struct drm_adla_submit_layer *args = data;
	struct adla_job *job;
	u32 i;
	int ret;

	if (!READ_ONCE(adla_layers))
		return -EOPNOTSUPP;

	if (args->flags || !args->units ||
	    !args->reg_count || args->reg_count > DRM_ADLA_LAYER_MAX_REGS ||
	    !args->bo_count || args->bo_count > DRM_ADLA_LAYER_MAX_BOS)
		return -EINVAL;

	job = adla_job_create(to_adla_device(drm), afile->vm, args->regs,
			      args->reg_count, args->stamp);
	if (IS_ERR(job))
		return PTR_ERR(job);
	job->units = args->units;

	ret = drm_gem_objects_lookup(file, u64_to_user_ptr(args->bo_handles),
				     args->bo_count, &job->bos);
	if (ret)
		goto err_destroy_job;
	job->bo_count = args->bo_count;

	for (i = 0; i < job->bo_count; i++) {
		if (!adla_bo_in_vm(job->bos[i], job->vm)) {
			ret = -EINVAL;
			goto err_destroy_job;
		}
	}

	ret = adla_layer_check(job);
	if (ret)
		goto err_destroy_job;

	return adla_job_queue(job, file, args->out_sync);

err_destroy_job:
	adla_job_destroy(job);
	return ret;
}
