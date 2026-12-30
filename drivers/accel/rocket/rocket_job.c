// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2019 Linaro, Ltd, Rob Herring <robh@kernel.org> */
/* Copyright 2019 Collabora ltd. */
/* Copyright 2024-2025 Tomeu Vizoso <tomeu@tomeuvizoso.net> */

#include <drm/drm_print.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/rocket_accel.h>
#include <linux/align.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/overflow.h>
#include <linux/iommu.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <soc/rockchip/rockchip_iommu.h>

#include "rocket_core.h"
#include "rocket_device.h"
#include "rocket_drv.h"
#include "rocket_gem.h"
#include "rocket_job.h"
#include "rocket_registers.h"
#include "rocket_trace.h"

#define JOB_TIMEOUT_MS 500

/*
 * The PC unit fetches pc_data_amount_scale 64-bit register commands per
 * pc_data_amount unit, and the field holds the number of units minus one.
 */
#define ROCKET_MAX_REGCMDS(scale) \
	((PC_REGISTER_AMOUNTS_PC_DATA_AMOUNT__MASK + 1) * (scale))

/* Bits 3:0 of PC_BASE_ADDRESS hold the mode selection bit and reserved bits */
#define ROCKET_REGCMD_ALIGN	16

/* The size of the first struct drm_rocket_job. User space may know no more of it. */
#define ROCKET_JOB_SIZE_VER0	offsetofend(struct drm_rocket_job, out_bo_handle_count)

static struct rocket_job *
to_rocket_job(struct drm_sched_job *sched_job)
{
	return container_of(sched_job, struct rocket_job, base);
}

static const char *rocket_fence_get_driver_name(struct dma_fence *fence)
{
	return "rocket";
}

static const char *rocket_fence_get_timeline_name(struct dma_fence *fence)
{
	return "rockchip-npu";
}

static const struct dma_fence_ops rocket_fence_ops = {
	.get_driver_name = rocket_fence_get_driver_name,
	.get_timeline_name = rocket_fence_get_timeline_name,
};

static struct dma_fence *rocket_fence_create(struct rocket_core *core)
{
	struct dma_fence *fence;

	fence = kzalloc_obj(*fence);
	if (!fence)
		return ERR_PTR(-ENOMEM);

	dma_fence_init(fence, &rocket_fence_ops, &core->fence_lock,
		       core->fence_context, ++core->emit_seqno);

	return fence;
}

static int
rocket_copy_tasks(struct drm_device *dev,
		  struct drm_file *file_priv,
		  struct drm_rocket_job *job,
		  struct rocket_job *rjob)
{
	struct rocket_device *rdev = to_rocket_device(dev);
	unsigned int max_regcmds = ROCKET_MAX_REGCMDS(rdev->soc->pc_data_amount_scale);
	int ret = 0;

	if (job->task_struct_size < sizeof(struct drm_rocket_task))
		return -EINVAL;

	rjob->task_count = job->task_count;

	if (!rjob->task_count)
		return 0;

	rjob->tasks = kvmalloc_objs(*rjob->tasks, job->task_count);
	if (!rjob->tasks) {
		drm_dbg(dev, "Failed to allocate task array\n");
		return -ENOMEM;
	}

	for (unsigned int i = 0; i < rjob->task_count; i++) {
		struct drm_rocket_task task = {0};

		if (copy_from_user(&task,
				   u64_to_user_ptr(job->tasks) + i * job->task_struct_size,
				   sizeof(task))) {
			drm_dbg(dev, "Failed to copy incoming tasks\n");
			ret = -EFAULT;
			goto fail;
		}

		if (task.regcmd_count == 0) {
			drm_dbg(dev, "regcmd_count field in drm_rocket_task should be > 0.\n");
			ret = -EINVAL;
			goto fail;
		}

		if (task.regcmd_count > max_regcmds) {
			drm_dbg(dev, "regcmd_count field in drm_rocket_task should be <= %u.\n",
				max_regcmds);
			ret = -EINVAL;
			goto fail;
		}

		if (!IS_ALIGNED(task.regcmd, ROCKET_REGCMD_ALIGN)) {
			drm_dbg(dev, "regcmd field in drm_rocket_task should be aligned to %u bytes.\n",
				ROCKET_REGCMD_ALIGN);
			ret = -EINVAL;
			goto fail;
		}

		rjob->tasks[i].regcmd = task.regcmd;
		rjob->tasks[i].regcmd_count = task.regcmd_count;
	}

	return 0;

fail:
	kvfree(rjob->tasks);
	rjob->tasks = NULL;
	return ret;
}

static void rocket_job_hw_submit(struct rocket_core *core, struct rocket_job *job)
{
	unsigned int scale = core->rdev->soc->pc_data_amount_scale;
	struct rocket_task *task;
	unsigned int extra_bit;
	bool first = !job->next_task_idx;
	u32 count = 1;

	/* Don't queue the job if a reset is in progress */
	if (atomic_read(&core->reset.pending))
		return;

	/* GO ! */

	if (job->linked)
		count = min(job->task_count - job->next_task_idx,
			    PC_TASK_CON_TASK_NUMBER__MASK);

	task = &job->tasks[job->next_task_idx];
	job->next_task_idx += count;

	/* The interrupt is masked until further down */
	WRITE_ONCE(core->linked, job->linked);

	rocket_pc_writel(core, BASE_ADDRESS, 0x1);

	 /* From rknpu, in the TRM this bit is marked as reserved */
	extra_bit = 0x10000000 * core->index;
	rocket_cna_writel(core, S_POINTER, CNA_S_POINTER_POINTER_PP_EN(1) |
					   CNA_S_POINTER_EXECUTER_PP_EN(1) |
					   CNA_S_POINTER_POINTER_PP_MODE(1) |
					   extra_bit);

	rocket_core_writel(core, S_POINTER, CORE_S_POINTER_POINTER_PP_EN(1) |
					    CORE_S_POINTER_EXECUTER_PP_EN(1) |
					    CORE_S_POINTER_POINTER_PP_MODE(1) |
					    extra_bit);

	rocket_pc_writel(core, BASE_ADDRESS, task->regcmd);
	rocket_pc_writel(core, REGISTER_AMOUNTS,
			 PC_REGISTER_AMOUNTS_PC_DATA_AMOUNT((task->regcmd_count + scale - 1) /
							    scale - 1));

	/*
	 * Bit 16 (MMU_IRQ) gates the core's IOMMU interrupt on the shared GIC
	 * line; unmask it so rk_iommu_irq() runs on page faults and records
	 * core->iommu_fault.
	 */
	rocket_pc_writel(core, INTERRUPT_MASK,
			 PC_INTERRUPT_MASK_MMU_IRQ |
			 PC_INTERRUPT_MASK_DPU_0 | PC_INTERRUPT_MASK_DPU_1 |
			 PC_INTERRUPT_MASK_PPU_0 | PC_INTERRUPT_MASK_PPU_1);
	rocket_pc_writel(core, INTERRUPT_CLEAR,
			 PC_INTERRUPT_CLEAR_DPU_0 | PC_INTERRUPT_CLEAR_DPU_1 |
			 PC_INTERRUPT_CLEAR_PPU_0 | PC_INTERRUPT_CLEAR_PPU_1);

	/*
	 * A task may read what the one before it writes. Without TASK_PP_EN the
	 * PC fetches the next task's commands only after a task has finished.
	 */
	rocket_pc_writel(core, TASK_CON, PC_TASK_CON_RESERVED_0(1) |
					 PC_TASK_CON_TASK_COUNT_CLEAR(1) |
					 PC_TASK_CON_TASK_NUMBER(count) |
					 PC_TASK_CON_TASK_PP_EN(!job->linked));

	rocket_pc_writel(core, TASK_DMA_BASE_ADDR, PC_TASK_DMA_BASE_ADDR_DMA_BASE_ADDR(0x0));

	if (first)
		core->job_start = ktime_get();

	rocket_pc_writel(core, OPERATION_ENABLE, PC_OPERATION_ENABLE_OP_EN(1));

	dev_dbg(core->dev, "Submitted regcmd at 0x%llx to core %d", task->regcmd, core->index);
}

static int rocket_acquire_object_fences(struct drm_gem_object **bos,
					int bo_count,
					struct drm_sched_job *job,
					bool is_write)
{
	int i, ret;

	for (i = 0; i < bo_count; i++) {
		ret = dma_resv_reserve_fences(bos[i]->resv, 1);
		if (ret)
			return ret;

		ret = drm_sched_job_add_implicit_dependencies(job, bos[i],
							      is_write);
		if (ret)
			return ret;
	}

	return 0;
}

static void rocket_attach_object_fences(struct drm_gem_object **bos,
					int bo_count,
					struct dma_fence *fence,
					enum dma_resv_usage usage)
{
	int i;

	for (i = 0; i < bo_count; i++)
		dma_resv_add_fence(bos[i]->resv, fence, usage);
}

static int rocket_job_push(struct rocket_job *job)
{
	struct rocket_device *rdev = job->rdev;
	struct rocket_core *core;
	struct drm_gem_object **bos;
	struct ww_acquire_ctx acquire_ctx;
	u32 bo_count;
	int ret = 0;

	if (check_add_overflow(job->in_bo_count, job->out_bo_count, &bo_count))
		return -EINVAL;

	bos = kvmalloc_objs(*bos, bo_count);
	if (!bos)
		return -ENOMEM;
	memcpy(bos, job->in_bos, job->in_bo_count * sizeof(void *));
	memcpy(&bos[job->in_bo_count], job->out_bos, job->out_bo_count * sizeof(void *));

	ret = drm_gem_lock_reservations(bos, bo_count, &acquire_ctx);
	if (ret)
		goto err;

	scoped_guard(mutex, &rdev->sched_lock) {
		drm_sched_job_arm(&job->base);

		job->inference_done_fence = dma_fence_get(&job->base.s_fence->finished);

		ret = rocket_acquire_object_fences(job->in_bos, job->in_bo_count, &job->base, false);
		if (ret)
			goto err_unlock;

		ret = rocket_acquire_object_fences(job->out_bos, job->out_bo_count, &job->base, true);
		if (ret)
			goto err_unlock;

		kref_get(&job->refcount); /* put by scheduler job completion */

		core = container_of(job->base.sched, struct rocket_core, sched);
		job->resume_failures = READ_ONCE(core->resume_failures);

		drm_sched_entity_push_job(&job->base);
	}

	rocket_attach_object_fences(job->in_bos, job->in_bo_count,
				    job->inference_done_fence, DMA_RESV_USAGE_READ);
	rocket_attach_object_fences(job->out_bos, job->out_bo_count,
				    job->inference_done_fence, DMA_RESV_USAGE_WRITE);

	for (u32 i = 0; i < job->out_bo_count; i++) {
		struct rocket_gem_object *bo = to_rocket_bo(job->out_bos[i]);

		dma_fence_put(bo->write_fence);
		bo->write_fence = dma_fence_get(job->inference_done_fence);
	}

err_unlock:
	drm_gem_unlock_reservations(bos, bo_count, &acquire_ctx);
err:
	kvfree(bos);

	return ret;
}

static void rocket_job_cleanup(struct kref *ref)
{
	struct rocket_job *job = container_of(ref, struct rocket_job,
						refcount);
	unsigned int i;

	rocket_vm_put(job->vm);

	dma_fence_put(job->done_fence);
	dma_fence_put(job->inference_done_fence);

	if (job->in_bos) {
		for (i = 0; i < job->in_bo_count; i++)
			drm_gem_object_put(job->in_bos[i]);

		kvfree(job->in_bos);
	}

	if (job->out_bos) {
		for (i = 0; i < job->out_bo_count; i++)
			drm_gem_object_put(job->out_bos[i]);

		kvfree(job->out_bos);
	}

	kvfree(job->tasks);

	kfree(job);
}

static void rocket_job_put(struct rocket_job *job)
{
	kref_put(&job->refcount, rocket_job_cleanup);
}

static void rocket_job_free(struct drm_sched_job *sched_job)
{
	struct rocket_job *job = to_rocket_job(sched_job);

	drm_sched_job_cleanup(sched_job);

	rocket_job_put(job);
}

static struct rocket_core *sched_to_core(struct rocket_device *rdev,
					 struct drm_gpu_scheduler *sched)
{
	unsigned int core;

	for (core = 0; core < rdev->max_cores; core++) {
		if (&rdev->cores[core].sched == sched)
			return &rdev->cores[core];
	}

	return NULL;
}

/* The counters are touched only while somebody listens to the event */
static void rocket_job_clear_counters(struct rocket_core *core)
{
	core->counters_cleared = core->counter_iomem && trace_rocket_job_done_enabled();
	if (!core->counters_cleared)
		return;

	writel(ROCKET_COUNTER_CLEAR_ASSERT, core->counter_iomem + ROCKET_COUNTER_CLEAR);
	writel(ROCKET_COUNTER_CLEAR_RELEASE, core->counter_iomem + ROCKET_COUNTER_CLEAR);
}

/* Call with the core powered and before the job's fence signals */
static void rocket_job_trace_done(struct rocket_core *core, struct rocket_job *job,
				  ktime_t end, int result)
{
	u32 dt_wr = 0, dt_rd = 0, wt_rd = 0;

	if (!trace_rocket_job_done_enabled())
		return;

	if (core->counters_cleared) {
		dt_wr = readl(core->counter_iomem + ROCKET_COUNTER_DT_WR);
		dt_rd = readl(core->counter_iomem + ROCKET_COUNTER_DT_RD);
		wt_rd = readl(core->counter_iomem + ROCKET_COUNTER_WT_RD);
	}

	trace_rocket_job_done(core->dev, job->inference_done_fence,
			      job->next_task_idx, job->task_count,
			      ktime_to_ns(ktime_sub(end, core->job_start)), result,
			      core->counters_cleared, dt_wr, dt_rd, wt_rd);
}

static struct dma_fence *rocket_job_run(struct drm_sched_job *sched_job)
{
	struct rocket_job *job = to_rocket_job(sched_job);
	struct rocket_device *rdev = job->rdev;
	struct rocket_core *core = sched_to_core(rdev, sched_job->sched);
	struct dma_fence *fence = NULL;
	int ret;

	if (unlikely(job->base.s_fence->finished.error))
		return NULL;

	/* It waited while a system resume could not switch the core on */
	if (job->resume_failures != READ_ONCE(core->resume_failures))
		return ERR_PTR(-EIO);

	/*
	 * Nothing to execute: can happen if the job has finished while
	 * we were resetting the NPU.
	 */
	if (job->next_task_idx == job->task_count)
		return NULL;

	fence = rocket_fence_create(core);
	if (IS_ERR(fence))
		return fence;

	if (job->done_fence)
		dma_fence_put(job->done_fence);
	job->done_fence = dma_fence_get(fence);

	ret = pm_runtime_resume_and_get(core->dev);
	if (ret < 0)
		goto err_put_fences;

	WRITE_ONCE(core->iommu_fault, false);

	ret = iommu_attach_group(job->vm->domain, core->iommu_group);
	if (ret < 0)
		goto err_put_pm;

	/*
	 * A system resume that could not switch the IOMMU on leaves it
	 * suspended, with the core on. The attach then succeeds without
	 * enabling it, and the job's addresses would reach the memory as they
	 * are. Once the core has been idle, its next runtime resume tries the
	 * IOMMU again.
	 */
	if (rockchip_iommu_bypassed(core->dev)) {
		dev_err_ratelimited(core->dev, "the IOMMU is off, NPU job refused\n");
		iommu_detach_group(NULL, core->iommu_group);
		ret = -EIO;
		goto err_put_pm;
	}

	rocket_devfreq_job_start(core);

	scoped_guard(mutex, &core->job_lock) {
		core->in_flight_job = job;
		rocket_job_clear_counters(core);
		rocket_job_hw_submit(core, job);
	}

	return fence;

err_put_pm:
	pm_runtime_put(core->dev);
err_put_fences:
	dma_fence_put(job->done_fence);
	job->done_fence = NULL;
	dma_fence_put(fence);
	return ERR_PTR(ret);
}

/*
 * Called from the IOMMU's interrupt handler. That interrupt shares its line
 * with the core's, so the fault is on record before the core's own handler
 * can see the job finish.
 */
int rocket_job_iommu_fault(struct iommu_domain *domain, struct device *dev,
			   unsigned long iova, int flags, void *token)
{
	struct rocket_device *rdev = token;

	for (unsigned int core = 0; core < rdev->max_cores; core++) {
		if (dev->of_node && rdev->cores[core].iommu_node == dev->of_node)
			WRITE_ONCE(rdev->cores[core].iommu_fault, true);
	}

	return 0;
}

static void rocket_job_handle_irq(struct rocket_core *core)
{
	pm_runtime_mark_last_busy(core->dev);

	scoped_guard(mutex, &core->job_lock) {
		/* The job has timed out. It is the reset's now. */
		if (atomic_read(&core->reset.pending))
			return;

		/*
		 * Stopping the block belongs under the lock. hw_submit() writes
		 * OPERATION_ENABLE too, and outside the lock this zero can land
		 * after that one and stop a task that has only just started.
		 */
		rocket_pc_writel(core, OPERATION_ENABLE, 0x0);
		rocket_pc_writel(core, INTERRUPT_CLEAR, 0x1ffff);

		if (core->in_flight_job) {
			bool fault = READ_ONCE(core->iommu_fault);

			if (!fault &&
			    core->in_flight_job->next_task_idx < core->in_flight_job->task_count) {
				rocket_job_hw_submit(core, core->in_flight_job);
				return;
			}

			rocket_job_trace_done(core, core->in_flight_job, core->irq_time,
					      fault ? -EIO : 0);

			iommu_detach_group(NULL, core->iommu_group);
			rocket_devfreq_job_end(core);
			if (fault)
				dma_fence_set_error(core->in_flight_job->done_fence, -EIO);
			dma_fence_signal(core->in_flight_job->done_fence);
			pm_runtime_put_autosuspend(core->dev);
			core->in_flight_job = NULL;
		}
	}
}

/* @error is what the job that did not finish reports */
static void
rocket_reset(struct rocket_core *core, struct drm_sched_job *bad, int error)
{
	bool put_job_ref;

	lockdep_assert_held(&core->reset.lock);

	if (!atomic_read(&core->reset.pending))
		return;

	drm_sched_stop(&core->sched, bad);

	scoped_guard(mutex, &core->job_lock) {
		/*
		 * A job in flight keeps the core on. Do not ask runtime PM: it
		 * is disabled in the late phase of a system sleep.
		 */
		if (core->in_flight_job) {
			rocket_pc_writel(core, INTERRUPT_MASK, 0x0);
			rocket_pc_writel(core, INTERRUPT_CLEAR, 0x1ffff);
		}
	}

	synchronize_irq(core->irq);

	/*
	 * Remaining interrupts have been handled, but we might still have
	 * stuck jobs. Let's make sure the PM counters stay balanced by
	 * dropping the job's reference once the core has been reset.
	 */
	scoped_guard(mutex, &core->job_lock) {
		put_job_ref = core->in_flight_job;
		if (put_job_ref)
			rocket_job_trace_done(core, core->in_flight_job, ktime_get(), error);

		core->in_flight_job = NULL;
	}

	/*
	 * Reset the NPU before detaching the IOMMU. A timed-out job can leave
	 * the NPU's AXI master with transactions outstanding, and the detach
	 * asks the IOMMU to stall until they drain. The reset quiesces the
	 * master, so the detach completes.
	 */
	rocket_core_reset(core);

	iommu_detach_group(NULL, core->iommu_group);
	rocket_devfreq_job_end(core);

	if (put_job_ref)
		pm_runtime_put_autosuspend(core->dev);

	/* NPU has been reset, we can clear the reset pending bit. */
	atomic_set(&core->reset.pending, 0);

	/* Restart the scheduler, which ends the stopped job with the error */
	drm_sched_start(&core->sched, error);
}

static enum drm_gpu_sched_stat rocket_job_timedout(struct drm_sched_job *sched_job)
{
	struct rocket_job *job = to_rocket_job(sched_job);
	struct rocket_device *rdev = job->rdev;
	struct rocket_core *core = sched_to_core(rdev, sched_job->sched);
	u32 raw_status, task_status;
	unsigned int started;
	bool fault;

	/* A system sleep must not stop or start the queue during the reset */
	guard(mutex)(&core->reset.lock);

	/*
	 * The timer runs until the scheduler frees the job, which can be long
	 * after the job has ended. Let a last interrupt be handled first.
	 */
	synchronize_irq(core->irq);

	scoped_guard(mutex, &core->job_lock) {
		if (core->in_flight_job != job)
			return DRM_GPU_SCHED_STAT_NO_HANG;

		/*
		 * From here on the interrupt thread leaves the job alone. If it
		 * could still end the job, the queue would start the next one,
		 * and the reset would hit that. So decide first and print later.
		 */
		atomic_set(&core->reset.pending, 1);

		fault = READ_ONCE(core->iommu_fault);
		started = job->next_task_idx;
		raw_status = rocket_pc_readl(core, INTERRUPT_RAW_STATUS);
		task_status = rocket_pc_readl(core, TASK_STATUS);
	}

	dev_err(core->dev,
		"NPU job timed out%s: %u of %u tasks started, interrupts %#x, task status %#x\n",
		fault ? " after an IOMMU fault" : "", started, job->task_count,
		raw_status, task_status);

	rocket_reset(core, sched_job, fault ? -EIO : -ETIME);

	return DRM_GPU_SCHED_STAT_RESET;
}

static void rocket_reset_work(struct work_struct *work)
{
	struct rocket_core *core;

	core = container_of(work, struct rocket_core, reset.work);

	guard(mutex)(&core->reset.lock);
	rocket_reset(core, NULL, -ECANCELED);
}

static const struct drm_sched_backend_ops rocket_sched_ops = {
	.run_job = rocket_job_run,
	.timedout_job = rocket_job_timedout,
	.free_job = rocket_job_free
};

static irqreturn_t rocket_job_irq_handler_thread(int irq, void *data)
{
	struct rocket_core *core = data;

	rocket_job_handle_irq(core);

	return IRQ_HANDLED;
}

static irqreturn_t rocket_job_irq_handler(int irq, void *data)
{
	struct rocket_core *core = data;
	u32 raw_status = rocket_pc_readl(core, INTERRUPT_RAW_STATUS);
	u32 status = raw_status;

	WARN_ON(raw_status & PC_INTERRUPT_RAW_STATUS_DMA_READ_ERROR);
	WARN_ON(raw_status & PC_INTERRUPT_RAW_STATUS_DMA_WRITE_ERROR);

	/*
	 * Each linked task leaves its raw bit, but only the last interrupts. In
	 * between, this can be the IOMMU's interrupt, which shares the line. The
	 * job must not end then: the NPU is still at work.
	 */
	if (READ_ONCE(core->linked))
		status = rocket_pc_readl(core, INTERRUPT_STATUS);

	if (!(status & (PC_INTERRUPT_RAW_STATUS_DPU_0 |
			PC_INTERRUPT_RAW_STATUS_DPU_1 |
			PC_INTERRUPT_RAW_STATUS_PPU_0 |
			PC_INTERRUPT_RAW_STATUS_PPU_1)))
		return IRQ_NONE;

	core->irq_time = ktime_get();
	rocket_pc_writel(core, INTERRUPT_MASK, 0x0);

	return IRQ_WAKE_THREAD;
}

int rocket_job_init(struct rocket_core *core)
{
	struct drm_sched_init_args args = {
		.ops = &rocket_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.credit_limit = 1,
		.timeout = msecs_to_jiffies(JOB_TIMEOUT_MS),
		.name = dev_name(core->dev),
		.dev = core->dev,
	};
	int ret;

	INIT_WORK(&core->reset.work, rocket_reset_work);
	spin_lock_init(&core->fence_lock);
	mutex_init(&core->job_lock);
	mutex_init(&core->reset.lock);

	core->irq = platform_get_irq(to_platform_device(core->dev), 0);
	if (core->irq < 0)
		return core->irq;

	ret = devm_request_threaded_irq(core->dev, core->irq,
					rocket_job_irq_handler,
					rocket_job_irq_handler_thread,
					IRQF_SHARED, dev_name(core->dev),
					core);
	if (ret) {
		dev_err(core->dev, "failed to request job irq");
		return ret;
	}

	core->reset.wq = alloc_ordered_workqueue("rocket-reset-%d", 0, core->index);
	if (!core->reset.wq)
		return -ENOMEM;

	core->fence_context = dma_fence_context_alloc(1);

	args.timeout_wq = core->reset.wq;
	ret = drm_sched_init(&core->sched, &args);
	if (ret) {
		dev_err(core->dev, "Failed to create scheduler: %d.", ret);
		goto err_sched;
	}

	return 0;

err_sched:
	destroy_workqueue(core->reset.wq);
	return ret;
}

void rocket_job_fini(struct rocket_core *core)
{
	drm_sched_fini(&core->sched);

	cancel_work_sync(&core->reset.work);
	destroy_workqueue(core->reset.wq);
}

int rocket_job_open(struct rocket_file_priv *rocket_priv)
{
	struct rocket_device *rdev = rocket_priv->rdev;
	struct drm_gpu_scheduler **scheds = kmalloc_objs(*scheds,
							 rdev->num_cores);
	unsigned int core;
	int ret;

	if (!scheds)
		return -ENOMEM;

	for (core = 0; core < rdev->num_cores; core++)
		scheds[core] = &rdev->cores[core].sched;

	ret = drm_sched_entity_init(&rocket_priv->sched_entity,
				    DRM_SCHED_PRIORITY_NORMAL,
				    scheds,
				    rdev->num_cores, NULL);
	if (ret)
		kfree(scheds);
	else
		rocket_priv->scheds = scheds;

	return ret;
}

void rocket_job_close(struct rocket_file_priv *rocket_priv)
{
	struct drm_sched_entity *entity = &rocket_priv->sched_entity;

	drm_sched_entity_destroy(entity);
	kfree(rocket_priv->scheds);
}

int rocket_job_is_idle(struct rocket_core *core)
{
	/* If there are any jobs in this HW queue, we're not idle */
	if (atomic_read(&core->sched.credit_count))
		return false;

	return true;
}

void rocket_job_resume_queue(struct rocket_core *core)
{
	guard(mutex)(&core->reset.lock);

	drm_sched_wqueue_start(&core->sched);
}

/*
 * Start no more jobs and wait for the one on the core. The jobs still queued
 * stay queued. A job that never ends is the scheduler's to time out within
 * JOB_TIMEOUT_MS, so wait a second past that, then release the queue and give
 * up.
 *
 * The reset after a timeout starts the queue again, so stop it anew each time.
 * The lock keeps the reset out of the way: while it runs, the core looks idle.
 */
int rocket_job_suspend_queue(struct rocket_core *core)
{
	unsigned long end = jiffies + msecs_to_jiffies(JOB_TIMEOUT_MS + 1000);
	bool idle;

	for (;;) {
		scoped_guard(mutex, &core->reset.lock) {
			drm_sched_wqueue_stop(&core->sched);
			idle = rocket_job_is_idle(core);
		}

		if (idle)
			break;

		if (time_after(jiffies, end)) {
			rocket_job_resume_queue(core);
			return -ETIMEDOUT;
		}

		usleep_range(1000, 2000);
	}

	/* The handler still has the job's runtime PM reference to drop */
	synchronize_irq(core->irq);

	return 0;
}

static int rocket_ioctl_submit_job(struct drm_device *dev, struct drm_file *file,
				   struct drm_rocket_job *job)
{
	struct rocket_device *rdev = to_rocket_device(dev);
	struct rocket_file_priv *file_priv = file->driver_priv;
	struct rocket_job *rjob = NULL;
	int ret = 0;

	if (job->task_count == 0)
		return -EINVAL;

	if (job->flags & ~DRM_ROCKET_JOB_LINKED || job->reserved) {
		drm_dbg(dev, "Unknown flags or reserved field in drm_rocket_job struct.\n");
		return -EINVAL;
	}

	rjob = kzalloc_obj(*rjob);
	if (!rjob)
		return -ENOMEM;

	kref_init(&rjob->refcount);

	rjob->rdev = rdev;
	rjob->linked = job->flags & DRM_ROCKET_JOB_LINKED;
	rjob->vm = rocket_vm_get(file_priv);

	ret = drm_sched_job_init(&rjob->base,
				 &file_priv->sched_entity,
				 1, NULL, file->client_id);
	if (ret)
		goto out_put_job;

	ret = rocket_copy_tasks(dev, file, job, rjob);
	if (ret)
		goto out_cleanup_job;

	ret = drm_gem_objects_lookup(file, u64_to_user_ptr(job->in_bo_handles),
				     job->in_bo_handle_count, &rjob->in_bos);
	if (ret)
		goto out_cleanup_job;

	rjob->in_bo_count = job->in_bo_handle_count;

	ret = drm_gem_objects_lookup(file, u64_to_user_ptr(job->out_bo_handles),
				     job->out_bo_handle_count, &rjob->out_bos);
	if (ret)
		goto out_cleanup_job;

	rjob->out_bo_count = job->out_bo_handle_count;

	ret = rocket_job_push(rjob);
	if (ret)
		goto out_cleanup_job;

out_cleanup_job:
	if (ret)
		drm_sched_job_cleanup(&rjob->base);
out_put_job:
	rocket_job_put(rjob);

	return ret;
}

int rocket_ioctl_submit(struct drm_device *dev, void *data, struct drm_file *file)
{
	struct drm_rocket_submit *args = data;
	struct drm_rocket_job *jobs;
	size_t job_size;
	int ret = 0;
	unsigned int i = 0;

	if (args->job_count == 0)
		return 0;

	if (args->job_struct_size < ROCKET_JOB_SIZE_VER0) {
		drm_dbg(dev, "job_struct_size field in drm_rocket_submit struct is too small.\n");
		return -EINVAL;
	}

	if (args->reserved != 0) {
		drm_dbg(dev, "Reserved field in drm_rocket_submit struct should be 0.\n");
		return -EINVAL;
	}

	/* Fields that user space does not know are 0 */
	job_size = min_t(size_t, args->job_struct_size, sizeof(*jobs));

	jobs = kvzalloc_objs(*jobs, args->job_count);
	if (!jobs) {
		drm_dbg(dev, "Failed to allocate incoming job array\n");
		return -ENOMEM;
	}

	for (i = 0; i < args->job_count; i++) {
		if (copy_from_user(&jobs[i],
				   u64_to_user_ptr(args->jobs) + i * args->job_struct_size,
				   job_size)) {
			ret = -EFAULT;
			drm_dbg(dev, "Failed to copy incoming job array\n");
			goto exit;
		}
	}

	for (i = 0; i < args->job_count; i++) {
		ret = rocket_ioctl_submit_job(dev, file, &jobs[i]);
		if (ret) {
			drm_dbg(dev, "Job %u of %u refused: %d\n",
				i, args->job_count, ret);
			break;
		}
	}

	/*
	 * libdrm repeats an ioctl that returns -EINTR. That is right as long as
	 * nothing is queued, but here it would queue the first jobs twice.
	 */
	if (ret == -EINTR && i > 0)
		ret = -ECANCELED;

exit:
	kvfree(jobs);

	return ret;
}
