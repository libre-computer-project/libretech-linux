/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright 2019 Collabora ltd. */

#ifndef __PANFROST_JOB_H__
#define __PANFROST_JOB_H__

#include <uapi/drm/panfrost_drm.h>
#include <drm/gpu_scheduler.h>

struct panfrost_device;
struct panfrost_gem_object;
struct panfrost_file_priv;

struct panfrost_job {
	struct drm_sched_job base;

	struct kref refcount;

	struct panfrost_device *pfdev;
	struct panfrost_mmu *mmu;
	struct panfrost_jm_ctx *ctx;

	/* Fence to be signaled by IRQ handler when the job is complete. */
	struct dma_fence *done_fence;

	__u64 jc;
	__u32 requirements;
	__u32 flush_id;

	/* panfrost_device.resume_failures when the job was pushed */
	unsigned int resume_failures;

	struct panfrost_gem_mapping **mappings;
	struct drm_gem_object **bos;
	u32 bo_count;
	/*
	 * bos[0..bo_write_count) may be written by the job: it waits on every
	 * fence on them and leaves a WRITE fence. bos[bo_write_count..bo_count)
	 * are only read: it waits on their WRITE fences alone and leaves a READ
	 * fence, so two jobs that only read a BO do not wait on each other.
	 * SUBMIT always passes bo_write_count == bo_count.
	 */
	u32 bo_write_count;

	/* Fence to be signaled by drm-sched once its done with the job */
	struct dma_fence *render_done_fence;

	struct panfrost_engine_usage *engine_usage;
	bool is_profiled;
	ktime_t start_time;
	u64 start_cycles;

	/* Where the job is on its way through the slot, see panfrost_slot_update() */
	int prio;		/* enum panfrost_queue_prio */
	bool chain_flag;	/* JS_CONFIG_JOB_CHAIN_FLAG */
	bool stopping;		/* told to stop for another job */
	bool was_stopped;	/* did, and has been or will be resumed */
	unsigned long start_jiffies;
	ktime_t stop_time;	/* when it was told to stop */

	/* SUBMIT_BATCH: if true, bos/mappings are shared with another job in
	 * the batch (they point at the first job's arrays). This job must NOT
	 * free bos/mappings in panfrost_job_cleanup; the owning job does.
	 * The job struct itself is always heap-allocated on 6.18 and is freed
	 * unconditionally by panfrost_job_cleanup (kfree). */
	bool shared_bos;
	/* SUBMIT_BATCH secondary: the primary job that owns the shared
	 * bos/mappings arrays.  This secondary holds a refcount on it so the
	 * arrays stay alive until this job completes -- otherwise a secondary
	 * that outlives the primary dereferences freed bos (e.g. in
	 * panfrost_core_dump on a GPU timeout). NULL for a non-shared job. */
	struct panfrost_job *shared_owner;
};

struct panfrost_js_ctx {
	struct drm_sched_entity sched_entity;
	bool enabled;
};

#define NUM_JOB_SLOTS 3

struct panfrost_jm_ctx {
	struct kref refcnt;
	bool destroyed;
	struct drm_sched_entity slot_entity[NUM_JOB_SLOTS];
};

extern const char * const panfrost_engine_names[];

int panfrost_jm_ctx_create(struct drm_file *file,
			   struct drm_panfrost_jm_ctx_create *args);
int panfrost_jm_ctx_destroy(struct drm_file *file, u32 handle);
void panfrost_jm_ctx_put(struct panfrost_jm_ctx *jm_ctx);
struct panfrost_jm_ctx *panfrost_jm_ctx_get(struct panfrost_jm_ctx *jm_ctx);
struct panfrost_jm_ctx *panfrost_jm_ctx_from_handle(struct drm_file *file, u32 handle);

int panfrost_jm_init(struct panfrost_device *pfdev);
void panfrost_jm_fini(struct panfrost_device *pfdev);
int panfrost_jm_open(struct drm_file *file);
void panfrost_jm_close(struct drm_file *file);
void panfrost_jm_stop_file(struct drm_file *file);
void panfrost_jm_reset_interrupts(struct panfrost_device *pfdev);
void panfrost_jm_enable_interrupts(struct panfrost_device *pfdev);
void panfrost_jm_suspend_irq(struct panfrost_device *pfdev);
void panfrost_jm_hold_irq_cpu(struct panfrost_device *pfdev);
void panfrost_jm_release_irq_cpu(struct panfrost_device *pfdev);
int panfrost_jm_is_idle(struct panfrost_device *pfdev);
int panfrost_jm_suspend_queues(struct panfrost_device *pfdev);
void panfrost_jm_resume_queues(struct panfrost_device *pfdev);
int panfrost_job_get_slot(struct panfrost_job *job);
int panfrost_job_push(struct panfrost_job *job);
int panfrost_job_push_batch(struct panfrost_job **jobs, unsigned int count);
void panfrost_job_put(struct panfrost_job *job);

#ifdef CONFIG_DEBUG_FS
void panfrost_sched_debugfs_init(struct drm_minor *minor);
#endif

#endif
