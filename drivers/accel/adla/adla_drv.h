/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (C) 2026 Libre Computer */

#ifndef __ADLA_DRV_H__
#define __ADLA_DRV_H__

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/ratelimit_types.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

#include <drm/drm_device.h>
#include <drm/drm_mm.h>
#include <drm/gpu_scheduler.h>
#include <uapi/drm/adla_accel.h>

#include "adla_regs.h"

struct clk_bulk_data;
struct dma_pool;
struct drm_gem_object;
struct gen_pool;
struct seq_file;
struct sg_table;

/* Bits of the test_mode module parameter */
#define ADLA_TEST_NO_IRQ	BIT(0)	/* jobs end without an interrupt */
#define ADLA_TEST_NO_MMU	BIT(1)	/* fetch commands by physical address */
#define ADLA_TEST_BAD_ADDR	BIT(2)	/* fetch commands from an unmapped address */

struct adla_device {
	struct drm_device drm;
	void __iomem *regs;
	struct clk_bulk_data *clks;
	int num_clks;
	int irq;
	u32 master_rev;
	u32 core_rev;

	/* On-chip AXI SRAM pool (optional) */
	struct gen_pool *sram_pool;
	phys_addr_t sram_phys;
	size_t sram_size;

	/* Page tables, all levels */
	struct dma_pool *pt_pool;

	/*
	 * Command memory: the ring, then ADLA_QUEUE_SLOTS core queues.
	 * Jobs of the same VM pipeline directly into the ring without waiting
	 * for idle between layers.
	 */
	u32 *ring;
	dma_addr_t ring_dma;
	/* The ring's address in the engine, or zero while the parser is off */
	u32 ring_base;
	/* Offset in bytes behind the last job */
	u32 ring_pos;
	/* Next queue slot (0 .. ADLA_QUEUE_SLOTS - 1) */
	u32 queue_slot;
	/* VM currently loaded in the MMU, and its mapping generation */
	u64 active_vm_id;
	u64 active_vm_gen;
	/* The last reset failed, so the state of the parser is unknown */
	bool needs_reset;

	struct drm_gpu_scheduler sched;
	u64 fence_context;
	u64 emit_seqno;
	/* The lock of all job fences */
	spinlock_t fence_lock;
	/* A reset failed, take no more jobs */
	bool dead;
	/* Whose data is in the on-chip buffers, an adla_vm.id */
	u64 buffers_owner;

	/* Protects the members below */
	spinlock_t job_lock;
	struct list_head in_flight;
	wait_queue_head_t idle_wq;
	/* The latest job that was started, until it is freed */
	struct adla_job *hw_job;
	struct drm_adla_job_state last_job;
	/* Jobs that had ended when their timeout came */
	u32 lost_irqs;

	/*
	 * Users can make jobs fail as often as they like. Each kind of message
	 * has a limit of its own, so that failed jobs do not hide the others:
	 * failed jobs, faults of the engine or the driver, lost interrupts.
	 */
	struct ratelimit_state job_msgs;
	struct ratelimit_state fault_msgs;
	struct ratelimit_state lost_msgs;

	/* Jobs that exist, including those that ended but are not freed */
	atomic_t num_jobs;
	/* Numbers the address spaces, starts from 1 */
	atomic64_t num_vms;

	/* Protects the two members below */
	struct mutex files_lock;
	struct list_head files;
	bool gone;
};

#define to_adla_device(d)	container_of(d, struct adla_device, drm)

/* An address space of the engine. Each open file has one. */
struct adla_vm {
	struct kref refcount;
	/* Never used again, unlike the pointer */
	u64 id;
	struct adla_device *adla;
	/* Protects the page tables and the address allocator */
	struct mutex lock;
	struct drm_mm mm;
	u64 *l1;
	dma_addr_t l1_dma;
	/* Where unmapped addresses lead to */
	u32 *dummy;
	dma_addr_t dummy_dma;
	struct adla_pt_l2 *l2[ADLA_MMU_L1_USED];
	/* Bumped whenever a new mapping is added; forces MMU TLB flush */
	u64 tlbi_gen;
	/* The latest job in this address space, under adla_device.job_lock */
	struct drm_adla_job_state last_job;
};

struct adla_job {
	struct drm_sched_job base;
	struct list_head node;
	u32 ring_end;
	struct adla_device *adla;
	struct adla_vm *vm;
	/* Allocated early, because run_job() must not allocate */
	struct dma_fence *done_fence;
	/* Buffers of a layer. The job holds them until it is freed. */
	struct drm_gem_object **bos;
	u32 bo_count;
	/* Buffers whose last user went away while the job was on the engine */
	struct list_head dead_bos;
	/* Units of a layer, or zero for a job of the parser alone */
	u32 units;
	u32 seqno;
	u32 stamp;
	/* False only in a test mode: the job ends without an interrupt */
	bool has_irq;
	/* Command words, or the registers of a layer */
	u32 cmd_count;
	u32 cmds[] __counted_by(cmd_count);
};

struct adla_file {
	/* In adla_device.files; empty when the entity is gone */
	struct list_head node;
	struct adla_vm *vm;
	struct drm_sched_entity entity;
	/* Keeps the jobs of this file in the order of their fences */
	struct mutex submit_lock;
};

static inline u32 adla_core_read(struct adla_device *adla, u32 reg)
{
	return readl(adla->regs + ADLA_CORE + reg);
}

static inline void adla_core_write(struct adla_device *adla, u32 reg, u32 val)
{
	writel(val, adla->regs + ADLA_CORE + reg);
}

static inline u32 adla_master_read(struct adla_device *adla, u32 reg)
{
	return readl(adla->regs + ADLA_MASTER + reg);
}

static inline void adla_master_write(struct adla_device *adla, u32 reg, u32 val)
{
	writel(val, adla->regs + ADLA_MASTER + reg);
}

/* adla_drv.c */
extern int adla_test_mode;
extern bool adla_layers;
void adla_hw_mask_irqs(struct adla_device *adla);
int adla_hw_wait_idle(struct adla_device *adla);
int adla_hw_reset(struct adla_device *adla);
void adla_hw_clear_buffers(struct adla_device *adla);
void adla_bo_release_list(struct list_head *list);
bool adla_bo_in_vm(struct drm_gem_object *obj, struct adla_vm *vm);
void adla_bo_range(struct drm_gem_object *obj, u64 *start, u64 *end);

/* adla_mmu.c */
int adla_mmu_init(struct adla_device *adla);
int adla_mmu_enable(struct adla_device *adla, struct adla_vm *vm);
void adla_mmu_disable(struct adla_device *adla);
struct adla_vm *adla_vm_create(struct adla_device *adla);
struct adla_vm *adla_vm_get(struct adla_vm *vm);
void adla_vm_put(struct adla_vm *vm);
int adla_vm_map_sgt(struct adla_vm *vm, struct drm_mm_node *node,
		    struct sg_table *sgt, size_t size);
void adla_vm_unmap(struct adla_vm *vm, struct drm_mm_node *node);

/* adla_layer.c */
int adla_layer_check(struct adla_job *job);

/* adla_job.c */
int adla_job_init(struct adla_device *adla);
void adla_job_fini(struct adla_device *adla);
bool adla_job_keep_bo(struct adla_vm *vm, struct list_head *node);
int adla_job_open(struct adla_device *adla, struct adla_file *afile);
void adla_job_close(struct adla_device *adla, struct adla_file *afile);
int adla_job_suspend(struct adla_device *adla);
void adla_job_resume(struct adla_device *adla);
void adla_job_print_state(struct adla_device *adla, struct seq_file *m);
void adla_job_print_lost_irqs(struct adla_device *adla, struct seq_file *m);
int adla_ioctl_submit_layer(struct drm_device *drm, void *data,
			    struct drm_file *file);
int adla_ioctl_submit(struct drm_device *drm, void *data,
		      struct drm_file *file);
int adla_ioctl_job_state(struct drm_device *drm, void *data,
			 struct drm_file *file);

#endif
