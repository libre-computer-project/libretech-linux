/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2024-2025 Tomeu Vizoso <tomeu@tomeuvizoso.net> */

#ifndef __ROCKET_CORE_H__
#define __ROCKET_CORE_H__

#include <drm/gpu_scheduler.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/mutex_types.h>
#include <linux/reset.h>

#include "rocket_devfreq.h"
#include "rocket_registers.h"

#define rocket_pc_readl(core, reg) \
	readl((core)->pc_iomem + (REG_PC_##reg))
#define rocket_pc_writel(core, reg, value) \
	writel(value, (core)->pc_iomem + (REG_PC_##reg))

#define rocket_cna_readl(core, reg) \
	readl((core)->cna_iomem + (REG_CNA_##reg) - REG_CNA_S_STATUS)
#define rocket_cna_writel(core, reg, value) \
	writel(value, (core)->cna_iomem + (REG_CNA_##reg) - REG_CNA_S_STATUS)

#define rocket_core_readl(core, reg) \
	readl((core)->core_iomem + (REG_CORE_##reg) - REG_CORE_S_STATUS)
#define rocket_core_writel(core, reg, value) \
	writel(value, (core)->core_iomem + (REG_CORE_##reg) - REG_CORE_S_STATUS)

/*
 * Traffic counters, from the vendor driver's rknpu_old_top_amount and
 * rknpu_clear_rw_amount(). Offsets from rocket_soc_data.counter_offset.
 */
#define ROCKET_COUNTER_CLEAR		0x10
#define ROCKET_COUNTER_CLEAR_ASSERT	0x80000101
#define ROCKET_COUNTER_CLEAR_RELEASE	0x00000101
#define ROCKET_COUNTER_DT_WR		0x34
#define ROCKET_COUNTER_DT_RD		0x38
#define ROCKET_COUNTER_WT_RD		0x3c
#define ROCKET_COUNTER_SIZE		0x40

enum rocket_clk {
	ROCKET_CLK_ACLK,
	ROCKET_CLK_HCLK,
	ROCKET_CLK_NPU,
	ROCKET_CLK_PCLK,
	ROCKET_CLK_MAX,
};

struct rocket_core {
	struct device *dev;
	struct rocket_device *rdev;
	/*
	 * Hardware number of the core: its position among the core nodes in
	 * the devicetree.
	 */
	unsigned int index;

	int irq;
	void __iomem *pc_iomem;
	void __iomem *cna_iomem;
	void __iomem *core_iomem;
	void __iomem *counter_iomem;	/* NULL where there are no counters */
	struct clk_bulk_data clks[ROCKET_CLK_MAX];
	struct reset_control_bulk_data resets[2];
	struct rocket_devfreq devfreq;

	struct iommu_group *iommu_group;
	/* Tells whose IOMMU a fault came from. Only compared, never followed. */
	struct device_node *iommu_node;
	/* The IOMMU has reported a fault since the job in flight was started */
	bool iommu_fault;

	struct mutex job_lock;
	struct rocket_job *in_flight_job;
	/* What was started last is linked. For the hard interrupt handler. */
	bool linked;

	/* For the rocket_job_done event */
	ktime_t job_start;
	ktime_t irq_time;
	bool counters_cleared;

	spinlock_t fence_lock;

	struct {
		struct workqueue_struct *wq;
		struct work_struct work;
		atomic_t pending;
		/* Held while a reset or a system sleep stops or starts the queue */
		struct mutex lock;
	} reset;

	/*
	 * Counts the system resumes that did not switch the core on. A job that
	 * was pushed before one of them does not run any more.
	 */
	unsigned int resume_failures;

	struct drm_gpu_scheduler sched;
	u64 fence_context;
	u64 emit_seqno;
};

int rocket_core_init(struct rocket_core *core);
void rocket_core_fini(struct rocket_core *core);
void rocket_core_reset(struct rocket_core *core);

#endif
