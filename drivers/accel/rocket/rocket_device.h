/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2024-2025 Tomeu Vizoso <tomeu@tomeuvizoso.net> */

#ifndef __ROCKET_DEVICE_H__
#define __ROCKET_DEVICE_H__

#include <drm/drm_device.h>
#include <linux/clk.h>
#include <linux/container_of.h>
#include <linux/iommu.h>
#include <linux/platform_device.h>

#include "rocket_core.h"

/* Per-SoC differences, selected by the of_device_id match data. */
struct rocket_soc_data {
	/* The rate of a core with operating points, in Hz, unless user space asks for another */
	unsigned long default_rate;
	/* Address width of the NPU's AXI master */
	unsigned int dma_bits;
	/*
	 * PC_DATA_AMOUNT counts the command stream in units of this many
	 * 64-bit register commands: 2 on RK3588, 1 on RK3568.
	 */
	unsigned int pc_data_amount_scale;
	/*
	 * Offset of the traffic counters from the PC registers, 0 if there are
	 * none there. On the RK3588 this offset is another block.
	 */
	unsigned int counter_offset;
};

struct rocket_device {
	struct drm_device ddev;

	const struct rocket_soc_data *soc;

	struct mutex sched_lock;

	struct rocket_core *cores;
	unsigned int num_cores;
	unsigned int max_cores;
};

struct rocket_device *rocket_device_init(struct platform_device *pdev,
					 const struct drm_driver *rocket_drm_driver,
					 const struct rocket_soc_data *soc);
void rocket_device_fini(struct rocket_device *rdev);
#define to_rocket_device(drm_dev) \
	((struct rocket_device *)(container_of((drm_dev), struct rocket_device, ddev)))

#endif /* __ROCKET_DEVICE_H__ */
