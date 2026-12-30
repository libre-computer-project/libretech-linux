/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/* Copyright (C) 2026 Libre Computer */

#ifndef _UAPI_ADLA_ACCEL_H_
#define _UAPI_ADLA_ACCEL_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_ADLA_GET_PARAM		0x00
#define DRM_ADLA_BO_CREATE		0x01
#define DRM_ADLA_BO_MMAP_OFFSET		0x02
#define DRM_ADLA_SUBMIT			0x03
#define DRM_ADLA_JOB_STATE		0x04
#define DRM_ADLA_SUBMIT_LAYER		0x05

/* Highest value of drm_adla_submit.cmd_count */
#define DRM_ADLA_SUBMIT_MAX_CMDS	1016
/* Highest values in struct drm_adla_submit_layer */
#define DRM_ADLA_LAYER_MAX_REGS		266
#define DRM_ADLA_LAYER_MAX_BOS		16

/**
 * enum drm_adla_param - values that DRM_IOCTL_ADLA_GET_PARAM returns
 */
enum drm_adla_param {
	/** @DRM_ADLA_PARAM_MASTER_REV: REV register of the command parser. */
	DRM_ADLA_PARAM_MASTER_REV = 0,
	/** @DRM_ADLA_PARAM_CORE_REV: REV register of the compute core. */
	DRM_ADLA_PARAM_CORE_REV = 1,
	/** @DRM_ADLA_PARAM_SRAM_SIZE: On-chip AXI SRAM size in bytes (0 if unavailable). */
	DRM_ADLA_PARAM_SRAM_SIZE = 2,
};

/**
 * struct drm_adla_get_param - read one property of the device
 */
struct drm_adla_get_param {
	/** @param: Input, one of enum drm_adla_param. */
	__u32 param;
	/** @pad: Must be zero. */
	__u32 pad;
	/** @value: Output. */
	__u64 value;
};

/* Allocate buffer from on-chip AXI SRAM instead of system RAM */
#define DRM_ADLA_BO_SRAM		(1 << 0)

/**
 * struct drm_adla_bo_create - allocate a buffer
 */
struct drm_adla_bo_create {
	/** @size: Input: size in bytes. Output: size rounded up to pages. */
	__u64 size;
	/** @flags: Zero or DRM_ADLA_BO_SRAM. */
	__u32 flags;
	/** @handle: Output: GEM handle. */
	__u32 handle;
	/**
	 * @iova: Output: address of the buffer for the engine. It is valid in
	 * jobs of the file that created the buffer.
	 */
	__u64 iova;
};

/**
 * struct drm_adla_bo_mmap_offset - get the offset to pass to mmap()
 */
struct drm_adla_bo_mmap_offset {
	/** @handle: Input: GEM handle. */
	__u32 handle;
	/** @pad: Must be zero. */
	__u32 pad;
	/** @offset: Output. */
	__u64 offset;
};

/**
 * struct drm_adla_submit - queue a job
 *
 * The words of a job go to the command parser. Only opcodes 0x70 (no
 * operation, all other bits zero) and 0x7e (set the software ID to bits 23:0)
 * are allowed for now. The driver adds the command that ends the job.
 */
struct drm_adla_submit {
	/** @cmds: Pointer to an array of __u32 command words. */
	__u64 cmds;
	/** @cmd_count: Number of words, 1 to DRM_ADLA_SUBMIT_MAX_CMDS. */
	__u32 cmd_count;
	/** @flags: Must be zero. */
	__u32 flags;
	/**
	 * @out_sync: Handle of a sync object. It receives the fence of the
	 * job, which carries an error if the job failed.
	 */
	__u32 out_sync;
	/**
	 * @stamp: The engine writes this value to its time stamp register as
	 * the last step of the job. See &drm_adla_job_state.time_stamp.
	 */
	__u32 stamp;
};

/* Units of a layer, in the order in which their registers follow */
#define DRM_ADLA_UNIT_SF		(1 << 11)	/* special function, 5 words */
#define DRM_ADLA_UNIT_RS		(1 << 10)	/* reshape/DMA, 34 words */
#define DRM_ADLA_UNIT_MC		(1 << 9)	/* convolution, 39 words */
#define DRM_ADLA_UNIT_DM_CF		(1 << 8)	/* its input, 18 words */
#define DRM_ADLA_UNIT_DM_CW		(1 << 7)	/* its weights, 13 words */
#define DRM_ADLA_UNIT_PE		(1 << 6)	/* bias and scale, 23 words */
#define DRM_ADLA_UNIT_DW		(1 << 5)	/* depthwise, 20 words */
#define DRM_ADLA_UNIT_DM_DF		(1 << 4)	/* its input, 18 words */
#define DRM_ADLA_UNIT_DM_DW		(1 << 3)	/* its weights, 13 words */
#define DRM_ADLA_UNIT_PX		(1 << 2)	/* bias and scale, 23 words */
#define DRM_ADLA_UNIT_PW_E		(1 << 1)	/* early output, 30 words */
#define DRM_ADLA_UNIT_PW_X		(1 << 0)	/* output, 30 words */

/**
 * struct drm_adla_submit_layer - queue one layer of a neural network
 *
 * The driver writes all command words itself. It refuses this ioctl with
 * -EOPNOTSUPP unless its module parameter "layers" is set.
 *
 * Every address in the registers must be zero or lie in one of the buffers
 * listed here, and the whole output must fit into one of them. Only 8-bit
 * output without compression, groups, reshape or transpose is allowed.
 *
 * Since version 0.6 of the driver, a layer must have DRM_ADLA_UNIT_MC, _DM_CW,
 * _PE, _DW and _PX, and no DRM_ADLA_UNIT_DM_DF. All sizes must fit together,
 * and every area that a unit reads must lie in one of the buffers. What a
 * layer leaves in the on-chip buffers is there for the next layer of the same
 * file, unless a layer of another file or a reset comes in between.
 */
struct drm_adla_submit_layer {
	/** @regs: Pointer to an array of __u32, the registers of each unit. */
	__u64 regs;
	/** @bo_handles: Pointer to an array of __u32 GEM handles. */
	__u64 bo_handles;
	/** @units: DRM_ADLA_UNIT_* bits. DRM_ADLA_UNIT_PW_X must be set. */
	__u32 units;
	/** @reg_count: Number of registers, the sum over all units. */
	__u32 reg_count;
	/** @bo_count: Number of handles, 1 to DRM_ADLA_LAYER_MAX_BOS. */
	__u32 bo_count;
	/** @flags: Must be zero. */
	__u32 flags;
	/** @out_sync: As in struct drm_adla_submit. */
	__u32 out_sync;
	/** @stamp: As in struct drm_adla_submit. */
	__u32 stamp;
};

/** enum drm_adla_job_result - how a job ended */
enum drm_adla_job_result {
	/** @DRM_ADLA_JOB_NONE: This file has not run a job yet. */
	DRM_ADLA_JOB_NONE = 0,
	/** @DRM_ADLA_JOB_RUNNING: A job is on the engine now. */
	DRM_ADLA_JOB_RUNNING = 1,
	/** @DRM_ADLA_JOB_DONE: The job ended normally. */
	DRM_ADLA_JOB_DONE = 2,
	/** @DRM_ADLA_JOB_ERROR: The engine reported an error. */
	DRM_ADLA_JOB_ERROR = 3,
	/** @DRM_ADLA_JOB_TIMEOUT: The job did not end in time. */
	DRM_ADLA_JOB_TIMEOUT = 4,
};

/**
 * struct drm_adla_job_state - state of the engine when a job ended
 *
 * All fields are output. They describe the latest job of this file that ran,
 * never the job of another file. Apart from the first two they are raw
 * register values.
 */
struct drm_adla_job_state {
	/** @result: One of &enum drm_adla_job_result. */
	__u32 result;
	/** @seqno: Number of the job. */
	__u32 seqno;
	/** @time_stamp: The stamp of the latest job that reached its end. */
	__u32 time_stamp;
	/** @sw_group_id: Software group ID of the parser. */
	__u32 sw_group_id;
	/** @ring_read: Read offset in the command ring. */
	__u32 ring_read;
	/** @ring_parse: Parse offset in the command ring. */
	__u32 ring_parse;
	/** @ring_write: Write offset in the command ring. */
	__u32 ring_write;
	/** @status: Status of the parser. */
	__u32 status;
	/** @error_word: The word at which the parser found an error. */
	__u32 error_word;
	/** @irq_raw: Interrupts of the parser. */
	__u32 irq_raw;
	/** @idle: Idle bits of the parser. */
	__u32 idle;
	/** @core_status: Status of the core. */
	__u32 core_status;
	/** @core_irq_raw: Interrupts of the core. */
	__u32 core_irq_raw;
	/** @core_idle: Idle bits of the core. */
	__u32 core_idle;
	/** @core_bus_error: Bus errors of the core. */
	__u32 core_bus_error;
	/** @mmu_fault_unit: The unit that used an unmapped address. */
	__u32 mmu_fault_unit;
	/** @mmu_fault_addr: The unmapped address, low half. */
	__u32 mmu_fault_addr;
	/** @mmu_fault_addr_hi: The unmapped address, high half. */
	__u32 mmu_fault_addr_hi;
	/** @core_error_word: The word at which the core's parser stopped. */
	__u32 core_error_word;
	/** @core_report: Units of the core that hang, and what they wait for. */
	__u32 core_report;
};

#define DRM_IOCTL_ADLA_GET_PARAM \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_ADLA_GET_PARAM, \
		 struct drm_adla_get_param)
#define DRM_IOCTL_ADLA_BO_CREATE \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_ADLA_BO_CREATE, \
		 struct drm_adla_bo_create)
#define DRM_IOCTL_ADLA_BO_MMAP_OFFSET \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_ADLA_BO_MMAP_OFFSET, \
		 struct drm_adla_bo_mmap_offset)
#define DRM_IOCTL_ADLA_SUBMIT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_ADLA_SUBMIT, \
		struct drm_adla_submit)
#define DRM_IOCTL_ADLA_JOB_STATE \
	DRM_IOR(DRM_COMMAND_BASE + DRM_ADLA_JOB_STATE, \
		struct drm_adla_job_state)
#define DRM_IOCTL_ADLA_SUBMIT_LAYER \
	DRM_IOW(DRM_COMMAND_BASE + DRM_ADLA_SUBMIT_LAYER, \
		struct drm_adla_submit_layer)

#if defined(__cplusplus)
}
#endif

#endif /* _UAPI_ADLA_ACCEL_H_ */
