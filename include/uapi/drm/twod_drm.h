/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * twod DRM render-node uAPI.
 *
 * All user pointers are __u64; all structs are naturally aligned with explicit
 * zeroed padding and sizes that are multiples of 8 bytes. Reserved fields,
 * unused flag bits, and unknown extension names return -EINVAL.
 */
#ifndef _UAPI_DRM_TWOD_DRM_H
#define _UAPI_DRM_TWOD_DRM_H

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_TWOD_UAPI_VERSION		1
#define DRM_TWOD_SEQNO_PAGE_VERSION	1
#define DRM_TWOD_SEQNO_PAGE_MAGIC	0x54574F44U /* "TWOD" */

#define DRM_TWOD_GET_CAPS		0x00
#define DRM_TWOD_QUEUE_CREATE		0x01
#define DRM_TWOD_QUEUE_DESTROY		0x02
#define DRM_TWOD_QUEUE_ACK_ERROR	0x03
#define DRM_TWOD_STATE_CREATE		0x04
#define DRM_TWOD_STATE_DESTROY		0x05
#define DRM_TWOD_SUBMIT			0x06
#define DRM_TWOD_WAIT			0x07
#define DRM_TWOD_GRANT			0x08
#define DRM_TWOD_SURFACE_IMPORT		0x09
#define DRM_TWOD_SURFACE_DESTROY	0x0a
#define DRM_TWOD_PREPARE		0x0b

#define DRM_TWOD_CAP_PREPARE		(1U << 0)

/* Per-queue read-only mmap seqno page */
struct drm_twod_seqno_err {
	__u64 epoch;
	__u64 first_err_seqno;
};

struct drm_twod_seqno_page {
	__u32 live;			/* DRM_TWOD_SEQNO_PAGE_MAGIC while live, 0 on unplug */
	__u32 seq_word;			/* seqlock: odd = writer active, even = stable */
	__u64 retired_seqno;		/* monotonic max retired seqno */
	__u64 kicked_seqno;		/* last kicked seqno on this queue */
	__u64 kick_ns;			/* monotonic ns of last kick */
	__u64 busy_until_ns;		/* advisory spin bound (kick_ns + estimate) */
	struct drm_twod_seqno_err err[2];
};

/* Extension chain header */
struct drm_twod_ext {
	__u32 name;
	__u32 flags;
	__u64 next;
};

/* User-pointer array descriptor */
struct drm_twod_array {
	__u64 ptr;
	__u32 count;
	__u32 stride;
};

/* Scheduling classes (matches enum twod_sched_class) */
#define DRM_TWOD_CLASS_GRANTED		0
#define DRM_TWOD_CLASS_INTERACTIVE	1
#define DRM_TWOD_CLASS_BULK		2

struct drm_twod_get_caps {
	__u32 version;			/* out: DRM_TWOD_UAPI_VERSION */
	__u32 seqno_page_version;	/* out: DRM_TWOD_SEQNO_PAGE_VERSION */
	__u32 min_width;		/* out */
	__u32 min_height;		/* out */
	__u32 max_width;		/* out */
	__u32 max_height;		/* out */
	__u32 quantum_us;		/* out */
	__u32 max_rects;		/* out */
	__u32 max_credits;		/* out */
	__u32 features;			/* out */
	__u32 max_job_stride;		/* out: sizeof(struct drm_twod_submit_job) */
	__u32 reserved0;		/* must be 0 */
	__u64 extensions;		/* in: 0 or pointer to drm_twod_ext */
};

struct drm_twod_queue_create {
	__u32 sched_class;		/* in: DRM_TWOD_CLASS_* */
	__u32 credits;			/* in: 1..max_credits */
	__u32 crtc_id;			/* in: 0 = unbound */
	__u32 flags;			/* in: must be 0 */
	__u32 queue_id;			/* out */
	__u32 reserved0;		/* in: must be 0 */
	__u64 seqno_mmap_offset;	/* out: mmap offset for drm_twod_seqno_page */
	__u64 extensions;		/* in: 0 or pointer to drm_twod_ext */
};

struct drm_twod_queue_destroy {
	__u32 queue_id;			/* in */
	__u32 flags;			/* in: must be 0 */
};

struct drm_twod_queue_ack_error {
	__u32 queue_id;			/* in */
	__u32 flags;			/* in: must be 0 */
};

struct drm_twod_state_create {
	__u64 params_ptr;		/* in: user pointer to backend state params */
	__u32 params_size;		/* in: bytes */
	__u32 flags;			/* in: must be 0 */
	__u32 state_id;			/* out */
	__u32 reserved0;		/* in: must be 0 */
	__u64 extensions;		/* in: 0 or pointer to drm_twod_ext */
};

struct drm_twod_state_destroy {
	__u32 state_id;			/* in */
	__u32 flags;			/* in: must be 0 */
};

/*
 * Portable DRM blit/scale/CSC state payload passed via
 * drm_twod_state_create.{params_ptr,params_size}. Backends translate DRM
 * fourccs into their native hardware format table and validate stride/height
 * against the imported dma-buf surface sizes (R8).
 */
#define DRM_TWOD_STATE_BLIT_MAGIC	0x3244424CU /* "2DBL" */
#define DRM_TWOD_STATE_BLIT2_MAGIC	0x32444232U /* "2DB2" */
#define DRM_TWOD_STATE_BLIT3_MAGIC	0x32444233U /* "2DB3" */

#define DRM_TWOD_CSC_BT601_LIMITED	0
#define DRM_TWOD_CSC_BT709_LIMITED	1
#define DRM_TWOD_CSC_BT601_FULL		2
#define DRM_TWOD_CSC_BT709_FULL		3
#define DRM_TWOD_CSC_BT2020_LIMITED	4
#define DRM_TWOD_CSC_CUSTOM		5

struct drm_twod_blit_params_v3 {
	__u32 magic;			/* DRM_TWOD_STATE_BLIT3_MAGIC */
	__u32 flags;			/* must be 0 */
	__u32 src_fourcc;		/* DRM_FORMAT_* */
	__u32 src_w;
	__u32 src_h;
	__u32 src_stride;
	__u32 dst_fourcc;		/* DRM_FORMAT_* */
	__u32 dst_w;
	__u32 dst_h;
	__u32 dst_stride;
	__u32 src_x;
	__u32 src_y;
	__u32 dst_x;
	__u32 dst_y;
	__u32 src_buf_h;		/* 0 = src_y + src_h */
	__u32 dst_buf_h;		/* 0 = dst_y + dst_h */
	__u32 csc_mode;			/* DRM_TWOD_CSC_* */
	__u32 round_mode;		/* 0 = truncate, 1 = round */
	__s16 csc_coef[9];		/* S2.10 (1024 = 1.0) when CUSTOM */
	__s16 csc_pre[3];		/* 10-bit signed pre-offset Y/Cb/Cr */
	__u16 csc_post[3];		/* 10-bit unsigned post-offset Y/Cb/Cr */
	__u16 reserved;			/* must be 0 */
};

struct drm_twod_blit_params {
	__u32 magic;			/* DRM_TWOD_STATE_BLIT_MAGIC */
	__u32 flags;			/* must be 0 */
	__u32 src_fourcc;		/* DRM_FORMAT_* */
	__u32 src_w;
	__u32 src_h;
	__u32 src_stride;		/* bytes per line (Y plane for NV12/NV21) */
	__u32 dst_fourcc;		/* DRM_FORMAT_* */
	__u32 dst_w;
	__u32 dst_h;
	__u32 dst_stride;		/* bytes per line (Y plane for NV12/NV21) */
};

/*
 * Extended blit state with sub-rectangle coordinates (src_x, src_y, dst_x,
 * dst_y) for damage-clipped partial redraws, strip blits, and cropped
 * thumbnailing/VPP. src_buf_h/dst_buf_h specify full plane height for
 * semi-planar YUV UV-offset calculation (0 = y + h).
 */
struct drm_twod_blit_params_v2 {
	__u32 magic;			/* DRM_TWOD_STATE_BLIT2_MAGIC */
	__u32 flags;			/* must be 0 */
	__u32 src_fourcc;		/* DRM_FORMAT_* */
	__u32 src_w;
	__u32 src_h;
	__u32 src_stride;		/* bytes per line (Y plane for NV12/NV21) */
	__u32 dst_fourcc;		/* DRM_FORMAT_* */
	__u32 dst_w;
	__u32 dst_h;
	__u32 dst_stride;		/* bytes per line (Y plane for NV12/NV21) */
	__u32 src_x;
	__u32 src_y;
	__u32 dst_x;
	__u32 dst_y;
	__u32 src_buf_h;		/* 0 = src_y + src_h */
	__u32 dst_buf_h;		/* 0 = dst_y + dst_h */
};

#define DRM_TWOD_JOB_REFUSE_OVER_BUDGET	(1U << 0)
#define DRM_TWOD_JOB_FLAGS_MASK		(DRM_TWOD_JOB_REFUSE_OVER_BUDGET)

struct drm_twod_submit_job {
	__u32 state_id;			/* in: 0 = stateless, or STATE_CREATE id */
	__u32 flags;			/* in: DRM_TWOD_JOB_* */
	__u32 estimate_us;		/* in: estimated runtime in us */
	__u32 timeout_ms;		/* in: 0 = engine default */
	__u32 src_surface_id;		/* in: 0 = none, or SURFACE_IMPORT id */
	__u32 dst_surface_id;		/* in: 0 = none, or SURFACE_IMPORT id */
	__u64 table_id;			/* in: 0 = none, or heavy table id */
	__u64 seqno;			/* out: assigned queue seqno */
	__u64 epoch;			/* out: queue error epoch */
	__u64 extensions;		/* in: 0 or pointer to drm_twod_ext */
};

#define DRM_TWOD_SUBMIT_WAIT		(1U << 0)
#define DRM_TWOD_SUBMIT_NOWAIT		(1U << 1)
#define DRM_TWOD_SUBMIT_END_OF_FRAME	(1U << 2)
#define DRM_TWOD_SUBMIT_WAITER_SPINNER	(1U << 3)
#define DRM_TWOD_SUBMIT_OUT_FENCE	(1U << 4)
#define DRM_TWOD_SUBMIT_FLAGS_MASK	(DRM_TWOD_SUBMIT_WAIT | \
					 DRM_TWOD_SUBMIT_NOWAIT | \
					 DRM_TWOD_SUBMIT_END_OF_FRAME | \
					 DRM_TWOD_SUBMIT_WAITER_SPINNER | \
					 DRM_TWOD_SUBMIT_OUT_FENCE)

struct drm_twod_submit {
	__u32 queue_id;			/* in */
	__u32 flags;			/* in: DRM_TWOD_SUBMIT_* */
	struct drm_twod_array jobs;	/* in/out: array of drm_twod_submit_job */
	__s32 in_fence_fd;		/* in: -1 = none, >= 0 = sync_file fd */
	__s32 out_fence_fd;		/* out: installed sync_file fd if OUT_FENCE */
	__u64 extensions;		/* in: 0 or pointer to drm_twod_ext */
};

struct drm_twod_grant {
	__s32 kms_fd;			/* in: DRM primary-node fd (current master) */
	__u32 flags;			/* in: must be 0 */
};

#define DRM_TWOD_SURFACE_NEVER_SHARED	(1U << 0)
#define DRM_TWOD_SURFACE_FLAGS_MASK	(DRM_TWOD_SURFACE_NEVER_SHARED)

struct drm_twod_surface_import {
	__s32 dmabuf_fd;		/* in: dma-buf fd */
	__u32 flags;			/* in: DRM_TWOD_SURFACE_* */
	__u32 surface_id;		/* out */
	__u32 reserved0;		/* in: must be 0 */
	__u64 size;			/* out: imported buffer size in bytes */
	__u64 extensions;		/* in: 0 or pointer to drm_twod_ext */
};

struct drm_twod_surface_destroy {
	__u32 surface_id;		/* in */
	__u32 flags;			/* in: must be 0 */
};

/* K34 feature-gated frame-start PREPARE */
struct drm_twod_prepare {
	__u32 queue_id;			/* in: granted queue ID */
	__u32 flags;			/* in: must be 0 */
	__u64 next_vblank_ns;		/* in: CLOCK_MONOTONIC ns */
	__u64 period_ns;		/* in: 0 = disarm window */
	__u64 early_margin_ns;		/* in: lead time before vblank */
	__u64 extensions;		/* in: 0 or pointer to drm_twod_ext */
};

#define DRM_TWOD_WAIT_NO_SPIN		(1U << 0)
#define DRM_TWOD_WAIT_FLAGS_MASK	(DRM_TWOD_WAIT_NO_SPIN)

struct drm_twod_wait {
	__u32 queue_id;			/* in */
	__u32 flags;			/* in: DRM_TWOD_WAIT_* */
	__u64 seqno;			/* in: target seqno */
	__u64 timeout_ns;		/* in: relative timeout in ns */
	__s32 status;			/* out: 0 or negative errno */
	__u32 reserved0;		/* in: must be 0 */
	__u64 extensions;		/* in: 0 or pointer to drm_twod_ext */
};

#define DRM_IOCTL_TWOD_GET_CAPS		DRM_IOWR(DRM_COMMAND_BASE + DRM_TWOD_GET_CAPS, struct drm_twod_get_caps)
#define DRM_IOCTL_TWOD_QUEUE_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_TWOD_QUEUE_CREATE, struct drm_twod_queue_create)
#define DRM_IOCTL_TWOD_QUEUE_DESTROY	DRM_IOW(DRM_COMMAND_BASE + DRM_TWOD_QUEUE_DESTROY, struct drm_twod_queue_destroy)
#define DRM_IOCTL_TWOD_QUEUE_ACK_ERROR	DRM_IOW(DRM_COMMAND_BASE + DRM_TWOD_QUEUE_ACK_ERROR, struct drm_twod_queue_ack_error)
#define DRM_IOCTL_TWOD_STATE_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_TWOD_STATE_CREATE, struct drm_twod_state_create)
#define DRM_IOCTL_TWOD_STATE_DESTROY	DRM_IOW(DRM_COMMAND_BASE + DRM_TWOD_STATE_DESTROY, struct drm_twod_state_destroy)
#define DRM_IOCTL_TWOD_SUBMIT		DRM_IOWR(DRM_COMMAND_BASE + DRM_TWOD_SUBMIT, struct drm_twod_submit)
#define DRM_IOCTL_TWOD_WAIT		DRM_IOWR(DRM_COMMAND_BASE + DRM_TWOD_WAIT, struct drm_twod_wait)
#define DRM_IOCTL_TWOD_GRANT		DRM_IOW(DRM_COMMAND_BASE + DRM_TWOD_GRANT, struct drm_twod_grant)
#define DRM_IOCTL_TWOD_SURFACE_IMPORT	DRM_IOWR(DRM_COMMAND_BASE + DRM_TWOD_SURFACE_IMPORT, struct drm_twod_surface_import)
#define DRM_IOCTL_TWOD_SURFACE_DESTROY	DRM_IOW(DRM_COMMAND_BASE + DRM_TWOD_SURFACE_DESTROY, struct drm_twod_surface_destroy)
#define DRM_IOCTL_TWOD_PREPARE		DRM_IOW(DRM_COMMAND_BASE + DRM_TWOD_PREPARE, struct drm_twod_prepare)

#if defined(__cplusplus)
}
#endif

#endif /* _UAPI_DRM_TWOD_DRM_H */
