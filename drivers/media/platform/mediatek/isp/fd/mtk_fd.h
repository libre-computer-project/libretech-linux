/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2018 MediaTek Inc. */

#ifndef __MTK_FD_HW_H__
#define __MTK_FD_HW_H__

#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <media/media-device.h>
#include <media/v4l2-device.h>
#include <media/videobuf2-v4l2.h>

#define MTK_FD_OUTPUT_MIN_WIDTH			26U
#define MTK_FD_OUTPUT_MIN_HEIGHT		26U
#define MTK_FD_OUTPUT_MAX_WIDTH			640U
#define MTK_FD_OUTPUT_MAX_HEIGHT		480U

#define MTK_FD_REG_OFFSET_INT_VAL		0x168

/*
 * Result entries the kernel's buffer holds. The block bounds its own writes: FDVT_RESULT stops at 1024, and it
 * writes at most one slot past that (1025 slots, 16400 bytes), FDVT_GFD bit 3 on or off, on lists of tens of
 * thousands of windows (MT8183). The buffer must not shrink below 1025 entries;
 * userspace's FDVT_GFD needs no other check.
 */
#define MTK_FD_MAX_RESULT_NUM			1026
/* The resize pyramid the block writes: the kernel's buffer, bounded per job. */
#define MTK_FD_RS_BUF_SIZE			2289664
#define MTK_FD_JOB_TIMEOUT_MS			1000

enum mtk_fd_node_id {
	MTK_FD_NODE_IMAGE = 0,
	MTK_FD_NODE_PARAMS,
	MTK_FD_NODE_RESULT,
	MTK_FD_NODE_COUNT,
};

struct fd_face_result {
	char data[16];
};

/* Capture-node size for V4L2_META_FMT_MTFD_RESULT. Not filled in. */
struct fd_user_output {
	struct fd_face_result results[MTK_FD_MAX_RESULT_NUM];
	__u16 number;
};

struct mtk_fd_node {
	struct video_device vfd;
	struct vb2_queue q;
	struct media_pad pad;
	struct list_head pending;
	struct mtk_fd_dev *fd;
	enum mtk_fd_node_id id;
	bool opened;
	bool streaming;
	bool queue_ready;
	bool entity_ready;
	bool registered;
	union {
		struct v4l2_pix_format_mplane pix;
		struct v4l2_meta_format meta;
	} fmt;
};

struct mtk_fd_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct mtk_fd_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct clk *fd_clk;
	void __iomem *fd_base;
	int irq;
	struct mutex lock;
	pid_t owner_tgid;
	unsigned int open_count;
	bool v4l_ok;
	struct mtk_fd_node node[MTK_FD_NODE_COUNT];

	/* Kernel-owned block buffers: resize pyramid, the two tables, raw results. */
	void *rs_buf, *rs_tbl, *fd_tbl, *rlt;
	dma_addr_t rs_dma, rs_tbl_dma, fd_tbl_dma, rlt_dma;

	/* The running job, under @lock; @irq_seen is set by the hard IRQ. */
	struct mtk_fd_buf *job[MTK_FD_NODE_COUNT];
	bool busy;
	bool irq_seen;
	ktime_t started;
	struct work_struct done_work;
	struct delayed_work timeout_work;
};

int mtk_fd40_nodes_register(struct mtk_fd_dev *fd);
void mtk_fd40_nodes_unregister(struct mtk_fd_dev *fd);

/* mtk_fd40_hw.c */
int mtk_fd40_hw_init(struct mtk_fd_dev *fd);
void mtk_fd40_hw_fini(struct mtk_fd_dev *fd);
int mtk_fd40_hw_start(struct mtk_fd_dev *fd, struct mtk_fd_buf **bufs);
void mtk_fd40_hw_abort(struct mtk_fd_dev *fd);
/* mtk_fd40_nodes.c: finish the running job and start the next. Under @lock. */
void mtk_fd40_job_done(struct mtk_fd_dev *fd, bool ok, u32 number);
void mtk_fd_try_job(struct mtk_fd_dev *fd);

#endif /* __MTK_FD_HW_H__ */
