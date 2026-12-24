/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * MediaTek FDVT 4.0 (MT8183 face detection) per-job parameters buffer.
 *
 * Userspace sets every field of the block that carries no address; the
 * kernel resolves addresses, bounds every read sized from a count, and
 * writes the registers. Register names follow MediaTek's MT6771 kernel
 * (camera_fdvt.c, FDVT 4.0).
 *
 * The META_OUTPUT fourcc for this buffer is V4L2_META_FMT_MTFD_PARAMS.
 */
#ifndef _UAPI_LINUX_MTK_FD40_H
#define _UAPI_LINUX_MTK_FD40_H

#include <linux/types.h>

#define MTK_FD40_PARAMS_VERSION		2
#define MTK_FD40_NUM_BLOBS		18
#define MTK_FD40_NUM_LFD		15
#define MTK_FD40_BLOB_UNIT		8	/* bytes per feature */
#define MTK_FD40_MAX_ENTRIES		8	/* resize entries / pyramid levels */
#define MTK_FD40_RS_TBL_MAX		8192	/* bytes */
#define MTK_FD40_FD_TBL_MAX		65536	/* bytes */
#define MTK_FD40_RESULT_BYTES		16	/* one raw result entry */

/*
 * Resize table (rs_tbl): MTK_FD40_MAX_ENTRIES entries of 8 words. Entry k
 * scales level k - 1 (k = 0: the source image) into level k:
 *   word 8k + 2  bits 0-11: input width
 *   word 8k + 3  bits 16-31: step = input width * 512 / output width;
 *                bits 4-15: output height in lines
 *   word 8k + 1  output: byte offset into the kernel's resize buffer
 *   word 8k      input (k >= 1): byte offset of level k - 1's output
 *   word 0       ignored (the kernel writes the source image address)
 * Detection-loop table (fd_tbl): word 4i is level i's offset into the
 * resize buffer, equal to resize word 8i + 1. Every other word of both
 * tables carries no address and is passed to the block as given.
 *
 * Level k is (input width * 512 / step) x height x 2 bytes at its output
 * offset; the kernel refuses a job whose levels do not fit the resize
 * buffer, or whose level k does not read exactly level k - 1.
 */
struct mtk_fd40_params_v2 {
	__u32 version;			/* MTK_FD40_PARAMS_VERSION */
	__u32 size;			/* sizeof(struct mtk_fd40_params_v2) */
	__u32 rgb2y[2];			/* FDVT_RGB2Y0-1 */
	__u32 invg[3];			/* FDVT_INVG0-2 */
	__u32 fnum[4];			/* FDVT_FNUM_0-3, two 16-bit counts each */
	__u32 t_fnum[4];		/* FDVT_T_FNUM_4-7 */
	__u32 ff_num[9];		/* FDVT_FF_NUM_0-8 */
	__u32 gfd;			/* FDVT_GFD */
	__u32 lfd;			/* FDVT_LFD */
	__u32 gfd_pos[2];		/* FDVT_GFD_POS_0-1: y << 16 | x */
	__u32 gfd_det[2];		/* FDVT_GFD_DET0-1 */
	__u32 lfd_info[MTK_FD40_NUM_LFD][3];	/* FDVT_LFD_INFO_{CTRL,XPOS,YPOS}_n */
	__u32 model_offset;		/* model region, from the buffer start */
	__u32 model_size;
	__u32 ff_offset[MTK_FD40_NUM_BLOBS];	/* blob i, from model_offset */
	__u32 rs_tbl_offset;		/* resize table, from the buffer start */
	__u32 rs_tbl_size;		/* bytes, <= MTK_FD40_RS_TBL_MAX */
	__u32 fd_tbl_offset;		/* detection-loop table */
	__u32 fd_tbl_size;		/* bytes, <= MTK_FD40_FD_TBL_MAX */
	__u32 rs_ctl;			/* FDVT_RS: bits 0-7 the levels walked, 1-8 */
	__u32 fd_ctl;			/* FDVT_FD: bits 0-7 equal to rs_ctl's */
	__u32 rmap[2];			/* FDVT_RMAP_0-1 */
	__u32 ctrl;			/* FDVT_CTRL */
	__u32 src_wd_ht;		/* FDVT_SRC_WD_HT: level-0 input, width << 16 | height */
	__u32 reserved[6];		/* zero */
};

#endif /* _UAPI_LINUX_MTK_FD40_H */
