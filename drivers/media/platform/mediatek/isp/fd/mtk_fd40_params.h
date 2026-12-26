/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MTK_FD40_PARAMS_H__
#define __MTK_FD40_PARAMS_H__

#include <linux/errno.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/types.h>
#include <uapi/linux/mtk_fd40.h>

/* Same frame limits as MTK_FD_OUTPUT_* in mtk_fd.h. */
#define MTK_FD40_MIN_WIDTH	26U
#define MTK_FD40_MIN_HEIGHT	26U
#define MTK_FD40_MAX_WIDTH	640U
#define MTK_FD40_MAX_HEIGHT	480U

/* What the kernel owns for one job: the image and resize-buffer IOVAs. */
struct mtk_fd40_addr {
	u32 img_dma;
	u32 rs_dma;
	u32 rs_size;
};

/*
 * Copy the parameters buffer into @p and check it for an image of
 * @img_w x @img_h: the header fields, the model blobs, the positions, and
 * every resize level's read and write (see uapi/linux/mtk_fd40.h).
 *
 * With @rs_out and @fd_out (kernel buffers of MTK_FD40_RS_TBL_MAX and
 * MTK_FD40_FD_TBL_MAX bytes) the tables are copied there first, the copy
 * is what is checked, and its address words are rewritten from @a. Without
 * them only the user's words are checked (buf_prepare).
 *
 * On 0, @levels is the number of resize levels the block walks.
 * Returns 0 or -EINVAL.
 */
int mtk_fd40_job_build(const void *buf, size_t len, u32 img_w, u32 img_h,
		       const struct mtk_fd40_addr *a, struct mtk_fd40_params_v2 *p,
		       u32 *rs_out, u32 *fd_out, u32 *levels);

/*
 * Refuse a frame whose buffers do not cover @w x @h, or whose size is
 * outside the limits above. @packed is one plane of 2 bytes/pixel
 * (VYUY, YUYV, YVYU, UYVY); otherwise two planes of @w x @h bytes
 * (NV16M, NV61M). @plane_size[i] is the bytes the buffer holds.
 * Returns 0 or -EINVAL.
 */
int mtk_fd40_image_check(u32 w, u32 h, bool packed,
			 const u32 *plane_size, unsigned int nplanes);

#endif
