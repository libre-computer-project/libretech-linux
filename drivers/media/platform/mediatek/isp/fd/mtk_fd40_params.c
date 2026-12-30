// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek FDVT 4.0: snapshot and bound-check a userspace parameters
 * buffer before any field reaches the block.
 *
 * MT8183 has one IOMMU domain for every multimedia master, so a block
 * read or write sized from a userspace field can land in another
 * device's memory: every such read and write is bounded here, and every
 * address the block uses is written by the kernel.
 */
#include "mtk_fd40_params.h"

/* Largest 16-bit feature count in the job. Which count sizes which blob
 * read is not public, so every blob is held to the largest.
 */
static u32 mtk_fd40_max_count(const struct mtk_fd40_params_v2 *p)
{
	const u32 *regs[] = { p->fnum, p->t_fnum, p->ff_num };
	const unsigned int n[] = { ARRAY_SIZE(p->fnum), ARRAY_SIZE(p->t_fnum),
				   ARRAY_SIZE(p->ff_num) };
	u32 c = 0;
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		for (j = 0; j < n[i]; j++) {
			c = max(c, regs[i][j] & 0xffff);
			c = max(c, regs[i][j] >> 16);
		}
	return c;
}

/* A position register holds two 16-bit values, bounded by one image
 * dimension each (the GFD_POS_1 default 0x012C0190 is y 300 / x 400 for the
 * default 400 x 300 source).
 */
static bool mtk_fd40_pos_ok(u32 reg, u32 lo_max, u32 hi_max)
{
	return (reg & 0xffff) <= lo_max && (reg >> 16) <= hi_max;
}

static bool mtk_fd40_region_ok(u32 off, u32 size, size_t len)
{
	return (u64)off + size <= len;
}

static bool mtk_fd40_tbl_ok(u32 off, u32 size, u32 max, u32 min, size_t len)
{
	return !(size & 3) && size <= max && size >= min && off >= sizeof(struct mtk_fd40_params_v2) &&
	       !(off & 3) && mtk_fd40_region_ok(off, size, len);
}

int mtk_fd40_job_build(const void *buf, size_t len, u32 img_w, u32 img_h,
		       const struct mtk_fd40_addr *a, struct mtk_fd40_params_v2 *p,
		       u32 *rs_out, u32 *fd_out, u32 *levels)
{
	const u32 *rs, *fd;
	u32 n, k, sw, sh, prev_off = 0, prev_w, prev_h, c;
	u64 span;
	unsigned int i;

	if (!buf || !a || !p || !levels)
		return -EINVAL;
	if (len < sizeof(*p))
		return -EINVAL;
	/* Work from a copy: the buffer stays mapped in userspace. */
	memcpy(p, buf, sizeof(*p));

	if (p->version != MTK_FD40_PARAMS_VERSION || p->size != sizeof(*p))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(p->reserved); i++)
		if (p->reserved[i])
			return -EINVAL;

	if (p->model_offset < sizeof(*p) ||
	    !mtk_fd40_region_ok(p->model_offset, p->model_size, len))
		return -EINVAL;

	c = mtk_fd40_max_count(p);
	span = (u64)c * MTK_FD40_BLOB_UNIT;
	for (i = 0; i < MTK_FD40_NUM_BLOBS; i++)
		if ((u64)p->ff_offset[i] + span > p->model_size)
			return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(p->gfd_pos); i++)
		if (!mtk_fd40_pos_ok(p->gfd_pos[i], img_w, img_h))
			return -EINVAL;
	for (i = 0; i < MTK_FD40_NUM_LFD; i++)
		if (!mtk_fd40_pos_ok(p->lfd_info[i][1], img_w, img_w) ||
		    !mtk_fd40_pos_ok(p->lfd_info[i][2], img_h, img_h))
			return -EINVAL;

	/* Levels walked: FDVT_RS and FDVT_FD carry the same count. */
	n = p->rs_ctl & 0xff;
	if (n < 1 || n > MTK_FD40_MAX_ENTRIES || (p->fd_ctl & 0xff) != n)
		return -EINVAL;

	/* Level-0 input: a window of the image the block reads in place. */
	sw = p->src_wd_ht >> 16;
	sh = p->src_wd_ht & 0xffff;
	if (sw < 1 || sw > img_w || sh < 1 || sh > img_h)
		return -EINVAL;

	if (!mtk_fd40_tbl_ok(p->rs_tbl_offset, p->rs_tbl_size, MTK_FD40_RS_TBL_MAX,
			     MTK_FD40_MAX_ENTRIES * 8 * 4, len) ||
	    !mtk_fd40_tbl_ok(p->fd_tbl_offset, p->fd_tbl_size, MTK_FD40_FD_TBL_MAX,
			     MTK_FD40_MAX_ENTRIES * 4 * 4, len))
		return -EINVAL;

	/*
	 * Validate the kernel's copy when there is one, so what is checked is
	 * what the block reads; buf_prepare (no copy) checks the user words.
	 */
	if (rs_out && fd_out) {
		memset(rs_out, 0, MTK_FD40_RS_TBL_MAX);
		memset(fd_out, 0, MTK_FD40_FD_TBL_MAX);
		memcpy(rs_out, buf + p->rs_tbl_offset, p->rs_tbl_size);
		memcpy(fd_out, buf + p->fd_tbl_offset, p->fd_tbl_size);
		rs = rs_out;
		fd = fd_out;
	} else {
		rs = buf + p->rs_tbl_offset;
		fd = buf + p->fd_tbl_offset;
	}

	/*
	 * Each level reads exactly the previous one (the image window for
	 * level 0) and only scales down, so its reads stay inside what was
	 * bounded before it; its write is bounded against the resize buffer.
	 */
	prev_w = sw;
	prev_h = sh;
	for (k = 0; k < n; k++) {
		u32 w_in = rs[8 * k + 2] & 0xfff;
		u32 step = rs[8 * k + 3] >> 16;
		u32 h = (rs[8 * k + 3] & 0xffff) >> 4;
		u32 out = rs[8 * k + 1];
		u32 w_out;

		if (!step || w_in != prev_w)
			return -EINVAL;
		w_out = w_in * 512 / step;
		if (w_out < 1 || w_out > w_in || h < 1 || h > prev_h)
			return -EINVAL;
		if ((u64)out + (u64)w_out * h * 2 > a->rs_size)
			return -EINVAL;
		if (k && rs[8 * k] != prev_off)
			return -EINVAL;
		if (fd[4 * k] != out)
			return -EINVAL;
		prev_off = out;
		prev_w = w_out;
		prev_h = h;
	}
	*levels = n;

	if (!rs_out || !fd_out)
		return 0;

	/* Address words: the kernel's, from the checked offsets. */
	rs_out[0] = a->img_dma;
	for (k = 0; k < MTK_FD40_MAX_ENTRIES; k++) {
		u32 *w[] = { k ? &rs_out[8 * k] : NULL, &rs_out[8 * k + 1], &fd_out[4 * k] };

		for (i = 0; i < ARRAY_SIZE(w); i++) {
			if (!w[i])
				continue;
			/* Past the walked levels a word is never used; keep an
			 * in-range offset as the SCP's tables do, zero otherwise.
			 */
			*w[i] = *w[i] < a->rs_size ? a->rs_dma + *w[i] : 0;
		}
	}
	return 0;
}

int mtk_fd40_image_check(u32 w, u32 h, bool packed,
			 const u32 *plane_size, unsigned int nplanes)
{
	unsigned int expect, i;
	u32 need;

	if (!plane_size)
		return -EINVAL;
	if (w < MTK_FD40_MIN_WIDTH || w > MTK_FD40_MAX_WIDTH ||
	    h < MTK_FD40_MIN_HEIGHT || h > MTK_FD40_MAX_HEIGHT)
		return -EINVAL;

	expect = packed ? 1U : 2U;
	if (nplanes != expect)
		return -EINVAL;
	need = packed ? w * h * 2U : w * h;
	for (i = 0; i < nplanes; i++)
		if (plane_size[i] < need)
			return -EINVAL;
	return 0;
}
