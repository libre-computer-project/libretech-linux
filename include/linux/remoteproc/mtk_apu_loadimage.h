/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2024 MediaTek Inc.
 */

#ifndef MTK_APU_LOADIMAGE_H
#define MTK_APU_LOADIMAGE_H

#include <linux/device.h>
#include <linux/log2.h>
#include <linux/overflow.h>
#include <linux/types.h>

#define APUSYS_FW_ALIGN			(16)
#define MTK_APUSYS_SEC_MEM_ALIGN	(0x200000)
#define PT_MAGIC			(0x58901690)
/* the partition list starts this far into apusys.img */
#define MTK_APU_PTIMG_OFFSET		(0x200)

struct ptimg_hdr_t {
	unsigned int magic;	/* magic number*/
	unsigned int hdr_size;	/* header size */
	unsigned int img_size;	/* img size */
	unsigned int align;	/* alignment */
	unsigned int id;	/* image id */
	unsigned int addr;	/* memory addr */
};

enum PT_ID_APUSYS {
	PT_ID_APUSYS_FW,
	PT_ID_APUSYS_XFILE,
	PT_ID_MDLA_FW_BOOT,
	PT_ID_MDLA_FW_MAIN,
	PT_ID_MDLA_XFILE,
	PT_ID_MVPU_FW,
	PT_ID_MVPU_XFILE,
	PT_ID_MVPU_SEC_FW,
	PT_ID_MVPU_SEC_XFILE,
	PT_ID_CE_BIN,
	PT_ID_CE_BIN_DUMMY
};

/**
 * mtk_apu_ptimg_next() - check one partition header of apusys.img
 * @dev: device for the error message
 * @base: start of the partition list
 * @size: bytes available from @base
 * @off: offset of the header to check, from @base
 * @hdrp: the header, on success
 * @next: offset of the following header, on success (at most @size)
 *
 * Every value is taken from the image file, so each is checked before use:
 * the header and its section (img_size rounded up to align) lie inside
 * @size, no sum wraps, hdr_size covers the header and align is a non-zero
 * power of two. A walk that calls this with @off = *@next always ends: each
 * step advances by at least sizeof(struct ptimg_hdr_t).
 *
 * Return: 0 for a valid header, 1 at the end of the list (fewer bytes than
 * a header left, or no PT_MAGIC), -EINVAL for a damaged header.
 */
static inline int mtk_apu_ptimg_next(struct device *dev, const void *base, size_t size,
				     size_t off, const struct ptimg_hdr_t **hdrp, size_t *next)
{
	const struct ptimg_hdr_t *hdr;
	size_t img, step, end;

	if (off > size || size - off < sizeof(*hdr))
		return 1;

	hdr = base + off;
	if (hdr->magic != PT_MAGIC)
		return 1;

	if (hdr->hdr_size < sizeof(*hdr)) {
		dev_err(dev, "apusys image: header at 0x%zx: hdr_size 0x%x too small\n",
			off, hdr->hdr_size);
		return -EINVAL;
	}
	if (!hdr->align || !is_power_of_2(hdr->align)) {
		dev_err(dev, "apusys image: header at 0x%zx: align 0x%x not a power of two\n",
			off, hdr->align);
		return -EINVAL;
	}
	if (check_add_overflow(off, (size_t)hdr->hdr_size, &img) || img > size) {
		dev_err(dev, "apusys image: header at 0x%zx: hdr_size 0x%x past the end (0x%zx)\n",
			off, hdr->hdr_size, size);
		return -EINVAL;
	}
	if (check_add_overflow((size_t)hdr->img_size, (size_t)hdr->align - 1, &step) ||
	    check_add_overflow(img, step & ~((size_t)hdr->align - 1), &end) || end > size) {
		dev_err(dev, "apusys image: header at 0x%zx: img_size 0x%x past the end (0x%zx)\n",
			off, hdr->img_size, size);
		return -EINVAL;
	}

	*hdrp = hdr;
	*next = end;
	return 0;
}

#endif /* MTK_APU_LOADIMAGE_H */
