/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2018 BayLibre, SAS
 */
#ifndef __SOC_MESON_CANVAS_H
#define __SOC_MESON_CANVAS_H

#include <linux/kernel.h>

#define MESON_CANVAS_WRAP_NONE	0x00
#define MESON_CANVAS_WRAP_X	0x01
#define MESON_CANVAS_WRAP_Y	0x02

#define MESON_CANVAS_BLKMODE_LINEAR	0x00
#define MESON_CANVAS_BLKMODE_32x32	0x01
#define MESON_CANVAS_BLKMODE_64x64	0x02

#define MESON_CANVAS_ENDIAN_SWAP16	0x1
#define MESON_CANVAS_ENDIAN_SWAP32	0x3
#define MESON_CANVAS_ENDIAN_SWAP64	0x7
#define MESON_CANVAS_ENDIAN_SWAP128	0xf

/*
 * The LUT entry is 64 bits and every field in it is fixed-width: the address
 * in 8-byte words takes 29 bits, the line's width -- the stride in bytes
 * divided into 8-byte words -- takes 3 + 9 = 12, the height takes 13, and
 * then come wrap (2), block mode (2) and endianness (4). Nothing in the
 * hardware clips an oversized argument and nothing in the DMC refuses one: a
 * value past its field shifts into the field above it, so a stride past 12
 * bits of words rewrites the height, the wrap, the block mode and the
 * endianness along with itself.
 *
 * The maxima below are the fields' own, from the vendor's map of the entry
 * (bsp/A311D-S905D3_linux5.15/aml-comp/kernel/aml-5.15/common_drivers/drivers/
 * media/common/canvas/canvas_reg.h:20-35 for the masks, and the same
 * directory's canvas.c:94-114 for the packing -- the vendor masks the height
 * and the block mode there and leaves the width's high bits to spill).
 * meson_canvas_config() refuses an argument past one of these; a caller that
 * bounds its own geometry still gets its own, earlier, clearer error.
 */
#define MESON_CANVAS_STRIDE_UNIT	8	/* the LUT counts a line in 64-bit words */
#define MESON_CANVAS_MAX_STRIDE		(((1 << 12) - 1) * MESON_CANVAS_STRIDE_UNIT)
#define MESON_CANVAS_MAX_HEIGHT		((1 << 13) - 1)
#define MESON_CANVAS_MAX_WRAP		((1 << 2) - 1)
#define MESON_CANVAS_MAX_BLKMODE	((1 << 2) - 1)
#define MESON_CANVAS_MAX_ENDIAN		((1 << 4) - 1)

struct device;
struct meson_canvas;

/**
 * meson_canvas_get() - get a canvas provider instance
 *
 * @dev: consumer device pointer
 */
struct meson_canvas *meson_canvas_get(struct device *dev);

/**
 * meson_canvas_alloc() - take ownership of a canvas
 *
 * @canvas: canvas provider instance retrieved from meson_canvas_get()
 * @canvas_index: will be filled with the canvas ID
 */
int meson_canvas_alloc(struct meson_canvas *canvas, u8 *canvas_index);

/**
 * meson_canvas_free() - remove ownership from a canvas
 *
 * @canvas: canvas provider instance retrieved from meson_canvas_get()
 * @canvas_index: canvas ID that was obtained via meson_canvas_alloc()
 */
int meson_canvas_free(struct meson_canvas *canvas, u8 canvas_index);

/**
 * meson_canvas_config() - configure a canvas
 *
 * @canvas: canvas provider instance retrieved from meson_canvas_get()
 * @canvas_index: canvas ID that was obtained via meson_canvas_alloc()
 * @addr: physical address to the pixel buffer
 * @stride: width of the buffer
 * @height: height of the buffer
 * @wrap: undocumented
 * @blkmode: block mode (linear, 32x32, 64x64)
 * @endian: byte swapping (swap16, swap32, swap64, swap128)
 *
 * Return: 0 on success, -EINVAL if the canvas is not allocated or if an
 * argument is past the width of the LUT field it would be written into (see
 * MESON_CANVAS_MAX_STRIDE and friends). The provider does not clip: an
 * argument that is refused is one whose entry would otherwise describe memory
 * nobody asked for.
 */
int meson_canvas_config(struct meson_canvas *canvas, u8 canvas_index,
			u32 addr, u32 stride, u32 height,
			unsigned int wrap, unsigned int blkmode,
			unsigned int endian);

/**
 * meson_canvas_read_raw() - read a canvas LUT entry back from the hardware
 *
 * @canvas: canvas provider instance retrieved from meson_canvas_get()
 * @canvas_index: canvas ID (0-255; need not be allocated -- diagnostic read)
 * @datal: filled with LUT bits [31:0] (addr >> 3 in [28:0], width[2:0] in [31:29])
 * @datah: filled with LUT bits [63:32] (width[11:3], height, wrap, blkmode, endian)
 */
int meson_canvas_read_raw(struct meson_canvas *canvas, u8 canvas_index,
			  u32 *datal, u32 *datah);

#endif
