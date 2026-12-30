/* SPDX-License-Identifier: GPL-2.0 */
/*
 * meson-drm: the writeback capture node's NV12 layout, as arithmetic.
 *
 * The capture node takes a width, a height and a bytesperline from whoever
 * owns the /dev/video node, lays them out as one NV12 plane (the Y rows, then
 * the CbCr rows starting at bytesperline * height into the same buffer) and
 * hands VDIN0 the two addresses. VDIN0 then walks that stride for that many
 * lines and stops nowhere: the buffer is a vb2 dma-contig allocation and the
 * only code that ever held both the buffer and the geometry was the ioctl that
 * stored the geometry. The
 *  stride went
 * into the layout unbounded and the size was computed in u32, so
 * bytesperline = 0x55555580 at height 16 came back as sizeimage 1024 -- one
 * 1 KiB buffer accepted for a write that reaches about 1.4 GB past it -- and
 * the CbCr address the job was queued with had wrapped with it.
 *
 * Like ge2d-src2.h, this file is deliberately pure arithmetic and includes
 * nothing: the kernel .c that uses it already has the types, and
 * amlogic/software/tests/wb-nv12-selftest.c typedefs the four it needs, so
 * one text is both the driver's gate and the subject of a test that runs with
 * no board.
 *
 * The bounds are the caller's to pass in, not constants here, because they
 * belong to the hardware on the other side of the call -- the canvas LUT's
 * width field (MESON_CANVAS_MAX_STRIDE) and the v4l2_pix_format uAPI's u32
 * sizeimage. What is checked here is that the numbers add up to a layout that
 * exists.
 */
#ifndef _MESON_WB_GEOM_H
#define _MESON_WB_GEOM_H

/*
 * VDIN0's NV12 write needs a 64-byte stride: at a pitch 32 bytes past a
 * multiple of 64 every odd row of the frame lands 32 pixels off and leaves a
 * band unwritten (measured on SM1, 720 wide at 736 and 1280 at 1312;
 * meson_wb_v4l2.c's header and meson_wb_atomic_check()).
 */
#define MESON_WB_STRIDE_ALIGN	64

/**
 * meson_wb_nv12_geom() - the stride and the buffer a client's request needs
 * @client_bpl: the caller's bytesperline (0: whatever the width needs)
 * @width: the frame's width in pixels
 * @height: the frame's height in lines
 * @max_stride: the largest stride the DMA's canvas can express (MESON_CANVAS_MAX_STRIDE)
 * @stride: out: the stride to program, @client_bpl raised to hold the line and aligned
 * @size: out: the length of the whole NV12 buffer, Y and CbCr together
 *
 * Return: false if there is no buffer this layout could live in -- a zero
 * dimension, an odd height (CbCr is half as many rows as Y, so an odd one
 * leaves the last chroma line unwritten), a stride whose alignment wrapped
 * past U32_MAX, a stride past @max_stride, or a size that does not fit the
 * u32 the uAPI reports it in. True with both outputs set otherwise.
 *
 * The stride is compared with the width after the alignment rather than
 * before: ALIGN() of a stride near U32_MAX wraps to a small number, which is
 * the one outcome worse than a refusal -- an oversized request made to look
 * small is what let a 1 KiB buffer be accepted for a frame-wide write.
 */
static inline bool meson_wb_nv12_geom(u32 client_bpl, u32 width, u32 height,
				      u32 max_stride, u32 *stride, u64 *size)
{
	u32 bpl = client_bpl > width ? client_bpl : width;
	u64 bytes;

	bpl = (bpl + MESON_WB_STRIDE_ALIGN - 1) & ~(u32)(MESON_WB_STRIDE_ALIGN - 1);
	if (!width || bpl < width || bpl > max_stride)
		return false;
	if (!height || (height & 1))
		return false;

	/*
	 * Y: @height rows at the stride. CbCr: half as many rows, same stride,
	 * at the Y rows' end -- so the buffer is 3/2 of the Y area. In u64
	 * throughout: u32 is where the wrap happened (0x55555580 * 16 * 3 / 2
	 * is 1024 in u32), and the width the answer has to fit is the uAPI's,
	 * checked at the end rather than assumed on the way.
	 */
	bytes = (u64)bpl * height + (u64)bpl * (height / 2);
	if (bytes > ~(u32)0)
		return false;

	*stride = bpl;
	*size = bytes;
	return true;
}

/**
 * meson_wb_nv12_fits() - does the whole write land inside a buffer of @len?
 * @stride: the programmed stride, as meson_wb_nv12_geom() returned it
 * @height: the frame's height in lines
 * @max_stride: the largest stride the DMA's canvas can express
 * @len: the length the buffer actually has
 *
 * Return: false if the layout is invalid (as meson_wb_nv12_geom()) or if its
 * last CbCr byte sits at or past @len. The queue calls this with the length
 * vb2 reports for the buffer it is about to hand over, so the geometry that
 * reaches the hardware and the memory that was allocated for it are compared
 * at the last point before the write, not only at the ioctl that stored them.
 *
 * An independently computed answer, not a remembered one: the format the
 * queue asks with is the one S_FMT stored, and a check against that same
 * stored number would only notice if the two had already disagreed.
 */
static inline bool meson_wb_nv12_fits(u32 stride, u32 height, u32 max_stride,
				      u64 len)
{
	u32 check;
	u64 need;

	/* width 1: only the stride's own bounds are asked about here, the
	 * width was bounded when the format was set */
	if (!meson_wb_nv12_geom(stride, 1, height, max_stride, &check, &need))
		return false;
	if (check != stride)
		return false;	/* the stride the queue has is not one to program */

	return need <= len;
}

#endif /* _MESON_WB_GEOM_H */
