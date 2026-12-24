/* SPDX-License-Identifier: GPL-2.0 */
/*
 * meson-ge2d: the SRC2 read window, as arithmetic and as a gate.
 *
 * The GE2D block fetches SRC2 from one address, advancing by a stride and a
 * line count that come from userspace: ge2d-hw.c hands meson_canvas_config()
 * exactly the two numbers the ioctl stored -- p->src2_bytesperline and
 * p->src2_height -- and nothing in the block caps a fetch at the length of the
 * dma-buf the import came from. There is no IOMMU on this block, so a byte
 * above the end of the buffer is a read of whatever physical memory follows it,
 * and the only code that holds both the buffer and the geometry is the private
 * ioctl that was given them. That is where the check has to live.
 *
 * The function here is the arithmetic only, deliberately:
 *
 *   - it includes nothing, because the kernel .c that uses it already has the
 *     types and the host-side selftest
 *     (amlogic/software/tests/ge2d-src2-selftest.c) typedefs the four it needs,
 *     so one text is both the ioctl's gate and a test that runs with no board;
 *   - it decides nothing about a buffer -- the caller compares its result with
 *     the length the import actually mapped, so the number the block will
 *     stride across and the number the memory was given are put next to each
 *     other in one place, and neither is inferred from the other.
 *
 * This is the
 * contiguous memory class, with its rule that the
 * byte range is checked against what was imported.
 */
#ifndef _GE2D_SRC2_H
#define _GE2D_SRC2_H

/*
 * ge2d_src2_window_bytes() - the number of bytes SRC2 will be read for a layout
 * @depth: the format's bits per pixel (struct ge2d_fmt::depth)
 * @width: SRC2 surface width in pixels
 * @height: SRC2 surface height in lines
 * @bytesperline: the stride the block will advance by, in bytes
 * @x_offset: read start X within the surface, in pixels
 * @y_offset: read start Y within the surface, in lines
 * @out: the window, on success
 *
 * Return: false if the layout is not one the block can be asked for -- a zero
 * dimension or stride, a negative offset, a stride too small to hold the line
 * it is the stride of, a line that runs past its own stride, or an arithmetic
 * overflow on the way there -- true with *out set to the highest byte above the
 * base address the fetch reaches, plus one.
 *
 * The line is rounded up rather than truncated: the stride the driver itself
 * proposes for a width is ALIGN((width * depth) >> 3, 32) (ge2d-v4l2.c's
 * try_fmt), so a rounded-up line is never larger than a stride the driver
 * offered, and a fractional depth (the 20-bit and 24-bit deep-colour formats)
 * cannot understate the fetch by rounding down twice.
 */
static inline bool ge2d_src2_window_bytes(u32 depth, u32 width, u32 height,
					  u32 bytesperline, s32 x_offset,
					  s32 y_offset, u64 *out)
{
	const u64 max_u64 = ~(u64)0;
	u64 row, span, last, lines;

	if (!width || !height || !bytesperline || !depth)
		return false;

	/*
	 * The offsets are signed in the uAPI because the ALU's clip takes a
	 * signed position; a negative one moves the read start below the address
	 * the canvas was given, which is outside the buffer by the same argument
	 * as an oversized one, so it is refused rather than clamped -- a caller
	 * that meant 0 has to say 0.
	 */
	if (x_offset < 0 || y_offset < 0)
		return false;

	/* one line of pixels, rounded up to the byte */
	if (width > max_u64 / depth)
		return false;
	row = ((u64)width * depth + 7) / 8;
	if (!row)
		return false;

	/*
	 * The stride must be able to hold the line it is the stride of. Without
	 * this the block walks one line's pixels into the next line's bytes and
	 * the window below understates what is touched, so the check is a
	 * correctness condition as much as a bound.
	 */
	if ((u64)bytesperline < row)
		return false;

	/* the last byte read on a line: x_offset pixels in, then one line of them */
	if ((u64)x_offset > max_u64 / depth)
		return false;
	span = ((u64)x_offset * depth + 7) / 8 + row;
	if (span > (u64)bytesperline)
		return false;

	/* the last line read begins y_offset + (height - 1) strides in */
	lines = (u64)y_offset + height - 1;
	if (lines > max_u64 / bytesperline)
		return false;
	last = lines * (u64)bytesperline;
	/* The add is guarded before it happens, not after: a wrapped window would
	 * come back looking small, which is the one outcome worse than a refusal.
	 * Given the stride and per-line guards above this is unreachable -- span is
	 * never larger than the stride, so the sum cannot reach the wrap -- and it
	 * stays because a later guard that moves would make it load-bearing; the
	 * selftest's max_reachable_window row is what would notice.
	 */
	if (last > max_u64 - span)
		return false;

	*out = last + span;
	return true;
}

/*
 * The widths of the fields this layout is written into, as the numbers the gate
 * needs. They are spelled out here rather than included so that one text stays
 * both the ioctl's gate and the host test's subject; ge2d-v4l2.c static_asserts
 * each against the provider's own constant, so a field that changes width is a
 * build error and not a gate that quietly stopped matching the hardware.
 *
 * The stride is the width of a line in the canvas LUT entry, held as 12 bits of
 * 8-byte words (MESON_CANVAS_MAX_STRIDE); the height is the entry's 13-bit
 * height field (MESON_CANVAS_MAX_HEIGHT); and GE2D_START and GE2D_END
 * (ge2d-regs.h, GENMASK(28,16) and GENMASK(12,0)) are 13 bits each. Nothing in
 * the block clips a value past a field: FIELD_PREP masks, and the DMC writes
 * what it is given. A masked START is not the position the window was checked
 * at, and a masked END can fall below it -- a window of undefined extent. So an
 * oversized field is refused here, where it is still a user error with an errno,
 * and not discovered later as a picture made of the wrong bytes.
 */
#define GE2D_SRC2_MAX_STRIDE	32760	/* 12 bits of 8-byte words */
#define GE2D_SRC2_MAX_LINE	8191	/* 2^13 - 1: the height field and the window fields */

/*
 * The stride unit the block itself imposes, and so the unit every stride this
 * driver accepts or hands out is a multiple of. Every stride is written to the
 * hardware as (bytesperline + 7) >> 3 -- one word per line, rounded up: the
 * *_STRIDE_CTRL writes and meson_canvas_config()'s width field both do that
 * division. A stride that is not a multiple of 8 is therefore a stride the
 * block does not honour: it advances by the rounded-up number while the
 * caller's own arithmetic used the exact one. At 4097, over 8191 lines, the
 * last line begins 7 * 8191 bytes above where the caller laid it out, which is
 * past the end of a buffer sized by the sizeimage this driver returned. The
 * destination queue rounds such a stride up before sizing anything
 * (ge2d_set_format_geometry() in ge2d-v4l2.c aligns the stride it hands out to
 * this unit, on top of the minimum ge2d_src2_min_stride() below gives it);
 * SRC2's stride is the caller's private layout, which the driver cannot
 * re-round without also moving the pixels, so an unaligned one is refused
 * instead -- rule 7 below.
 */
#define GE2D_STRIDE_UNIT	8

/*
 * The alignment every stride try_fmt has ever handed out: 32 bytes. It is not
 * the unit the block counts strides in -- that is GE2D_STRIDE_UNIT above -- it
 * is the layout every existing caller was given, so a stride rule that moved it
 * would reshuffle working callers for no hardware reason.
 */
#define GE2D_STRIDE_ALIGN	32

/*
 * ge2d_src2_row_bytes() - how many bytes one row of this format really occupies.
 * @depth: the format's bits per pixel (struct ge2d_fmt::depth)
 * @width: the row's width in pixels
 *
 * Return: the row's byte length, rounded up to the byte; 0 for a zero depth or
 * width, which is not a layout.
 *
 * The rounding is done at the format's pixel group, because that is where the
 * packing rule actually lives: with @depth bits per pixel, 8 / gcd(depth, 8)
 * pixels are the shortest run that is a whole number of bytes, so one group is
 * depth * (8 / gcd(depth, 8)) bits -- 2 pixels in 5 bytes for MESON_Y10P422
 * (depth 20), 2 in 3 for MESON_Y10P444, 1 pixel in 1 byte for every 8-bit
 * format. Whole groups plus one partial group, in bits, rounded up to bytes.
 *
 * Rounding the pixel count down instead, which is what try_fmt did until this
 * row, is short by up to a whole fraction of a byte -- and when that fraction is
 * what carries the row across a GE2D_STRIDE_ALIGN boundary, the caller is handed
 * a stride shorter than the row the block writes: MESON_Y10P422 at width 13 is a
 * 35-byte row, (13 * 20) >> 3 is 32, and ALIGN() left the stride at 32, so the
 * last 3 bytes of every line landed outside where the caller put them.
 *
 * Plain arithmetic only, for the reason in this file's header comment: one text
 * is both the driver's rule and the subject of the host selftest
 * (amlogic/software/tests/ge2d-src2-selftest.c), so the gcd and the roundings
 * are spelled out rather than borrowed from linux/kernel.h.
 */
static inline u32 ge2d_src2_row_bytes(u32 depth, u32 width)
{
	u32 a = depth, b = 8, t, pixels_per_group, bits_per_group, groups;
	u64 bits;

	if (!depth || !width)
		return 0;

	while (b) {
		t = a % b;
		a = b;
		b = t;
	}
	pixels_per_group = 8 / a;
	bits_per_group = depth * pixels_per_group;
	groups = (width + pixels_per_group - 1) / pixels_per_group;
	bits = (u64)groups * bits_per_group;

	return (u32)((bits + 7) / 8);
}

/*
 * ge2d_src2_min_stride() - the smallest stride try_fmt may hand out for a layout.
 * @depth: the format's bits per pixel
 * @width: the row's width in pixels
 *
 * Return: the row's byte length rounded up, then rounded up to
 * GE2D_STRIDE_ALIGN; never 0.
 *
 * Two roundings, two different questions: the row has to fit inside the stride
 * the caller is told to allocate (the same inequality ge2d_src2_window_bytes()
 * refuses on the SRC2 path), and the stride has to be the aligned number every
 * try_fmt caller has been given. Aligning the byte count answers both; scaling
 * it answers neither.
 */
static inline u32 ge2d_src2_min_stride(u32 depth, u32 width)
{
	u32 bytes = ge2d_src2_row_bytes(depth, width);

	if (!bytes)
		bytes = 1;

	return (bytes + (GE2D_STRIDE_ALIGN - 1)) &
	       ~(u32)(GE2D_STRIDE_ALIGN - 1);
}

/*
 * ge2d_src2_offsets_fit() - are the read start coordinates inside their fields?
 * @x_offset: read start X in pixels, as the uAPI carries it (signed)
 * @y_offset: read start Y in lines
 * @why: on failure, which rule refused (1 negative, 2 X past the field,
 *       3 Y past the field)
 *
 * Return: false with @why set, true if both starts can be written to GE2D_START.
 *
 * These two are checked apart from the rest because the fill-colour source reads
 * no buffer and so has no window to bound, but it is still positioned by the
 * same two registers.
 */
static inline bool ge2d_src2_offsets_fit(s32 x_offset, s32 y_offset,
					 unsigned int *why)
{
	if (why)
		*why = 0;
	if (x_offset < 0 || y_offset < 0) {
		if (why)
			*why = 1;
		return false;
	}
	if ((u32)x_offset > GE2D_SRC2_MAX_LINE) {
		if (why)
			*why = 2;
		return false;
	}
	if ((u32)y_offset > GE2D_SRC2_MAX_LINE) {
		if (why)
			*why = 3;
		return false;
	}
	return true;
}

/*
 * ge2d_src2_fields_ok() - is this layout one the hardware can be told about?
 * @width: SRC2 surface width in pixels
 * @height: SRC2 surface height in lines
 * @bytesperline: the stride in bytes
 * @x_offset: read start X within the surface, in pixels
 * @y_offset: read start Y within the surface, in lines
 * @why: on failure, which rule refused (1-3 as ge2d_src2_offsets_fit(),
 *       4 stride past the canvas field, 5 height past it, 6 width past the
 *       window's END field, 7 stride not a multiple of GE2D_STRIDE_UNIT)
 *
 * Return: false with @why set, true if every number survives the write it is
 * headed for.
 *
 * This is a second, independent question to ge2d_src2_window_bytes(): that one
 * asks whether the fetch stays inside the buffer, this one whether the block can
 * be told where to fetch at all. The two are not ordered by size -- a one-line
 * surface with a 65536-byte stride inside an 8 MiB import is entirely inside the
 * buffer and simultaneously past the canvas's 12-bit stride field, which is the
 * request that made this gate necessary. Refusing it is also what keeps the
 * provider's refusal from being the first refusal the driver hears about: a
 * meson_canvas_config() that answers -EINVAL leaves the entry holding the
 * previous job's address, and the block composites that.
 *
 * The height is bounded by the entry's own 13-bit field and the width by the
 * END field: ge2d-hw.c clamps the fetch to min(offset + run, width - 1), so a
 * width of at most one past the field keeps every END it can produce inside it.
 */
static inline bool ge2d_src2_fields_ok(u32 width, u32 height, u32 bytesperline,
				       s32 x_offset, s32 y_offset,
				       unsigned int *why)
{
	if (!ge2d_src2_offsets_fit(x_offset, y_offset, why))
		return false;
	if (bytesperline > GE2D_SRC2_MAX_STRIDE) {
		if (why)
			*why = 4;
		return false;
	}
	if (!height || height > GE2D_SRC2_MAX_LINE) {
		if (why)
			*why = 5;
		return false;
	}
	if (!width || width > GE2D_SRC2_MAX_LINE + 1) {
		if (why)
			*why = 6;
		return false;
	}
	/*
	 * A stride the block cannot advance by. Unlike the queue strides this one
	 * cannot be rounded up on the caller's behalf: the same number tells the
	 * block how to walk the buffer and tells the caller where its own pixels
	 * are, so rounding it here would move the image instead of the window.
	 */
	if (bytesperline % GE2D_STRIDE_UNIT) {
		if (why)
			*why = 7;
		return false;
	}
	return true;
}

/*
 * ge2d_src2_extent() - the span the block can actually reach through the one
 * address it is given, from what the import and its mapping report.
 *
 * @nents: the DMA segment count of the mapping (sg_table::nents, the count after
 *         mapping -- the block is handed one dma_addr_t, so anything but one is
 *         memory it cannot reach)
 * @dma_len: sg_dma_len() of the first entry
 * @cpu_len: struct scatterlist::length of the same entry
 * @dmabuf_size: the exporter's own dma_buf::size
 * @out: the extent, on success
 * @why: on failure, which rule refused (0 none, 1 not one segment, 2 no length
 *       from either field)
 *
 * Return: false with @why set, true with *out the number of bytes above the base
 * the fetch may be pointed across.
 *
 * The two lengths are two different fields, not two spellings of one number:
 * with CONFIG_NEED_SG_DMA_LENGTH -- every arm64 build that can hang an IOMMU --
 * sg_dma_len() reads sg::dma_length (include/linux/scatterlist.h:34) while the
 * CPU-side walk reads sg::length (:36), and dma_length is written by the DMA
 * mapping path. An exporter that hands back a single-entry table it built itself
 * never writes it, so a perfectly good contiguous buffer arrives with
 * dma_length 0 -- which is what a 16 KiB CMA surface on the S905D3 did, and the
 * reason a first cut of this gate refused the callers it was supposed to admit.
 * A zero from that field is therefore not "the buffer is empty"; it is "this
 * field says nothing", and sg::length is asked. Only when both say nothing is
 * there no extent to bound a window by, and that is a refusal.
 *
 * The extent is the smaller of what was reported and what the exporter exported:
 * an exporter may map less than it says, and the caller's geometry is bounded
 * against the smaller of the two, never the larger.
 */
static inline bool ge2d_src2_extent(unsigned int nents, u64 dma_len,
				    u32 cpu_len, u64 dmabuf_size,
				    u64 *out, unsigned int *why)
{
	u64 seg = dma_len ? dma_len : (u64)cpu_len;

	if (why)
		*why = 0;
	if (nents != 1) {
		if (why)
			*why = 1;
		return false;
	}
	if (!seg || !dmabuf_size) {
		if (why)
			*why = 2;
		return false;
	}
	*out = seg < dmabuf_size ? seg : dmabuf_size;
	return true;
}

#endif /* _GE2D_SRC2_H */
