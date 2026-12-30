/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Where the RGA's MMU table ends -- the bound the block was never given.
 *
 * The engine is handed three page tables and nothing else:
 * rga_cmd_set_src_addr(), rga_cmd_set_src1_addr() and rga_cmd_set_dst_addr()
 * in rga-hw.c write RGA_MMU_SRC_BASE / SRC1_BASE / DST_BASE and the enable
 * bits of RGA_MMU_CTRL1, and rga-hw.h defines no length register beside them.
 * Each buffer's table is filled page by page for its own format's sizeimage
 * (fill_descriptors() and rga_frame_descriptors() in rga-buf.c), and the engine
 * picks the entry itself, from the byte offset its walk of the rectangle the
 * driver was given reaches. Whatever it finds at that entry is used as a page
 * address -- and for the destination, that is the address the block writes to.
 *
 * So the driver is the only thing that knows where a table ends, and until now
 * it never said so. The bound here is that missing fact, asked at the last
 * point in software before the command reaches the block (rga_be_validate()):
 * the bottom-right byte of the rectangle -- the furthest byte of every plane,
 * whichever corner the engine starts from -- has to sit in an entry the buffer
 * actually has. The caller passes the two numbers side by side: the rectangle
 * it is about to program, and the span the buffer's table maps.
 *
 * The furthest LUMA byte is the LAST byte of the last pixel, not its first: the
 * block reads and writes a whole @pixel_width-byte luma pixel from the address it
 * was given, so an envelope that stops at the pixel's first byte lets a pixel
 * whose tail sits in the next entry through. The chroma end stays production's
 * -- one byte per sample at the column's chroma index -- because the paired board
 * run showed the block's chroma write is addressed a byte
 * at a time from the corner, and a corner or an envelope moved onto the U/V pair's
 * start disagrees with what the hardware writes.
 *
 * The arithmetic is the driver's own -- rga_get_addr_offset() in rga-hw.c
 * programs its corners with the same rga_luma_pixel_width() used here, so the
 * byte this bound refuses is the byte the block would index and a rectangle the
 * block can serve is never refused here; and it is written on the side that
 * cannot wrap, the same shape as the crop bound in vidioc_s_selection(): an
 * offset is compared with the frame's own dimension before anything is added,
 * and the subtrahend is only ever that dimension.
 * The worst case of getting that wrong
 * is this table length.
 *
 * It includes nothing, because the kernel .c that uses it already has the types
 * and the host-side selftest (rockchip/rk3399/tests/rga-mmu-selftest.c) typedefs
 * the few it needs, so one text is both the driver's bound and a test that runs
 * with no board and no engine.
 */
#ifndef __RGA_MMU_H__
#define __RGA_MMU_H__

/* The furthest byte the engine reaches in each plane of one buffer. */
struct rga_mmu_walk {
	u64 y_off;
	u64 u_off;
	u64 v_off;
};

/*
 * rga_mmu_walk_inside_table() - does this rectangle walk only entries the
 * buffer's MMU table has?
 * @y_base, @u_base, @v_base: the plane offsets the buffer's surface carries
 *     (struct rga_addr_offset in rga.h), in bytes into the mapping
 * @stride: the frame's row stride, in bytes
 * @frame_w, @frame_h: the frame the crop was bounded against
 * @x_div, @y_div: the format's chroma divisors (struct rga_fmt in rga.h)
 * @pixel_width: bytes per pixel of the LUMA plane -- rga_luma_pixel_width() in
 *     rga.h, never stride / frame_w: a stride is padded and a padded stride
 *     divided by a width is a bytes-per-pixel only while the padding stays
 *     under one pixel's worth
 * @x, @y, @w, @h: the rectangle -- the crop the driver is about to program
 * @table_bytes: the span the buffer's MMU table maps, n_desc << PAGE_SHIFT
 * @end_out: the furthest byte of each plane, filled on every path so a
 *     refusal's log names what the walk would have reached (may be NULL)
 *
 * Each plane is checked on its own: a rectangle whose luma fits but whose
 * chroma does not is exactly the miss this exists to catch, because the chroma
 * is reached through entries of its own.
 *
 * Returns false -- refuse the job -- for a rectangle with no columns or no
 * lines (below those feed an unsigned -1 that turns into a huge byte count), a
 * layout with no stride or no byte per pixel, a chroma divisor that would make
 * a plane's row count zero, a corner outside the frame, or a furthest byte that
 * is not an entry of the table.
 */
static inline bool rga_mmu_walk_inside_table(u64 y_base, u64 u_base, u64 v_base,
					     u32 stride, u32 frame_w, u32 frame_h,
					     u8 x_div, u8 y_div, u32 pixel_width,
					     u32 x, u32 y, u32 w, u32 h,
					     u64 table_bytes,
					     struct rga_mmu_walk *end_out)
{
	u64 lt_u, lt_v, last_col, row, uv_stride;
	struct rga_mmu_walk end = { };
	bool ok = false;

	if (!w || !h || !stride || !frame_w || !frame_h)
		goto out;
	if (!x_div || !y_div || w < x_div || h < y_div)
		goto out;
	if (!pixel_width || !table_bytes)
		goto out;

	/* The corner, against the frame's own dimensions before anything is
	 * added -- the shape that cannot wrap. */
	if (x >= frame_w || y >= frame_h)
		goto out;
	if (w > frame_w - x || h > frame_h - y)
		goto out;

	uv_stride = stride / x_div;

	/* rga_get_addr_offset()'s left-top corner, then the last byte it walks
	 * to: the engine starts at one of the four corners and walks the
	 * rectangle, so that byte bounds the walk whichever corner it starts
	 * from. Luma gains the width of the pixel itself -- the block writes the
	 * @pixel_width bytes of the last pixel, not just its first byte. Chroma
	 * is production's expression, one byte per sample. */
	lt_u = u_base + (u64)(y / y_div) * uv_stride + x / x_div;
	lt_v = v_base + (u64)(y / y_div) * uv_stride + x / x_div;
	last_col = (u64)x + w - 1;		/* bounded above, so no wrap */
	row = (u64)(h / y_div - 1) * uv_stride;

	end.y_off = y_base + (u64)y * stride + (u64)(h - 1) * stride +
		    last_col * pixel_width + pixel_width - 1;
	end.u_off = lt_u + row + w / x_div - 1;
	end.v_off = lt_v + row + w / x_div - 1;

	ok = end.y_off < table_bytes && end.u_off < table_bytes &&
	     end.v_off < table_bytes;

out:
	/* Filled on every path, so a refusal's log never prints a stale pair. */
	if (end_out)
		*end_out = end;

	return ok;
}

#endif /* __RGA_MMU_H__ */
