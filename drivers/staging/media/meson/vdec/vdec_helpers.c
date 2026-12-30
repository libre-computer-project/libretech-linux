// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 */

#include <drm/twod.h>
#include <linux/dma-buf.h>
#include <linux/firmware.h>
#include <linux/gcd.h>
#include <media/v4l2-mem2mem.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "vdec_helpers.h"
#include "vdec_debugfs.h"
#include "dos_regs.h"
#include "hevc_regs.h"
#include "vdec_hevc.h"
#include "codec_hevc_common.h"

#define NUM_CANVAS_NV12 2
#define NUM_CANVAS_YUV420 3

/*
 * On G12A+, the VDEC has a per-canvas block-mode shadow register that must
 * be written after each meson_canvas_config().  Without this, the decoder
 * reads the wrong block layout and corrupts the Y plane.
 *
 * Bit 11: canvas_blk32_wr (write-enable)
 * Bit 10: canvas_blk32 (0 = linear, 1 = 32x32)
 * Bit  8: canvas_index_wr (write-enable)
 * Bits 7:0: canvas_index
 */
static void canvas_blk32_write(struct amvdec_core *core, u8 canvas_idx,
			       u32 blkmode)
{
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, VDEC_ASSIST_CANVAS_BLK32,
				 CANVAS_BLK32_WR | (blkmode << CANVAS_BLK32_BIT) |
				 CANVAS_INDEX_WR | canvas_idx);
}

/*
 * Canvas endianness.  SWAP64 (endian=7) is required on all platforms
 * for correct byte ordering in NV12/YUV420 output.
 * Tested: endian=0 on G12A+ corrupts UV planes (PSNR 7dB).
 *
 * For NV21 (VU byte order), the UV canvas uses endian=6 (SWAP64
 * without SWAP16).  SWAP64 (0x7) does a full 64-bit byte reversal
 * (swap16+swap32+swap64).  Removing SWAP16 (bit 0) leaves adjacent
 * byte pairs unswapped, effectively swapping U and V within each
 * interleaved UV pair.
 */
static u32 canvas_endian(struct amvdec_core *core)
{
	return MESON_CANVAS_ENDIAN_SWAP64;
}

static u32 canvas_endian_uv_swap(struct amvdec_core *core)
{
	return MESON_CANVAS_ENDIAN_SWAP64 ^ MESON_CANVAS_ENDIAN_SWAP16;
}

/*
 * The A9 has the registers of the HEVC core at other offsets. The core moved
 * as a whole, by 0x4000 bytes, and only its assist block was packed closer.
 * The codec code keeps the older offsets, and this finds the A9 one.
 *
 * Returns false for an offset with no known place on the A9.
 */
static bool a9_dos_reg(u32 *reg)
{
	u32 old = *reg;

	/* The top registers did not move. */
	if (old >= DOS_SW_RESET0)
		return true;

	/* A counter that the A9 lost, and two numbers that it gave away. */
	if (old == HEVC_SAO_IF_WAIT_CNT || old == HEVC_DBLK_STS1 ||
	    old == HEVC_DBLK_STS1 + 4)
		return false;

	if (old == HEVC_ASSIST_MMU_MAP_ADDR || old == HEVC_PSCALE_CTRL ||
	    (old >= HEVC_PARSER_VERSION && old <= HEVC_IQIT_BITDEPTH))
		*reg = old - 0x4000;
	else if (old >= HEVC_ASSIST_MBOX0_CLR_REG &&
		 old <= HEVC_ASSIST_MBOX1_MASK)
		*reg = old - 0x40c0;
	else if (old >= HEVC_ASSIST_SCRATCH_0 && old <= HEVC_ASSIST_SCRATCH_N)
		*reg = old - 0x4040;
	else
		return false;

	return true;
}

u32 amvdec_read_dos(struct amvdec_core *core, u32 reg)
{
	if (core->platform->revision == VDEC_REVISION_A9 && !a9_dos_reg(&reg)) {
		dev_warn_once(core->dev, "no A9 register for %#x, read as 0\n",
			      reg);
		return 0;
	}

	return readl_relaxed(core->dos_base + reg);
}
EXPORT_SYMBOL_GPL(amvdec_read_dos);

void amvdec_write_dos(struct amvdec_core *core, u32 reg, u32 val)
{
	if (core->platform->revision == VDEC_REVISION_A9 && !a9_dos_reg(&reg)) {
		dev_warn_once(core->dev, "no A9 register for %#x, not written\n",
			      reg);
		return;
	}

	writel_relaxed(val, core->dos_base + reg);
}
EXPORT_SYMBOL_GPL(amvdec_write_dos);

void amvdec_write_dos_bits(struct amvdec_core *core, u32 reg, u32 val)
{
	amvdec_write_dos(core, reg, amvdec_read_dos(core, reg) | val);
}
EXPORT_SYMBOL_GPL(amvdec_write_dos_bits);

/*
 * Let the memory controller take requests from these ports, or no more. Only
 * with core->dmc_req. Nothing else in the kernel writes DMC_REQ_CTRL.
 */
void amvdec_dmc_ports(struct amvdec_core *core, u32 ports, bool on)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&core->dmc_lock, flags);
	val = readl(core->dmc_req);
	writel(on ? val | ports : val & ~ports, core->dmc_req);
	/* the write must be there before the status is read */
	readl(core->dmc_req);
	spin_unlock_irqrestore(&core->dmc_lock, flags);
}

/*
 * Quiet: no request from these ports at the memory controller for 100 us. One
 * reading is not enough, an engine may be between two bursts. At 1080p60 a
 * macroblock takes 2 us, so an engine with work left does not pause for so long.
 * Of a longer time between two readings only 2 us count: this task may have been
 * off the CPU, and nobody has looked.
 *
 * The limit is 100 ms, the one of amvdec_hevc_port_off(). The caller has halted
 * the processor, so only the work it gave out before is left: at most a
 * picture, 17 ms at 1080p60. A client that stops has to wait for this.
 *
 * Only with core->dmc_sts, where a bit is 1 while its port is idle.
 */
#define DMC_QUIET_NS		(100 * NSEC_PER_USEC)
#define DMC_READ_GAP_NS		(2 * NSEC_PER_USEC)
#define DMC_LIMIT_MS		100

bool amvdec_dmc_quiet(struct amvdec_core *core, u32 ports)
{
	ktime_t begin = ktime_get();
	ktime_t limit = ktime_add_ms(begin, DMC_LIMIT_MS);
	ktime_t last = begin;
	unsigned int busy = 0;
	s64 quiet = 0;

	while (quiet < DMC_QUIET_NS) {
		bool idle = (readl(core->dmc_sts) & ports) == ports;
		ktime_t now = ktime_get();

		if (idle) {
			quiet += min_t(s64, ktime_sub(now, last),
				       DMC_READ_GAP_NS);
			last = now;
			cpu_relax();
			continue;
		}

		busy++;
		if (ktime_after(now, limit))
			return false;
		usleep_range(10, 20);
		quiet = 0;
		last = ktime_get();
	}

	dev_dbg(core->dev, "memory ports 0x%x quiet after %lld us, %u times busy\n",
		ports, ktime_us_delta(last, begin), busy);
	return true;
}

void amvdec_clear_dos_bits(struct amvdec_core *core, u32 reg, u32 val)
{
	amvdec_write_dos(core, reg, amvdec_read_dos(core, reg) & ~val);
}
EXPORT_SYMBOL_GPL(amvdec_clear_dos_bits);

u32 amvdec_read_parser(struct amvdec_core *core, u32 reg)
{
	return readl_relaxed(core->esparser_base + reg);
}
EXPORT_SYMBOL_GPL(amvdec_read_parser);

void amvdec_write_parser(struct amvdec_core *core, u32 reg, u32 val)
{
	writel_relaxed(val, core->esparser_base + reg);
}
EXPORT_SYMBOL_GPL(amvdec_write_parser);

/*
 * FBC compressed body size per block.
 *
 * 8-bit: 3200 bytes per 64x32 block (mem_saving_mode, SAO_CTRL5 BIT(9)).
 * 10-bit: 4096 bytes per 64x32 block.
 *
 * The HEVC codec init path sets SAO_CTRL5 BIT(9) unconditionally, and
 * codec_hevc_setup_decode_head programs HEVC_CM_BODY_LENGTH with the
 * matching 3200/4096 constant per session.  The allocator must match
 * what the firmware writes or we corrupt the neighbor buffer.
 *
 * Saves ~20% FBC body bytes for 8-bit streams (the common case for
 * VP9 Profile 0 + HEVC Main); 10-bit callers (VP9 Profile 2 -- aborted
 * today per KI-058, HEVC Main10) pass is_10bit=true to get the
 * conservative sizing.
 */
u32 amvdec_am21c_body_size(u32 width, u32 height, bool is_10bit)
{
	u32 width_64 = ALIGN(width, 64) / 64;
	u32 height_32 = ALIGN(height, 32) / 32;
	u32 bytes_per_block = is_10bit ? SZ_4K : 3200;

	return bytes_per_block * width_64 * height_32;
}
EXPORT_SYMBOL_GPL(amvdec_am21c_body_size);

/* 32 bytes per 128x64 block */
u32 amvdec_am21c_head_size(u32 width, u32 height)
{
	u32 width_128 = ALIGN(width, 128) / 128;
	u32 height_64 = ALIGN(height, 64) / 64;

	return 32 * width_128 * height_64;
}
EXPORT_SYMBOL_GPL(amvdec_am21c_head_size);

u32 amvdec_am21c_size(u32 width, u32 height, bool is_10bit)
{
	return ALIGN(amvdec_am21c_body_size(width, height, is_10bit) +
		     amvdec_am21c_head_size(width, height), SZ_64K);
}
EXPORT_SYMBOL_GPL(amvdec_am21c_size);

static int canvas_alloc(struct amvdec_session *sess, u8 *canvas_id)
{
	int ret;

	if (sess->canvas_num >= MAX_CANVAS) {
		dev_err(sess->core->dev, "Reached max number of canvas\n");
		return -ENOMEM;
	}

	ret = meson_canvas_alloc(sess->core->canvas, canvas_id);
	if (ret)
		return ret;

	sess->canvas_alloc[sess->canvas_num++] = *canvas_id;
	return 0;
}

static int set_canvas_yuv420m(struct amvdec_session *sess,
			      struct vb2_buffer *vb, u32 width,
			      u32 height, u32 reg)
{
	struct amvdec_core *core = sess->core;
	u8 canvas_id[NUM_CANVAS_YUV420]; /* Y U V */
	dma_addr_t buf_paddr[NUM_CANVAS_YUV420]; /* Y U V */
	int ret, i;

	for (i = 0; i < NUM_CANVAS_YUV420; ++i) {
		if (!vb2_plane_cookie(vb, i))
			return -EAGAIN;
	}

	for (i = 0; i < NUM_CANVAS_YUV420; ++i) {
		ret = canvas_alloc(sess, &canvas_id[i]);
		if (ret)
			return ret;

		buf_paddr[i] =
		    vb2_dma_contig_plane_dma_addr(vb, i);
	}

	/* Y plane */
	meson_canvas_config(core->canvas, canvas_id[0], buf_paddr[0],
			    width, height, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    canvas_endian(core));
	canvas_blk32_write(core, canvas_id[0], MESON_CANVAS_BLKMODE_LINEAR);

	/* U plane */
	meson_canvas_config(core->canvas, canvas_id[1], buf_paddr[1],
			    width / 2, height / 2, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    canvas_endian(core));
	canvas_blk32_write(core, canvas_id[1], MESON_CANVAS_BLKMODE_LINEAR);

	/* V plane */
	meson_canvas_config(core->canvas, canvas_id[2], buf_paddr[2],
			    width / 2, height / 2, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    canvas_endian(core));
	canvas_blk32_write(core, canvas_id[2], MESON_CANVAS_BLKMODE_LINEAR);

	amvdec_write_dos(core, reg,
			 ((canvas_id[2]) << 16) |
			 ((canvas_id[1]) << 8)  |
			 (canvas_id[0]));

	return 0;
}

static int set_canvas_nv12(struct amvdec_session *sess,
			   struct vb2_buffer *vb, u32 width,
			   u32 height, u32 reg, bool swap_uv)
{
	struct amvdec_core *core = sess->core;
	u8 canvas_id[NUM_CANVAS_NV12]; /* Y U/V */
	dma_addr_t buf_paddr;
	u32 uv_endian = swap_uv ? canvas_endian_uv_swap(core) :
				   canvas_endian(core);
	int ret, i;

	if (!vb2_plane_cookie(vb, 0))
		return -EAGAIN;

	buf_paddr = vb2_dma_contig_plane_dma_addr(vb, 0);

	for (i = 0; i < NUM_CANVAS_NV12; ++i) {
		ret = canvas_alloc(sess, &canvas_id[i]);
		if (ret)
			return ret;
	}

	/* Y plane */
	meson_canvas_config(core->canvas, canvas_id[0], buf_paddr,
			    width, height, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    canvas_endian(core));
	canvas_blk32_write(core, canvas_id[0], MESON_CANVAS_BLKMODE_LINEAR);

	/* U/V plane at offset width*height */
	meson_canvas_config(core->canvas, canvas_id[1],
			    buf_paddr + (width * height),
			    width, height / 2, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    uv_endian);
	canvas_blk32_write(core, canvas_id[1], MESON_CANVAS_BLKMODE_LINEAR);

	amvdec_write_dos(core, reg,
			 ((canvas_id[1]) << 16) |
			 ((canvas_id[1]) << 8)  |
			 (canvas_id[0]));

	return 0;
}

static int set_canvas_nv12m(struct amvdec_session *sess,
			    struct vb2_buffer *vb, u32 width,
			    u32 height, u32 reg, bool swap_uv)
{
	struct amvdec_core *core = sess->core;
	u8 canvas_id[NUM_CANVAS_NV12]; /* Y U/V */
	dma_addr_t buf_paddr[NUM_CANVAS_NV12]; /* Y U/V */
	u32 uv_endian = swap_uv ? canvas_endian_uv_swap(core) :
				   canvas_endian(core);
	int ret, i;

	for (i = 0; i < NUM_CANVAS_NV12; ++i) {
		if (!vb2_plane_cookie(vb, i))
			return -EAGAIN;
	}

	for (i = 0; i < NUM_CANVAS_NV12; ++i) {
		ret = canvas_alloc(sess, &canvas_id[i]);
		if (ret)
			return ret;

		buf_paddr[i] =
		    vb2_dma_contig_plane_dma_addr(vb, i) +
		    vb->planes[i].data_offset;
	}

	/*
	 * Single-buffer NV12M import (Android CCodec / v4l2_codec2): the gralloc
	 * output pool allocates ONE contiguous NV12 buffer and imports it for BOTH
	 * MPLANE planes with data_offset=0 (board-measured), so plane 1 (U/V)
	 * resolves to the SAME DMA address as plane 0 (Y).  Programming the U/V
	 * canvas at the Y base overlaps the two planes, so the hardware would write
	 * chroma on top of luma.  Place U/V at the contiguous single-buffer offset
	 * (Y stride*height), the same layout the single-plane set_canvas_nv12 uses.
	 * Genuine 2-plane imports (MMAP, or a HAL that allocates separate planes /
	 * sets a proper data_offset) have distinct addresses and are unaffected.
	 * (Note: this fixes the aliased-plane layout only; it is NOT what caused the
	 * Android 0-frames -- that was the DPB overflow, see codec_h264.c
	 * H264_FW_MAX_DPB.)
	 */
	if (buf_paddr[1] == buf_paddr[0])
		buf_paddr[1] = buf_paddr[0] + (u64)width * height;

	/* Y plane */
	meson_canvas_config(core->canvas, canvas_id[0], buf_paddr[0],
			    width, height, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    canvas_endian(core));
	canvas_blk32_write(core, canvas_id[0], MESON_CANVAS_BLKMODE_LINEAR);

	/* U/V plane */
	meson_canvas_config(core->canvas, canvas_id[1], buf_paddr[1],
			    width, height / 2, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    uv_endian);
	canvas_blk32_write(core, canvas_id[1], MESON_CANVAS_BLKMODE_LINEAR);

	amvdec_write_dos(core, reg,
			 ((canvas_id[1]) << 16) |
			 ((canvas_id[1]) << 8)  |
			 (canvas_id[0]));

	return 0;
}

/*
 * Configure ONE firmware canvas register (reg) to a raw contiguous NV12 paddr.
 * Mirror of set_canvas_nv12 (single-plane Y + UV-at-Y_size layout) but takes a
 * raw dma_addr_t instead of a vb2 buffer.  Used by amvdec_set_scratch_canvases
 * for the MPEG-1/2 non-zero-copy bridge's bridge-owned scratch pool, where the
 * firmware decodes into bridge DMA memory (not V4L2 buffers) so > 8 V4L2 CAPTURE
 * buffers can be allocated against the firmware's fixed 8 canvases.
 */
static int set_canvas_nv12_paddr(struct amvdec_session *sess,
				 dma_addr_t buf_paddr, u32 width,
				 u32 height, u32 reg, bool swap_uv)
{
	struct amvdec_core *core = sess->core;
	u8 canvas_id[NUM_CANVAS_NV12]; /* Y U/V */
	u32 uv_endian = swap_uv ? canvas_endian_uv_swap(core) :
				   canvas_endian(core);
	int ret, i;

	for (i = 0; i < NUM_CANVAS_NV12; ++i) {
		ret = canvas_alloc(sess, &canvas_id[i]);
		if (ret)
			return ret;
	}

	/* Y plane */
	meson_canvas_config(core->canvas, canvas_id[0], buf_paddr,
			    width, height, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    canvas_endian(core));
	canvas_blk32_write(core, canvas_id[0], MESON_CANVAS_BLKMODE_LINEAR);

	/* U/V plane at offset width*height */
	meson_canvas_config(core->canvas, canvas_id[1],
			    buf_paddr + (width * height),
			    width, height / 2, MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    uv_endian);
	canvas_blk32_write(core, canvas_id[1], MESON_CANVAS_BLKMODE_LINEAR);

	amvdec_write_dos(core, reg,
			 ((canvas_id[1]) << 16) |
			 ((canvas_id[1]) << 8)  |
			 (canvas_id[0]));

	return 0;
}

/*
 * Program a set of firmware canvas registers from raw bridge-owned scratch
 * paddrs (NON-ZERO-COPY).  Each canvas register at regs[i] is configured to
 * point at paddrs[i] in the contiguous NV12 layout (Y stride = ALIGN(w,64), Y
 * height = ALIGN(h,32), UV at Y_size).  This is the geometry set_canvas_nv12
 * programs for a real V4L2 buffer, so the firmware's MC output lands identically
 * and the copy-out geometry (scratch -> V4L2) is well-defined.
 */
int amvdec_set_scratch_canvases(struct amvdec_session *sess,
				u32 regs[], dma_addr_t paddrs[], u32 count)
{
	u32 width = amvdec_buf_width(sess);
	u32 height = amvdec_buf_height(sess);
	u32 i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = set_canvas_nv12_paddr(sess, paddrs[i], width, height,
					    regs[i], false);
		if (ret)
			return ret;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(amvdec_set_scratch_canvases);

/* The engine is off or parked before a header; no picture is in a spare. */
static void amvdec_free_spares(struct amvdec_session *sess)
{
	u32 i;

	/* a copy may still run */
	mutex_lock(&sess->pending_flush_lock);
	for (i = 0; i < ARRAY_SIZE(sess->spares); i++) {
		if (!sess->spares[i].vaddr)
			continue;
		dma_free_noncoherent(sess->core->dev, sess->spare_size,
				     sess->spares[i].vaddr,
				     sess->spares[i].paddr, DMA_FROM_DEVICE);
		sess->spares[i].vaddr = NULL;
	}
	WRITE_ONCE(sess->num_spares, 0);
	mutex_unlock(&sess->pending_flush_lock);
}

void amvdec_free_canvases(struct amvdec_session *sess)
{
	int i;

	if (sess->num_spares)
		amvdec_free_spares(sess);

	for (i = 0; i < sess->canvas_num; ++i)
		meson_canvas_free(sess->core->canvas, sess->canvas_alloc[i]);

	sess->canvas_num = 0;
	sess->num_fw_bufs = 0;
	bitmap_zero(sess->slots_out, ARRAY_SIZE(sess->spares));

	spin_lock(&sess->slot_lock);
	sess->slots_empty = 0;
	sess->slots_lost = 0;
	spin_unlock(&sess->slot_lock);

	/* the engine is off here */
	if (sess->empty_vaddr) {
		dma_free_coherent(sess->core->dev, sess->empty_size,
				  sess->empty_vaddr, sess->empty_paddr);
		sess->empty_vaddr = NULL;
	}
}
EXPORT_SYMBOL_GPL(amvdec_free_canvases);

static bool spare_alloc(struct amvdec_session *sess, u32 slot)
{
	struct amvdec_spare *spare = &sess->spares[slot];
	struct device *dev = sess->core->dev;

	spare->vaddr = dma_alloc_noncoherent(dev, sess->spare_size,
					     &spare->paddr, DMA_FROM_DEVICE,
					     GFP_KERNEL | __GFP_NOWARN);
	if (!spare->vaddr)
		return false;
	/* no CPU line may be written back over the decode */
	dma_sync_single_for_device(dev, spare->paddr, sess->spare_size,
				   DMA_FROM_DEVICE);

	/* counted at once, so that amvdec_free_canvases() frees it */
	WRITE_ONCE(sess->num_spares, sess->num_spares + 1);
	return true;
}

static bool slot_to_spare(struct amvdec_session *sess, u32 slot,
			  bool has_picture);

void amvdec_add_spares(struct amvdec_session *sess, u32 reg_base, u32 total)
{
	struct device *dev = sess->core->dev;
	u32 width = amvdec_buf_width(sess);
	u32 height = amvdec_buf_height(sess);
	u32 first = sess->num_fw_bufs;
	bool swap_uv = sess->pixfmt_cap == V4L2_PIX_FMT_NV21 ||
		       sess->pixfmt_cap == V4L2_PIX_FMT_NV21M;
	struct v4l2_m2m_buffer *buf;
	u32 slot, plane;

	if (sess->pixfmt_cap != V4L2_PIX_FMT_NV12 &&
	    sess->pixfmt_cap != V4L2_PIX_FMT_NV12M && !swap_uv)
		return;

	total = min_t(u32, total, ARRAY_SIZE(sess->spares));
	if (first >= total)
		return;

	/*
	 * The CPU has to write the pictures to the client's buffers. Only the
	 * queued ones can be tried: the client may exchange the others.
	 */
	v4l2_m2m_for_each_dst_buf(sess->m2m_ctx, buf) {
		for (plane = 0; plane < buf->vb.vb2_buf.num_planes; plane++) {
			if (vb2_plane_vaddr(&buf->vb.vb2_buf, plane))
				continue;
			dev_warn(dev, "CAPTURE buffers cannot be mapped, decoding with %u of %u\n",
				 first, total);
			return;
		}
	}

	/* the recycle thread may run, see amvdec_return_slots() */
	mutex_lock(&sess->pending_flush_lock);
	sess->spare_size = PAGE_ALIGN(width * height * 3 / 2);
	for (slot = first; slot < total; slot++) {
		if (!spare_alloc(sess, slot))
			break;
		if (set_canvas_nv12_paddr(sess, sess->spares[slot].paddr, width,
					  height, reg_base + slot * 4, swap_uv))
			break;
		sess->fw_idx_to_vb2_idx[slot] = AMVDEC_SLOT_SPARE;
		sess->num_fw_bufs = slot + 1;
	}

	if (slot < total)
		dev_warn(dev, "no memory for %u of %u CAPTURE buffers that the client holds, decoding with %u\n",
			 total - slot, total - first, slot);
	else
		dev_dbg(dev, "%u of %u CAPTURE buffers held by the client, driver memory instead\n",
			total - first, total);

	/* the first buffer that stands by, see amvdec_return_slots() */
	if (first && slot > first && spare_alloc(sess, first - 1))
		slot_to_spare(sess, first - 1, false);
	mutex_unlock(&sess->pending_flush_lock);
}
EXPORT_SYMBOL_GPL(amvdec_add_spares);

/* A buffer that amvdec_spare_deliver() can take, or no picture needs one. */
static bool spare_buf_stands_by(struct amvdec_session *sess)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	struct vb2_buffer *vb;
	u32 i;

	for (i = 0; i < sess->num_fw_bufs; i++)
		if (sess->fw_idx_to_vb2_idx[i] == AMVDEC_SLOT_SPARE)
			break;
	if (i == sess->num_fw_bufs)
		return true;

	for_each_set_bit(i, sess->slotless, VB2_MAX_FRAME) {
		vb = vb2_get_buffer(q, i);
		if (vb && vb->state == VB2_BUF_STATE_ACTIVE &&
		    amvdec_fw_buf_idx(sess->core, i) < 0)
			return true;
	}

	return false;
}

bool amvdec_slot_returned(struct amvdec_session *sess, u32 vb2_idx, int slot)
{
	/* queued before its slot was bound, it was never out */
	if (slot >= 0)
		return test_and_clear_bit(slot, sess->slots_out);

	/* also before the slots are bound: it may come too late for that */
	set_bit(vb2_idx, sess->slotless);
	WRITE_ONCE(sess->flush_kick, true);
	return false;
}
EXPORT_SYMBOL_GPL(amvdec_slot_returned);

/*
 * With spares, before the recycle thread gives slots back to the firmware.
 *
 * At the end of the input the firmware takes no more slots, while pictures in
 * spares still wait for a buffer.  So the buffers that the client gave back do
 * not wait for it, only their slots do (slots_drop).
 *
 * A picture in a spare needs a buffer without a slot, and the client may keep
 * those that it holds for good.  So one always stands by: with none left, one
 * whose slot the firmware does not have back yet gives that up.
 */
void amvdec_return_slots(struct amvdec_session *sess)
{
	struct amvdec_buffer *buf, *n;
	u32 slot;
	int ret;

	mutex_lock(&sess->pending_flush_lock);
	if (!sess->num_spares)
		goto unlock;

	mutex_lock(&sess->bufs_recycle_lock);
	list_for_each_entry_safe(buf, n, &sess->bufs_recycle, list) {
		ret = amvdec_fw_buf_idx(sess->core, buf->vb->index);
		if (amvdec_slot_returned(sess, buf->vb->index, ret))
			set_bit(ret, sess->slots_drop);
		list_del(&buf->list);
		kfree(buf);
	}
	mutex_unlock(&sess->bufs_recycle_lock);

	if (spare_buf_stands_by(sess))
		goto unlock;
	for_each_set_bit(slot, sess->slots_drop, 32)
		if (slot_to_spare(sess, slot, true))
			break;
unlock:
	mutex_unlock(&sess->pending_flush_lock);
}

/* Bytes of a plane that the CPU may write; an import may be longer. */
static size_t spare_dst_room(struct vb2_buffer *vb, u32 plane, size_t offset)
{
	size_t size = vb2_plane_size(vb, plane);

	if (vb->memory == VB2_MEMORY_DMABUF && vb->planes[plane].dbuf)
		size = vb->planes[plane].dbuf->size;
	return size > offset ? size - offset : 0;
}

/*
 * Copy @len bytes from @mem to @offset of a plane that the CPU may have cached,
 * or the other way.
 */
static int spare_copy_plane(struct vb2_buffer *vb, u32 plane, size_t offset,
			    void *mem, size_t len, bool to_client)
{
	enum dma_data_direction dir = to_client ? DMA_TO_DEVICE :
						  DMA_FROM_DEVICE;
	struct dma_buf *dbuf = vb->memory == VB2_MEMORY_DMABUF ?
			       vb->planes[plane].dbuf : NULL;
	u8 *client = vb2_plane_vaddr(vb, plane);
	bool sync = !dbuf && vb->vb2_queue->non_coherent_mem;
	dma_addr_t paddr;
	int ret;

	if (!client)
		return -ENOMEM;

	len = min(len, spare_dst_room(vb, plane, offset));
	if (!len)
		return 0;

	paddr = vb2_dma_contig_plane_dma_addr(vb, plane) + offset;
	if (dbuf) {
		ret = dma_buf_begin_cpu_access(dbuf, dir);
		if (ret)
			return ret;
	}
	if (to_client) {
		memcpy(client + offset, mem, len);
		if (sync)
			dma_sync_single_for_device(vb->vb2_queue->dev, paddr,
						   len, dir);
	} else {
		if (sync)
			dma_sync_single_for_cpu(vb->vb2_queue->dev, paddr, len,
						dir);
		memcpy(mem, client + offset, len);
	}

	return dbuf ? dma_buf_end_cpu_access(dbuf, dir) : 0;
}

/*
 * Copy a picture between a spare and a client's buffer.  Sets @paddr to the
 * planes in the buffer, the addresses of set_canvas_nv12() and
 * set_canvas_nv12m().
 */
static int spare_copy(struct amvdec_session *sess,
		      const struct amvdec_spare *spare, struct vb2_buffer *vb,
		      dma_addr_t *paddr, bool to_client)
{
	size_t luma = (size_t)amvdec_buf_width(sess) * amvdec_buf_height(sess);
	bool two = vb->num_planes > 1;
	size_t offset;
	int ret;

	offset = two ? vb->planes[0].data_offset : 0;
	paddr[0] = vb2_dma_contig_plane_dma_addr(vb, 0) + offset;
	paddr[1] = two ? vb2_dma_contig_plane_dma_addr(vb, 1) +
			 vb->planes[1].data_offset : paddr[0];

	if (paddr[1] == paddr[0]) {
		paddr[1] = paddr[0] + luma;
		return spare_copy_plane(vb, 0, offset, spare->vaddr,
					luma + luma / 2, to_client);
	}

	ret = spare_copy_plane(vb, 0, offset, spare->vaddr, luma, to_client);
	if (ret)
		return ret;
	return spare_copy_plane(vb, 1, vb->planes[1].data_offset,
				spare->vaddr + luma, luma / 2, to_client);
}

/*
 * Copy the picture of @slot to @vb and let the slot use @vb from now on.
 *
 * The slot was reported and is not free before the driver says so: nothing is
 * decoded into it. It may still be a reference, which the driver cannot see;
 * then the firmware reads the same picture in either place.
 */
static int spare_to_client(struct amvdec_session *sess, u32 slot,
			   struct vb2_buffer *vb)
{
	struct amvdec_core *core = sess->core;
	const struct amvdec_spare *spare = &sess->spares[slot];
	const u8 *canvas_id = &sess->canvas_alloc[slot * NUM_CANVAS_NV12];
	u32 width = amvdec_buf_width(sess);
	u32 height = amvdec_buf_height(sess);
	bool swap_uv = sess->pixfmt_cap == V4L2_PIX_FMT_NV21 ||
		       sess->pixfmt_cap == V4L2_PIX_FMT_NV21M;
	dma_addr_t paddr[NUM_CANVAS_NV12];
	int ret;

	dma_sync_single_for_cpu(core->dev, spare->paddr, sess->spare_size,
				DMA_FROM_DEVICE);
	ret = spare_copy(sess, spare, vb, paddr, true);
	if (ret)
		return ret;

	ret = meson_canvas_config(core->canvas, canvas_id[0], paddr[0], width,
				  height, MESON_CANVAS_WRAP_NONE,
				  MESON_CANVAS_BLKMODE_LINEAR,
				  canvas_endian(core));
	if (ret)
		return ret;
	ret = meson_canvas_config(core->canvas, canvas_id[1], paddr[1], width,
				  height / 2, MESON_CANVAS_WRAP_NONE,
				  MESON_CANVAS_BLKMODE_LINEAR,
				  swap_uv ? canvas_endian_uv_swap(core) :
					    canvas_endian(core));
	if (ret)
		return ret;

	sess->fw_idx_to_vb2_idx[slot] = vb->index;
	return 0;
}

static unsigned int slot_num_planes(struct amvdec_session *sess)
{
	return sess->pixfmt_cap == V4L2_PIX_FMT_YUV420M ? NUM_CANVAS_YUV420 :
							  NUM_CANVAS_NV12;
}

/* Point the canvases of a slot, allocated in slot order, at a picture */
static void slot_point_at(struct amvdec_session *sess, u32 slot,
			  const dma_addr_t *paddr)
{
	struct amvdec_core *core = sess->core;
	unsigned int i, n = slot_num_planes(sess);
	const u8 *canvas_id = &sess->canvas_alloc[slot * n];
	u32 width = amvdec_buf_width(sess);
	u32 height = amvdec_buf_height(sess);
	bool swap_uv = sess->pixfmt_cap == V4L2_PIX_FMT_NV21 ||
		       sess->pixfmt_cap == V4L2_PIX_FMT_NV21M;

	for (i = 0; i < n; i++) {
		meson_canvas_config(core->canvas, canvas_id[i], paddr[i],
				    i && n == NUM_CANVAS_YUV420 ? width / 2 :
								  width,
				    i ? height / 2 : height,
				    MESON_CANVAS_WRAP_NONE,
				    MESON_CANVAS_BLKMODE_LINEAR,
				    i && swap_uv ? canvas_endian_uv_swap(core) :
						   canvas_endian(core));
		canvas_blk32_write(core, canvas_id[i],
				   MESON_CANVAS_BLKMODE_LINEAR);
	}
}

/*
 * Give @slot memory of the driver, and let its buffer stand by for a picture in
 * a spare.  The firmware must have reported the slot and not know yet that it is
 * free, or not run at all.  pending_flush_lock held.
 *
 * The picture in it may still be a reference, which the driver cannot see: it
 * moves along (@has_picture).  A spare is left over whenever a buffer has taken
 * the place of one.
 */
static bool slot_to_spare(struct amvdec_session *sess, u32 slot,
			  bool has_picture)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	u32 i, vb2_idx = sess->fw_idx_to_vb2_idx[slot];
	struct amvdec_spare *spare = &sess->spares[slot];
	dma_addr_t paddr[NUM_CANVAS_NV12];
	struct vb2_buffer *vb;

	if (vb2_idx == AMVDEC_SLOT_SPARE)
		return false;
	/* the client may have it again */
	vb = vb2_get_buffer(q, vb2_idx);
	if (!vb || vb->state != VB2_BUF_STATE_ACTIVE)
		return false;

	for (i = 0; !spare->vaddr && i < ARRAY_SIZE(sess->spares); i++)
		if (sess->spares[i].vaddr &&
		    sess->fw_idx_to_vb2_idx[i] != AMVDEC_SLOT_SPARE)
			swap(*spare, sess->spares[i]);
	if (!spare->vaddr)
		return false;

	if (has_picture) {
		if (spare_copy(sess, spare, vb, paddr, false))
			return false;
		dma_sync_single_for_device(sess->core->dev, spare->paddr,
					   sess->spare_size, DMA_TO_DEVICE);
	}
	paddr[0] = spare->paddr;
	paddr[1] = paddr[0] + amvdec_buf_width(sess) * amvdec_buf_height(sess);
	slot_point_at(sess, slot, paddr);
	WRITE_ONCE(sess->fw_idx_to_vb2_idx[slot], AMVDEC_SLOT_SPARE);

	set_bit(vb2_idx, sess->slotless);
	WRITE_ONCE(sess->flush_kick, true);
	return true;
}

/*
 * The firmware reads the canvas numbers of all its slots once, when it starts,
 * and takes any slot that is not busy; the host can only make a slot free.  So
 * a slot without a buffer gets numbers of its own too, on memory of the driver.
 * All share it: the feed keeps the firmware out of these slots, and should it
 * get there all the same, no memory but this is written.
 */
static int set_empty_slots(struct amvdec_session *sess, u32 first,
			   u32 reg_base[], u32 reg_num[])
{
	u32 slots = sess->fmt_out->max_buffers;
	u32 size = amvdec_buf_width(sess) * amvdec_buf_height(sess);
	unsigned int i, n = slot_num_planes(sess);
	dma_addr_t paddr[NUM_CANVAS_YUV420];
	u8 id[NUM_CANVAS_YUV420];
	u32 slot, reg = 0, block = 0;
	int ret;

	if (first >= slots)
		return 0;

	sess->empty_size = PAGE_ALIGN(size + size / 2);
	sess->empty_vaddr = dma_alloc_coherent(sess->core->dev,
					       sess->empty_size,
					       &sess->empty_paddr, GFP_KERNEL);
	if (!sess->empty_vaddr)
		return -ENOMEM;

	paddr[0] = sess->empty_paddr;
	paddr[1] = paddr[0] + size;
	paddr[2] = paddr[1] + size / 4;

	for (slot = 0; slot < slots; slot++, reg++) {
		if (reg == reg_num[block]) {
			block++;
			reg = 0;
		}
		if (!reg_base[block])
			return -EINVAL;
		if (slot < first)
			continue;

		for (i = 0; i < n; i++) {
			ret = canvas_alloc(sess, &id[i]);
			if (ret)
				return ret;
		}
		slot_point_at(sess, slot, paddr);
		amvdec_write_dos(sess->core, reg_base[block] + reg * 4,
				 id[n - 1] << 16 | id[1] << 8 | id[0]);
		sess->fw_idx_to_vb2_idx[slot] = U32_MAX;
	}

	sess->num_fw_bufs = slots;
	spin_lock(&sess->slot_lock);
	sess->slots_lost = 0;
	sess->pictures_lost = 0;
	sess->slots_empty = GENMASK(slots - 1, first);
	spin_unlock(&sess->slot_lock);
	dev_dbg(sess->core->dev, "start with %u of %u slots\n", first, slots);

	return 0;
}

bool amvdec_bind_slot(struct amvdec_session *sess, struct vb2_buffer *vb)
{
	u32 size = amvdec_buf_width(sess) * amvdec_buf_height(sess);
	dma_addr_t paddr[NUM_CANVAS_YUV420] = { };
	unsigned int i;
	bool lost;
	u32 slot;

	if (!READ_ONCE(sess->slots_empty) ||
	    amvdec_fw_buf_idx(sess->core, vb->index) >= 0)
		return false;

	/* the layouts of the set_canvas_*() functions above */
	for (i = 0; i < vb->num_planes && i < ARRAY_SIZE(paddr); i++) {
		if (!vb2_plane_cookie(vb, i))
			return false;
		paddr[i] = vb2_dma_contig_plane_dma_addr(vb, i);
		if (vb->num_planes == NUM_CANVAS_NV12)
			paddr[i] += vb->planes[i].data_offset;
	}
	if (vb->num_planes == 1 || paddr[1] == paddr[0])
		paddr[1] = paddr[0] + size;

	spin_lock(&sess->slot_lock);
	/* rather one that the firmware has not used */
	slot = __ffs(sess->slots_empty & ~sess->slots_lost ?:
		     sess->slots_empty);
	slot_point_at(sess, slot, paddr);
	WRITE_ONCE(sess->fw_idx_to_vb2_idx[slot], vb->index);
	WRITE_ONCE(sess->slots_empty, sess->slots_empty & ~BIT(slot));
	lost = sess->slots_lost & BIT(slot);
	sess->slots_lost &= ~BIT(slot);
	spin_unlock(&sess->slot_lock);

	if (lost) {
		/* busy for the firmware since that picture: make it free */
		set_bit(vb->index, sess->drop_recycle);
		wake_up(&sess->recycle_wq);
	}

	return true;
}
EXPORT_SYMBOL_GPL(amvdec_bind_slot);

bool amvdec_slot_lost(struct amvdec_session *sess, u32 slot, u32 offset)
{
	struct amvdec_timestamp *ts, *own = NULL;
	unsigned long flags;
	bool lost;

	if (!READ_ONCE(sess->slots_empty))
		return false;

	spin_lock(&sess->slot_lock);
	lost = sess->slots_empty & BIT(slot);
	if (lost)
		sess->slots_lost |= BIT(slot);
	spin_unlock(&sess->slot_lock);
	if (!lost)
		return false;

	/*
	 * A codec without offsets has claimed the timestamp of this picture just
	 * now, see amvdec_claim_ts(): it is the last one claimed.  Those before
	 * it are of pictures that wait for their buffer.
	 * With offsets an entry that no picture matches goes away by itself.
	 */
	if (offset == (u32)-1) {
		spin_lock_irqsave(&sess->ts_spinlock, flags);
		list_for_each_entry(ts, &sess->timestamps, list) {
			if (!ts->claimed)
				break;
			own = ts;
		}
		if (own) {
			list_del(&own->list);
			kfree(own);
		}
		spin_unlock_irqrestore(&sess->ts_spinlock, flags);
	}

	/* the client sees the gap in the sequence numbers */
	sess->sequence_cap++;
	if (!sess->pictures_lost++)
		dev_warn(sess->core->dev,
			 "picture lost: decoded into slot %u, which has no CAPTURE buffer\n",
			 slot);

	atomic_dec_if_positive(&sess->esparser_queued_bufs);
	wake_up(&sess->esparser_queue_done_wq);
	schedule_work(&sess->esparser_queue_work);

	return true;
}
EXPORT_SYMBOL_GPL(amvdec_slot_lost);

int amvdec_set_canvases(struct amvdec_session *sess,
			u32 reg_base[], u32 reg_num[])
{
	struct v4l2_m2m_buffer *buf;
	u32 pixfmt = sess->pixfmt_cap;
	u32 width = amvdec_buf_width(sess);
	u32 height = amvdec_buf_height(sess);
	u32 reg_cur;
	u32 reg_num_cur = 0;
	u32 reg_base_cur = 0;
	int i = 0;
	int ret;

	v4l2_m2m_for_each_dst_buf(sess->m2m_ctx, buf) {
		if (!reg_base[reg_base_cur])
			return -EINVAL;

		reg_cur = reg_base[reg_base_cur] + reg_num_cur * 4;

		switch (pixfmt) {
		case V4L2_PIX_FMT_NV12:
			ret = set_canvas_nv12(sess, &buf->vb.vb2_buf, width,
					      height, reg_cur, false);
			if (ret == -EAGAIN)
				continue;
			if (ret)
				return ret;
			break;
		case V4L2_PIX_FMT_NV21:
			ret = set_canvas_nv12(sess, &buf->vb.vb2_buf, width,
					      height, reg_cur, true);
			if (ret == -EAGAIN)
				continue;
			if (ret)
				return ret;
			break;
		case V4L2_PIX_FMT_NV12M:
			ret = set_canvas_nv12m(sess, &buf->vb.vb2_buf, width,
					       height, reg_cur, false);
			if (ret == -EAGAIN)
				continue;
			if (ret)
				return ret;
			break;
		case V4L2_PIX_FMT_NV21M:
			ret = set_canvas_nv12m(sess, &buf->vb.vb2_buf, width,
					       height, reg_cur, true);
			if (ret == -EAGAIN)
				continue;
			if (ret)
				return ret;
			break;
		case V4L2_PIX_FMT_YUV420M:
			ret = set_canvas_yuv420m(sess, &buf->vb.vb2_buf, width,
						 height, reg_cur);
			if (ret == -EAGAIN)
				continue;
			if (ret)
				return ret;
			break;
		default:
			dev_err(sess->core->dev, "Unsupported pixfmt %08X\n",
				pixfmt);
			return -EINVAL;
		}

		reg_num_cur++;
		if (reg_num_cur >= reg_num[reg_base_cur]) {
			reg_base_cur++;
			reg_num_cur = 0;
		}

		sess->fw_idx_to_vb2_idx[i++] = buf->vb.vb2_buf.index;
	}

	/*
	 * Stateless (P4.9): a Request-API client (gst v4l2slmpeg2dec) QBUFs its
	 * CAPTURE buffers incrementally (1/frame), so the loop above -- which only
	 * sees QUEUED buffers -- may have bound just buffer 0 at the deferred
	 * start. The remaining buffers then have no canvas + no fw_idx_to_vb2_idx
	 * entry, so pre_queue's lookup misses them (fw_found=0), MREG_BUFFERIN
	 * re-hands buffer 0 (the reference) and P-frames stall (P4.8). All
	 * CREATE_BUFS-allocated buffers exist before STREAMON, so bind a canvas +
	 * mapping for every allocated buffer not already covered. Stateful is
	 * untouched (all its DPB buffers are queued at start).
	 */
	if (amvdec_is_stateless(sess)) {
		struct vb2_queue *cap_q =
			v4l2_m2m_get_vq(sess->m2m_ctx,
					V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
		unsigned int idx, nbufs = cap_q ? vb2_get_num_buffers(cap_q) : 0;

		for (idx = 0; idx < nbufs; idx++) {
			struct vb2_buffer *vb = vb2_get_buffer(cap_q, idx);
			bool mapped = false;
			int k;

			if (!vb)
				continue;
			for (k = 0; k < i; k++)
				if (sess->fw_idx_to_vb2_idx[k] == vb->index) {
					mapped = true;
					break;
				}
			if (mapped)
				continue;
			if (i >= (int)ARRAY_SIZE(sess->fw_idx_to_vb2_idx))
				break;
			if (!reg_base[reg_base_cur])
				return -EINVAL;
			reg_cur = reg_base[reg_base_cur] + reg_num_cur * 4;

			switch (pixfmt) {
			case V4L2_PIX_FMT_NV12:
				ret = set_canvas_nv12(sess, vb, width, height,
						      reg_cur, false);
				break;
			case V4L2_PIX_FMT_NV21:
				ret = set_canvas_nv12(sess, vb, width, height,
						      reg_cur, true);
				break;
			case V4L2_PIX_FMT_NV12M:
				ret = set_canvas_nv12m(sess, vb, width, height,
						       reg_cur, false);
				break;
			case V4L2_PIX_FMT_NV21M:
				ret = set_canvas_nv12m(sess, vb, width, height,
						       reg_cur, true);
				break;
			case V4L2_PIX_FMT_YUV420M:
				ret = set_canvas_yuv420m(sess, vb, width, height,
							 reg_cur);
				break;
			default:
				return -EINVAL;
			}
			if (ret == -EAGAIN)
				continue;
			if (ret)
				return ret;

			reg_num_cur++;
			if (reg_num_cur >= reg_num[reg_base_cur]) {
				reg_base_cur++;
				reg_num_cur = 0;
			}

			sess->fw_idx_to_vb2_idx[i++] = vb->index;
		}
		sess->num_dst_bufs = i;
	}

	sess->num_fw_bufs = i;
	if (sess->fmt_out->slots_min_capture && !amvdec_is_stateless(sess)) {
		ret = set_empty_slots(sess, i, reg_base, reg_num);
		if (ret)
			return ret;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(amvdec_set_canvases);

int amvdec_fw_buf_idx(struct amvdec_core *core, u32 vb2_idx)
{
	struct amvdec_session *sess = READ_ONCE(core->cur_sess);
	u32 i;

	/* the driver's unbind clears it before it stops the recycle thread */
	if (!sess)
		return -ENOENT;

	for (i = 0; i < sess->num_fw_bufs; i++)
		if (sess->fw_idx_to_vb2_idx[i] == vb2_idx)
			return i;

	return -ENOENT;
}
EXPORT_SYMBOL_GPL(amvdec_fw_buf_idx);

/*
 * Take the two canvases of a CAPTURE buffer, freed with the session's others.
 * @canvas is V << 16 | U << 8 | Y; amvdec_move_dst_canvas() points them.
 */
int amvdec_alloc_dst_canvas(struct amvdec_session *sess, u32 *canvas)
{
	u8 y_id, uv_id;
	int ret;

	ret = canvas_alloc(sess, &y_id);
	if (ret)
		return ret;
	ret = canvas_alloc(sess, &uv_id);
	if (ret)
		return ret;

	*canvas = (uv_id << 16) | (uv_id << 8) | y_id;
	return 0;
}
EXPORT_SYMBOL_GPL(amvdec_alloc_dst_canvas);

/*
 * Where the engine finds luma and chroma of a CAPTURE buffer.  In one plane,
 * or in two planes that a client imported from one dma-buf at one offset,
 * chroma follows @luma_size bytes of luma.
 */
void amvdec_nv12_addr(struct vb2_buffer *vb, u32 luma_size,
		      dma_addr_t *y, dma_addr_t *uv)
{
	*y = vb2_dma_contig_plane_dma_addr(vb, 0) + vb->planes[0].data_offset;
	*uv = *y;
	if (vb->num_planes > 1)
		*uv = vb2_dma_contig_plane_dma_addr(vb, 1) +
		      vb->planes[1].data_offset;
	if (*uv == *y)
		*uv = *y + luma_size;
}
EXPORT_SYMBOL_GPL(amvdec_nv12_addr);

/*
 * Point the canvases of a bound CAPTURE buffer at the memory it has now: a
 * client may queue another dma-buf under the same index.  @canvas is the
 * V << 16 | U << 8 | Y word of the buffer's canvas register.  NV12 and NV21.
 */
void amvdec_move_dst_canvas(struct amvdec_session *sess, struct vb2_buffer *vb,
			    u32 canvas)
{
	struct amvdec_core *core = sess->core;
	u32 width = amvdec_buf_width(sess);
	u32 height = amvdec_buf_height(sess);
	bool swap_uv = sess->pixfmt_cap == V4L2_PIX_FMT_NV21 ||
		       sess->pixfmt_cap == V4L2_PIX_FMT_NV21M;
	u8 y_id = canvas & 0xff, uv_id = (canvas >> 8) & 0xff;
	dma_addr_t y, uv;

	amvdec_nv12_addr(vb, width * height, &y, &uv);
	meson_canvas_config(core->canvas, y_id, y, width, height,
			    MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
			    canvas_endian(core));
	canvas_blk32_write(core, y_id, MESON_CANVAS_BLKMODE_LINEAR);
	meson_canvas_config(core->canvas, uv_id, uv, width, height / 2,
			    MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
			    swap_uv ? canvas_endian_uv_swap(core) :
				      canvas_endian(core));
	canvas_blk32_write(core, uv_id, MESON_CANVAS_BLKMODE_LINEAR);
}
EXPORT_SYMBOL_GPL(amvdec_move_dst_canvas);

int amvdec_add_ts(struct amvdec_session *sess, u64 ts,
		  struct v4l2_timecode tc, u32 offset, u32 vbuf_flags,
		  bool in_order)
{
	struct amvdec_timestamp *new_ts;
	unsigned long flags;

	new_ts = kzalloc_obj(*new_ts);
	if (!new_ts)
		return -ENOMEM;

	new_ts->ts = ts;
	new_ts->tc = tc;
	new_ts->offset = offset;
	new_ts->flags = vbuf_flags;
	new_ts->in_order = in_order;

	spin_lock_irqsave(&sess->ts_spinlock, flags);
	list_add_tail(&new_ts->list, &sess->timestamps);
	/* several pictures of one buffer have the same one */
	if (ts > sess->last_ts_added)
		sess->ts_step = ts - sess->last_ts_added;
	sess->last_ts_added = ts;
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(amvdec_add_ts);

void amvdec_remove_ts(struct amvdec_session *sess, u64 ts)
{
	struct amvdec_timestamp *tmp;
	unsigned long flags;

	spin_lock_irqsave(&sess->ts_spinlock, flags);
	list_for_each_entry(tmp, &sess->timestamps, list) {
		if (tmp->ts == ts) {
			list_del(&tmp->list);
			kfree(tmp);
			goto unlock;
		}
	}
	dev_warn(sess->core->dev_dec,
		 "Couldn't remove buffer with timestamp %llu from list\n", ts);

unlock:
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);
}
EXPORT_SYMBOL_GPL(amvdec_remove_ts);

bool amvdec_claim_ts(struct amvdec_session *sess, bool b_picture)
{
	struct amvdec_timestamp *ref;
	unsigned long flags;
	bool found = false;

	spin_lock_irqsave(&sess->ts_spinlock, flags);
	list_for_each_entry(ref, &sess->timestamps, list) {
		struct amvdec_timestamp *own = ref;

		if (ref->claimed)
			continue;

		if (b_picture && !ref->in_order &&
		    !list_is_last(&ref->list, &sess->timestamps)) {
			own = list_next_entry(ref, list);
			list_move_tail(&own->list, &ref->list);
		}
		own->claimed = true;
		found = true;
		break;
	}
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);

	return found;
}
EXPORT_SYMBOL_GPL(amvdec_claim_ts);

/*
 * amvdec_drop_stale_ts() - at an EOS drain, drop the timestamp records no
 * picture can still claim, and return how many remain.
 *
 * Every picture still to come out of a drained stream displays after the
 * last one delivered, so a record at or before sess->last_ts_done belongs to
 * an input that produced no picture of its own -- a codec-config buffer
 * (Android v4l2_codec2 sends SPS/PPS as bitstream 0, timestamp 0).  Left in
 * the FIFO, it is what a picture delivered without a bitstream offset is
 * stamped with.  Safe from atomic context.
 */
int amvdec_drop_stale_ts(struct amvdec_session *sess)
{
	struct amvdec_timestamp *tmp, *n;
	unsigned long flags;
	int left = 0;

	spin_lock_irqsave(&sess->ts_spinlock, flags);
	list_for_each_entry_safe(tmp, n, &sess->timestamps, list) {
		if (tmp->ts <= sess->last_ts_done) {
			list_del(&tmp->list);
			kfree(tmp);
		} else {
			left++;
		}
	}
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);
	return left;
}
EXPORT_SYMBOL_GPL(amvdec_drop_stale_ts);

static void dst_buf_done(struct amvdec_session *sess,
			 struct vb2_v4l2_buffer *vbuf,
			 u32 field, u64 timestamp,
			 struct v4l2_timecode timecode, u32 flags)
{
	struct device *dev = sess->core->dev_dec;
	u32 output_size = amvdec_get_output_size(sess);

	if (sess->fmt_out && sess->fmt_out->pixfmt != V4L2_PIX_FMT_MJPEG)
		twod_decoder_report_job(sess->core->twod_dec_reg);

	switch (sess->pixfmt_cap) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
		vb2_set_plane_payload(&vbuf->vb2_buf, 0,
				      output_size + output_size / 2);
		break;
	case V4L2_PIX_FMT_NV12M:
	case V4L2_PIX_FMT_NV21M:
		/* an import may be smaller than the rounded size */
		vb2_set_plane_payload(&vbuf->vb2_buf, 0,
				      min_t(unsigned long, output_size,
					    vb2_plane_size(&vbuf->vb2_buf, 0)));
		vb2_set_plane_payload(&vbuf->vb2_buf, 1,
				      min_t(unsigned long, output_size / 2,
					    vb2_plane_size(&vbuf->vb2_buf, 1)));
		break;
	case V4L2_PIX_FMT_YUV420M:
		vb2_set_plane_payload(&vbuf->vb2_buf, 0, output_size);
		vb2_set_plane_payload(&vbuf->vb2_buf, 1, output_size / 4);
		vb2_set_plane_payload(&vbuf->vb2_buf, 2, output_size / 4);
		break;
	case V4L2_PIX_FMT_MESON_FBC08_SCATTER:
		vb2_set_plane_payload(&vbuf->vb2_buf, 0,
				      amvdec_am21c_size(sess->width,
							sess->height, false));
		break;
	case V4L2_PIX_FMT_MESON_FBC10_SCATTER:
		vb2_set_plane_payload(&vbuf->vb2_buf, 0,
				      amvdec_am21c_size(sess->width,
							sess->height, true));
		break;
	}

	vbuf->vb2_buf.timestamp = timestamp;
	vbuf->sequence = sess->sequence_cap++;
	vbuf->flags = flags;
	vbuf->timecode = timecode;

	/*
	 * Mark LAST for show frames drained during a source change, before
	 * the client restarts CAPTURE. Once vdec_start_streaming() has
	 * claimed the resume (sess->resumed), status stays NEEDS_RESUME
	 * until codec_ops->resume() returns, yet a frame finished in that
	 * window is the first of the new sequence. Marking it LAST makes the
	 * client stop dequeuing and the capture pool drains (KI-183).
	 */
	if (READ_ONCE(sess->status) == STATUS_NEEDS_RESUME &&
	    !atomic_read(&sess->resumed)) {
		vbuf->flags |= V4L2_BUF_FLAG_LAST;
		sess->sequence_cap = 0;
	}

	dev_dbg(dev, "Buffer %u done, ts = %llu, flags = %08X\n",
		vbuf->vb2_buf.index, timestamp, flags);
	vbuf->field = field;
	v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_DONE);

	/* Universal per-frame decoded count (every codec passes through here)
	 * -- exposed via the irq_counters debugfs as a backpressure-free
	 * frame counter. */
	atomic_inc(&sess->core->debugfs.irq.frames_done);

	/* Buffer done probably means the vififo got freed */
	schedule_work(&sess->esparser_queue_work);
}

void amvdec_dst_buf_done(struct amvdec_session *sess,
			 struct vb2_v4l2_buffer *vbuf, u32 field)
{
	struct device *dev = sess->core->dev_dec;
	struct amvdec_timestamp *tmp;
	struct list_head *timestamps = &sess->timestamps;
	struct v4l2_timecode timecode;
	u64 timestamp;
	u32 vbuf_flags;
	unsigned long flags;

	spin_lock_irqsave(&sess->ts_spinlock, flags);
	if (list_empty(timestamps)) {
		dev_err(dev, "Buffer %u done but list is empty\n",
			vbuf->vb2_buf.index);

		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		spin_unlock_irqrestore(&sess->ts_spinlock, flags);
		return;
	}

	tmp = list_first_entry(timestamps, struct amvdec_timestamp, list);
	timestamp = tmp->ts;
	timecode = tmp->tc;
	vbuf_flags = tmp->flags;
	list_del(&tmp->list);
	kfree(tmp);
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);

	dst_buf_done(sess, vbuf, field, timestamp, timecode, vbuf_flags);
	atomic_dec(&sess->esparser_queued_bufs);
	wake_up(&sess->esparser_queue_done_wq);
}
EXPORT_SYMBOL_GPL(amvdec_dst_buf_done);

void amvdec_dst_buf_done_ts(struct amvdec_session *sess,
			    struct vb2_v4l2_buffer *vbuf, u32 field,
			    u64 timestamp, struct v4l2_timecode timecode,
			    u32 flags)
{
	dst_buf_done(sess, vbuf, field, timestamp, timecode, flags);
}
EXPORT_SYMBOL_GPL(amvdec_dst_buf_done_ts);

void amvdec_dst_buf_done_offset(struct amvdec_session *sess,
				struct vb2_v4l2_buffer *vbuf,
				u32 offset, u32 field, bool allow_drop)
{
	struct device *dev = sess->core->dev_dec;
	struct amvdec_timestamp *match = NULL;
	struct amvdec_timestamp *tmp, *n;
	struct v4l2_timecode timecode = { 0 };
	u64 timestamp = 0;
	u32 vbuf_flags = 0;
	unsigned long flags;
	bool clean_match = false;

	spin_lock_irqsave(&sess->ts_spinlock, flags);

	/* Look for our vififo offset to get the corresponding timestamp. */
	list_for_each_entry_safe(tmp, n, &sess->timestamps, list) {
		if (tmp->offset > offset) {
			/*
			 * Delete any record that remained unused for 32 match
			 * checks
			 */
			if (tmp->used_count++ >= 32) {
				list_del(&tmp->list);
				kfree(tmp);
			}
			break;
		}

		match = tmp;
	}
	if (match)
		clean_match = true;

	if (!match && sess->wrap_count > 0) {
		/*
		 * VIFIFO wrap-around: esparser tracks offsets as logical
		 * monotonic values (raw_offset + wrap_count * vififo_size),
		 * but MREG_FRAME_OFFSET reports the raw ring-buffer position.
		 * Convert the raw offset to logical and retry the match.
		 */
		u32 logical = offset + sess->wrap_count * sess->vififo_size;

		list_for_each_entry_safe(tmp, n, &sess->timestamps, list) {
			if (tmp->offset > logical)
				break;
			match = tmp;
		}

		if (match) {
			clean_match = true;
			dev_dbg(dev,
				"Buffer %u: matched after wrap adjust (%08X -> %08X)\n",
				vbuf->vb2_buf.index, offset, logical);
		}
	}

	if (!match) {
		dev_dbg(dev, "Buffer %u done but can't match offset (%08X)\n",
			vbuf->vb2_buf.index, offset);
		/*
		 * Last resort: fall back to FIFO order (oldest entry).
		 * MREG_FRAME_OFFSET reports the VLD read pointer which can
		 * lag the esparser write pointer stored in the timestamp list,
		 * especially at low bitrates.  The FIFO fallback preserves
		 * approximate PTS ordering when offset matching fails.
		 *
		 * The monotonic clamp below prevents backwards-PTS drops
		 * even if the fallback cascade assigns entries out of order.
		 */
		if (!list_empty(&sess->timestamps)) {
			match = list_first_entry(&sess->timestamps,
						 struct amvdec_timestamp, list);
		} else {
			/*
			 * Timestamp list exhausted.  Synthesize a monotonically
			 * increasing timestamp so userspace does not discard
			 * this frame as out-of-order (PTS=0 drop).
			 */
			dev_dbg(dev,
				"Buffer %u: ts list empty at offset %08X, using synthetic ts (last=%llu)\n",
				vbuf->vb2_buf.index, offset, sess->last_ts_done);
			timestamp = sess->last_ts_done + 1;
		}
	}

	if (match && clean_match) {
		/*
		 * A client may split one picture over several OUTPUT buffers
		 * with the same timestamp: gst's mpegvideoparse sends the
		 * MPEG-2 sequence header as a 34-byte buffer of its own, stamped
		 * like the first picture.  The picture matches the entry of the
		 * buffer that holds its start code, and the header's entry,
		 * earlier in the list with the same timestamp, would stay
		 * behind; a later picture reporting a low offset then takes it
		 * and its own timestamp is never used, and a client that pairs
		 * output to input by timestamp drops a picture (KI-190).  Drop
		 * those earlier same-timestamp entries with the match.  Only the
		 * offset path does this: a codec that takes entries in queue
		 * order (amvdec_dst_buf_done()) needs one entry per buffer,
		 * whatever the timestamps.
		 */
		list_for_each_entry_safe(tmp, n, &sess->timestamps, list) {
			if (tmp == match)
				break;
			if (tmp->ts == match->ts && !tmp->replayed) {
				list_del(&tmp->list);
				kfree(tmp);
			}
		}
	}

	if (match) {
		timestamp = match->ts;
		timecode = match->tc;
		vbuf_flags = match->flags;
		list_del(&match->list);
		kfree(match);
	}
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);

	/*
	 * Clamp to monotonically increasing PTS *only* for the heuristic
	 * FIFO-fallback / synthetic paths.  A clean offset match already
	 * carries the frame's true PTS; for B-frame (display-reordered)
	 * streams the firmware emits in decode order, so those true PTS are
	 * legitimately non-monotonic and userspace (GstVideoDecoder / ffmpeg)
	 * reorders them by PTS.  Clamping a clean match forced reordered
	 * frames to near-duplicate PTS (last_ts_done+1), which userspace then
	 * dropped as unmatched -- the B-frame frame-delivery deficit (~50/90
	 * vs the firmware's full 90 frames_done).  So clamp only when the PTS
	 * came from the fallback, where a backwards value is a heuristic
	 * artifact rather than real frame order.
	 */
	if (!clean_match && timestamp < sess->last_ts_done + 1)
		timestamp = sess->last_ts_done + 1;
	/*
	 * Track the high-water mark, not the last value: a clean match may be
	 * legitimately backwards (decode-order B-frame), and the fallback
	 * clamp baseline must stay at the max PTS seen so it never rewinds.
	 */
	if (timestamp > sess->last_ts_done)
		sess->last_ts_done = timestamp;

	dst_buf_done(sess, vbuf, field, timestamp, timecode, vbuf_flags);
	/*
	 * Decrement whether or not offset matched: the firmware produced a
	 * frame, consuming one queued source slot, regardless of whether we
	 * found a matching timestamp.  Without this, an offset mismatch on
	 * the last frame leaves esparser_queued_bufs stuck at 1, causing
	 * drain_work to time out after 5 seconds before signalling EOS.
	 */
	atomic_dec_if_positive(&sess->esparser_queued_bufs);
	wake_up(&sess->esparser_queue_done_wq);
}
EXPORT_SYMBOL_GPL(amvdec_dst_buf_done_offset);

/*
 * A picture of input that is decoded again, see struct amvdec_es_replay: the
 * client has it already.  Its slot goes back to the firmware, and a CAPTURE
 * buffer behind it stays queued.
 */
static bool amvdec_drop_replayed(struct amvdec_session *sess, u32 slot,
				 u32 offset)
{
	struct amvdec_timestamp *ts, *own = NULL;
	unsigned long flags;
	bool left = false;

	/* a capture restart counts its pictures, these among them */
	if (!READ_ONCE(sess->replaying) || atomic_read(&sess->dst_drop))
		return false;

	spin_lock_irqsave(&sess->ts_spinlock, flags);
	list_for_each_entry(ts, &sess->timestamps, list) {
		/* without offsets it is the last one claimed, as above */
		if (offset == (u32)-1 ? ts->claimed : ts->offset <= offset)
			own = ts;
		left |= ts->replayed;
	}
	if (own && !own->replayed)
		own = NULL;
	if (own) {
		list_del(&own->list);
		kfree(own);
	}
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);

	if (!own) {
		/* the feed lists new input only behind all of the old */
		if (!left && list_empty(&sess->replay.units))
			WRITE_ONCE(sess->replaying, false);
		return false;
	}

	sess->replay_dropped++;
	set_bit(slot, sess->slots_drop);
	wake_up(&sess->recycle_wq);

	atomic_dec_if_positive(&sess->esparser_queued_bufs);
	wake_up(&sess->esparser_queue_done_wq);
	schedule_work(&sess->esparser_queue_work);

	return true;
}

void amvdec_dst_buf_done_idx(struct amvdec_session *sess,
			     u32 buf_idx, u32 offset, u32 field)
{
	struct vb2_v4l2_buffer *vbuf = NULL;

	if (amvdec_slot_lost(sess, buf_idx, offset))
		return;
	if (amvdec_drop_replayed(sess, buf_idx, offset))
		return;

	/*
	 * With spares a picture may wait for a buffer while the next ones have
	 * theirs. Then only amvdec_flush_pending_frames() delivers, in order.
	 */
	if (!READ_ONCE(sess->num_spares))
		vbuf = v4l2_m2m_dst_buf_remove_by_idx(sess->m2m_ctx,
						      sess->fw_idx_to_vb2_idx[buf_idx]);

	if (!vbuf) {
		/* Buffer is still in userspace -- defer delivery until
		 * it's re-queued.  The recycle thread will retry.
		 *
		 * This path is critical during H.264 drain: the EOS
		 * sequence flushes up to 16 reference frames from the
		 * DPB in a single ISR burst, but capture buffers are
		 * still in userspace being DQBUFed.  Without deferral,
		 * those frames are silently dropped (observed: 16/90
		 * frames delivered for 720p refs=16 bf=16 gop=300).
		 *
		 * Safe during teardown too: vdec_poweroff() halts the
		 * firmware (MPSR=0) before stopping the recycle thread,
		 * so no ISRs fire after halt.  Any frames deferred
		 * before halt are cleaned up by vdec_reset_pending_frames()
		 * in stop_streaming.
		 */
		struct amvdec_pending_frame *pf;
		unsigned long flags;

		pf = kmalloc(sizeof(*pf), GFP_ATOMIC);
		if (pf) {
			pf->buf_idx = buf_idx;
			pf->offset = offset;
			pf->field = field;
			/*
			 * irqsave: this path runs from the codec stall timer
			 * (softirq, e.g. the H.264 KI-091 harvest) as well as
			 * from threads, so a plain spin_lock here could spin on
			 * a lock its own CPU's interrupted thread holds (KI-170).
			 */
			spin_lock_irqsave(&sess->pending_frames_lock, flags);
			list_add_tail(&pf->list, &sess->pending_frames);
			spin_unlock_irqrestore(&sess->pending_frames_lock, flags);
			if (READ_ONCE(sess->num_spares)) {
				WRITE_ONCE(sess->flush_kick, true);
				wake_up(&sess->recycle_wq);
			}
			wake_up_interruptible(&sess->recycle_wq);
			dev_dbg(sess->core->dev_dec,
				"Buffer %u deferred (in userspace)\n",
				buf_idx);
		} else if (READ_ONCE(sess->num_spares)) {
			/* every picture comes this way: do not lose one */
			dev_err(sess->core->dev,
				"no memory to deliver a picture, aborting\n");
			amvdec_abort(sess);
		}
		return;
	}

	set_bit(buf_idx, sess->slots_out);

	/*
	 * An H.264 capture restart (vdec_h264_restart_decode) decodes again
	 * the input whose first frames the client already has: hand the
	 * buffer back to the decoder instead.  Their timestamps were used
	 * at the first delivery, so none is taken here.
	 */
	if (atomic_add_unless(&sess->dst_drop, -1, 0)) {
		dev_dbg(sess->core->dev_dec,
			"Buffer %u: frame already delivered before the restart\n",
			vbuf->vb2_buf.index);
		v4l2_m2m_buf_queue(sess->m2m_ctx, vbuf);
		set_bit(vbuf->vb2_buf.index, sess->drop_recycle);
		wake_up(&sess->recycle_wq);
		return;
	}

	/* before the client can give it back */
	set_bit(vbuf->vb2_buf.index, sess->pic_out);
	if (offset != -1)
		amvdec_dst_buf_done_offset(sess, vbuf, offset, field, true);
	else
		amvdec_dst_buf_done(sess, vbuf, field);
	sess->dst_delivered++;
}
EXPORT_SYMBOL_GPL(amvdec_dst_buf_done_idx);

/*
 * A client buffer for the picture in the spare behind @slot, or NULL while the
 * client has given none back that is without a slot. The recycle thread only:
 * it keeps slotless, and looks buffers up in the table that changes here.
 */
static struct vb2_v4l2_buffer *amvdec_spare_deliver(struct amvdec_session *sess,
						    u32 slot)
{
	struct vb2_v4l2_buffer *vbuf;
	u32 i;
	int ret;

	for_each_set_bit(i, sess->slotless, VB2_MAX_FRAME) {
		clear_bit(i, sess->slotless);
		/* it was in time for a slot after all */
		if (amvdec_fw_buf_idx(sess->core, i) >= 0)
			continue;
		/* gone if it carried LAST or CAPTURE was stopped */
		vbuf = v4l2_m2m_dst_buf_remove_by_idx(sess->m2m_ctx, i);
		if (!vbuf)
			continue;

		ret = spare_to_client(sess, slot, &vbuf->vb2_buf);
		if (!ret)
			return vbuf;

		dev_err(sess->core->dev,
			"no copy to CAPTURE buffer %u (%d), aborting\n",
			i, ret);
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		amvdec_abort(sess);
		return NULL;
	}

	return NULL;
}

/*
 * amvdec_flush_pending_frames() of a session with spares: strictly in order.
 * A picture leaves the list after its buffer is done, so an empty list means
 * that all of them are delivered. pending_flush_lock held.
 */
static bool amvdec_flush_in_order(struct amvdec_session *sess)
{
	struct amvdec_pending_frame *pf;
	struct vb2_v4l2_buffer *vbuf;
	unsigned long flags;
	u32 vb2_idx;

	for (;;) {
		spin_lock_irqsave(&sess->pending_frames_lock, flags);
		pf = list_first_entry_or_null(&sess->pending_frames,
					      struct amvdec_pending_frame, list);
		spin_unlock_irqrestore(&sess->pending_frames_lock, flags);
		if (!pf)
			return true;

		vb2_idx = sess->fw_idx_to_vb2_idx[pf->buf_idx];
		if (vb2_idx != AMVDEC_SLOT_SPARE) {
			vbuf = v4l2_m2m_dst_buf_remove_by_idx(sess->m2m_ctx,
							      vb2_idx);
		} else if (current == sess->recycle_thread) {
			vbuf = amvdec_spare_deliver(sess, pf->buf_idx);
		} else {
			WRITE_ONCE(sess->flush_kick, true);
			wake_up(&sess->recycle_wq);
			return false;
		}
		if (!vbuf)
			return false;

		/* before the client can give it back */
		set_bit(pf->buf_idx, sess->slots_out);
		if (pf->offset != -1)
			amvdec_dst_buf_done_offset(sess, vbuf, pf->offset,
						   pf->field, true);
		else
			amvdec_dst_buf_done(sess, vbuf, pf->field);

		spin_lock_irqsave(&sess->pending_frames_lock, flags);
		list_del(&pf->list);
		spin_unlock_irqrestore(&sess->pending_frames_lock, flags);
		kfree(pf);
	}
}

/*
 * Deliver the frames whose CAPTURE buffer was in userspace when the firmware
 * reported them.  Returns true when none is left waiting.  May sleep: a frame
 * another caller has taken off the list is not delivered yet, so callers take
 * turns.
 */
bool amvdec_flush_pending_frames(struct amvdec_session *sess)
{
	struct amvdec_pending_frame *pf, *n;
	struct vb2_v4l2_buffer *vbuf;
	unsigned long flags;
	LIST_HEAD(local);
	bool done;

	mutex_lock(&sess->pending_flush_lock);
	if (sess->num_spares) {
		done = amvdec_flush_in_order(sess);
		mutex_unlock(&sess->pending_flush_lock);
		return done;
	}

	/*
	 * pending_frames_lock is also taken from the codec stall timer
	 * (softirq) via amvdec_dst_buf_done_idx(), so every taker must keep
	 * interrupts off while holding it (KI-170 self-deadlock).
	 */
	spin_lock_irqsave(&sess->pending_frames_lock, flags);
	list_splice_init(&sess->pending_frames, &local);
	spin_unlock_irqrestore(&sess->pending_frames_lock, flags);

	list_for_each_entry_safe(pf, n, &local, list) {
		vbuf = v4l2_m2m_dst_buf_remove_by_idx(sess->m2m_ctx,
			sess->fw_idx_to_vb2_idx[pf->buf_idx]);
		if (vbuf) {
			set_bit(pf->buf_idx, sess->slots_out);
			dev_dbg(sess->core->dev_dec,
				"FLUSH-DELIVER pending buf_idx %u vb2 %u\n",
				pf->buf_idx, sess->fw_idx_to_vb2_idx[pf->buf_idx]);
			set_bit(vbuf->vb2_buf.index, sess->pic_out);
			if (pf->offset != -1)
				amvdec_dst_buf_done_offset(sess, vbuf,
					pf->offset, pf->field, true);
			else
				amvdec_dst_buf_done(sess, vbuf, pf->field);
			list_del(&pf->list);
			kfree(pf);
		} else {
			/* Still not available -- put back */
			spin_lock_irqsave(&sess->pending_frames_lock, flags);
			list_move_tail(&pf->list, &sess->pending_frames);
			spin_unlock_irqrestore(&sess->pending_frames_lock, flags);
		}
	}

	spin_lock_irqsave(&sess->pending_frames_lock, flags);
	done = list_empty(&sess->pending_frames);
	spin_unlock_irqrestore(&sess->pending_frames_lock, flags);
	mutex_unlock(&sess->pending_flush_lock);

	return done;
}
EXPORT_SYMBOL_GPL(amvdec_flush_pending_frames);

/* No finished CAPTURE buffer is waiting for the client's DQBUF. */
bool amvdec_cap_collected(struct amvdec_session *sess)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	unsigned long flags;
	bool empty;

	spin_lock_irqsave(&q->done_lock, flags);
	empty = list_empty(&q->done_list);
	spin_unlock_irqrestore(&q->done_lock, flags);

	return empty;
}
EXPORT_SYMBOL_GPL(amvdec_cap_collected);

/*
 * The client has a CAPTURE buffer, dequeued or ready to be, and the driver has
 * none left to hand to the firmware.  When all of them are in the driver, only
 * the driver can free one.
 */
bool amvdec_client_holds_buf(struct amvdec_session *sess)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(sess->m2m_ctx);

	return atomic_read(&q->owned_by_drv_count) < vb2_get_num_buffers(q) &&
	       list_empty(&sess->bufs_recycle) &&
	       bitmap_empty(sess->drop_recycle, VB2_MAX_FRAME) &&
	       bitmap_empty(sess->slots_drop, 32);
}
EXPORT_SYMBOL_GPL(amvdec_client_holds_buf);

/*
 * Nothing more reaches the engine before the client acts: it has queued no
 * input, or the feed holds the input back for want of CAPTURE buffers, which
 * the client has.
 */
bool amvdec_no_more_input(struct amvdec_session *sess)
{
	return !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx) ||
	       amvdec_client_holds_buf(sess);
}
EXPORT_SYMBOL_GPL(amvdec_no_more_input);

/* Is input left to feed, not counting what was queued after a stop command? */
bool amvdec_input_before_stop(struct amvdec_session *sess)
{
	int left = atomic_read(&sess->stop_src);

	return left < 0 ? v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx) : left;
}
EXPORT_SYMBOL_GPL(amvdec_input_before_stop);

/*
 * Input from before the stop command still waits for the feed, which has not
 * counted it in esparser_queued_bufs: a count of zero is not the end of a drain
 * then.  For a codec with an eos_sequence().  At a stop or close, no.
 *
 * The feed counts first and clears eos_pending last: ask here, then read the
 * count.
 */
bool amvdec_drain_feeding(struct amvdec_session *sess)
{
	bool feeding = READ_ONCE(sess->eos_pending);

	/* pairs with esparser_queue_all_src() */
	smp_rmb();
	return feeding && !READ_ONCE(sess->aborted) &&
	       !READ_ONCE(sess->drain_cancel);
}
EXPORT_SYMBOL_GPL(amvdec_drain_feeding);

/*
 * Take sess->lock in a work or an interrupt thread that a stop waits for.  The
 * stop holds the lock while it waits, so none of them may wait for the lock in
 * turn: they give up when a stop is running.  False: the lock is not taken, and
 * nothing of the session may be touched.
 *
 * Not for the calls of a client, which wait for the end of the stop.
 */
bool amvdec_lock_unless_stopping(struct amvdec_session *sess)
{
	while (!mutex_trylock(&sess->lock)) {
		if (READ_ONCE(sess->stopping))
			return false;
		usleep_range(50, 100);
	}

	/* an unbind leaves the mark set when it gives the lock back */
	if (READ_ONCE(sess->stopping)) {
		mutex_unlock(&sess->lock);
		return false;
	}

	return true;
}
EXPORT_SYMBOL_GPL(amvdec_lock_unless_stopping);

/*
 * For the poll loops of a VDEC_1 codec's drain: the pictures still owed need a
 * CAPTURE buffer that the client holds, so the loop must not give up on them.
 * The firmware waits for it, or the feed does with input left and the VIFIFO
 * has run empty: with input in the VIFIFO a firmware that does not wait has to
 * get on.  Ends when the client gives a buffer back or stops a queue.  False in
 * the drain of a teardown, which finds the engine halted.
 */
bool amvdec_drain_paused(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;

	if (READ_ONCE(sess->aborted) || READ_ONCE(sess->drain_cancel) ||
	    !amvdec_read_dos(sess->core, MPSR))
		return false;

	return codec_ops->waits_for_client(sess) ||
	       (amvdec_read_dos(sess->core, VLD_MEM_VIFIFO_LEVEL) <=
		VDEC_1_VIFIFO_STARVED &&
		amvdec_input_before_stop(sess) &&
		amvdec_client_holds_buf(sess));
}
EXPORT_SYMBOL_GPL(amvdec_drain_paused);

void amvdec_set_par_from_dar(struct amvdec_session *sess,
			     u32 dar_num, u32 dar_den)
{
	u32 div;

	sess->pixelaspect.numerator = sess->height * dar_num;
	sess->pixelaspect.denominator = sess->width * dar_den;
	div = gcd(sess->pixelaspect.numerator, sess->pixelaspect.denominator);
	sess->pixelaspect.numerator /= div;
	sess->pixelaspect.denominator /= div;
}
EXPORT_SYMBOL_GPL(amvdec_set_par_from_dar);

u32 amvdec_max_other_side(const struct amvdec_format *fmt, u32 side)
{
	if (fmt->pixfmt != V4L2_PIX_FMT_VP9 && fmt->pixfmt != V4L2_PIX_FMT_HEVC)
		return U32_MAX;

	return VDEC_HEVC_MAX_BLOCKS / DIV_ROUND_UP(max(side, 1U), 64) * 64;
}

void amvdec_src_change(struct amvdec_session *sess, u32 width,
		       u32 height, u32 dpb_size)
{
	amvdec_src_change_cropped(sess, width, height, width, height, dpb_size);
}
EXPORT_SYMBOL_GPL(amvdec_src_change);

void amvdec_src_change_cropped(struct amvdec_session *sess, u32 width,
			       u32 height, u32 coded_width, u32 coded_height,
			       u32 dpb_size)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION };
	struct vb2_queue *cap_q = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	bool cap_fits, told, same;

	/* Reject bitstream dimensions exceeding platform limits.
	 * Without this, the driver allocates oversized capture buffers
	 * that exhaust CMA and crash the system.
	 */
	if (sess->fmt_out->max_width && width > sess->fmt_out->max_width) {
		dev_err(sess->core->dev,
			"Stream width %u exceeds max %u, aborting\n",
			width, sess->fmt_out->max_width);
		amvdec_abort(sess);
		return;
	}
	if (sess->fmt_out->max_height && height > sess->fmt_out->max_height) {
		dev_err(sess->core->dev,
			"Stream height %u exceeds max %u, aborting\n",
			height, sess->fmt_out->max_height);
		amvdec_abort(sess);
		return;
	}
	if (coded_height > amvdec_max_other_side(sess->fmt_out, coded_width)) {
		dev_err(sess->core->dev,
			"Stream %ux%u has more than %u blocks of 64x64, aborting\n",
			coded_width, coded_height, VDEC_HEVC_MAX_BLOCKS);
		amvdec_abort(sess);
		return;
	}
	if (sess->fmt_out->min_width && width < sess->fmt_out->min_width) {
		dev_err(sess->core->dev,
			"Stream width %u below minimum %u, aborting\n",
			width, sess->fmt_out->min_width);
		amvdec_abort(sess);
		return;
	}

	/*
	 * CMA-budget product clamp for HEVC-engine codecs (HEVC, VP9).
	 * A stream with dimensions within per-dim caps but exceeding the
	 * probe-time CMA budget would call codec_hevc_setup_buffers with
	 * oversized requests, triggering __alloc_pages_noprof WARN + abort
	 * after the BUG print storm.  Abort up front with a clean error.
	 *
	 * PARTIAL: remove once IOMMU / scatter-gather removes the
	 * contiguous-CMA constraint (see cma-opt-sg in the design notes).
	 */
	/* Scatter-gather FBC body removes the contiguous-CMA budget as
	 * the binding constraint; let the allocation itself report failure
	 * (cleaner error path than a pre-emptive abort).
	 */
	if (sess->core->hevc_engine_cma_max_pixels && !codec_hevc_fbc_sg &&
	    (sess->fmt_out->pixfmt == V4L2_PIX_FMT_VP9 ||
	     sess->fmt_out->pixfmt == V4L2_PIX_FMT_HEVC) &&
	    (u64)width * height > sess->core->hevc_engine_cma_max_pixels) {
		dev_err(sess->core->dev,
			"Stream %ux%u (%llu MP) exceeds HEVC-engine CMA budget %llu MP; aborting\n",
			width, height, ((u64)width * height) >> 20,
			sess->core->hevc_engine_cma_max_pixels >> 20);
		amvdec_abort(sess);
		return;
	}

	spin_lock(&sess->size_lock);
	sess->stream_width = coded_width;
	sess->stream_height = coded_height;
	sess->visible_width = width;
	sess->visible_height = height;
	spin_unlock(&sess->size_lock);

	/* the layout of the buffers: what G_FMT(CAPTURE) told the client */
	told = amvdec_buf_width(sess) == ALIGN(coded_width, 64) &&
	       amvdec_buf_height(sess) == ALIGN(coded_height, 32);
	same = told && sess->width == width && sess->height == height;

	v4l2_ctrl_s_ctrl(sess->ctrl_min_buf_capture, dpb_size);

	/*
	 * Every direct-resume path below skips V4L2_EVENT_SOURCE_CHANGE, so
	 * each one also requires the CAPTURE buffers already allocated to FIT
	 * the new resolution, not just to be numerous enough.  A client that
	 * streamed CAPTURE at a placeholder format (Android v4l2_codec2
	 * negotiates 256x144 first) otherwise has a 720p frame staged into a
	 * 256x144 buffer: a write past its last page and an Oops in
	 * codec_hevc_stage_output().  Too-small buffers fall through to
	 * STATUS_NEEDS_RESUME + the event, so the client reallocates first.
	 */
	cap_fits = sess->streamon_cap &&
		   amvdec_cap_bufs_fit(sess, coded_width, coded_height);
	if (sess->streamon_cap && !cap_fits)
		dev_info(sess->core->dev,
			 "Res. %ux%u: capture buffers too small, sending SOURCE_CHANGE (bufs=%u)\n",
			 width, height, sess->num_dst_bufs);

	/* Fast resume: capture is already streaming and resolution unchanged.
	 *
	 * If dpb_size exceeds the allocated buffer count, the firmware can
	 * still decode -- it will manage the DPB with fewer slots, evicting
	 * older references as needed.  Without this path, the driver sets
	 * STATUS_NEEDS_RESUME and sends SRC_CHANGE, but ffmpeg (correctly)
	 * ignores the event since resolution is unchanged, leaving the
	 * decoder permanently stalled with zero output frames.
	 *
	 * Log a warning when clamping so the mismatch is visible in dmesg.
	 *
	 * The first header is held against what the client was told, not
	 * against the size it asked for: a file of 1080 lines is coded with
	 * 1088, and both give buffers of 1088.  A client that started CAPTURE
	 * with those has nothing to change, so it need not answer an event.
	 * Later the visible size is known to the client, and a change of it
	 * alone is a source change (dev-decoder.rst).
	 */
	if (cap_fits && (same || (told && !sess->cap_set_up))) {
		if (dpb_size > sess->num_dst_bufs)
			dev_info(sess->core->dev,
				 "DPB %u exceeds capture bufs %u, resuming with available buffers\n",
				 dpb_size, sess->num_dst_bufs);
		dev_dbg(sess->core->dev,
			"Res. unchanged (%ux%u), fast resume (dpb=%u bufs=%u)\n",
			width, height, dpb_size, sess->num_dst_bufs);
		spin_lock(&sess->size_lock);
		sess->cap_set_up = true;
		sess->width = width;
		sess->height = height;
		sess->coded_width = coded_width;
		sess->coded_height = coded_height;
		spin_unlock(&sess->size_lock);
		sess->fmt_out->codec_ops->resume(sess);
		/*
		 * Nothing else would: the client restarts nothing.  Only from
		 * STATUS_INIT, as a stop may have come first, and a restart of
		 * the H.264 decode sets its own.
		 */
		cmpxchg(&sess->status, STATUS_INIT, STATUS_RUNNING);
		return;
	}

	/*
	 * The same, but too few CAPTURE buffers are queued yet.  vb2 calls
	 * start_streaming() once min_queued_buffers are, so after a seek (both
	 * queues off and on again) streamon_cap can still be 0 here although
	 * CAPTURE is on.  Nothing changed for the client, so no event: it
	 * would restart CAPTURE for it, and the frames decoded meanwhile
	 * would be lost.  Park the decode; start_streaming() resumes it.
	 *
	 * Not for the first header: a size that is the same by chance is the
	 * one the client assumed.  It may wait for the event before it queues
	 * its buffers (Android's Codec2 assumes 256x144 and queues one).
	 */
	if (sess->cap_set_up &&
	    !sess->streamon_cap && vb2_is_streaming(cap_q) &&
	    same && vb2_get_num_buffers(cap_q) >= dpb_size &&
	    amvdec_cap_bufs_fit(sess, coded_width, coded_height)) {
		dev_dbg(sess->core->dev,
			"Res. unchanged (%ux%u), waiting for CAPTURE buffers\n",
			width, height);
		atomic_set(&sess->resumed, 0);
		/* the size first: pairs with vdec_start_streaming() */
		smp_wmb();
		WRITE_ONCE(sess->status, STATUS_NEEDS_RESUME);
		wake_up(&sess->esparser_queue_done_wq);
		/*
		 * Pairs with the barrier in vdec_start_streaming(): it sees
		 * NEEDS_RESUME, or this sees streamon_cap. No event would
		 * make up for a start that missed both.
		 */
		smp_mb();
		if (READ_ONCE(sess->streamon_cap) &&
		    atomic_cmpxchg(&sess->resumed, 0, 1) == 0) {
			sess->fmt_out->codec_ops->resume(sess);
			WRITE_ONCE(sess->status, STATUS_RUNNING);
			/* KI-191: as vdec_start_streaming() does */
			smp_mb();
			if (atomic_xchg(&sess->drain_deferred, 0))
				schedule_work(&sess->drain_work);
		}
		return;
	}

	if (sess->streamon_cap) {
		WRITE_ONCE(sess->cap_restart_owed, true);
		/* before the size: pairs with vdec_vb2_buf_prepare() */
		smp_wmb();
	}

	sess->changed_format = 0;
	spin_lock(&sess->size_lock);
	sess->cap_set_up = true;
	sess->width = width;
	sess->height = height;
	sess->coded_width = coded_width;
	sess->coded_height = coded_height;
	spin_unlock(&sess->size_lock);

	vdec_dbg_log_event(sess->core, VDEC_EVT_SRC_CHANGE, 0,
			   (width << 16) | height);

	/*
	 * Spec: dev-decoder.rst "Dynamic resolution change" -- once the
	 * SOURCE_CHANGE event is raised, a stateful decoder must produce
	 * no CAPTURE buffers until the client has re-initialised the
	 * capture queue (STREAMOFF/REQBUFS/STREAMON).  The previous
	 * "cap already streaming -> direct resume" and
	 * "dpb too large -> clamp and resume" shortcuts decoded straight
	 * into the OLD pool while the client was mid-reinit, emptying it
	 * under the running decoder ("No dst buffer available" after one
	 * frame).  Wait for the client's CAPTURE restart instead:
	 * vdec_start_streaming() picks up STATUS_NEEDS_RESUME and calls
	 * resume() with the freshly (re)queued buffers.
	 */

	/*
	 * Set STATUS_NEEDS_RESUME before the log message and event.
	 * vdec_start_streaming() reads sess->status on STREAMON(CAPTURE)
	 * which can arrive within <1ms of the resolution change event.
	 * If status is still STATUS_INIT when STREAMON runs, the resume
	 * path is skipped and the decoder produces zero output frames.
	 */
	atomic_set(&sess->resumed, 0);
	/* an answer to the change before does not count for this one */
	spin_lock(&sess->change_lock);
	sess->change_sent = false;
	sess->start_answer = false;
	spin_unlock(&sess->change_lock);
	/* the size first: pairs with vdec_start_streaming() */
	smp_wmb();
	WRITE_ONCE(sess->status, STATUS_NEEDS_RESUME);
	/*
	 * KI-191: a drain in progress waits on this queue for the input
	 * count to fall; with the decode now parked until the client
	 * re-initialises CAPTURE it cannot fall, so wake the drain to see
	 * STATUS_NEEDS_RESUME and defer itself.
	 */
	wake_up(&sess->esparser_queue_done_wq);

	dev_info(sess->core->dev,
		 "Res. changed (%ux%u), DPB %u: cap=%d w=%u/%u h=%u/%u bufs=%u\n",
		 width, height, dpb_size, sess->streamon_cap,
		 sess->width, width, sess->height, height,
		 sess->num_dst_bufs);
	/* in one go for vdec_src_change_read() */
	spin_lock(&sess->change_lock);
	v4l2_event_queue_fh(&sess->fh, &ev);
	sess->change_sent = true;
	spin_unlock(&sess->change_lock);

	/*
	 * No direct resume here even when capture is already streaming:
	 * a CHANGED resolution obliges the client to re-initialise the
	 * capture queue (see the spec note above), and
	 * vdec_start_streaming() is the single rendezvous that calls
	 * resume() -- with the client's freshly queued buffers. Resuming
	 * from here raced that reinit and starved frame 1.
	 */
}
EXPORT_SYMBOL_GPL(amvdec_src_change_cropped);

bool amvdec_change_last(struct amvdec_session *sess)
{
	struct vb2_v4l2_buffer *last;
	bool done = true;
	unsigned int i;

	/* START looks for a LAST buffer under this lock, and none comes later */
	spin_lock(&sess->change_lock);
	if (READ_ONCE(sess->aborted) || sess->start_answer ||
	    READ_ONCE(sess->status) != STATUS_NEEDS_RESUME ||
	    atomic_read(&sess->resumed))
		goto unlock;

	last = v4l2_m2m_dst_buf_remove(sess->m2m_ctx);
	if (!last) {
		done = false;
		goto unlock;
	}

	for (i = 0; i < last->vb2_buf.num_planes; i++)
		vb2_set_plane_payload(&last->vb2_buf, i, 0);
	sess->sequence_cap = 0;
	v4l2_m2m_last_buffer_done(sess->m2m_ctx, last);
unlock:
	spin_unlock(&sess->change_lock);
	return done;
}
EXPORT_SYMBOL_GPL(amvdec_change_last);

void amvdec_last_step(struct amvdec_session *sess)
{
	/* The ISR and VIDIOC_QBUF both come here; the one that clears it pays */
	while (atomic_xchg(&sess->last_owed, 0)) {
		if (amvdec_change_last(sess))
			return;

		atomic_set(&sess->last_owed, 1);
		/* A buffer queued before this store did not see it: look again */
		smp_mb();
		if (!v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx))
			return;
	}
}
EXPORT_SYMBOL_GPL(amvdec_last_step);

/*
 * Complete the source buffer esparser_queue() left with its Request
 * (sess->held_src, H264_SLICE only), then the Request's controls, in the
 * order vdec_stateless_feed_one() keeps for the other formats. A codec
 * completes its capture buffer first, since a client dequeues it
 * non-blocking as soon as the Request completes.
 */
void amvdec_complete_src_req(struct amvdec_session *sess,
			     struct vb2_v4l2_buffer *src,
			     enum vb2_buffer_state state)
{
	struct media_request *req;

	if (!src)
		return;
	req = src->vb2_buf.req_obj.req;
	v4l2_m2m_buf_done(src, state);
	if (req)
		v4l2_ctrl_request_complete(req, &sess->ctrl_handler);
}
EXPORT_SYMBOL_GPL(amvdec_complete_src_req);

/* A part of the picture in @dst, which has its timestamp, is not decoded. */
void amvdec_lose_picture(struct amvdec_session *sess,
			 const struct vb2_v4l2_buffer *dst)
{
	if (!dst)
		return;
	sess->pic_lost = true;
	sess->pic_lost_ts = dst->vb2_buf.timestamp;
}
EXPORT_SYMBOL_GPL(amvdec_lose_picture);

/* The state in which @dst goes to the client, and the end of that picture. */
enum vb2_buffer_state amvdec_picture_state(struct amvdec_session *sess,
					   const struct vb2_v4l2_buffer *dst)
{
	bool lost = sess->pic_lost &&
		    sess->pic_lost_ts == dst->vb2_buf.timestamp;

	sess->pic_lost = false;
	return lost ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE;
}
EXPORT_SYMBOL_GPL(amvdec_picture_state);

void amvdec_complete_held_src(struct amvdec_session *sess,
			      enum vb2_buffer_state state)
{
	/* the feed sets it, the codec ISR and the stop paths take it: xchg() */
	amvdec_complete_src_req(sess, xchg(&sess->held_src, NULL), state);
}
EXPORT_SYMBOL_GPL(amvdec_complete_held_src);

void amvdec_abort(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	vdec_dbg_log_event(core, VDEC_EVT_ABORT, 0, 0);

	dev_info(core->dev, "Aborting decoding session!\n");

	/*
	 * Set aborted flag BEFORE halting firmware so the recycle thread
	 * and ISR handlers see it and skip further buffer access.
	 */
	WRITE_ONCE(sess->aborted, 1);
	smp_wmb();

	/*
	 * Halt the firmware immediately to prevent stray DMA writes
	 * and further ISRs.  For unsupported profiles (e.g. H.264
	 * High10) the firmware may perform DMA with mis-programmed
	 * parameters.  MPSR=0 halts the processor; mask=0 prevents
	 * new IRQs.  The aborted flag above ensures the recycle thread
	 * bails out if it was already awake.
	 */
	if (sess->fmt_out->vdec_ops == &vdec_hevc_ops) {
		amvdec_write_dos(core, HEVC_MPSR, 0);
		amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 0);
	} else {
		amvdec_write_dos(core, MPSR, 0);
		amvdec_write_dos(core, CPSR, 0);
		amvdec_write_dos(core, ASSIST_MBOX1_MASK, 0);
	}

	/*
	 * Do NOT clear core->cur_sess here (KI-148).
	 *
	 * It used to be cleared so an in-flight threaded ISR would bail out --
	 * but cur_sess is the single-engine CLAIM, and dropping it here hands
	 * the engine to the next opener while this session is still powered and
	 * has not been torn down.  The next session then powers the engine on
	 * and the aborted session's (deferred) teardown powers it off
	 * underneath: that is the exact sequence in the 2026-07-30 03:12
	 * pre-reset log -- "Aborting decoding session!" followed immediately by
	 * the next session's "Res. changed (320x240)" and then a silent SoC
	 * reset.
	 *
	 * The ISR bail-out is preserved without giving away the claim: both
	 * vdec_isr() and vdec_threaded_isr() now return early on
	 * READ_ONCE(sess->aborted), which is set above (with the smp_wmb)
	 * before the firmware is halted.  The claim is released by
	 * vdec_stop_streaming()/vdec_close() once the engine is actually off.
	 */

	vb2_queue_error(&sess->m2m_ctx->cap_q_ctx.q);
	vb2_queue_error(&sess->m2m_ctx->out_q_ctx.q);

	/* gives back the request that was with the engine: see there */
	if (amvdec_is_stateless(sess))
		schedule_work(&sess->stateless_run_work);
}
EXPORT_SYMBOL_GPL(amvdec_abort);

/*
 * Scratch buffer size: must fit one decoded frame at max VDEC_1 resolution.
 * VDEC_1 codecs support up to 1920x1088 NV12 = ~3.1MB.
 * Use 4MB to cover alignment and block-mode overhead.
 */
#define SCRATCH_SIZE SZ_4M

int amvdec_scratch_init(struct amvdec_core *core)
{
	int ret, i;

	core->scratch_vaddr = dma_alloc_coherent(core->dev, SCRATCH_SIZE,
						 &core->scratch_paddr,
						 GFP_KERNEL);
	if (!core->scratch_vaddr)
		return -ENOMEM;

	/* The HEVC core takes addresses. Only VDEC_1 needs a canvas. */
	if (!core->canvas)
		return 0;

	for (i = 0; i < 3; i++) {
		ret = meson_canvas_alloc(core->canvas,
					 &core->scratch_canvas[i]);
		if (ret)
			goto free_canvas;
	}

	/*
	 * Configure Y/U/V canvases pointing to the scratch buffer.
	 * Use large stride and height so any firmware resolution fits.
	 * BLKMODE_32x32 matches what VDEC_1 firmware expects.
	 */
	meson_canvas_config(core->canvas, core->scratch_canvas[0],
			    core->scratch_paddr, 1920, 1088,
			    MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_32x32,
			    MESON_CANVAS_ENDIAN_SWAP64);
	meson_canvas_config(core->canvas, core->scratch_canvas[1],
			    core->scratch_paddr, 960, 544,
			    MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_32x32,
			    MESON_CANVAS_ENDIAN_SWAP64);
	meson_canvas_config(core->canvas, core->scratch_canvas[2],
			    core->scratch_paddr, 960, 544,
			    MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_32x32,
			    MESON_CANVAS_ENDIAN_SWAP64);

	return 0;

free_canvas:
	while (i--)
		meson_canvas_free(core->canvas, core->scratch_canvas[i]);
	dma_free_coherent(core->dev, SCRATCH_SIZE,
			  core->scratch_vaddr, core->scratch_paddr);
	core->scratch_vaddr = NULL;
	return ret;
}
EXPORT_SYMBOL_GPL(amvdec_scratch_init);

void amvdec_scratch_free(struct amvdec_core *core)
{
	int i;

	if (!core->scratch_vaddr)
		return;

	for (i = 0; core->canvas && i < 3; i++)
		meson_canvas_free(core->canvas, core->scratch_canvas[i]);

	dma_free_coherent(core->dev, SCRATCH_SIZE,
			  core->scratch_vaddr, core->scratch_paddr);
	core->scratch_vaddr = NULL;
}
EXPORT_SYMBOL_GPL(amvdec_scratch_free);

void amvdec_fill_scratch_canvases(struct amvdec_core *core)
{
	u32 packed;
	int i;

	packed = ((u32)core->scratch_canvas[2] << 16) |
		 ((u32)core->scratch_canvas[1] << 8) |
		 (u32)core->scratch_canvas[0];

	/* Fill AV_SCRATCH_0..L (22 regs) — covers MPEG12, MPEG4, MJPEG */
	for (i = 0; i < 22; i++)
		amvdec_write_dos(core, AV_SCRATCH_0 + i * 4, packed);

	/* Fill ANC0_CANVAS_ADDR + 0..31 — covers H.264 (32 DPB slots) */
	for (i = 0; i < 32; i++)
		amvdec_write_dos(core, ANC0_CANVAS_ADDR + i * 4, packed);
}
EXPORT_SYMBOL_GPL(amvdec_fill_scratch_canvases);

#define MAX_REF_PIC_NUM 24

void amvdec_fill_scratch_hevc(struct amvdec_core *core)
{
	int i;

	/*
	 * GXL+ path: ANC2AXI_TBL_DATA takes address >> 5.
	 * Fill all reference slots with the scratch buffer address.
	 */
	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR,
			 ANC2AXI_CONF_AUTO_INC);
	for (i = 0; i < MAX_REF_PIC_NUM; i++)
		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA,
				 core->scratch_paddr >> 5);
	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 1);

	/* Zero out canvas data — GXL+ uses AXI table, not canvas */
	amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, 1);
	for (i = 0; i < 32; i++)
		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR, 0);
}
EXPORT_SYMBOL_GPL(amvdec_fill_scratch_hevc);

#define AMVDEC_FW_VENDOR_SUFFIX "-libre-computer"

/* Request the vendor copy of @name, quietly. */
static int amvdec_request_vendor_copy(const struct firmware **fw,
				      const char *name, struct device *dev)
{
	const char *dot = strrchr(name, '.');
	const char *slash = strrchr(name, '/');
	size_t stem;
	char *ours;
	int ret = -ENOMEM;

	/* An extension is a dot in the last path component. */
	if (!dot || (slash && dot < slash))
		dot = name + strlen(name);
	stem = dot - name;

	ours = kasprintf(GFP_KERNEL, "%.*s" AMVDEC_FW_VENDOR_SUFFIX "%s",
			 (int)stem, name, dot);
	if (ours) {
		ret = firmware_request_nowarn(fw, ours, dev);
		if (!ret)
			dev_info(dev, "firmware: %s (instead of %s)\n", ours, name);
		kfree(ours);
	}

	return ret;
}

int amvdec_request_firmware(const struct firmware **fw, const char *name,
			    struct device *dev)
{
	if (!amvdec_request_vendor_copy(fw, name, dev))
		return 0;

	return request_firmware(fw, name, dev);
}

int amvdec_request_firmware_nowarn(const struct firmware **fw,
				   const char *name, struct device *dev)
{
	if (!amvdec_request_vendor_copy(fw, name, dev))
		return 0;

	return firmware_request_nowarn(fw, name, dev);
}
