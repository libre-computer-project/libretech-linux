// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2024
 *
 * MPEG-4 Part 2 decoder, using VDEC_1 engine.
 * Based on BSP vmpeg4.c/vmpeg4_multi.c and upstream codec_mpeg12.c pattern.
 */

#include <linux/module.h>
#include <linux/soc/amlogic/meson-canvas.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "codec_h263_vld.h"
#include "codec_mpeg4.h"
#include "dos_regs.h"
#include "esparser.h"
#include "hevc_regs.h"
#include "vdec_1.h"
#include "vdec_helpers.h"

#define SIZE_WORKSPACE		SZ_1M

/*
 * The MPEG-4 firmware addresses its workspace via hardcoded internal addresses
 * starting at DCAC_BUFF_START_IP. The MEM_OFFSET_REG tells the firmware the
 * delta between these internal addresses and the actual physical address of the
 * allocated workspace buffer.
 */
#define DCAC_BUFF_START_IP	0x02b00000

/* Firmware register mapping */
#define MP4_PIC_RATIO		AV_SCRATCH_5
#define MP4_ERR_COUNT		AV_SCRATCH_6
#define MP4_PIC_WH		AV_SCRATCH_7
#define MREG_BUFFERIN		AV_SCRATCH_8
#define MREG_BUFFEROUT		AV_SCRATCH_9
#define MP4_NOT_CODED_CNT	AV_SCRATCH_A
#define MP4_OFFSET_REG		AV_SCRATCH_C
#define MP4_NO_BUFFER		AV_SCRATCH_D
#define MEM_OFFSET_REG		AV_SCRATCH_F

#define NUM_BUFS		8

/*
 * MP4_NO_BUFFER while the firmware finds none of its buffers free, for both
 * gxl_mpeg4_5.bin and gxl_h263.bin (0x04bb).  It reads 0 again once a picture
 * is decoded into a free one, and in a wedge inside a picture.
 */
#define MP4_NO_BUFFER_FREE	0x11

/*
 * Picture type codes extracted from BUFFEROUT bits [5:3].
 * These match the VOP coding type values in MPEG-4 Part 2.
 */
#define MPEG4_PIC_TYPE_I	0
#define MPEG4_PIC_TYPE_P	1
#define MPEG4_PIC_TYPE_B	2

/*
 * BUFFEROUT bit fields.  Bits [2:0]: completed buffer index on the
 * single-instance firmware (GXL/G12; BSP vmpeg4.c reg & 0x7).  Bit 8 is
 * set on every picture report (measured G12B: 0x100, 0x109, 0x10a ...),
 * so a picture in buffer 2 never reads as MPEG4_BUFFEROUT_TIMEOUT.
 */
#define MPEG4_BUFFEROUT_BUF_IDX_MASK	0x7
#define MPEG4_BUFFEROUT_PIC_TYPE_SHIFT	3
#define MPEG4_BUFFEROUT_PIC_TYPE_MASK	0x7

/*
 * MDEC_PIC_DC_THRESH value from BSP vmpeg4_multi.c.
 * Configures the DC coefficient threshold for the MDEC block.
 * The value 0x404038aa is used by all BSP MPEG4 decoders.
 */
#define MDEC_PIC_DC_THRESH_MPEG4	0x404038aa

/*
 * BUFFEROUT == 2: firmware timeout / insufficient data notification.
 * BSP names this DEC_RESULT_DONE or DEC_RESULT_AGAIN.  Not a decoded
 * frame -- must be cleared without frame delivery.
 */
#define MPEG4_BUFFEROUT_TIMEOUT		2

/*
 * MPEG1_2_REG codec type values (BSP vmpeg4_multi.c).
 * The multi-instance firmware uses this register to select the bitstream
 * parser: MPEG4 Part 2 vs H.263.  The single-instance gxl_h263.bin
 * firmware also requires the correct type -- it shares the same VLD
 * front-end as the MPEG4 firmware.
 */
#define CODEC_TYPE_MPEG4	1
#define CODEC_TYPE_H263		2

/* Start codes, the byte behind 00 00 01 */
#define MPEG4_SC_VOL_FIRST	0x20
#define MPEG4_SC_VOL_LAST	0x2f
#define MPEG4_SC_VOP		0xb6

/* Reference pictures the firmware wants before it decodes a B picture */
#define MPEG4_FW_REFS		2

/*
 * scan_input reads a cached copy, piece by piece. The pieces overlap by more
 * than a start code and what is read of its header (18 bytes of a VOL).
 */
#define MPEG4_SCAN_PIECE	SZ_4K
#define MPEG4_SCAN_OVERLAP	64

struct codec_mpeg4 {
	void	  *workspace_vaddr;
	dma_addr_t workspace_paddr;
	bool	   ready;

	/*
	 * Pre-allocated canvases for the 8 buffer slots (NV12: Y + UV).
	 * Allocated and configured BEFORE MPSR=1 so firmware caches the
	 * IDs at startup.  Reconfigured in resume() to point at real
	 * vb2 buffer DMA addresses without reallocating IDs.
	 *
	 * Layout: prealloc_canvas[buf_idx][0]=Y, [buf_idx][1]=UV
	 */
	u8	   prealloc_canvas[NUM_BUFS][2];
	bool	   canvases_ready;

	/*
	 * Serialises one BUFFEROUT harvest -- read MREG_BUFFEROUT, take the
	 * buffer index from it, deliver, then clear --
	 * between the threaded ISR and
	 * codec_mpeg4_drain()'s poll loop (KI-149).
	 *
	 * This replaces the ASSIST_MBOX1_MASK = 0 that codec_mpeg4_drain()
	 * used to hold for the whole drain.  Masking MBOX1 did prevent the
	 * double delivery (31/30 duplicates, 29/30 post-LAST
	 * frames) but at the cost of making the drain the ONLY consumer for
	 * its whole duration -- and the drain's recycle is gated on
	 * codec_mpeg4_can_recycle() == !MREG_BUFFERIN, which a firmware
	 * wedged mid-frame never ACKs.  A client that issues DEC_CMD_STOP
	 * early (gst: 25.6 ms after STREAMON_CAP) therefore ran essentially
	 * its entire decode inside that masked, recycle-blocked window.
	 * A mutex gives the same mutual exclusion over the state the mask was
	 * protecting, without silencing the interrupt.
	 *
	 * Both holders can sleep (threaded IRQ / process context), so a mutex
	 * is correct; it is taken per harvest, never across a poll sleep.
	 */
	struct mutex harvest_lock;

	/* The newest picture of a drain, see mpeg4_deliver(). harvest_lock. */
	bool held;
	bool drained;		/* the drain is over, hold no more */
	int held_idx;
	int held_type;

	/* What the firmware knows of the stream fed so far, see scan_input */
	unsigned int refs;	/* reference pictures, up to MPEG4_FW_REFS */
	unsigned int time_bits;	/* of vop_time_increment, 0: not known */
	bool ts_owed;		/* a reference has given its timestamp away */
	u8 scan_buf[MPEG4_SCAN_PIECE];

	/* H.263 only: the host VLD that feeds gxl_h263.bin (KI-065). */
	struct h263_vld *h263_vld;
};

/*
 * Return the MPEG1_2_REG codec type value for the current session.
 * H.263 uses a different bitstream parser than MPEG4 inside the same
 * firmware; the firmware selects the parser based on this register.
 */
static u32 mpeg4_codec_type(struct amvdec_session *sess)
{
	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H263)
		return CODEC_TYPE_H263;
	return CODEC_TYPE_MPEG4;
}

/*
 * Find the firmware buffer index of the picture a BUFFEROUT harvest reports.
 *
 * Every platform runs the single-instance gxl_mpeg4_5.bin (SM1 since
 * KI-005), which keeps decoding after it posts BUFFEROUT: by the time the
 * ISR thread reads REC_CANVAS_ADDR the firmware is already reconstructing
 * a LATER picture, so that register names a buffer still being written.
 * Measured on G12B (KI-005 N2c): REC_CANVAS_ADDR gave buffers 2,3,4 for
 * BUFFEROUT indices 0,1,2, and every delivered frame held the picture two
 * later.  The firmware reports the completed buffer in BUFFEROUT bits
 * [2:0] (BSP vmpeg4.c: buffer_index = reg & 0x7).
 *
 * Returns the buffer index, always < NUM_BUFS.
 */
static int mpeg4_bufferout_to_buf_idx(u32 reg)
{
	return reg & MPEG4_BUFFEROUT_BUF_IDX_MASK;
}

/*
 * Pre-allocate 16 canvases (NUM_BUFS x 2 NV12 planes), point them at
 * the workspace buffer as a placeholder, and pack their IDs into
 * AV_SCRATCH_0..3 / AV_SCRATCH_G..J before MPSR=1.  Used only by a
 * format that still powers on early (DYN_RESOLUTION, e.g. H.263).
 *
 * The MPEG-4 firmware caches AV_SCRATCH_0..3,G..J at MPSR=1 startup
 * and ignores driver writes after, so a resume()-time
 * amvdec_set_canvases() write would be a no-op.  Until resume() repoints
 * them, these canvases write into the workspace: SM1 MPEG-4 lost its
 * first picture that way while it still powered on early (KI-005).
 *
 * In codec_mpeg4_resume() we reconfigure these same canvas IDs to
 * point at the real capture buffer DMA addresses.  Firmware sees
 * its cached IDs unchanged, but the underlying DMA targets are now
 * the real buffers.
 */
static int mpeg4_prealloc_canvases(struct amvdec_session *sess,
				   struct codec_mpeg4 *mpeg4)
{
	struct amvdec_core *core = sess->core;
	u32 width = ALIGN(sess->width, 64);
	u32 height = ALIGN(sess->height, 32);
	u32 packed;
	int i, j, ret;

	for (i = 0; i < NUM_BUFS; i++) {
		for (j = 0; j < 2; j++) {
			ret = meson_canvas_alloc(core->canvas,
						 &mpeg4->prealloc_canvas[i][j]);
			if (ret) {
				dev_err(core->dev,
					"MPEG4: canvas alloc failed at buf=%d plane=%d\n",
					i, j);
				goto free_canvases;
			}
		}

		/* Y plane (full size) */
		meson_canvas_config(core->canvas, mpeg4->prealloc_canvas[i][0],
				    mpeg4->workspace_paddr, width, height,
				    MESON_CANVAS_WRAP_NONE,
				    MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP64);

		/* UV plane (half height) */
		meson_canvas_config(core->canvas, mpeg4->prealloc_canvas[i][1],
				    mpeg4->workspace_paddr, width, height / 2,
				    MESON_CANVAS_WRAP_NONE,
				    MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP64);

		/* Pack canvas IDs into firmware-expected u32 layout:
		 * For NV12 the firmware reads canvas IDs as
		 * 0xUUYYYY where YY is Y canvas and UU is UV canvas.
		 * MPEG-4 firmware uses 3-canvas YUV420 layout so we
		 * duplicate UV into the V slot.
		 */
		packed = (mpeg4->prealloc_canvas[i][1] << 16) |
			 (mpeg4->prealloc_canvas[i][1] << 8)  |
			 (mpeg4->prealloc_canvas[i][0]);

		if (i < 4)
			amvdec_write_dos(core, AV_SCRATCH_0 + i * 4, packed);
		else
			amvdec_write_dos(core, AV_SCRATCH_G + (i - 4) * 4,
					 packed);
	}

	mpeg4->canvases_ready = true;
	return 0;

free_canvases:
	while (i >= 0) {
		while (--j >= 0)
			meson_canvas_free(core->canvas,
					  mpeg4->prealloc_canvas[i][j]);
		j = 2;
		i--;
	}
	return ret;
}

static void mpeg4_free_canvases(struct codec_mpeg4 *mpeg4,
				struct amvdec_core *core)
{
	int i, j;

	if (!mpeg4->canvases_ready)
		return;

	for (i = 0; i < NUM_BUFS; i++)
		for (j = 0; j < 2; j++)
			meson_canvas_free(core->canvas,
					  mpeg4->prealloc_canvas[i][j]);

	mpeg4->canvases_ready = false;
}

/*
 * Reconfigure the pre-allocated canvases to point at real capture
 * buffer DMA addresses.  Called from codec_mpeg4_resume() after the
 * V4L2 source-change handshake completes and CAPTURE buffers exist.
 *
 * Canvas IDs themselves are unchanged -- only the DMA target each
 * canvas points at is updated.  Firmware's cached canvas IDs from
 * MPSR=1 startup are still valid; they now reference the right
 * buffers.
 *
 * Handles NV12 contiguous (Y + UV in one plane) and NV12M (separate
 * Y and UV vb2 planes).  Other pixfmts fall back to a warning -- they
 * use the legacy amvdec_set_canvases path which doesn't survive the
 * MPSR=1 cache.
 */
static void mpeg4_reconfig_canvases_for_dst(struct amvdec_session *sess,
					    struct codec_mpeg4 *mpeg4)
{
	struct amvdec_core *core = sess->core;
	struct v4l2_m2m_buffer *buf;
	u32 width = ALIGN(sess->width, 64);
	u32 height = ALIGN(sess->height, 32);
	int i = 0;

	if (!mpeg4->canvases_ready) {
		dev_warn(core->dev,
			 "MPEG4: canvas reconfig called before pre-alloc\n");
		return;
	}

	v4l2_m2m_for_each_dst_buf(sess->m2m_ctx, buf) {
		struct vb2_buffer *vb = &buf->vb.vb2_buf;
		dma_addr_t y_addr, uv_addr;

		if (i >= NUM_BUFS)
			break;

		y_addr = vb2_dma_contig_plane_dma_addr(vb, 0);

		if (vb->num_planes >= 2)
			uv_addr = vb2_dma_contig_plane_dma_addr(vb, 1);
		else
			uv_addr = y_addr + width * height;

		meson_canvas_config(core->canvas,
				    mpeg4->prealloc_canvas[i][0],
				    y_addr, width, height,
				    MESON_CANVAS_WRAP_NONE,
				    MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP64);

		meson_canvas_config(core->canvas,
				    mpeg4->prealloc_canvas[i][1],
				    uv_addr, width, height / 2,
				    MESON_CANVAS_WRAP_NONE,
				    MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP64);
		/*
		 * The firmware reports slot i; amvdec_dst_buf_done_idx() and
		 * the recycle path translate it through this table, which
		 * only amvdec_set_canvases() filled before: every picture was
		 * delivered as vb2 buffer 0 (KI-065, measured on SM1).
		 */
		sess->fw_idx_to_vb2_idx[i] = vb->index;
		i++;
	}
	sess->num_fw_bufs = i;
}

static const u8 eos_sequence[SZ_1K] = { 0x00, 0x00, 0x01, 0xB1 };

static const u8 *codec_mpeg4_eos_sequence(u32 *len)
{
	*len = ARRAY_SIZE(eos_sequence);
	return eos_sequence;
}

static int codec_mpeg4_can_recycle(struct amvdec_core *core)
{
	return !amvdec_read_dos(core, MREG_BUFFERIN);
}

static void codec_mpeg4_recycle(struct amvdec_core *core, u32 buf_idx)
{
	int fw_idx = amvdec_fw_buf_idx(core, buf_idx);

	if (fw_idx >= 0)
		amvdec_write_dos(core, MREG_BUFFERIN, ~(1 << fw_idx));
}

static void codec_mpeg4_recycle_slot(struct amvdec_core *core, u32 slot)
{
	amvdec_write_dos(core, MREG_BUFFERIN, ~(1 << slot));
}

/* A few bits of a header. Reads zeros behind the end of the buffer. */
struct mpeg4_bits {
	const u8 *data;
	u32 size;
	u32 pos;
};

static u32 mpeg4_get_bits(struct mpeg4_bits *b, unsigned int num)
{
	u32 val = 0;

	for (; num; num--, b->pos++) {
		val <<= 1;
		if (b->pos / 8 < b->size)
			val |= (b->data[b->pos / 8] >> (7 - b->pos % 8)) & 1;
	}

	return val;
}

/*
 * The length of vop_time_increment, from a video object layer header. 0 if it
 * cannot be told: every VOP counts as coded then.
 */
static unsigned int mpeg4_vol_time_bits(const u8 *data, u32 size)
{
	struct mpeg4_bits b = { .data = data, .size = size };
	u32 resolution;

	mpeg4_get_bits(&b, 1 + 8);	/* random access, object type */
	if (mpeg4_get_bits(&b, 1))	/* is_object_layer_identifier */
		mpeg4_get_bits(&b, 4 + 3);
	if (mpeg4_get_bits(&b, 4) == 15)	/* extended pixel aspect ratio */
		mpeg4_get_bits(&b, 8 + 8);
	if (mpeg4_get_bits(&b, 1)) {	/* vol_control_parameters */
		mpeg4_get_bits(&b, 2 + 1);
		if (mpeg4_get_bits(&b, 1))	/* vbv_parameters */
			b.pos += 79;
	}
	if (mpeg4_get_bits(&b, 2))	/* not rectangular */
		return 0;
	mpeg4_get_bits(&b, 1);
	resolution = mpeg4_get_bits(&b, 16);
	if (!resolution || !mpeg4_get_bits(&b, 1) || b.pos > size * 8)
		return 0;

	return max(fls(resolution - 1), 1);
}

/* vop_coded, behind the type and the time of a VOP header */
static bool mpeg4_vop_coded(const u8 *data, u32 size, unsigned int time_bits)
{
	struct mpeg4_bits b = { .data = data, .size = size, .pos = 2 };

	if (!time_bits)
		return true;

	while (mpeg4_get_bits(&b, 1))	/* modulo_time_base */
		;
	mpeg4_get_bits(&b, 1 + time_bits + 1);

	return mpeg4_get_bits(&b, 1) || b.pos > size * 8;
}

/* The driver has sent the header again (esparser_seq_note()): follow it too */
static void mpeg4_replayed_vol(struct codec_mpeg4 *mpeg4, const u8 *data,
			       u32 size)
{
	u32 i;

	for (i = 0; i + 4 < size; i++) {
		if (data[i] || data[i + 1] || data[i + 2] != 1)
			continue;
		if (data[i + 3] >= MPEG4_SC_VOL_FIRST &&
		    data[i + 3] <= MPEG4_SC_VOL_LAST)
			mpeg4->time_bits = mpeg4_vol_time_bits(&data[i + 4],
							       size - i - 4);
	}
}

static void mpeg4_input_ts(struct amvdec_input *in, bool in_order)
{
	if (in->num_ts == AMVDEC_INPUT_MAX_TS)
		return;
	if (in_order)
		in->in_order |= BIT(in->num_ts);
	in->num_ts++;
}

/* One VOP of codec_mpeg4_scan_input(), from the byte behind its start code */
static void mpeg4_scan_vop(struct codec_mpeg4 *mpeg4, struct amvdec_input *in,
			   const u8 *data, u32 size, bool *ref)
{
	u8 type = data[0] >> 6;

	if (type == MPEG4_PIC_TYPE_B) {
		if (mpeg4->refs < MPEG4_FW_REFS)
			return;
	} else if (mpeg4->refs < MPEG4_FW_REFS) {
		if (type != MPEG4_PIC_TYPE_I && !mpeg4->refs)
			return;
		mpeg4->refs++;
	}

	if (!mpeg4_vop_coded(data, size, mpeg4->time_bits)) {
		if (!in->pictures)
			in->not_coded = true;
		if (mpeg4->ts_owed)
			mpeg4_input_ts(in, true);
		WRITE_ONCE(mpeg4->ts_owed, false);
		return;
	}

	if (in->pictures < AMVDEC_INPUT_MAX_TS)
		in->pictures++;
	if (type == MPEG4_PIC_TYPE_B) {
		if (*ref)
			WRITE_ONCE(mpeg4->ts_owed, true);
		mpeg4_input_ts(in, mpeg4->ts_owed);
		*ref = false;
		return;
	}
	if (*ref)
		mpeg4_input_ts(in, false);
	/* nothing has made up for the last one: it comes out first */
	if (mpeg4->ts_owed)
		mpeg4_input_ts(in, true);
	WRITE_ONCE(mpeg4->ts_owed, false);
	*ref = true;
}

/*
 * Follow what the firmware makes of the stream as it is fed, since it reports
 * only the pictures that come out (gxl_mpeg4_5.bin 0x03f3-0x0405). It drops a P
 * picture or S-VOP with no reference picture before it and a B picture with
 * fewer than two, as behind the first I picture of an open group. A VOP that is
 * not coded gives no picture, but counts as a reference.
 *
 * Packed B pictures: a reference and the first B picture behind it share a
 * buffer, and a VOP that is not coded makes up for it later. So the buffers are
 * one per picture, and their timestamps are in display order: the B picture
 * takes the one of its buffer, and the reference that of the VOP not coded.
 *
 * The buffer is uncached: read byte by byte it takes longer than its decode.
 */
static void codec_mpeg4_scan_input(struct amvdec_session *sess, const u8 *data,
				   u32 size, struct amvdec_input *in)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;
	bool ref = false;	/* a reference that has no timestamp yet */
	u32 pos, len, step, i, left;
	const u8 *buf;

	if (!mpeg4 || !data)
		return;

	if (sess->seq_replayed && !mpeg4->time_bits)
		mpeg4_replayed_vol(mpeg4, sess->ps_data, sess->ps_len);

	in->pictures = 0;
	in->num_ts = 0;
	buf = mpeg4->scan_buf;
	for (pos = 0; pos + 4 < size; pos += step) {
		len = min_t(u32, size - pos, MPEG4_SCAN_PIECE);
		step = pos + len < size ? len - MPEG4_SCAN_OVERLAP : len;
		memcpy(mpeg4->scan_buf, data + pos, len);

		for (i = 0; i < step && i + 4 < len; i++) {
			if (buf[i + 2] > 1) {	/* no start code before i + 3 */
				i += 2;
				continue;
			}
			if (buf[i] || buf[i + 1] || buf[i + 2] != 1)
				continue;

			left = len - i - 4;
			if (buf[i + 3] >= MPEG4_SC_VOL_FIRST &&
			    buf[i + 3] <= MPEG4_SC_VOL_LAST)
				mpeg4->time_bits =
					mpeg4_vol_time_bits(&buf[i + 4], left);
			if (buf[i + 3] == MPEG4_SC_VOP)
				mpeg4_scan_vop(mpeg4, in, &buf[i + 4], left,
					       &ref);
		}
	}
	if (ref)
		mpeg4_input_ts(in, false);

	/*
	 * The drain has given it out, mpeg4_add_owed_ts(): so it is an old one.
	 * New B pictures may still come before it.
	 */
	if (in->replay_ends && mpeg4->ts_owed) {
		mpeg4_input_ts(in, false);
		WRITE_ONCE(mpeg4->ts_owed, false);
	}
}

static bool codec_mpeg4_waits_for_client(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	return amvdec_read_dos(core, MP4_NO_BUFFER) == MP4_NO_BUFFER_FREE &&
	       codec_mpeg4_can_recycle(core) && amvdec_client_holds_buf(sess);
}

/*
 * MPEG-4 routes MC/DCAC reconstruction output through the CANVAS path
 * (REC_CANVAS_ADDR / the AV_SCRATCH canvas IDs set by amvdec_set_canvases),
 * the same as the MPEG-1/2 codec, on every SoC this driver supports
 * (GXL/G12A/G12B/SM1).
 *
 * Earlier revisions also ran an "HEVC combine" init here (HEVCD_IPP/MPP block
 * enable + an ANC2AXI translation table + canvas-zero), gated on
 * revision >= G12A, mirroring BSP vmpeg4_hw_ctx_restore().  But in the BSP that
 * path runs ONLY when is_vdec_hevc_combine() is true -- a per-CPU flag that is
 * set for exactly one SoC, T6D (decoder_cpu_ver_info.c), which this driver does
 * not support.  Running it on G12A/G12B/SM1 was wrong: it made G12B MPEG-4
 * decode non-deterministic (0-17/30 from identical input -- the KI-005 "timing
 * race") and did not help SM1.  Board-tested 2026-06-08: removing it makes G12B
 * decode deterministic with no GXL/SM1 regression.  See
 * the design notes.
 *
 * If a T6D-class SoC (VDEC_1/HEVC shared AXI datapath) is added later, restore
 * the combine init gated on that revision -- the BSP reference is
 * vmpeg4_multi.c:2519-2586.
 */

static int codec_mpeg4_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg4 *mpeg4;
	int ret;

	mpeg4 = kzalloc(sizeof(*mpeg4), GFP_KERNEL);
	if (!mpeg4)
		return -ENOMEM;

	mutex_init(&mpeg4->harvest_lock);

	mpeg4->workspace_vaddr = dma_alloc_coherent(core->dev, SIZE_WORKSPACE,
						    &mpeg4->workspace_paddr,
						    GFP_KERNEL);
	if (!mpeg4->workspace_vaddr) {
		dev_err(core->dev, "Failed to request MPEG4 Workspace\n");
		ret = -ENOMEM;
		goto free_mpeg4;
	}

	memset(mpeg4->workspace_vaddr, 0, SIZE_WORKSPACE);

	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H263) {
		mpeg4->h263_vld = h263_vld_create(sess);
		if (!mpeg4->h263_vld) {
			ret = -ENOMEM;
			goto free_workspace;
		}
	}

	/*
	 * Full BSP IQIDCT/MC/VLD reset sequence -- match codec_mpeg12_start.
	 *
	 * The original MPEG4 reset was only DOS_SW_RESET0_MDEC, which does
	 * not clear VLD state.  If a prior codec session (e.g. H.264) left
	 * VLD in a non-idle state (VLD_STATUS_CTRL bits 0/5 set), the MPEG4
	 * firmware's main polling loop at 0x06b1 sees VLD busy and exits
	 * without decoding.  Matches KI-005 symptom: VLD_CTRL=0x21 stuck,
	 * FIFO RP frozen, PIC_HEAD=0.
	 *
	 * Mirror codec_mpeg12_start's full reset: MDEC | VLD twice, then
	 * MC, then MDEC_SW_RESET_MDEC_CORE, with readback barriers.
	 */
	amvdec_write_dos(core, DOS_SW_RESET0,
			 DOS_SW_RESET0_MDEC | DOS_SW_RESET0_VLD);
	amvdec_write_dos(core, DOS_SW_RESET0, 0);
	amvdec_read_dos(core, DOS_SW_RESET0);
	amvdec_read_dos(core, DOS_SW_RESET0);
	amvdec_read_dos(core, DOS_SW_RESET0);
	amvdec_write_dos(core, DOS_SW_RESET0,
			 DOS_SW_RESET0_MDEC | DOS_SW_RESET0_VLD);
	amvdec_write_dos(core, DOS_SW_RESET0, 0);
	amvdec_write_dos(core, DOS_SW_RESET0, DOS_SW_RESET0_MC);
	amvdec_write_dos(core, DOS_SW_RESET0, 0);
	amvdec_read_dos(core, DOS_SW_RESET0);
	amvdec_read_dos(core, DOS_SW_RESET0);
	amvdec_read_dos(core, DOS_SW_RESET0);
	amvdec_write_dos(core, MDEC_SW_RESET, MDEC_SW_RESET_MDEC_CORE);
	amvdec_write_dos(core, MDEC_SW_RESET, 0);

	/*
	 * On G12A+, clear IQIDCT_CONTROL to remove stale state from prior
	 * codec sessions (e.g. H.264 sets bit 16). Without this, PSNR
	 * degrades on successive decodes. Do not write on GXL -- the
	 * hardware reset value is correct there.
	 */
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, IQIDCT_CONTROL, 0);

	amvdec_write_dos(core, POWER_CTL_VLD, POWER_CTL_VLD_ENABLE);

	/*
	 * Initialize PIC_HEAD_INFO to the known good value 0x380
	 * (matches codec_mpeg12_start).  Probe showed PIC_HEAD=0 on
	 * every sample, indicating the firmware's picture header tracking
	 * was starting from an uninitialized state.  MPEG12 explicitly
	 * sets this; MPEG4 previously did not.
	 */
	amvdec_write_dos(core, PIC_HEAD_INFO, PIC_HEAD_INFO_INIT);

	/*
	 * VLD FIFO endianness: do NOT write VLD_MEM_VIFIFO_CONTROL bits 5:3.
	 *
	 * ab395ea6f84b added an unconditional (7 << 3) write, claiming the
	 * VLD endian must match esparser's FETCH_ENDIAN_SWAP64.  868966eda959
	 * gated it to G12A+ after bisecting the GXL breakage.  Testing on
	 * G12B (A311D) 2026-04-21 proved the write also breaks G12B: 0/0/0
	 * IRQs with the write, 7/7/7 without (baseline 98e927c0126d).
	 *
	 * The VLD endian bits default correctly on all tested platforms
	 * (GXL, G12B) without explicit configuration.  The BSP reference
	 * (vmpeg4_multi.c:1164) sets them but in a multi-instance context
	 * with different firmware; our single-instance streaming firmware
	 * does not require it.
	 */

	amvdec_write_dos(core, MEM_OFFSET_REG,
			 mpeg4->workspace_paddr - DCAC_BUFF_START_IP);

	amvdec_write_dos(core, AV_SCRATCH_L, 0);
	amvdec_write_dos(core, AV_SCRATCH_E, 0); /* MP4_SYS_RATE init */
	amvdec_write_dos(core, PSCALE_CTRL, 0);
	amvdec_write_dos(core, MP4_NOT_CODED_CNT, 0);
	amvdec_write_dos(core, MREG_BUFFERIN, 0);
	amvdec_write_dos(core, MREG_BUFFEROUT, 0);

	/*
	 * The firmware starts its own number of macroblocks at 0 and compares
	 * it with this counter (vdec_1_mpeg4_mb_count()).  A count left over
	 * would let it use macroblocks that are not finished.
	 */
	if (sess->fmt_out->pixfmt != V4L2_PIX_FMT_H263)
		amvdec_write_dos(core, DCAC_MB_COUNT, 0);

	amvdec_write_dos(core, MP4_PIC_WH,
			 (sess->width << 16) | sess->height);
	amvdec_write_dos(core, MDEC_PIC_DC_THRESH, MDEC_PIC_DC_THRESH_MPEG4);

	/*
	 * SM1 requires MDEC_PIC_DC_CTRL bit 31: without it gxl_mpeg4_5.bin
	 * raises no interrupt on SM1 (KI-005 E2, 0 IRQs).  The SM1-specific
	 * firmware variants (mpeg12, xvid) set this bit in their own init
	 * code; gxl_mpeg4_5.bin does not, so the driver must.
	 */
	if (core->platform->revision == VDEC_REVISION_SM1)
		amvdec_write_dos_bits(core, MDEC_PIC_DC_CTRL,
				      MDEC_PIC_DC_CTRL_OLD_MODE);

	/*
	 * Select codec type: MPEG4 (1) or H.263 (2).
	 *
	 * The MPEG4 firmware uses MPEG1_2_REG to select the bitstream
	 * parser.  On G12A/G12B, H.263 now shares the MPEG4 firmware
	 * (gxl_h263.bin doesn't produce interrupts on G12+ hardware),
	 * so this register is required on all platforms.
	 *
	 * On GXL with the dedicated gxl_h263.bin, the firmware sets this
	 * internally, but writing it explicitly is harmless and ensures
	 * correctness if the firmware changes.
	 *
	 * BSP reference: vmpeg4_multi.c:2624.
	 */
	amvdec_write_dos(core, MPEG1_2_REG, mpeg4_codec_type(sess));

	/*
	 * Canvas setup depends on the poweron model:
	 *
	 * - Continuous model (every MPEG-4 entry, DYN_RESOLUTION dropped):
	 *   poweron is deferred to CAPTURE STREAMON, so the real CAPTURE
	 *   buffers already exist here.  Point the firmware canvases at
	 *   them directly (as codec_mpeg12_start does) and mark ready, so
	 *   the firmware starts with valid canvases and runs continuously
	 *   -- no workspace placeholder, no resume()-time canvas swap, no
	 *   first-ISR src_change.  This is the fix for the firmware
	 *   idle/arm wedge.  See the design notes.
	 *   (vdec.c emits the SOURCE_CHANGE event at OUTPUT STREAMON via
	 *   the format's early_src_change flag.)
	 *
	 * - Legacy/early-poweron model (any entry still DYN_RESOLUTION,
	 *   e.g. H.263): start() runs before CAPTURE buffers exist, so
	 *   pre-allocate canvases at the workspace placeholder and
	 *   reconfigure them in resume() once buffers arrive.
	 *
	 * sess->streamon_cap distinguishes deferred poweron (set) from
	 * early poweron (clear) at the time start() runs.
	 */
	if (sess->streamon_cap) {
		ret = amvdec_set_canvases(sess,
					  (u32[]){ AV_SCRATCH_0, AV_SCRATCH_G, 0 },
					  (u32[]){ 4, 4, 0 });
		if (ret)
			goto free_workspace;
		mpeg4->ready = true;
	} else {
		ret = mpeg4_prealloc_canvases(sess, mpeg4);
		if (ret)
			goto free_workspace;
	}

	/*
	 * mpeg4->ready: set true above in the continuous model (decode
	 * starts immediately with real canvases, so the first-ISR
	 * src_change block in codec_mpeg4_threaded_isr is skipped).  In the
	 * early-poweron path it stays false (kzalloc default) until resume()
	 * configures canvases and the first ISR emits the src_change event.
	 */
	sess->keyframe_found = 1;

	/* Not before the last failure: a stop then finds what is freed here */
	sess->priv = mpeg4;

	return 0;

free_workspace:
	h263_vld_destroy(sess, mpeg4->h263_vld);
	dma_free_coherent(core->dev, SIZE_WORKSPACE, mpeg4->workspace_vaddr,
			  mpeg4->workspace_paddr);
free_mpeg4:
	kfree(mpeg4);
	return ret;
}

static void codec_mpeg4_resume(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg4 *mpeg4 = sess->priv;

	/*
	 * Reconfigure the pre-allocated canvas IDs (already written to
	 * AV_SCRATCH_0..3,G..J in start() before MPSR=1) to point at the
	 * real CAPTURE buffer DMA addresses.  Firmware's cached canvas IDs
	 * from MPSR=1 startup are still valid; only the underlying DMA
	 * targets change.
	 */
	mpeg4_reconfig_canvases_for_dst(sess, mpeg4);

	amvdec_write_dos(core, MP4_PIC_WH,
			 (sess->width << 16) | sess->height);

	mpeg4->ready = true;
}

static int codec_mpeg4_stop(struct amvdec_session *sess)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;
	struct amvdec_core *core = sess->core;

	/*
	 * The mailbox interrupt is masked.  Wait for a handler that was already
	 * running: it takes harvest_lock, and a restart frees sess->priv.
	 */
	synchronize_irq(core->irq);

	mpeg4_free_canvases(mpeg4, core);

	h263_vld_destroy(sess, mpeg4->h263_vld);
	mpeg4->h263_vld = NULL;

	if (mpeg4->workspace_vaddr) {
		dma_free_coherent(core->dev, SIZE_WORKSPACE,
				  mpeg4->workspace_vaddr,
				  mpeg4->workspace_paddr);
		mpeg4->workspace_vaddr = NULL;
	}

	mutex_destroy(&mpeg4->harvest_lock);

	/* Note: sess->priv is freed by vdec_stop_streaming() */
	return 0;
}

static irqreturn_t codec_mpeg4_isr(struct amvdec_session *sess)
{
	return IRQ_WAKE_THREAD;
}

/*
 * A packed reference takes the timestamp of the VOP not coded that makes up for
 * it, see codec_mpeg4_scan_input().  A stop may come before that one: then the
 * reference is the last picture, one step behind all that was fed.
 */
static void mpeg4_add_owed_ts(struct amvdec_session *sess)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;
	struct v4l2_timecode tc = { };

	if (!READ_ONCE(sess->should_stop) || !READ_ONCE(mpeg4->ts_owed))
		return;

	WRITE_ONCE(mpeg4->ts_owed, false);
	if (!amvdec_add_ts(sess, sess->last_ts_added + sess->ts_step, tc, 0, 0,
			   true))
		amvdec_claim_ts(sess, false);
}

/*
 * The firmware reports pictures in display order: an I or P picture only when
 * the next one is decoded, after the B pictures between them. So nothing is
 * sorted here, as in the BSP's vmpeg4.c. Its vmpeg4_multi.c does sort, for a
 * firmware that reports in decode order.
 *
 * The input is in decode order, so the timestamps must be sorted.
 */
static void mpeg4_deliver_now(struct amvdec_session *sess, int buf_idx,
			      int pic_type)
{
	/* an S-VOP is a reference as well */
	if (!amvdec_claim_ts(sess, pic_type == MPEG4_PIC_TYPE_B) &&
	    pic_type != MPEG4_PIC_TYPE_B)
		mpeg4_add_owed_ts(sess);
	amvdec_dst_buf_done_idx(sess, buf_idx, (u32)-1, V4L2_FIELD_NONE);
}

static void mpeg4_release_held(struct amvdec_session *sess)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;

	if (!mpeg4->held)
		return;

	mpeg4->held = false;
	mpeg4_deliver_now(sess, mpeg4->held_idx, mpeg4->held_type);
}

/*
 * FFmpeg up to 7.1 at least takes a drain for finished when no CAPTURE buffer
 * is queued, and does not wait for LAST.  With 8 buffers a client that is slow
 * to return them has all of them at times, and then loses the rest.  So keep
 * the newest picture of a drain here until the next one is finished: that is a
 * buffer the client still waits for.  codec_mpeg4_drain() gives out the last
 * one.  It stays in esparser_queued_bufs until then.
 *
 * Not while slots have no buffer: esparser_empty_slot_next() then feeds only
 * as many units as there are buffers to spare, and would count this one.
 *
 * harvest_lock held.
 */
static void mpeg4_deliver(struct amvdec_session *sess, int buf_idx,
			  int pic_type)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;

	mpeg4_release_held(sess);

	if (!READ_ONCE(sess->should_stop) || READ_ONCE(sess->aborted) ||
	    mpeg4->drained || READ_ONCE(sess->slots_empty)) {
		mpeg4_deliver_now(sess, buf_idx, pic_type);
		return;
	}

	mpeg4->held_idx = buf_idx;
	mpeg4->held_type = pic_type;
	mpeg4->held = true;
}

/* Pictures the firmware still owes: the held one is finished */
static int mpeg4_owed(struct amvdec_session *sess)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;

	return atomic_read(&sess->esparser_queued_bufs) -
	       READ_ONCE(mpeg4->held);
}

static irqreturn_t codec_mpeg4_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg4 *mpeg4 = sess->priv;
	u32 reg;
	u32 pic_wh, width, height;
	int buffer_index;
	int pic_type;

	amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);

	/*
	 * Before real capture buffers are available, use the first ISR
	 * to trigger a source change event. The firmware writes the
	 * detected resolution to MP4_PIC_WH.
	 */
	if (!mpeg4->ready) {
		pic_wh = amvdec_read_dos(core, MP4_PIC_WH);
		width = pic_wh >> 16;
		height = pic_wh & 0xFFFF;

		dev_dbg(core->dev,
			"MPEG4 first ISR: pic_wh=%08x (%ux%u) status=%d\n",
			pic_wh, width, height, sess->status);

		if (width && height &&
		    sess->status != STATUS_NEEDS_RESUME)
			amvdec_src_change(sess, width, height, NUM_BUFS);

		amvdec_write_dos(core, MREG_BUFFEROUT, 0);
		return IRQ_HANDLED;
	}

	/*
	 * One BUFFEROUT harvest, serialised against codec_mpeg4_drain()'s poll
	 * loop (KI-149).  Everything from the MREG_BUFFEROUT read to the
	 * clear/restart is one transaction: two readers of the same BUFFEROUT
	 * value would deliver one frame twice.
	 */
	mutex_lock(&mpeg4->harvest_lock);

	reg = amvdec_read_dos(core, MREG_BUFFEROUT);
	if (!reg)
		goto out_unlock;

	/*
	 * BUFFEROUT == 2 signals a firmware timeout / insufficient data
	 * condition (BSP: DEC_RESULT_DONE or DEC_RESULT_AGAIN).  This is
	 * not a decoded frame -- clear it.
	 */
	if (reg == MPEG4_BUFFEROUT_TIMEOUT) {
		amvdec_write_dos(core, MREG_BUFFEROUT, 0);
		goto out_unlock;
	}

	/*
	 * BUFFEROUT bits [5:3] carry the picture type (0 = I, 1 = P,
	 * 2 = B) and bits [2:0] the completed buffer -- see
	 * mpeg4_bufferout_to_buf_idx().
	 */
	pic_type = (reg >> MPEG4_BUFFEROUT_PIC_TYPE_SHIFT) &
		   MPEG4_BUFFEROUT_PIC_TYPE_MASK;
	buffer_index = mpeg4_bufferout_to_buf_idx(reg);

	mpeg4_deliver(sess, buffer_index, pic_type);

	/* The firmware waits for the clear, MC may still write the picture */
	amvdec_clock_point(core);
	amvdec_write_dos(core, MREG_BUFFEROUT, 0);

out_unlock:
	mutex_unlock(&mpeg4->harvest_lock);
	return IRQ_HANDLED;
}

/*
 * mpeg4_drain_stalled() - whether the pre-EOS drain loop can stop waiting.
 *
 * Single-instance firmware: once the client has stopped and every
 * source buffer is in the VIFIFO, the firmware can park in its input wait
 * (MPC_E 0x06da, a few hundred bytes left in the VIFIFO) with the last
 * pictures still owed.  They come out only after the drain's own EOS
 * sequence below, so waiting for esparser_queued_bufs to reach 0 first
 * spent the loop's whole 2 s timeout on every decode (KI-005 plan H.14).
 *
 * Stalled = all input fed, and for MPEG4_DRAIN_STALL_POLLS consecutive
 * polls neither a picture came out (esparser_queued_bufs unchanged; the
 * ISR and this loop both decrement it) nor the firmware read any input
 * (VLD_MEM_VIFIFO_RP unchanged).
 */
#define MPEG4_DRAIN_STALL_POLLS	10	/* x 10 ms */

struct mpeg4_drain_stall {
	int polls;
	int queued;
	u32 rp;
};

static bool mpeg4_drain_stalled(struct amvdec_session *sess,
				struct mpeg4_drain_stall *st)
{
	struct amvdec_core *core = sess->core;
	int queued = atomic_read(&sess->esparser_queued_bufs);
	u32 rp = amvdec_read_dos(core, VLD_MEM_VIFIFO_RP);

	if (READ_ONCE(sess->eos_pending) ||
	    v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx) ||
	    st->polls == 0 || queued != st->queued || rp != st->rp) {
		st->polls = 1;
		st->queued = queued;
		st->rp = rp;
		return false;
	}

	if (++st->polls <= MPEG4_DRAIN_STALL_POLLS)
		return false;

	dev_info(core->dev,
		 "MPEG4 drain: firmware idle for %d ms with %d picture(s) owed and all input fed; sending EOS now\n",
		 MPEG4_DRAIN_STALL_POLLS * 10, queued);
	return true;
}

/*
 * Is the drain still getting somewhere? Its loops give up on a firmware that
 * does nothing for 2 s, not on one that needs longer for its input: a picture
 * came out, or the firmware read on, or the client still has pictures to
 * collect before it can return a buffer (as vdec_drain_wait_queued()).
 */
struct mpeg4_drain_pos {
	int queued;
	u32 rp;
};

static bool mpeg4_drain_moved(struct amvdec_session *sess,
			      struct mpeg4_drain_pos *pos)
{
	int queued = atomic_read(&sess->esparser_queued_bufs);
	u32 rp = amvdec_read_dos(sess->core, VLD_MEM_VIFIFO_RP);
	bool moved = queued != pos->queued || rp != pos->rp ||
		     !list_empty(&sess->pending_frames) ||
		     !amvdec_cap_collected(sess);

	pos->queued = queued;
	pos->rp = rp;
	/* at a stop the firmware is halted and nobody collects any more */
	return moved && !READ_ONCE(sess->aborted);
}

/*
 * The held picture is a buffer less for the client and the firmware.  A client
 * that returns one only for a new picture would wait for ever: after this many
 * polls in which only the client could help, give it out.  In the rest of this
 * drain wait shorter, or a client that keeps 6 buffers waits so long for each
 * picture.  But longer than a QBUF may take: FFmpeg counts a buffer as queued
 * only when that is back, 66 ms were seen.
 */
#define MPEG4_HOLD_POLLS	100	/* x 10 ms */
#define MPEG4_HOLD_POLLS_NEXT	10

static void mpeg4_drain_check_held(struct amvdec_session *sess, int *polls,
				   int *limit)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;

	/* The client went on with START, and this drain with it */
	if (!READ_ONCE(sess->should_stop))
		*limit = MPEG4_HOLD_POLLS;

	if (!READ_ONCE(mpeg4->held) || !amvdec_drain_paused(sess)) {
		*polls = 0;
		return;
	}
	if (++*polls <= *limit)
		return;

	*limit = MPEG4_HOLD_POLLS_NEXT;
	*polls = 0;
	mutex_lock(&mpeg4->harvest_lock);
	mpeg4_release_held(sess);
	mutex_unlock(&mpeg4->harvest_lock);
}

/*
 * Nothing more can come: the session has ended, or the firmware is halted to be
 * started over. The restart runs in a call of the client, which collects and
 * returns no picture meanwhile, so do not wait for it. A stop of CAPTURE halts
 * the firmware too, but it goes on after that: firmware_halted is not set then.
 * Or a seek ends the drain (drain_cancel), also in a call of the client.
 */
static bool mpeg4_drain_ended(struct amvdec_session *sess)
{
	/* before BUFFEROUT, so that nothing posted until then is missed */
	return smp_load_acquire(&sess->aborted) ||
	       READ_ONCE(sess->drain_cancel) ||
	       READ_ONCE(sess->firmware_halted);
}

/*
 * codec_mpeg4_drain() - Actively drain buffered frames from the firmware.
 *
 * The MPEG-4 firmware holds reference frames internally. At end-of-stream,
 * a visual_object_sequence_end_code (0x000001B1) may trigger the firmware
 * to flush, but it does not reliably deliver all remaining frames via ISR.
 * This function actively polls MREG_BUFFEROUT to collect any frames the
 * firmware has decoded but not yet signaled.
 *
 * After polling, it sends the EOS sequence and polls again.
 */
static void codec_mpeg4_drain(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg4 *mpeg4 = sess->priv;
	u32 reg;
	int buffer_index;
	int pic_type;
	u32 eos_len;
	const u8 *eos_data;
	int attempts = 0;
	int held_polls = 0;
	int held_limit = MPEG4_HOLD_POLLS;
	bool ended;
	struct mpeg4_drain_stall stall = { .polls = 0 };
	struct mpeg4_drain_pos pos = { };

	/*
	 * KI-149: MBOX1 stays ENABLED through the drain.
	 *
	 * This used to be `ASSIST_MBOX1_MASK = 0` for the whole function, to
	 * stop the threaded ISR and this poll loop both reading the same
	 * BUFFEROUT value and delivering one frame twice
	 * (31/30 duplicates, or frames after the LAST sentinel at 29/30).  That
	 * race is real, but the mask was the wrong instrument: it makes this
	 * loop the ONLY consumer for the drain's whole duration, and this
	 * loop's recycle is gated on codec_mpeg4_can_recycle() ==
	 * !MREG_BUFFERIN (below).  A firmware wedged mid-frame never ACKs the
	 * pending release (measured frozen at MREG_BUFFERIN = 0xfffffff7 with
	 * SCRATCH_D = 0 -- not the 0x11 no-free-buffer exit -- MBY_MBX = 0 and
	 * VIFIFO_LEVEL still GROWING 0x0e72 -> 0x1272, i.e. not input-starved),
	 * so recycle is dead for the rest of the drain and decode stops.
	 *
	 * That is only a corner case for a self-paced client, but a client that
	 * issues DEC_CMD_STOP early runs its whole decode in here: gst sends it
	 * 25.6 ms after STREAMON_CAP and then spends 4.599 s in this drain.
	 * Measured medians over 30 VOPs on G12B, same driver/firmware/clip:
	 * self-paced tool 18, gst paced (~30 fps) 16, gst unpaced 4.
	 *
	 * The double-update race is now handled where it lives -- a mutex over
	 * the harvest transaction (mpeg4->harvest_lock), taken by both this
	 * loop and the threaded ISR -- so the ISR can keep delivering and
	 * recycling during the drain.
	 */
	dev_info(core->dev,
		 "KI149-DRAIN-v2: MBOX1 kept enabled; harvest serialised by mutex (queued=%d)\n",
		 atomic_read(&sess->esparser_queued_bufs));

	/*
	 * Pre-EOS active drain: poll BUFFEROUT to pick up any frames
	 * the firmware decoded but the ISR hasn't serviced yet.
	 * 200 iterations * 10ms = 2s without any progress, or as soon as it
	 * has stalled with all input fed (mpeg4_drain_stalled()).
	 *
	 * The drain never releases a buffer it delivers: the client's
	 * re-QBUF does (vdec_queue_recycle -> vdec_recycle_thread ->
	 * codec_mpeg4_recycle).  Releasing it here as well frees it while the
	 * client still holds it, so the firmware may decode the next picture
	 * into it (G12B, KI-005 plan H.13).
	 */
	mutex_lock(&mpeg4->harvest_lock);
	mpeg4->drained = false;
	mutex_unlock(&mpeg4->harvest_lock);

	while ((amvdec_drain_feeding(sess) || mpeg4_owed(sess) > 0) &&
	       attempts++ < 200) {
		/*
		 * The harvest is a transaction against the threaded ISR, which
		 * is now live during the drain (KI-149).  Held only across the
		 * harvest, never across the sleep below.
		 *
		 * "ended" is read before BUFFEROUT, so that nothing posted
		 * until then is missed.
		 */
		ended = mpeg4_drain_ended(sess);
		mutex_lock(&mpeg4->harvest_lock);

		reg = amvdec_read_dos(core, MREG_BUFFEROUT);
		if (reg) {
			if (reg != MPEG4_BUFFEROUT_TIMEOUT) {
				pic_type = (reg >> MPEG4_BUFFEROUT_PIC_TYPE_SHIFT) &
					   MPEG4_BUFFEROUT_PIC_TYPE_MASK;
				buffer_index = mpeg4_bufferout_to_buf_idx(reg);
				mpeg4_deliver(sess, buffer_index, pic_type);
			}
			amvdec_clock_point(core);
			amvdec_write_dos(core, MREG_BUFFEROUT, 0);
			mutex_unlock(&mpeg4->harvest_lock);
			continue;
		}
		mutex_unlock(&mpeg4->harvest_lock);
		/*
		 * The session has ended and its firmware is halted, or will be
		 * at once: what it had posted is taken above.
		 */
		if (ended)
			goto done;
		mpeg4_drain_check_held(sess, &held_polls, &held_limit);
		if (amvdec_drain_paused(sess)) {
			attempts = 0;
			stall.polls = 0;
		} else if (mpeg4_drain_stalled(sess, &stall)) {
			break;
		}
		if (mpeg4_drain_moved(sess, &pos))
			attempts = 0;
		usleep_range(10000, 11000);
	}

	if (mpeg4_owed(sess) <= 0 || READ_ONCE(sess->drain_cancel))
		goto done;

	/*
	 * Send visual_object_sequence_end_code to trigger firmware flush
	 * of any internally buffered reference frames.
	 */
	eos_data = sess->fmt_out->codec_ops->eos_sequence(&eos_len);
	esparser_queue_eos(core, eos_data, eos_len);
	usleep_range(5000, 6000);

	/*
	 * Poll BUFFEROUT for EOS-flushed frames.
	 * Max 200 iterations * 10ms = 2s without any progress.
	 */
	attempts = 0;
	while (attempts++ < 200) {
		if (mpeg4_owed(sess) <= 0)
			break;

		ended = mpeg4_drain_ended(sess);
		/* Same harvest transaction as the pre-EOS loop (KI-149). */
		mutex_lock(&mpeg4->harvest_lock);

		reg = amvdec_read_dos(core, MREG_BUFFEROUT);
		if (!reg) {
			mutex_unlock(&mpeg4->harvest_lock);
			if (ended)
				break;
			mpeg4_drain_check_held(sess, &held_polls, &held_limit);
			if (mpeg4_drain_moved(sess, &pos) ||
			    amvdec_drain_paused(sess))
				attempts = 0;
			usleep_range(10000, 11000);
			continue;
		}

		if (reg != MPEG4_BUFFEROUT_TIMEOUT) {
			pic_type = (reg >> MPEG4_BUFFEROUT_PIC_TYPE_SHIFT) &
				   MPEG4_BUFFEROUT_PIC_TYPE_MASK;
			buffer_index = mpeg4_bufferout_to_buf_idx(reg);
			mpeg4_deliver(sess, buffer_index, pic_type);
		}
		amvdec_clock_point(core);
		amvdec_write_dos(core, MREG_BUFFEROUT, 0);
		mutex_unlock(&mpeg4->harvest_lock);
	}

done:
	mutex_lock(&mpeg4->harvest_lock);
	mpeg4_release_held(sess);
	mpeg4->drained = true;
	mutex_unlock(&mpeg4->harvest_lock);

	/*
	 * The MPEG4 firmware may not flush all frames on EOS (similar to
	 * the MPEG12 firmware limitation). Force the queued counter to
	 * zero so the post-drain wait doesn't stall.
	 */
	if (atomic_read(&sess->esparser_queued_bufs) > 0) {
		dev_dbg(core->dev,
			"MPEG4 drain: forcing queued count from %d to 0\n",
			atomic_read(&sess->esparser_queued_bufs));
		atomic_set(&sess->esparser_queued_bufs, 0);
	}

	/*
	 * Assert MBOX1 enabled.  It is no longer masked on entry (KI-149), but
	 * codec_mpeg4_drain() is also reachable from vdec_poweroff(), which
	 * masks it before calling us; keep the write so the register state on
	 * exit is deterministic either way.
	 */
	amvdec_write_dos(core, ASSIST_MBOX1_MASK, 1);
}

/*
 * Clear VLD_STATUS_CTRL after firmware start.
 *
 * The MPEG4 firmware main loop at AMRISC 0x06b1 does
 *   bandi r2, 1, +5  ->  06b6
 * i.e. "if VLD bit 0 (busy) is set, skip frame processing".  In the
 * V4L2 M2M flow, the esparser writes stream data to the VIFIFO BEFORE
 * MPSR=1, so the VLD hardware starts processing and leaves bit 0 set.
 * The firmware's polling loop then sees VLD busy on every iteration
 * and never enters the frame processing path at 0x06b9.
 *
 * This is the same root cause as KI-AVS (commit 26294cb30cec fixed
 * AVS by NOPing the busy check in the firmware binary; ff3944582428
 * switched to clearing VLD_STATUS_CTRL in post_start instead).  Use
 * the same post_start approach here so no firmware patch is needed.
 *
 * Clear must run AFTER MPSR=1 (firmware running).  post_start is
 * invoked after vdec_1_start has written MPSR=1 and enabled MBOX1.
 */
static void codec_mpeg4_post_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	amvdec_write_dos(core, VLD_STATUS_CTRL, 0);
}

/*
 * Behind the end sequence the firmware decodes nothing more. Halt it, so that
 * a start command starts it over before new input goes in, as in H.264.
 */
static void codec_mpeg4_drain_finalize(struct amvdec_session *sess)
{
	if (READ_ONCE(sess->aborted) || sess->firmware_halted)
		return;

	amvdec_vdec1_halt_firmware(sess->core);
	sess->firmware_halted = 1;
}

struct amvdec_codec_ops codec_mpeg4_ops = {
	.start = codec_mpeg4_start,
	.post_start = codec_mpeg4_post_start,
	.stop = codec_mpeg4_stop,
	.resume = codec_mpeg4_resume,
	.isr = codec_mpeg4_isr,
	.threaded_isr = codec_mpeg4_threaded_isr,
	.can_recycle = codec_mpeg4_can_recycle,
	.recycle = codec_mpeg4_recycle,
	.recycle_slot = codec_mpeg4_recycle_slot,
	/*
	 * DEC_CMD_STOP queues the end-of-sequence code right behind the last
	 * access unit (vdec_decoder_cmd, KI-172 ordering).  The firmware ends
	 * the last picture and flushes the pictures it holds only on that
	 * code, so without it the drain below waits for pictures nothing will
	 * release until its own EOS (KI-005 plan H.15).  The drain still sends
	 * one if pictures remain owed.
	 */
	.eos_sequence = codec_mpeg4_eos_sequence,
	.scan_input = codec_mpeg4_scan_input,
	.drain = codec_mpeg4_drain,
	.drain_finalize = codec_mpeg4_drain_finalize,
	.seek_restarts = true,
	.replay_input = true,
	.waits_for_client = codec_mpeg4_waits_for_client,
};

/*
 * gxl_h263.bin reads a host-parsed stream (KI-065): every buffer goes
 * through the H.263 VLD in codec_h263_vld.c on its way to the esparser.
 */
static int codec_h263_transcode(struct amvdec_session *sess, const u8 *in,
				u32 in_len, struct amvdec_transcoded *out)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;

	if (!mpeg4 || !mpeg4->h263_vld)
		return -EAGAIN;
	return h263_vld_transcode(sess, mpeg4->h263_vld, in, in_len, out);
}

/*
 * The firmware reports a picture when it reads the next picture-start word
 * and waits for more than 1 KiB in the VIFIFO before each MB, so the last
 * picture needs a start word and padding behind it.
 */
static const u8 *codec_h263_eos_sequence(u32 *len)
{
	*len = ARRAY_SIZE(h263_vld_eos_sequence);
	return h263_vld_eos_sequence;
}

/*
 * No post_start: its VLD_STATUS_CTRL = 0 after MPSR = 1 cost gxl_h263.bin
 * the first picture, so every P picture of the first GOP predicted from an
 * empty reference (SM1, KI-065: pictures 0-9 at 5 dB with it, 30/30 at
 * 71.29-73.83 dB without).  The firmware arms the VLD itself.
 */
static struct amvdec_codec_ops codec_h263_ops = {
	.start = codec_mpeg4_start,
	.stop = codec_mpeg4_stop,
	.resume = codec_mpeg4_resume,
	.isr = codec_mpeg4_isr,
	.threaded_isr = codec_mpeg4_threaded_isr,
	.can_recycle = codec_mpeg4_can_recycle,
	.recycle = codec_mpeg4_recycle,
	.recycle_slot = codec_mpeg4_recycle_slot,
	.transcode = codec_h263_transcode,
	.eos_sequence = codec_h263_eos_sequence,
	.drain = codec_mpeg4_drain,
	.drain_finalize = codec_mpeg4_drain_finalize,
	.seek_restarts = true,
	.replay_input = true,
	.waits_for_client = codec_mpeg4_waits_for_client,
};

static int __init codec_mpeg4_mod_init(void)
{
	int ret;

	h263_vld_init();

	ret = amvdec_register_codec(V4L2_PIX_FMT_MPEG4, &codec_mpeg4_ops);
	if (ret)
		return ret;

	ret = amvdec_register_codec(V4L2_PIX_FMT_H263, &codec_h263_ops);
	if (ret) {
		amvdec_unregister_codec(V4L2_PIX_FMT_MPEG4, &codec_mpeg4_ops);
		return ret;
	}

	return 0;
}

static void __exit codec_mpeg4_mod_exit(void)
{
	amvdec_unregister_codec(V4L2_PIX_FMT_H263, &codec_h263_ops);
	amvdec_unregister_codec(V4L2_PIX_FMT_MPEG4, &codec_mpeg4_ops);
}

module_init(codec_mpeg4_mod_init);
module_exit(codec_mpeg4_mod_exit);
MODULE_DESCRIPTION("Meson VDEC MPEG-4/H.263 codec");
MODULE_LICENSE("GPL");
