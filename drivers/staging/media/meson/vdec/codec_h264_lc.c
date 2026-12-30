// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 Libre Computer
 * Author: Da Xue <da@libre.computer>
 *
 * === TEMPLATE, NOT A LIVE FILE ===
 *
 * This is a skeleton for the LC stateless H.264 decoder driver.
 * It lives in the amlogic/ design repo (not the kernel tree) until
 * M2 bringup copies it into
 * `drivers/staging/media/meson/vdec/codec_h264_lc.c` via a
 * worktree operation.
 *
 * Scope: SKELETON ONLY. Struct layout, codec_ops stubs, module
 * registration. No actual V4L2 Request API param handling yet --
 * that lands per-overlay during M4 bringup.
 *
 * Parallels: codec_mpeg12_lc.c (MPEG-1/2 LC driver) which
 * shipped on linux-6.12.y-lc via commit 14bf1286cef1 (2026-04-18).
 *
 * Firmware protocol: uses LMEM DMA for per-frame params (not direct
 * scratch register writes like MPEG-1/2). H.264 has ~40+ ctrl words
 * per slice; the LMEM window 0x100-0x1EF holds them per
 * h264-firmware-design.md §3.
 *
 * Command protocol (same as MPEG-1/2 LC):
 *   Driver packs params into DMA-coherent buffer, programs
 *   LMEM_DMA_ADR/COUNT/CTRL, then writes AV_SCRATCH_9 = 1.
 *   Firmware decodes one slice, writes AV_SCRATCH_9 = 2, fires
 *   MBOX1 IRQ. Firmware loops back to wait for next cmd.
 *
 * H.264 is SLICE-granular: one V4L2 Request = one slice, not one
 * frame. Multiple slices per frame mean multiple Requests. Driver
 * aggregates slices into a frame before dst_buf_done per
 * LAST_SLICE flag in LMEM[0x101] bit 11.
 *
 * Firmware: lc_<plat>_h264.bin (GXL / G12A+ binary families).
 * Built from lc_h264.S. Loaded per-session via request_firmware;
 * driver does the IMEM initial load (16 KiB) + stages the 36-KiB
 * mc region for runtime overlay swaps per §11 of the design spec.
 */

#include <media/v4l2-mem2mem.h>
#include <media/v4l2-ctrls.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include <linux/moduleparam.h>

#include "codec_h264_lc.h"
#include "dos_regs.h"
#include "vdec_helpers.h"

/*
 * decode_after_feed: send LC_CMD_DECODE from set_dst_buf, after the slice is
 * in the VIFIFO, the parser's VLD_STATUS_CTRL = 2 re-arm and the EOS NAL
 * (vdec_stateless_feed_one), instead of from pre_queue, before the copy.
 *
 * Sent from pre_queue, the command can reach the firmware before any of the
 * slice is in the VIFIFO. The VLD then scans an empty FIFO, retires one MB
 * and reports DONE with status 0 (VLD FSM 0xb, VLD_DECODE_STATUS 0xab,
 * VIFIFO WP still at the slice start), and the CAPTURE buffer goes out
 * holding whatever it held before; or the firmware never reports DONE and
 * the session stalls. Hence the default.
 *
 * The session's first slice is the exception: it still goes from pre_queue.
 * Fed before its command, that slice alone fails the same way, every time,
 * while every later slice decodes; skipping the firmware's session-start
 * VIFIFO init or aligning the VLD on that slice does not change it, so the
 * cause is open.
 *  Writable at run time: 0 sends every command from pre_queue.
 */
static bool decode_after_feed = true;
module_param(decode_after_feed, bool, 0644);
MODULE_PARM_DESC(decode_after_feed,
		 "send the decode command after the feed completes, from the session's second slice (default 1)");

/*
 * irb_seed / irb_dump: a host-side read of the intra row buffer, the two
 * 16 KiB banks at workspace + 0x1B0000 / + 0x1B4000 that the firmware points
 * NEXT_INTRA_DMA_ADDRESS into (see SIZE_WORKSPACE). irb_seed 0..255 fills both
 * banks with that byte at session start (-1, the default, leaves the zeroed
 * allocation); irb_dump prints, at the first frame's first DONE, how many bytes
 * differ from the seed per bank, the first 128 bytes of each bank, and the
 * offsets of the first byte runs given in irb_find (hex, up to 4 bytes).
 * Debug only, read at run time.
 *
 */
#define H264_IRB_OFF		0x1b0000
#define H264_IRB_SIZE		0x8000
static int irb_seed = -1;
module_param(irb_seed, int, 0644);
MODULE_PARM_DESC(irb_seed, "fill the intra row buffer with this byte at start (-1 = off)");
static bool irb_dump;
module_param(irb_dump, bool, 0644);
MODULE_PARM_DESC(irb_dump, "dump the intra row buffer at the first frame's DONE");
static bool ws_dump;
module_param(ws_dump, bool, 0644);
MODULE_PARM_DESC(ws_dump, "at stop, report the DC/AC ring region and the VIFIFO tail");
static uint ws_dump_len = 128;
module_param(ws_dump_len, uint, 0644);
MODULE_PARM_DESC(ws_dump_len, "bytes of the DC/AC ring ws_dump prints (default 128, at most 64 KiB)");
static uint irb_find = 0x514f211d;
module_param(irb_find, uint, 0644);
MODULE_PARM_DESC(irb_find, "4-byte run (big-endian hex) to locate in the dump");

/* LMEM DMA base size: 4 KiB (2048 x 16-bit words) */
#define H264_LMEM_SIZE		SZ_4K

/*
 * Firmware mc region (DMA-coherent): 36 KiB total, same layout as
 * BSP vmh264.c:6215-6241 (ucode_copy) for compatibility. Only 3 of
 * the 5 slots are actively DMA'd by the LC firmware (HEADER,
 * DATA, SLICE); MMCO and LIST are zero-filled per §11.7 of the
 * design spec.
 */
#define H264_MC_TOTAL_SIZE	(SZ_32K + SZ_4K)	/* 36 KiB */
#define H264_MC_OFFSET_HEADER	0x0000
#define H264_MC_OFFSET_DATA	0x1000
#define H264_MC_OFFSET_MMCO	0x2000	/* zero-fill, LC v1 unused */
#define H264_MC_OFFSET_LIST	0x3000	/* zero-fill, LC v1 unused */
#define H264_MC_OFFSET_SLICE	0x4000
#define H264_MC_OFFSET_MAIN	0x5000	/* resident region source */

/* MC weighted-prediction registers (AMRISC CR 0x0940-0x0942 << 2) */
#define H264_MC_MPORT_CTRL	0x2500
#define H264_MC_MPORT_DAT	0x2504
#define H264_MC_WT_PRED_CTRL	0x2508

/*
 * Scratch register assignments (match lc_h264.S).
 *
 * No ABI handshake register (R1 dissolved 2026-04-22): the driver
 * already knows what firmware it loaded via request_firmware() +
 * amvdec_fw_identify() (KI-100 SHA256 match against fw_versions[]).
 * Firmware echoing a version number back would be tautological and
 * add a boot race. The version/quirks map lives in h264_fw_versions.
 */
#define LC_REG_CMD		AV_SCRATCH_9	/* command/status */
#define LC_REG_SLICE_INFO	AV_SCRATCH_E	/* per-slice locator (§8g addendum) */
#define LC_REG_ERROR		AV_SCRATCH_F	/* error code (§8g taxonomy) */
#define LC_REG_MC_BASE	AV_SCRATCH_G	/* mc region DMA base (firmware r25) */

/* AV_SCRATCH_9 protocol values (match lc_h264.S) */
#define LC_CMD_IDLE		0
#define LC_CMD_DECODE	1
#define LC_CMD_DONE		2
#define LC_CMD_ABORT		3

/*
 * Per-session state for the LC H.264 codec. Allocated at start,
 * freed at stop. Stored in sess->priv.
 */
struct codec_h264_lc {
	void	  *mc_vaddr;		/* DMA-coherent firmware mc region (36 KiB) */
	dma_addr_t mc_paddr;		/* Physical/DMA address for firmware r25 */

	void	  *lmem_vaddr;		/* DMA-coherent LMEM param buffer */
	dma_addr_t lmem_paddr;

	void	  *workspace_vaddr;	/* DMA-coherent workspace (CO_MV + scratch) */
	dma_addr_t workspace_paddr;	/* Packed into LMEM[0x1EC-0x1EE] per §3.2 */

	void	  *comv_vaddr;		/* DMA-coherent per-picture collocated MV pool */
	dma_addr_t comv_paddr;
	u32	   comv_stride;		/* bytes per picture (ALIGN(mb_total * 96, 64)) */
	size_t	   comv_size;		/* 32 * comv_stride */

	/* Per-frame aggregation across multi-slice requests. */
	u32	   slice_count;		/* slices received this frame */
	u32	   current_canvas;	/* output canvas for the frame-in-progress */
	bool	   frame_in_progress;	/* set between FIRST_SLICE and LAST_SLICE */
	bool	   last_slice;		/* current slice is final slice of frame */

	/* decode_after_feed: pre_queue succeeded, set_dst_buf owes the command */
	bool	   decode_pending;
	/* a decode command has gone to the firmware in this session */
	bool	   decode_sent;

	/* by vb2 index: V << 16 | U << 8 | Y canvas, 0 = none yet, and its memory */
	u32	   canvases[32];
	dma_addr_t canvas_y[32];
	dma_addr_t canvas_uv[32];
	/* Last decoded picture structure per capture buffer (1=top, 2=bot, 3=frame) */
	u8	   cap_pic_struct[32];

	/*
	 * Persistent ANC/H264_BUFFER_INFO slot -> reference_ts map (0 = free).
	 * Collocated MV buffers (VLD_C38/C39) record the slot index of each
	 * reference picture; keeping a picture at the same slot across frames
	 * until evicted from the DPB prevents B-slice temporal-direct lookups
	 * from shifting when older references are dropped.
	 */
	u64	   dpb_slot_ts[V4L2_H264_NUM_DPB_ENTRIES];
	bool	   dpb_slot_used[V4L2_H264_NUM_DPB_ENTRIES];

	/* what the engine's scaling lists were last set from */
	struct v4l2_ctrl_h264_scaling_matrix scaling;
	u32	   scaling_flags;

	/* irb_dump: the first DONE has been dumped */
	bool	   irb_dumped;
};

static void codec_h264_lc_irb_dump(struct amvdec_session *sess,
				   struct codec_h264_lc *h264)
{
	struct amvdec_core *core = sess->core;
	const u8 *irb = (const u8 *)h264->workspace_vaddr + H264_IRB_OFF;
	u8 want[4] = { irb_find >> 24, irb_find >> 16, irb_find >> 8, irb_find };
	u8 seed = irb_seed < 0 ? 0 : irb_seed;
	u32 diff[2] = { 0, 0 }, hits = 0, i;

	if (h264->irb_dumped || !irb_dump)
		return;
	h264->irb_dumped = true;
	for (i = 0; i < H264_IRB_SIZE; i++)
		diff[i >= H264_IRB_SIZE / 2] += irb[i] != seed;
	dev_info(core->dev, "h264 lc: IRB seed=%d differ bank0=%u bank1=%u\n",
		 irb_seed, diff[0], diff[1]);
	for (i = 0; i + 4 <= H264_IRB_SIZE && hits < 8; i++) {
		if (!memcmp(irb + i, want, 4)) {
			dev_info(core->dev, "h264 lc: IRB find %08x at %#x\n",
				 irb_find, i);
			hits++;
		}
	}
	dev_info(core->dev, "h264 lc: IRB find %08x hits=%u\n", irb_find, hits);
	print_hex_dump(KERN_INFO, "IRB0 ", DUMP_PREFIX_OFFSET, 32, 1,
		       irb, 128, false);
	print_hex_dump(KERN_INFO, "IRB1 ", DUMP_PREFIX_OFFSET, 32, 1,
		       irb + H264_IRB_SIZE / 2, 128, false);
}

/*
 * H.264 workspace size: CO_MV (collocated motion vectors for B-frame
 * temporal direct mode) + slice-data scratch.
 *
 * CO_MV requirement: one MV pair per MB of prev picture. For Level 5.1
 * (4096x2304 = 36864 MBs) at 96 B/MB per BSP vmh264.c MB_MV_SIZE,
 * that's ~3.3 MB of MV storage per ref. Scratch is ~256 KiB.
 *
 * The firmware also addresses its per-MB DMA targets relative to this
 * base, BSP-style: the BSP firmware's r52 is (workspace - 0x1000000), and
 * it places the MC row buffers at r52 + 0x011B0000 / 0x011B4000 (workspace
 * + 0x1B0000 / + 0x1B4000) and the DC/AC ring at ([0x9a] = 4096) << 12 +
 * r52 (workspace + 0). So the allocation covers at least what the
 * stateful driver allocates for the same firmware layout (codec_h264.c
 * SIZE_WORKSPACE 0x1ee000). Still to do: size it from max_mb_total.
 */
#define SIZE_WORKSPACE		0x1ee000

/*
 * The canvas word of a CAPTURE buffer, pointed at the memory the buffer has
 * now.  An index can get other memory while streaming: by VIDIOC_REMOVE_BUFS
 * and VIDIOC_CREATE_BUFS, or by an import of another dma-buf.
 *
 * Returns 0xFF if there is no canvas for it.
 */
static u32 get_dst_canvas(struct amvdec_session *sess, struct vb2_buffer *vb)
{
	struct codec_h264_lc *h264 = sess->priv;
	u32 idx = vb->index;
	dma_addr_t y, uv;

	if (idx >= ARRAY_SIZE(h264->canvases))
		return 0xff;

	if (!h264->canvases[idx] &&
	    amvdec_alloc_dst_canvas(sess, &h264->canvases[idx]))
		return 0xff;

	amvdec_nv12_addr(vb, amvdec_buf_width(sess) * amvdec_buf_height(sess),
			 &y, &uv);
	if (y != h264->canvas_y[idx] || uv != h264->canvas_uv[idx]) {
		amvdec_move_dst_canvas(sess, vb, h264->canvases[idx]);
		h264->canvas_y[idx] = y;
		h264->canvas_uv[idx] = uv;
	}

	return h264->canvases[idx];
}

/*
 * Resolve a V4L2 Request reference_ts to a firmware canvas ID.
 * Mirrors codec_mpeg12_lc.c:get_ref_canvas but extended for the
 * full H.264 DPB (16 slots).
 *
 * Returns 0xFF if no capture buffer matches the timestamp -- the
 * firmware treats this as an empty DPB slot.
 */
static u32 resolve_ref_canvas(struct amvdec_session *sess, u64 reference_ts)
{
	struct vb2_queue *cap_q = &sess->m2m_ctx->cap_q_ctx.q;
	struct vb2_buffer *vb;

	vb = vb2_find_buffer(cap_q, reference_ts);
	if (!vb)
		return 0xff;

	return get_dst_canvas(sess, vb);
}

/*
 * Pack H.264 scaling matrices into LMEM[0x1A0..0x1E7].
 *
 * H.264 4:2:0 has up to 6 4x4 lists (intra/inter Y/Cb/Cr) + 2 8x8
 * lists (intra/inter Y). 4x4 entries are 8-bit; 8x8 entries are 8-bit.
 *
 * Per h264-firmware-design.md §3.2:
 *   0x1A0-0x1DF  scaling_4x4[0..3]  (first 4 lists)
 *   0x1E0-0x1E7  scaling_4x4[4..5]  (last 2 lists)
 *   0x1E8        scaling_8x8_present bitmask (bit 0,1 = list 0/1)
 *   8x8 lists    passed via workspace DMA region (not in LMEM)
 *
 * KNOWN_UNKNOWN: the spec is ambiguous about 4x4 packing density.
 * §3.2 implies the first 4 lists use 64 LMEM words for 4x16 entries
 * (1-per-word), while the last 2 use 8 words for 2x16 entries
 * (2-per-word). That asymmetry doesn't match any plausible firmware
 * read pattern; likely a spec bug. Verify against BSP firmware at
 * M4 bringup -- probably all 6 lists use 2-per-word = 48 total
 * LMEM words (6 * 8), freeing 40 words for 8x8 entries inline.
 *
 * Returns 0 on success, negative on error.
 */
/*
 * Flag bits at LMEM[0x101] (match h264-firmware-design.md §3.1).
 */
#define H264_FLAG_CABAC			BIT(0)	/* 0 = CAVLC */
#define H264_FLAG_WEIGHTED_PRED		BIT(1)
#define H264_FLAG_TRANSFORM_8X8		BIT(2)
#define H264_FLAG_SCALING_MATRIX_PRESENT BIT(3)
#define H264_FLAG_MVC_DEPENDENT		BIT(4)
#define H264_FLAG_INTERLACED		BIT(5)
#define H264_FLAG_MBAFF			BIT(6)
#define H264_FLAG_IDR			BIT(7)
#define H264_FLAG_SLICE_TYPE_SHIFT	8	/* bits [11:8] */
#define H264_FLAG_SLICE_TYPE_MASK	(0xfU << 8)
/*
 * Bits 12-13 allocated by driver for per-slice aggregation tracking
 * (§5.1 slice-granular state machine). Firmware doesn't use them
 * itself but includes them in slice_info echoed back at completion.
 * Spec §3.1 said bits 12-15 reserved; bits 14-15 still reserved.
 */
#define H264_FLAG_FIRST_SLICE		BIT(12)
#define H264_FLAG_LAST_SLICE		BIT(13)
#define H264_FLAG_NO_DIRECT_8X8		BIT(14)	/* SPS direct_8x8_inference_flag == 0 */

/*
 * required_blocks bitmask for LMEM[0x108] per architecture §8f.
 * H.264 always needs VLD, IQIDCT, MC, DBLK, MCRCC, VIFIFO. PSCALE
 * off (not an MJPEG codec).
 *
 * M2 prerequisite: dos_regs.h currently only defines
 * `DOS_GCLK_EN0_VDEC1 = 0x3ff` as the blanket VDEC1 block mask.
 * Individual per-block bits (VLD, IQIDCT, etc.) are NOT defined.
 * Skeleton uses the blanket mask for simplicity. M2 should either:
 *   (a) add per-block bit defines to dos_regs.h + flip this to
 *       (VLD|IQIDCT|MC|DBLK|MCRCC|VIFIFO), leaving PSCALE off
 *   (b) accept 0x3ff (all blocks on) as a minor power cost for
 *       ~5% PSCALE gate overhead in H.264 sessions
 * Recommend (a); bit positions from lc_sm1_vdec1.S comments.
 */
#define H264_REQUIRED_BLOCKS	DOS_GCLK_EN0_VDEC1	/* 0x3ff (all VDEC1) */

/*
 * LMEM DMA registers for per-slice param push. dos_regs.h defines
 * LMEM_DMA_CTRL but not the ADR/COUNT siblings. M2 prerequisite:
 * add both to dos_regs.h as part of the LC H.264 patch series.
 * Addresses follow the adjacent DOS offset convention.
 */
#ifndef LMEM_DMA_ADR
#define LMEM_DMA_ADR		0x0d44		/* DOS byte */
#endif
#ifndef LMEM_DMA_COUNT
#define LMEM_DMA_COUNT		0x0d48
#endif

/*
 * Pack a 16-bit value at logical LMEM word index `idx` (relative to
 * the LMEM_DMA target base, which the driver sets to LMEM[0x100]).
 *
 * The hardware LMEM_DMA does an 8-byte (64-bit) endian-swap during
 * transfer.  Within each 8-byte chunk, the four 16-bit LMEM words
 * land in this order from the source u32 array `ws`:
 *   LMEM[chunk*4 + 0] = high16(ws[chunk*2 + 1])
 *   LMEM[chunk*4 + 1] = low16 (ws[chunk*2 + 1])
 *   LMEM[chunk*4 + 2] = high16(ws[chunk*2 + 0])
 *   LMEM[chunk*4 + 3] = low16 (ws[chunk*2 + 0])
 * Empirically characterized 2026-04-24 via M0.4 libre-fw-probe sweep
 * on SM1; full bit-field encoding in
 * the design notes.
 */
static inline void lmem_put16(u32 *ws, int idx, u16 val)
{
	int chunk = idx / 4;
	int pos = idx % 4;
	int ws_idx = chunk * 2 + (pos < 2 ? 1 : 0);
	bool hi = (pos == 0 || pos == 2);

	if (hi)
		ws[ws_idx] = (ws[ws_idx] & 0xffffU) | ((u32)val << 16);
	else
		ws[ws_idx] = (ws[ws_idx] & 0xffff0000U) | val;
}

/*
 * Pack V4L2 H.264 controls into LMEM[0x100..0x1EF] per
 * h264-firmware-design.md §3. Driver writes this buffer then
 * triggers LMEM DMA; firmware reads from its LMEM view.
 *
 * All LMEM words are 16-bit in hardware. Use lmem_put16(ws, idx, val)
 * to write `val` at LMEM[0x100 + idx] -- the helper handles the
 * 64-bit endian swap that LMEM_DMA performs in transit.
 *
 * NOTE: the legacy direct `lmem[idx] = val` writes (treating lmem as
 * a 32-bit-per-word array) DO NOT land where the firmware expects
 * after the endian swap.  Code below uses lmem_put16 for everything
 * the firmware reads at LC_CMD_DECODE.
 */
static void codec_h264_lc_write_wt_list(struct amvdec_core *core, u32 mport_base,
					const struct v4l2_h264_weight_factors *wf,
					int count, bool mono)
{
	int i;

	amvdec_write_dos(core, H264_MC_MPORT_CTRL, mport_base);
	for (i = 0; i < count; i++) {
		u32 w_y  = (((u32)wf->luma_weight[i] & 0x1ffU) << 8) |
			   ((u32)wf->luma_offset[i] & 0xffU);
		u32 w_cb = (((u32)wf->chroma_weight[i][0] & 0x1ffU) << 8) |
			   ((u32)wf->chroma_offset[i][0] & 0xffU);
		u32 w_cr = (((u32)wf->chroma_weight[i][1] & 0x1ffU) << 8) |
			   ((u32)wf->chroma_offset[i][1] & 0xffU);

		/*
		 * A 4:0:0 stream has no chroma weights and clients leave them
		 * at 0, but the engine predicts the grey chroma planes too: a
		 * weight of 1, as the denominator is then 0.
		 */
		if (mono) {
			w_cb = 1U << 8;
			w_cr = 1U << 8;
		}

		amvdec_write_dos(core, H264_MC_MPORT_DAT, w_y);
		amvdec_write_dos(core, H264_MC_MPORT_DAT, w_cb);
		amvdec_write_dos(core, H264_MC_MPORT_DAT, w_cr);
	}
}

/* IQIDCT scaling matrix registers (CR 0x0e02 / 0x0e03 << 2) */
#define H264_INTRA_QUANT_MATRIX		0x3808
#define H264_NON_I_QUANT_MATRIX		0x380c

static const u8 h264_zigzag_4x4[16] = {
	0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15,
};

static const u8 h264_zigzag_8x8[64] = {
	 0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

#define H264_SCALING_PPS_FLAGS	(V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED | \
				 V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT)

/* Does this slice's PPS set something else than what the engine has? */
static bool codec_h264_lc_scaling_changed(struct amvdec_session *sess,
					  const struct v4l2_ctrl_h264_pps *pps)
{
	struct codec_h264_lc *h264 = sess->priv;
	struct v4l2_ctrl *ctrl;

	if ((pps->flags & H264_SCALING_PPS_FLAGS) != h264->scaling_flags)
		return true;
	if (!(pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT))
		return false;

	ctrl = v4l2_ctrl_find(&sess->ctrl_handler,
			      V4L2_CID_STATELESS_H264_SCALING_MATRIX);
	return ctrl && memcmp(ctrl->p_cur.p, &h264->scaling, sizeof(h264->scaling));
}

static void codec_h264_lc_write_scaling_matrix(
	struct amvdec_session *sess,
	const struct v4l2_ctrl_h264_sps *sps,
	const struct v4l2_ctrl_h264_pps *pps)
{
	struct amvdec_core *core = sess->core;
	u32 vcop = amvdec_read_dos(core, VCOP_CTRL_REG) & 0x3fffU;
	u32 non_i = amvdec_read_dos(core, H264_NON_I_QUANT_MATRIX) & ~0xffffU;
	u32 iqidct = amvdec_read_dos(core, IQIDCT_CONTROL);
	struct codec_h264_lc *h264 = sess->priv;
	struct v4l2_ctrl *ctrl;
	const struct v4l2_ctrl_h264_scaling_matrix *sm;
	int i, k;

	h264->scaling_flags = pps->flags & H264_SCALING_PPS_FLAGS;

	/* Stock 0x126a-0x126d: IQIDCT_CONTROL bit 0 = constrained_intra_pred_flag */
	if (pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED)
		iqidct |= BIT(0);
	else
		iqidct &= ~BIT(0);
	amvdec_write_dos(core, IQIDCT_CONTROL, iqidct);

	if (!(pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT)) {
		amvdec_write_dos(core, VCOP_CTRL_REG, vcop);
		amvdec_write_dos(core, H264_NON_I_QUANT_MATRIX, non_i);
		return;
	}

	ctrl = v4l2_ctrl_find(&sess->ctrl_handler,
			      V4L2_CID_STATELESS_H264_SCALING_MATRIX);
	if (!ctrl || !ctrl->p_cur.p) {
		amvdec_write_dos(core, VCOP_CTRL_REG, vcop);
		amvdec_write_dos(core, H264_NON_I_QUANT_MATRIX, non_i);
		return;
	}
	sm = ctrl->p_cur.p;
	h264->scaling = *sm;

	/*
	 * Stock 0x1284-0x1291: write resolved 6x4x4 + 2x8x8 scaling lists into
	 * PPS quant matrix RAM at addr 112 (big-endian pairs in zig-zag scan
	 * order; V4L2 control provides raster order), then enable all 8 PPS
	 * lists in VCOP_CTRL_REG[22:14] with NON_I_QUANT_MATRIX[15:0] = 0.
	 */
	amvdec_write_dos(core, H264_INTRA_QUANT_MATRIX, 0x00010070U);
	for (i = 0; i < 6; i++) {
		for (k = 0; k < 16; k += 2) {
			u32 w = ((u32)sm->scaling_list_4x4[i][h264_zigzag_4x4[k]] << 8) |
				sm->scaling_list_4x4[i][h264_zigzag_4x4[k + 1]];
			amvdec_write_dos(core, H264_INTRA_QUANT_MATRIX, w);
		}
	}
	for (i = 0; i < 2; i++) {
		for (k = 0; k < 64; k += 2) {
			u32 w = ((u32)sm->scaling_list_8x8[i][h264_zigzag_8x8[k]] << 8) |
				sm->scaling_list_8x8[i][h264_zigzag_8x8[k + 1]];
			amvdec_write_dos(core, H264_INTRA_QUANT_MATRIX, w);
		}
	}
	amvdec_write_dos(core, H264_INTRA_QUANT_MATRIX, 0x00010000U);
	amvdec_write_dos(core, VCOP_CTRL_REG, vcop | (0x1ffU << 14));
	amvdec_write_dos(core, H264_NON_I_QUANT_MATRIX, non_i);
}

static void codec_h264_lc_write_pred_weights(
	struct amvdec_session *sess,
	const struct v4l2_ctrl_h264_sps *sps,
	const struct v4l2_ctrl_h264_pps *pps,
	const struct v4l2_ctrl_h264_slice_params *slice_params)
{
	struct amvdec_core *core = sess->core;
	bool mono = !sps->chroma_format_idc;
	u8 st = slice_params->slice_type % 5;
	struct v4l2_ctrl *ctrl;
	const struct v4l2_ctrl_h264_pred_weights *pw;
	u32 wt_ctrl = 0;

	if (st == V4L2_H264_SLICE_TYPE_P &&
	    (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED)) {
		ctrl = v4l2_ctrl_find(&sess->ctrl_handler,
				      V4L2_CID_STATELESS_H264_PRED_WEIGHTS);
		if (!ctrl || !ctrl->p_cur.p) {
			amvdec_write_dos(core, H264_MC_WT_PRED_CTRL, 0);
			return;
		}
		pw = ctrl->p_cur.p;
		wt_ctrl = 1 |
			  ((pw->luma_log2_weight_denom & 0xfU) << 4) |
			  (mono ? 0 : (pw->chroma_log2_weight_denom & 0xfU) << 8);
		amvdec_write_dos(core, H264_MC_WT_PRED_CTRL, wt_ctrl);
		codec_h264_lc_write_wt_list(
			core, 0x300, &pw->weight_factors[0],
			min_t(int, slice_params->num_ref_idx_l0_active_minus1 + 1, 32), mono);
		amvdec_write_dos(core, H264_MC_MPORT_CTRL,
				 amvdec_read_dos(core, H264_MC_MPORT_CTRL) & ~BIT(9));
		return;
	}

	if (st == V4L2_H264_SLICE_TYPE_B) {
		if (pps->weighted_bipred_idc == 2) {
			/* Stock 0x2124-0x2127: implicit bipred (denom=5) */
			amvdec_write_dos(core, H264_MC_WT_PRED_CTRL, 1360 | 2);
			return;
		}
		if (pps->weighted_bipred_idc == 1) {
			ctrl = v4l2_ctrl_find(&sess->ctrl_handler,
					      V4L2_CID_STATELESS_H264_PRED_WEIGHTS);
			if (!ctrl || !ctrl->p_cur.p) {
				amvdec_write_dos(core, H264_MC_WT_PRED_CTRL, 0);
				return;
			}
			pw = ctrl->p_cur.p;
			wt_ctrl = 1 |
				  ((pw->luma_log2_weight_denom & 0xfU) << 4) |
				  (mono ? 0 : (pw->chroma_log2_weight_denom & 0xfU) << 8);
			amvdec_write_dos(core, H264_MC_WT_PRED_CTRL, wt_ctrl);
			codec_h264_lc_write_wt_list(
				core, 0x300, &pw->weight_factors[0],
				min_t(int, slice_params->num_ref_idx_l0_active_minus1 + 1, 32),
				mono);
			codec_h264_lc_write_wt_list(
				core, 0x360, &pw->weight_factors[1],
				min_t(int, slice_params->num_ref_idx_l1_active_minus1 + 1, 32),
				mono);
			amvdec_write_dos(core, H264_MC_MPORT_CTRL,
					 amvdec_read_dos(core, H264_MC_MPORT_CTRL) & ~BIT(9));
			return;
		}
	}

	amvdec_write_dos(core, H264_MC_WT_PRED_CTRL, 0);
}

static int pack_lmem_params(struct amvdec_session *sess,
			    struct vb2_buffer *src_vb,
			    struct vb2_buffer *dst_vb, u32 *lmem)
{
	struct codec_h264_lc *h264 = sess->priv;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	const struct v4l2_ctrl_h264_decode_params *decode_params;
	const struct v4l2_ctrl_h264_slice_params *slice_params;
	u32 dst_canvas = get_dst_canvas(sess, dst_vb);
	u32 flags = 0;
	int i;

	sps = v4l2_ctrl_find(&sess->ctrl_handler,
			     V4L2_CID_STATELESS_H264_SPS)->p_cur.p;
	pps = v4l2_ctrl_find(&sess->ctrl_handler,
			     V4L2_CID_STATELESS_H264_PPS)->p_cur.p;
	decode_params = v4l2_ctrl_find(&sess->ctrl_handler,
				       V4L2_CID_STATELESS_H264_DECODE_PARAMS)->p_cur.p;
	slice_params = v4l2_ctrl_find(&sess->ctrl_handler,
				      V4L2_CID_STATELESS_H264_SLICE_PARAMS)->p_cur.p;

	memset(lmem, 0, H264_LMEM_SIZE);

	/* =============================================================
	 * §3.1 Codec-agnostic header (0x100..0x117)
	 * Values written via lmem_put16 -- handles 64-bit endian swap
	 * transparently. See helper above for layout.
	 * ============================================================= */
	lmem_put16(lmem, 0x00, 2);			/* 0x100: codec_id = H.264 */

	if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)
		flags |= H264_FLAG_CABAC;
	if (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED)
		flags |= H264_FLAG_WEIGHTED_PRED;
	if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
		flags |= H264_FLAG_TRANSFORM_8X8;
	if (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT)
		flags |= H264_FLAG_SCALING_MATRIX_PRESENT;
	if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY))
		flags |= H264_FLAG_INTERLACED;
	if (sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD)
		flags |= H264_FLAG_MBAFF;
	if (!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE))
		flags |= H264_FLAG_NO_DIRECT_8X8;
	if (decode_params->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC)
		flags |= H264_FLAG_IDR;
	flags |= (slice_params->slice_type & 0xf) << H264_FLAG_SLICE_TYPE_SHIFT;
	/* TODO MVC: flags |= H264_FLAG_MVC_DEPENDENT when MVC dep view active */

	/*
	 * FIRST_SLICE / LAST_SLICE flags for per-frame aggregation.
	 *
	 * FIRST_SLICE is straightforward: first_mb_in_slice == 0.
	 *
	 * LAST_SLICE is HARD. V4L2 stateless H.264 UAPI does NOT expose
	 * a "num MBs in this slice" field (verified against
	 * include/uapi/linux/v4l2-controls.h:1594 -- struct
	 * v4l2_ctrl_h264_slice_params has header_bit_size and
	 * first_mb_in_slice but nothing like num_macroblocks). So the
	 * driver cannot compute last_mb = first_mb + num_mbs at pack
	 * time -- the num_mbs information only exists in the slice
	 * bitstream, which the firmware parses.
	 *
	 * Three viable M4 strategies:
	 *   (a) Defer completion by one slice: LAST_SLICE of frame N is
	 *       detected when FIRST_SLICE of frame N+1 arrives. Driver
	 *       completes frame N's capture buffer at that point. Last
	 *       frame of stream needs EOS to flush.
	 *   (b) Track slice count in sess state + use SLICE_PARAMS
	 *       ref_pic_list to detect frame boundary heuristically.
	 *   (c) Have firmware report "mbs_processed >= mb_total" as a
	 *       per-slice completion flag in slice_info (currently
	 *       slice_info[31:16] = "MB count processed"; §5.3 already
	 *       defines it).
	 *
	 * Strategy (a) is what rkvdec and sunxi cedrus do. Strategy (c)
	 * requires firmware cooperation but is cleanest if we can add
	 * a bit to slice_info format.
	 *
	 * SKELETON assumption: single-slice streams (first_mb_in_slice
	 * == 0 AND no prior slice this frame). In that case
	 * FIRST_SLICE == LAST_SLICE == true. Set both. M4 picks one of
	 * (a)/(b)/(c) and replaces this block.
	 */
	{
		struct vb2_v4l2_buffer *src_vbuf = to_vb2_v4l2_buffer(src_vb);
		bool is_first = (slice_params->first_mb_in_slice == 0);
		bool is_last = !(src_vbuf->flags &
				 V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF);

		if (is_first)
			flags |= H264_FLAG_FIRST_SLICE;
		if (is_last)
			flags |= H264_FLAG_LAST_SLICE;
		h264->last_slice = is_last;
	}

	lmem_put16(lmem, 0x01, flags & 0xffffU);	/* 0x101: flags (low 16) */
	lmem_put16(lmem, 0x2C, slice_params->first_mb_in_slice & 0xffffU);

	lmem_put16(lmem, 0x02, sps->pic_width_in_mbs_minus1 + 1);	/* 0x102: mb_width */
	lmem_put16(lmem, 0x03,
		(sps->pic_height_in_map_units_minus1 + 1) *
		((sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ? 1 : 2));
							/* 0x103: mb_height */

	/* 0x104-0x106: output + fwd + bwd canvas.
	 *
	 * Output comes from the current dst buffer (dst_vb passed in --
	 * caller got it via v4l2_m2m_next_dst_buf; same pattern as
	 * codec_mpeg12_lc:pre_queue). fwd/bwd from the first active
	 * L0/L1 entry for P/B slices. Intra slices leave fwd/bwd=0.
	 */
	{
		if (dst_canvas == 0xff)
			return -ENOSPC;
		lmem_put16(lmem, 0x04, dst_canvas & 0xffffU);
		lmem_put16(lmem, 0x07, (dst_canvas >> 16) & 0xffU);
	}
	lmem_put16(lmem, 0x05,
		(slice_params->slice_type == V4L2_H264_SLICE_TYPE_I ||
		 slice_params->slice_type == V4L2_H264_SLICE_TYPE_SI) ? 0
		: resolve_ref_canvas(sess, decode_params->dpb[0].reference_ts));
	lmem_put16(lmem, 0x06,
		(slice_params->slice_type == V4L2_H264_SLICE_TYPE_B ||
		 slice_params->slice_type == V4L2_H264_SLICE_TYPE_SI) ? 0
		: resolve_ref_canvas(sess, decode_params->dpb[1].reference_ts));
	lmem_put16(lmem, 0x08, H264_REQUIRED_BLOCKS);
	/* 0x109..0x10C reserved */

	/* 0x10D..0x10E: source buffer DDR bounds.  Filled in pre_queue()
	 * from the source vb dma addr + payload size.  Leave 0 here. */

	/* 0x10F: header_bit_size.  V4L2 stateless H.264 spec says
	 * userspace pre-parses the slice header and reports its size in
	 * bits via slice_params->header_bit_size.  The firmware uses
	 * this to position the VLD bit pointer past the header before
	 * kick_decode (M4.1.7-blocker-1) -- the OUTPUT buffer carries
	 * the FULL NAL (header + payload), and VLD would otherwise treat
	 * header bits as MB syntax.
	 *
	 * Semantics revision 2026-04-25: design doc §3.1 originally said
	 * "slice_bit_size (slice data size in bits)" but the M4.1.2
	 * design code-comment said "header_bit_size".  M4.1.7a wired
	 * `src_size * 8` (total bits) which doesn't match either
	 * interpretation usefully.  Picked header_bit_size because that's
	 * what the bit-skip needs; total bits isn't needed (HW signals
	 * end via VLD_STATUS_CTRL bit 6).  Updated h264-firmware-design.md
	 * §3.1 + §5.2 in the same commit. */
	lmem_put16(lmem, 0x0F, slice_params->header_bit_size & 0xffffU);

	/* 0x110..0x117: picture dimensions + profile/level. */
	{
		u16 w_mbs = sps->pic_width_in_mbs_minus1 + 1;
		u16 h_mbs = (sps->pic_height_in_map_units_minus1 + 1) *
			    ((sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ? 1 : 2);

		lmem_put16(lmem, 0x10, w_mbs * 16);
		lmem_put16(lmem, 0x11, h_mbs * 16);
	}
	lmem_put16(lmem, 0x12, sps->bit_depth_luma_minus8 + 8);
	lmem_put16(lmem, 0x13, sps->chroma_format_idc);
	lmem_put16(lmem, 0x14, sps->profile_idc);
	lmem_put16(lmem, 0x15, sps->level_idc);
	/*
	 * 0x116: SliceQP = 26 + pic_init_qp_minus26 + slice_qp_delta (7-30),
	 * the value the BSP slice entry (PC 0x0809) writes to SLICE_QP. The
	 * raw slice_qp_delta at 0x120 below bypasses lmem_put16's swap and
	 * pic_init_qp is sent nowhere else.
	 */
	lmem_put16(lmem, 0x16,
		   (26 + pps->pic_init_qp_minus26 + slice_params->slice_qp_delta) &
		   0xffffU);
	/*
	 * 0x117: the PPS chroma_qp_index_offset as a signed 5-bit field, which
	 * LC (H264_CHROMA_QP) writes to the chroma QP slots of PMV1_Y as the
	 * stock firmware's PPS load does. Without it the chroma dequantised as
	 * with offset 0.
	 */
	lmem_put16(lmem, 0x17,
		   (pps->chroma_qp_index_offset & 0x1fU) |
		   ((pps->second_chroma_qp_index_offset & 0x1fU) << 5) |
		   0x8000U);

	/* =============================================================
	 * §3.2 H.264-specific extended window (0x118..0x1EF)
	 * ============================================================= */

	/* 0x118..0x119: pic_order_cnt_lsb (split hi/lo for 32-bit values).
	 *
	 * UAPI fix (2026-04-22 audit): frame_num, idr_pic_id, nal_ref_idc,
	 * delta_pic_order_cnt0, pic_order_cnt_bit_size are in
	 * decode_params, NOT slice_params. Verified against
	 * include/uapi/linux/v4l2-controls.h.
	 */
	lmem_put16(lmem, 0x18, decode_params->top_field_order_cnt & 0xffffU);
	lmem_put16(lmem, 0x19, decode_params->bottom_field_order_cnt & 0xffffU);
	lmem_put16(lmem, 0x1A, decode_params->frame_num & 0xffffU);
	lmem_put16(lmem, 0x1B, decode_params->idr_pic_id & 0xffffU);
	lmem_put16(lmem, 0x1C, sps->pic_order_cnt_type & 0xffffU);
	lmem_put16(lmem, 0x1D, slice_params->num_ref_idx_l0_active_minus1 & 0x1fU);
	lmem_put16(lmem, 0x1F, decode_params->nal_ref_idc & 0xffffU);
	lmem_put16(lmem, 0x21, slice_params->slice_alpha_c0_offset_div2 & 0xfU);
	lmem_put16(lmem, 0x22, slice_params->slice_beta_offset_div2 & 0xfU);
	lmem_put16(lmem, 0x23, slice_params->disable_deblocking_filter_idc & 0x3U);
	lmem_put16(lmem, 0x24, slice_params->cabac_init_idc & 0x3U);
	lmem_put16(lmem, 0x25,
		   (slice_params->num_ref_idx_l1_active_minus1 & 0x1fU) |
		   ((slice_params->flags &
		     V4L2_H264_SLICE_FLAG_DIRECT_SPATIAL_MV_PRED) ? 0x20U : 0U));
	/* each slice names its own PPS */
	if ((flags & H264_FLAG_FIRST_SLICE) ||
	    codec_h264_lc_scaling_changed(sess, pps))
		codec_h264_lc_write_scaling_matrix(sess, sps, pps);
	codec_h264_lc_write_pred_weights(sess, sps, pps, slice_params);

	/*
	 * 0x128..0x129: VLD_C38 (collocated MV write byte address for current
	 * reference picture; 0xffffffff when nal_ref_idc == 0 per stock 0x20ca).
	 * 0x12E: pic_struct (1=top field, 2=bottom field, 3=frame, 4=MBAFF frame).
	 * 0x12F: current picture H264_BUFFER_INFO info0 | 0xf.
	 */
	{
		bool is_field = !!(decode_params->flags &
				   V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC);
		bool is_bot = !!(decode_params->flags &
				 V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD);
		bool is_mbaff = !is_field &&
				!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) &&
				!!(sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD);
		u16 pic_struct = is_field ? (is_bot ? 2U : 1U) :
				 (is_mbaff ? 4U : 3U);
		u16 cur_info0 = (pic_struct == 1U) ? 0xf400U :
				(pic_struct == 2U) ? 0xf440U :
				(pic_struct == 4U) ? 0xf4c0U : 0xf480U;
		u32 vld_c38 = 0xffffffffU;
		bool compact_comv =
			!!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE) &&
			!!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY);
		u32 comv_mb_bytes =
			((is_field || is_mbaff) ? 2U : 1U) *
			(compact_comv ? 24U : 96U);

		if (decode_params->bottom_field_order_cnt <
		    decode_params->top_field_order_cnt)
			cur_info0 |= 0x0100U;
		lmem_put16(lmem, 0x2E, pic_struct);
		lmem_put16(lmem, 0x2F, cur_info0 | 0x000fU);
		if (dst_vb->index < 32)
			h264->cap_pic_struct[dst_vb->index] = (u8)pic_struct;

		if (decode_params->nal_ref_idc && h264->comv_vaddr &&
		    dst_vb->index < 32) {
			vld_c38 = (u32)(h264->comv_paddr +
					(u64)dst_vb->index * h264->comv_stride +
					(u64)slice_params->first_mb_in_slice *
					comv_mb_bytes);
		}
		lmem_put16(lmem, 0x28, vld_c38 & 0xffffU);
		lmem_put16(lmem, 0x29, (vld_c38 >> 16) & 0xffffU);
	}

	/*
	 * Build DPB + L0/L1 reference lists for P and B slices:
	 *   0x11E        : unique active DPB count (0..16)
	 *   0x126 / 0x127: active L0 / L1 list counts (0..16)
	 *   0x12A..0x12B : VLD_C39 (B-slice L1[0] co-MV read addr >> 3 | 2<<30)
	 *   0x130..0x13F : DPB[s] canvas low 16 bits (U|Y)
	 *   0x140..0x14F : DPB[s] canvas high 8 bits (V)
	 *   0x150..0x15F : DPB[s] top_field_order_cnt (low 16)
	 *   0x160..0x16F : DPB[s] bottom_field_order_cnt (low 16)
	 *   0x170..0x17F : L0[k] -> DPB slot index s (0..15)
	 *   0x180..0x18F : L1[k] -> DPB slot index s (0..15)
	 */
	{
		u8 st = slice_params->slice_type % 5;
		bool is_field = !!(decode_params->flags &
				   V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC);
		int slot_to_dpb[V4L2_H264_NUM_DPB_ENTRIES];
		int dpb_to_anc[V4L2_H264_NUM_DPB_ENTRIES];
		int l0_map[V4L2_H264_REF_LIST_LEN];
		int l1_map[V4L2_H264_REF_LIST_LEN];
		u8 l0_cfg[V4L2_H264_REF_LIST_LEN];
		u8 l1_cfg[V4L2_H264_REF_LIST_LEN];
		int n_dpb = 0, n_l0 = 0, n_l1 = 0, j, s;
		u32 vld_c39 = 0;

		for (s = 0; s < V4L2_H264_NUM_DPB_ENTRIES; s++)
			slot_to_dpb[s] = -1;

		/* Evict slots whose reference_ts is no longer active in DPB */
		for (s = 0; s < V4L2_H264_NUM_DPB_ENTRIES; s++) {
			bool still_active = false;

			if (!h264->dpb_slot_used[s])
				continue;
			for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
				if ((decode_params->dpb[i].flags &
				     V4L2_H264_DPB_ENTRY_FLAG_ACTIVE) &&
				    decode_params->dpb[i].reference_ts ==
				    h264->dpb_slot_ts[s]) {
					still_active = true;
					break;
				}
			}
			if (!still_active)
				h264->dpb_slot_used[s] = false;
		}

		/* Preserve existing slots, then assign free slots to new refs */
		for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
			u64 ts;

			dpb_to_anc[i] = -1;
			if (!(decode_params->dpb[i].flags &
			      V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
				continue;
			ts = decode_params->dpb[i].reference_ts;
			for (s = 0; s < V4L2_H264_NUM_DPB_ENTRIES; s++) {
				if (h264->dpb_slot_used[s] &&
				    h264->dpb_slot_ts[s] == ts) {
					dpb_to_anc[i] = s;
					break;
				}
			}
			if (dpb_to_anc[i] < 0) {
				for (s = 0; s < V4L2_H264_NUM_DPB_ENTRIES; s++) {
					if (!h264->dpb_slot_used[s]) {
						h264->dpb_slot_used[s] = true;
						h264->dpb_slot_ts[s] = ts;
						dpb_to_anc[i] = s;
						break;
					}
				}
			}
			if (dpb_to_anc[i] >= 0) {
				slot_to_dpb[dpb_to_anc[i]] = i;
				if (dpb_to_anc[i] + 1 > n_dpb)
					n_dpb = dpb_to_anc[i] + 1;
			}
		}

		if (st == V4L2_H264_SLICE_TYPE_P ||
		    st == V4L2_H264_SLICE_TYPE_B) {
			int n_act0 = min_t(int,
					   slice_params->num_ref_idx_l0_active_minus1 + 1,
					   V4L2_H264_REF_LIST_LEN);
			int fill0 = -1;
			bool ok0;

			/*
			 * An entry naming no DPB slot is a picture that may not be
			 * referenced, such as a frame_num-gap picture (8.2.5.2),
			 * which userspace leaves out of the DPB as 0xff. Keep its
			 * list position so the later entries stay where the slice
			 * indexes them, and point it at a valid slot.
			 */
			for (i = 0; i < n_act0; i++) {
				u8 idx = slice_params->ref_pic_list0[i].index;
				u8 fld = slice_params->ref_pic_list0[i].fields;
				u8 cfg = (fld == V4L2_H264_TOP_FIELD_REF) ? 1U :
					 (fld == V4L2_H264_BOTTOM_FIELD_REF) ? 2U : 3U;

				if (idx >= V4L2_H264_NUM_DPB_ENTRIES ||
				    dpb_to_anc[idx] < 0) {
					l0_map[i] = -1;
					continue;
				}
				l0_map[i] = dpb_to_anc[idx];
				l0_cfg[i] = (u8)((dpb_to_anc[idx] & 0x1fU) | (cfg << 5));
				if (fill0 < 0)
					fill0 = i;
			}
			ok0 = fill0 >= 0;
			for (i = 0; ok0 && i < n_act0; i++) {
				if (l0_map[i] >= 0)
					continue;
				l0_map[i] = l0_map[fill0];
				l0_cfg[i] = l0_cfg[fill0];
			}
			if (ok0) {
				n_l0 = n_act0;
			} else {
				/* Fallback: default P sort (frame_num desc, LT asc) */
				int order[V4L2_H264_NUM_DPB_ENTRIES];
				s32 key[V4L2_H264_NUM_DPB_ENTRIES];
				int n_st = 0, n_lt = 0;
				int max_fn = 1 << (sps->log2_max_frame_num_minus4 + 4);
				int cur_fn = decode_params->frame_num;

				for (s = 0; s < n_dpb; s++) {
					const struct v4l2_h264_dpb_entry *dpb;
					s32 pn;

					if (slot_to_dpb[s] < 0)
						continue;
					dpb = &decode_params->dpb[slot_to_dpb[s]];
					if (dpb->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM)
						continue;
					pn = (s32)dpb->frame_num;
					if (pn > cur_fn)
						pn -= max_fn;
					order[n_st] = s;
					key[n_st] = pn;
					n_st++;
				}
				for (i = 0; i < n_st; i++)
					for (j = i + 1; j < n_st; j++)
						if (key[j] > key[i]) {
							swap(key[i], key[j]);
							swap(order[i], order[j]);
						}
				n_l0 = n_st;
				for (s = 0; s < n_dpb; s++) {
					const struct v4l2_h264_dpb_entry *dpb;

					if (slot_to_dpb[s] < 0)
						continue;
					dpb = &decode_params->dpb[slot_to_dpb[s]];
					if (!(dpb->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM))
						continue;
					order[n_l0 + n_lt] = s;
					key[n_l0 + n_lt] = (s32)dpb->pic_num;
					n_lt++;
				}
				for (i = 0; i < n_lt; i++)
					for (j = i + 1; j < n_lt; j++)
						if (key[n_l0 + j] < key[n_l0 + i]) {
							swap(key[n_l0 + i], key[n_l0 + j]);
							swap(order[n_l0 + i], order[n_l0 + j]);
						}
				n_l0 += n_lt;
				for (i = 0; i < n_l0; i++) {
					l0_map[i] = order[i];
					l0_cfg[i] = (u8)((order[i] & 0x1fU) | (3U << 5));
				}
			}
		}

		if (st == V4L2_H264_SLICE_TYPE_B) {
			int n_act1 = min_t(int,
					   slice_params->num_ref_idx_l1_active_minus1 + 1,
					   V4L2_H264_REF_LIST_LEN);
			int fill1 = -1;
			bool ok1;
			int col_dpb_idx = -1;
			u8 col_fld = V4L2_H264_FRAME_REF;

			/* As for L0: an entry naming no DPB slot keeps its position */
			for (i = 0; i < n_act1; i++) {
				u8 idx = slice_params->ref_pic_list1[i].index;
				u8 fld = slice_params->ref_pic_list1[i].fields;
				u8 cfg = (fld == V4L2_H264_TOP_FIELD_REF) ? 1U :
					 (fld == V4L2_H264_BOTTOM_FIELD_REF) ? 2U : 3U;

				if (idx >= V4L2_H264_NUM_DPB_ENTRIES ||
				    dpb_to_anc[idx] < 0) {
					l1_map[i] = -1;
					continue;
				}
				l1_map[i] = dpb_to_anc[idx];
				l1_cfg[i] = (u8)((dpb_to_anc[idx] & 0x1fU) | (cfg << 5));
				if (fill1 < 0)
					fill1 = i;
			}
			ok1 = fill1 >= 0;
			for (i = 0; ok1 && i < n_act1; i++) {
				if (l1_map[i] >= 0)
					continue;
				l1_map[i] = l1_map[fill1];
				l1_cfg[i] = l1_cfg[fill1];
			}
			if (ok1) {
				n_l1 = n_act1;
				/* fill1 is 0 unless L1[0] names no slot */
				col_dpb_idx = slice_params->ref_pic_list1[fill1].index;
				col_fld = slice_params->ref_pic_list1[fill1].fields;
			} else if (n_l0 > 0) {
				n_l1 = n_l0;
				for (i = 0; i < n_l1; i++) {
					l1_map[i] = l0_map[i];
					l1_cfg[i] = l0_cfg[i];
				}
				col_dpb_idx = slot_to_dpb[l1_map[0]];
			}

			if (col_dpb_idx >= 0 && h264->comv_vaddr) {
				struct vb2_queue *cap_q = &sess->m2m_ctx->cap_q_ctx.q;
				const struct v4l2_h264_dpb_entry *col_dpb =
					&decode_params->dpb[col_dpb_idx];
				struct vb2_buffer *col_vb = vb2_find_buffer(
					cap_q, col_dpb->reference_ts);

				if (col_vb && col_vb->index < 32) {
					u32 mb_w = sps->pic_width_in_mbs_minus1 + 1;
					u32 mby = slice_params->first_mb_in_slice / mb_w;
					u32 mbx = slice_params->first_mb_in_slice % mb_w;
					u8 orig_ps = h264->cap_pic_struct[col_vb->index];
					u32 l10_struct;
					u32 cur_ref_type;
					u32 rd_mbs;
					bool compact_comv =
						!!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE) &&
						!!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY);
					u32 unit_bytes = compact_comv ? 24U : 96U;
					bool is_mbaff = !is_field &&
							!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) &&
							!!(sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD);
					u32 col_paddr;

					if (orig_ps == 4U)
						l10_struct = 3U;
					else if (orig_ps == 3U || (!orig_ps && !(col_dpb->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD)))
						l10_struct = 2U;
					else if (col_fld == V4L2_H264_TOP_FIELD_REF)
						l10_struct = 0U;
					else if (col_fld == V4L2_H264_BOTTOM_FIELD_REF)
						l10_struct = 1U;
					else
						l10_struct = (orig_ps == 2U) ? 1U : 0U;

					if (is_field) {
						bool is_bot = !!(decode_params->flags &
								 V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD);
						rd_mbs = (l10_struct != 2U) ?
							 (slice_params->first_mb_in_slice << 1) :
							 ((mby << 1) * mb_w + mbx);
						cur_ref_type = (l10_struct < 2U) ?
							       ((col_fld == V4L2_H264_BOTTOM_FIELD_REF) ? 1U : 0U) :
							       (is_bot ? 1U : 0U);
					} else {
						s32 cur_poc = min(decode_params->top_field_order_cnt,
								  decode_params->bottom_field_order_cnt);
						if (is_mbaff)
							rd_mbs = (l10_struct < 2U) ?
								 ((mby * mb_w + mbx) << 1) :
								 (slice_params->first_mb_in_slice << 1);
						else
							rd_mbs = (l10_struct < 2U) ?
								 (((mby >> 1) * mb_w + mbx) << 1) :
								 slice_params->first_mb_in_slice;
						if (l10_struct == 2U) {
							cur_ref_type = 0U;
						} else {
							cur_ref_type =
								(abs(cur_poc - col_dpb->top_field_order_cnt) <
								 abs(cur_poc - col_dpb->bottom_field_order_cnt)) ?
								0U : 1U;
						}
					}

					col_paddr = (u32)(h264->comv_paddr +
							  (u64)col_vb->index * h264->comv_stride +
							  (u64)rd_mbs * unit_bytes);
					vld_c39 = (col_paddr >> 3) |
						  (l10_struct << 30) |
						  (cur_ref_type << 29);
				}
			}
		}

		lmem_put16(lmem, 0x1E, (u16)n_dpb);
		lmem_put16(lmem, 0x26, (u16)n_l0);
		lmem_put16(lmem, 0x27, (u16)n_l1);
		lmem_put16(lmem, 0x2A, vld_c39 & 0xffffU);
		lmem_put16(lmem, 0x2B, (vld_c39 >> 16) & 0xffffU);

		{
			u16 lt_mask = 0;

			for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
				u32 canvas = 0;
				u16 top_poc = 0, bot_poc = 0, info0 = 0xf480U;

				if (slot_to_dpb[i] >= 0) {
					const struct v4l2_h264_dpb_entry *dpb =
						&decode_params->dpb[slot_to_dpb[i]];
					struct vb2_queue *cap_q = &sess->m2m_ctx->cap_q_ctx.q;
					struct vb2_buffer *ref_vb = vb2_find_buffer(
						cap_q, dpb->reference_ts);
					u8 orig_ps = (ref_vb && ref_vb->index < 32) ?
						     h264->cap_pic_struct[ref_vb->index] : 0;

					canvas = resolve_ref_canvas(sess, dpb->reference_ts);
					/* missing: not canvas 0, which is another's */
					if (canvas == 0xff)
						canvas = dst_canvas;
					top_poc = dpb->top_field_order_cnt & 0xffffU;
					bot_poc = dpb->bottom_field_order_cnt & 0xffffU;
					if (orig_ps == 4U)
						info0 = 0xf4c0U;
					else if (dpb->fields == V4L2_H264_TOP_FIELD_REF)
						info0 = 0xf400U;
					else if (dpb->fields == V4L2_H264_BOTTOM_FIELD_REF)
						info0 = 0xf440U;
					else if (orig_ps == 1U)
						info0 = 0xf400U;
					else if (orig_ps == 2U)
						info0 = 0xf440U;
					else
						info0 = 0xf480U;
					if (dpb->bottom_field_order_cnt <
					    dpb->top_field_order_cnt)
						info0 |= 0x0100U;
					if (dpb->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM) {
						lt_mask |= BIT(i);
						if (dpb->fields & V4L2_H264_TOP_FIELD_REF)
							info0 |= 0x0010U;
						if (dpb->fields & V4L2_H264_BOTTOM_FIELD_REF)
							info0 |= 0x0020U;
						if (!dpb->fields)
							info0 |= 0x0030U;
					}
				}
				lmem_put16(lmem, 0x30 + i, canvas & 0xffffU);
				lmem_put16(lmem, 0x40 + i, (canvas >> 16) & 0xffU);
				lmem_put16(lmem, 0x50 + i, top_poc);
				lmem_put16(lmem, 0x60 + i, bot_poc);
				lmem_put16(lmem, 0x70 + i,
					   (i < n_l0) ? (u16)l0_map[i] : 0);
				lmem_put16(lmem, 0x80 + i,
					   (i < n_l1) ? (u16)l1_map[i] : 0);
				lmem_put16(lmem, 0x90 + i, info0);
			}
			for (i = 0; i < V4L2_H264_REF_LIST_LEN; i++) {
				lmem_put16(lmem, 0xA0 + i,
					   (i < n_l0) ? (u16)l0_cfg[i] : 0);
				lmem_put16(lmem, 0xC0 + i,
					   (i < n_l1) ? (u16)l1_cfg[i] : 0);
			}
			lmem_put16(lmem, 0x2D, lt_mask);
		}
	}

	/* 0x1A0..0x1DF carry the 32-entry L0/L1 one_ref_cfg tables (scaling
	 * matrices are written directly via MMIO in write_scaling_matrix). */

	/* 0x1E8: scaling_8x8_present bitmask */
	lmem[0xE8] = 0;	/* TODO: PPS transform_8x8_mode bits */

	/* 0x1E9..0x1EB: pred_weights DMA address (3 words = 48-bit) */
	/* TODO M4: alloc weighted_pred region via dma_alloc_coherent
	 * when flags & H264_FLAG_WEIGHTED_PRED. For now zero -- firmware
	 * falls back to PPS/slice default weights when flag bit 1 = 0. */

	/* 0x1EC..0x1EE: workspace DMA address (CO_MV + slice scratch).
	 * 3 LMEM words (16-bit each) = 48-bit address; current ARM64
	 * DMA is 32-bit so we pack {low16, high16, 0}. If a future
	 * platform uses >32-bit DMA, the third word carries bits 32-47.
	 * lmem_put16, like every other field the firmware reads: the old
	 * direct lmem[0xEC..0xEE] u32 writes map to LMEM[0x2D8..0x2DF], past
	 * the 240 words the LMEM DMA copies, so they never reached the
	 * firmware. */
	lmem_put16(lmem, 0xEC, (u32)h264->workspace_paddr & 0xffff);
	lmem_put16(lmem, 0xED, ((u32)h264->workspace_paddr >> 16) & 0xffff);
	lmem_put16(lmem, 0xEE, 0);

	return 0;
}

/*
 * Start of session: allocate DMA buffers, load firmware, initialize
 * HW, advertise the firmware mc base via AV_SCRATCH_G.
 */
static int codec_h264_lc_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_h264_lc *h264;
	int ret;

	h264 = kzalloc(sizeof(*h264), GFP_KERNEL);
	if (!h264)
		return -ENOMEM;

	/* Firmware mc region for overlay swap staging. Driver writes the
	 * firmware blob contents into here during firmware load; firmware
	 * DMAs slots 0x0000 (HEADER) / 0x1000 (DATA) / 0x4000 (SLICE) back
	 * into IMEM on demand. */
	h264->mc_vaddr = dma_alloc_coherent(core->dev, H264_MC_TOTAL_SIZE,
					    &h264->mc_paddr, GFP_KERNEL);
	if (!h264->mc_vaddr) {
		ret = -ENOMEM;
		goto free_h264;
	}

	/* LMEM param buffer for per-slice param push. */
	h264->lmem_vaddr = dma_alloc_coherent(core->dev, H264_LMEM_SIZE,
					      &h264->lmem_paddr, GFP_KERNEL);
	if (!h264->lmem_vaddr) {
		ret = -ENOMEM;
		goto free_mc;
	}

	/* Workspace: CO_MV storage + slice scratch. Driver tells firmware
	 * its base address via LMEM[0x1EC-0x1EE]; firmware uses it for
	 * collocated MV storage (B-frame temporal direct) and internal
	 * slice-data scratch. */
	h264->workspace_vaddr = dma_alloc_coherent(core->dev, SIZE_WORKSPACE,
						   &h264->workspace_paddr,
						   GFP_KERNEL);
	if (!h264->workspace_vaddr) {
		ret = -ENOMEM;
		goto free_lmem;
	}
	dev_info(core->dev, "h264 lc: workspace paddr=%pad size=%#x\n",
		 &h264->workspace_paddr, SIZE_WORKSPACE);

	{
		u32 mb_w = DIV_ROUND_UP(max_t(u32, sess->width, 16), 16);
		u32 mb_h = DIV_ROUND_UP(max_t(u32, sess->height, 16), 16);

		h264->comv_stride = ALIGN(mb_w * mb_h * 96, 64);
		h264->comv_size = (size_t)h264->comv_stride * 32;
		h264->comv_vaddr = dma_alloc_coherent(core->dev, h264->comv_size,
						      &h264->comv_paddr,
						      GFP_KERNEL);
		if (!h264->comv_vaddr) {
			ret = -ENOMEM;
			goto free_workspace;
		}
	}
	if (irb_seed >= 0 && irb_seed <= 255) {
		memset((u8 *)h264->workspace_vaddr + H264_IRB_OFF, irb_seed,
		       H264_IRB_SIZE);
		dev_info(core->dev, "h264 lc: IRB seeded with %#x\n", irb_seed);
	}

	/* TODO M4: parse firmware blob header, validate magic + version,
	 * memcpy per-role slots (HEADER/DATA/MMCO/LIST/SLICE/MAIN) from
	 * blob into h264->mc_vaddr, run initial 16-KiB IMEM DMA
	 * (aml_loadmc_vdec-equivalent per amvdec.c:386-446). */

	/*
	 * Full IQIDCT/MC/VLD reset (mirror codec_mpeg12_lc.c:203-225).
	 * Save POWER_CTL_VLD first; the reset pulse clears it but driver
	 * writes H.264-specific POWER_CTL_VLD below (cabac_step_2 etc).
	 */
	{
		u32 save_vld = amvdec_read_dos(core, POWER_CTL_VLD);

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

		amvdec_write_dos(core, POWER_CTL_VLD, save_vld);
	}

	/*
	 * POWER_CTL_VLD for H.264. CABAC decode is HARDWARE via the
	 * `cabac_step_2` sub-block (confirmed 2026-04-22 BSP audit) --
	 * enabled by CLEARING bit 10 (0 = enable, 1 = disable).
	 * Companion bits: 6=h264_000003_en (start-code emulation
	 * prevention strip), 9=viff_drop_flag_en.
	 *
	 * Mirrors BSP vmh264.c:9892-9894 which writes
	 * `(0 << 10) | (1 << 9) | (1 << 6)`. MVC variant disables CABAC
	 * (bit 10 = 1); LC follows mainline H.264 not MVC.
	 */
	amvdec_write_dos(core, POWER_CTL_VLD,
			 amvdec_read_dos(core, POWER_CTL_VLD) |
			 (0 << 10) |	/* cabac_step_2 enable */
			 (1 << 9)  |	/* viff_drop_flag_en */
			 (1 << 6));	/* h264_000003_en */

	/* mc region base: firmware reads r25 = AV_SCRATCH_G at first
	 * overlay swap. Must be set BEFORE MPSR=1 (see §11.3 of design). */
	amvdec_write_dos(core, LC_REG_MC_BASE, h264->mc_paddr);
	amvdec_write_dos(core, LC_REG_CMD, LC_CMD_IDLE);
	amvdec_write_dos(core, LC_REG_ERROR, 0);

	/* Disable PSCALE (MJPEG-specific; H.264 doesn't use it). §8i
	 * shared-latch discipline: any prior MJPEG session leaves
	 * PSCALE_CTRL dirty; vdec_1_start clears it but we defensively
	 * re-clear for the session. */
	amvdec_write_dos(core, PSCALE_CTRL, 0);

	/* No ABI handshake readback -- driver already verified the
	 * firmware blob via amvdec_fw_identify() at request_firmware
	 * time. The fw_versions[] table is the source of truth for
	 * which firmware is loaded; quirk flags propagate via
	 * sess->fw_match (KI-100 infrastructure). */

	sess->keyframe_found = 0;
	sess->priv = h264;

	return 0;

free_workspace:
	if (h264->comv_vaddr)
		dma_free_coherent(core->dev, h264->comv_size,
				  h264->comv_vaddr, h264->comv_paddr);
	dma_free_coherent(core->dev, SIZE_WORKSPACE,
			  h264->workspace_vaddr, h264->workspace_paddr);
free_lmem:
	dma_free_coherent(core->dev, H264_LMEM_SIZE,
			  h264->lmem_vaddr, h264->lmem_paddr);
free_mc:
	dma_free_coherent(core->dev, H264_MC_TOTAL_SIZE,
			  h264->mc_vaddr, h264->mc_paddr);
free_h264:
	kfree(h264);
	return ret;
}

static int codec_h264_lc_stop(struct amvdec_session *sess)
{
	struct codec_h264_lc *h264 = sess->priv;
	struct amvdec_core *core = sess->core;

	amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);

	/*
	 * codec_ops->stop is called from BOTH vdec.c:613 (codec
	 * unwind) AND vdec_1.c:649 (engine unwind) -- the latter
	 * gates on sess->priv being non-NULL as a defensive
	 * second-call guard. Without NULLing sess->priv after
	 * kfree(), the second call dereferences freed memory and
	 * dma_free_coherent's the same buffers again, producing a
	 * CMA double-free WARN that panics the board on
	 * hung_task_panic boards. Pattern from codec_h264_mvc.c:1466.
	 */
	if (ws_dump && h264->workspace_vaddr) {
		/*
		 * ws_dump (debug): at stop, what the DC/AC DMAs left in the
		 * DC/AC ring region (workspace + 0 .. + 64 KiB) and whether
		 * anything wrote the VIFIFO's last 64 KiB, which sits just below
		 * the workspace
		 * (measured).
		 */
		const u8 *ws = h264->workspace_vaddr;
		const u8 *vf = sess->vififo_vaddr;
		u32 i, nz_ws = 0, nz_vf = 0, last_ws = 0;

		for (i = 0; i < SZ_64K; i++)
			if (ws[i]) {
				nz_ws++;
				last_ws = i;
			}
		if (vf && sess->vififo_size >= SZ_64K)
			for (i = sess->vififo_size - SZ_64K; i < sess->vififo_size; i++)
				nz_vf += vf[i] != 0;
		dev_info(core->dev,
			 "h264 lc: WSD ring nonzero=%u last=%#x vififo_tail64k nonzero=%u ws=%pad vififo=%pad+%#x\n",
			 nz_ws, last_ws, nz_vf, &h264->workspace_paddr,
			 &sess->vififo_paddr, sess->vififo_size);
		print_hex_dump(KERN_INFO, "WSD ", DUMP_PREFIX_OFFSET, 32, 1,
			       ws, clamp_t(uint, ws_dump_len, 32, SZ_64K), false);
		if (vf && sess->vififo_size >= 64)
			print_hex_dump(KERN_INFO, "VFT ", DUMP_PREFIX_OFFSET, 32,
				       1, vf + sess->vififo_size - 64, 64, false);
	}
	if (h264->comv_vaddr) {
		dma_free_coherent(core->dev, h264->comv_size,
				  h264->comv_vaddr, h264->comv_paddr);
		h264->comv_vaddr = NULL;
	}
	if (h264->workspace_vaddr) {
		dma_free_coherent(core->dev, SIZE_WORKSPACE,
				  h264->workspace_vaddr, h264->workspace_paddr);
		h264->workspace_vaddr = NULL;
	}
	if (h264->lmem_vaddr) {
		dma_free_coherent(core->dev, H264_LMEM_SIZE,
				  h264->lmem_vaddr, h264->lmem_paddr);
		h264->lmem_vaddr = NULL;
	}
	if (h264->mc_vaddr) {
		dma_free_coherent(core->dev, H264_MC_TOTAL_SIZE,
				  h264->mc_vaddr, h264->mc_paddr);
		h264->mc_vaddr = NULL;
	}

	kfree(h264);
	sess->priv = NULL;
	return 0;
}

/*
 * pre_queue: called per Request before firmware decode. Pack ctrl
 * values into LMEM, trigger LMEM DMA, write AV_SCRATCH_9 = DECODE.
 *
 * @vb: OUTPUT (source = bitstream) buffer for this Request. The
 *      CAPTURE (destination) buffer is retrieved via
 *      v4l2_m2m_next_dst_buf(sess->m2m_ctx) -- same pattern as
 *      codec_mpeg12_lc:pre_queue. 2026-04-22 discovery: the
 *      framework hook for dst buffer lookup has always existed;
 *      earlier §10.4 claim that it was missing was wrong.
 */
static int codec_h264_lc_pre_queue(struct amvdec_session *sess,
				      struct vb2_buffer *vb)
{
	struct codec_h264_lc *h264 = sess->priv;
	struct amvdec_core *core = sess->core;
	struct vb2_v4l2_buffer *dst_buf;
	u32 *lmem = h264->lmem_vaddr;
	int ret;

	dst_buf = v4l2_m2m_next_dst_buf(sess->m2m_ctx);
	if (!dst_buf) {
		dev_err(core->dev, "h264 lc: no dst buffer\n");
		return -EINVAL;
	}

	ret = pack_lmem_params(sess, vb, &dst_buf->vb2_buf, lmem);
	if (ret)
		return ret;

	/*
	 * M4.1.7a: wire vififo_start/end from the source buffer into
	 * LMEM[0x10D..0x10E].  pre_queue's `vb` argument is the SRC
	 * buffer (per esparser.c:esparser_queue flow); pack_lmem_params
	 * left these slots zero with a TODO because it took dst_vb only.
	 * Now they get the real DDR bounds of the bitstream payload.
	 *
	 * LMEM[0x10F] (header_bit_size) is set by pack_lmem_params from
	 * slice_params->header_bit_size (semantics revised 2026-04-25
	 * per HIGH-blocker-2).
	 *
	 * The firmware kick_decode gate (lc_h264.S) refuses to fire
	 * POWER_CTL_VLD bit 13 unless vififo_start != 0 AND
	 * vififo_start != vififo_end.  Stub-test V4L2 buffers carry 0
	 * bytes of payload -> end == start -> kick still skipped.
	 * Real bitstream feeds end > start -> kick fires.  See
	 * h264-firmware-design.md §3.1 for the LMEM contract.
	 */
	{
		/*
		 * The bounds the VLD reads are the esparser VIFIFO ring, not
		 * the OUTPUT buffer: esparser_queue() copies @vb into the ring
		 * at sess->vififo_paddr after this hook returns, and the VLD
		 * fetch side (VLD_MEM_VIFIFO_RP/WP) follows the ring.  Passing
		 * the OUTPUT buffer's address pointed START/CURR_PTR at memory
		 * the fetch side never fills (2026-11-25 read-position
		 * round).  VLD_MEM_VIFIFO_WP read here, before the copy, is
		 * where this buffer's bytes will begin; the end is the ring end
		 * vdec_1_start() programs.  The GXL (v1.12) and G12B (v1.13)
		 * firmware leave START/END_PTR as vdec_1_start() set them, so a
		 * buffer that wraps the ring is read across the wrap; the SM1
		 * firmware still writes them from these words at the session's
		 * first slice.
		 */
		u32 src_phy = amvdec_read_dos(core, VLD_MEM_VIFIFO_WP);
		u32 src_end = sess->vififo_paddr + sess->vififo_size - 8;

		const u8 *p = vb2_plane_vaddr(vb, 0);
		u32 n = vb2_get_plane_payload(vb, 0);
		const struct v4l2_ctrl_h264_slice_params *sp =
			v4l2_ctrl_find(&sess->ctrl_handler,
				       V4L2_CID_STATELESS_H264_SLICE_PARAMS)->p_cur.p;
		const struct v4l2_ctrl_h264_pps *pp =
			v4l2_ctrl_find(&sess->ctrl_handler,
				       V4L2_CID_STATELESS_H264_PPS)->p_cur.p;

		dev_dbg(core->dev,
			"h264 lc: vififo bounds start=%08x end=%08x (ring %08llx+%x, payload %u) head=%*phN hbs=%u qp=%d type=%u\n",
			 src_phy, src_end, (u64)sess->vififo_paddr, sess->vififo_size,
			 n, p ? (int)min_t(u32, n, 6) : 0, p, sp->header_bit_size,
			 26 + pp->pic_init_qp_minus26 + sp->slice_qp_delta,
			 sp->slice_type);

		/*
		 * Pack 32-bit DDR addresses across TWO LMEM words each.
		 * AMRISC `lda` reads a single 16-bit LMEM word, so the
		 * firmware combines low+high halves via shli + or to
		 * recover the full 32-bit pointer.  Slot assignment
		 * (M4.2 vififo-32bit revision; the 0x10A/0x10B slots are
		 * in the "0x109..0x10C reserved" range of the M4.1 design):
		 *   LMEM[0x10D] = vififo_start low 16
		 *   LMEM[0x10A] = vififo_start high 16
		 *   LMEM[0x10E] = vififo_end   low 16
		 *   LMEM[0x10B] = vififo_end   high 16
		 * Firmware-side recovery: see lc_h264.S program_vld
		 * "Read vififo_start / end from LMEM contract".
		 */
		lmem_put16(lmem, 0x0D, src_phy & 0xffffU);
		lmem_put16(lmem, 0x0A, (src_phy >> 16) & 0xffffU);
		lmem_put16(lmem, 0x0E, src_end & 0xffffU);
		lmem_put16(lmem, 0x0B, (src_end >> 16) & 0xffffU);
	}

	/*
	 * LMEM DMA: copy host-packed params into firmware's LMEM view.
	 *
	 * LMEM_DMA_CTRL encoding (empirically characterized 2026-04-24
	 * via M0.4 libre-fw-probe sweep on SM1; see
	 * the design notes "4a. LMEM_DMA_CTRL
	 * bit-field encoding"):
	 *   bit 15    = START / busy (poll for clear)
	 *   bit 14    = direction: 1 = mem -> LMEM, 0 = LMEM -> mem
	 *   bits 11:0 = LMEM start word offset (LMEM is 2048 16-bit words)
	 *
	 * We write to LMEM[0x100+] which is the parameter region per §3.
	 * COUNT is in 16-bit LMEM words (not 32-bit). The DMA does an
	 * 8-byte (64-bit) endian-swap during transfer; pack_lmem_params
	 * has been arranged so codec_id lands at LMEM[0x100] correctly
	 * (lmem_put16 helper handles the layout).
	 *
	 * Timeout: BSP has no timeout on this poll. We add a 1-ms
	 * bounded wait to prevent an infinite hang if the hardware
	 * goes unresponsive; pre_queue is a hot path and a hang here
	 * would lock the decoder thread permanently.
	 */
	/*
	 * COUNT is in 16-bit LMEM words. Start offset (CTRL bits 11..0) is
	 * 0x100, so the DMA writes LMEM[0x100..0x100+count-1].  Cap count
	 * so the end stays within LMEM (2048 16-bit words total) AND
	 * within the workspace allocation. The LC H.264 firmware only
	 * reads LMEM[0x100..0x117] for the codec-agnostic header and
	 * LMEM[0x118..0x1EF] for the H.264-specific extended window
	 * (max 0xF0 = 240 16-bit words = 480 bytes). Use 240 to match.
	 *
	 * Previous H264_LMEM_SIZE/2 = 2048 attempted to write LMEM[0x100..0x8FF]
	 * which goes past the LMEM end at 0x7FF, causing the DMA hardware to
	 * never set bit 15 to 0 (observed timeout 2026-04-25 on SM1).
	 */
	dma_wmb();	/* the parameters before the DMA that reads them */
	amvdec_write_dos(core, LMEM_DMA_ADR, h264->lmem_paddr);
	amvdec_write_dos(core, LMEM_DMA_COUNT, 240);                  /* 16-bit words; LMEM[0x100..0x1EF] */
	amvdec_write_dos(core, LMEM_DMA_CTRL, 0xC100);                /* mem->LMEM[0x100] */

	{
		u32 ctrl;
		int spin = 10000;		/* ~1 ms at typical DOS clock */

		do {
			ctrl = amvdec_read_dos(core, LMEM_DMA_CTRL);
			if (!(ctrl & BIT(15)))
				break;
			udelay(1);
		} while (--spin);

		if (ctrl & BIT(15)) {
			dev_err(core->dev,
				"h264 lc: LMEM DMA timeout (CTRL=0x%08x)\n",
				ctrl);
			return -EIO;
		}
	}

	/*
	 * Signal firmware to start decoding, unless set_dst_buf does it. The
	 * parameter is read once per slice, and only a pre_queue that got this
	 * far arms set_dst_buf, so a failed or empty buffer sends no command in
	 * either arm.
	 */
	if (READ_ONCE(decode_after_feed) && h264->decode_sent) {
		h264->decode_pending = true;
	} else {
		h264->decode_sent = true;
		amvdec_write_dos(core, LC_REG_CMD, LC_CMD_DECODE);
	}

	return 0;
}

/*
 * set_dst_buf: called by vdec_stateless_feed_one after the slice copy, the
 * VLD_STATUS_CTRL re-arm and the EOS NAL. With decode_after_feed set, the
 * decode command goes here, once the host is done touching the VLD and VIFIFO,
 * and only for a slice whose pre_queue armed it.
 */
static void codec_h264_lc_set_dst_buf(struct amvdec_session *sess, u32 fw_idx)
{
	struct codec_h264_lc *h264 = sess->priv;

	if (!h264 || !h264->decode_pending)
		return;
	h264->decode_pending = false;
	amvdec_write_dos(sess->core, LC_REG_CMD, LC_CMD_DECODE);
}

static irqreturn_t codec_h264_lc_isr(struct amvdec_session *sess)
{
	return IRQ_WAKE_THREAD;
}

static irqreturn_t codec_h264_lc_threaded_isr(struct amvdec_session *sess)
{
	struct codec_h264_lc *h264 = sess->priv;
	struct amvdec_core *core = sess->core;
	u32 cmd, error, slice_info, flags_echo;
	u32 slice_err;
	bool last_slice;

	amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);

	cmd = amvdec_read_dos(core, LC_REG_CMD);

	/*
	 * Firmware cmd value taxonomy (per lc_h264.S):
	 *   LC_CMD_DONE (2)  -- normal completion; continue to slice-info read
	 *   0xFF                -- error exit (cmd_error / codec_unsupported in
	 *                         firmware). AV_SCRATCH_F holds the specific code:
	 *                         0xFF = unknown cmd, 0xFE = unsupported codec_id,
	 *                         0x01-0x0F = recoverable, 0x10-0x1F = session-fatal
	 *                         (per architecture §8g error-code taxonomy).
	 *   anything else       -- spurious wakeup (e.g., IRQ fired while cmd
	 *                         register in transition). Log + drop.
	 *
	 * Without the error path (cmd == 0xFF), a firmware-reported error leaves
	 * the request hanging forever -- threaded_isr returns IRQ_HANDLED without
	 * calling v4l2_m2m_buf_done or job_finish, and userspace waits on
	 * POLLIN/DQBUF indefinitely. With v4l2_ctrl_request_complete now called
	 * in device_run (mainline 4fbe3798c629), POLLPRI on req_fd fires
	 * regardless of outcome, but the buffers still need explicit ERROR
	 * completion so userspace sees V4L2_BUF_FLAG_ERROR on DQBUF.
	 */
	if (cmd == 0xFF) {
		error = amvdec_read_dos(core, LC_REG_ERROR);
		dev_err(core->dev,
			"h264 lc: firmware cmd-error (AV_SCRATCH_F=0x%02x)\n",
			error);
		/*
		 * amvdec_abort halts the firmware (MPSR=0), calls
		 * vb2_queue_error on BOTH queues (marks all pending buffers
		 * ERROR + wakes pollers), clears core->cur_sess so any
		 * in-flight threaded_isr on other sessions bails. Matches
		 * the existing error patterns at lines 819-823 (firmware
		 * error with cmd=DONE) and 833-839 (slice_err). Session is
		 * terminated; userspace must STREAMOFF and reopen to
		 * recover.
		 */
		amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
		amvdec_abort(sess);
		return IRQ_HANDLED;
	}

	if (cmd != LC_CMD_DONE) {
		dev_warn(core->dev,
			 "h264 lc: spurious threaded_isr -- cmd=0x%02x (expected DONE=2)\n",
			 cmd);
		return IRQ_HANDLED;
	}

	/*
	 * AV_SCRATCH_F (LC_REG_ERROR) layout per lc_h264.S signal_done
	 * (lines 579-604).  The firmware ALWAYS writes diagnostic snapshot
	 * bits even on success:
	 *   [7:0]   status code (0=OK, 0x10-0x1f session-fatal, 0x01-0x0f recoverable)
	 *   [11:8]  VLD_DECODE_STATUS bits[3:0] (FSM state at signal_done)
	 *   [15:12] DBLK_STATUS bits[3:0]
	 *   [23:16] MDEC_PIC_DC_STATUS [7:0]
	 *   [31:24] reserved
	 *
	 * Strike 7 (2026-04-28): only treat the low byte as the actual
	 * error -- pre-strike-7 the driver checked the whole u32 and
	 * spuriously errored on success runs where the diagnostic snapshot
	 * was non-zero (e.g. 0x500 = status=0 + VLD FSM bits[3:0]=5
	 * scanning).  Log the full register at info level for post-mortem.
	 */
	error = amvdec_read_dos(core, LC_REG_ERROR);
	if (error & 0xFF) {
		dev_err(core->dev, "h264 lc: firmware error 0x%x (status=0x%02x)\n",
			error, error & 0xFF);
		amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
		amvdec_abort(sess);
		return IRQ_HANDLED;
	}
	/*
	 * Every DONE carries a diag word; VLD state 5 is a slice that
	 * decoded to its end.  Any other state (0xb00: the slice was lost)
	 * is worth seeing without dynamic debug. A slice that did not end
	 * in state 5 left its part of the picture undecoded, so the frame
	 * is delivered as an error, never as good. That includes a diag
	 * word of 0: every slice after a lost one reads VLD state 0 (G12B,
	 * TheaterSquare 1080p: 0x500 x60, 0xb00 x1, then 0 to the end).
	 */
	if (((error >> 8) & 0xF) != 0x5)
		amvdec_lose_picture(sess, v4l2_m2m_next_dst_buf(sess->m2m_ctx));
	if (error && ((error >> 8) & 0xF) != 0x5)
		dev_warn_ratelimited(core->dev,
				     "h264 lc: signal_done diag=0x%x (vld_fsm=0x%x dblk=0x%x mdec=0x%x) vififo start=%08x curr=%08x end=%08x wp=%08x rp=%08x level=%08x ctrl=%08x buf=%08x wrap=%u\n",
				     error,
				     (error >> 8) & 0xF,
				     (error >> 12) & 0xF,
				     (error >> 16) & 0xFF,
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_START_PTR),
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_CURR_PTR),
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_END_PTR),
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_WP),
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_RP),
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_LEVEL),
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_CONTROL),
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_BUF_CNTL),
				     amvdec_read_dos(core, VLD_MEM_VIFIFO_WRAP_COUNT));
	else if (error)
		dev_dbg(core->dev, "h264 lc: signal_done diag=0x%x (vld_fsm=0x%x dblk=0x%x mdec=0x%x)\n",
			error,
			(error >> 8) & 0xF,
			(error >> 12) & 0xF,
			(error >> 16) & 0xFF);

	/*
	 * SLICE_INFO format per design §5.3:
	 *   [7:0]   slice_idx within current frame
	 *   [15:8]  slice error (0 = OK, see §6 for codes)
	 *   [31:16] MB count processed (for partial slice diagnostics)
	 */
	slice_info = amvdec_read_dos(core, LC_REG_SLICE_INFO);
	slice_err = (slice_info >> 8) & 0xff;

	if (slice_err) {
		dev_err(core->dev,
			"h264 lc: slice %u error 0x%02x mbs=%u\n",
			slice_info & 0xff, slice_err,
			(slice_info >> 16) & 0xffff);
		amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
		amvdec_abort(sess);
		return IRQ_HANDLED;
	}

	h264->slice_count++;
	codec_h264_lc_irb_dump(sess, h264);

	/*
	 * Determine LAST_SLICE by reading back the flags we packed at
	 * LMEM[0x101]. Firmware doesn't interpret these bits; we echo
	 * our own intent. Avoids tracking LAST_SLICE separately in
	 * struct state (which would race if pre_queue fires before the
	 * prior slice's threaded_isr completes).
	 */
	flags_echo = ((u32 *)h264->lmem_vaddr)[0x01];
	last_slice = h264->last_slice;

	dev_dbg(core->dev,
		"h264 lc: slice %u of frame (info=0x%08x flags=0x%08x last=%d)\n",
		h264->slice_count - 1, slice_info, flags_echo, last_slice);

	if (!last_slice) {
		struct vb2_v4l2_buffer *dst_vbuf;
		struct amvdec_timestamp *ts = NULL;
		unsigned long irqflags;
		struct vb2_v4l2_buffer *src = xchg(&sess->held_src, NULL);

		dst_vbuf = v4l2_m2m_next_dst_buf(sess->m2m_ctx);
		if (dst_vbuf) {
			if (src)
				v4l2_m2m_buf_copy_metadata(src, dst_vbuf, true);
			dst_vbuf->is_held = true;
		}

		spin_lock_irqsave(&sess->ts_spinlock, irqflags);
		if (!list_empty(&sess->timestamps)) {
			ts = list_first_entry(&sess->timestamps,
					      struct amvdec_timestamp, list);
			list_del(&ts->list);
		}
		spin_unlock_irqrestore(&sess->ts_spinlock, irqflags);
		kfree(ts);

		amvdec_complete_src_req(sess, src, VB2_BUF_STATE_DONE);
		atomic_dec_if_positive(&sess->esparser_queued_bufs);
		v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);
		return IRQ_HANDLED;
	}

	/*
	 * Last slice of a frame: complete the capture buffer, then signal m2m
	 * that the job is complete.
	 *
	 * The source buffer is NOT completed here: esparser_queue() already
	 * removed it from the m2m queue and marked it DONE when it copied the
	 * slice into the VIFIFO, and recorded its timestamp in sess->timestamps.
	 * A v4l2_m2m_src_buf_remove() here popped the NEXT frame's bitstream,
	 * not yet fed, and completed it undecoded.
	 *
	 *
	 * The capture buffer is the dst queue's head, the one the current
	 * Request queued. It takes the held source buffer's metadata
	 * (v4l2_m2m_buf_copy_metadata: timestamp, timecode, per-frame flags),
	 * the NV12 plane payloads and a sequence number. Then the source and
	 * its Request complete, in that order after the capture buffer: a
	 * stateless client polls the Request, then dequeues the capture buffer
	 * non-blocking, and maps it to its frame by that timestamp.
	 * amvdec_dst_buf_done() itself is not used: it schedules
	 * esparser_queue_work, which feeds every queued source buffer outside
	 * device_run, without its Request's controls, EOS or completion. The
	 * timestamp list entry esparser made for the slice is popped to keep
	 * the list balanced.
	 */
	{
		struct vb2_v4l2_buffer *dst_vbuf;
		struct amvdec_timestamp *ts = NULL;
		unsigned long irqflags;
		/* own the held source before using it: a stop path takes it too */
		struct vb2_v4l2_buffer *src = xchg(&sess->held_src, NULL);

		dst_vbuf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx);

		spin_lock_irqsave(&sess->ts_spinlock, irqflags);
		if (!list_empty(&sess->timestamps)) {
			ts = list_first_entry(&sess->timestamps,
					      struct amvdec_timestamp, list);
			list_del(&ts->list);
		}
		spin_unlock_irqrestore(&sess->ts_spinlock, irqflags);
		kfree(ts);

		if (dst_vbuf) {
			u32 ysz = amvdec_get_output_size(sess);

			if (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M) {
				vb2_set_plane_payload(&dst_vbuf->vb2_buf, 0, ysz);
				vb2_set_plane_payload(&dst_vbuf->vb2_buf, 1, ysz / 2);
			} else {
				vb2_set_plane_payload(&dst_vbuf->vb2_buf, 0,
						      ysz + ysz / 2);
			}
			if (src)
				v4l2_m2m_buf_copy_metadata(src, dst_vbuf, true);
			else
				dev_warn(core->dev,
					 "h264 lc: capture %u done with no held source\n",
					 dst_vbuf->vb2_buf.index);
			dst_vbuf->is_held = false;
			dst_vbuf->sequence = sess->sequence_cap++;
			dst_vbuf->field = V4L2_FIELD_NONE;
			v4l2_m2m_buf_done(dst_vbuf,
					  amvdec_picture_state(sess, dst_vbuf));
			sess->dst_delivered++;
		}
		amvdec_complete_src_req(sess, src, VB2_BUF_STATE_DONE);
		/*
		 * The feed's per-picture count, incremented only for a slice
		 * written whole (esparser_queue): a taken source whose write
		 * failed was never counted, so never go below zero.
		 */
		atomic_dec_if_positive(&sess->esparser_queued_bufs);
	}

	h264->slice_count = 0;
	h264->frame_in_progress = false;

	v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);
	return IRQ_HANDLED;
}

/* H.264 EOS sequence per Annex B. */
static const u8 eos_sequence[] = {
	0x00, 0x00, 0x01, 0x0b,		/* end of sequence NALU */
};

static const u8 *codec_h264_lc_eos_sequence(u32 *len)
{
	*len = ARRAY_SIZE(eos_sequence);
	return eos_sequence;
}

struct amvdec_codec_ops codec_h264_lc_ops = {
	.start = codec_h264_lc_start,
	.stop = codec_h264_lc_stop,
	.pre_queue = codec_h264_lc_pre_queue,
	.set_dst_buf = codec_h264_lc_set_dst_buf,
	.isr = codec_h264_lc_isr,
	.threaded_isr = codec_h264_lc_threaded_isr,
	.eos_sequence = codec_h264_lc_eos_sequence,
};

static int __init codec_h264_lc_mod_init(void)
{
	return amvdec_register_codec(V4L2_PIX_FMT_H264_SLICE,
				     &codec_h264_lc_ops);
}

static void __exit codec_h264_lc_mod_exit(void)
{
	amvdec_unregister_codec(V4L2_PIX_FMT_H264_SLICE,
				&codec_h264_lc_ops);
}

module_init(codec_h264_lc_mod_init);
module_exit(codec_h264_lc_mod_exit);
MODULE_DESCRIPTION("Meson VDEC H.264 LC stateless codec");
MODULE_LICENSE("GPL");
