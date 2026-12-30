// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/unaligned.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "codec_mpeg12.h"
#include "dos_regs.h"
#include "esparser.h"
#include "vdec_helpers.h"

#define SIZE_WORKSPACE		SZ_128K
/* Offset substracted by the firmware from the workspace paddr */
#define WORKSPACE_OFFSET	(5 * SZ_1K)

/* map firmware registers to known MPEG1/2 functions */
#define MREG_SEQ_INFO		AV_SCRATCH_4
	#define MPEG2_SEQ_DAR_MASK	GENMASK(3, 0)
	#define MPEG2_DAR_4_3		2
	#define MPEG2_DAR_16_9		3
	#define MPEG2_DAR_221_100	4
#define MREG_PIC_INFO		AV_SCRATCH_5
#define MREG_PIC_WIDTH		AV_SCRATCH_6
#define MREG_PIC_HEIGHT		AV_SCRATCH_7
#define MREG_BUFFERIN		AV_SCRATCH_8
#define MREG_BUFFEROUT		AV_SCRATCH_9
#define MREG_CMD		AV_SCRATCH_A
#define MREG_CO_MV_START	AV_SCRATCH_B
#define MREG_ERROR_COUNT	AV_SCRATCH_C
#define MREG_FRAME_OFFSET	AV_SCRATCH_D
#define MREG_WAIT_BUFFER	AV_SCRATCH_E
#define MREG_FATAL_ERROR	AV_SCRATCH_F
#define MREG_FORCE_I_RDY	AV_SCRATCH_G

#define PICINFO_PROG		BIT(15)
#define PICINFO_TOP_FIRST	BIT(13)

/*
 * Non-frame firmware notification: BUFFEROUT bits [23:17] all set.
 * The firmware uses this pattern to signal status/error events
 * (e.g., sequence header parsed, error conditions) rather than
 * decoded frame delivery.
 */
#define MPEG12_BUFFEROUT_NOTIFY	GENMASK(23, 17)

/*
 * BUFFEROUT buffer index extraction:
 * The firmware writes (buffer_index + 1) in bits [3:0].
 * Subtract 1 and mask to 3 bits for the 0-7 buffer range.
 */
#define MPEG12_BUFFEROUT_IDX_MASK	0xf

/* Buffers the firmware can use (AV_SCRATCH_0 to 7) */
#define MPEG12_FW_BUFS		8

/* Start codes, the byte behind 00 00 01 */
#define MPEG12_SC_PICTURE	0x00
#define MPEG12_SC_SEQUENCE	0xb3
#define MPEG12_SC_GOP		0xb8

/* picture_coding_type */
#define MPEG12_PIC_I		1
#define MPEG12_PIC_P		2
#define MPEG12_PIC_B		3

/* Reference pictures the firmware wants before it decodes a B picture */
#define MPEG12_FW_REFS		2

/*
 * Pictures it may owe with all input read: a reference it holds back for the
 * order, and one it has just decoded
 */
#define MPEG12_FW_HELD		2

/* How long a shut feed gate may rest on a wrong count */
#define MPEG12_COUNT_CHECK_MS	20

/* A time code jump that makes the firmware count them again, in seconds */
#define MPEG12_FW_GOP_JUMP	8

/*
 * Bogus-offset threshold for first-frame timestamp.  On the first
 * decoded frame the firmware can report a stale high offset (e.g.
 * 0xffffff20) from prior session state.  Any offset with the high
 * bit set is treated as garbage and clamped to 0 so amvdec_dst_buf_done
 * falls back to the session's esparser queue timestamp instead.
 */
#define MPEG12_BOGUS_OFFSET_THRESHOLD	0x80000000

/*
 * MREG_FRAME_OFFSET is normally the picture's start code plus 0xA-0xC
 * (plus the sequence/GOP headers ahead of an I picture), but for a few
 * pictures per stream it reads exactly 0x100 low -- 2 to 5 of 90 on the
 * MPEG-2 bars clip on GXL, at positions that change from run to run.  That
 * lands inside the previous buffer, whose entry is then taken, and the
 * picture after it falls back to the FIFO with a clamped near-duplicate
 * timestamp that gst drops (KI-190).  Matching 0x100 later is safe:
 * esparser starts every buffer at least ESPARSER_MIN_PACKET_SIZE (4 KiB)
 * after the previous one.
 */
#define MPEG12_OFFSET_SLACK		0x100

/* The offset to match against the esparser timestamp list. */
static u32 codec_mpeg12_match_offset(struct amvdec_core *core, u32 offset)
{
	/*
	 * Fix up obviously bogus stream offsets.  After a hardware reset
	 * the VLD can retain residual state that causes the firmware to
	 * report a stale offset (e.g. 0xffffff20) for the first decoded
	 * frame.  The frame DATA is valid (the firmware decoded into the
	 * correct canvas buffer), but the offset would cause timestamp
	 * matching to consume the wrong timestamp.  Clamp to 0 so it
	 * matches the first queued timestamp instead.
	 */
	if (offset >= MPEG12_BOGUS_OFFSET_THRESHOLD) {
		dev_dbg(core->dev, "MPEG12: fixing bogus offset %08x -> 0\n",
			offset);
		return 0;
	}
	return offset + MPEG12_OFFSET_SLACK;
}

/* PIC_HEAD_INFO_INIT is defined in dos_regs.h */

struct codec_mpeg12 {
	/* Buffer for the MPEG1/2 Workspace */
	void	  *workspace_vaddr;
	dma_addr_t workspace_paddr;

	/*
	 * The threaded ISR and the poll loops of codec_mpeg12_drain() both take
	 * the pictures that the firmware posts in MREG_BUFFEROUT. Held from the
	 * read of a post to its delivery: a post is consumed once, and the next
	 * one, which the firmware may make as soon as BUFFEROUT is cleared, is
	 * not delivered before it. Both can sleep.
	 */
	struct mutex bufferout_lock;

	/*
	 * What the firmware knows of the stream fed so far, see
	 * codec_mpeg12_has_picture().
	 */
	bool seq_seen;		/* a sequence header */
	bool key_seen;		/* an I picture */
	unsigned int refs;	/* reference pictures, up to MPEG12_FW_REFS */
	u32 gop_time;		/* time code of the last GOP, in seconds */

	/* Looks for a wrong count, see codec_mpeg12_count_work() */
	struct amvdec_session *sess;
	struct delayed_work count_work;
	int seen_count;		/* at the last look, or -1 */
	u32 seen_rp;
};

static const u8 eos_sequence[SZ_1K] = { 0x00, 0x00, 0x01, 0xB7 };

static const u8 *codec_mpeg12_eos_sequence(u32 *len)
{
	*len = ARRAY_SIZE(eos_sequence);
	return eos_sequence;
}

static int codec_mpeg12_can_recycle(struct amvdec_core *core)
{
	return !amvdec_read_dos(core, MREG_BUFFERIN);
}

static void codec_mpeg12_recycle(struct amvdec_core *core, u32 buf_idx)
{
	int fw_idx = amvdec_fw_buf_idx(core, buf_idx);

	if (fw_idx >= 0)
		amvdec_write_dos(core, MREG_BUFFERIN, fw_idx + 1);
}

/*
 * esparser_queued_bufs only falls with pictures, and the firmware does not
 * report input that gives none.  codec_mpeg12_has_picture() leaves that out,
 * but not all of it: two fields in two buffers, or a picture lost at a sequence
 * end.  What is counted too much stays and shuts the feed gate for good.
 *
 * With all input read and no buffer to wait for, the firmware owes no more than
 * MPEG12_FW_HELD pictures.  So a higher count is wrong if nothing has moved
 * between two looks: bring it down, and let the gate decide again.  A count that
 * can be true stays, the client may hold the buffers.
 */
static void codec_mpeg12_count_work(struct work_struct *work)
{
	struct codec_mpeg12 *mpeg12 =
		container_of(work, struct codec_mpeg12, count_work.work);
	struct amvdec_session *sess = mpeg12->sess;
	struct amvdec_core *core = sess->core;
	bool idle;
	u32 level, rp;
	int count;

	if (READ_ONCE(sess->aborted))
		return;
	/* codec_mpeg12_stop() waits for this work with the lock held */
	if (!mutex_trylock(&sess->lock))
		goto again;

	count = atomic_read(&sess->esparser_queued_bufs);
	if (READ_ONCE(sess->aborted) || count <= MPEG12_FW_HELD ||
	    !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx)) {
		mutex_unlock(&sess->lock);
		return;
	}

	level = amvdec_read_dos(core, VLD_MEM_VIFIFO_LEVEL);
	rp = amvdec_read_dos(core, VLD_MEM_VIFIFO_RP);
	/* a finished picture that waits for a buffer is still in the count */
	idle = level <= VDEC_1_VIFIFO_STARVED &&
	       list_empty(&sess->pending_frames) &&
	       !amvdec_read_dos(core, MREG_WAIT_BUFFER) &&
	       !amvdec_read_dos(core, MREG_BUFFEROUT);
	if (idle && count == mpeg12->seen_count && rp == mpeg12->seen_rp &&
	    atomic_cmpxchg(&sess->esparser_queued_bufs, count,
			   MPEG12_FW_HELD) == count) {
		dev_dbg(core->dev,
			"MPEG12: %d pictures counted, none to come, VIFIFO level %u: count set to %d\n",
			count, level, MPEG12_FW_HELD);
		mutex_unlock(&sess->lock);
		schedule_work(&sess->esparser_queue_work);
		return;
	}
	mpeg12->seen_count = idle ? count : -1;
	mpeg12->seen_rp = rp;
	mutex_unlock(&sess->lock);

again:
	schedule_delayed_work(&mpeg12->count_work,
			      msecs_to_jiffies(MPEG12_COUNT_CHECK_MS));
}

/* The feed gate is shut.  sess->lock held. */
static void codec_mpeg12_feed_held(struct amvdec_session *sess)
{
	struct codec_mpeg12 *mpeg12 = sess->priv;

	if (!mpeg12 || READ_ONCE(sess->aborted) ||
	    atomic_read(&sess->esparser_queued_bufs) <= MPEG12_FW_HELD ||
	    delayed_work_pending(&mpeg12->count_work))
		return;

	mpeg12->seen_count = -1;
	schedule_delayed_work(&mpeg12->count_work,
			      msecs_to_jiffies(MPEG12_COUNT_CHECK_MS));
}

static int codec_mpeg12_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg12 *mpeg12;
	int ret;

	mpeg12 = kzalloc(sizeof(*mpeg12), GFP_KERNEL);
	if (!mpeg12)
		return -ENOMEM;

	mutex_init(&mpeg12->bufferout_lock);
	INIT_DELAYED_WORK(&mpeg12->count_work, codec_mpeg12_count_work);
	mpeg12->sess = sess;

	/* Allocate some memory for the MPEG1/2 decoder's state */
	mpeg12->workspace_vaddr = dma_alloc_coherent(core->dev, SIZE_WORKSPACE,
						     &mpeg12->workspace_paddr,
						     GFP_KERNEL);
	if (!mpeg12->workspace_vaddr) {
		dev_err(core->dev, "Failed to request MPEG 1/2 Workspace\n");
		ret = -ENOMEM;
		goto free_mpeg12;
	}

	ret = amvdec_set_canvases(sess, (u32[]){ AV_SCRATCH_0, 0 },
					(u32[]){ MPEG12_FW_BUFS, 0 });
	if (ret)
		goto free_workspace;

	/*
	 * Full BSP IQIDCT/MC/VLD reset sequence to flush stale SRAM
	 * data.  The vdec_1_start() reset (DOS_SW_RESET0=0xfffffffc)
	 * does not include MDEC_SW_RESET, so IQIDCT SRAM can retain
	 * data from prior decode sessions on all platforms.
	 *
	 * On G12A+, SRAM is never hardware-zeroed, causing ~34dB PSNR
	 * (vs ~62dB correct) due to corrupted DCT coefficients.
	 * On GXL, SRAM powers up zeroed at boot but can accumulate
	 * stale data across decode sessions, causing intermittent
	 * MPEG1 PSNR drops (~27-30dB) on ~9% of decodes.
	 *
	 * The stateless codec (codec_mpeg12_stateless.c) already
	 * performs this reset unconditionally on all platforms.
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

	amvdec_write_dos(core, POWER_CTL_VLD, POWER_CTL_VLD_ENABLE);
	amvdec_write_dos(core, MREG_CO_MV_START,
			 mpeg12->workspace_paddr + WORKSPACE_OFFSET);

	amvdec_write_dos(core, MPEG1_2_REG, 0);
	amvdec_write_dos(core, PSCALE_CTRL, 0);
	amvdec_write_dos(core, PIC_HEAD_INFO, PIC_HEAD_INFO_INIT);
	amvdec_write_dos(core, M4_CONTROL_REG, 0);
	amvdec_write_dos(core, MREG_BUFFERIN, 0);
	amvdec_write_dos(core, MREG_BUFFEROUT, 0);
	amvdec_write_dos(core, MREG_CMD, (sess->width << 16) | sess->height);
	amvdec_write_dos(core, MREG_ERROR_COUNT, 0);
	amvdec_write_dos(core, MREG_FATAL_ERROR, 0);
	amvdec_write_dos(core, MREG_WAIT_BUFFER, 0);
	/*
	 * Not 0: pictures ahead of the first I picture are decoded, not
	 * dropped, and codec_mpeg12_has_picture() counts on that.  Until here
	 * the register holds numbers of scratch canvases, see
	 * amvdec_fill_scratch_canvases().
	 */
	amvdec_write_dos(core, MREG_FORCE_I_RDY, 1);

	/*
	 * On G12A+, reset IQIDCT_CONTROL to clear stale state from prior
	 * decode sessions. The IQIDCT block retains bits set by other
	 * codecs (e.g. H.264 sets bit 16 for dcac_dma_read_cache_disable).
	 * Without clearing on SM1, PSNR alternates between ~26dB and ~34dB
	 * on successive decodes.
	 *
	 * On GXL, do NOT write this register -- the hardware reset value
	 * is correct and writing 0 causes PSNR regression (65dB -> 26dB).
	 * The BSP mpeg12 driver does not touch IQIDCT_CONTROL.
	 */
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, IQIDCT_CONTROL, 0);

	/*
	 * On SM1, MDEC_PIC_DC_CTRL bit 31 is required for proper VDEC1
	 * decoder operation.  The vdec_1 start path clears it before
	 * codec start, so codecs that need it must set it explicitly.
	 * Without this, SM1/G12B produce lower-quality output (PSNR drop
	 * from ~62dB to ~34dB).
	 */
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos_bits(core, MDEC_PIC_DC_CTRL,
				      MDEC_PIC_DC_CTRL_OLD_MODE);

	sess->keyframe_found = 1;
	sess->priv = mpeg12;

	return 0;

free_workspace:
	dma_free_coherent(core->dev, SIZE_WORKSPACE, mpeg12->workspace_vaddr,
			  mpeg12->workspace_paddr);
free_mpeg12:
	kfree(mpeg12);

	return ret;
}

static int codec_mpeg12_stop(struct amvdec_session *sess)
{
	struct codec_mpeg12 *mpeg12 = sess->priv;
	struct amvdec_core *core = sess->core;

	cancel_delayed_work_sync(&mpeg12->count_work);
	/*
	 * The mailbox interrupt is masked.  Wait for a handler that was already
	 * running: it takes bufferout_lock, and a restart frees sess->priv.
	 */
	synchronize_irq(core->irq);

	if (mpeg12->workspace_vaddr) {
		dma_free_coherent(core->dev, SIZE_WORKSPACE,
				  mpeg12->workspace_vaddr,
				  mpeg12->workspace_paddr);
		mpeg12->workspace_vaddr = NULL;
	}

	return 0;
}

static void codec_mpeg12_update_dar(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	u32 seq = amvdec_read_dos(core, MREG_SEQ_INFO);
	u32 ar = seq & MPEG2_SEQ_DAR_MASK;

	switch (ar) {
	case MPEG2_DAR_4_3:
		amvdec_set_par_from_dar(sess, 4, 3);
		break;
	case MPEG2_DAR_16_9:
		amvdec_set_par_from_dar(sess, 16, 9);
		break;
	case MPEG2_DAR_221_100:
		amvdec_set_par_from_dar(sess, 221, 100);
		break;
	default:
		sess->pixelaspect.numerator = 1;
		sess->pixelaspect.denominator = 1;
		break;
	}
}

static irqreturn_t codec_mpeg12_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg12 *mpeg12 = sess->priv;
	u32 reg;
	u32 pic_info;
	u32 is_progressive;
	u32 buffer_index;
	u32 field = V4L2_FIELD_NONE;
	u32 offset;

	amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);
	reg = amvdec_read_dos(core, MREG_FATAL_ERROR);
	if (reg == 1) {
		dev_err(core->dev, "MPEG1/2 fatal error\n");
		amvdec_abort(sess);
		return IRQ_HANDLED;
	}

	/*
	 * Claim the firmware frame post: read BUFFEROUT (and its
	 * PIC_INFO/FRAME_OFFSET companions), then clear BUFFEROUT to 0.
	 * Deliver it under the same lock (see bufferout_lock).
	 */
	mutex_lock(&mpeg12->bufferout_lock);
	reg = amvdec_read_dos(core, MREG_BUFFEROUT);
	if (reg) {
		pic_info = amvdec_read_dos(core, MREG_PIC_INFO);
		offset = amvdec_read_dos(core, MREG_FRAME_OFFSET);
		amvdec_clock_point(core);
		amvdec_write_dos(core, MREG_BUFFEROUT, 0);
	}

	if (!reg)
		goto unlock;

	/* Non-frame firmware notification -- status/error event */
	if ((reg & MPEG12_BUFFEROUT_NOTIFY) == MPEG12_BUFFEROUT_NOTIFY)
		goto unlock;

	is_progressive = pic_info & PICINFO_PROG;

	if (!is_progressive)
		field = (pic_info & PICINFO_TOP_FIRST) ?
			V4L2_FIELD_INTERLACED_TB :
			V4L2_FIELD_INTERLACED_BT;

	codec_mpeg12_update_dar(sess);
	buffer_index = ((reg & MPEG12_BUFFEROUT_IDX_MASK) - 1) & 7;
	offset = codec_mpeg12_match_offset(core, offset);
	amvdec_dst_buf_done_idx(sess, buffer_index, offset, field);

unlock:
	mutex_unlock(&mpeg12->bufferout_lock);
	return IRQ_HANDLED;
}

static irqreturn_t codec_mpeg12_isr(struct amvdec_session *sess)
{
	return IRQ_WAKE_THREAD;
}

/*
 * How long the firmware may sit with nothing to deliver before the drain
 * stops waiting for it.  A 1080p picture decodes in well under this, and
 * the firmware flushes its held pictures right after the sequence end.
 */
#define MPEG12_DRAIN_IDLE_MS	200

/*
 * Is the drain still getting somewhere? Its loops give up on a firmware that
 * does nothing for 2 s, not on one that needs longer for its input: a picture
 * came out, or the firmware read on, or the client still has pictures to
 * collect before it can return a buffer (as vdec_drain_wait_queued()).
 */
struct mpeg12_drain_pos {
	int queued;
	u32 rp;
};

static bool mpeg12_drain_moved(struct amvdec_session *sess,
			      struct mpeg12_drain_pos *pos)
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
 * codec_mpeg12_drain_idle() - true once the firmware has been idle for
 * MPEG12_DRAIN_IDLE_MS: no frame delivered (by the ISR or the poll, both
 * visible as esparser_queued_bufs moving), not waiting for a free capture
 * buffer (MREG_WAIT_BUFFER, set at gxl_mpeg12.bin 0x03fe and cleared at
 * 0x040f), and no source buffer left to feed.
 *
 * The drain's two poll loops otherwise run their full ~2.5 s each when a
 * picture is never posted: KI-136, the last picture of an I/P-only
 * stream (89 posts for 89 delivered frames of 90).
 */
static bool codec_mpeg12_drain_idle(struct amvdec_session *sess,
				    int *last_queued,
				    unsigned long *last_activity)
{
	struct amvdec_core *core = sess->core;
	int queued = atomic_read(&sess->esparser_queued_bufs);

	if (queued != *last_queued ||
	    amvdec_read_dos(core, MREG_WAIT_BUFFER) ||
	    amvdec_input_before_stop(sess)) {
		*last_queued = queued;
		*last_activity = jiffies;
		return false;
	}

	return time_after(jiffies, *last_activity +
			  msecs_to_jiffies(MPEG12_DRAIN_IDLE_MS));
}

/*
 * Is something from before the stop command still to come out?  Also a buffer
 * that is not fed yet: the count may be 0 then, as a header or a dropped picture
 * is not in it, and the sequence end must not get ahead of it.  At a STREAMOFF
 * or close, no.
 */
static bool codec_mpeg12_drain_owes(struct amvdec_session *sess)
{
	if (READ_ONCE(sess->aborted) || READ_ONCE(sess->drain_cancel))
		return false;

	if (atomic_read(&sess->stop_src) > 0) {
		/* the feed may stop after one buffer: should_stop is set */
		schedule_work(&sess->esparser_queue_work);
		return true;
	}
	/*
	 * The feed counts a picture first and takes the buffer off stop_src
	 * then (atomic_dec_if_positive() orders the two): read them the other
	 * way round.
	 */
	smp_rmb();

	return atomic_read(&sess->esparser_queued_bufs) > 0;
}

/**
 * codec_mpeg12_drain() - Actively drain buffered frames from the firmware.
 *
 * The MPEG1/2 firmware buffers frames internally for B-frame reordering.
 * At end-of-stream, a sequence_end_code (0x000001B7) triggers the firmware
 * to flush these buffered frames.  The firmware writes each frame's
 * buffer_index+1 to MREG_BUFFEROUT and busy-waits until the driver clears
 * it to 0.
 *
 * The passive vdec_wait_inactive() approach (200ms timeout) misses frames
 * because:
 *  - The firmware may still be flushing when the timeout expires
 *  - Without active buffer recycling, the firmware stalls waiting for
 *    BUFFEROUT to be cleared
 *
 * This function sends the EOS sequence, then actively polls BUFFEROUT
 * to collect all remaining frames.
 */
static void codec_mpeg12_drain(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg12 *mpeg12 = sess->priv;
	u32 reg, buffer_index, pic_info, offset;
	u32 field;
	u32 eos_len;
	const u8 *eos_data;
	bool deliver, ended, counted, paused;
	struct mpeg12_drain_pos pos = { };
	int attempts = 0;
	int last_queued = atomic_read(&sess->esparser_queued_bufs);
	unsigned long last_activity = jiffies;

	/*
	 * Keep the MBOX1 interrupt ENABLED during drain on every platform
	 * so the IRQ-paced threaded ISR delivers the firmware's EOS-flush
	 * frames in display order -- the BUFFEROUT bufferout_lock makes the
	 * ISR and the poll loop mutually exclusive, so they cannot
	 * double-consume a post (the GXL +1 race) or deliver two posts in
	 * the wrong order, and the poll never has to
	 * free-run-deliver the tail.
	 *
	 * History: G12A+ used to DISABLE MBOX1 here (and the poll became the
	 * sole consumer) to avoid a different failure -- with should_stop=1
	 * the ISR DROPS frames when all capture buffers are in userspace,
	 * losing 30-70% of frames on SM1.  But the free-running poll delivers
	 * the EOS-flush tail OUT OF DISPLAY ORDER (frames mis-slotted +
	 * duplicated -- proven by MSE frame-map on GXL-masked, G12B and SM1).
	 * The correct combination is: leave the ISR enabled (paced, in-order
	 * delivery) + serialize BUFFEROUT via the lock.  A frame without a
	 * capture buffer is deferred, whatever should_stop says.
	 *
	 * should_stop stays set: the stop of a queue, the client's QBUF and the
	 * watchdog see by it that a drain runs.  The firmware keeps running
	 * (MPSR!=0), posting BUFFEROUT and spinning until the driver clears it
	 * (ISR or poll, lock-serialized).
	 */

	/*
	 * Pre-EOS active drain: poll BUFFEROUT to pick up any frames
	 * the firmware decoded but the ISR hasn't serviced yet.
	 *
	 * The drain never releases a buffer it delivers: the client's QBUF
	 * does, through the recycle thread.  Until then the client reads it.
	 *
	 * 1000 iterations * 2ms = 2s without any progress.  The 2ms poll interval
	 * (vs 10ms) gives 5x better responsiveness to firmware BUFFEROUT
	 * writes; we notice a new frame ~2ms after the firmware posts it
	 * instead of up to 10ms.  Saves 4ms average per drain frame.
	 */
	while (codec_mpeg12_drain_owes(sess) && attempts++ < 1000) {
		/* before BUFFEROUT, so that nothing posted until now is missed */
		ended = smp_load_acquire(&sess->aborted);
		/* Claim and deliver under one lock (see bufferout_lock). */
		deliver = false;
		mutex_lock(&mpeg12->bufferout_lock);
		reg = amvdec_read_dos(core, MREG_BUFFEROUT);
		if (reg) {
			deliver = (reg & MPEG12_BUFFEROUT_NOTIFY) !=
				  MPEG12_BUFFEROUT_NOTIFY;
			if (deliver) {
				pic_info = amvdec_read_dos(core, MREG_PIC_INFO);
				offset = amvdec_read_dos(core, MREG_FRAME_OFFSET);
			}
			amvdec_clock_point(core);
			amvdec_write_dos(core, MREG_BUFFEROUT, 0);
		}

		if (deliver) {
			field = V4L2_FIELD_NONE;
			if (!(pic_info & PICINFO_PROG))
				field = (pic_info & PICINFO_TOP_FIRST) ?
					V4L2_FIELD_INTERLACED_TB :
					V4L2_FIELD_INTERLACED_BT;

			buffer_index = ((reg & MPEG12_BUFFEROUT_IDX_MASK) - 1) & 7;
			offset = codec_mpeg12_match_offset(core, offset);
			amvdec_dst_buf_done_idx(sess, buffer_index,
						offset, field);
			mutex_unlock(&mpeg12->bufferout_lock);
			continue;
		}
		mutex_unlock(&mpeg12->bufferout_lock);
		/*
		 * The session has ended and its firmware is halted, or will be
		 * at once: nothing more comes. The loop's condition can end it
		 * too, with a picture unread, which the client would drop.
		 */
		if (ended)
			goto out;
		/*
		 * Idle before the sequence end: the firmware is holding its
		 * reorder-delayed picture(s) and will post nothing until the
		 * sequence end arrives -- send it now.
		 */
		if (amvdec_drain_paused(sess)) {
			attempts = 0;
			last_activity = jiffies;
		} else if (codec_mpeg12_drain_idle(sess, &last_queued,
						   &last_activity)) {
			break;
		}
		if (mpeg12_drain_moved(sess, &pos))
			attempts = 0;
		usleep_range(2000, 3000);
	}

	if (READ_ONCE(sess->aborted) || READ_ONCE(sess->drain_cancel))
		goto out;
	counted = atomic_read(&sess->esparser_queued_bufs) <= 0;

	/*
	 * Send sequence_end_code to trigger firmware flush of any
	 * internally buffered frames (B-frame reordering delay).
	 *
	 * The count is of input buffers, and falls with pictures. If a buffer
	 * had more than one picture it is at zero too soon, with a picture
	 * still held back: send the code then too, and give the ISR time to
	 * deliver that picture, since the loop below has nothing to go by. That
	 * time starts when the client no longer holds the buffer it needs.
	 */
	eos_data = codec_mpeg12_eos_sequence(&eos_len);
	esparser_queue_eos(core, eos_data, eos_len);
	if (counted) {
		do {
			paused = amvdec_drain_paused(sess);
			msleep(50);
		} while (paused || amvdec_drain_paused(sess));
	} else {
		usleep_range(5000, 6000);
	}

	/*
	 * Poll BUFFEROUT for EOS-flushed frames.  Use
	 * esparser_queued_bufs as the primary exit condition since
	 * the threaded ISR races with this loop.
	 *
	 * Max 1000 iterations * 2ms = 2s without any progress.
	 */
	attempts = 0;
	last_queued = atomic_read(&sess->esparser_queued_bufs);
	last_activity = jiffies;
	while (attempts++ < 1000) {
		if (atomic_read(&sess->esparser_queued_bufs) <= 0)
			break;
		/* A seek waits for this, and the client cannot fetch then. */
		if (READ_ONCE(sess->drain_cancel))
			break;
		/* Idle after the sequence end: a picture that was never posted. */
		if (amvdec_drain_paused(sess)) {
			attempts = 0;
			last_activity = jiffies;
		} else if (codec_mpeg12_drain_idle(sess, &last_queued,
						   &last_activity)) {
			break;
		}

		/* before BUFFEROUT, so that nothing posted until now is missed */
		ended = smp_load_acquire(&sess->aborted);
		/* Claim and deliver under one lock (see bufferout_lock). */
		deliver = false;
		mutex_lock(&mpeg12->bufferout_lock);
		reg = amvdec_read_dos(core, MREG_BUFFEROUT);
		if (reg) {
			deliver = (reg & MPEG12_BUFFEROUT_NOTIFY) !=
				  MPEG12_BUFFEROUT_NOTIFY;
			if (deliver) {
				pic_info = amvdec_read_dos(core, MREG_PIC_INFO);
				offset = amvdec_read_dos(core, MREG_FRAME_OFFSET);
			}
			amvdec_clock_point(core);
			amvdec_write_dos(core, MREG_BUFFEROUT, 0);
		}

		if (!deliver)
			mutex_unlock(&mpeg12->bufferout_lock);
		if (!reg) {
			if (ended)
				break;
			if (mpeg12_drain_moved(sess, &pos))
				attempts = 0;
			usleep_range(2000, 3000);
			continue;
		}
		if (!deliver)
			continue;

		field = V4L2_FIELD_NONE;
		if (!(pic_info & PICINFO_PROG))
			field = (pic_info & PICINFO_TOP_FIRST) ?
				V4L2_FIELD_INTERLACED_TB :
				V4L2_FIELD_INTERLACED_BT;

		buffer_index = ((reg & MPEG12_BUFFEROUT_IDX_MASK) - 1) & 7;
		offset = codec_mpeg12_match_offset(core, offset);
		amvdec_dst_buf_done_idx(sess, buffer_index, offset, field);
		mutex_unlock(&mpeg12->bufferout_lock);
	}

out:
	/*
	 * The gxl_mpeg12.bin firmware has a known limitation: its
	 * sequence_end handler (0x02e8) skips one of two buffered
	 * frames when the backward reference index is invalid, which
	 * occurs with I/P-only content.  The firmware consumes the
	 * source bitstream but never signals BUFFEROUT for the last
	 * reference frame.
	 *
	 * When this happens, esparser_queued_bufs is stuck at 1 with
	 * BUFFEROUT=0 and WAIT_BUFFER=0 (firmware idle).  Force the
	 * counter to zero so the post-drain wait in vdec_drain_work
	 * does not stall for 5s.  The affected frame's pixels are
	 * correct (decoded into a canvas) but are lost to userspace.
	 */
	if (atomic_read(&sess->esparser_queued_bufs) > 0) {
		dev_dbg(core->dev,
			"MPEG12 drain: forcing queued count from %d to 0 (firmware EOS limitation)\n",
			atomic_read(&sess->esparser_queued_bufs));
		atomic_set(&sess->esparser_queued_bufs, 0);
	}
}

/*
 * A GOP header with broken_link set, whose time code runs back or jumps, makes
 * the firmware count its reference pictures again (gxl_mpeg12.bin 0x071e).
 */
static void codec_mpeg12_note_gop(struct codec_mpeg12 *mpeg12, const u8 *data)
{
	u32 gop = get_unaligned_be32(data);
	u32 last = mpeg12->gop_time;
	u32 now = ((gop >> 26) & 0x1f) * 3600 + ((gop >> 20) & 0x3f) * 60 +
		  ((gop >> 13) & 0x3f);

	mpeg12->gop_time = now;
	if ((gop & BIT(5)) &&
	    (now < last || now - last >= MPEG12_FW_GOP_JUMP)) {
		mpeg12->refs = 0;
		mpeg12->gop_time = 0;
	}
}

/* Does the firmware decode this picture? As gxl_mpeg12.bin 0x0350-0x036e. */
static bool codec_mpeg12_note_picture(struct codec_mpeg12 *mpeg12, u8 type)
{
	if (type < MPEG12_PIC_I || type > MPEG12_PIC_B)
		return false;

	if (type == MPEG12_PIC_I)
		mpeg12->key_seen = true;
	if (!mpeg12->key_seen || mpeg12->refs >= MPEG12_FW_REFS)
		return true;

	if (type == MPEG12_PIC_B || (type == MPEG12_PIC_P && !mpeg12->refs))
		return false;

	mpeg12->refs++;
	return true;
}

/*
 * The firmware drops pictures that lack a reference, such as the B pictures
 * behind the first I picture of an open GOP, and does not report them: it goes
 * on to the next start code.  It also drops all that comes ahead of the first
 * sequence header.  So follow its rule here, in the stream as it is fed.
 *
 * Two field pictures of a frame are two pictures for that rule, but one buffer
 * that holds both gives one picture.
 *
 * A buffer with several frames counts as one, and what is behind its first
 * picture may be passed over.  Then the count is too low: the feed runs ahead,
 * and the firmware waits for a buffer by itself.
 */
static bool codec_mpeg12_has_picture(struct amvdec_session *sess,
				     const u8 *data, u32 size)
{
	struct codec_mpeg12 *mpeg12 = sess->priv;
	bool picture = false;
	u32 i;

	if (!mpeg12 || !data)
		return true;

	if (sess->seq_replayed)
		mpeg12->seq_seen = true;

	for (i = 0; i + 3 < size; i++) {
		if (data[i] || data[i + 1] || data[i + 2] != 1)
			continue;

		if (data[i + 3] == MPEG12_SC_SEQUENCE) {
			mpeg12->seq_seen = true;
		} else if (!mpeg12->seq_seen) {
			continue;
		} else if (data[i + 3] == MPEG12_SC_GOP) {
			if (i + 7 < size)
				codec_mpeg12_note_gop(mpeg12, &data[i + 4]);
		} else if (data[i + 3] == MPEG12_SC_PICTURE) {
			if (i + 5 >= size ||
			    codec_mpeg12_note_picture(mpeg12,
						      (data[i + 5] >> 3) & 7))
				picture = true;
			/* The rest matters only while references are counted. */
			if (picture && (!mpeg12->key_seen ||
					mpeg12->refs >= MPEG12_FW_REFS))
				return true;
		}
	}

	return picture;
}

static bool codec_mpeg12_waits_for_client(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	return amvdec_read_dos(core, MREG_WAIT_BUFFER) &&
	       codec_mpeg12_can_recycle(core) && amvdec_client_holds_buf(sess);
}

struct amvdec_codec_ops codec_mpeg12_ops = {
	.start = codec_mpeg12_start,
	.stop = codec_mpeg12_stop,
	.isr = codec_mpeg12_isr,
	.threaded_isr = codec_mpeg12_threaded_isr,
	.can_recycle = codec_mpeg12_can_recycle,
	.recycle = codec_mpeg12_recycle,
	.drain = codec_mpeg12_drain,
	.has_picture = codec_mpeg12_has_picture,
	.feed_held = codec_mpeg12_feed_held,
	.stop_holds_feed = true,
	.seek_restarts = true,
	.waits_for_client = codec_mpeg12_waits_for_client,
};

static int __init codec_mpeg12_mod_init(void)
{
	int ret;

	ret = amvdec_register_codec(V4L2_PIX_FMT_MPEG1, &codec_mpeg12_ops);
	if (ret)
		return ret;

	ret = amvdec_register_codec(V4L2_PIX_FMT_MPEG2, &codec_mpeg12_ops);
	if (ret) {
		amvdec_unregister_codec(V4L2_PIX_FMT_MPEG1, &codec_mpeg12_ops);
		return ret;
	}

	return 0;
}

static void __exit codec_mpeg12_mod_exit(void)
{
	amvdec_unregister_codec(V4L2_PIX_FMT_MPEG2, &codec_mpeg12_ops);
	amvdec_unregister_codec(V4L2_PIX_FMT_MPEG1, &codec_mpeg12_ops);
}

module_init(codec_mpeg12_mod_init);
module_exit(codec_mpeg12_mod_exit);
MODULE_DESCRIPTION("Meson VDEC MPEG-1/2 codec");
MODULE_LICENSE("GPL");
