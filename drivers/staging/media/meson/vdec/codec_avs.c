// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026
 *
 * AVS (Audio Video Standard, GB/T 20090.2) decoder, using VDEC_1 engine.
 * Based on BSP avs_multi/avs_multi.c and upstream codec_mpeg4.c pattern.
 *
 * AVS is the Chinese national video coding standard (Jizhun profile).
 * Hardware support: GXL, GXM, G12A, G12B, SM1 (all via VDEC_1 engine).
 * Max resolution: 1920x1088 (coded HD, 120x68 macroblocks) on all platforms.
 * Not CMA-clamped: eight NV12 capture buffers at that size are ~25 MB, which
 * the smallest pool (128 MB) holds, like the other VDEC_1 codecs.
 * Output format: NV12 (VDEC_1 canvas output).
 *
 * Firmware protocol:
 *   - AVS_BUFFERIN (AV_SCRATCH_8): host writes recycle bitmask
 *   - AVS_BUFFEROUT (AV_SCRATCH_9): firmware writes decoded buffer index
 *   - DECODE_STATUS (AV_SCRATCH_H): firmware writes decode status code
 *   - DECODE_MODE (AV_SCRATCH_6): host writes decode mode (single/multi)
 *   - MEM_OFFSET_REG (AV_SCRATCH_F): host writes workspace offset
 *
 * Status codes (DECODE_STATUS & 0xff):
 *   0x01 = PIC_DONE (frame decoded)
 *   0x02 = DECODE_BUF_EMPTY
 *   0x03 = SEARCH_BUF_EMPTY
 *   0x04 = SKIP_PIC_DONE
 */

#include <linux/module.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "codec_avs.h"
#include "dos_regs.h"
#include "esparser.h"
#include "hevc_regs.h"
#include "vdec_helpers.h"

/* BSP single-instance avs.c WORKSPACE_SIZE */
#define SIZE_WORKSPACE		(4 * SZ_1M)

/*
 * The single-instance firmware (gxl_avs.bin, sm1_avs.bin) does not take its
 * canvas IDs from the host.  It reads AV_SCRATCH_0..3 once at reset and
 * discards them, then picks buffer i's reconstruction canvas from a table of
 * immediates: li r10, (2i+1)<<8 | 2i; lui r10, 2i+1 -- i.e. fixed canvases
 * 2i (Y) and 2i+1 (UV), the BSP's canvas_base 0 layout.  The reference
 * canvases are shifted from that value, seeded at init by li r4/r5/r6 with
 * buffers 0-2.  AV_SCRATCH_H selects 4 buffers (0) or 8 (non-zero).
 *
 * Measured on sm1_avs.bin (sha256 a168af959bc778d7): table at 0x046a,
 * seeds at 0x069c.  gxl_avs.bin (2129b5ad3025662f): table at 0x0529.
 * This driver allocates its canvases from the shared pool, so it rewrites
 * the immediates with them (codec_avs_patch_imem()).
 */
#define AVS_FW_BUFS		8
#define AVS_INSN_LI(rd, imm)	(0x06800000 | ((u32)(u16)(imm) << 6) | (rd))
#define AVS_INSN_LUI(rd, imm)	(0x06c00000 | ((u32)(u16)(imm) << 6) | (rd))
#define AVS_FW_CANVAS(i)	((((2 * (i) + 1) << 8) | (2 * (i))) & 0xffff)
#define AVS_R4			4
#define AVS_R10			10
/* Offsets of buffer i's li r10 from buffer 0's in both firmwares */
static const u8 avs_fw_table_off[AVS_FW_BUFS] = {
	0, 5, 10, 14, 22, 26, 30, 34,
};

/* AV_SCRATCH_H in the single-instance protocol: 0 = 4 buffers, else 8 */
#define AVS_8BUF_FLAG		AV_SCRATCH_H

/*
 * The firmware reads that flag at every picture, and also writes a stream
 * pointer to the same register (gxl_avs.bin 0x06d7), so its value does not
 * last.  Its two reads, mfcr r7/r10 at these offsets from the table (GXL
 * 0x0502/0x053b, SM1 0x0443/0x047c), are replaced by constants.
 */
#define AVS_FW_FLAG_OFF_MAX	0x27	/* words before the table */
#define AVS_FW_FLAG_OFF_PICK	0x12	/* words after its start */
#define AVS_INSN_MFCR_H(rd)	(0x0649d100 | (rd))
#define AVS_R7			7

/*
 * The AVS firmware addresses its workspace via hardcoded internal addresses
 * starting at RV_AI_BUFF_START_ADDR.  MEM_OFFSET_REG tells the firmware the
 * delta between internal addresses and the actual physical address.
 * BSP reference: avs_multi.c uses RV_AI_BUFF_START_ADDR = 0x01a00000.
 * Note: this is different from MPEG4's DCAC_BUFF_START_IP (0x02b00000).
 */
#define RV_AI_BUFF_START_ADDR	0x01a00000

/* Firmware register mapping (BSP avs_multi.c) */
#define AVS_PIC_RATIO		AV_SCRATCH_0
#define AVS_PIC_INFO		AV_SCRATCH_1
#define AVS_FRAME_RATE		AV_SCRATCH_3
#define AVS_SOS_COUNT		AV_SCRATCH_7
#define AVS_BUFFERIN		AV_SCRATCH_8
#define AVS_BUFFEROUT		AV_SCRATCH_9
#define AVS_REPEAT_COUNT	AV_SCRATCH_A
#define AVS_TIME_STAMP		AV_SCRATCH_B
#define AVS_OFFSET_REG		AV_SCRATCH_C
#define MEM_OFFSET_REG		AV_SCRATCH_F
#define AVS_ERROR_RECOVERY_MODE	AV_SCRATCH_G
#define DECODE_STATUS		AV_SCRATCH_H
#define DECODE_LMEM_BUF_ADR	AV_SCRATCH_I
#define DECODE_STOP_POS		AV_SCRATCH_J
#define DECODE_CFG		AV_SCRATCH_K

/* Decode status values from firmware (DECODE_STATUS & 0xff) */
#define DECODE_STATUS_PIC_DONE		0x01
#define DECODE_STATUS_DECODE_BUF_EMPTY	0x02
#define DECODE_STATUS_SEARCH_BUF_EMPTY	0x03
#define DECODE_STATUS_SKIP_PIC_DONE	0x04

/* Decode mode values (written to AV_SCRATCH_6 aka DECODE_MODE) */
#define DECODE_MODE_SINGLE		0x0
#define DECODE_MODE_MULTI_STREAMBASE	0x2

/*
 * BUFFEROUT encoding for the AVS firmware (BSP avs_multi.c:3901):
 *   buffer_index = ((reg & 0x7) + (((reg >> 8) & 0x3) << 3) - 1) & 0x1f
 *   picture_type = (reg >> 3) & 7
 *
 * Bits [2:0]  = buffer index low (1-based! subtract 1 for 0-based)
 * Bits [5:3]  = picture type (0=I, 1=P, 2=B)
 * Bits [9:8]  = buffer index high (for >8 buffers)
 */
#define AVS_BUFFEROUT_PIC_TYPE_SHIFT	3
#define AVS_BUFFEROUT_PIC_TYPE_MASK	0x7

#define AVS_PIC_TYPE_I		0
#define AVS_PIC_TYPE_P		1
#define AVS_PIC_TYPE_B		2

#define NUM_BUFS		8

/*
 * MDEC_PIC_DC_THRESH value from BSP avs_multi.c.
 * Same value as MPEG4 -- shared VDEC_1 MDEC block.
 */
#define MDEC_PIC_DC_THRESH_AVS		0x404038aa

struct codec_avs {
	void	  *workspace_vaddr;
	dma_addr_t workspace_paddr;
	bool	   ready;	/* true after source change + capture setup */

	/*
	 * The first ISR's BUFFEROUT is consumed by the source change
	 * path and not delivered.  Save it here so resume() can feed
	 * it through the normal ISR frame delivery logic.
	 */
	u32	   src_change_bufferout;

	/* Pictures the firmware still reports after a drain: codec_avs_stale() */
	spinlock_t lock;	/* protects the fields below */
	bool	   held_delivered;	/* the driver gave out buffer held_idx */
	bool	   held_back;	/* ... and the client has returned it */
	bool	   buffers_reset;	/* capture stop since the last drain */
	u32	   held_idx;
	/* where the last two end sequences start in the stream */
	u32	   eos_pos[2];
	bool	   eos_valid[2];
};

/*
 * No HEVC-combine init.  BSP avs_multi.c sets up HEVCD_IPP/MPP, the ANC2AXI
 * table and MDEC_PIC_DC_CTRL bit 18 only under is_vdec_hevc_combine(), which
 * is true for T6D only -- not GXL/G12A/G12B/SM1, as MPEG-4 found.  Bit 18
 * routes MDEC output away from the canvases, so make sure a previous
 * session did not leave it set.
 */
static void codec_avs_clear_hevc_combine(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_clear_dos_bits(core, MDEC_PIC_DC_CTRL, BIT(18));
}

/*
 * Point the single-instance firmware's fixed canvases at this session's
 * CAPTURE buffers (see AVS_FW_BUFS above).  The canvases come from
 * amvdec_set_canvases(), which packs each buffer's IDs as UV<<16 | UV<<8 | Y
 * -- the value the firmware's table loads -- into AV_SCRATCH_0..3 / G..J,
 * where they are read back.
 */
static int codec_avs_patch_imem(struct amvdec_session *sess, __le32 *imem,
				u32 words)
{
	struct amvdec_core *core = sess->core;
	u32 canvas[AVS_FW_BUFS];
	u32 nbufs, w, t = 0, i;
	bool found = false;
	int ret;

	if (!sess->fw_match ||
	    !(sess->fw_match->quirks & AMVDEC_FW_QUIRK_AVS_SINGLE_INSTANCE))
		return 0;

	for (w = 0; w + avs_fw_table_off[AVS_FW_BUFS - 1] + 1 < words; w++) {
		for (i = 0; i < AVS_FW_BUFS; i++) {
			u32 o = w + avs_fw_table_off[i];

			if (le32_to_cpu(imem[o]) !=
			    AVS_INSN_LI(AVS_R10, AVS_FW_CANVAS(i)) ||
			    le32_to_cpu(imem[o + 1]) !=
			    AVS_INSN_LUI(AVS_R10, 2 * i + 1))
				break;
		}
		if (i == AVS_FW_BUFS) {
			t = w;
			found = true;
			break;
		}
	}
	if (!found) {
		dev_err(core->dev,
			"AVS: fixed canvas table not found in %s; its output cannot reach the CAPTURE buffers\n",
			sess->fmt_out->firmware_path);
		return -EINVAL;
	}

	nbufs = v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx);
	if (nbufs < 4) {
		dev_err(core->dev, "AVS: %u CAPTURE buffers queued, need 4\n",
			nbufs);
		return -EINVAL;
	}
	nbufs = nbufs >= AVS_FW_BUFS ? AVS_FW_BUFS : 4;

	ret = amvdec_set_canvases(sess,
				  (u32[]){ AV_SCRATCH_0, AV_SCRATCH_G, 0 },
				  (u32[]){ 4, 4, 0 });
	if (ret)
		return ret;

	/*
	 * Entries the mode does not use point at the scratch buffer.  Left as
	 * built they name canvases 2i/2i+1, which belong to other drivers or
	 * to another plane of ours, and a picture decoded there lands outside
	 * the CAPTURE buffers (KI-201).
	 */
	for (i = 0; i < AVS_FW_BUFS; i++) {
		if (i < nbufs)
			canvas[i] = amvdec_read_dos(core, i < 4 ?
						    AV_SCRATCH_0 + 4 * i :
						    AV_SCRATCH_G + 4 * (i - 4));
		else
			canvas[i] = (u32)core->scratch_canvas[1] << 16 |
				    (u32)core->scratch_canvas[1] << 8 |
				    core->scratch_canvas[0];
		imem[t + avs_fw_table_off[i]] =
			cpu_to_le32(AVS_INSN_LI(AVS_R10, canvas[i] & 0xffff));
		imem[t + avs_fw_table_off[i] + 1] =
			cpu_to_le32(AVS_INSN_LUI(AVS_R10, canvas[i] >> 16));
	}

	/*
	 * Reference seeds li r4/r5/r6 = buffers 0-2 (no lui: li sign-extends,
	 * so only a value with bit 15 clear survives).
	 */
	for (w = 0; w + 2 < words; w++) {
		if (le32_to_cpu(imem[w]) == AVS_INSN_LI(AVS_R4, AVS_FW_CANVAS(0)) &&
		    le32_to_cpu(imem[w + 1]) ==
		    AVS_INSN_LI(AVS_R4 + 1, AVS_FW_CANVAS(1)) &&
		    le32_to_cpu(imem[w + 2]) ==
		    AVS_INSN_LI(AVS_R4 + 2, AVS_FW_CANVAS(2)))
			break;
	}
	if (w + 2 < words && !((canvas[0] | canvas[1] | canvas[2]) & 0x8000)) {
		for (i = 0; i < 3; i++)
			imem[w + i] = cpu_to_le32(AVS_INSN_LI(AVS_R4 + i,
							      canvas[i] & 0xffff));
	} else {
		dev_info(core->dev, "AVS: reference canvas seeds left as is\n");
	}

	/* The 4- or 8-buffer table, read by the firmware at 0x0443/0x047c */
	amvdec_write_dos(core, AVS_8BUF_FLAG, nbufs == AVS_FW_BUFS);

	if (t >= AVS_FW_FLAG_OFF_MAX &&
	    le32_to_cpu(imem[t - AVS_FW_FLAG_OFF_MAX]) ==
	    AVS_INSN_MFCR_H(AVS_R7) &&
	    le32_to_cpu(imem[t + AVS_FW_FLAG_OFF_PICK]) ==
	    AVS_INSN_MFCR_H(AVS_R10)) {
		imem[t - AVS_FW_FLAG_OFF_MAX] =
			cpu_to_le32(AVS_INSN_LI(AVS_R7, nbufs == AVS_FW_BUFS));
		imem[t + AVS_FW_FLAG_OFF_PICK] =
			cpu_to_le32(AVS_INSN_LI(AVS_R10, nbufs == AVS_FW_BUFS));
	} else {
		dev_warn(core->dev,
			 "AVS: buffer-count reads not found in %s, flag left in AV_SCRATCH_H\n",
			 sess->fmt_out->firmware_path);
	}

	dev_warn(core->dev,
		 "firmware workaround: AVS fixed canvas table at 0x%04x repointed to %u CAPTURE buffers (buffer 0 canvases 0x%06x)\n",
		 t, nbufs, canvas[0]);
	return 0;
}

static int codec_avs_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_avs *avs;
	int ret;

	avs = kzalloc(sizeof(*avs), GFP_KERNEL);
	if (!avs)
		return -ENOMEM;

	spin_lock_init(&avs->lock);
	avs->workspace_vaddr = dma_alloc_coherent(core->dev, SIZE_WORKSPACE,
						   &avs->workspace_paddr,
						   GFP_KERNEL);
	if (!avs->workspace_vaddr) {
		dev_err(core->dev, "Failed to request AVS Workspace\n");
		ret = -ENOMEM;
		goto free_avs;
	}

	memset(avs->workspace_vaddr, 0, SIZE_WORKSPACE);

	/*
	 * NOTE: vdec_1_start() has already done:
	 *   - DOS_SW_RESET0 (MDEC + VLD reset)
	 *   - PSCALE_CTRL = 0
	 *   - VIFIFO power up and configuration
	 *   - Firmware load (IMEM DMA)
	 *   - Scratch canvas fill
	 * We only need codec-specific register setup here.
	 * MPSR=1 and MBOX1 enable happen AFTER this function returns.
	 */

	/*
	 * Workspace offset: the firmware adds MEM_OFFSET_REG (r48) to its
	 * internal workspace addresses.  sm1_avs.bin (r48 read at 0x06c4) bases
	 * them at RV_AI_BUFF_START_ADDR, up to 0x01d22000 (BSP avs.c
	 * firmware_sel 1: buf_start - RV_AI_BUFF_START_ADDR); gxl_avs.bin bases
	 * them at 0, up to 0x322000 (firmware_sel 0: buf_start - 0).  The
	 * wrong base sends the MV/co-located data 26 MiB away from the
	 * workspace: I pictures still decode, P/B do not (GXL, measured).
	 */
	if (sess->fw_match &&
	    (sess->fw_match->quirks & AMVDEC_FW_QUIRK_AVS_WS_BASE0))
		amvdec_write_dos(core, MEM_OFFSET_REG, avs->workspace_paddr);
	else
		amvdec_write_dos(core, MEM_OFFSET_REG,
				 avs->workspace_paddr - RV_AI_BUFF_START_ADDR);

	/* Clear scratch registers */
	amvdec_write_dos(core, AVS_SOS_COUNT, 0);
	amvdec_write_dos(core, AVS_BUFFERIN, 0);
	amvdec_write_dos(core, AVS_BUFFEROUT, 0);
	amvdec_write_dos(core, AVS_REPEAT_COUNT, 0);
	amvdec_write_dos(core, AVS_TIME_STAMP, 0);
	amvdec_write_dos(core, AVS_OFFSET_REG, 0);
	amvdec_write_dos(core, AV_SCRATCH_D, 0);	/* debug register */

	/*
	 * AVS_ERROR_RECOVERY_MODE: BSP sets to 1 (no error recovery) by
	 * default.  Value 0 enables error recovery which can mask bitstream
	 * issues during bringup.
	 */
	amvdec_write_dos(core, AVS_ERROR_RECOVERY_MODE, 1);

	/*
	 * Clear the stop position.  AV_SCRATCH_H is not cleared: in the
	 * single-instance protocol it is the 8-buffer flag, which
	 * codec_avs_patch_imem() set.
	 */
	amvdec_write_dos(core, DECODE_STOP_POS, 0);

	/*
	 * VLD_STATUS_CTRL is cleared in post_start() after MPSR=1.
	 *
	 * Single-instance decode mode.
	 * DECODE_MODE_SINGLE (0) tells firmware to decode continuously
	 * without per-frame stop/restart.
	 */
	amvdec_write_dos(core, AV_SCRATCH_6, DECODE_MODE_SINGLE);

	/*
	 * NOTE: MDEC_PIC_DC_CTRL NV12/NV21 bits and PSCALE_CTRL are set by
	 * vdec_1_start() after this function returns.  Don't set them here.
	 */

	/*
	 * The canvases were set up by codec_avs_patch_imem() during the
	 * firmware load, with the CAPTURE buffers already queued: poweron
	 * waits for CAPTURE STREAMON (no DYN_RESOLUTION), so the firmware
	 * starts with its canvases in place and picture 0 is decoded into a
	 * real buffer.
	 */
	sess->priv = avs;
	codec_avs_clear_hevc_combine(sess);

	/*
	 * Ready from the start: SOURCE_CHANGE was emitted at OUTPUT STREAMON
	 * from the OUTPUT format (early_src_change), and the CAPTURE buffers
	 * exist, so every ISR delivers.  The first-ISR source-change path in
	 * the threaded ISR stays for a session started some other way.
	 */
	avs->ready = true;
	sess->keyframe_found = 1;

	return 0;

free_avs:
	kfree(avs);
	return ret;
}

static int codec_avs_stop(struct amvdec_session *sess)
{
	struct codec_avs *avs = sess->priv;
	struct amvdec_core *core = sess->core;

	if (avs->workspace_vaddr) {
		dma_free_coherent(core->dev, SIZE_WORKSPACE,
				  avs->workspace_vaddr,
				  avs->workspace_paddr);
		avs->workspace_vaddr = NULL;
	}

	return 0;
}

/*
 * End of stream: a P/B picture start code plus padding.  The firmware
 * reports a picture when the next picture starts, so this releases the last
 * B picture; a sequence end code (00 00 01 B1) releases nothing.  The
 * stream's final reference picture stays unreported (measured on SM1: 59 of
 * 60 pictures; a second start code only releases an empty ghost).
 */
static const u8 avs_eos_seq[SZ_4K] = { 0x00, 0x00, 0x01, 0xb6 };

/*
 * A picture reported from this far before the end sequence to half its length
 * is the end sequence.  The firmware reads the FIFO's read pointer and then
 * the bytes it has available: with a fetch between the two the position comes
 * out 256 bytes low (measured).  Before the sequence are the zeros that the
 * esparser puts behind each AVS buffer, no picture starts there.
 */
#define AVS_EOS_POS_EARLY	SZ_512
#define AVS_EOS_POS_SPAN	(AVS_EOS_POS_EARLY + sizeof(avs_eos_seq) / 2)

/*
 * Deliver the stream's final reference picture at the end of a drain.
 *
 * The single-instance firmware reports pictures in display order, so it holds
 * the newest reference back: at each I/P picture start (sm1_avs.bin
 * 0x04c7-0x04d5) it moves the previous newest reference ([0x56]) to the
 * output slot ([0x57]), keeps its own buffer as the newest, and rotates the
 * reference canvases (r6 = r5, r5 = r4, r4 = the new picture's).  The newest
 * reference is therefore reported only when another I/P picture starts; at
 * end of stream nothing does, and the EOS sequence (one picture start code)
 * releases only the last B picture.
 *
 * ANC0_CANVAS_ADDR names it: the firmware programs ANC0/ANC1 = r4 only while
 * a picture with slices decodes (0x0c56; frame mode), i.e. the B's backward
 * reference or the I/P picture itself -- the newest reference either way --
 * and a picture start without slices (the EOS sequence) does not touch it.
 * Its luma canvas ID is the buffer's first canvas in sess->canvas_alloc,
 * where amvdec_set_canvases() allocated each buffer's canvases in order.
 *
 * When: once the whole stream is in the parser and exactly one picture is
 * still owed (esparser_queued_bufs counts one per parsed picture and drops at
 * each delivery), that picture is the held reference.  The threaded ISR checks
 * after every delivery once the EOS is in (see there), so the reference goes
 * out with the last B instead of after the drain's 5 s queue wait;
 * drain_finalize() is the fallback.  If the firmware reported the reference
 * itself (nothing owed), nothing is added.
 */
static void codec_avs_deliver_held(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_avs *avs = sess->priv;
	u32 anc0, luma, i, nbufs, per_buf;

	if (!avs || !avs->ready || READ_ONCE(sess->aborted))
		return;
	if (atomic_read(&sess->esparser_queued_bufs) != 1)
		return;

	/* amvdec_set_canvases(): Y + UV, or Y + U + V for YUV420M */
	per_buf = sess->pixfmt_cap == V4L2_PIX_FMT_YUV420M ? 3 : 2;
	anc0 = amvdec_read_dos(core, ANC0_CANVAS_ADDR);
	luma = anc0 & 0xff;
	nbufs = min_t(u32, sess->canvas_num / per_buf, AVS_FW_BUFS);
	for (i = 0; i < nbufs; i++)
		if (sess->canvas_alloc[per_buf * i] == luma)
			break;
	if (i == nbufs) {
		dev_info(core->dev,
			 "AVS drain: ANC0 canvas 0x%x names no CAPTURE buffer; final reference not delivered\n",
			 anc0);
		return;
	}

	spin_lock(&avs->lock);
	if (avs->held_delivered) {
		spin_unlock(&avs->lock);
		return;
	}
	avs->held_delivered = true;
	avs->held_back = false;
	avs->held_idx = i;
	spin_unlock(&avs->lock);

	dev_warn(core->dev,
		 "firmware workaround: AVS drain delivers the held final reference (ANC0 canvas 0x%x, buffer %u)\n",
		 anc0, i);
	amvdec_dst_buf_done_idx(sess, i, (u32)-1, V4L2_FIELD_NONE);
}

/*
 * After the stop command, once its EOS sequence is in the VIFIFO (the esparser
 * sends it only after every queued buffer, then clears eos_pending) and no
 * OUTPUT buffer waits: the counter then covers the whole stream, so one
 * picture owed is the held reference.  Checked any earlier, input still outside
 * the parser makes "one owed" a mid-stream moment (measured: a reference
 * delivered six pictures early).  Runs after every ISR delivery and, as
 * eos_queued, once the EOS is written: when every other picture is already out
 * by then no ISR follows, and only this call avoids the drain's 5 s wait.
 */
static void codec_avs_held_check(struct amvdec_session *sess)
{
	if (READ_ONCE(sess->should_stop) && !READ_ONCE(sess->eos_pending) &&
	    !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx))
		codec_avs_deliver_held(sess);
}

static void codec_avs_drain_finalize(struct amvdec_session *sess)
{
	codec_avs_deliver_held(sess);
}

/*
 * The end sequence is in the VIFIFO.  Note where it starts: the firmware
 * makes a picture of it, see codec_avs_stale().
 */
static void codec_avs_eos_queued(struct amvdec_session *sess)
{
	struct codec_avs *avs = sess->priv;
	u32 pos = (u32)sess->es_written_bytes - sizeof(avs_eos_seq);

	/*
	 * Only the end sequence is written without zeros behind it.  If its
	 * write timed out, it is not in the count and its place is not known.
	 */
	if (avs && sess->eos_fed && !sess->es_last_pad) {
		spin_lock(&avs->lock);
		/* STOP again in the same drain: it is written once */
		if (!avs->eos_valid[0] || avs->eos_pos[0] != pos) {
			avs->eos_pos[1] = avs->eos_pos[0];
			avs->eos_valid[1] = avs->eos_valid[0];
			avs->eos_pos[0] = pos;
			avs->eos_valid[0] = true;
			avs->buffers_reset = false;
		}
		spin_unlock(&avs->lock);
	}

	codec_avs_held_check(sess);
}

/*
 * Is the picture reported now, in buffer @idx, one the client must not get?
 *
 * The firmware runs on after a drain, and holds two pictures over it that it
 * reports when the client resumes with new input:
 *  - the end sequence itself.  Its picture start code is a B picture without
 *    slices: it takes a buffer, which still shows what was decoded there
 *    before.  It is reported at the next picture start.
 *  - the last reference, which codec_avs_deliver_held() has given out.  It is
 *    reported at the picture start after that.
 * AV_SCRATCH_C has the stream position of the reported picture: that of the
 * first lies in the end sequence.
 *
 * Until its report the buffer of the last reference stays the firmware's, also
 * if the client has returned it: given back before, it could be decoded into
 * and then be reported twice.
 */
static bool codec_avs_stale(struct amvdec_session *sess, u32 idx)
{
	struct codec_avs *avs = sess->priv;
	u32 pos = amvdec_read_dos(sess->core, AVS_OFFSET_REG);
	bool stale = false, give_back = false;
	int i;

	spin_lock(&avs->lock);
	for (i = 0; i < ARRAY_SIZE(avs->eos_pos); i++) {
		if (!avs->eos_valid[i] ||
		    pos - avs->eos_pos[i] + AVS_EOS_POS_EARLY >= AVS_EOS_POS_SPAN)
			continue;
		avs->eos_valid[i] = false;
		stale = true;
		/* after a capture stop the client's QBUF gives it back */
		give_back = !avs->buffers_reset;
		break;
	}
	if (!stale && avs->held_delivered && avs->held_idx == idx) {
		avs->held_delivered = false;
		stale = true;
		give_back = avs->held_back;
	}
	spin_unlock(&avs->lock);

	dev_dbg(sess->core->dev, "AVS: buffer %u, position 0x%x%s\n", idx, pos,
		stale ? ", not delivered" : "");

	if (give_back) {
		set_bit(sess->fw_idx_to_vb2_idx[idx], sess->drop_recycle);
		wake_up(&sess->recycle_wq);
	}

	return stale;
}

/* The client gets all buffers back: each QBUF then goes to recycle(). */
static void codec_avs_capture_stop(struct amvdec_session *sess)
{
	struct codec_avs *avs = sess->priv;

	if (!avs)
		return;

	spin_lock(&avs->lock);
	avs->buffers_reset = true;
	avs->held_back = false;
	spin_unlock(&avs->lock);
}

static int codec_avs_can_recycle(struct amvdec_core *core)
{
	return !amvdec_read_dos(core, AVS_BUFFERIN);
}

static void codec_avs_recycle(struct amvdec_core *core, u32 buf_idx)
{
	struct amvdec_session *sess = READ_ONCE(core->cur_sess);
	int fw_idx = amvdec_fw_buf_idx(core, buf_idx);
	struct codec_avs *avs;
	bool keep;

	/* the driver's unbind clears it before it stops the recycle thread */
	if (!sess || fw_idx < 0)
		return;

	/* codec_avs_stale() gives it back */
	avs = sess->priv;
	spin_lock(&avs->lock);
	keep = avs->held_delivered && fw_idx == avs->held_idx;
	if (keep)
		avs->held_back = true;
	spin_unlock(&avs->lock);
	if (keep)
		return;

	/*
	 * AVS firmware uses a bitmask-based recycle protocol (same as MPEG4):
	 * ~(1 << n) in AVS_BUFFERIN frees its buffer n (gxl_avs.bin ANDs it
	 * into its busy bitmap at 0x07d1).
	 *
	 * n must be the firmware's number.  After a seek with CAPTURE buffers
	 * held, firmware buffers 0-3 were measured as vb2 4-7 on GXL: the vb2
	 * index frees bits the firmware does not use, its four buffers stay
	 * busy, and the start stalls until the watchdog aborts it.
	 */
	amvdec_write_dos(core, AVS_BUFFERIN, ~(1 << fw_idx));
}

static irqreturn_t codec_avs_isr(struct amvdec_session *sess)
{
	return IRQ_WAKE_THREAD;
}

static irqreturn_t codec_avs_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_avs *avs = sess->priv;
	u32 reg;
	int buffer_index;

	amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);

	/*
	 * The single-instance AVS firmware signals frame completion by
	 * writing BUFFEROUT and firing MCPU_INTR_REQ.  Unlike the multi-
	 * instance firmware, it does NOT use DECODE_STATUS (AV_SCRATCH_H).
	 * Register dump confirmed: DECODE_STATUS=0 while BUFFEROUT=0x41.
	 *
	 * Read BUFFEROUT directly.  A non-zero value means a frame is ready.
	 */
	reg = amvdec_read_dos(core, AVS_BUFFEROUT);
	if (!reg) {
		u32 status = amvdec_read_dos(core, DECODE_STATUS);

		dev_dbg(core->dev,
			"AVS ISR: BUFFEROUT=0 DECODE_STATUS=0x%x\n", status);
		return IRQ_HANDLED;
	}

	dev_dbg(core->dev, "AVS ISR: BUFFEROUT=0x%x\n", reg);

	/*
	 * On the first IRQ with BUFFEROUT set, emit a source change event
	 * so userspace allocates capture buffers.  The firmware has parsed
	 * the sequence header and decoded the first frame -- we can read
	 * AVS_PIC_INFO for the resolution.
	 *
	 * Same pattern as codec_mpeg4.c: first ISR triggers source change,
	 * subsequent ISRs deliver frames.
	 */
	if (!avs->ready) {
		u32 pic_info = amvdec_read_dos(core, AVS_PIC_INFO);
		/*
		 * BSP avs_multi.c:783-784:
		 *   width  = READ_VREG(AVS_PIC_INFO) & 0x3fff
		 *   height = (READ_VREG(AVS_PIC_INFO) >> 14) & 0x3fff
		 *   interlace = (READ_VREG(AVS_PIC_INFO) >> 28) & 0x1
		 */
		u32 width = pic_info & 0x3fff;
		u32 height = (pic_info >> 14) & 0x3fff;

		/*
		 * The single-instance firmware may only set width in
		 * PIC_INFO (observed: PIC_INFO=0x2d0 for 720x576 content).
		 * Fall back to MC_PIC_W_H which the firmware programs
		 * from the sequence header during VLD parsing.
		 * MC_PIC_W_H: width in [31:16], height in [15:0] (pixels).
		 */
		if (!width || !height) {
			u32 mc_wh = amvdec_read_dos(core, 0x2420);

			dev_info(core->dev,
				 "AVS: PIC_INFO=0x%08x MC_PIC_W_H=0x%08x\n",
				 pic_info, mc_wh);
			if (!width && (mc_wh >> 16))
				width = mc_wh >> 16;
			if (!height && (mc_wh & 0xffff))
				height = mc_wh & 0xffff;
		}

		/* Last resort: use session defaults from S_FMT */
		if (!width)
			width = sess->width;
		if (!height)
			height = sess->height;

		if (width && height)
			amvdec_src_change(sess, width, height, NUM_BUFS);

		/*
		 * Save the BUFFEROUT value so resume() can replay this
		 * frame through the normal delivery path.  The firmware
		 * decoded a frame before capture buffers existed.
		 */
		avs->src_change_bufferout = reg;
		return IRQ_HANDLED;
	}

	/*
	 * Extract buffer index and picture type from BUFFEROUT.
	 * BSP formula: ((reg & 0x7) + (((reg >> 8) & 0x3) << 3) - 1) & 0x1f
	 * The firmware uses 1-based buffer indices (subtract 1 for 0-based).
	 * Bits [9:8] extend the index for >8 buffers.
	 */
	buffer_index = ((reg & 0x7) + (((reg >> 8) & 0x3) << 3) - 1) & 0x1f;

	if (buffer_index >= NUM_BUFS) {
		dev_dbg(core->dev, "AVS: invalid buffer index %d (reg=0x%x)\n",
			buffer_index, reg);
		amvdec_write_dos(core, AVS_BUFFEROUT, 0);
		return IRQ_HANDLED;
	}

	/*
	 * The single-instance firmware reports pictures in display order
	 * (I, B, B, B, P measured on SM1), and BSP avs.c queues every
	 * BUFFEROUT straight to display.  Deliver at once (a two-reference
	 * reorder window here delayed every reference picture by four).
	 */
	if (!codec_avs_stale(sess, buffer_index))
		amvdec_dst_buf_done_idx(sess, buffer_index, (u32)-1,
					V4L2_FIELD_NONE);

	amvdec_clock_point(core);
	amvdec_write_dos(core, AVS_BUFFEROUT, 0);

	codec_avs_held_check(sess);
	return IRQ_HANDLED;
}


static void codec_avs_resume(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_avs *avs = sess->priv;

	/*
	 * The single-instance firmware decodes into the canvases patched into
	 * it at load (codec_avs_patch_imem()) and never reads these registers
	 * again.  Setting them here would allocate a second set, renumber the
	 * buffers behind the firmware's back when the queue changed, and write
	 * a canvas into its buffer-count flag (KI-201).
	 */
	if (!sess->fw_match ||
	    !(sess->fw_match->quirks & AMVDEC_FW_QUIRK_AVS_SINGLE_INSTANCE))
		amvdec_set_canvases(sess,
				    (u32[]){ AV_SCRATCH_0, AV_SCRATCH_G, 0 },
				    (u32[]){ 4, 4, 0 });
	codec_avs_clear_hevc_combine(sess);

	avs->ready = true;

	/*
	 * Deliver the first decoded frame that triggered SOURCE_CHANGE: it
	 * was decoded before capture buffers existed, and the ISR consumed
	 * its BUFFEROUT for resolution detection.
	 */
	if (avs->src_change_bufferout) {
		u32 reg = avs->src_change_bufferout;
		int buffer_index = ((reg & 0x7) +
				    (((reg >> 8) & 0x3) << 3) - 1) & 0x1f;

		if (buffer_index < NUM_BUFS)
			amvdec_dst_buf_done_idx(sess, buffer_index, (u32)-1,
						V4L2_FIELD_NONE);
		avs->src_change_bufferout = 0;
	}

	/*
	 * Clear BUFFEROUT so the firmware can proceed to decode the
	 * next frame.  The first ISR left BUFFEROUT set (it was consumed
	 * by the source change path without clearing), and the firmware
	 * won't decode another frame until the host clears it.
	 */
	amvdec_write_dos(core, AVS_BUFFEROUT, 0);
}

/*
 * post_start: called after MPSR=1 and MBOX1 enable.
 *
 * Clear VLD_STATUS_CTRL so the firmware's main loop sees VLD idle and
 * proceeds to decode.  Must happen AFTER MPSR=1 because the firmware's
 * init sequence (address 0x0008) writes VLD_STATUS_CTRL=2, and the
 * esparser may set status bits during data write.
 */
static void codec_avs_post_start(struct amvdec_session *sess)
{
	/*
	 * VLD_STATUS_CTRL busy check is patched out in firmware (NOP at 0x07dc).
	 * No post_start register writes needed currently.
	 * Keep hook for future use (e.g., triggering first frame decode).
	 */
	struct amvdec_core *core = sess->core;

	amvdec_write_dos(core, VLD_STATUS_CTRL, 0);
}

static const u8 *codec_avs_eos_sequence(u32 *len)
{
	*len = sizeof(avs_eos_seq);
	return avs_eos_seq;
}

/* The firmware writes this to AV_SCRATCH_5 while none of its buffers is free */
#define AVS_NO_BUFFER_FREE	2

static bool codec_avs_waits_for_client(struct amvdec_session *sess)
{
	return amvdec_read_dos(sess->core, AV_SCRATCH_5) == AVS_NO_BUFFER_FREE &&
	       codec_avs_can_recycle(sess->core) &&
	       amvdec_client_holds_buf(sess);
}

struct amvdec_codec_ops codec_avs_ops = {
	.start = codec_avs_start,
	.eos_sequence = codec_avs_eos_sequence,
	.drain_finalize = codec_avs_drain_finalize,
	.eos_queued = codec_avs_eos_queued,
	.capture_stop = codec_avs_capture_stop,
	.patch_imem = codec_avs_patch_imem,
	.post_start = codec_avs_post_start,
	.stop = codec_avs_stop,
	.resume = codec_avs_resume,
	.isr = codec_avs_isr,
	.threaded_isr = codec_avs_threaded_isr,
	.can_recycle = codec_avs_can_recycle,
	.recycle = codec_avs_recycle,
	.waits_for_client = codec_avs_waits_for_client,
	/*
	 * Do NOT use early_irq_enable: the AVS ISR fires before capture
	 * buffers are ready, causing a NULL pointer crash in the recycle
	 * thread (pending_frames list).  Use the normal post-MPSR enable
	 * sequence.  The post_start hook clears VLD_STATUS_CTRL to unblock
	 * the firmware's main loop.
	 */
};

static int __init codec_avs_mod_init(void)
{
	return amvdec_register_codec(V4L2_PIX_FMT_AVS, &codec_avs_ops);
}

static void __exit codec_avs_mod_exit(void)
{
	amvdec_unregister_codec(V4L2_PIX_FMT_AVS, &codec_avs_ops);
}

module_init(codec_avs_mod_init);
module_exit(codec_avs_mod_exit);
MODULE_DESCRIPTION("Meson VDEC AVS codec");
MODULE_LICENSE("GPL");
