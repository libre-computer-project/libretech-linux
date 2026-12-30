// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 *
 * The Elementary Stream Parser is a HW bitstream parser.
 * It reads bitstream buffers and feeds them to the VIFIFO
 */

#include <linux/init.h>
#include <linux/ioctl.h>
#include <linux/swab.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/reset.h>
#include <linux/interrupt.h>
#include <media/videobuf2-dma-contig.h>
#include <media/v4l2-mem2mem.h>

#include "dos_regs.h"
#include "esparser.h"
#include "hevc_regs.h"
#include "vdec_1.h"
#include "vdec_helpers.h"

/*
 * h264_slice_rearm: the per-buffer host VLD_STATUS_CTRL = 2 for H264_SLICE,
 * default off. The LC firmware writes its own VLD_STATUS_CTRL = 2 at the end
 * of kick_decode, after its per-slice VLD reset; this host write is a second
 * kick that lands mid-slice, after the copy's interrupt latency, and made the
 * parse depart at a varying macroblock (10 of 12 runs with it, 0 of 12
 * without). Kept,
 * writable at run time, for comparison.
 */
static bool h264_slice_rearm;
module_param(h264_slice_rearm, bool, 0644);
MODULE_PARM_DESC(h264_slice_rearm,
		 "host VLD_STATUS_CTRL = 2 after each H264_SLICE buffer (default 0)");

/*
 * h264_slice_tail_pad: zero bytes appended behind each H264_SLICE payload,
 * default 1024. A slice whose bytes end the VIFIFO's written data does not
 * parse to its end. A payload of at least ESPARSER_MIN_PACKET_SIZE otherwise
 * gets no padding, and the LC parse stopped in the MB starting 301-326 bytes
 * before the slice's end (6/6 runs, three clips). With 1024 zero bytes behind
 * it the parse reaches the last MB (9/9, two
 * clips). Trailing zero
 * bytes are legal after the RBSP's stop bit. Writable at run time; 0 restores
 * the old feed.
 */
static uint h264_slice_tail_pad = 1024;
module_param(h264_slice_tail_pad, uint, 0644);
MODULE_PARM_DESC(h264_slice_tail_pad,
		 "zero bytes appended behind each H264_SLICE payload (default 1024)");

/*
 * The smallest packet an H264_SLICE buffer is padded to. A slice packet of
 * exactly ESPARSER_MIN_PACKET_SIZE bytes loses its slice on G12B under memory
 * load: the start-code search runs past the slice although DRAM holds its
 * bytes (CVFI2_Sony_H, 4-5 of 15 runs; slice packets of 4160 to 28672 bytes
 * lost none in 120 runs, and the EOS packet's size does not matter).
 * Zero bytes
 * after the RBSP's stop bit are trailing_zero_8bits.
 */
#define H264_SLICE_MIN_PACKET	(ESPARSER_MIN_PACKET_SIZE + 64)
#include "vdec_debugfs.h"
#include "codec_hevc_common.h"

/* PARSER REGS (CBUS) */
#define PARSER_CONTROL 0x00
	#define ES_PACK_SIZE_BIT	8
	#define ES_WRITE		BIT(5)
	#define ES_SEARCH		BIT(1)
	#define ES_PARSER_START		BIT(0)
#define PARSER_FETCH_ADDR	0x4
#define PARSER_FETCH_CMD	0x8
#define PARSER_CONFIG 0x14
	#define PS_CFG_MAX_FETCH_CYCLE_BIT	0
	#define PS_CFG_STARTCODE_WID_24_BIT	10
	#define PS_CFG_MAX_ES_WR_CYCLE_BIT	12
	#define PS_CFG_PFIFO_EMPTY_CNT_BIT	16
#define PFIFO_WR_PTR 0x18
#define PFIFO_RD_PTR 0x1c
#define PARSER_SEARCH_PATTERN 0x24
	#define ES_START_CODE_PATTERN 0x00000100
#define PARSER_SEARCH_MASK 0x28
	#define ES_START_CODE_MASK	0xffffff00
	#define FETCH_ENDIAN_BIT	27
	/* SWAP64 endian for parser fetch DMA (same as IMEM DMA endian=7) */
	#define FETCH_ENDIAN_SWAP64	(7 << FETCH_ENDIAN_BIT)
#define PARSER_INT_ENABLE	0x2c
	#define PARSER_INT_HOST_EN_BIT	8
#define PARSER_INT_STATUS	0x30
	#define PARSER_INTSTAT_SC_FOUND	1
#define PARSER_ES_CONTROL	0x5c
	#define PARSER_ES_CTRL_VIDEO_MAN_RD	BIT(0)
#define PARSER_VIDEO_START_PTR	0x80
#define PARSER_VIDEO_END_PTR	0x84
#define PARSER_VIDEO_WP		0x88
#define PARSER_VIDEO_HOLE	0x90

#define SEARCH_PATTERN_LEN	ESPARSER_SEARCH_PATTERN_LEN
#define VP9_HEADER_SIZE		16
/*
 * Zero bytes behind each AVS buffer.  The decoder does not read the last bytes
 * of the VIFIFO, up to 256, before more come.  Without padding those are the
 * end of the picture, and the next buffer can wait for the client.  The
 * firmware takes the wait for an error after about 130 ms and stops for good.
 */
#define AVS_TAIL_PAD		SZ_1K
/* HEVC buffers start on this VIFIFO boundary, see esparser_hevc_tail() */
#define HEVC_VIFIFO_ALIGN	512
/* Internal parser FIFO size (must be subtracted from VIFIFO free space) */
#define PARSER_INTERNAL_FIFO_SIZE	(6 * SZ_1K)
/* VIFIFO end pointer must be 8 bytes before the buffer end (HW constraint) */
#define VIFIFO_END_PTR_ALIGN		8

static DECLARE_WAIT_QUEUE_HEAD(wq);
static int search_done;
/*
 * One parser, one search at a time.  The fetch registers, search_done and wq
 * are shared by every writer -- a session's feed work, the DEC_CMD_STOP EOS
 * injection and the codecs' drain-time trailers -- and a second fetch issued
 * while one is in flight clears search_done and overwrites the first: that
 * write's wait then times out ("input parsing error") and its access unit is
 * dropped (KI-172: the last H.264 frame, ~4% of A311D sessions).
 */
static DEFINE_MUTEX(esparser_fetch_lock);

static irqreturn_t esparser_isr(int irq, void *dev)
{
	int int_status;
	struct amvdec_core *core = dev;

	int_status = amvdec_read_parser(core, PARSER_INT_STATUS);
	amvdec_write_parser(core, PARSER_INT_STATUS, int_status);

	if (int_status & PARSER_INTSTAT_SC_FOUND) {
		amvdec_write_parser(core, PFIFO_RD_PTR, 0);
		amvdec_write_parser(core, PFIFO_WR_PTR, 0);
		search_done = 1;
		wake_up_interruptible(&wq);
	}

	return IRQ_HANDLED;
}

/*
 * VP9 frame headers need to be appended by a 16-byte long
 * Amlogic custom header
 */
static int vp9_update_header(struct amvdec_core *core, struct vb2_buffer *buf)
{
	u8 *dp;
	u8 marker;
	int dsize;
	int num_frames, cur_frame;
	int cur_mag, mag, mag_ptr;
	int frame_size[8], tot_frame_size[8];
	int total_datasize = 0;
	int new_frame_size;
	unsigned char *old_header = NULL;

	dp = (uint8_t *)vb2_plane_vaddr(buf, 0);
	dsize = vb2_get_plane_payload(buf, 0);

	if (dsize == vb2_plane_size(buf, 0)) {
		dev_warn(core->dev, "%s: unable to update header\n", __func__);
		return 0;
	}

	marker = dp[dsize - 1];
	if ((marker & 0xe0) == 0xc0) {
		num_frames = (marker & 0x7) + 1;
		mag = ((marker >> 3) & 0x3) + 1;
		mag_ptr = dsize - mag * num_frames - 2;
		if (dp[mag_ptr] != marker)
			return 0;

		mag_ptr++;
		for (cur_frame = 0; cur_frame < num_frames; cur_frame++) {
			frame_size[cur_frame] = 0;
			for (cur_mag = 0; cur_mag < mag; cur_mag++) {
				frame_size[cur_frame] |=
					(dp[mag_ptr] << (cur_mag * 8));
				mag_ptr++;
			}
			if (cur_frame == 0)
				tot_frame_size[cur_frame] =
					frame_size[cur_frame];
			else
				tot_frame_size[cur_frame] =
					tot_frame_size[cur_frame - 1] +
					frame_size[cur_frame];
			total_datasize += frame_size[cur_frame];
		}
	} else {
		num_frames = 1;
		frame_size[0] = dsize;
		tot_frame_size[0] = dsize;
		total_datasize = dsize;
	}

	new_frame_size = total_datasize + num_frames * VP9_HEADER_SIZE;

	if (new_frame_size >= vb2_plane_size(buf, 0)) {
		dev_warn(core->dev, "%s: unable to update header\n", __func__);
		return 0;
	}

	for (cur_frame = num_frames - 1; cur_frame >= 0; cur_frame--) {
		int framesize = frame_size[cur_frame];
		int framesize_header = framesize + 4;
		int oldframeoff = tot_frame_size[cur_frame] - framesize;
		int outheaderoff =  oldframeoff + cur_frame * VP9_HEADER_SIZE;
		u8 *fdata = dp + outheaderoff;
		u8 *old_framedata = dp + oldframeoff;

		memmove(fdata + VP9_HEADER_SIZE, old_framedata, framesize);

		fdata[0] = (framesize_header >> 24) & 0xff;
		fdata[1] = (framesize_header >> 16) & 0xff;
		fdata[2] = (framesize_header >> 8) & 0xff;
		fdata[3] = (framesize_header >> 0) & 0xff;
		fdata[4] = ((framesize_header >> 24) & 0xff) ^ 0xff;
		fdata[5] = ((framesize_header >> 16) & 0xff) ^ 0xff;
		fdata[6] = ((framesize_header >> 8) & 0xff) ^ 0xff;
		fdata[7] = ((framesize_header >> 0) & 0xff) ^ 0xff;
		fdata[8] = 0;
		fdata[9] = 0;
		fdata[10] = 0;
		fdata[11] = 1;
		fdata[12] = 'A';
		fdata[13] = 'M';
		fdata[14] = 'L';
		fdata[15] = 'V';

		if (!old_header) {
			/* nothing */
		} else if (old_header > fdata + 16 + framesize) {
			dev_dbg(core->dev, "%s: data has gaps, setting to 0\n",
				__func__);
			memset(fdata + 16 + framesize, 0,
			       (old_header - fdata + 16 + framesize));
		} else if (old_header < fdata + 16 + framesize) {
			dev_err(core->dev, "%s: data overwritten\n", __func__);
		}
		old_header = fdata;
	}

	return new_frame_size;
}

/* Pad the packet to at least 4KiB bytes otherwise the VDEC unit won't trigger
 * ISRs.
 * Also append a start code 000001ff at the end to trigger
 * the ESPARSER interrupt.
 *
 * @payload_size is in/out: on entry the length of the packet the caller is
 * about to hand to the parser (which a codec path may already have changed
 * without touching the vb2 plane payload); on truncation it is lowered to the
 * size that leaves room for the search pattern.
 */
static int esparser_pad_start_code(struct amvdec_core *core,
				  struct vb2_buffer *vb,
				  u32 *payload_size_p, u32 min_tail,
				  u32 min_packet)
{
	u32 buf_size = vb2_plane_size(vb, 0);
	u32 payload_size = *payload_size_p;
	u32 pad_size = 0;
	u32 max_payload;
	u8 *vaddr = vb2_plane_vaddr(vb, 0);

	/*
	 * Everything this function writes lands inside this one vb2 plane:
	 * the zero padding up to ESPARSER_MIN_PACKET_SIZE, then the
	 * SEARCH_PATTERN_LEN scratch area holding the 00 00 01 ff start code.
	 * A plane smaller than the sum of the two can therefore never hold a
	 * packet the hardware will accept, so refuse it here instead of
	 * writing past the mapping.
	 */
	if (buf_size < ESPARSER_MIN_PACKET_SIZE + SEARCH_PATTERN_LEN) {
		dev_err_ratelimited(core->dev,
			"%s: OUTPUT plane too small: %u < %u (min packet %u + search pattern %u)\n",
			__func__, buf_size,
			ESPARSER_MIN_PACKET_SIZE + SEARCH_PATTERN_LEN,
			ESPARSER_MIN_PACKET_SIZE, SEARCH_PATTERN_LEN);
		return -EINVAL;
	}

	/*
	 * Bound the payload FIRST, so the padding below can never push the
	 * packet back out of the buffer.  The old code padded first and then
	 * tried to "truncate to make room", but clamped the truncated size
	 * back UP to ESPARSER_MIN_PACKET_SIZE -- which re-created the very
	 * overflow the truncation existed to prevent whenever the plane was
	 * smaller than ESPARSER_MIN_PACKET_SIZE + SEARCH_PATTERN_LEN.
	 *
	 * Payload filling the buffer with no room for the search pattern
	 * happens when userspace (e.g., v4l2-ctl --stream-from) sets
	 * bytesused = vb2_plane_size instead of sizeimage.
	 *
	 * For stateful decoders receiving a continuous elementary stream, the
	 * truncated tail bytes are harmless -- they are trailing data past the
	 * last complete frame in this chunk.  The firmware will decode all
	 * complete frames within the truncated payload.
	 */
	max_payload = buf_size - SEARCH_PATTERN_LEN;
	if (payload_size > max_payload) {
		dev_dbg(core->dev,
			"%s: payload %u truncated to %u to fit search pattern\n",
			__func__, payload_size, max_payload);
		payload_size = max_payload;
		*payload_size_p = payload_size;
		vb2_set_plane_payload(vb, 0, payload_size);
	}

	/*
	 * @min_packet: pad a shorter packet up to this size, at least
	 * ESPARSER_MIN_PACKET_SIZE and bounded by the room left before the
	 * search pattern.
	 */
	if (payload_size < min_packet)
		pad_size = min(min_packet - payload_size,
			       max_payload - payload_size);
	/*
	 * @min_tail: at least this many zero bytes behind the payload, bounded
	 * by the room left before the search pattern (h264_slice_tail_pad).
	 */
	if (pad_size < min_tail)
		pad_size = min(min_tail, max_payload - payload_size);
	if (pad_size)
		memset(vaddr + payload_size, 0, pad_size);

	/*
	 * buf_size >= ESPARSER_MIN_PACKET_SIZE + SEARCH_PATTERN_LEN and
	 * payload_size <= buf_size - SEARCH_PATTERN_LEN, so
	 * payload_size + pad_size <= buf_size - SEARCH_PATTERN_LEN and the
	 * write below always terminates at or before the end of the plane.
	 */
	memset(vaddr + payload_size + pad_size, 0, SEARCH_PATTERN_LEN);
	vaddr[payload_size + pad_size]     = 0x00;
	vaddr[payload_size + pad_size + 1] = 0x00;
	vaddr[payload_size + pad_size + 2] = 0x01;
	vaddr[payload_size + pad_size + 3] = 0xff;

	return pad_size;
}

/*
 * esparser_pad_start_code() for a codec_ops->transcode buffer: the same
 * zero padding to ESPARSER_MIN_PACKET_SIZE and 00 00 01 ff search pattern,
 * written behind @len in the codec's own buffer of @size bytes.
 */
static int esparser_pad_transcoded(struct amvdec_core *core, u8 *vaddr,
				   u32 size, u32 len)
{
	u32 pad_size = len < ESPARSER_MIN_PACKET_SIZE ?
		       ESPARSER_MIN_PACKET_SIZE - len : 0;

	if (len + pad_size + SEARCH_PATTERN_LEN > size) {
		dev_err_ratelimited(core->dev,
				    "%s: %u bytes + padding do not fit in %u\n",
				    __func__, len, size);
		return -EINVAL;
	}

	memset(vaddr + len, 0, pad_size + SEARCH_PATTERN_LEN);
	vaddr[len + pad_size + 2] = 0x01;
	vaddr[len + pad_size + 3] = 0xff;

	return pad_size;
}

static int
esparser_write_data(struct amvdec_core *core, dma_addr_t addr, u32 size,
		    bool cached_import)
{
	int ret;

	if (!core->esparser_base)
		return -ENODEV;

	mutex_lock(&esparser_fetch_lock);
	amvdec_write_parser(core, PFIFO_RD_PTR, 0);
	amvdec_write_parser(core, PFIFO_WR_PTR, 0);
	amvdec_write_parser(core, PARSER_CONTROL,
			    ES_WRITE |
			    ES_PARSER_START |
			    ES_SEARCH |
			    (size << ES_PACK_SIZE_BIT));

	/*
	 * The ESPARSER fetches `size + SEARCH_PATTERN_LEN` bytes from `addr`
	 * by raw DMA (no IOMMU on this SoC).
	 *
	 * ONLY an imported, CPU-cached DMABUF (an Android v4l2_codec2 coded
	 * input from the linux,cma dma-heap) needs a for-device sync here:
	 * vb2_dc_prepare() skips the cache sync for imported DMABUFs, so
	 * without this the parser reads stale physical memory, finds no start
	 * code, and the SC search times out ("esparser: input parsing error").
	 *
	 * MMAP OUTPUT buffers (vb2_dma_contig => dma_alloc_coherent) and the
	 * EOS scratch buffer (also dma_alloc_coherent) are COHERENT, and
	 * issuing a STREAMING dma_sync on a coherent allocation is illegal and
	 * ACTIVELY CORRUPTING: on this non-dma-coherent decoder
	 * dma_sync_single_for_device() cleans the buffer's cacheable
	 * linear-map alias -- which can hold stale/dirty lines left from a
	 * prior use of those physical pages -- writing that garbage back over
	 * the freshly (non-cached) written coded bytes in DRAM. The damage
	 * scales with the synced range (= coded-frame size), so a large
	 * (>=720p) I-frame loses its slice headers and the firmware stalls
	 * after its first IRQ with 0 frames out, while a small (<=VGA) frame
	 * survives -- the meson HEVC ">=720p decode hang" regression (KI-140,
	 * introduced by the unconditional sync in 58c3e432ab9d). Gate the sync
	 * on the imported-cached-DMABUF case that actually needs it.
	 */
	if (cached_import)
		dma_sync_single_for_device(core->dev, addr,
					   size + SEARCH_PATTERN_LEN,
					   DMA_TO_DEVICE);

	search_done = 0;
	amvdec_write_parser(core, PARSER_FETCH_ADDR, addr);
	amvdec_write_parser(core, PARSER_FETCH_CMD,
			    FETCH_ENDIAN_SWAP64 |
			    (size + SEARCH_PATTERN_LEN));

	ret = wait_event_interruptible_timeout(wq, search_done, (HZ / 5));
	if (ret <= 0)	/* cancel the failed fetch before the next writer */
		amvdec_write_parser(core, PARSER_FETCH_CMD, 0);
	mutex_unlock(&esparser_fetch_lock);
	return ret;
}

/*
 * The A9 decoder has no parser: the CPU appends the packet to the VIFIFO in its
 * place and moves the write pointer, which counts in 8 byte steps. Returns a
 * positive number, as esparser_write_data() does when it has succeeded.
 */
static int esparser_copy_data(struct amvdec_session *sess, const u8 *data,
			      u32 size)
{
	u32 len = ALIGN(size, 8);
	u32 wr = sess->vififo_wr;
	u32 first = min(size, sess->vififo_size - wr);

	if (!data)
		return -EFAULT;

	memcpy(sess->vififo_vaddr + wr, data, first);
	memcpy(sess->vififo_vaddr, data + first, size - first);
	memset(sess->vififo_vaddr + (wr + size) % sess->vififo_size, 0,
	       len - size);

	sess->vififo_wr = (wr + len) % sess->vififo_size;
	/* The data must be in memory before the decoder may fetch it. */
	dma_wmb();
	amvdec_write_dos(sess->core, HEVC_STREAM_WR_PTR,
			 sess->vififo_paddr + sess->vififo_wr);

	return 1;
}

static u32 esparser_vififo_get_free_space(struct amvdec_session *sess)
{
	u32 vififo_usage;
	struct amvdec_ops *vdec_ops = sess->fmt_out->vdec_ops;
	struct amvdec_core *core = sess->core;

	vififo_usage  = vdec_ops->vififo_level(sess);
	if (core->esparser_base)
		vififo_usage += amvdec_read_parser(core, PARSER_VIDEO_HOLE);
	vififo_usage += PARSER_INTERNAL_FIFO_SIZE;

	if (vififo_usage > sess->vififo_size) {
		dev_warn(sess->core->dev,
			 "VIFIFO usage (%u) > VIFIFO size (%u)\n",
			 vififo_usage, sess->vififo_size);
		return 0;
	}

	return sess->vififo_size - vififo_usage;
}

/*
 * KI-185: a write into the VIFIFO has completed (the parser reached the
 * search pattern after it). Account it and let the codec raise any bound it
 * gives the firmware on how far it may read.
 */
static void esparser_note_written(struct amvdec_session *sess, u32 bytes,
				  u32 pad)
{
	sess->es_written_bytes += bytes;
	sess->es_last_pad = pad;
	if (sess->fmt_out->codec_ops->es_written)
		sess->fmt_out->codec_ops->es_written(sess);
}

int esparser_queue_eos(struct amvdec_core *core, const u8 *data, u32 len)
{
	struct device *dev = core->dev;
	/*
	 * Zero-pad the sequence up to ESPARSER_MIN_PACKET_SIZE, as
	 * esparser_pad_buffer() does for every coded buffer. A packet shorter
	 * than that intermittently never raises search_done: on G12B the
	 * 4-byte H.264 EOS NAL written behind each LC slice waited out the
	 * HZ/5 timeout on 0-40 slices per CABACI3_Sony_B run, 200 ms each,
	 * while a 4096-byte one never did.
	 *  Zero bytes after an end of
	 * sequence/stream code are stuffing in every start-code format using
	 * this path.
	 */
	u32 size = max_t(u32, len, ESPARSER_MIN_PACKET_SIZE);
	void *eos_vaddr;
	dma_addr_t eos_paddr;
	int ret;

	eos_vaddr = dma_alloc_coherent(dev, size + SEARCH_PATTERN_LEN,
				       &eos_paddr, GFP_KERNEL);
	if (!eos_vaddr)
		return -ENOMEM;

	memcpy(eos_vaddr, data, len);
	/*
	 * The parser runs in ES_SEARCH mode and fetches size +
	 * SEARCH_PATTERN_LEN bytes; it raises search_done only when it reaches
	 * the 00 00 01 ff pattern that esparser_pad_buffer() puts after every
	 * coded buffer.  Without it here the parser never signals done and every
	 * EOS write waited out its HZ/5 timeout (about 200 ms, returning 0) even
	 * though the bytes reached the VIFIFO (KI-005 plan H.16).
	 */
	memset(eos_vaddr + len, 0, size - len + SEARCH_PATTERN_LEN);
	((u8 *)eos_vaddr)[size + 2] = 0x01;
	((u8 *)eos_vaddr)[size + 3] = 0xff;
	/* Coherent (dma_alloc_coherent) scratch -- must NOT be dma_sync'd. */
	ret = esparser_write_data(core, eos_paddr, size, false);
	dma_free_coherent(dev, size + SEARCH_PATTERN_LEN,
			  eos_vaddr, eos_paddr);
	if (ret > 0 && core->cur_sess)
		esparser_note_written(core->cur_sess, size, size - len);

	return ret;
}
EXPORT_SYMBOL_GPL(esparser_queue_eos);

/*
 * H.264 capture restart (vdec_h264_restart_decode): copy the input the
 * VIFIFO holds since the firmware started, to write it back once the
 * firmware has restarted.  The firmware only reads the VIFIFO, so the bytes
 * are as written (8-byte swapped): each buffer's payload and zero padding,
 * the search pattern never.  Written back in one piece they land at the offsets they
 * had, which keeps the timestamp list's offsets valid.  Refused (-ERANGE)
 * when the write pointer has wrapped or disagrees with the bytes counted.
 */
int esparser_vififo_save(struct amvdec_session *sess, u32 max,
			 struct esparser_vififo_copy *copy)
{
	struct amvdec_core *core = sess->core;
	u32 wp = amvdec_read_parser(core, PARSER_VIDEO_WP) - sess->vififo_paddr;
	u8 *vaddr;

	if (!wp || wp > max || wp >= sess->vififo_size || sess->wrap_count ||
	    wp != sess->es_written_bytes) {
		dev_info(core->dev,
			 "esparser: input since the firmware start not kept: wp=%u written=%llu wraps=%u max=%u\n",
			 wp, sess->es_written_bytes, sess->wrap_count, max);
		return -ERANGE;
	}

	vaddr = dma_alloc_coherent(core->dev, wp + SEARCH_PATTERN_LEN,
				   &copy->paddr, GFP_KERNEL);
	if (!vaddr)
		return -ENOMEM;

	/*
	 * The parser fetches with FETCH_ENDIAN_SWAP64, so the VIFIFO holds the
	 * stream with every aligned 8-byte word reversed; put it back in
	 * stream order for the parser to swap again.
	 */
	{
		u64 *w = (u64 *)vaddr;
		u32 i;

		memcpy(vaddr, sess->vififo_vaddr, round_up(wp, 8));
		for (i = 0; i < DIV_ROUND_UP(wp, 8); i++)
			w[i] = swab64(w[i]);
	}
	memset(vaddr + wp, 0, SEARCH_PATTERN_LEN);
	vaddr[wp + 2] = 0x01;
	vaddr[wp + 3] = 0xff;
	copy->vaddr = vaddr;
	copy->len = wp;
	return 0;
}

/* Write a saved copy back into a restarted VIFIFO (or only free it). */
int esparser_vififo_restore(struct amvdec_session *sess,
			    struct esparser_vififo_copy *copy, bool write)
{
	struct amvdec_core *core = sess->core;
	int ret = 0;

	if (write) {
		WRITE_ONCE(sess->es_client_sps, true);
		/* Coherent copy: no dma_sync (esparser_write_data, KI-140). */
		ret = esparser_write_data(core, copy->paddr, copy->len, false);
		if (ret > 0)
			esparser_note_written(sess, copy->len, 0);
	}
	dma_free_coherent(core->dev, copy->len + SEARCH_PATTERN_LEN,
			  copy->vaddr, copy->paddr);
	copy->vaddr = NULL;
	return write && ret <= 0 ? -EIO : 0;
}

static u32 esparser_get_offset(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	u32 offset = core->esparser_base ?
		     amvdec_read_parser(core, PARSER_VIDEO_WP) -
		     sess->vififo_paddr : sess->vififo_wr;

	if (offset < sess->last_offset)
		sess->wrap_count++;

	sess->last_offset = offset;
	offset += (sess->wrap_count * sess->vififo_size);

	return offset;
}

/*
 * Does this H.264 buffer carry NO coded slice?  Android's C2 decoder feeds the
 * SPS and the PPS (csd-0, csd-1, FLAG_CODEC_CONFIG) as OUTPUT buffers of their
 * own; neither decodes a picture.  An H.264 NAL header is the byte after a
 * 00 00 01 start code, nal_unit_type = byte & 0x1f, and types 1..5 are the
 * coded slices (5 = IDR).  A 4-byte start code is matched at its trailing
 * 00 00 01.  Returns false on the first slice, and for a buffer with no start
 * code at all, so only a buffer known to hold no slice is excluded.
 */
static bool esparser_h264_is_config_only(const u8 *data, u32 size)
{
	bool nal_seen = false;
	u32 i;

	if (!data || size < 4)
		return false;

	for (i = 0; i + 3 < size; i++) {
		u8 type;

		if (data[i] != 0 || data[i + 1] != 0 || data[i + 2] != 1)
			continue;

		type = data[i + 3] & 0x1f;
		if (type >= 1 && type <= 5)
			return false;	/* a coded slice -> a decoded picture */

		nal_seen = true;
		i += 2;			/* skip the start code just matched */
	}

	return nal_seen;
}

/*
 * Keep the H.264/HEVC parameter sets a client sends as buffers of their own, and
 * write them back ahead of the first picture after a firmware restart
 * (sess->ps_replay, armed by vdec_poweron()).  Android sends them
 * once, as codec config, and a seek in its order (CAPTURE then OUTPUT
 * STREAMOFF) restarts the firmware: without them the restarted decode never
 * finds a header and returns nothing (CTS DecoderTest#testCodecResets*).
 * A run of consecutive config-only buffers is one set; a later run replaces
 * it.  A set too large to keep is dropped whole, never replayed in part.
 */
static void esparser_ps_note(struct amvdec_session *sess,
			     const u8 *data, u32 size, bool config_only)
{
	int ret;

	if (config_only) {
		/* The client sends its own sets: there is nothing to replay. */
		sess->ps_replay = false;
		if (!sess->ps_run) {
			sess->ps_run = true;
			sess->ps_len = 0;
			sess->ps_overflow = false;
		}
		if (sess->ps_overflow)
			return;
		if (!data || size > AMVDEC_PS_MAX - sess->ps_len) {
			sess->ps_overflow = true;
			sess->ps_len = 0;
			return;
		}
		memcpy(sess->ps_data + sess->ps_len, data, size);
		sess->ps_len += size;
		return;
	}

	sess->ps_run = false;
	if (!sess->ps_replay)
		return;
	sess->ps_replay = false;

	WRITE_ONCE(sess->es_client_sps, true);
	/* The same raw VIFIFO write the HEVC trailer inject uses. */
	ret = esparser_queue_eos(sess->core, sess->ps_data, sess->ps_len);
	dev_info(sess->core->dev,
		 "esparser: parameter sets (%u bytes) replayed after the firmware restart: %s\n",
		 sess->ps_len, ret > 0 ? "ok" : "write failed");
}

/* Does a stream header start with this start code? */
static bool esparser_seq_starts(struct amvdec_session *sess, u8 code)
{
	if (sess->fmt_out->pixfmt != V4L2_PIX_FMT_MPEG4)
		return code == 0xb3;	/* sequence header */

	/* visual object sequence, visual object, video object (layer) */
	return code == 0xb0 || code == 0xb5 || code <= 0x2f;
}

/* Is this start code a part of the header it is in? */
static bool esparser_seq_goes_on(struct amvdec_session *sess, u8 code)
{
	if (sess->fmt_out->pixfmt != V4L2_PIX_FMT_MPEG4)
		return code == 0xb5;	/* extension */

	return code == 0xb2 || esparser_seq_starts(sess, code);	/* user data */
}

/*
 * The same for MPEG-1/2: keep the last sequence header with its extensions.
 * It has the quantiser matrices, and its extension tells MPEG-2 from MPEG-1.
 * A stream may repeat it rarely, so the I picture that a seek goes to need not
 * have one; the header of before the seek is valid for it.
 *
 * And for MPEG-4: all from the first header to the group or the picture behind
 * the video object layer, which has the size, the length of the time in each
 * picture and the matrices.
 *
 * Reads up to the first picture only.  ps_run: the header goes on in the next
 * buffer.
 */
static void esparser_seq_note(struct amvdec_session *sess,
			      const u8 *data, u32 size)
{
	bool goes_on;
	u32 from = 0;
	u32 i;
	int ret;

	if (!data)
		return;

	for (i = 0; i + 3 < size; i++) {
		if (data[i] || data[i + 1] || data[i + 2] != 1)
			continue;

		goes_on = esparser_seq_goes_on(sess, data[i + 3]);
		if (esparser_seq_starts(sess, data[i + 3]) &&
		    !(sess->ps_run && goes_on)) {
			sess->ps_replay = false;
			sess->ps_run = true;
			sess->ps_overflow = false;
			sess->ps_len = 0;
			from = i;
		} else if (!goes_on) {
			break;
		}
		i += 3;
	}

	if (sess->ps_run) {
		bool more = i + 3 >= size;
		u32 len = (more ? size : i) - from;

		if (len > AMVDEC_PS_MAX - sess->ps_len) {
			sess->ps_overflow = true;
			sess->ps_run = false;
			sess->ps_len = 0;
			return;
		}
		memcpy(sess->ps_data + sess->ps_len, data + from, len);
		sess->ps_len += len;
		sess->ps_run = more;
		return;
	}

	if (!sess->ps_replay)
		return;
	sess->ps_replay = false;

	ret = esparser_queue_eos(sess->core, sess->ps_data, sess->ps_len);
	sess->seq_replayed = ret > 0;
	dev_dbg(sess->core->dev,
		"esparser: stream header (%u bytes) replayed after the firmware restart: %s\n",
		sess->ps_len, ret > 0 ? "ok" : "write failed");
}

/* Take back what esparser_queue() listed for a buffer that is not fed. */
static void esparser_remove_ts(struct amvdec_session *sess, u64 ts,
			       unsigned int num)
{
	while (num--)
		amvdec_remove_ts(sess, ts);
}

/*
 * Zero bytes to put behind an HEVC buffer written at VIFIFO @offset, so that
 * the next one starts on a HEVC_VIFIFO_ALIGN boundary.
 *
 * The VIFIFO fills while the firmware reads it.  With the decoder out of input
 * and a start code that ends on such a boundary, the firmware finds the start
 * code before the NAL header behind it has arrived.  It then reads zeros, takes
 * them for stuffing and shifts 16 bits out (g12a_hevc_mmu 0x7e6-0x7fa): the
 * header of a type 0 slice, 00 01, is gone and its picture never decoded.  On
 * a boundary the start code and the header arrive together.  Zero bytes behind
 * a NAL are trailing_zero_8bits.
 */
static u32 esparser_hevc_tail(u32 offset, u32 payload_size)
{
	u32 end = offset + max_t(u32, payload_size, ESPARSER_MIN_PACKET_SIZE);

	return round_up(end, HEVC_VIFIFO_ALIGN) - offset - payload_size;
}

/*
 * CAPTURE buffers the feed can count on.  With an empty slot not those that are
 * queued but whose slot the recycle thread has yet to release: the firmware
 * would find the empty slot free and theirs busy.  The thread schedules the
 * feed again.
 */
static int esparser_bufs_ready(struct amvdec_session *sess)
{
	int bufs = v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx);
	struct list_head *pos;

	if (!READ_ONCE(sess->slots_empty))
		return bufs;

	mutex_lock(&sess->bufs_recycle_lock);
	list_for_each(pos, &sess->bufs_recycle)
		bufs--;
	mutex_unlock(&sess->bufs_recycle_lock);

	return bufs - bitmap_weight(sess->drop_recycle, VB2_MAX_FRAME) -
	       bitmap_weight(sess->slots_drop, 32);
}

/*
 * MPEG-4 and H.263 have no gate in esparser_queue().  While a slot has no
 * buffer they need one, or the firmware goes on into that slot as soon as all
 * others are busy.
 *
 * A slot is busy from the moment the firmware takes it until the client's
 * buffer has gone back to it.  To decode one unit more, a free slot must be
 * left with the pictures on their way in one each, and the references the
 * firmware spares in others.  Two in both codecs: for H.263 the last two
 * references, which the client may have long since.  For MPEG-4 only the older
 * one, as the firmware reports a reference with the next one, but a unit may
 * hold two pictures (packed B pictures), which is known when it is fed.
 */
static bool esparser_empty_slot_next(struct amvdec_session *sess)
{
	if (!READ_ONCE(sess->slots_empty) || !sess->streamon_cap ||
	    (sess->fmt_out->pixfmt != V4L2_PIX_FMT_MPEG4 &&
	     sess->fmt_out->pixfmt != V4L2_PIX_FMT_H263))
		return false;

	return atomic_read(&sess->esparser_queued_bufs) >=
	       esparser_bufs_ready(sess) - 2;
}

/* What an OUTPUT buffer is, for struct amvdec_es_unit */
#define ES_PICTURE	BIT(0)
#define ES_REF		BIT(1)	/* no B picture */
#define ES_KEY		BIT(2)	/* needs no other picture */
#define ES_CLOSED	BIT(3)	/* nor does any picture behind it */
#define ES_HEADER	BIT(4)	/* has a stream header */

/* Input that is kept to be decoded again: half the VIFIFO */
#define ES_REPLAY_MAX	SZ_8M

/*
 * Reads up to the first picture.  With packed B pictures an I-VOP may be there
 * only to make up for one: @not_coded, and no other picture can start from it.
 */
static u32 esparser_unit_kind(struct amvdec_session *sess, const u8 *data,
			      u32 size, bool not_coded)
{
	u32 kind = 0;
	u32 i;

	if (!data)
		return ES_PICTURE | ES_REF;

	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H263) {
		/* the picture coding type, bit 9 of PTYPE */
		if (size > 4 && !(data[4] & 0x02))
			kind = ES_KEY | ES_CLOSED;
		return kind | ES_PICTURE | ES_REF;
	}

	for (i = 0; i + 4 < size; i++) {
		if (data[i] || data[i + 1] || data[i + 2] != 1)
			continue;

		if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG4) {
			if (data[i + 3] == 0xb6) {	/* picture */
				kind |= ES_PICTURE;
				switch (data[i + 4] >> 6) {
				case 0:
					return kind | ES_REF |
					       (not_coded ? 0 : ES_KEY);
				case 2:
					return kind;
				default:
					return kind | ES_REF;
				}
			}
			if (esparser_seq_starts(sess, data[i + 3]))
				kind |= ES_HEADER;
		} else {
			u8 type = data[i + 3] & 0x1f;

			/* first_mb_in_slice 0: not a later slice of a picture */
			if (type == 5 && data[i + 4] & 0x80)
				kind |= ES_KEY | ES_CLOSED;
			if (type >= 1 && type <= 5)
				return kind | ES_PICTURE | ES_REF;
			if (type == 7)
				kind |= ES_HEADER;
		}
		i += 3;
	}

	return kind;
}

static void esparser_free_units(struct list_head *units)
{
	struct amvdec_es_unit *unit, *n;

	list_for_each_entry_safe(unit, n, units, list) {
		list_del(&unit->list);
		kfree(unit);
	}
}

static void esparser_replay_free(struct amvdec_session *sess,
				 struct amvdec_es_replay *replay)
{
	esparser_free_units(&replay->units);
	if (replay->vaddr)
		dma_free_coherent(sess->core->dev, replay->size, replay->vaddr,
				  replay->paddr);
	replay->vaddr = NULL;
}

void esparser_forget_input(struct amvdec_session *sess)
{
	esparser_free_units(&sess->es_units);
	sess->es_key = NULL;
	esparser_replay_free(sess, &sess->replay);
}

/* @unit is in the VIFIFO. Takes it, or frees it. */
static void esparser_note_unit(struct amvdec_session *sess,
			       struct amvdec_es_unit *unit)
{
	struct amvdec_es_unit *first, *n;
	bool key = unit->kind & ES_KEY;

	/* an H.264 picture is of no use without the parameter sets */
	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264 &&
	    !(unit->kind & ES_HEADER) && !sess->ps_len)
		key = false;

	if (key && unit->kind & ES_CLOSED) {
		esparser_free_units(&sess->es_units);
		sess->es_key = NULL;
	} else if (!key && list_empty(&sess->es_units)) {
		kfree(unit);
		return;
	}

	/*
	 * B pictures behind a key picture may need the reference before it,
	 * those behind one reference more do not.
	 */
	if (unit->kind & ES_REF && sess->es_key) {
		list_for_each_entry_safe(first, n, &sess->es_units, list) {
			if (first == sess->es_key)
				break;
			list_del(&first->list);
			kfree(first);
		}
	}

	list_add_tail(&unit->list, &sess->es_units);
	if (key)
		sess->es_key = unit;

	first = list_first_entry(&sess->es_units, struct amvdec_es_unit, list);
	if (unit->offset + unit->len - first->offset > ES_REPLAY_MAX) {
		esparser_free_units(&sess->es_units);
		sess->es_key = NULL;
	}
}

/*
 * Does the queued input need pictures from before the drain?  A client also
 * plays a stream again, or another one, without stopping a queue.  Without need
 * nothing is decoded again.
 */
static bool esparser_input_goes_on(struct amvdec_session *sess)
{
	bool mpeg4 = sess->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG4;
	struct v4l2_m2m_buffer *buf;

	v4l2_m2m_for_each_src_buf(sess->m2m_ctx, buf) {
		struct vb2_buffer *vb = &buf->vb.vb2_buf;
		const u8 *data = vb2_plane_vaddr(vb, 0);
		u32 size = vb2_get_plane_payload(vb, 0);
		u32 kind = esparser_unit_kind(sess, data, size, false);

		if (kind & ES_CLOSED)
			return false;
		/* MPEG-4 may have the same header at each I picture */
		if (mpeg4 && kind & ES_HEADER)
			return size >= sess->ps_len &&
			       !memcmp(data, sess->ps_data, sess->ps_len);
		if (kind & ES_PICTURE)
			return true;
		if (kind & ES_HEADER)
			return false;
	}

	return true;
}

/*
 * The parser fetches with FETCH_ENDIAN_SWAP64, so every aligned 8-byte word of
 * the VIFIFO is reversed.
 */
static void esparser_vififo_read(struct amvdec_session *sess, u32 offset,
				 u8 *dst, u32 len)
{
	u32 skip = offset % 8;
	u32 pos = (offset - skip) % sess->vififo_size;
	u64 words[32];
	u32 i, n, part;

	while (len) {
		n = min3((u32)sizeof(words), round_up(skip + len, 8),
			 sess->vififo_size - pos);
		memcpy(words, sess->vififo_vaddr + pos, n);
		for (i = 0; i < n / 8; i++)
			words[i] = swab64(words[i]);
		part = min(len, n - skip);
		memcpy(dst, (u8 *)words + skip, part);
		dst += part;
		len -= part;
		skip = 0;
		pos = (pos + n) % sess->vififo_size;
	}
}

bool esparser_replay_save(struct amvdec_session *sess,
			  struct amvdec_es_replay *replay)
{
	struct device *dev = sess->core->dev;
	struct amvdec_es_unit *unit;
	size_t size = 0;
	u8 *dst;

	INIT_LIST_HEAD(&replay->units);
	replay->vaddr = NULL;

	if (!sess->core->esparser_base || !list_empty(&sess->replay.units) ||
	    list_empty(&sess->es_units) || !esparser_input_goes_on(sess))
		return false;

	list_for_each_entry(unit, &sess->es_units, list)
		size += round_up(unit->len, 8) + SEARCH_PATTERN_LEN;

	replay->vaddr = dma_alloc_coherent(dev, size, &replay->paddr,
					   GFP_KERNEL | __GFP_NOWARN);
	if (!replay->vaddr) {
		dev_warn(dev, "no memory to decode %zu bytes again, pictures up to the next key picture may be wrong\n",
			 size);
		return false;
	}
	replay->size = size;

	size = 0;
	list_for_each_entry(unit, &sess->es_units, list) {
		dst = replay->vaddr + size;
		esparser_vififo_read(sess, unit->offset, dst, unit->len);
		memset(dst + unit->len, 0, SEARCH_PATTERN_LEN);
		dst[unit->len + 2] = 0x01;
		dst[unit->len + 3] = 0xff;
		unit->offset = size;
		size += round_up(unit->len, 8) + SEARCH_PATTERN_LEN;
	}
	list_splice_init(&sess->es_units, &replay->units);
	sess->es_key = NULL;

	return true;
}

void esparser_replay_start(struct amvdec_session *sess,
			   struct amvdec_es_replay *replay, bool running)
{
	if (!running) {
		esparser_replay_free(sess, replay);
		return;
	}

	dev_dbg(sess->core->dev, "decoding %zu bytes again for the references\n",
		replay->size);
	sess->replay = *replay;
	INIT_LIST_HEAD(&sess->replay.units);
	list_splice_init(&replay->units, &sess->replay.units);
	WRITE_ONCE(sess->replaying, true);
}

static int esparser_add_replayed_ts(struct amvdec_session *sess, u64 ts,
				    u32 offset, bool in_order)
{
	struct v4l2_timecode tc = { };
	unsigned long flags;
	int ret;

	ret = amvdec_add_ts(sess, ts, tc, offset, 0, in_order);
	if (ret)
		return ret;

	spin_lock_irqsave(&sess->ts_spinlock, flags);
	list_last_entry(&sess->timestamps, struct amvdec_timestamp,
			list)->replayed = true;
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);
	return 0;
}

/*
 * The part of esparser_queue() for input that is decoded again.  All of it goes
 * in before the first new buffer.  Returns -EAGAIN if it has to wait.
 */
static int esparser_feed_replay(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	struct amvdec_es_replay *replay = &sess->replay;
	struct amvdec_core *core = sess->core;
	struct amvdec_es_unit *unit;
	unsigned int i;
	u32 offset;
	u8 *data;
	int ret;

	while ((unit = list_first_entry_or_null(&replay->units,
						struct amvdec_es_unit, list))) {
		struct amvdec_input in = { .pictures = 1, .num_ts = 1 };

		if (esparser_vififo_get_free_space(sess) < unit->len ||
		    esparser_empty_slot_next(sess))
			return -EAGAIN;

		data = replay->vaddr + unit->offset;

		/* the first one is a key picture and needs the headers */
		if (unit->kind & ES_HEADER)
			sess->ps_replay = false;
		else if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG4)
			esparser_seq_note(sess, data, unit->len);
		else if (sess->ps_replay)
			esparser_ps_note(sess, data, unit->len, false);
		if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264)
			WRITE_ONCE(sess->es_client_sps, true);

		offset = esparser_get_offset(sess);
		if (!(unit->kind & ES_PICTURE)) {
			in.pictures = 0;
			in.num_ts = 0;
		}
		in.replay_ends = list_is_last(&unit->list, &replay->units);
		if (codec_ops->scan_input)
			codec_ops->scan_input(sess, data, unit->len, &in);

		ret = 0;
		for (i = 0; i < in.num_ts && !ret; i++)
			ret = esparser_add_replayed_ts(sess, unit->ts, offset,
						       in.in_order & BIT(i));
		if (!ret &&
		    esparser_write_data(core, replay->paddr + unit->offset,
					unit->len, false) <= 0)
			ret = -EIO;
		if (ret) {
			dev_err(core->dev,
				"decoding again after a drain failed (%d)\n",
				ret);
			esparser_forget_input(sess);
			amvdec_abort(sess);
			return ret;
		}

		esparser_note_written(sess, unit->len, 0);
		atomic_add(in.pictures, &sess->esparser_queued_bufs);
		WRITE_ONCE(sess->last_input_jiffies, get_jiffies_64());

		/* it may be needed after the next drain too */
		list_del(&unit->list);
		unit->offset = offset;
		esparser_note_unit(sess, unit);
	}

	if (replay->vaddr)
		esparser_replay_free(sess, replay);
	return 0;
}

int
esparser_queue(struct amvdec_session *sess, struct vb2_v4l2_buffer *vbuf)
{
	int ret;
	struct vb2_buffer *vb = &vbuf->vb2_buf;
	struct amvdec_core *core = sess->core;
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	u32 payload_size = vb2_get_plane_payload(vb, 0);
	dma_addr_t phy = vb2_dma_contig_plane_dma_addr(vb, 0);
	u32 num_dst_bufs = 0;
	u32 offset;
	u32 min_tail = 0;
	u32 min_packet = ESPARSER_MIN_PACKET_SIZE;
	int pad_size;
	struct amvdec_input in = { .pictures = 1, .num_ts = 1 };
	bool skip_ts = false;
	bool stateless = amvdec_is_stateless(sess);
	bool no_picture = false;
	unsigned int i;
	bool h264_config_only = false;
	bool hevc_config_only = false;
	struct amvdec_transcoded tc = { };
	bool transcoded = false;

	/*
	 * A codec whose firmware takes a host-parsed stream rewrites the
	 * buffer first; the VIFIFO space check below is then against the
	 * stream it actually feeds.  An -EAGAIN return transcodes again on
	 * the next attempt.
	 */
	if (codec_ops->transcode) {
		const u8 *in = vb2_plane_vaddr(vb, 0);

		ret = in ? codec_ops->transcode(sess, in, payload_size, &tc) :
			   -EFAULT;
		if (ret == -EAGAIN)	/* codec not started yet */
			return ret;
		if (ret) {
			v4l2_m2m_src_buf_remove_by_buf(sess->m2m_ctx, vbuf);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
			return 0;
		}
		transcoded = true;
		payload_size = tc.len;
	}

	/*
	 * Throttle input based on available capture buffers.
	 * Without this, all input can be queued to the VIFIFO at once,
	 * causing the firmware to decode faster than userspace can
	 * recycle capture buffers.  When capture buffers run out, the
	 * decoder stalls or drops frames.
	 *
	 * Only applied after capture streaming starts (streamon_cap).
	 * Before SOURCE_CHANGE, no capture buffers exist so the throttle
	 * would block all initial input, preventing resolution detection.
	 *
	 * Applied to:
	 *  - VP9/HEVC: original throttle (these codecs provide
	 *    num_pending_bufs for accurate accounting)
	 *  - MPEG1/2: same starvation on G12B where the faster hardware
	 *    exhausts 8 canvas buffers before userspace can recycle
	 *    (observed: 30/75 MPEG-2 frames on G12B cold start)
	 *
	 * NOT applied to:
	 *  - H.264: its 24-buffer DPB is large enough to avoid
	 *    starvation, and throttling causes B-frame reference deadlocks
	 *  - MPEG4/H.263: firmware holds reference frames that deplete
	 *    the capture ready count to 0, deadlocking the throttle after
	 *    ~32 frames (KI-052)
	 *  - MJPEG: no reference frames, no starvation risk
	 *
	 * The margin of 3 accounts for buffers held as reference frames
	 * by the decoder that haven't been returned to the V4L2 queue.
	 */
	if (!amvdec_is_stateless(sess) &&
	    sess->streamon_cap &&
	    (sess->fmt_out->pixfmt == V4L2_PIX_FMT_VP9 ||
	     sess->fmt_out->pixfmt == V4L2_PIX_FMT_HEVC ||
	     (sess->fmt_out->max_buffers <= 8 &&
	      sess->fmt_out->pixfmt != V4L2_PIX_FMT_MJPEG &&
	      sess->fmt_out->pixfmt != V4L2_PIX_FMT_MPEG4 &&
	      sess->fmt_out->pixfmt != V4L2_PIX_FMT_H263))) {
		if (codec_ops->num_pending_bufs)
			num_dst_bufs = codec_ops->num_pending_bufs(sess);

		num_dst_bufs += max(esparser_bufs_ready(sess), 0);
		if (num_dst_bufs > 3)
			num_dst_bufs -= 3;
		else
			num_dst_bufs = 0;

		/* A count below 0 must not read as a full queue (KI-195). */
		if (atomic_read(&sess->esparser_queued_bufs) >= (int)num_dst_bufs) {
			if (codec_ops->feed_held)
				codec_ops->feed_held(sess);
			return -EAGAIN;
		}
		if (esparser_vififo_get_free_space(sess) < payload_size)
			return -EAGAIN;
	} else if (esparser_vififo_get_free_space(sess) < payload_size ||
		   esparser_empty_slot_next(sess)) {
		return -EAGAIN;
	}

	v4l2_m2m_src_buf_remove_by_buf(sess->m2m_ctx, vbuf);

	/* Before the offset is read: a replay lands ahead of this buffer. */
	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264) {
		h264_config_only =
			esparser_h264_is_config_only(vb2_plane_vaddr(vb, 0),
						     payload_size);
		esparser_ps_note(sess, vb2_plane_vaddr(vb, 0),
				 payload_size, h264_config_only);
	} else if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_HEVC) {
		const u8 *data = vb2_plane_vaddr(vb, 0);

		hevc_config_only = codec_hevc_is_config_only(data,
							     payload_size);
		/*
		 * That is also true of a buffer with no start code, a part of
		 * a picture: neither kept nor left out of the count, which
		 * only pictures decrement (see the H.264 case below).
		 */
		no_picture = hevc_config_only && !data[0] && !data[1];
		esparser_ps_note(sess, data, payload_size, no_picture);
	} else if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG1 ||
		   sess->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG2 ||
		   sess->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG4) {
		esparser_seq_note(sess, vb2_plane_vaddr(vb, 0), payload_size);
	}

	offset = esparser_get_offset(sess);

	/*
	 * HEVC config-only-AU timestamp leak fix.
	 *
	 * Android CCodec feeds a parameter-set access unit (VPS/SPS/PPS/SEI,
	 * no VCL slice -- FLAG_CODEC_CONFIG, bitstreamId 0) as its own OUTPUT
	 * buffer.  It decodes no picture.  The HEVC codec claims per-picture
	 * timestamps in DECODE ORDER from a FIFO (codec_hevc_take_ts), so if
	 * this config buffer enqueues a ts the first real picture (the IDR)
	 * pops it and every picture's ts is shifted by one input -- the IDR's
	 * CAPTURE frame is delivered under the config buffer's timestamp
	 * (== bitstreamId 0), whose c2 Work was already completed+erased, so
	 * CCodec reports "Work with bitstreamId=0 not found" -> C2_CORRUPTED.
	 * H.264 is immune: it matches timestamps by bitstream offset
	 * (amvdec_dst_buf_done_offset), which skips a spurious config entry.
	 *
	 * Do not enqueue a decode-order ts for a config-only HEVC buffer, so
	 * real pictures pop their own input buffer's ts.  Scoped to HEVC (the
	 * only FIFO-take_ts codec fed separate CSD AUs); VP9's superframe
	 * headers always carry a frame, so it is unaffected.
	 */
	if (hevc_config_only) {
		skip_ts = hevc_skip_config_ts;
		dev_info(core->dev,
			 "esparser: HEVC config-only AU (no VCL) ts=%llu offset=%08X size=%u -- ts %s\n",
			 vb->timestamp, offset, payload_size,
			 skip_ts ? "NOT enqueued" : "ENQUEUED (skip disabled)");
	}

	/*
	 * MPEG-4 is the same as HEVC above: it takes timestamps in the order
	 * of the list, and gst sends the headers as a buffer of their own
	 * (KI-005, plan H.10). A buffer can also hold two pictures, or one that
	 * the firmware drops. Each needs its record, and its place in
	 * esparser_queued_bufs, which only pictures decrement.
	 */
	if (codec_ops->scan_input)
		codec_ops->scan_input(sess, vb2_plane_vaddr(vb, 0),
				      payload_size, &in);

	/*
	 * H.264 parameter-set buffer: the count half of the MPEG-4 case
	 * above.  Only decoded pictures decrement esparser_queued_bufs, so
	 * Android's SPS and PPS buffers left it at 2 after the last picture:
	 * vdec_drain_work() waited out its 5 s queued-buffer wait before
	 * sending LAST, and CTS DecoderTest, which gives up about 0.5 s
	 * after input EOS, failed "last frame didn't have EOS".  The ts is
	 * still enqueued: H.264 matches timestamps by bitstream offset
	 * (amvdec_dst_buf_done_offset), which passes over this entry.
	 */
	if (h264_config_only) {
		no_picture = true;
		dev_dbg(core->dev,
			"esparser: H.264 config-only buffer (no slice) ts=%llu size=%u -- not counted\n",
			vb->timestamp, payload_size);
	}

	/* The ts stays listed: these codecs match it by bitstream offset. */
	if (codec_ops->has_picture &&
	    !codec_ops->has_picture(sess, vb2_plane_vaddr(vb, 0),
				    payload_size))
		no_picture = true;

	if (skip_ts)
		in.num_ts = 0;
	if (no_picture)
		in.pictures = 0;

	for (i = 0; i < in.num_ts; i++) {
		ret = amvdec_add_ts(sess, vb->timestamp, vbuf->timecode, offset,
				    vbuf->flags, in.in_order & BIT(i));
		if (ret) {
			esparser_remove_ts(sess, vb->timestamp, i);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
			return ret;
		}

		/* KI-175: tell the HEVC codec which picture starts a new
		 * coded video sequence; the ts entry just added is this AU's,
		 * and the codec claims entries in decode order.
		 */
		if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_HEVC &&
		    codec_hevc_au_starts_cvs(vb2_plane_vaddr(vb, 0),
					     payload_size)) {
			unsigned long flags;

			spin_lock_irqsave(&sess->ts_spinlock, flags);
			list_last_entry(&sess->timestamps,
					struct amvdec_timestamp,
					list)->cvs_start = true;
			spin_unlock_irqrestore(&sess->ts_spinlock, flags);
		}
	}

	dev_dbg(core->dev, "esparser: ts = %llu pld_size = %u offset = %08X flags = %08X\n",
		vb->timestamp, payload_size, offset, vbuf->flags);

	if (!amvdec_is_stateless(sess))
		vbuf->flags = 0;
	vbuf->field = V4L2_FIELD_NONE;
	vbuf->sequence = sess->sequence_out++;

	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_VP9) {
		u8 *vp9_data = vb2_plane_vaddr(vb, 0);

		/* VP9 uncompressed header: 2-bit frame_marker (0b10),
		 * 1-bit profile_low_bit, 1-bit profile_high_bit.
		 * Profile = (high << 1) | low.
		 * Profiles 0 (8-bit 4:2:0) and 2 (10-bit 4:2:0) are
		 * supported.  Profiles 1 and 3 (4:2:2/4:4:4 chroma)
		 * cause the VP9 firmware parser to hang -- it never
		 * fires VP9_HEAD_PARSER_DONE, so the ISR never runs
		 * and the session blocks indefinitely.
		 */
		if (vp9_data && payload_size >= 1) {
			u8 b0 = vp9_data[0];
			int prof = (((b0 >> 4) & 1) << 1) | ((b0 >> 5) & 1);

			if (prof == 1 || prof == 3) {
				dev_err(core->dev,
					"VP9 Profile %d not supported (only Profile 0 and 2)\n",
					prof);
				amvdec_remove_ts(sess, vb->timestamp);
				v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
				amvdec_abort(sess);
				return 0;
			}
		}

		payload_size = vp9_update_header(core, vb);

		/* If unable to alter buffer to add headers */
		if (payload_size == 0) {
			amvdec_remove_ts(sess, vb->timestamp);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);

			return 0;
		}
	}

	/*
	 * H264_SLICE / HEVC_SLICE: hold the buffer for its Request BEFORE
	 * pre_queue() kicks the firmware or the slice reaches the VIFIFO, so
	 * even a fast DONE (e.g. HEVC M1 PING) always finds held_src set.
	 */
	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264_SLICE ||
	    sess->fmt_out->pixfmt == V4L2_PIX_FMT_HEVC_SLICE) {
		if (WARN_ON_ONCE(READ_ONCE(sess->held_src)))
			amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
		WRITE_ONCE(sess->held_src, vbuf);
	}

	if (codec_ops->pre_queue) {
		ret = codec_ops->pre_queue(sess, vb);
		if (ret) {
			bool owned = (sess->fmt_out->pixfmt != V4L2_PIX_FMT_H264_SLICE &&
				      sess->fmt_out->pixfmt != V4L2_PIX_FMT_HEVC_SLICE) ||
				     cmpxchg(&sess->held_src, vbuf, NULL) == vbuf;
			esparser_remove_ts(sess, vb->timestamp, in.num_ts);
			if (owned)
				v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
			else
				sess->src_req_held = true;
			return stateless ? ret : 0;
		}
		/* pre_queue may have modified the payload (e.g. prepended headers) */
		payload_size = vb2_get_plane_payload(vb, 0);
	}

	/*
	 * The truncated size comes back through the pointer, not through the
	 * vb2 plane payload: codec paths (vp9_update_header(), pre_queue) may
	 * have changed the packet length in payload_size without updating the
	 * plane payload, so re-reading vb2_get_plane_payload() here would hand
	 * the parser DMA a stale, shorter length.
	 */
	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264_SLICE ||
	    sess->fmt_out->pixfmt == V4L2_PIX_FMT_HEVC_SLICE)
		min_tail = READ_ONCE(h264_slice_tail_pad);
	else if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_HEVC)
		min_tail = esparser_hevc_tail(offset, payload_size);
	else if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_AVS)
		min_tail = AVS_TAIL_PAD;
	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264_SLICE)
		min_packet = H264_SLICE_MIN_PACKET;

	if (transcoded)
		pad_size = esparser_pad_transcoded(core, tc.vaddr, tc.size,
						   payload_size);
	else
		pad_size = esparser_pad_start_code(core, vb, &payload_size,
						   min_tail, min_packet);
	if (pad_size < 0) {
		/*
		 * Buffer too full to append the search start code.
		 * Do NOT program the parser HW -- without the terminating
		 * start code, the DMA search engine would never fire the
		 * completion IRQ, leaving the parser wedged.  Drop the
		 * frame and let userspace continue with the next buffer.
		 */
		esparser_remove_ts(sess, vb->timestamp, in.num_ts);
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		return 0;
	}

	/*
	 * Only an imported DMABUF (V4L2_MEMORY_DMABUF) can be a CPU-cached
	 * allocation that vb2_dc_prepare() left unsynced; MMAP buffers are the
	 * driver's own coherent vb2_dma_contig allocation and must NOT be
	 * streaming-synced (see esparser_write_data(), KI-140).
	 */
	/* held_src already set before pre_queue() for H264_SLICE / HEVC_SLICE */

	if (!core->esparser_base)
		ret = esparser_copy_data(sess, vb2_plane_vaddr(vb, 0),
					 payload_size + pad_size);
	else if (transcoded)
		ret = esparser_write_data(core, tc.paddr,
					  payload_size + pad_size, false);
	else
		ret = esparser_write_data(core, phy, payload_size + pad_size,
					  vb->memory == V4L2_MEMORY_DMABUF);

	if (ret > 0 && codec_ops->post_queue)
		codec_ops->post_queue(sess);

	if (ret <= 0) {
		const u8 *p = vb2_plane_vaddr(vb, 0);
		/*
		 * Say why the start-code search ended (KI-172): ret 0 is the
		 * 200 ms timeout, <0 a signal; done=1 means the SC_FOUND IRQ
		 * arrived after the wait gave up.  The VLD FIFO registers are
		 * read only on a VDEC_1 session -- a VDEC_1 read with that
		 * engine powered off stops the bus (N26).
		 */
		bool vdec1 = sess->fmt_out->vdec_ops == &vdec_1_ops;
		/*
		 * Not fed: drop the H264_SLICE hold and complete the buffer with
		 * ERROR below. If the LC ISR (or a stop path) already took it,
		 * that taker completes it and its Request: do not complete it
		 * twice. Any other format was never held.
		 */
		bool owned = (sess->fmt_out->pixfmt != V4L2_PIX_FMT_H264_SLICE &&
			      sess->fmt_out->pixfmt != V4L2_PIX_FMT_HEVC_SLICE) ||
			     cmpxchg(&sess->held_src, vbuf, NULL) == vbuf;

		if (!core->esparser_base) {
			dev_warn(core->dev, "input not readable: %d\n", ret);
			goto drop;
		}

		dev_warn(core->dev,
			 "esparser: input parsing error ret=%d done=%d size=%u pad=%d off=%08x int=%08x ctrl=%08x pfifo=%08x/%08x vwp=%08x vififo=%08x/%08x/%08x head=%*ph\n",
			 ret, READ_ONCE(search_done), payload_size, pad_size, offset,
			 amvdec_read_parser(core, PARSER_INT_STATUS),
			 amvdec_read_parser(core, PARSER_CONTROL),
			 amvdec_read_parser(core, PFIFO_WR_PTR),
			 amvdec_read_parser(core, PFIFO_RD_PTR),
			 amvdec_read_parser(core, PARSER_VIDEO_WP),
			 vdec1 ? amvdec_read_dos(core, VLD_MEM_VIFIFO_LEVEL) : 0,
			 vdec1 ? amvdec_read_dos(core, VLD_MEM_VIFIFO_WP) : 0,
			 vdec1 ? amvdec_read_dos(core, VLD_MEM_VIFIFO_RP) : 0,
			 p ? 8 : 0, p);
drop:
		esparser_remove_ts(sess, vb->timestamp, in.num_ts);
		if (owned)
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		else
			sess->src_req_held = true;	/* its taker completes the Request */

		/*
		 * A part of the slice may be in the VIFIFO, and the firmware may
		 * have the command for it: what follows would be decoded wrong.
		 */
		if (stateless)
			amvdec_abort(sess);
		return stateless ? -EIO : 0;
	}

	/*
	 * Re-trigger VLD startcode search after data is written to the FIFO.
	 *
	 * The GXL firmware writes VLD_STATUS_CTRL=2 once during init (address
	 * 0x0008) to start VLD search.  On SM1 (12nm), VLD search completes
	 * on the empty FIFO before esparser pushes data, and the firmware's
	 * polling loop never re-triggers search.  On GXL (28nm), data arrives
	 * before VLD search finishes, so it works.
	 *
	 * Write VLD_STATUS_CTRL=2 after each buffer to re-arm the search.
	 * This is harmless on GXL (VLD is already searching or has data).
	 *
	 * H264_SLICE (2026-04-28, revised 2026-12-09): the re-arm was added
	 * for the LC firmware on the belief that it never re-arms the search
	 * after data arrives. The LC firmware now writes its own
	 * VLD_STATUS_CTRL = 2 at the end of kick_decode, per slice, after its
	 * per-slice VLD reset, and this host write, a second kick landing
	 * mid-slice after the copy's interrupt latency, made the LC parse
	 * depart at a varying macroblock in 10 of 12 runs; without it 0 of 12
	 * departed.
	 * It is kept behind h264_slice_rearm, default off.
	 */
	/*
	 * MPEG2_SLICE: the SM1 VLD-search self-trigger DROPS at the 2-GOP boundary
	 * -- HW-instrumented + vicigol-co-validated 2026-06-23: at the intermittent
	 * stall VLD_STATUS_CTRL reads 0 (bit 0 clear) while the VIFIFO holds the
	 * next-GOP data (LEVEL=0xa3, RP frozen), so the firmware work-ready handler
	 * (gxl_mpeg12 0x0036) takes its 0x0039 bit0-clear branch to idle (0x0032)
	 * and never decodes (reproduced board-free by
	 * test_gxl_mpeg12_workready_gated_on_vld_status).  The MECHANISM is the VLD
	 * search not being re-armed at the GOP boundary.  BUT the blunt per-buffer
	 * host re-arm used for the discrete-buffer codecs above CRASHES the board
	 * when applied to the MPEG2 continuous session (HW 2026-06-23, kernel -01163:
	 * adding MPEG2_SLICE here rebooted the board on the FIRST clip, single-GOP
	 * included): the firmware OWNS the VLD across the continuous session (the
	 * stateful codec_mpeg12.c never re-arms per buffer), so a host
	 * VLD_STATUS_CTRL=2 write mid-session races the firmware's own VLD control.
	 * MPEG2_SLICE stays OUT of this blunt re-arm.  The correct fix is targeted:
	 * re-arm ONLY when the firmware is idle/not-scanning at the GOP boundary
	 * (gate on VLD_DECODE_STATUS != scanning, or feed an I-frame marker), OR fix
	 * the firmware's own self-re-arm (0x0486) timing on SM1.
	 */
	/*
	 * MPEG4 (KI-005, 2026-11-13): re-arm on the session's FIRST buffer only.
	 * The SM1 empty-FIFO race above is a start-of-session race, so one
	 * re-arm after the first write covers it.  A per-buffer re-arm while
	 * the gxl_mpeg4_5 firmware is mid-picture wedges G12B with one frame
	 * per buffer: the firmware parks in its MC wait (MPC 0x044c) and the
	 * session stops short.  Measured on A311D with the re-arm on every
	 * buffer vs first-buffer only: 15 of 15 started runs wedged vs 16 of
	 * 16 reached 30/30 (2026-11-13).
	 *
	 * G12B gets no MPEG4 re-arm at all (KI-005, 2026-11-16): the buffer-0
	 * re-arm stalls VOP 0 there in the same MC wait (0 IRQs, MC_STATUS0
	 * 0x20000c01), and the gxl_mpeg4_5 firmware's own init-time
	 * VLD_STATUS_CTRL=2 is enough.  Measured on A311D at one VOP per
	 * buffer, alternating: buffer-0 re-arm 7 of 20 runs stalled, none
	 * 0 of 20 (all 30/30).  The A311D DT binds "amlogic,g12a-vdec", so
	 * G12B runs as VDEC_REVISION_G12A: both revisions skip it.
	 *
	 * GXL runs the same single-instance gxl_mpeg4_5 firmware and skips it
	 * too (KI-005, 2026-11-17): with the buffer-0 re-arm, 7 of 20
	 * one-VOP-per-buffer runs on an AML-S905X-CC-V2 decoded nothing.
	 * SM1 skips it as well since it moved to the same single-instance
	 * firmware (KI-005); the re-arm was for its former multi-instance
	 * firmware's start-of-session empty-FIFO race.
	 *
	 * H.263 gets none (KI-065, 2026-11-20): gxl_h263.bin reads the
	 * host-parsed stream straight through, and a re-arm at a buffer
	 * boundary breaks it.  Measured on SM1, CIF at one picture per
	 * buffer: re-arm on every buffer 0 frames, none 29/30 and 30/30
	 * with codec_h263_ops' no post_start.
	 */
	if ((sess->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG4 &&
	     vbuf->sequence == 0 &&
	     core->platform->revision != VDEC_REVISION_GXL &&
	     core->platform->revision != VDEC_REVISION_G12A &&
	     core->platform->revision != VDEC_REVISION_G12B &&
	     core->platform->revision != VDEC_REVISION_SM1) ||
	    (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264_SLICE &&
	     READ_ONCE(h264_slice_rearm)))
		amvdec_write_dos(core, VLD_STATUS_CTRL, 2);

	vdec_dbg_log_esparser(core, vb2_plane_vaddr(vb, 0), payload_size);

	esparser_note_written(sess, payload_size + pad_size, pad_size);

	if (codec_ops->replay_input) {
		struct amvdec_es_unit *unit = kmalloc_obj(*unit);

		if (unit) {
			unit->ts = vb->timestamp;
			unit->offset = offset;
			unit->len = payload_size + pad_size;
			unit->kind = esparser_unit_kind(sess,
							vb2_plane_vaddr(vb, 0),
							vb2_get_plane_payload(vb, 0),
							in.not_coded);
			esparser_note_unit(sess, unit);
		} else {
			esparser_forget_input(sess);
		}
	}

	atomic_add(in.pictures, &sess->esparser_queued_bufs);
	WRITE_ONCE(sess->last_input_jiffies, get_jiffies_64());
	/*
	 * H264_SLICE: the buffer is out of the m2m queue but stays with its
	 * Request until the LC ISR completes both at the last slice's DONE,
	 * after the capture buffer
	 * (codec_h264_lc.c). Every other format is done here.
	 */
	if (sess->fmt_out->pixfmt != V4L2_PIX_FMT_H264_SLICE &&
	    sess->fmt_out->pixfmt != V4L2_PIX_FMT_HEVC_SLICE)
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_DONE);
	else
		sess->src_req_held = true;	/* for vdec_stateless_feed_one() */

	return 0;
}

void esparser_queue_all_src(struct work_struct *work)
{
	struct v4l2_m2m_buffer *buf, *n;
	struct amvdec_session *sess =
		container_of(work, struct amvdec_session, esparser_queue_work);

	/*
	 * N16b: esparser_queue_work is self-requeuing (codec_hevc's KI-061
	 * trailer reschedulers + the BUFEMPTY ISR).  vdec_close() runs
	 * cancel_work_sync(&esparser_queue_work) BEFORE the firmware is
	 * quiesced (that happens later, in v4l2_m2m_ctx_release ->
	 * vdec_stop_streaming), so a reschedule that fires after sess->aborted
	 * is set can escape the cancel and run once more -- after
	 * mutex_destroy(&sess->lock) + kfree(sess).  It then blocks forever on
	 * the destroyed/freed lock (no live holder), tripping hung_task_panic
	 * (== the residual "reset" on ipcm_A/DBLK_A through the shim).  Bail
	 * before touching the lock once the session is aborting: the src
	 * buffers are errored by the teardown's own drain, and the
	 * reschedulers below are likewise gated on !aborted so the requeue loop
	 * cannot outlive the cancel.  aborted is 0 during a normal EOS drain,
	 * so the N15 trailer recovery is unaffected.
	 */
	if (READ_ONCE(sess->aborted))
		return;

	/*
	 * A stop that runs leaves the input in the queue.  If the session goes
	 * on after it, the resume schedules this work again.
	 */
	if (!amvdec_lock_unless_stopping(sess))
		return;
	/* set while this waited for the lock: a stop has taken the engine down */
	if (READ_ONCE(sess->aborted)) {
		mutex_unlock(&sess->lock);
		return;
	}

	/* the restart that is to come empties the VIFIFO */
	if (sess->seek_owed) {
		mutex_unlock(&sess->lock);
		return;
	}

	/*
	 * After a drain the VDEC_1 firmware is halted, and its restart empties
	 * the VIFIFO: what is fed now would be lost. Keep the input queued up
	 * to the start command, and start the firmware over before it goes in.
	 * A pending EOS is fed all the same, its drain waits for it.
	 */
	if (sess->firmware_halted && !sess->eos_pending &&
	    sess->fmt_out->vdec_ops == &vdec_1_ops) {
		if (!sess->should_stop)
			vdec_resume_halted_firmware(sess, false);
		if (sess->firmware_halted || sess->status == STATUS_STOPPED) {
			mutex_unlock(&sess->lock);
			return;
		}
	}

	if (esparser_feed_replay(sess)) {
		mutex_unlock(&sess->lock);
		return;
	}

	v4l2_m2m_for_each_src_buf_safe(sess->m2m_ctx, buf, n) {
		int left = v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx);
		int ret;

		/* The rest was queued after the stop: it waits for a start. */
		if (!atomic_read(&sess->stop_src))
			break;

		/*
		 * Push this frame to the VIFIFO before checking should_stop.
		 * should_stop is set by DEC_CMD_STOP, which can race with the
		 * final QBUF: if the last source frame was queued just before
		 * STOP was processed, this work item may see should_stop=1 even
		 * though that final frame must still be pushed.  Checking before
		 * the push skips the frame, causing a permanent 1-frame EOS loss.
		 *
		 * Check should_stop AFTER the push instead: this ensures every
		 * frame that userspace queued before STOP is sent to the firmware.
		 */
		ret = sess->frame_based ?
			sess->fmt_out->codec_ops->frame_queue(sess, &buf->vb) :
			esparser_queue(sess, &buf->vb);
		/*
		 * Off the queue, with an error too.  Only now, when it is in
		 * esparser_queued_bufs, so that a drain sees it in one of them.
		 */
		if (v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx) < left) {
			atomic_dec_if_positive(&sess->stop_src);
			sess->eos_fed = false;
		}
		if (ret < 0)
			break;

		/* A pending EOS needs every queued buffer fed first. */
		if (sess->should_stop && !sess->eos_pending)
			break;
	}

	/*
	 * DEC_CMD_STOP left its EOS sequence for us (KI-172): send it once the
	 * last queued access unit is in the VIFIFO, never ahead of it.
	 */
	if (sess->eos_pending && !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx)) {
		struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
		u32 len;
		const u8 *data = codec_ops->eos_sequence(&len);

		if (!sess->eos_fed)
			sess->eos_fed = esparser_queue_eos(sess->core, data,
							   len) >= 0;
		/* after the count: pairs with amvdec_drain_feeding() */
		smp_store_release(&sess->eos_pending, false);
		sess->last_irq_jiffies = get_jiffies_64();
		if (codec_ops->eos_queued)
			codec_ops->eos_queued(sess);
	}
	mutex_unlock(&sess->lock);

	/*
	 * KI-115 tail: resume a firmware that the codec left PAUSED on a
	 * VIFIFO-underrun BUFEMPTY, now that source has been (re-)fed above the
	 * underrun mark.  No-op (one flag read) for codecs/sessions that did
	 * not pause.
	 */
	if (sess->fmt_out->codec_ops->resume_after_feed)
		sess->fmt_out->codec_ops->resume_after_feed(sess);
}

int esparser_power_up(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct amvdec_ops *vdec_ops = sess->fmt_out->vdec_ops;

	if (!core->esparser_base) {
		vdec_ops->conf_esparser(sess);
		return 0;
	}

	reset_control_reset(core->esparser_reset);
	amvdec_write_parser(core, PARSER_CONFIG,
			    (10 << PS_CFG_PFIFO_EMPTY_CNT_BIT) |
			    (1  << PS_CFG_MAX_ES_WR_CYCLE_BIT) |
			    (16 << PS_CFG_MAX_FETCH_CYCLE_BIT));

	amvdec_write_parser(core, PFIFO_RD_PTR, 0);
	amvdec_write_parser(core, PFIFO_WR_PTR, 0);

	amvdec_write_parser(core, PARSER_SEARCH_PATTERN,
			    ES_START_CODE_PATTERN);
	amvdec_write_parser(core, PARSER_SEARCH_MASK, ES_START_CODE_MASK);

	amvdec_write_parser(core, PARSER_CONFIG,
			    (10 << PS_CFG_PFIFO_EMPTY_CNT_BIT) |
			    (1  << PS_CFG_MAX_ES_WR_CYCLE_BIT) |
			    (16 << PS_CFG_MAX_FETCH_CYCLE_BIT) |
			    (2  << PS_CFG_STARTCODE_WID_24_BIT));

	amvdec_write_parser(core, PARSER_CONTROL,
			    (ES_SEARCH | ES_PARSER_START));

	amvdec_write_parser(core, PARSER_VIDEO_START_PTR, sess->vififo_paddr);
	amvdec_write_parser(core, PARSER_VIDEO_END_PTR,
			    sess->vififo_paddr + sess->vififo_size -
			    VIFIFO_END_PTR_ALIGN);
	amvdec_write_parser(core, PARSER_ES_CONTROL,
			    amvdec_read_parser(core, PARSER_ES_CONTROL) &
			    ~PARSER_ES_CTRL_VIDEO_MAN_RD);

	if (vdec_ops->conf_esparser)
		vdec_ops->conf_esparser(sess);

	/* Clear all pending parser interrupt status bits */
	amvdec_write_parser(core, PARSER_INT_STATUS, 0xffff);
	amvdec_write_parser(core, PARSER_INT_ENABLE,
			    BIT(PARSER_INT_HOST_EN_BIT));

	return 0;
}

int esparser_init(struct platform_device *pdev, struct amvdec_core *core)
{
	struct device *dev = &pdev->dev;
	int ret;
	int irq;

	if (!core->esparser_base)
		goto pipeline_reset;

	irq = platform_get_irq_byname(pdev, "esparser");
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, esparser_isr, IRQF_SHARED,
			       "esparserirq", core);
	if (ret) {
		dev_err(dev, "Failed requesting ESPARSER IRQ\n");
		return ret;
	}

	core->esparser_reset =
		devm_reset_control_get_exclusive(dev, "esparser");
	if (IS_ERR(core->esparser_reset)) {
		dev_err(dev, "Failed to get esparser_reset\n");
		return PTR_ERR(core->esparser_reset);
	}

pipeline_reset:
	/* HEVC front-end DMC pipeline reset (RESET7 bit 13).
	 * Optional -- only present in DT for G12A/G12B/SM1/A9.
	 * BSP hevc_reset_core() toggles this for SM1; without it,
	 * HEVC decode on SM1 may soft-lock on first use after boot.
	 */
	core->hevcf_dmc_pipl_reset =
		devm_reset_control_get_optional_exclusive(dev, "hevcf_dmc_pipl");
	if (IS_ERR(core->hevcf_dmc_pipl_reset))
		core->hevcf_dmc_pipl_reset = NULL;

	/* The same for the HEVC back end (RESET7 bit 14), which only G12B has. */
	core->hevcb_dmc_pipl_reset =
		devm_reset_control_get_optional_exclusive(dev, "hevcb_dmc_pipl");
	if (IS_ERR(core->hevcb_dmc_pipl_reset))
		core->hevcb_dmc_pipl_reset = NULL;

	return 0;
}
