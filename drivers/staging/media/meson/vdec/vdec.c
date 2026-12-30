// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 */

#include <linux/ktime.h>
#include <linux/of.h>
#include <drm/twod.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/mfd/syscon.h>
#include <linux/slab.h>
#include <linux/interrupt.h>
#include <linux/irqdomain.h>
#include <linux/of_irq.h>
#include <linux/kthread.h>
#include <linux/mm.h>
#include <linux/cma.h>	/* totalcma_pages: real CMA total, not a RAM proxy */

#include "codec_hevc_common.h"
#include <linux/log2.h>
#include <media/media-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>
#include <media/v4l2-dev.h>
#include <media/videobuf2-dma-contig.h>

#include "vdec.h"
#include "vdec_clock.h"
#include "vdec_debugfs.h"
#include "esparser.h"
#include "dos_regs.h"
#include "hevc_regs.h"
#include "vdec_helpers.h"
#include "vdec_diag.h"

#include "vdec_1.h"
#include "vdec_hevc.h"
#include "hcodec.h"

/*
 * The custom controls (IDs in vdec.h):
 *
 * V4L2_CID_MESON_VDEC_I_ONLY: H.264 I-frame-only decode mode.
 * Values: 0 = normal decode (all frames), 1 = decode I-frames only.
 * When enabled, the firmware skips P/B frame decode via AV_SCRATCH_F bit 6.
 * Useful for fast seeking and thumbnail generation.
 * BSP reference: vmh264.c i_only_flag, AV_SCRATCH_F bit 6 (IP-only ucode mode).
 *
 * V4L2_CID_MESON_VDEC_DECODE_TIMEOUT: decode stall timeout (milliseconds).
 * Mirrors BSP vmh264.c decode_timeout_val.  A host-side timer in the
 * H.264 codec module checks whether the firmware is making macroblock
 * progress.  If no progress for this many ms, the session is aborted.
 * 0 = disabled (no watchdog).
 * BSP reference: vmh264.c:195 (decode_timeout_val = 100),
 * vmh264.c:9675-9770 (check_timer_func).
 *
 * V4L2_CID_MESON_VDEC_VP9_SHOW_EXISTING: read-only, always 1.  A VP9 header
 * with show_existing_frame = 1 delivers the picture it names.  A client that
 * adds such headers itself, as a VA-API driver must to get at a picture that
 * is not shown, looks for this control first: a driver without it takes the
 * header for a picture and spoils the ones that follow.
 */
#define DECODE_TIMEOUT_DEFAULT	200	/* ms -- used by H.264 per-MB watchdog */
#define DECODE_TIMEOUT_MAX	30000	/* ms */
#define WATCHDOG_INTERVAL	msecs_to_jiffies(500)	/* check every 500ms */
/*
 * Framework watchdog timeout: how long without ANY IRQ before declaring
 * a stall. Must be much longer than decode_timeout_ms (which is per-MB
 * for H.264). Per-frame decode times vary widely:
 *   - GXL 4K H.264: ~222ms/frame
 *   - DPB fill: up to 16 frames buffered before first output = ~3.5s
 *   - src_change: firmware pauses for capture buffer allocation
 *
 * 5000ms (5s) is conservative: long enough for DPB fill on the slowest
 * platform (GXL 4K), short enough that a real firmware hang is detected
 * before the user gives up. Separate from decode_timeout_ms to avoid
 * coupling with the H.264 per-MB watchdog.
 *
 * This is the named DEFAULT, copied into sess->watchdog_timeout_ms at
 * poweron for every codec.  MJPEG overrides it there with a
 * resolution-shaped value: single-frame MJPEG decode (no DPB) is far
 * faster than a flat 5s even on the slowest platform.
 */
#define WATCHDOG_TIMEOUT_MS	5000

/*
 * How long a stateless request may be with the engine.  A damaged slice can
 * leave the engine waiting for ever; only that picture is lost then, see
 * vdec_stateless_stuck().  Above the slowest picture (GXL 4K H.264, 222ms), and
 * below the second after which GStreamer gives up.
 */
#define STATELESS_STUCK_MS	600

/*
 * An engine that is stuck need not have all that time.  Most stay at their
 * block and read no input; a good picture never did that for more than 30ms
 * (SM1, up to 4096x2304 and 100 Mbit/s).  The H.264 firmware goes on when its
 * wait for a dead DC/AC stage runs out, so it creeps: 7 to 10ms a block, where
 * the slowest good picture takes 6us.  Less than this in STATELESS_STILL_MS is
 * standing still.
 */
#define STATELESS_STILL_MS	100
#define STATELESS_LOOK_MS	20
#define STATELESS_MIN_BLOCKS	64
#define STATELESS_MIN_READ	SZ_1K

/*
 * How long a session that has fed input and produced no frame may sit in
 * STATUS_INIT with neither an IRQ nor more input before it is ended.  A good
 * session leaves STATUS_INIT tens of milliseconds after its first input, so
 * this is sized for a client that pauses early, not for the firmware.
 */
#define VDEC_INIT_TIMEOUT_MS	10000

/*
 * How long vdec_start_streaming() waits for the single decode engine to be
 * released by an outgoing session before giving up with -EBUSY (KI-148).
 *
 * Sized to cover a full teardown: vdec_wait_inactive() is bounded at 2000ms
 * and the slowest codec_ops->drain (MPEG-4) has been measured at 4.599s, so a
 * shorter wait would turn the sequential-handoff case back into -EBUSY.  Two
 * genuinely concurrent decode clients still get -EBUSY, just this much later.
 */
#define VDEC_ENGINE_HANDOFF_MS	7000

/*
 * error_proc_policy default: matches BSP vmh264.c:277 (error_proc_policy = 0x7fCff6).
 * 26-bit bitmask controlling host-side error handling behavior.
 */
#define ERROR_PROC_POLICY_DEFAULT	0x007fcff6
#define ERROR_PROC_POLICY_MAX		0x03ffffff

/*
 * Deprecated no-op kept so existing boot cmdlines / modprobe configs passing
 * meson_vdec_core.stateless=1 continue to load cleanly.  Stateless V4L2
 * Request API codecs now live on their own dedicated video device node
 * ("meson-video-decoder-stateless") alongside the stateful decoder node.
 */
static bool stateless_mode;
module_param_named(stateless, stateless_mode, bool, 0444);
MODULE_PARM_DESC(stateless, "deprecated no-op: stateless codecs now use their own /dev/videoX node");

/*
 * Diagnostic hot-reload test bench (Tier 1).  When set, meson_vdec_core
 * exposes /sys/kernel/debug/meson-vdec/diag/vdec1/{firmware,reset,state,
 * peek,poke,mode,cmd}.  Default off for production fleet safety; bringup
 * boards load with `modprobe meson-vdec diag=1`.
 *
 * Design: the internal stateless test-bench plan.
 */
module_param_named(diag, vdec_diag_enabled, bool, 0444);
MODULE_PARM_DESC(diag, "0=no diag interface (default), 1=expose debugfs hot-reload test bench");

/*
 * Stateless pixel format check.  Returns true for V4L2 pixel formats that
 * belong to the stateless (V4L2 Request API) codec path.  Used by
 * format_is_visible() to gate formats based on the stateless module param,
 * and by amvdec_is_stateless() to select the stateless decode path at runtime.
 */
static bool is_stateless_pixfmt(u32 pixfmt)
{
	switch (pixfmt) {
	case V4L2_PIX_FMT_MPEG1_SLICE:
	case V4L2_PIX_FMT_MPEG2_SLICE:
	case V4L2_PIX_FMT_H264_SLICE:
	case V4L2_PIX_FMT_HEVC_SLICE:
	case V4L2_PIX_FMT_VP9_FRAME:
		return true;
	default:
		return false;
	}
}

static bool platform_has_stateless(const struct vdec_platform *platform)
{
	unsigned int i;

	for (i = 0; i < platform->num_formats; i++) {
		if (is_stateless_pixfmt(platform->formats[i].pixfmt))
			return true;
	}
	return false;
}

/* Exported (declared in vdec_helpers.h) so the shared engine path (vdec_1.c)
 * can gate stateful-only steps such as amvdec_fill_scratch_canvases. */
bool amvdec_is_stateless(struct amvdec_session *sess)
{
	return is_stateless_pixfmt(sess->fmt_out->pixfmt);
}

/*
 * Determine if a format entry should be visible to userspace on a given node:
 *   - stateless_node: only stateless Request-API formats (*_SLICE / *_FRAME).
 *   - jpeg_node: only MJPEG (separate node prevents v4l2-compliance QUERYCAP
 *     failure from mixing JPEG_DECODER and STATEFUL_DECODER).
 *   - main decoder node: all stateful non-MJPEG formats.
 */
static bool format_is_visible(const struct amvdec_format *fmt, bool jpeg_node,
			      bool stateless_node)
{
	/* Hide formats whose codec module is not loaded */
	if (!fmt->codec_ops)
		return false;

	if (stateless_node)
		return is_stateless_pixfmt(fmt->pixfmt);

	if (fmt->pixfmt == V4L2_PIX_FMT_MJPEG)
		return jpeg_node;

	if (jpeg_node)
		return false;

	return !is_stateless_pixfmt(fmt->pixfmt);
}

/* Protects codec_ops in the format tables, see the codec registry below */
static DEFINE_MUTEX(codec_registry_lock);

/*
 * A session calls into its codec's module from open to close: from ioctls,
 * interrupts, works and timers.  It holds a reference on the module all that
 * time, so that rmmod is refused instead of freeing code that still runs.
 * False if the module is gone or on its way out.
 */
static bool vdec_codec_get(const struct amvdec_format *fmt)
{
	bool ok;

	mutex_lock(&codec_registry_lock);
	ok = fmt->codec_ops && try_module_get(fmt->codec_ops->owner);
	mutex_unlock(&codec_registry_lock);

	return ok;
}

static void vdec_codec_put(const struct amvdec_format *fmt)
{
	module_put(fmt->codec_ops->owner);
}

struct dummy_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

/* 16 MiB for parsed bitstream swap exchange */
#define SIZE_VIFIFO SZ_16M

static u32 get_output_size(u32 width, u32 height)
{
	/* Width: 64-byte aligned stride for HEVC/VP9 SAO DMA engine
	 * (HEVC_SAO_CTRL1 axi_linealign=2) and VDEC_1 canvas (>=32).
	 *
	 * Height: 32-byte aligned to match BSP canvas configuration.
	 * Over-aligning to 64 causes the canvas height to exceed the
	 * firmware's macroblock-row count (e.g. 512 vs 480 for 640x480),
	 * which misplaces NV12 chroma plane offsets and corrupts rows
	 * 12-15 of every 16-row macroblock in H.264 decode.
	 * BSP H.264 uses mb_height*16 (16-aligned), BSP MPEG12 uses
	 * ALIGN(height, 32).  32 satisfies both.
	 */
	return ALIGN(ALIGN(width, 64) * ALIGN(height, 32), SZ_64K);
}

u32 amvdec_get_output_size(struct amvdec_session *sess)
{
	return get_output_size(amvdec_buf_width(sess), amvdec_buf_height(sess));
}
EXPORT_SYMBOL_GPL(amvdec_get_output_size);

/*
 * KI-170: coded vs visible CAPTURE geometry.
 *
 * The hardware writes a linear CAPTURE buffer through canvases sized
 * ALIGN(width, 64) x ALIGN(height, 32) (amvdec_set_canvases(); see
 * get_output_size() for why), and a single-buffer NV12M import gets its U/V
 * plane right after that luma (set_canvas_nv12m()).  That padded size is the
 * CODED resolution of the stateful decoder interface, so VIDIOC_G_FMT(CAPTURE)
 * reports it and VIDIOC_G_SELECTION reports the visible rectangle
 * (sess->width x sess->height).
 *
 * Reporting the visible size in G_FMT instead made an importing client
 * (Android codec2) allocate exact-size buffers -- 1280x720 NV12 -- while the
 * hardware wrote U/V from 1280*736 onwards: ~20 KiB of decoded chroma past
 * the end of every buffer, into whatever pages followed it, plus a chroma
 * plane 16 rows away from where the client reads it.
 *
 * Opaque formats (FBC) have no linear geometry and keep the visible size.
 */
static bool vdec_cap_is_linear(u32 pixfmt)
{
	switch (pixfmt) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_NV12M:
	case V4L2_PIX_FMT_NV21M:
	case V4L2_PIX_FMT_YUV420M:
		return true;
	default:
		return false;
	}
}

static void vdec_cap_coded_size(struct amvdec_session *sess, u32 pixfmt,
				u32 *width, u32 *height)
{
	if (vdec_cap_is_linear(pixfmt)) {
		*width = amvdec_buf_width(sess);
		*height = amvdec_buf_height(sess);
	} else {
		*width = sess->width;
		*height = sess->height;
	}
}

/*
 * What the memory of @vb, which is being queued, has room for.  With @contig
 * only what the engine can write in one go, see below.
 */
static void vdec_cap_measure(struct vb2_buffer *vb, struct amvdec_cap_room *r,
			     bool contig)
{
	bool import = vb->memory == V4L2_MEMORY_DMABUF;
	unsigned int i;

	memset(r, 0, sizeof(*r));
	r->known = true;
	r->shared = import && vb->num_planes == 2 &&
		    vb->planes[0].dbuf == vb->planes[1].dbuf &&
		    vb->planes[0].data_offset == vb->planes[1].data_offset;

	for (i = 0; i < vb->num_planes && i < ARRAY_SIZE(r->size); i++) {
		/*
		 * The length of an import is only what the client declared:
		 * codec2 gives both planes of one dma-buf their sizeimage.
		 */
		size_t size = import ? vb->planes[i].dbuf->size :
				       vb->planes[i].length;

		/*
		 * vb2 found the declared length contiguous, which is the luma
		 * when both planes are in one dma-buf.  The engine goes on
		 * writing chroma behind it: count only what is in one piece.
		 */
		if (import && contig)
			size = min_t(size_t, size,
				     vb2_dma_contig_plane_contig_size(vb, i));

		if (size > vb->planes[i].data_offset)
			r->size[i] = min_t(size_t, U32_MAX,
					   size - vb->planes[i].data_offset);
	}
}

/*
 * KI-170: whether a CAPTURE buffer holds what the engine writes for a
 * @width x @height picture.  This is the only rule for it, whoever allocated
 * the buffer.  It asks for no more than that: sizeimage is rounded up to
 * 64 KiB, but a client may import a dma-buf of the exact size.
 */
static bool vdec_cap_room_fits(struct amvdec_session *sess,
			       const struct amvdec_cap_room *r,
			       u32 width, u32 height)
{
	u32 luma = ALIGN(width, 64) * ALIGN(height, 32);

	switch (sess->pixfmt_cap) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
		/* codec_hevc.c and codec_vp9.c round the start of chroma up */
		if (sess->fmt_out->vdec_ops == &vdec_hevc_ops &&
		    !amvdec_is_stateless(sess))
			return r->size[0] >= get_output_size(width, height) +
					     luma / 2;
		return r->size[0] >= luma + luma / 2;
	case V4L2_PIX_FMT_NV12M:
	case V4L2_PIX_FMT_NV21M:
		/* in one dma-buf chroma follows luma: set_canvas_nv12m() */
		if (r->shared)
			return r->size[0] >= luma + luma / 2;
		return r->size[0] >= luma && r->size[1] >= luma / 2;
	case V4L2_PIX_FMT_YUV420M:
		return r->size[0] >= luma && r->size[1] >= luma / 4 &&
		       r->size[2] >= luma / 4;
	case V4L2_PIX_FMT_MESON_FBC08_SCATTER:
		return r->size[0] >= amvdec_am21c_size(width, height, false);
	case V4L2_PIX_FMT_MESON_FBC10_SCATTER:
		return r->size[0] >= amvdec_am21c_size(width, height, true);
	default:
		return false;
	}
}

/*
 * True when no CAPTURE buffer whose memory is known is too small for a
 * width x height picture.  amvdec_src_change() uses this so that a buffer
 * COUNT that suffices is not mistaken for buffers that FIT: a client that
 * negotiated a placeholder format (Android v4l2_codec2 starts at the 256x144
 * stepwise minimum) must get the SOURCE_CHANGE event and reallocate, or decode
 * overruns them.  A buffer that is queued later is judged at its QBUF.
 */
bool amvdec_cap_bufs_fit(struct amvdec_session *sess, u32 width, u32 height)
{
	bool fits = !READ_ONCE(sess->cap_unfit);
	unsigned int i;

	spin_lock(&sess->size_lock);
	for (i = 0; fits && i < ARRAY_SIZE(sess->cap_room); i++)
		fits = !sess->cap_room[i].known ||
		       vdec_cap_room_fits(sess, &sess->cap_room[i],
					  width, height);
	spin_unlock(&sess->size_lock);
	return fits;
}

/* The size of the stream being decoded is known; nothing else sets it now. */
static bool vdec_stream_size_known(struct amvdec_session *sess)
{
	return READ_ONCE(sess->status) >= STATUS_INIT && sess->stream_width;
}

/*
 * STREAMON: whether the CAPTURE buffers that are queued hold a picture of the
 * stream, or that VIDIOC_PREPARE_BUF took, as QBUF does not look at those
 * again.  The others say nothing: Android starts CAPTURE before it has queued
 * them all, and each is judged at its own QBUF.  sess->lock held.
 */
static bool vdec_cap_set_fits(struct amvdec_session *sess)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	bool fits = true;
	unsigned int i;

	spin_lock(&sess->size_lock);
	for (i = 0; fits && i < ARRAY_SIZE(sess->cap_room); i++) {
		struct vb2_buffer *vb = vb2_get_buffer(q, i);

		if (vb && vb->prepared)
			fits = vdec_cap_room_fits(sess, &sess->cap_room[i],
						  sess->stream_width,
						  sess->stream_height);
	}
	spin_unlock(&sess->size_lock);
	return fits;
}

/*
 * CAPTURE streams with buffers that do not hold the stream's pictures.  That
 * need not be the client's fault: the header may have arrived after it sized
 * them, and the event waits for it.  So this is no error; decode nothing into
 * these buffers and wait for the restart of CAPTURE.
 */
static void vdec_cap_park(struct amvdec_session *sess)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION };

	dev_info(sess->core->dev,
		 "CAPTURE buffers too small for the %ux%u stream: waiting for new ones\n",
		 sess->stream_width, sess->stream_height);
	WRITE_ONCE(sess->cap_restart_owed, true);
	/* the source change sends its own; here the client has read that one */
	if (READ_ONCE(sess->status) == STATUS_RUNNING)
		v4l2_event_queue_fh(&sess->fh, &ev);
}

/*
 * VIDIOC_S_FMT(OUTPUT).  Once the stream's size is known, only a size
 * with the same coded size is taken (a client may ask for 1080 lines of 1088):
 * the buffers, the chroma offset and the page table of the compressed frame
 * follow sess->width and height, the engine follows the stream.
 */
static void vdec_set_size(struct amvdec_session *sess, u32 width, u32 height)
{
	spin_lock(&sess->size_lock);
	if (!vdec_stream_size_known(sess) ||
	    (ALIGN(width, 64) == ALIGN(sess->stream_width, 64) &&
	     ALIGN(height, 32) == ALIGN(sess->stream_height, 32))) {
		sess->width = width;
		sess->height = height;
		if (!vdec_stream_size_known(sess)) {
			sess->coded_width = 0;
			sess->coded_height = 0;
		}
	}
	spin_unlock(&sess->size_lock);
}

/*
 * VIDIOC_S_FMT(CAPTURE).  G_FMT reports the coded size, and a client that sets
 * it back (codec2 does, to pick the pixel format) must not turn the padding
 * into visible picture (KI-170): that changes nothing, whether the size came
 * from the stream or, as for MPEG-2 and MPEG-4, from S_FMT(OUTPUT).
 *
 * Another size is taken before the stream has given its own.  After that it
 * becomes the visible one if the buffers stay the same and the stream shows
 * that much, as 1080 lines of 1088.  Any other is left over from an earlier
 * size.
 */
static void vdec_cap_propose(struct amvdec_session *sess, u32 pixfmt,
			     u32 width, u32 height)
{
	u32 cw, ch;

	spin_lock(&sess->size_lock);
	vdec_cap_coded_size(sess, pixfmt, &cw, &ch);
	if (width == cw && height == ch)
		goto unlock;

	if (!sess->cap_set_up && !vdec_stream_size_known(sess)) {
		sess->width = width;
		sess->height = height;
		sess->coded_width = 0;
		sess->coded_height = 0;
	} else if (ALIGN(width, 64) == ALIGN(cw, 64) &&
		   ALIGN(height, 32) == ALIGN(ch, 32) &&
		   width <= sess->visible_width &&
		   height <= sess->visible_height) {
		sess->width = width;
		sess->height = height;
	}
unlock:
	spin_unlock(&sess->size_lock);
}

static int vdec_codec_needs_recycle(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;

	return codec_ops->can_recycle && codec_ops->recycle;
}

static int vdec_recycle_thread(void *data)
{
	struct amvdec_session *sess = data;
	struct amvdec_core *core = sess->core;
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	struct amvdec_buffer *tmp, *n;
	bool recycled;
	unsigned int i;

	while (!kthread_should_stop()) {
		/*
		 * Event-driven: sleep until vdec_queue_recycle() adds a
		 * buffer to the recycle list (or kthread_stop).  The 5ms
		 * timeout is a safety net -- under normal operation the
		 * wake_up from vdec_queue_recycle fires within microseconds
		 * of ffmpeg's QBUF, eliminating the 500us polling delay
		 * that caused canvas starvation on fast decode streams.
		 */
		wait_event_timeout(sess->recycle_wq,
				   !list_empty(&sess->bufs_recycle) ||
				   !bitmap_empty(sess->drop_recycle,
						 VB2_MAX_FRAME) ||
				   !bitmap_empty(sess->slots_drop, 32) ||
				   READ_ONCE(sess->flush_kick) ||
				   kthread_should_stop() ||
				   sess->aborted,
				   msecs_to_jiffies(5));

		/* before the list is read: a later kick wakes it again */
		smp_store_mb(sess->flush_kick, false);

		/* Skip all work if session is aborted -- accessing VB2
		 * buffers or m2m_ctx after abort races with
		 * vdec_stop_streaming() freeing session resources.
		 */
		if (READ_ONCE(sess->aborted))
			continue;

		/* Deliver any frames that were deferred because capture
		 * buffers were in userspace when the ISR fired.
		 */
		amvdec_flush_pending_frames(sess);

		/*
		 * Frames an H.264 capture restart decoded again and did not
		 * deliver (amvdec_dst_buf_done_idx): their buffers go straight
		 * back to the firmware, as a client QBUF would send them.
		 */
		recycled = false;
		for (i = 0; i < VB2_MAX_FRAME; i++) {
			if (!test_bit(i, sess->drop_recycle))
				continue;
			if (!codec_ops->can_recycle(core))
				break;
			if (test_and_clear_bit(i, sess->drop_recycle)) {
				codec_ops->recycle(core, i);
				recycled = true;
			}
		}

		if (READ_ONCE(sess->num_spares))
			amvdec_return_slots(sess);

		/* pictures decoded again after a drain, amvdec_drop_replayed() */
		for_each_set_bit(i, sess->slots_drop, 32) {
			if (!codec_ops->can_recycle(core))
				break;
			/* first: the firmware may use it again at once */
			clear_bit(i, sess->slots_drop);
			codec_ops->recycle_slot(core, i);
			recycled = true;
		}

		mutex_lock(&sess->bufs_recycle_lock);
		list_for_each_entry_safe(tmp, n, &sess->bufs_recycle, list) {
			/* with spares amvdec_return_slots() takes them */
			if (READ_ONCE(sess->num_spares) ||
			    !codec_ops->can_recycle(core))
				break;

			codec_ops->recycle(core, tmp->vb->index);
			list_del(&tmp->list);
			kfree(tmp);
			recycled = true;
		}
		mutex_unlock(&sess->bufs_recycle_lock);

		/* the feed may have waited for that, see esparser_bufs_ready() */
		if (recycled && READ_ONCE(sess->slots_empty) &&
		    !READ_ONCE(sess->aborted))
			schedule_work(&sess->esparser_queue_work);
	}

	return 0;
}

/*
 * Start the recycle thread of a codec that needs one.
 *
 * kthread_run() fails with -EINTR when the caller has a fatal signal pending,
 * so killing a client inside STREAMON reaches this. sess->recycle_thread must
 * not keep the error pointer: every teardown path passes a non-NULL value to
 * kthread_stop() (KI-197). Nothing recycles buffers without the thread, so
 * the session is aborted.
 */
static void vdec_start_recycle_thread(struct amvdec_session *sess)
{
	struct task_struct *thread;

	if (!vdec_codec_needs_recycle(sess) || sess->recycle_thread)
		return;

	thread = kthread_run(vdec_recycle_thread, sess, "vdec_recycle");
	if (IS_ERR(thread)) {
		dev_err(sess->core->dev,
			"failed to start the recycle thread (%ld)\n",
			PTR_ERR(thread));
		amvdec_abort(sess);
		return;
	}
	sess->recycle_thread = thread;
}

/*
 * Framework-level decode watchdog. Monitors last_irq_jiffies to detect
 * firmware stalls on any codec (VP9, HEVC, MPEG-1/2, etc). H.264 has
 * an additional per-MB watchdog (codec_h264.c check_timer) that catches
 * intra-frame stalls faster; this framework watchdog is the safety net
 * for all other codecs that lack per-codec stall detection.
 *
 * Fires every 500ms. If no IRQ has arrived within WATCHDOG_TIMEOUT_MS
 * (5s), aborts the session via amvdec_abort().
 *
 * Suppressed during:
 *   - STATUS other than RUNNING or INIT (not yet started, or paused for
 *     src_change)
 *   - aborted (already aborting, firmware halted)
 *   - firmware_halted (drain_finalize halted firmware; awaiting
 *     STREAMOFF or DEC_CMD_START -- no IRQs are expected)
 *   - draining (should_stop=1, before firmware_halted): the codec's
 *     own drain hook owns this window with bounded timeouts.  Some
 *     codecs (VP9 0xf2 EOS ISR) empirically never fire on current
 *     firmware revisions, so a multi-second no-IRQ window during
 *     drain is normal, not a wedge.  See vp9-001-drain-strategies.md
 *     S1.
 *   - No IRQ ever received (firmware still initializing / DPB filling)
 *   - the engine waiting for the client, see vdec_waits_for_client()
 *
 * STATUS_INIT is watched separately (KI-179): the firmware can take all the
 * input and never report a source change, and nothing else ends that session.
 * See vdec_init_baseline().
 */

/*
 * Baseline for a session waiting in STATUS_INIT, or 0 if it is not waiting on
 * the firmware: no input yet, or all input consumed and returned.
 */
static u64 vdec_init_baseline(struct amvdec_session *sess)
{
	u64 last_input = READ_ONCE(sess->last_input_jiffies);

	if (!last_input || atomic_read(&sess->esparser_queued_bufs) <= 0)
		return 0;

	return max(last_input, sess->last_irq_jiffies);
}

/*
 * The engine waits for the client: a paused player keeps its pictures and
 * queues no input, for as long as it likes.  That is not a stall.
 *
 * Only the codec knows where its firmware waits for a buffer.  Free CAPTURE
 * buffers cannot tell: the ones ready in the driver include the references of
 * the firmware.  Nor can esparser_queued_bufs tell that there is input left: a
 * starved MPEG-2 firmware still owes the pictures that it reorders.
 */
static bool vdec_waits_for_client(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;

	/* no request is with the engine: a paused player */
	if (amvdec_is_stateless(sess))
		return v4l2_m2m_get_curr_priv(sess->m2m_dev) != sess;

	if (sess->fmt_out->vdec_ops == &vdec_1_ops &&
	    amvdec_read_dos(sess->core, VLD_MEM_VIFIFO_LEVEL) <=
	    VDEC_1_VIFIFO_STARVED && amvdec_no_more_input(sess))
		return true;

	return codec_ops->waits_for_client && codec_ops->waits_for_client(sess);
}

static void vdec_watchdog_cb(struct timer_list *timer)
{
	struct amvdec_session *sess =
		container_of(timer, struct amvdec_session, decode_watchdog);
	unsigned int timeout_ms = sess->watchdog_timeout_ms;
	u64 last_irq;

	/* Don't fire when not actively decoding */
	if (sess->status != STATUS_RUNNING && sess->status != STATUS_INIT)
		goto rearm;

	/* Don't fire after abort (firmware already halted) */
	if (READ_ONCE(sess->aborted))
		goto rearm;

	/* A decode running on without CAPTURE stops when its slots are full */
	if (sess->status == STATUS_RUNNING &&
	    (!sess->streamon_cap || READ_ONCE(sess->cap_restart_owed)) &&
	    sess->fmt_out->codec_ops->capture_detach)
		goto rearm;

	/* Don't fire after drain_finalize halt (no IRQs expected) */
	if (READ_ONCE(sess->firmware_halted))
		goto rearm;

	/*
	 * STATUS_INIT is watched even after DEC_CMD_STOP. A STOP that arrives
	 * before CAPTURE streams starts no drain (dev-decoder.rst, Drain), so
	 * there is no codec hook to own the window. If the firmware took the
	 * input without finding a header (a slice-only H.264 stream), no
	 * SOURCE_CHANGE is coming either. vdec_poll() hides EPOLLERR while
	 * CAPTURE is idle, so without this abort the client waits forever:
	 * gst's v4l2 decoder polls CAPTURE with no timeout (KI-179).
	 */
	if (sess->status == STATUS_INIT) {
		last_irq = vdec_init_baseline(sess);
		if (!last_irq)
			goto rearm;
		timeout_ms = VDEC_INIT_TIMEOUT_MS;
		goto check;
	}

	/* Don't fire during drain (codec hook owns this window).
	 * VP9-001 EOS-drain pattern: no-IRQ windows of seconds are
	 * normal during VP9 drain at 4K+; the codec's queued_bufs
	 * wait + cur_frame->done wait + framework vdec_wait_inactive
	 * detect a real stall faster than this 5s safety net would.
	 * Suppressing here removes the spurious abort that ate
	 * trailing frames at 4K-6K once cma-opt-sg unlocked those
	 * resolutions on small-CMA boards (2026-04-23).
	 */
	if (READ_ONCE(sess->should_stop))
		goto rearm;

	/*
	 * Frame-based codecs (VP9) halt the engine between runs and after
	 * drain; no IRQ can arrive until the codec starts the next run.
	 * Keep client_wait_jiffies fresh so the next run gets a full timeout.
	 */
	if (READ_ONCE(sess->frame_idle)) {
		sess->client_wait_jiffies = get_jiffies_64();
		goto rearm;
	}

	last_irq = sess->last_irq_jiffies;
	if (!last_irq) {
		/*
		 * No IRQ yet. For mature stateful codecs this means the
		 * firmware is still initializing / filling the DPB -- suppress
		 * (a slow first IRQ is normal, e.g. VP9 4K). But on the
		 * stateless bring-up path a hang BEFORE the first IRQ is the
		 * exact first-light failure mode we must catch, so fall back to
		 * decode_start_jiffies as the watchdog baseline (G-I2).
		 */
		if (!amvdec_is_stateless(sess) || !sess->decode_start_jiffies)
			goto rearm;
		last_irq = sess->decode_start_jiffies;
	}

	/*
	 * Count from the end of the last wait for the client.  Seen from here,
	 * and not set by the client's QBUF: one that goes on queueing to a
	 * dead engine would put the abort off for ever.
	 */
	if (get_jiffies_64() - last_irq >= WATCHDOG_INTERVAL &&
	    vdec_waits_for_client(sess))
		sess->client_wait_jiffies = get_jiffies_64();
	last_irq = max(last_irq, sess->client_wait_jiffies);

check:
	if (jiffies_to_msecs(get_jiffies_64() - last_irq) >= timeout_ms) {
		/*
		 * Snapshot the frozen engine state BEFORE amvdec_abort tears it
		 * down -- the framework watchdog (which MPEG-1/2 relies on) had
		 * no capture, so a silent hang lost all diagnostic state (G-I1).
		 * Read in timer context is safe (register reads + irqsave lock).
		 *
		 * The snapshot reads VDEC_1 registers (MBY_MBX, MPSR, VIFIFO,
		 * VLD, AV_SCRATCH), so take it only for a VDEC_1 session.  A
		 * VP9/HEVC session runs on the HEVC core with VDEC_1 powered
		 * off, and on GXL that first MBY_MBX read hangs every CPU: the
		 * stalled ByteBuffer c2 session then ends in a silent AO
		 * watchdog reset instead of this abort (N26).  Report the HEVC
		 * core's own state for those sessions.
		 */
		if (sess->fmt_out->vdec_ops == &vdec_1_ops) {
			vdec_dbg_capture_stall(sess->core,
					       amvdec_read_dos(sess->core,
							       MBY_MBX));
			dev_err(sess->core->dev,
				"decode watchdog: no IRQ for %ums, aborting session "
				"(stall_dump captured: VLD_DECODE_STATUS etc.)\n",
				timeout_ms);
		} else if (sess->fmt_out->vdec_ops == &vdec_hevc_ops) {
			dev_err(sess->core->dev,
				"decode watchdog: no IRQ for %ums, aborting session "
				"(HEVC MPSR=%08x PC=%08x stream level=%08x)\n",
				timeout_ms,
				amvdec_read_dos(sess->core, HEVC_MPSR),
				amvdec_read_dos(sess->core, HEVC_MPC_E),
				amvdec_read_dos(sess->core, HEVC_STREAM_LEVEL));
			/*
			 * KI-183: the firmware is polling at these stalls.  This
			 * separates an interrupt that was raised and lost from an
			 * engine that stopped: what status the firmware posted,
			 * whether the shifter still moves, and whether the
			 * parser interrupt is pending with the mailbox unmasked.
			 */
			dev_err(sess->core->dev,
				"decode watchdog: HEVC status=%08x size=%08x rd=%08x wr=%08x shift=%08x/%08x parser_int=%08x/%08x mbox1_mask=%08x PC2=%08x\n",
				amvdec_read_dos(sess->core, HEVC_ASSIST_SCRATCH_0),
				amvdec_read_dos(sess->core, HEVC_ASSIST_SCRATCH_N),
				amvdec_read_dos(sess->core, HEVC_STREAM_RD_PTR),
				amvdec_read_dos(sess->core, HEVC_STREAM_WR_PTR),
				amvdec_read_dos(sess->core, HEVC_SHIFT_BYTE_COUNT),
				amvdec_read_dos(sess->core, HEVC_SHIFT_STATUS),
				amvdec_read_dos(sess->core, HEVC_PARSER_INT_STATUS),
				amvdec_read_dos(sess->core, HEVC_PARSER_INT_CONTROL),
				amvdec_read_dos(sess->core, HEVC_ASSIST_MBOX1_MASK),
				amvdec_read_dos(sess->core, HEVC_MPC_E));
		} else {
			dev_err(sess->core->dev,
				"decode watchdog: no IRQ for %ums, aborting session\n",
				timeout_ms);
		}
		amvdec_abort(sess);
		return; /* don't rearm */
	}

rearm:
	mod_timer(&sess->decode_watchdog, jiffies + WATCHDOG_INTERVAL);
}

static int vdec_poweron(struct amvdec_session *sess)
{
	int ret;
	struct amvdec_ops *vdec_ops = sess->fmt_out->vdec_ops;

	ret = clk_prepare_enable(sess->core->dos_parser_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sess->core->dos_clk);
	if (ret)
		goto disable_dos_parser;

	/*
	 * The codec's start sets them.  A client may play another codec on the
	 * same file, whose firmware nobody would start with the last one's.
	 */
	sess->frame_based = false;
	sess->frame_idle = false;

	ret = vdec_ops->start(sess);
	if (ret)
		goto disable_dos;

	esparser_power_up(sess);
	sess->eos_fed = false;

	/*
	 * Fresh firmware has no parameter sets. If this session already saw
	 * them as buffers of their own, put them back in front of the next
	 * picture (esparser_ps_note()); a client that resends them
	 * cancels this.
	 */
	sess->ps_replay = sess->ps_len && !sess->ps_overflow;
	sess->ps_run = false;
	sess->seq_replayed = false;

	sess->seek_owed = false;
	/* The input since this start is what an H.264 restart decodes again. */
	sess->h264_restart = false;
	sess->want_spares = false;
	bitmap_zero(sess->slotless, VB2_MAX_FRAME);
	sess->dequeued_at_start = sess->dst_dequeued;
	atomic_set(&sess->dst_drop, 0);
	bitmap_zero(sess->drop_recycle, VB2_MAX_FRAME);
	bitmap_zero(sess->slots_drop, 32);
	sess->replay_dropped = 0;
	WRITE_ONCE(sess->replaying, false);
	/* all buffers are free for a fresh firmware */
	bitmap_zero(sess->pic_out, VB2_MAX_FRAME);

	/*
	 * Size the no-IRQ decode watchdog.  Default = WATCHDOG_TIMEOUT_MS
	 * (5s), sized for DPB fill on the slowest platform (H.264/HEVC).
	 * MJPEG is single-frame (no DPB): measured steady decode on the
	 * slowest platform (GXL) is ~16ms fixed + ~16ms/MP, so a flat 5s
	 * is wildly over.  Shape it by resolution at ~150 ms/MP (~10x the
	 * measured steady rate for safety margin), with a 1500ms floor
	 * (covers firmware init) and a 4000ms ceiling (8K), both below the
	 * 5000 default.  sess->width/height are set by S_FMT (and default
	 * 1280x720 at session init) before poweron, so they are valid here.
	 */
	sess->watchdog_timeout_ms = WATCHDOG_TIMEOUT_MS;
	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_MJPEG) {
		u32 wd = 1000 + (u32)((u64)sess->width * sess->height *
				      150 / 1000000);

		wd = clamp(wd, 1500u, 4000u);
		sess->watchdog_timeout_ms = wd;
		dev_dbg(sess->core->dev_dec,
			"MJPEG watchdog: %ux%u -> watchdog_timeout_ms=%u\n",
			sess->width, sess->height, wd);
	}

	/* Arm the framework-level decode watchdog */
	sess->decode_start_jiffies = get_jiffies_64();
	WRITE_ONCE(sess->last_input_jiffies, 0);
	sess->client_wait_jiffies = 0;
	/* not from the decode before a seek, or the first tick could abort */
	sess->last_irq_jiffies = 0;
	mod_timer(&sess->decode_watchdog, jiffies + WATCHDOG_INTERVAL);

	return 0;

disable_dos:
	/* a codec's start may have come as far as its canvases */
	amvdec_free_canvases(sess);
	clk_disable_unprepare(sess->core->dos_clk);
disable_dos_parser:
	clk_disable_unprepare(sess->core->dos_parser_clk);

	return ret;
}

static void vdec_wait_inactive(struct amvdec_session *sess)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);

	/*
	 * Wait until 50ms have elapsed with no IRQ, or 2s total
	 * (whichever comes first).  The 2s cap prevents an infinite
	 * loop when firmware keeps firing IRQs despite MPSR=0 -- the
	 * caller will cut power regardless.
	 */
	while (time_is_after_jiffies64(sess->last_irq_jiffies +
				       msecs_to_jiffies(50))) {
		if (time_after(jiffies, deadline)) {
			dev_warn(sess->core->dev,
				 "vdec_wait_inactive: timeout after 2s, forcing stop\n");
			break;
		}
		msleep(5);
	}
}

/*
 * KI-191: a drain must not complete across a pending source change.
 *
 * The drain ends a stream only after every input queued before
 * V4L2_DEC_CMD_STOP has been decoded, through any resolution change
 * those inputs carry (dev-decoder.rst "Drain"). When one is raised after
 * the stop command, the decode parks at STATUS_NEEDS_RESUME until the
 * client re-initialises CAPTURE, so the input count cannot fall; the
 * time-based steps below used to wait it out, halt the firmware and send
 * LAST with the new-size inputs still queued -- every frame at the new
 * size lost, and gst hung when those were the stream's last frames.
 *
 * Instead the drain returns and is re-run by the CAPTURE resume
 * (vdec_start_streaming). drain_deferred is set before status is
 * re-read and cleared with an xchg on both sides, so exactly one of the
 * two -- this drain or the resume that races it -- carries the drain on.
 *
 * Returns true when the caller must return without finishing the drain.
 */
static bool vdec_drain_defer(struct amvdec_session *sess)
{
	/* A CAPTURE stop waits for this work; the resume carries on. */
	if (READ_ONCE(sess->drain_cancel)) {
		atomic_set(&sess->drain_deferred, 1);
		return true;
	}

	if (READ_ONCE(sess->status) != STATUS_NEEDS_RESUME)
		return false;

	atomic_set(&sess->drain_deferred, 1);
	smp_mb__after_atomic();
	if (READ_ONCE(sess->status) == STATUS_NEEDS_RESUME) {
		vdec_dbg_log_event(sess->core, VDEC_EVT_DRAIN_DEFERRED, 0,
				   atomic_read(&sess->esparser_queued_bufs));
		dev_info(sess->core->dev,
			 "drain: source change pending, deferred until CAPTURE resumes (queued=%d)\n",
			 atomic_read(&sess->esparser_queued_bufs));
		return true;
	}

	/* The resume ran meanwhile: if it took the flag it re-queued us. */
	return !atomic_xchg(&sess->drain_deferred, 0);
}

/* No progress for this long is a stop, not a slow picture or client. */
#define VDEC_DRAIN_STALL_MS	5000

static bool vdec_drain_input_done(struct amvdec_session *sess)
{
	/* in this order: the feed counts first and clears eos_pending last */
	return !smp_load_acquire(&sess->eos_pending) &&
	       atomic_read(&sess->esparser_queued_bufs) <= 0;
}

/*
 * Wait until every input queued before the stop command is decoded and
 * delivered.  How long that takes is up to the client: up to a VIFIFO full of
 * pictures is waiting, and each needs a CAPTURE buffer back.  So the wait has
 * no fixed end.  It ends when the input is used up, or when nothing has moved
 * for VDEC_DRAIN_STALL_MS: no picture delivered, no input fed, the firmware at
 * the same place, no finished picture waiting for the client, and the firmware
 * not waiting for a buffer that the client holds.
 *
 * esparser_queued_bufs counts buffers and falls with pictures, so it reaches
 * zero early when the client put several pictures into one buffer.  Where the
 * codec can tell that input is left, wait on until it is not, and until the
 * firmware has come to rest on the last of it.
 *
 * A firmware that stops with input left is stuck.  Abort then, so that the
 * client gets an error and not a short stream.  With no input left it only
 * withheld pictures it had finished (KI-091), which drain_finalize handles.
 */
static void vdec_drain_wait_queued(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	unsigned long moved = jiffies;
	int queued, last_queued = -1;
	int src, last_src = -1;
	u64 pos, last_pos = 0;
	bool uncounted = false;		/* input left after the count was zero */
	bool left;

	for (;;) {
		/*
		 * OUTPUT may be off already (the client has no more input).
		 * That ends the wait only for a codec that cannot say whether
		 * its firmware still works on what it was fed.
		 */
		if (wait_event_timeout(sess->esparser_queue_done_wq,
				       (!uncounted && vdec_drain_input_done(sess)) ||
				       (!sess->streamon_out &&
					!codec_ops->drain_position) ||
				       READ_ONCE(sess->drain_cancel) ||
				       READ_ONCE(sess->status) == STATUS_NEEDS_RESUME ||
				       READ_ONCE(sess->aborted),
				       msecs_to_jiffies(100))) {
			if (uncounted || !vdec_drain_input_done(sess) ||
			    !codec_ops->drain_input_left ||
			    !codec_ops->drain_input_left(sess))
				return;
			uncounted = true;
		}

		queued = atomic_read(&sess->esparser_queued_bufs);
		src = v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx);
		pos = codec_ops->drain_position ?
			codec_ops->drain_position(sess) : 0;

		if (queued != last_queued || src != last_src ||
		    pos != last_pos || !list_empty(&sess->pending_frames) ||
		    !amvdec_cap_collected(sess) ||
		    (codec_ops->drain_needs_client &&
		     codec_ops->drain_needs_client(sess))) {
			last_queued = queued;
			last_src = src;
			last_pos = pos;
			moved = jiffies;
			continue;
		}
		left = codec_ops->drain_input_left &&
		       codec_ops->drain_input_left(sess);
		if (uncounted && !left)
			return;
		if (time_after(jiffies,
			       moved + msecs_to_jiffies(VDEC_DRAIN_STALL_MS)))
			break;
	}

	/* With the count at zero what is left may be padding: no error. */
	if (left && !uncounted) {
		dev_err(sess->core->dev,
			"drain: firmware stopped with %d input buffer(s) left, aborting\n",
			atomic_read(&sess->esparser_queued_bufs));
		amvdec_abort(sess);
	}
}

/*
 * Asynchronous drain work: waits for the firmware to finish outputting
 * all decoded frames, then signals LAST to the M2M framework.
 *
 * This runs in a workqueue (not the ioctl thread) so that userspace
 * can continue to DQBUF/QBUF capture buffers during drain.  Without
 * this, V4L2_DEC_CMD_STOP would block while the firmware is stalled
 * waiting for capture buffers to be recycled -- a deadlock.
 */
static void vdec_drain_work(struct work_struct *work)
{
	struct amvdec_session *sess =
		container_of(work, struct amvdec_session, drain_work);
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	const struct v4l2_event ev = { .type = V4L2_EVENT_EOS };
	struct vb2_v4l2_buffer *last_buf;
	ktime_t t0 = ktime_get();
	int starts = atomic_read(&sess->start_cmds);
	bool eos_sent = false;

	vdec_dbg_log_event(sess->core, VDEC_EVT_DRAIN_START, 0,
			   atomic_read(&sess->esparser_queued_bufs));
	if (vdec_drain_defer(sess))
		return;
	dev_dbg(sess->core->dev,
		"drain: entry queued=%d\n",
		atomic_read(&sess->esparser_queued_bufs));

	/* Active drain: flush any frames the ISR may not have delivered.
	 * For MPEG1/2 this polls BUFFEROUT directly; it also sends the
	 * sequence_end_code if the codec needs it.
	 *
	 * NOTE: There used to be a 5-second wait loop BEFORE this drain
	 * call, waiting for esparser_queued_bufs to reach zero.  That was
	 * a bug (KI-033): for codecs where drain() is what delivers the
	 * last frame(s) and decrements the counter, waiting first is
	 * pointless -- the counter can never reach zero without drain.
	 * The wait loop was removed; drain is called immediately and the
	 * post-drain wait below handles the rest.
	 */
	if (codec_ops->drain)
		codec_ops->drain(sess);

	vdec_dbg_log_event(sess->core, VDEC_EVT_DRAIN_CODEC_DRAINED, 0,
			   atomic_read(&sess->esparser_queued_bufs));
	if (vdec_drain_defer(sess))
		return;
	dev_dbg(sess->core->dev,
		"drain: after codec_drain t=%lldus queued=%d\n",
		ktime_us_delta(ktime_get(), t0),
		atomic_read(&sess->esparser_queued_bufs));

	/*
	 * After drain() sent EOS, the firmware may still be processing
	 * the last frames: decoding them into canvases and firing ISRs
	 * asynchronously.  If we send LAST before those ISRs complete,
	 * the decoded frames arrive in the VB2 done queue AFTER the LAST
	 * sentinel and are silently dropped by userspace.
	 *
	 * Wait for esparser_queued_bufs to reach zero (all frame ISRs fired
	 * and accounted for) before proceeding to send LAST.  In the common
	 * case (frames delivered during drain's EOS poll), the counter is
	 * already zero and this exits immediately.
	 *
	 * KI-163: and bail on an ABORTED session.  amvdec_abort() halts the
	 * firmware before this work item runs -- HEVC_MPSR=0 +
	 * HEVC_ASSIST_MBOX1_MASK=0 for vdec_hevc_ops codecs (HEVC, VP9),
	 * MPSR=0 + CPSR=0 + ASSIST_MBOX1_MASK=0 for vdec_1_ops codecs
	 * (H.264, MPEG1/2, MPEG4/H.263, MJPEG, AVS) -- i.e. BOTH engines are
	 * halted and BOTH have MBOX1 masked, so no ISR can fire on either
	 * path.  esparser_queued_bufs is decremented only by
	 * amvdec_dst_buf_done{,_idx}(), both reached from frame-done ISRs, so
	 * once aborted the counter cannot fall and this wait is not merely
	 * late but structurally unsatisfiable: it burns the full stall time on
	 * every aborted teardown, for every codec whose drain did not force the
	 * counter to zero (plain H.264 has no drain hook at all).
	 */
	if (READ_ONCE(sess->aborted))
		dev_dbg(sess->core->dev,
			"drain: session aborted -- skipping the unsatisfiable post-drain waits\n");

	vdec_drain_wait_queued(sess);

	vdec_dbg_log_event(sess->core, VDEC_EVT_DRAIN_WAIT_QUEUED, 0,
			   atomic_read(&sess->esparser_queued_bufs));
	if (vdec_drain_defer(sess))
		return;
	dev_dbg(sess->core->dev,
		"drain: after queued_wait t=%lldus queued=%d\n",
		ktime_us_delta(ktime_get(), t0),
		atomic_read(&sess->esparser_queued_bufs));

	/* Final inactivity wait for any trailing IRQs from the drain */
	vdec_wait_inactive(sess);

	vdec_dbg_log_event(sess->core, VDEC_EVT_DRAIN_WAIT_INACTIVE, 0, 0);
	dev_dbg(sess->core->dev,
		"drain: after wait_inactive t=%lldus\n",
		ktime_us_delta(ktime_get(), t0));

	/*
	 * Flush any frames deferred during drain (capture buffers were in
	 * userspace when amvdec_dst_buf_done_idx was called).  This is
	 * critical for codecs with reference frame sliding windows (MPEG4):
	 * flush_refs() may defer the last 1-2 frames, and if we send LAST
	 * before they are delivered, ffmpeg stops and the frames are lost.
	 *
	 * Wait for userspace to DQBUF and re-QBUF capture buffers so the
	 * pending frames can be delivered, for as long as it takes: only the
	 * client can end this, by returning a buffer or by stopping a queue.
	 *
	 * KI-163: on an aborted session, run the flush pass ONCE and stop
	 * retrying.  The DELIVERY is kept -- amvdec_flush_pending_frames()
	 * still runs, so any frame whose capture buffer is already back is
	 * still handed to userspace.  Only the RETRY is dropped: the sole
	 * thing that could make a still-deferred frame deliverable is
	 * userspace re-QBUFing a capture buffer, and amvdec_abort() has
	 * already called vb2_queue_error() on both queues, so every
	 * subsequent QBUF fails and the list cannot shrink.  The test sits
	 * AFTER the flush call so exactly one delivery pass always happens.
	 */
	while (!amvdec_flush_pending_frames(sess) &&
	       !READ_ONCE(sess->aborted) &&
	       !READ_ONCE(sess->drain_cancel))
		msleep(5);
	if (vdec_drain_defer(sess))
		return;

	vdec_dbg_log_event(sess->core, VDEC_EVT_DRAIN_FLUSH_PENDING, 0, 0);
	dev_dbg(sess->core->dev,
		"drain: after flush_pending t=%lldus\n",
		ktime_us_delta(ktime_get(), t0));

	/*
	 * Per-codec drain_finalize hook: halts the firmware (ending
	 * the HEVC-engine VIFIFO-search spin on gxl_vp9_mmu / gxl_hevc_mmu
	 * that otherwise runs until STREAMOFF) and closes the
	 * esparser_queued_bufs protocol.  Runs AFTER the waits above so
	 * any late post-EOS ISRs have already fired and delivered frames.
	 * Optional -- NULL preserves the legacy "firmware spins to
	 * STREAMOFF" behavior.  See KI-VDEC-ARCH-001.
	 */
	if (codec_ops->drain_finalize) {
		codec_ops->drain_finalize(sess);
		vdec_dbg_log_event(sess->core, VDEC_EVT_DRAIN_FIRMWARE_HALTED, 0,
				   atomic_read(&sess->esparser_queued_bufs));
		dev_dbg(sess->core->dev,
			"drain: after drain_finalize t=%lldus queued=%d\n",
			ktime_us_delta(ktime_get(), t0),
			atomic_read(&sess->esparser_queued_bufs));

		/* With spares the last picture found there waits its turn. */
		while (READ_ONCE(sess->num_spares) &&
		       !amvdec_flush_pending_frames(sess) &&
		       !READ_ONCE(sess->aborted) &&
		       !READ_ONCE(sess->drain_cancel))
			msleep(5);
		if (vdec_drain_defer(sess))
			return;
	}

	/*
	 * Final check after EVERY drain-path counter closer has run
	 * (wait_event_timeout, flush_pending_frames, drain_finalize).
	 * If the counter is STILL positive here, the input/output
	 * accounting has a real leak for this codec -- worth warning.
	 * Previously this warn fired right after the wait_event_timeout,
	 * which was too early: flush_pending_frames and drain_finalize
	 * still had a chance to deliver or force-close.
	 */
	if (atomic_read(&sess->esparser_queued_bufs) > 0)
		dev_warn(sess->core->dev,
			 "drain: %s, %d frames unaccounted after full drain sequence\n",
			 sess->streamon_out ?
				"post-drain" :
				"output stream stopped",
			 atomic_read(&sess->esparser_queued_bufs));

// MOVED BELOW: 	v4l2_event_queue_fh(&sess->fh, &ev);

	/*
	 * Signal LAST by taking one idle capture buffer and delivering it
	 * as a zero-byte EOS sentinel.  This is the standard V4L2 stateful
	 * decoder EOS mechanism: userspace sees a buffer with LAST flag and
	 * bytesused=0 and stops.
	 *
	 * IMPORTANT: we must not send LAST while decoded frames are still
	 * sitting in the VB2 done queue waiting for userspace to DQBUF them.
	 * If the ready queue is empty it means userspace is still consuming
	 * decoded frames; we must wait for it to recycle at least one buffer
	 * before we can safely use it as the LAST sentinel.  Taking it
	 * immediately via next_buf_last would cause the first re-queued
	 * buffer to be intercepted as LAST before the other done-queue
	 * frames are dequeued, dropping the final frame(s).
	 *
	 * Wait for userspace to DQBUF a frame and recycle a capture buffer
	 * back to the ready queue, for as long as it takes: a paused player
	 * may hold them all.  In practice this loop exits on the first
	 * iteration because userspace is continuously DQBUFing while we are
	 * draining.  A stop of either queue, a start command or the close
	 * ends the wait.  The EOS event goes out after 2 s all the same, for a
	 * client that waits for it before it returns a buffer.
	 *
	 * Look for a start command after seeing a buffer and before taking
	 * it: a buffer queued after the start belongs to the new pictures.
	 *
	 * KI-163: on an aborted session, try ONCE and take the fallback.
	 * The SENTINEL is still sent either way -- if a capture buffer is
	 * already on the ready queue it is delivered as the zero-byte LAST
	 * buffer exactly as before, and if not, the is_draining /
	 * next_buf_last fallback below arms LAST on the next buffer, so
	 * userspace is never left without an end-of-stream marker.  Only the
	 * 2 s of waiting for a recycle is dropped, and for the same reason as
	 * the flush loop above: vb2_queue_error() has already been raised on
	 * the capture queue by amvdec_abort(), so no buffer can come back.
	 * Unreachable when sess->aborted == 0.
	 */
	{
		unsigned long idle_timeout = jiffies + msecs_to_jiffies(2000);

		do {
			bool ready = v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx);

			smp_rmb(); /* pairs with the start command's atomic */
			if (atomic_read(&sess->start_cmds) != starts ||
			    !READ_ONCE(sess->should_stop))
				return;
			last_buf = ready ?
				v4l2_m2m_dst_buf_remove(sess->m2m_ctx) : NULL;
			if (last_buf)
				break;
			if (READ_ONCE(sess->aborted))
				break;
			if (READ_ONCE(sess->drain_cancel)) {
				vdec_drain_defer(sess);
				return;
			}
			if (!eos_sent && time_after(jiffies, idle_timeout)) {
				v4l2_event_queue_fh(&sess->fh, &ev);
				eos_sent = true;
			}
			msleep(5);
		} while (true);
	}

	if (last_buf) {
		last_buf->vb2_buf.planes[0].bytesused = 0;
		atomic_inc(&sess->drain_lasts);
		v4l2_m2m_last_buffer_done(sess->m2m_ctx, last_buf);
	} else {
		/* Aborted: no buffer can come back. */
		sess->m2m_ctx->is_draining = true;
		sess->m2m_ctx->next_buf_last = true;
	}

	/* Send EOS event AFTER LAST buffer to prevent gst teardown race */
	if (!eos_sent)
		v4l2_event_queue_fh(&sess->fh, &ev);

	vdec_dbg_log_event(sess->core, VDEC_EVT_DRAIN_DONE, 0,
			   atomic_read(&sess->esparser_queued_bufs));
	dev_dbg(sess->core->dev,
		"drain: done t=%lldus queued=%d\n",
		ktime_us_delta(ktime_get(), t0),
		atomic_read(&sess->esparser_queued_bufs));
}

static void vdec_engine_off(struct amvdec_session *sess)
{
	struct amvdec_ops *vdec_ops = sess->fmt_out->vdec_ops;
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;

	/*
	 * Quiesce the firmware BEFORE waiting for inactivity.
	 * Without this, vdec_wait_inactive() can loop forever because
	 * the firmware keeps firing IRQs (updating last_irq_jiffies).
	 *
	 * MPSR=0 halts the AMRISC/HEVC processor.
	 * Mailbox mask=0 disables the interrupt that triggers vdec_isr.
	 *
	 * vdec_ops->stop() will also write these but additionally
	 * handles power gating, isolation, and memory power-down.
	 */
	if (vdec_ops == &vdec_hevc_ops) {
		amvdec_write_dos(sess->core, HEVC_MPSR, 0);
		amvdec_write_dos(sess->core, HEVC_ASSIST_MBOX1_MASK, 0);
	} else {
		amvdec_write_dos(sess->core, MPSR, 0);
		amvdec_write_dos(sess->core, CPSR, 0);
		amvdec_write_dos(sess->core, ASSIST_MBOX1_MASK, 0);
	}

	vdec_wait_inactive(sess);
	if (codec_ops->drain)
		codec_ops->drain(sess);
	/*
	 * On VDEC_1 vdec_ops->stop() does this, once the engines are off the
	 * memory that it frees. On HEVC that would be too late: the codec's
	 * works may write to the core, and its power may be off by then.
	 */
	if (codec_ops->stop && vdec_ops == &vdec_hevc_ops)
		codec_ops->stop(sess);

	vdec_ops->stop(sess);
	clk_disable_unprepare(sess->core->dos_clk);
	clk_disable_unprepare(sess->core->dos_parser_clk);
}

static void vdec_poweroff(struct amvdec_session *sess)
{
	sess->should_stop = 1;
	vdec_engine_off(sess);
}

static void
vdec_queue_recycle(struct amvdec_session *sess, struct vb2_buffer *vb)
{
	struct amvdec_buffer *new_buf;

	new_buf = kmalloc(sizeof(*new_buf), GFP_KERNEL);
	if (!new_buf)
		return;
	new_buf->vb = vb;

	mutex_lock(&sess->bufs_recycle_lock);
	list_add_tail(&new_buf->list, &sess->bufs_recycle);
	mutex_unlock(&sess->bufs_recycle_lock);

	/* Wake recycle thread immediately to minimize canvas starvation */
	wake_up(&sess->recycle_wq);
}

/*
 * Apply one source buffer's per-request V4L2 stateless controls.  In the
 * Request API each src buffer carries its own controls on its media_request;
 * setup applies them to the shared handler, complete releases POLLPRI on the
 * request fd so userspace can recycle it (pattern from cedrus_dec.c:105 --
 * request_complete is "ctrls consumed", not "decode done").  Done per src
 * buffer in feed order so a contiguous burst still honors each picture's own
 * controls (sequence / picture / quantisation / ref ts).
 */
static void vdec_stateless_apply_request(struct amvdec_session *sess,
					 struct vb2_v4l2_buffer *src_buf)
{
	struct media_request *src_req = src_buf->vb2_buf.req_obj.req;

	/*
	 * Apply the per-request controls before the decode.  Do NOT complete the
	 * request here: v4l2_ctrl_request_complete fires POLLPRI, and if it runs
	 * before esparser_queue marks the src OUTPUT buffer done, userspace's
	 * MEDIA_REQUEST_IOC_REINIT races it and gets -EBUSY -> the feed stalls
	 * (HW-confirmed root cause of the non-zero-copy ~6-frame stall, 2026-06-24:
	 * firmware idle at PC 0x0030, SCRATCH_9 post unacked, two OUTPUT requests
	 * stuck QUEUED).  The caller completes the request AFTER esparser_queue, so
	 * POLLPRI fires only once the src buffer is genuinely done (cedrus-style
	 * buf_done<->complete coupling).
	 */
	if (src_req)
		v4l2_ctrl_request_setup(src_req, &sess->ctrl_handler);
}

/*
 * Deferred poweron for the stateless path: allocate the VIFIFO and run the
 * full vdec_1_start sequence ONCE, when the first request arrives (so canvases
 * can be programmed before MPSR=1, matching stateful timing).  Subsequent
 * device_run calls feed the already-running firmware -- never re-enter here.
 * Returns 0 if the engine is running, <0 on failure.
 */
static void vdec_m2m_finish_job(struct amvdec_session *sess)
{
	struct vb2_queue *src_vq = v4l2_m2m_get_src_vq(sess->m2m_ctx);

	if (src_vq->subsystem_flags & VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF)
		v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);
	else
		v4l2_m2m_job_finish(sess->m2m_dev, sess->m2m_ctx);
}

static int vdec_stateless_poweron(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	int ret;

	if (sess->status != STATUS_STOPPED)
		return 0;

	sess->vififo_size = SIZE_VIFIFO;
	sess->vififo_vaddr = dma_alloc_coherent(core->dev, sess->vififo_size,
						&sess->vififo_paddr, GFP_KERNEL);
	if (!sess->vififo_vaddr) {
		dev_err(core->dev, "Failed to alloc VIFIFO\n");
		return -ENOMEM;
	}

	ret = vdec_poweron(sess);
	if (ret) {
		dma_free_coherent(core->dev, sess->vififo_size,
				  sess->vififo_vaddr, sess->vififo_paddr);
		return ret;
	}

	sess->status = STATUS_RUNNING;
	core->cur_sess = sess;
	sess->stateless_frames_fed = 0;
	sess->stateless_frames_done = 0;
	return 0;
}

static const void *vdec_stateless_ctrl(struct amvdec_session *sess, u32 id)
{
	return v4l2_ctrl_find(&sess->ctrl_handler, id)->p_cur.p;
}

/* first_mb_in_slice counts pairs in an MBAFF picture, and the field's own MBs */
static bool vdec_h264_slice_ok(struct amvdec_session *sess, u32 payload,
			       u32 *width, u32 *height)
{
	const struct v4l2_ctrl_h264_sps *sps =
		vdec_stateless_ctrl(sess, V4L2_CID_STATELESS_H264_SPS);
	const struct v4l2_ctrl_h264_decode_params *dec =
		vdec_stateless_ctrl(sess, V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	const struct v4l2_ctrl_h264_slice_params *sp =
		vdec_stateless_ctrl(sess, V4L2_CID_STATELESS_H264_SLICE_PARAMS);
	bool frame_mbs = sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY;
	u32 mb_w = sps->pic_width_in_mbs_minus1 + 1;
	u32 mb_h = (sps->pic_height_in_map_units_minus1 + 1) *
		   (frame_mbs ? 1 : 2);
	bool halved = !frame_mbs &&
		      ((dec->flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC) ||
		       (sps->flags &
			V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD));

	*width = mb_w * 16;
	*height = mb_h * 16;
	return sp->first_mb_in_slice < (mb_w * mb_h) >> halved &&
	       sp->header_bit_size / 8 < payload;
}

static bool vdec_hevc_tiles_ok(const struct v4l2_ctrl_hevc_pps *pps,
			       u32 ctb_w, u32 ctb_h)
{
	u32 cols = pps->num_tile_columns_minus1 + 1;
	u32 rows = pps->num_tile_rows_minus1 + 1;
	u32 i, w = 0, h = 0;

	if (!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED))
		return true;
	if (cols > ARRAY_SIZE(pps->column_width_minus1) || cols > ctb_w ||
	    rows > ARRAY_SIZE(pps->row_height_minus1) || rows > ctb_h)
		return false;
	if (pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING)
		return true;
	for (i = 0; i < cols - 1; i++)
		w += pps->column_width_minus1[i] + 1;
	for (i = 0; i < rows - 1; i++)
		h += pps->row_height_minus1[i] + 1;
	return w < ctb_w && h < ctb_h;
}

static bool vdec_hevc_slice_ok(struct amvdec_session *sess, u32 payload,
			       u32 *width, u32 *height)
{
	const struct v4l2_ctrl_hevc_sps *sps =
		vdec_stateless_ctrl(sess, V4L2_CID_STATELESS_HEVC_SPS);
	const struct v4l2_ctrl_hevc_pps *pps =
		vdec_stateless_ctrl(sess, V4L2_CID_STATELESS_HEVC_PPS);
	const struct v4l2_ctrl_hevc_slice_params *sp =
		vdec_stateless_ctrl(sess, V4L2_CID_STATELESS_HEVC_SLICE_PARAMS);
	u32 ctb_log2 = sps->log2_min_luma_coding_block_size_minus3 + 3 +
		       sps->log2_diff_max_min_luma_coding_block_size;
	u32 ctb_w, ctb_h;

	*width = sps->pic_width_in_luma_samples;
	*height = sps->pic_height_in_luma_samples;
	if (ctb_log2 < 4 || ctb_log2 > 6)
		return false;
	ctb_w = DIV_ROUND_UP(*width, 1U << ctb_log2);
	ctb_h = DIV_ROUND_UP(*height, 1U << ctb_log2);

	/* the firmware takes the header's length as 16 bits of bits */
	return sp->slice_segment_addr < ctb_w * ctb_h &&
	       sp->data_byte_offset < min_t(u32, payload, SZ_64K / 8) &&
	       vdec_hevc_tiles_ok(pps, ctb_w, ctb_h);
}

static bool vdec_vp9_frame_ok(struct amvdec_session *sess, u32 payload,
			      u32 *width, u32 *height)
{
	const struct v4l2_ctrl_vp9_frame *f =
		vdec_stateless_ctrl(sess, V4L2_CID_STATELESS_VP9_FRAME);

	*width = f->frame_width_minus_1 + 1;
	*height = f->frame_height_minus_1 + 1;
	return (u32)f->uncompressed_header_size + f->compressed_header_size <=
		       payload &&
	       f->tile_cols_log2 <= 6 && f->tile_rows_log2 <= 2;
}

static bool vdec_mpeg2_picture_ok(struct amvdec_session *sess,
				  u32 *width, u32 *height)
{
	const struct v4l2_ctrl_mpeg2_sequence *seq =
		vdec_stateless_ctrl(sess, V4L2_CID_STATELESS_MPEG2_SEQUENCE);

	/* 0: the client leaves the size to the format */
	*width = seq->horizontal_size ?: sess->width;
	*height = seq->vertical_size ?: sess->height;
	return true;
}

/*
 * Whether a request asks only for what its buffers hold.  The firmware does
 * what the driver tells it and there is no IOMMU, so this is the one place
 * where a client's numbers are held against memory: the size of the picture,
 * the block at which a slice starts, and the lengths of the headers.  The
 * controls are checked one by one when they are set, but then neither the
 * other controls nor the buffers are known.
 */
static bool vdec_stateless_request_ok(struct amvdec_session *sess,
				      struct vb2_buffer *src,
				      struct vb2_buffer *dst)
{
	const struct amvdec_format *fmt = sess->fmt_out;
	u32 payload = vb2_get_plane_payload(src, 0);
	u32 width = 0, height = 0, buf_w, buf_h;
	bool ok, parser = false;

	switch (fmt->pixfmt) {
	case V4L2_PIX_FMT_H264_SLICE:
		ok = vdec_h264_slice_ok(sess, payload, &width, &height);
		parser = true;
		break;
	case V4L2_PIX_FMT_HEVC_SLICE:
		ok = vdec_hevc_slice_ok(sess, payload, &width, &height);
		parser = true;
		break;
	case V4L2_PIX_FMT_VP9_FRAME:
		ok = vdec_vp9_frame_ok(sess, payload, &width, &height);
		break;
	case V4L2_PIX_FMT_MPEG1_SLICE:
	case V4L2_PIX_FMT_MPEG2_SLICE:
		ok = vdec_mpeg2_picture_ok(sess, &width, &height);
		break;
	default:
		return true;
	}

	/* the parser's search pattern goes behind the slice, which it would cut */
	if (parser && vb2_plane_size(src, 0) <
		      max(payload, ESPARSER_MIN_PACKET_SIZE) +
		      ESPARSER_SEARCH_PATTERN_LEN)
		ok = false;
	/* an import that the CPU can not see: nothing could be written to it */
	if (!payload || !vb2_plane_vaddr(src, 0))
		ok = false;
	if (width > fmt->max_width || height > fmt->max_height)
		ok = false;

	/* codec_vp9_lc_luma_size() places the chroma of a small frame so */
	width = max(width, fmt->min_width);
	height = max(height, fmt->min_height);

	spin_lock(&sess->size_lock);
	buf_w = amvdec_buf_width(sess);
	buf_h = amvdec_buf_height(sess);
	/* on VDEC_1 the canvases have the size of the format */
	if (fmt->vdec_ops == &vdec_1_ops &&
	    (ALIGN(width, 64) > buf_w || ALIGN(height, 32) > buf_h ||
	     !vdec_cap_room_fits(sess, &sess->cap_room[dst->index],
				 buf_w, buf_h)))
		ok = false;
	if (!sess->cap_room[dst->index].known ||
	    !vdec_cap_room_fits(sess, &sess->cap_room[dst->index],
				width, height))
		ok = false;
	spin_unlock(&sess->size_lock);

	if (!ok)
		dev_warn_ratelimited(sess->core->dev,
				     "stateless: request refused: picture %ux%u, format %ux%u, %u bytes of input\n",
				     width, height, buf_w, buf_h, payload);
	return ok;
}

/*
 * A request was not decoded.  Its picture is an error, but it may have more
 * slices to come: the buffer waits for the last of them, or they would each
 * take one of the pictures that follow.
 */
static void vdec_stateless_drop(struct amvdec_session *sess, bool more)
{
	struct vb2_v4l2_buffer *dst_buf;

	if (more) {
		dst_buf = v4l2_m2m_next_dst_buf(sess->m2m_ctx);
		if (dst_buf) {
			amvdec_lose_picture(sess, dst_buf);
			dst_buf->is_held = true;
		}
		return;
	}
	dst_buf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx);
	if (dst_buf) {
		dst_buf->is_held = false;
		dst_buf->field = V4L2_FIELD_NONE;
		dst_buf->sequence = sess->sequence_cap++;
		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
	}
	sess->pic_lost = false;
	sess->pic_stuck = false;
}

/*
 * Single-request stateless feed (H.264, HEVC, VP9, MPEG-2).
 * Feeds exactly one (src,dst) per device_run + pushes the codec's per-frame
 * eos_sequence as the VIFIFO-commit + decode-trigger.  The ISR calls
 * v4l2_m2m_job_finish when the firmware completes.  This is the unchanged
 * legacy cadence -- MPEG2_SLICE uses the contiguous path below instead.
 */
static void vdec_stateless_feed_one(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	int i, fw_idx = -1;

	src_buf = v4l2_m2m_next_src_buf(sess->m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(sess->m2m_ctx);
	if (!src_buf || !dst_buf) {
		vdec_m2m_finish_job(sess);
		return;
	}

	vdec_stateless_apply_request(sess, src_buf);

	if (codec_ops->setup_buffers)
		codec_ops->setup_buffers(sess);

	for (i = 0; i < sess->num_dst_bufs; i++)
		if (sess->fw_idx_to_vb2_idx[i] == dst_buf->vb2_buf.index) {
			fw_idx = i;
			break;
		}

	{
		struct media_request *src_req = src_buf->vb2_buf.req_obj.req;
		bool more = src_buf->flags & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		bool held;
		int ret;

		/* a stop runs: input, buffer and request stay queued */
		if (!amvdec_lock_unless_stopping(sess)) {
			vdec_m2m_finish_job(sess);
			return;
		}
		/* the engine is off if vdec_stateless_stuck() came in between */
		if (READ_ONCE(sess->aborted) ||
		    sess->status != STATUS_RUNNING) {
			mutex_unlock(&sess->lock);
			vdec_m2m_finish_job(sess);
			return;
		}
		/* also when it fails, the client looks for the picture by it */
		v4l2_m2m_buf_copy_metadata(src_buf, dst_buf);

		sess->src_req_held = false;
		sess->stateless_fed_jiffies = get_jiffies_64();
		sess->stateless_moved_jiffies = sess->stateless_fed_jiffies;
		mod_delayed_work(system_percpu_wq, &sess->stateless_stuck_work,
				 msecs_to_jiffies(STATELESS_LOOK_MS));
		/*
		 * A new engine knows nothing of the slices before: it would
		 * wait at each that is left, and clients give up after a
		 * second.  The buffer is held as long as it is the same
		 * picture; a client that queues it again, after a seek, ends
		 * that.
		 */
		if (!dst_buf->is_held)
			sess->pic_stuck = false;
		if (sess->pic_stuck)
			ret = -EIO;
		else if (!vdec_stateless_request_ok(sess, &src_buf->vb2_buf,
						    &dst_buf->vb2_buf))
			ret = -EINVAL;
		else if (sess->frame_based && codec_ops->frame_queue)
			ret = codec_ops->frame_queue(sess, src_buf);
		else
			ret = esparser_queue(sess, src_buf);

		/* refused before it was taken from the queue */
		if (ret < 0 && v4l2_m2m_next_src_buf(sess->m2m_ctx) == src_buf) {
			v4l2_m2m_src_buf_remove_by_buf(sess->m2m_ctx, src_buf);
			v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
		}
		held = sess->src_req_held;
		sess->src_req_held = false;
		mutex_unlock(&sess->lock);

		/* the picture before the request: a client polls the request */
		if (ret < 0)
			vdec_stateless_drop(sess, more);

		/*
		 * Complete the request AFTER the src buf_done in esparser_queue (see
		 * vdec_stateless_apply_request) -- POLLPRI must not precede buf_done.
		 * H264_SLICE: the LC ISR completes the source buffer and its request
		 * at the last slice's DONE, after the capture buffer, because a
		 * client polls the request and then dequeues the capture buffer
		 * non-blocking.
		 *
		 */
		if (src_req && !held)
			v4l2_ctrl_request_complete(src_req, &sess->ctrl_handler);

		if (ret < 0) {
			vdec_m2m_finish_job(sess);
			return;
		}
	}

	if (codec_ops->eos_sequence) {
		u32 eos_len;
		const u8 *eos_data = codec_ops->eos_sequence(&eos_len);

		esparser_queue_eos(core, eos_data, eos_len);
	}

	sess->stateless_frames_fed++;

	if (codec_ops->set_dst_buf)
		codec_ops->set_dst_buf(sess, fw_idx);

	/* ISR calls v4l2_m2m_job_finish when firmware completes */
}

static void vdec_reset_timestamps(struct amvdec_session *sess);

/*
 * Whether the engine got on since the last time it did.  It is on, with a
 * request.  MBY_MBX stays 0 in MPEG-2, where the input alone tells.
 */
static bool vdec_stateless_moved(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	u32 read, block;

	if (sess->fmt_out->vdec_ops == &vdec_hevc_ops) {
		read = amvdec_read_dos(core, HEVC_SHIFT_BYTE_COUNT);
		block = amvdec_read_dos(core, HEVC_PARSER_LCU_START);
		if (read == sess->stateless_read &&
		    block == sess->stateless_block)
			return false;
	} else {
		read = amvdec_read_dos(core, VLD_MEM_VIFIFO_RP);
		block = amvdec_read_dos(core, MBY_MBX);
		block = (block & 0xff) * DIV_ROUND_UP(sess->width, 16) +
			((block >> 8) & 0xff);
		if (abs_diff(read, sess->stateless_read) < STATELESS_MIN_READ &&
		    abs_diff(block, sess->stateless_block) < STATELESS_MIN_BLOCKS)
			return false;
	}

	sess->stateless_read = read;
	sess->stateless_block = block;
	return true;
}

/*
 * The engine has had a request for too long: a damaged slice can leave it
 * waiting for ever.  Give the picture back as an error and turn the engine off.
 * The next request starts it again, without what the codec keeps from picture
 * to picture, so the pictures that need this may be wrong until an intra one.
 */
static void vdec_stateless_stuck(struct work_struct *work)
{
	struct amvdec_session *sess =
		container_of(to_delayed_work(work), struct amvdec_session,
			     stateless_stuck_work);
	struct amvdec_core *core = sess->core;
	struct vb2_v4l2_buffer *src;
	u32 mask_reg = sess->fmt_out->vdec_ops == &vdec_hevc_ops ?
		       HEVC_ASSIST_MBOX1_MASK : ASSIST_MBOX1_MASK;
	u64 now;
	bool more;

	if (!amvdec_lock_unless_stopping(sess))
		return;

	if (READ_ONCE(sess->aborted) || sess->status != STATUS_RUNNING ||
	    !READ_ONCE(sess->held_src))
		goto unlock;

	now = get_jiffies_64();
	if (vdec_stateless_moved(sess))
		sess->stateless_moved_jiffies = now;
	if (time_before64(now, sess->stateless_fed_jiffies +
			       msecs_to_jiffies(STATELESS_STUCK_MS)) &&
	    time_before64(now, sess->stateless_moved_jiffies +
			       msecs_to_jiffies(STATELESS_STILL_MS))) {
		mod_delayed_work(system_percpu_wq, &sess->stateless_stuck_work,
				 msecs_to_jiffies(STATELESS_LOOK_MS));
		goto unlock;
	}

	/* as a stop: the interrupt thread gives up, and no job starts */
	WRITE_ONCE(sess->stopping, true);
	amvdec_write_dos(core, mask_reg, 0);
	synchronize_irq(core->irq);

	src = xchg(&sess->held_src, NULL);
	if (!src) {
		/* it was faster: the picture is out and the engine is free */
		amvdec_write_dos(core, mask_reg, 1);
		WRITE_ONCE(sess->stopping, false);
		v4l2_m2m_try_schedule(sess->m2m_ctx);
		goto unlock;
	}
	more = src->flags & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
	timer_delete_sync(&sess->decode_watchdog);

	dev_warn_ratelimited(core->dev,
			     "stateless: no end of a picture after %llums, engine restarted\n",
			     jiffies64_to_msecs(now - sess->stateless_fed_jiffies));

	vdec_engine_off(sess);
	flush_delayed_work(&core->vdec1_poweroff_work);
	amvdec_free_canvases(sess);
	dma_free_coherent(core->dev, sess->vififo_size,
			  sess->vififo_vaddr, sess->vififo_paddr);
	sess->vififo_vaddr = NULL;
	vdec_reset_timestamps(sess);
	kfree(sess->priv);
	sess->priv = NULL;
	sess->last_offset = 0;
	sess->wrap_count = 0;
	sess->es_written_bytes = 0;
	atomic_set(&sess->esparser_queued_bufs, 0);
	/* vdec_stateless_poweron() starts it; the session keeps the engine */
	sess->status = STATUS_STOPPED;
	WRITE_ONCE(sess->stopping, false);

	sess->pic_stuck = more;
	vdec_stateless_drop(sess, more);
	amvdec_complete_src_req(sess, src, VB2_BUF_STATE_ERROR);
	vdec_m2m_finish_job(sess);
unlock:
	mutex_unlock(&sess->lock);
}

/*
 * The engine did not start, e.g. because an encoder holds it.  A stateless
 * client sees that at its first picture: give both buffers and the request back
 * with an error and fail the queues, as amvdec_abort() does.  Not through it:
 * the engine is off and must not be written to.
 */
static void vdec_stateless_start_failed(struct amvdec_session *sess)
{
	struct vb2_v4l2_buffer *dst_buf;

	/* a stop runs: input, buffer and request stay queued */
	if (amvdec_lock_unless_stopping(sess)) {
		if (!READ_ONCE(sess->aborted)) {
			WRITE_ONCE(sess->aborted, 1);
			dst_buf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx);
			if (dst_buf)
				v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
			amvdec_complete_src_req(sess,
						v4l2_m2m_src_buf_remove(sess->m2m_ctx),
						VB2_BUF_STATE_ERROR);
			vb2_queue_error(&sess->m2m_ctx->cap_q_ctx.q);
			vb2_queue_error(&sess->m2m_ctx->out_q_ctx.q);
		}
		mutex_unlock(&sess->lock);
	}
	vdec_m2m_finish_job(sess);
}

/*
 * The stateless m2m job body.  Runs from sess->stateless_run_work, never from
 * device_run directly: both feed paths take sess->lock (the feed must exclude
 * the stop drain of the src queue), and sess->lock is the vb2 q->lock, which
 * v4l2_m2m_ctx_init() also makes m2m_ctx->q_lock -- the lock the V4L2 core
 * holds across QBUF / STREAMON.  v4l2_m2m_qbuf() -> v4l2_m2m_try_schedule()
 * calls device_run synchronously in that ioctl when the context becomes
 * ready (a CAPTURE re-QBUF while no job is running), so a feed run from
 * device_run took sess->lock a second time in the same task and hung
 * (hung_task: dec0:0:mpeg2vid blocked in vdec_m2m_device_run ->
 * mutex_lock, "likely owned by" itself; the esparser_queue_all_src worker
 * then queued behind it).  The work item runs without the caller's lock,
 * like the stateful path's esparser_queue_work.
 */
static void vdec_stateless_run(struct work_struct *work)
{
	struct amvdec_session *sess =
		container_of(work, struct amvdec_session, stateless_run_work);

	/*
	 * No next job until this is over: see vdec_m2m_job_ready().  After an
	 * abort the engine is halted, and no interrupt gives back the request
	 * it had: a client that polls it would wait until it stops the queue.
	 */
	if (READ_ONCE(sess->stopping) || READ_ONCE(sess->aborted)) {
		if (!READ_ONCE(sess->stopping))
			amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
		vdec_m2m_finish_job(sess);
		return;
	}

	/* Deferred poweron once; subsequent runs feed the running firmware. */
	if (vdec_stateless_poweron(sess) < 0) {
		vdec_stateless_start_failed(sess);
		return;
	}

	/* the picture before this one is done */
	amvdec_clock_point(sess->core);
	vdec_stateless_feed_one(sess);
}

static void vdec_m2m_device_run(void *priv)
{
	struct amvdec_session *sess = priv;

	if (sess->fmt_out && sess->fmt_out->pixfmt != V4L2_PIX_FMT_MJPEG)
		twod_decoder_report_job(sess->core->twod_dec_reg);

	if (!amvdec_is_stateless(sess)) {
		schedule_work(&sess->esparser_queue_work);
		return;
	}

	/* May be called with sess->lock held: see vdec_stateless_run(). */
	schedule_work(&sess->stateless_run_work);
}

static void vdec_m2m_job_abort(void *priv)
{
	struct amvdec_session *sess = priv;

	vdec_m2m_finish_job(sess);
}

/*
 * No stateless job in a stop, before the next start or after an unbind.  Its run
 * would end it at once and the m2m core would start the next one, without a
 * pause.  The end of the QBUF or STREAMON that starts the session again asks
 * once more.  Called with the m2m core's spinlock held and interrupts off.
 */
static int vdec_m2m_job_ready(void *priv)
{
	struct amvdec_session *sess = priv;

	return !amvdec_is_stateless(sess) ||
	       (!READ_ONCE(sess->stopping) && !READ_ONCE(sess->aborted) &&
		!READ_ONCE(sess->core->unbound));
}

static const struct v4l2_m2m_ops vdec_m2m_ops = {
	.device_run = vdec_m2m_device_run,
	.job_ready = vdec_m2m_job_ready,
	.job_abort = vdec_m2m_job_abort,
};

/* V4L2_CID_MIN_BUFFERS_FOR_CAPTURE before the stream has told anything */
static u32 vdec_min_capture(const struct amvdec_format *fmt_out)
{
	return fmt_out->reported_min_capture ?: fmt_out->slots_min_capture ?:
	       fmt_out->prehdr_min_capture ?: 1;
}

static void process_num_buffers(struct vb2_queue *q,
				struct amvdec_session *sess,
				unsigned int *num_buffers,
				bool is_reqbufs)
{
	const struct amvdec_format *fmt_out = sess->fmt_out;
	unsigned int q_num_bufs = vb2_get_num_buffers(q);
	unsigned int buffers_total = q_num_bufs + *num_buffers;
	u32 min_buf_capture = sess->ctrl_min_buf_capture ?
		v4l2_ctrl_g_ctrl(sess->ctrl_min_buf_capture) : 1;
	u32 min_buffers = fmt_out->min_buffers;
	u32 max_buffers = fmt_out->max_buffers;

	if (fmt_out->tight_buffers &&
	    (u64)sess->width * sess->height > sess->core->vp9_sg_cma_full_pixels) {
		min_buffers = fmt_out->tight_buffers;
		max_buffers = fmt_out->tight_buffers;
	}

	/* allocate one for each slot; the control is what a start waits for */
	if (fmt_out->slots_min_capture)
		min_buf_capture = V4L2_TYPE_IS_OUTPUT(q->type) ? 1 : min_buffers;

	if (q_num_bufs + *num_buffers < min_buf_capture)
		*num_buffers = min_buf_capture - q_num_bufs;
	if (is_reqbufs && buffers_total < min_buffers)
		*num_buffers = min_buffers - q_num_bufs;
	if (buffers_total > max_buffers)
		*num_buffers = max_buffers - q_num_bufs;

	/* We need to program the CAPTURE buffer list in registers during
	 * start_streaming, and the firmwares are free to choose any of the
	 * programmed slots to write frames to.
	 * For stateless, userspace manages buffer flow directly.
	 */
	if (sess->max_alloc_buf_count > 0 &&
	    q_num_bufs + *num_buffers > sess->max_alloc_buf_count)
		*num_buffers = sess->max_alloc_buf_count - q_num_bufs;

	sess->num_dst_bufs = q_num_bufs + *num_buffers;
	if (!amvdec_is_stateless(sess)) {
		/*
		 * min_queued_buffers gates WHEN vb2 calls the driver's
		 * start_streaming() -- i.e. when the codec resume() runs, which
		 * programs the CAPTURE canvases and kicks the firmware out of its
		 * post-SOURCE_CHANGE wait.  It must be satisfiable by BOTH client
		 * models:
		 *   - MMAP (gst / v4l2dec): QBUFs every CAPTURE buffer BEFORE
		 *     STREAMON, so any threshold <= num_dst_bufs fires start with
		 *     all buffers queued -- behaviour unchanged.
		 *   - Surface (Android CCodec / v4l2_codec2): the V4L2Decoder
		 *     STREAMONs CAPTURE with ZERO buffers queued (it streams on
		 *     immediately after REQBUFS, then QBUFs Surface graphic blocks
		 *     incrementally), and the Surface producer's maxDequeueCount is
		 *     BELOW num_dst_bufs -- so it can never reach num_dst_bufs
		 *     queued.  Requiring num_dst_bufs here made vb2 defer
		 *     start_streaming forever: resume() never fired, the firmware
		 *     sat idle at STATUS_NEEDS_RESUME with canvas_num=0 and
		 *     AV_SCRATCH_0=CMD_SRC_CHANGE, 0 frames (board-measured on
		 *     an S905D3 board, 2026-07-18).
		 * Gate on the firmware's actual DPB requirement instead
		 * (min_buf_capture == dpb_size, set by the SOURCE_CHANGE).  The
		 * surface path can always supply that many, and codec resume()
		 * programs the ANC canvas for exactly the buffers that exist at
		 * start so no unprogrammed slot is ever referenced (H.264 clamps
		 * the firmware DPB to the canvased count; VP9's ref-DPB is
		 * driver-side over the same table).
		 *
		 * Relax ONLY after amvdec_src_change() has armed the DPB
		 * (status NEEDS_RESUME, control set to dpb_size).  Before
		 * SOURCE_CHANGE the control is still 1 -- and this function
		 * also runs for the OUTPUT queue, whose start_streaming is
		 * where a DYN codec powerons the engine and arms esparser.
		 * A gate of 1 there powers the parser up on the placeholder
		 * format with an undersized workspace: the firmware loads,
		 * fetches nothing, and the session dies at STATUS_INIT
		 * (status=0 teardown, no 'Res. changed' line -- board-
		 * measured 0949fec8f806f on aml-s905x-cc, 2026-09-26).  The
		 * pre-src_change max() kept the start deferred and that was
		 * load-bearing by accident; keep it until the real format is
		 * known.  Post-DRC the CAPTURE queue gets the DPB gate (12
		 * queued >= 8 fires resume through the NEEDS_RESUME branch);
		 * the OUTPUT queue keeps max(16,..) -- c2 never re-STREAMONs
		 * it across the DRC, so that gate cannot strand the resume.
		 */
		if (fmt_out->slots_min_capture &&
		    q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			/* a client may hold the others over a seek */
			q->min_queued_buffers = fmt_out->slots_min_capture;
		else if ((sess->status == STATUS_NEEDS_RESUME ||
			  min_buf_capture > 1) &&
		    q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			q->min_queued_buffers = min_buf_capture;
		else
			q->min_queued_buffers = max(min_buffers,
						    min_buf_capture);
	}
}

/*
 * The least that a luma plane of the CAPTURE buffers must have.
 *
 * The driver's own buffers are rounded up to 64 KiB.  An import need not be:
 * the engine writes the coded picture and vdec_cap_room_fits() asks for that
 * much memory at QBUF.  vb2 compares the length that the client declares, and
 * a client that declares what QUERYBUF told it (codec2) can not import a
 * dma-buf below 64 KiB if that is the rounded size: 128x128 in NV12 is 24 KiB.
 *
 * Only for the formats with chroma in a plane of its own.  In a single plane
 * the HEVC engine's chroma starts at the rounded size.  The stateless codecs
 * keep the rounded size too, as they report it as the payload.
 */
static u32 vdec_cap_luma_min(struct amvdec_session *sess, struct vb2_queue *q)
{
	if (q->memory == VB2_MEMORY_DMABUF && !amvdec_is_stateless(sess) &&
	    (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M ||
	     sess->pixfmt_cap == V4L2_PIX_FMT_NV21M))
		return ALIGN(amvdec_buf_width(sess), 64) *
		       ALIGN(amvdec_buf_height(sess), 32);

	return amvdec_get_output_size(sess);
}

static int vdec_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct amvdec_session *sess = vb2_get_drv_priv(q);
	u32 output_size = vdec_cap_luma_min(sess, q);
	unsigned int i;

	/* nothing is known of new buffers before their first QBUF */
	if (!V4L2_TYPE_IS_OUTPUT(q->type)) {
		spin_lock(&sess->size_lock);
		for (i = vb2_get_num_buffers(q);
		     i < ARRAY_SIZE(sess->cap_room); i++)
			sess->cap_room[i].known = false;
		spin_unlock(&sess->size_lock);
	}

	if (*num_planes) {
		switch (q->type) {
		case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
			/*
			 * esparser_pad_start_code() pads the packet up to
			 * ESPARSER_MIN_PACKET_SIZE and then writes a further
			 * 512-byte search pattern after it, both inside this
			 * plane.  An externally sized plane (CREATE_BUFS,
			 * USERPTR, imported DMABUF) that cannot hold both is
			 * unusable, so reject it at negotiation time rather
			 * than let the ESPARSER path discover it per-buffer.
			 */
			if (*num_planes != 1 ||
			    sizes[0] < sess->src_buffer_size ||
			    sizes[0] < ESPARSER_MIN_PACKET_SIZE + 512)
				return -EINVAL;
			break;
		case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
			/*
			 * GStreamer adds buffers when the decoder runs low, and
			 * counts on them.  Refused, it copies pictures instead.
			 */
			if (vb2_is_streaming(q) &&
			    sess->fmt_out->codec_ops->slots_fixed &&
			    sess->fmt_out->codec_ops->slots_fixed(sess))
				return -EBUSY;

			switch (sess->pixfmt_cap) {
			case V4L2_PIX_FMT_NV12:
			case V4L2_PIX_FMT_NV21:
				if (*num_planes != 1 ||
				    sizes[0] < output_size +
					       output_size / 2)
					return -EINVAL;
				break;
			case V4L2_PIX_FMT_NV12M:
			case V4L2_PIX_FMT_NV21M:
				if (*num_planes != 2 ||
				    sizes[0] < output_size ||
				    sizes[1] < output_size / 2)
					return -EINVAL;
				break;
			case V4L2_PIX_FMT_YUV420M:
				if (*num_planes != 3 ||
				    sizes[0] < output_size ||
				    sizes[1] < output_size / 4 ||
				    sizes[2] < output_size / 4)
					return -EINVAL;
				break;
			case V4L2_PIX_FMT_MESON_FBC08_SCATTER:
			case V4L2_PIX_FMT_MESON_FBC10_SCATTER: {
				bool is_10bit = sess->pixfmt_cap ==
						V4L2_PIX_FMT_MESON_FBC10_SCATTER;
				u32 fbc_size = amvdec_am21c_size(sess->width,
								 sess->height,
								 is_10bit);

				if (*num_planes != 1 || sizes[0] < fbc_size)
					return -EINVAL;
				break;
			}
			default:
				return -EINVAL;
			}

			process_num_buffers(q, sess, num_buffers, false);
			break;
		}

		return 0;
	}

	switch (q->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		/*
		 * Add 512 bytes for the esparser search start code pattern.
		 * esparser_pad_start_code() appends a 4-byte search marker
		 * (00 00 01 ff) plus up to 512 bytes of padding after the
		 * payload.  If the payload fills the entire buffer,
		 * esparser_pad_start_code() truncates the payload to fit.
		 */
		sizes[0] = max_t(u32, sess->src_buffer_size,
				 (u32)ESPARSER_MIN_PACKET_SIZE) + 512;
		*num_planes = 1;
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		switch (sess->pixfmt_cap) {
		case V4L2_PIX_FMT_NV12:
		case V4L2_PIX_FMT_NV21:
			sizes[0] = output_size + output_size / 2;
			*num_planes = 1;
			break;
		case V4L2_PIX_FMT_NV12M:
		case V4L2_PIX_FMT_NV21M:
			sizes[0] = output_size;
			sizes[1] = output_size / 2;
			*num_planes = 2;
			break;
		case V4L2_PIX_FMT_YUV420M:
			sizes[0] = output_size;
			sizes[1] = output_size / 4;
			sizes[2] = output_size / 4;
			*num_planes = 3;
			break;
		case V4L2_PIX_FMT_MESON_FBC08_SCATTER:
		case V4L2_PIX_FMT_MESON_FBC10_SCATTER: {
			bool is_10bit = sess->pixfmt_cap ==
					V4L2_PIX_FMT_MESON_FBC10_SCATTER;

			sizes[0] = amvdec_am21c_size(sess->width,
						     sess->height,
						     is_10bit);
			*num_planes = 1;
			break;
		}
		default:
			return -EINVAL;
		}

		process_num_buffers(q, sess, num_buffers, true);
		break;
	default:
		return -EINVAL;
	}

	sess->changed_format = 1;
	return 0;
}

static void vdec_reset_bufs_recycle(struct amvdec_session *sess);
static void vdec_reset_pending_frames(struct amvdec_session *sess);

/* Finished pictures that the client has yet to dequeue. */
static unsigned int vdec_pictures_to_collect(struct amvdec_session *sess)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	struct vb2_buffer *vb;
	unsigned int n = 0;
	unsigned long flags;

	spin_lock_irqsave(&q->done_lock, flags);
	list_for_each_entry(vb, &q->done_list, done_entry)
		if (vb->state == VB2_BUF_STATE_DONE &&
		    !(to_vb2_v4l2_buffer(vb)->flags & V4L2_BUF_FLAG_LAST))
			n++;
	spin_unlock_irqrestore(&q->done_lock, flags);

	return n;
}

/*
 * Before an HEVC engine is started over inside a session. Its feed goes on in
 * the codec after it has given back sess->lock, and its interrupt thread uses
 * sess->priv: let both end first. A full stop does the same.
 *
 * sess->lock held, the drain work is over.
 */
static void vdec_hevc_quiesce(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	/* who waits for sess->lock gives up; the input stays queued */
	WRITE_ONCE(sess->stopping, true);

	amvdec_write_dos(core, HEVC_MPSR, 0);
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 0);
	/* the mask is there before the last interrupt is waited for */
	amvdec_read_dos(core, HEVC_ASSIST_MBOX1_MASK);
	vdec_wait_inactive(sess);
	synchronize_irq(core->irq);
	cancel_work_sync(&sess->esparser_queue_work);

	WRITE_ONCE(sess->stopping, false);
}

/*
 * KI-195: start a drained VDEC_1 session over, inside the session.
 *
 * At the end of a stream the H.264 firmware has decoded the last picture but
 * never signals it: it stays at the last macroblock and reads no more input,
 * whatever its run bit says, so restarting it decodes nothing.  Power the
 * engine off and on as a stop and start of the stream would, with the VIFIFO,
 * both queues and the engine claim kept.  The firmware reads the next header;
 * amvdec_src_change() finds the same size with CAPTURE streaming and resumes
 * the codec on the buffers that are queued.
 *
 * The power cycle has to be real.  From G12A up the stop only schedules the
 * VDEC_1 power-off (vdec1_idle_ms), and the power-on right after it cancels
 * it, so the firmware restarts on a warm engine and the resumed pass aborts
 * (SM1: 20 of 20 at vdec1_idle_ms 100, 0 of 20 at 0).  Run the pending
 * power-off now.  On GXL the stop already powers off (KI-180) and nothing is
 * pending; with the HCODEC pin held the domain stays on, and the power-on
 * resets VDEC_1 instead, as at STREAMON.
 *
 * Also for HEVC at a seek (vdec_end_drain()): the stop resets the core, which
 * may be in the middle of a picture.
 *
 * sess->lock held.
 */
static int vdec_restart_drained(struct amvdec_session *sess)
{
	int ret;

	/* It reads the engine and sess->priv; vdec_poweron() arms it again. */
	timer_delete_sync(&sess->decode_watchdog);

	if (vdec_codec_needs_recycle(sess) && sess->recycle_thread) {
		kthread_stop(sess->recycle_thread);
		sess->recycle_thread = NULL;
	}

	if (sess->fmt_out->vdec_ops == &vdec_hevc_ops)
		vdec_hevc_quiesce(sess);
	vdec_engine_off(sess);
	flush_delayed_work(&sess->core->vdec1_poweroff_work);
	amvdec_free_canvases(sess);
	vdec_reset_timestamps(sess);
	vdec_reset_bufs_recycle(sess);
	vdec_reset_pending_frames(sess);
	kfree(sess->priv);
	sess->priv = NULL;

	sess->keyframe_found = 0;
	sess->last_offset = 0;
	sess->wrap_count = 0;
	sess->last_ts_done = 0;
	sess->es_written_bytes = 0;
	sess->es_client_sps = false;
	sess->es_last_pad = 0;
	atomic_set(&sess->esparser_queued_bufs, 0);

	ret = vdec_poweron(sess);
	if (ret) {
		/*
		 * The engine is off: amvdec_abort() would write its registers.
		 * Leave the session stopped, as a failed start does, so the
		 * stop does not power it off a second time.
		 */
		dev_err(sess->core->dev,
			"restart after a drain failed (%d)\n", ret);
		WRITE_ONCE(sess->aborted, 1);
		dma_free_coherent(sess->core->dev, sess->vififo_size,
				  sess->vififo_vaddr, sess->vififo_paddr);
		sess->vififo_vaddr = NULL;
		sess->status = STATUS_STOPPED;
		vb2_queue_error(&sess->m2m_ctx->cap_q_ctx.q);
		vb2_queue_error(&sess->m2m_ctx->out_q_ctx.q);
		return ret;
	}
	/* finished pictures dequeued from now on do not count as new ones */
	sess->dequeued_at_start += vdec_pictures_to_collect(sess);
	/* CAPTURE goes on: the client may hold buffers. No input is in yet. */
	sess->want_spares = true;

	sess->last_irq_jiffies = get_jiffies_64();
	vdec_start_recycle_thread(sess);
	return 0;
}

/* Input an H.264 capture restart keeps to decode again (half the VIFIFO). */
#define H264_RESTART_MAX_INPUT	SZ_8M

/*
 * H.264 capture restart.  A capture-only stop of a running decode halts the
 * firmware mid-picture with its reference pictures in buffers the client
 * has taken back -- Codec2 does this after a flush, when its old buffers
 * started CAPTURE before it handled the source change.  Resuming that
 * firmware stalled it at the picture's last macroblock (MPSR stays 0 on
 * VDEC_1) and could not be correct anyway: the references are gone.
 *
 * Restart the firmware and write back the input it has had since it
 * started, which begins at a picture it decoded with no reference (the
 * session start, or the SPS/PPS replay and IDR after a seek).  It decodes
 * the same pictures into the client's new buffers.  The frames already
 * delivered from that input are decoded again but not delivered (dst_drop),
 * and the timestamps of the rest are still listed at the same VIFIFO
 * offsets.  Input too large to keep is dropped: the decode then starts at
 * the next input, after the SPS/PPS replay.
 */
static int vdec_h264_restart_decode(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct esparser_vififo_copy copy = {};
	/* below 0: a stop threw old pictures away, see vdec_restart_drained() */
	unsigned int drop = max_t(int, 0, sess->dst_dequeued -
					  sess->dequeued_at_start);
	bool replaying = sess->replaying;
	bool eos_fed = sess->eos_fed;
	bool kept;
	int ret;

	/* pictures decoded again after a drain come once more too */
	drop += sess->replay_dropped;
	kept = !esparser_vififo_save(sess, H264_RESTART_MAX_INPUT, &copy);

	/* As vdec_restart_drained() */
	timer_delete_sync(&sess->decode_watchdog);

	if (vdec_codec_needs_recycle(sess) && sess->recycle_thread) {
		kthread_stop(sess->recycle_thread);
		sess->recycle_thread = NULL;
	}

	vdec_engine_off(sess);
	flush_delayed_work(&core->vdec1_poweroff_work);
	amvdec_free_canvases(sess);
	vdec_reset_bufs_recycle(sess);
	vdec_reset_pending_frames(sess);
	kfree(sess->priv);
	sess->priv = NULL;

	sess->keyframe_found = 0;
	sess->last_offset = 0;
	sess->wrap_count = 0;
	sess->es_written_bytes = 0;
	sess->es_client_sps = false;
	sess->es_last_pad = 0;
	if (!kept) {
		/* The pictures in the VIFIFO will not be decoded. */
		vdec_reset_timestamps(sess);
		sess->last_ts_done = 0;
		atomic_set(&sess->esparser_queued_bufs, 0);
	}

	ret = vdec_poweron(sess);
	if (ret) {
		/* As vdec_restart_drained(): the engine is off. */
		dev_err(core->dev, "H.264 capture restart failed (%d)\n", ret);
		if (kept)
			esparser_vififo_restore(sess, &copy, false);
		WRITE_ONCE(sess->aborted, 1);
		dma_free_coherent(core->dev, sess->vififo_size,
				  sess->vififo_vaddr, sess->vififo_paddr);
		sess->vififo_vaddr = NULL;
		sess->status = STATUS_STOPPED;
		vb2_queue_error(&sess->m2m_ctx->cap_q_ctx.q);
		vb2_queue_error(&sess->m2m_ctx->out_q_ctx.q);
		return ret;
	}
	/* a drain that has yet to send LAST may have halted it */
	sess->firmware_halted = 0;

	if (kept) {
		/* The copy starts with the parameter sets the replay would write. */
		sess->ps_replay = false;
		/* before the input: its first pictures may be out at once */
		atomic_set(&sess->dst_drop, drop);
		WRITE_ONCE(sess->replaying, replaying);
		if (esparser_vififo_restore(sess, &copy, true)) {
			dev_err(core->dev,
				"H.264 capture restart: writing back %u bytes of input failed\n",
				copy.len);
			amvdec_abort(sess);
			return -EIO;
		}
		/* with the end sequence, if a stop had sent it */
		sess->eos_fed = eos_fed;
		/* the same input: the frames already out count from its start */
		sess->dequeued_at_start = sess->dst_dequeued - drop;
		dev_info(core->dev,
			 "H.264 capture restart: firmware restarted on the %u bytes of input since its start, %u frames already dequeued\n",
			 copy.len, drop);
	} else {
		dev_info(core->dev,
			 "H.264 capture restart: firmware restarted at the next input\n");
	}

	sess->last_irq_jiffies = get_jiffies_64();
	vdec_start_recycle_thread(sess);
	return 0;
}

/*
 * Resume firmware that drain_finalize halted (sess->firmware_halted), with the
 * restart that matches the session's engine.  HEVC-engine sessions restart
 * unconditionally (the DEC_CMD_START behaviour since KI-VDEC-ARCH-001).  A
 * VDEC_1 session restarts only when there is input to decode (have_input, or
 * OUTPUT buffers already waiting): its H.264 firmware would otherwise park
 * running at the last MB until the client closes (KI-152).
 */
void vdec_resume_halted_firmware(struct amvdec_session *sess, bool have_input)
{
	struct amvdec_es_replay replay;
	bool again;
	int ret;

	/* STOPPED: the engine is off, and a new start resets the flag */
	if (!sess->firmware_halted || sess->status == STATUS_STOPPED)
		return;

	if (sess->fmt_out->vdec_ops == &vdec_hevc_ops) {
		if (!READ_ONCE(sess->frame_idle))
			amvdec_hevc_resume_firmware(sess->core);
	} else if (sess->fmt_out->vdec_ops == &vdec_1_ops) {
		if (!have_input && !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx))
			return;
		again = esparser_replay_save(sess, &replay);
		/* the codec's drain in there has nothing to wait for */
		WRITE_ONCE(sess->drain_cancel, true);
		ret = vdec_restart_drained(sess);
		WRITE_ONCE(sess->drain_cancel, false);
		if (again)
			esparser_replay_start(sess, &replay, !ret);
		if (ret) {
			sess->firmware_halted = 0;
			return;
		}
	} else {
		return;
	}

	dev_dbg(sess->core->dev,
		"restarting firmware after drain_finalize halt\n");
	/* The watchdog did not run while halted: count from now. */
	sess->last_irq_jiffies = get_jiffies_64();
	sess->firmware_halted = 0;
}

/*
 * The firmware runs and waits for no CAPTURE start. In STATUS_INIT it looks
 * for the first header.
 */
static bool vdec_engine_started(struct amvdec_session *sess)
{
	enum amvdec_status status = READ_ONCE(sess->status);

	return status == STATUS_RUNNING || status == STATUS_INIT;
}

/*
 * New input after an OUTPUT stop: the drain asked for before belongs to the
 * old input (dev-decoder.rst: STREAMOFF aborts it, and after LAST a STREAMOFF
 * and STREAMON of OUTPUT start a seek). Carried on it counts the new input as
 * its own and halts the firmware on it. Finished, it has left the firmware
 * halted behind its end sequence.
 *
 * It ends here and not at the stop, so that a client that stops OUTPUT and
 * still collects the last pictures gets them.
 *
 * Either way the VIFIFO holds old input and maybe its end sequence: count the
 * firmware as halted, so that it starts over before new input goes in.
 *
 * HEVC firmware is not halted at the end of a drain, but it starts over too. A
 * drain that is cut off, or that ran with OUTPUT off, leaves old input behind,
 * and the slice that ends the last picture (codec_hevc_resume_after_feed()),
 * which new input would complete to a picture that nobody sent.
 *
 * The drain work may wait for the feed, which waits for sess->lock: it leaves
 * on drain_cancel.
 *
 * If the client has been told of a source change, the decode waits for its
 * answer.  A start now would find the new header with the old CAPTURE buffers
 * still streaming.  So the feed waits too, and the answer starts the firmware
 * over (vdec_resume_after_change()).
 *
 * sess->lock held.
 */
static void vdec_end_drain(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	bool told;

	WRITE_ONCE(sess->drain_cancel, true);
	wake_up(&sess->esparser_queue_done_wq);
	cancel_work_sync(&sess->drain_work);
	WRITE_ONCE(sess->drain_cancel, false);

	/*
	 * The work may have ended the session before it was cancelled, or the
	 * firmware may have reported a new size, which waits for CAPTURE.
	 */
	if (READ_ONCE(sess->aborted) ||
	    (!vdec_engine_started(sess) && !codec_ops->input_drop))
		return;

	/* one that is not reported yet goes with the old input */
	told = codec_ops->input_drop && !codec_ops->input_drop(sess);
	if (READ_ONCE(sess->aborted))
		return;

	sess->should_stop = 0;
	sess->eos_pending = false;
	sess->eos_fed = false;
	atomic_set(&sess->drain_deferred, 0);
	atomic_set(&sess->stop_deferred, 0);

	if (told) {
		sess->seek_owed = true;
		return;
	}

	/* as at a start command, also for a LAST the client has yet to take */
	v4l2_m2m_clear_state(sess->m2m_ctx);
	vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(sess->m2m_ctx));
	sess->drained = false;
	sess->old_lasts = atomic_read(&sess->drain_lasts);

	if (sess->fmt_out->vdec_ops == &vdec_hevc_ops) {
		vdec_restart_drained(sess);
		return;
	}

	/* the new input needs nothing of the old */
	esparser_forget_input(sess);
	/* at once for input queued already: a stop command may come next */
	sess->firmware_halted = 1;
	vdec_resume_halted_firmware(sess, false);
}

static void vdec_start_answer_resume(struct amvdec_session *sess);

/*
 * Is CAPTURE buffer @idx to be given back to the firmware when the client
 * queues it?  Not if the firmware has it as free already: the client had it as
 * the empty LAST buffer, or has held it since before the firmware was started
 * again.  Given back twice, it is decoded into twice, the second time with the
 * client reading it.
 *
 * With spares, or without a slot, the codec's recycle() decides.
 */
static bool vdec_owes_firmware(struct amvdec_session *sess, unsigned int idx)
{
	return READ_ONCE(sess->num_spares) ||
	       amvdec_fw_buf_idx(sess->core, idx) < 0 ||
	       test_bit(idx, sess->pic_out);
}

static void vdec_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct amvdec_session *sess = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_m2m_ctx *m2m_ctx = sess->m2m_ctx;
	bool bound = false;
	bool owed = false;

	/* before the feed counts it as ready, and a picture can go out in it */
	if (vb->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		bound = amvdec_bind_slot(sess, vb);
		owed = vdec_owes_firmware(sess, vb->index);
	}

	v4l2_m2m_buf_queue(m2m_ctx, vbuf);

	if (vb->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		sess->cap_qbufs++;
		if (sess->streamon_cap && READ_ONCE(sess->start_answer)) {
			vdec_start_answer_resume(sess);
			return;
		}
		if (sess->streamon_cap && READ_ONCE(sess->cap_restart_owed)) {
			/* not for the decoder; pairs with amvdec_last_step() */
			smp_mb();
			amvdec_last_step(sess);
			return;
		}
		if (sess->fmt_out->codec_ops->arm_pending)
			sess->fmt_out->codec_ops->arm_pending(sess);
	}

	if (!sess->streamon_out) {
		/* During drain (should_stop=1), STREAMOFF(OUT) has already been
		 * called but drain_work is still running. Allow CAPTURE buffer
		 * recycling so firmware doesn't stall waiting for canvas slots.
		 */
		if (!sess->should_stop ||
		    vb->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			return;
	}

	/* New input after a drain the client resumed: wake a halted VDEC_1. */
	if (vb->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    sess->firmware_halted && !sess->should_stop)
		vdec_resume_halted_firmware(sess, true);

	/* the slot of a buffer bound just now is free already */
	if (sess->streamon_cap && !bound &&
	    vb->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    vdec_codec_needs_recycle(sess)) {
		if (owed) {
			clear_bit(vb->index, sess->pic_out);
			vdec_queue_recycle(sess, vb);
		} else {
			/* a picture may wait for it in pending_frames */
			WRITE_ONCE(sess->flush_kick, true);
			wake_up(&sess->recycle_wq);
		}
	}

	if (!amvdec_is_stateless(sess) && sess->status >= STATUS_INIT)
		schedule_work(&sess->esparser_queue_work);
}

static void vdec_stop_begin(struct amvdec_session *sess);

/*
 * KI-192: a STOP that came before CAPTURE streamed was only recorded; run it
 * now that both queues stream.  Also before the first header: the drain is
 * then the same as for a STOP that comes right after this STREAMON.
 * sess->lock held.
 */
static bool vdec_run_deferred_stop(struct amvdec_session *sess)
{
	if (!atomic_xchg(&sess->stop_deferred, 0) ||
	    !READ_ONCE(sess->should_stop) || READ_ONCE(sess->aborted))
		return false;

	dev_info(sess->core->dev,
		 "drain: running the DEC_CMD_STOP that came before CAPTURE STREAMON\n");
	vdec_stop_begin(sess);
	return true;
}

/*
 * CAPTURE streams again: go on with the drain that was put off meanwhile.  If
 * a stop command came as well, one drain does for both: a second LAST buffer
 * would end the next stream.  sess->lock held.
 */
static void vdec_run_deferred_drain(struct amvdec_session *sess)
{
	bool carried = atomic_xchg(&sess->drain_deferred, 0);

	if (vdec_run_deferred_stop(sess) || !carried)
		return;

	dev_info(sess->core->dev,
		 "drain: resuming the drain deferred until CAPTURE streams\n");
	sess->drain_carried = true;
	schedule_work(&sess->drain_work);
}

/*
 * The client has answered a source change: decode on into the CAPTURE buffers,
 * which fit.  STATUS_NEEDS_RESUME, both queues stream, sess->lock held.
 */
static void vdec_resume_after_change(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	struct amvdec_core *core = sess->core;
	int ret;

	sess->aborted = 0;
	if (atomic_cmpxchg(&sess->resumed, 0, 1))
		return;

	if (sess->seek_owed) {
		/*
		 * A seek came before the answer: the old input goes.  The
		 * header of the new one resumes the codec, or is a source
		 * change of its own.
		 */
		sess->seek_owed = false;
		/*
		 * A stop command may have come for the new input.  The drain
		 * of the old one must not wait for the feed then, which cannot
		 * run before sess->lock is free.
		 */
		WRITE_ONCE(sess->drain_cancel, true);
		ret = vdec_restart_drained(sess);
		WRITE_ONCE(sess->drain_cancel, false);
		if (ret)
			return;
	} else if (sess->h264_restart && sess->firmware_halted &&
	    !atomic_read(&sess->drain_deferred)) {
		/*
		 * The stop came after a finished drain: nothing
		 * of the old input is owed, and its end
		 * sequence would hold up the new one. Go on as
		 * after a start command.
		 */
		sess->h264_restart = false;
		/* a new STOP may have come already */
		sess->should_stop = atomic_read(&sess->stop_deferred);
		sess->eos_pending = false;
		sess->eos_fed = false;
		vdec_resume_halted_firmware(sess, false);
		if (sess->status == STATUS_STOPPED)
			return;
		schedule_work(&sess->esparser_queue_work);
	} else if (sess->h264_restart) {
		/*
		 * The restarted firmware parses the SPS again
		 * and resumes itself (amvdec_src_change fast
		 * resume: CAPTURE now runs, same size).
		 */
		if (vdec_h264_restart_decode(sess))
			return;
	} else {
		codec_ops->resume(sess);
	}
	/*
	 * The watchdog did not run, and the capture-only stop
	 * has deleted it: count from now.
	 */
	sess->last_irq_jiffies = get_jiffies_64();
	WRITE_ONCE(sess->status, STATUS_RUNNING);
	mod_timer(&sess->decode_watchdog,
		  jiffies + WATCHDOG_INTERVAL);
	/*
	 * The VDEC_1 counterpart of the HEVC restart below: a
	 * capture-only stop halted both processors (MPSR and
	 * CPSR 0, MBOX1 masked) and only vdec_1_start() set
	 * MPSR again, so every H.264 decode resumed after one
	 * stalled where it stopped (MPC_E fixed, 4 resets,
	 * abort). Start them again as vdec_1_start() does,
	 * clearing a stale mailbox IRQ before unmasking it.
	 */
	if (sess->fmt_out->vdec_ops == &vdec_1_ops &&
	    !READ_ONCE(sess->aborted) && !sess->firmware_halted &&
	    !amvdec_read_dos(core, MPSR)) {
		dev_dbg(core->dev,
			"restarting VDEC_1 firmware after capture-only stop\n");
		amvdec_write_dos(core, CPSR,
				 sess->vdec1_halted_cpsr);
		amvdec_write_dos(core, MPSR, 1);
		usleep_range(10, 20);
		amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);
		amvdec_write_dos(core, ASSIST_MBOX1_MASK, 1);
	}
	/*
	 * KI-185: a capture-only stop of a RUNNING session
	 * (vdec_stop_streaming) halts the HEVC processor
	 * (HEVC_MPSR=0, MBOX1 masked) to quiesce it, and nothing
	 * restarted it: resume() programmed the next decode into
	 * a halted firmware, which never raised another IRQ.
	 * Restart it now that resume() has programmed the decode
	 * (a stop at NEEDS_RESUME no longer halts it, so
	 * HEVC_MPSR is non-zero there). A firmware halted
	 * by drain_finalize (firmware_halted) stays halted; its
	 * restart is the DEC_CMD_START / new-input path.
	 */
	if (sess->fmt_out->vdec_ops == &vdec_hevc_ops &&
	    !READ_ONCE(sess->aborted) && !sess->firmware_halted &&
	    !READ_ONCE(sess->frame_idle) &&
	    !amvdec_read_dos(core, HEVC_MPSR)) {
		dev_dbg(core->dev,
			"restarting HEVC firmware after capture-only stop\n");
		amvdec_hevc_restart_firmware(core);
	}
	/*
	 * A capture-only DRC stop (vdec_stop_streaming)
	 * stopped the recycle thread; restart it so
	 * decoded buffers make their way back.
	 */
	vdec_start_recycle_thread(sess);
	/*
	 * KI-191: a drain that stopped at this source change
	 * (vdec_drain_defer) carries on now that the decode
	 * runs again. The barrier orders the STATUS_RUNNING
	 * store above before the flag is read.
	 */
	smp_mb();
	vdec_run_deferred_drain(sess);
	/* the stop may have turned the feed away, with its end sequence too */
	if (!amvdec_is_stateless(sess))
		schedule_work(&sess->esparser_queue_work);
}

/*
 * DEC_CMD_START has answered the source change: go on as soon as the buffers
 * are queued that a STREAMON would wait for.  H.264 gives the firmware only
 * the buffers that are queued at this moment.  sess->lock held.
 */
static void vdec_start_answer_resume(struct amvdec_session *sess)
{
	if (READ_ONCE(sess->status) != STATUS_NEEDS_RESUME ||
	    READ_ONCE(sess->aborted) ||
	    v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx) <
	    v4l2_ctrl_g_ctrl(sess->ctrl_min_buf_capture))
		return;

	/* what was queued for the old sequence is in the new set already */
	mutex_lock(&sess->bufs_recycle_lock);
	vdec_reset_bufs_recycle(sess);
	mutex_unlock(&sess->bufs_recycle_lock);
	bitmap_zero(sess->drop_recycle, VB2_MAX_FRAME);
	/* not known any more: give each of them back once */
	bitmap_fill(sess->pic_out, VB2_MAX_FRAME);

	vdec_resume_after_change(sess);

	spin_lock(&sess->change_lock);
	sess->start_answer = false;
	spin_unlock(&sess->change_lock);
	/* the input that waited for the resume */
	schedule_work(&sess->esparser_queue_work);
}

static int vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct amvdec_session *sess = vb2_get_drv_priv(q);
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	struct amvdec_core *core = sess->core;
	struct vb2_v4l2_buffer *buf;
	bool engine_claimed = false;
	int ret;

	/*
	 * N123: refuse a STREAMON that arrives after vdec_remove() has shut the
	 * door, the decode-side twin of amvenc_start_streaming()'s test (venc.c).
	 * vdec_open() checks core->unbound under sessions_lock, but open() and
	 * STREAMON are separate syscalls: a session that opened while the device
	 * was live can still enter here mid-unbind, and the paths below reach DOS
	 * MMIO -- vdec_poweron() -> vdec_1_power_get(), and codec_ops->resume()
	 * on the STATUS_NEEDS_RESUME branch, which goes to the hardware with no
	 * power_get() in front of it at all.
	 *
	 * The test is FIRST, before the engine-handoff wait and before the
	 * cur_sess claim, so its unwind is exactly the state acquired before it:
	 * nothing.  bufs_done returns the queued buffers to vb2 as required of a
	 * failing start_streaming, clears this queue's streamon flag (already
	 * clear -- vb2 does not call us twice for one queue), and skips the
	 * engine release because engine_claimed is still false.  Refusing later
	 * -- after the wait, or after the claim -- would make the unwind bigger
	 * than the acquisition for no gain: there is nothing to refuse on behalf
	 * of a device that is going away.
	 *
	 * This is the cheap first line and it is NOT the whole fix, exactly as
	 * the encoder's is not: the flag can flip one instruction later.  The
	 * refusal that closes the race is the one vdec_1_power_get() /
	 * vdec_hevc_power_get() make under hw_lock (vdec_1.c), against a
	 * vdec_remove() power-off block that takes the same lock.  This test just
	 * keeps the common case out of them, and gives the NEEDS_RESUME branch --
	 * which reaches none of them -- a refusal it otherwise has none of.
	 */
	if (READ_ONCE(core->unbound)) {
		ret = -ENODEV;
		goto bufs_done;
	}

	/*
	 * Atomically claim the single VDEC_1/HEVC decode engine.  The vb2
	 * queues use the per-session sess->lock (m2m_queue_init), so a
	 * concurrent open's vdec_start_streaming() runs under a DIFFERENT lock
	 * and nothing serializes this check against its claim.  Without the
	 * core->cur_sess_lock both sessions see cur_sess==NULL, both pass, and
	 * both call vdec_poweron() on the one engine -> double-init wedge that
	 * only a reboot clears (BUG-CONC-DEC).  Claim here (before poweron) so a
	 * racing 2nd open gets a clean -EBUSY instead; release on the error
	 * paths below if THIS call did the claim.
	 *
	 * KI-148: wait, bounded, for a busy engine to be released before
	 * claiming it.  The claim now spans the previous session's hardware
	 * teardown (see vdec_stop_streaming), so a purely SEQUENTIAL client
	 * that re-opens the device faster than the outgoing session's deferred
	 * teardown completes would otherwise get a spurious -EBUSY where it
	 * previously got a silently dead engine.  Two genuinely concurrent
	 * decode clients still end in -EBUSY once the wait expires -- the
	 * single-engine policy (BUG-CONC-DEC / KI-083) is unchanged, only the
	 * handoff between consecutive sessions is made to wait rather than
	 * race.  Not interruptible-by-signal on purpose: a client that gets
	 * SIGTERM'd here must not leave the engine half-claimed.
	 */
	/*
	 * When v4l2_device_supports_requests() is true, __video_do_ioctl()
	 * holds the media-device-wide mdev->req_queue_mutex across
	 * VIDIOC_STREAMON, VIDIOC_STREAMOFF, and MEDIA_REQUEST_IOC_QUEUE.
	 * Sleeping here for VDEC_ENGINE_HANDOFF_MS (7s) while cur_sess is an
	 * active session deadlocks cur_sess's next request queue or STREAMOFF
	 * until the 5s decode_watchdog aborts it.
	 *
	 * Two-phase handoff wait:
	 *  1. If cur_sess is not yet tearing down, wait briefly (200 ms) so a
	 *     sequential client whose delayed_fput -> vdec_close() is already
	 *     scheduled can enter teardown without starving an active session.
	 *  2. Wait the full VDEC_ENGINE_HANDOFF_MS only once cur_sess is in
	 *     teardown (past req_queue_mutex); a genuinely concurrent active
	 *     session returns -EBUSY promptly without stalling the owner.
	 */
	if (READ_ONCE(core->cur_sess) && READ_ONCE(core->cur_sess) != sess) {
		if (!READ_ONCE(core->cur_sess_tearing_down))
			wait_event_timeout(core->cur_sess_wq,
					   !READ_ONCE(core->cur_sess) ||
					   READ_ONCE(core->cur_sess) == sess ||
					   READ_ONCE(core->cur_sess_tearing_down),
					   msecs_to_jiffies(200));
		if (READ_ONCE(core->cur_sess) &&
		    READ_ONCE(core->cur_sess) != sess &&
		    READ_ONCE(core->cur_sess_tearing_down))
			wait_event_timeout(core->cur_sess_wq,
					   !READ_ONCE(core->cur_sess) ||
					   READ_ONCE(core->cur_sess) == sess ||
					   !READ_ONCE(core->cur_sess_tearing_down),
					   msecs_to_jiffies(VDEC_ENGINE_HANDOFF_MS));
	}

	spin_lock(&core->cur_sess_lock);
	if (core->cur_sess && core->cur_sess != sess) {
		spin_unlock(&core->cur_sess_lock);
		ret = -EBUSY;
		goto bufs_done;
	}
	if (!core->cur_sess) {
		core->cur_sess = sess;
		WRITE_ONCE(core->cur_sess_tearing_down, false);
		engine_claimed = true;
	}
	spin_unlock(&core->cur_sess_lock);

	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		/*
		 * New input while a source change waits, or while a drain still
		 * runs: a drain asked for before belongs to the old input,
		 * which the OUTPUT stop took away. Carried on it would end the
		 * new stream after its first pictures. The work must be over
		 * first, or it defers itself again; it does not take sess->lock.
		 * Only where the codec can give up its input: with
		 * seek_restarts the engine starts over instead, see below.
		 */
		if (codec_ops->output_stop &&
		    (READ_ONCE(sess->status) == STATUS_NEEDS_RESUME ||
		     (READ_ONCE(sess->status) == STATUS_RUNNING &&
		      sess->should_stop))) {
			WRITE_ONCE(sess->drain_cancel, true);
			cancel_work_sync(&sess->drain_work);
			WRITE_ONCE(sess->drain_cancel, false);
			/* as in DEC_CMD_START: the watchdog counts from now */
			if (sess->should_stop && sess->last_irq_jiffies)
				sess->last_irq_jiffies = get_jiffies_64();
			sess->should_stop = 0;
			sess->eos_pending = false;
			sess->eos_fed = false;
			atomic_set(&sess->drain_deferred, 0);
			atomic_set(&sess->stop_deferred, 0);
		}
		/*
		 * A start command since the OUTPUT stop clears should_stop.
		 * With a source change told, the stop left the engine on.
		 */
		if (codec_ops->seek_restarts && !READ_ONCE(sess->aborted) &&
		    ((vdec_engine_started(sess) &&
		      (sess->should_stop || sess->firmware_halted ||
		       work_busy(&sess->drain_work))) ||
		     (READ_ONCE(sess->status) == STATUS_NEEDS_RESUME &&
		      codec_ops->input_drop))) {
			vdec_end_drain(sess);
			if (sess->status == STATUS_STOPPED) {
				/* no restart: the engine is off, let it go */
				engine_claimed = true;
				ret = -EIO;
				goto bufs_done;
			}
			schedule_work(&sess->esparser_queue_work);
		}
		sess->streamon_out = 1;
		vdec_dbg_log_event(core, VDEC_EVT_STREAMON_OUT, 0, 0);
		/* buffers queued while OUTPUT was off did not start the feed */
		if (READ_ONCE(sess->status) == STATUS_RUNNING &&
		    !sess->should_stop && !amvdec_is_stateless(sess)) {
			/*
			 * A finished drain may have left the firmware halted.
			 * The restart of a VDEC_1 session empties the VIFIFO,
			 * so it has to come before the first new input.
			 */
			vdec_resume_halted_firmware(sess, false);
			if (sess->status == STATUS_STOPPED) {
				/* it failed: the engine is off, let it go */
				engine_claimed = true;
				ret = -EIO;
				goto bufs_done;
			}
			schedule_work(&sess->esparser_queue_work);
		}
	} else {
		atomic_set(&sess->drain_lasts, 0);
		sess->old_lasts = 0;
		sess->last_passed = false;
		/* size_lock: from here on S_FMT leaves pixfmt_cap alone */
		spin_lock(&sess->size_lock);
		WRITE_ONCE(sess->cap_restart_owed, false);
		WRITE_ONCE(sess->streamon_cap, 1);
		spin_unlock(&sess->size_lock);
		vdec_dbg_log_event(core, VDEC_EVT_STREAMON_CAP, 0, 0);
		/* pairs with the barrier in amvdec_src_change() */
		smp_mb();

		/*
		 * The engine writes pictures of the stream's size whatever the
		 * client allocated.  The input stays queued: with buffers that
		 * fit, the next STREAMON goes on from here.
		 */
		if (vdec_stream_size_known(sess) && !vdec_cap_set_fits(sess)) {
			vdec_cap_park(sess);
			return 0;
		}
	}

	if (!sess->streamon_out)
		return 0;

	/*
	 * The decode ran on while CAPTURE was stopped (capture_detach): deliver
	 * again. A source change it met meanwhile resumes below.
	 */
	if (q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    codec_ops->capture_attach) {
		/* the watchdog did not run: count from now */
		sess->last_irq_jiffies = get_jiffies_64();
		if (codec_ops->capture_attach(sess) &&
		    READ_ONCE(sess->status) == STATUS_RUNNING) {
			vdec_start_recycle_thread(sess);
			vdec_run_deferred_drain(sess);
			schedule_work(&sess->esparser_queue_work);
			return 0;
		}
	}

	if (READ_ONCE(sess->status) == STATUS_NEEDS_RESUME &&
	    q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		/*
		 * The header may have arrived since the check above, which then
		 * saw no size.  Pairs with the barrier in amvdec_src_change():
		 * with NEEDS_RESUME seen, the size is the final one.
		 */
		smp_rmb();
		if (!vdec_cap_set_fits(sess)) {
			vdec_cap_park(sess);
			return 0;
		}
		vdec_resume_after_change(sess);
		return 0;
	}

	/*
	 * Deferred poweron for non-DYN_RESOLUTION codecs (MPEG12, MJPEG,
	 * MPEG4). These codecs set up canvas-to-buffer mappings in their
	 * start() callback, but capture buffers aren't queued until after
	 * OUTPUT STREAMON. We defer the entire poweron (firmware load +
	 * codec start + MPSR) until CAPTURE STREAMON, when buffers exist
	 * and amvdec_set_canvases() can configure real DMA addresses.
	 */
	if (sess->status == STATUS_NEEDS_START &&
	    q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		ret = vdec_poweron(sess);
		/*
		 * The VIFIFO was allocated by OUTPUT STREAMON and stays the
		 * session's while it is STATUS_NEEDS_START: stop_streaming and
		 * release free it. Freeing it here left a dangling pointer, and
		 * every retried CAPTURE STREAMON (a refused firmware fails each
		 * one) freed it again.
		 */
		if (ret)
			goto bufs_done;

		sess->sequence_cap = 0;
		vdec_start_recycle_thread(sess);

		sess->status = STATUS_RUNNING;
		schedule_work(&sess->esparser_queue_work);
		vdec_run_deferred_stop(sess);
		return 0;
	}

	if (sess->status == STATUS_RUNNING ||
	    sess->status == STATUS_NEEDS_RESUME ||
	    sess->status == STATUS_INIT ||
	    sess->status == STATUS_NEEDS_START) {
		if (q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			vdec_run_deferred_stop(sess);
		return 0;
	}

	/*
	 * For stateless, VIFIFO is allocated in device_run along with
	 * deferred poweron.
	 */
	if (!amvdec_is_stateless(sess)) {
		sess->vififo_size = SIZE_VIFIFO;
		sess->vififo_vaddr =
			dma_alloc_coherent(sess->core->dev, sess->vififo_size,
					   &sess->vififo_paddr, GFP_KERNEL);
		if (!sess->vififo_vaddr) {
			dev_err(sess->core->dev,
				"Failed to request VIFIFO buffer\n");
			ret = -ENOMEM;
			goto bufs_done;
		}
	}

	/*
	 * CAPTURE buffers queued since the last stop: the start hands them to
	 * the firmware as free ones, so they must not be given back as well.
	 */
	vdec_reset_bufs_recycle(sess);
	sess->should_stop = 0;
	sess->eos_pending = false;
	sess->eos_fed = false;
	atomic_set(&sess->drain_deferred, 0);
	atomic_set(&sess->stop_deferred, 0);
	atomic_set(&sess->stop_src, -1);
	sess->aborted = 0;
	sess->firmware_halted = 0;
	sess->keyframe_found = 0;
	sess->last_offset = 0;
	sess->wrap_count = 0;
	sess->last_ts_done = 0;
	sess->stream_width = 0;
	sess->stream_height = 0;
	sess->es_written_bytes = 0;
	sess->es_client_sps = false;
	sess->es_last_pad = 0;
	sess->pixelaspect.numerator = 1;
	sess->pixelaspect.denominator = 1;
	atomic_set(&sess->esparser_queued_bufs, 0);
	/*
	 * KI-171: the pre-header minimum until the firmware reports its DPB.
	 * Not while CAPTURE runs, as after a seek: the client goes on with the
	 * buffers it has, and may ask at any picture how many it can hold.
	 */
	if (sess->ctrl_min_buf_capture && !sess->streamon_cap)
		v4l2_ctrl_s_ctrl(sess->ctrl_min_buf_capture,
				 vdec_min_capture(sess->fmt_out));

	/*
	 * For stateless, defer poweron to device_run so firmware starts
	 * with canvases set and data ready (matching stateful timing).
	 * Just initialize session state here.  An encoder that holds the engine
	 * is reported now, while the client can still choose another decoder.
	 */
	if (amvdec_is_stateless(sess)) {
		if (sess->fmt_out->vdec_ops == &vdec_hevc_ops) {
			ret = vdec_hevc_wait_encoder(sess);
			if (ret)
				goto bufs_done;
		}
		sess->sequence_cap = 0;
		sess->sequence_out = 0;
		/* Stay in STATUS_STOPPED; device_run will poweron */
		return 0;
	}

	/*
	 * Non-DYN_RESOLUTION codecs: defer poweron to CAPTURE STREAMON.
	 * Allocate VIFIFO now but don't start the firmware yet.
	 * If capture is already streaming (started before output),
	 * poweron immediately since buffers are available.
	 */
	if (!(sess->fmt_out->flags & V4L2_FMT_FLAG_DYN_RESOLUTION)) {
		sess->sequence_cap = 0;
		sess->sequence_out = 0;
		sess->status = STATUS_NEEDS_START;
		core->cur_sess = sess;

		if (sess->streamon_cap) {
			ret = vdec_poweron(sess);
			if (ret)
				goto vififo_free;
			vdec_start_recycle_thread(sess);
			sess->status = STATUS_RUNNING;
			schedule_work(&sess->esparser_queue_work);
		} else if (sess->fmt_out->early_src_change &&
			   q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			/*
			 * Coded resolution is already known from the OUTPUT
			 * format (sess->width/height set by S_FMT).  Emit
			 * SOURCE_CHANGE now so userspace allocates CAPTURE
			 * buffers; poweron + codec start defer to CAPTURE
			 * STREAMON (the streamon_cap branch above), where the
			 * firmware starts with real canvases and runs
			 * continuously -- BSP/MPEG12 model.  Unlike
			 * amvdec_src_change(), this does NOT set
			 * STATUS_NEEDS_RESUME, so STATUS_NEEDS_START is
			 * preserved and the deferred poweron path runs.
			 */
			static const struct v4l2_event ev = {
				.type = V4L2_EVENT_SOURCE_CHANGE,
				.u.src_change.changes =
					V4L2_EVENT_SRC_CH_RESOLUTION };

			if (sess->ctrl_min_buf_capture)
				v4l2_ctrl_s_ctrl(sess->ctrl_min_buf_capture,
						 sess->fmt_out->slots_min_capture ?
						 vdec_min_capture(sess->fmt_out) :
						 sess->fmt_out->min_buffers);
			v4l2_event_queue_fh(&sess->fh, &ev);
		}
		return 0;
	}

	ret = vdec_poweron(sess);
	if (ret)
		goto vififo_free;

	sess->sequence_cap = 0;
	sess->sequence_out = 0;
	vdec_start_recycle_thread(sess);

	sess->status = STATUS_INIT;
	core->cur_sess = sess;
	schedule_work(&sess->esparser_queue_work);
	return 0;

vififo_free:
	/*
	 * Only for a VIFIFO this call allocated. Leave the session STOPPED
	 * so stop_streaming / release (which free it in NEEDS_START) do not
	 * free it a second time.
	 */
	dma_free_coherent(sess->core->dev, sess->vififo_size,
			  sess->vififo_vaddr, sess->vififo_paddr);
	sess->vififo_vaddr = NULL;
	sess->status = STATUS_STOPPED;
bufs_done:
	/*
	 * Only the buffers of the queue that fails: vb2 hands them over again
	 * at its next STREAMON. The other queue may be streaming, and vb2 would
	 * not hand over its buffers a second time.
	 */
	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		while ((buf = v4l2_m2m_src_buf_remove(sess->m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_QUEUED);
		sess->streamon_out = 0;
		atomic_set(&sess->stop_deferred, 0);
		atomic_set(&sess->stop_src, -1);
	} else {
		while ((buf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_QUEUED);
		sess->streamon_cap = 0;
	}

	/*
	 * Release the engine claim if THIS call claimed it but is now failing
	 * (VIFIFO alloc / poweron error).  The -EBUSY path did not claim
	 * (engine_claimed stays false), so a racing owner keeps its claim.
	 */
	if (engine_claimed) {
		spin_lock(&core->cur_sess_lock);
		if (core->cur_sess == sess) {
			core->cur_sess = NULL;
			WRITE_ONCE(core->cur_sess_tearing_down, false);
		}
		spin_unlock(&core->cur_sess_lock);
		/* Wake anyone waiting for the engine handoff (KI-148). */
		wake_up_all(&core->cur_sess_wq);
	}

	return ret;
}

static void vdec_reset_timestamps(struct amvdec_session *sess)
{
	struct amvdec_timestamp *tmp, *n;

	/* nothing is left of the input that they belong to */
	esparser_forget_input(sess);

	list_for_each_entry_safe(tmp, n, &sess->timestamps, list) {
		list_del(&tmp->list);
		kfree(tmp);
	}
}

static void vdec_reset_bufs_recycle(struct amvdec_session *sess)
{
	struct amvdec_buffer *tmp, *n;

	list_for_each_entry_safe(tmp, n, &sess->bufs_recycle, list) {
		list_del(&tmp->list);
		kfree(tmp);
	}
}

static void vdec_reset_pending_frames(struct amvdec_session *sess)
{
	struct amvdec_pending_frame *pf, *n;
	unsigned long flags;

	/* the recycle thread may be at work on an entry */
	mutex_lock(&sess->pending_flush_lock);
	spin_lock_irqsave(&sess->pending_frames_lock, flags);
	list_for_each_entry_safe(pf, n, &sess->pending_frames, list) {
		list_del(&pf->list);
		kfree(pf);
	}
	spin_unlock_irqrestore(&sess->pending_frames_lock, flags);
	mutex_unlock(&sess->pending_flush_lock);
}

/* CAPTURE has stopped: what the last sequence left behind does not hold any more */
static void vdec_cap_restart_done(struct amvdec_session *sess)
{
	WRITE_ONCE(sess->cap_restart_owed, false);
	WRITE_ONCE(sess->cap_unfit, false);
	sess->last_passed = false;
	spin_lock(&sess->change_lock);
	sess->start_answer = false;
	atomic_set(&sess->last_owed, 0);
	spin_unlock(&sess->change_lock);
	/*
	 * LAST marked the context stopped.  Left set, v4l2_m2m_qbuf() returns
	 * each buffer that the client queues between STREAMON and
	 * start_streaming() as LAST at once, and the first one again and
	 * again.  v4l2_m2m_update_stop_streaming_state() clears it as well.
	 */
	v4l2_m2m_clear_state(sess->m2m_ctx);
}

/*
 * A stateless client changes the picture size with both queues stopped. Not in
 * VP9: an inter frame may have a new size and predict from the old one, so its
 * client stops CAPTURE alone and sets the new size while OUTPUT runs. That
 * decoder sizes its buffers by the picture.
 */
static bool vdec_stateless_fixed_size(struct amvdec_session *sess)
{
	return amvdec_is_stateless(sess) &&
	       sess->fmt_out->pixfmt != V4L2_PIX_FMT_VP9_FRAME;
}

/*
 * CAPTURE stops and the decode goes on: a drain that is not through runs again
 * after the restart.  So does one whose LAST buffer the client has yet to
 * take: that buffer goes back with the others.  @cancelled: the drain work had
 * yet to run.  A running one is over now, and either has put itself off, see
 * vdec_drain_defer(), or has sent LAST.
 */
static void vdec_carry_drain(struct amvdec_session *sess, bool cancelled)
{
	if (cancelled ||
	    (sess->should_stop &&
	     atomic_read(&sess->drain_lasts) > sess->old_lasts))
		atomic_set(&sess->drain_deferred, 1);
}

static void vdec_stop_streaming(struct vb2_queue *q)
{
	struct amvdec_session *sess = vb2_get_drv_priv(q);
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	struct amvdec_core *core = sess->core;
	struct vb2_v4l2_buffer *buf;
	bool aborted = READ_ONCE(sess->aborted);
	bool released = false;
	bool kept = false;
	bool held = false;
	bool capture_only;
	bool cancelled;

	/* the client gives up a drain by stopping a queue */
	sess->draining = false;
	sess->drain_carried = false;
	if (q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		sess->drained = false;

	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		vdec_dbg_log_event(core, VDEC_EVT_STREAMOFF_OUT, 0, 0);
	else {
		vdec_dbg_log_event(core, VDEC_EVT_STREAMOFF_CAP, 0, 0);
		dev_info(core->dev,
			 "session totals: cap_qbufs=%u delivered=%u\n",
			 sess->cap_qbufs, sess->dst_delivered);
	}

	/*
	 * V4L2 stateful decoder drain sequence:
	 *   V4L2_DEC_CMD_STOP  -> drain_work scheduled (async)
	 *   STREAMOFF(OUT)     -> client done feeding input; decoder must
	 *                         continue decoding buffered frames
	 *   DQBUF(CAPTURE)     -> client collects decoded frames until LAST
	 *   STREAMOFF(CAPTURE) -> client done; tear down decoder
	 *
	 * When STREAMOFF(OUT) arrives while drain_work is still running,
	 * do NOT cancel drain_work and do NOT power off the decoder.
	 * Cancelling would block the calling thread (cancel_work_sync),
	 * which is the same thread that needs to QBUF decoded buffers back
	 * to free canvas slots for the firmware.  The deadlock prevents the
	 * last frame from ever being decoded.
	 *
	 * Instead: just discard any pending source buffers and clear the
	 * output-side flag.  drain_work will complete naturally and send
	 * the LAST sentinel.  The decoder is torn down in the subsequent
	 * STREAMOFF(CAPTURE) call.
	 *
	 * That call must still be to come.  A client that stops CAPTURE first
	 * (Codec2 does) has already passed the capture_only branch below, and
	 * nothing after this OUTPUT STREAMOFF would power the engine off: close
	 * finds neither queue streaming.  KI-180: the VDEC_1 reference stayed
	 * held for the rest of the boot, so every later session started on a
	 * warm domain with no DOS-wide reset.
	 *
	 * The same without a stop command, if the client owes the answer to a
	 * source change and the codec starts over after it (seek_owed).
	 */
	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    (sess->should_stop ||
	     (READ_ONCE(sess->status) == STATUS_NEEDS_RESUME &&
	      codec_ops->input_drop)) &&
	    !sess->aborted && sess->streamon_cap) {
		while ((buf = v4l2_m2m_src_buf_remove(sess->m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
		/* an H264_SLICE source still held for its Request (no codec stop here) */
		amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);
		if (codec_ops->output_stop)
			codec_ops->output_stop(sess);
		sess->streamon_out = 0;
		atomic_set(&sess->stop_deferred, 0);
		atomic_set(&sess->stop_src, -1);
		return;
	}

	/*
	 * DRC capture-only stop (dev-decoder.rst "Dynamic resolution
	 * change"): a CAPTURE STREAMOFF while OUTPUT is still streaming
	 * and a source change is pending or in flight.  OUTPUT, the
	 * engine and the parser must survive it; only the capture side
	 * (canvases, recycle thread, dst bufs) is released.  Full
	 * teardown belongs to the OUTPUT STREAMOFF / close that follows.
	 */
	capture_only = q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
		       sess->streamon_out && !vdec_stateless_fixed_size(sess) &&
		       (sess->status == STATUS_NEEDS_RESUME ||
			sess->status == STATUS_RUNNING) &&
		       (sess->fmt_out->flags &
			V4L2_FMT_FLAG_DYN_RESOLUTION);

	if (capture_only && codec_ops->capture_detach &&
	    codec_ops->capture_detach(sess)) {
		/* the drain work does not take sess->lock */
		WRITE_ONCE(sess->drain_cancel, true);
		wake_up(&sess->esparser_queue_done_wq);
		vdec_carry_drain(sess, cancel_work_sync(&sess->drain_work));
		WRITE_ONCE(sess->drain_cancel, false);
		if (sess->recycle_thread) {
			kthread_stop(sess->recycle_thread);
			sess->recycle_thread = NULL;
		}
		vdec_reset_bufs_recycle(sess);
		vdec_reset_pending_frames(sess);
		while ((buf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
		vdec_cap_restart_done(sess);
		sess->streamon_cap = 0;
		return;
	}

	/* before the first wait below: see amvdec_lock_unless_stopping() */
	WRITE_ONCE(sess->stopping, true);

	if (!capture_only) {
		spin_lock(&core->cur_sess_lock);
		if (core->cur_sess == sess)
			WRITE_ONCE(core->cur_sess_tearing_down, true);
		spin_unlock(&core->cur_sess_lock);
		wake_up_all(&core->cur_sess_wq);
	}

	/* Disarm the framework-level decode watchdog before teardown */
	timer_delete_sync(&sess->decode_watchdog);

	/* let a codec finish the unit in flight before the halt below */
	if (!capture_only && codec_ops->quiesce &&
	    (sess->status == STATUS_RUNNING || sess->status == STATUS_INIT))
		codec_ops->quiesce(sess);

	if (capture_only && sess->status == STATUS_RUNNING &&
	    codec_ops->capture_hold)
		held = codec_ops->capture_hold(sess);

	/*
	 * Quiesce firmware BEFORE cancel_work_sync.
	 *
	 * drain_work calls vdec_wait_inactive() which loops while
	 * last_irq_jiffies is recent.  If firmware is still running,
	 * it keeps firing IRQs and drain_work never completes.
	 * cancel_work_sync then blocks forever -> D-state.
	 *
	 * By halting the AMRISC processor (MPSR=0) and masking the
	 * mailbox interrupt here, we guarantee no new IRQs arrive,
	 * so both drain_work and vdec_wait_inactive converge quickly.
	 *
	 * Must handle both VDEC_1 and HEVC register spaces since the
	 * active engine depends on the codec.
	 *
	 * KI-185: not for an HEVC-engine capture-only stop at
	 * STATUS_NEEDS_RESUME. The source change was raised from the header
	 * IRQ with the firmware left paused in its command poll (VP9: PC
	 * 0x9ea, waiting for HEVC_ASSIST_SCRATCH_0), so it raises no IRQ and
	 * does no DMA until resume() programs the next decode. Halting it
	 * there and restarting it after resume() left the processor parked at
	 * that poll in 2 of 11 two-change sessions on SM1 (HEVC_MPSR read 1,
	 * not 5; MPC_E fixed at 0x9ea; SCRATCH_0 = 5 never consumed).
	 *
	 * Nor for H.264: gxl/g12a_h264.bin wait in the same way, polling
	 * AV_SCRATCH_0 (PC 0x13a6-0x13a8) until resume() writes the new DPB.
	 *
	 * Nor when the codec held its decode (capture_hold): the firmware is
	 * idle, or it waits in that same poll.
	 */
	if ((capture_only && !held &&
		     (sess->status == STATUS_RUNNING ||
		      (sess->status == STATUS_NEEDS_RESUME &&
		       sess->fmt_out->vdec_ops != &vdec_hevc_ops &&
		       sess->fmt_out->pixfmt != V4L2_PIX_FMT_H264))) ||
	    (!capture_only &&
	     (sess->status == STATUS_RUNNING ||
	      sess->status == STATUS_INIT))) {
		if (sess->fmt_out->vdec_ops == &vdec_hevc_ops) {
			amvdec_write_dos(core, HEVC_MPSR, 0);
			amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 0);
		} else {
			if (capture_only)
				sess->vdec1_halted_cpsr =
					amvdec_read_dos(core, CPSR);
			amvdec_write_dos(core, MPSR, 0);
			amvdec_write_dos(core, CPSR, 0);
			amvdec_write_dos(core, ASSIST_MBOX1_MASK, 0);
		}
	}

	/*
	 * Signal the session as aborted early so the recycle thread
	 * skips all work (pending frames, buffer recycles) and exits
	 * the wait_event loop immediately.  Without this, the recycle
	 * thread may re-enter wait_event_timeout after kthread_stop
	 * sets the stop flag, racing with the teardown below.
	 *
	 * Before synchronize_irq(): an interrupt raised before the mask above
	 * can still come in after it.  From here on vdec_isr() and
	 * vdec_threaded_isr() do nothing with the session.
	 */
	if (!capture_only) {
		WRITE_ONCE(sess->aborted, 1);
		/*
		 * A stateless start may be in __vdec_hevc_start(), waiting for
		 * the encoder (KI-118).  Wake it so it sees the abort; the
		 * cancel_work_sync() below would otherwise wait for the
		 * encoder, whose own STREAMOFF waits for ours.
		 */
		wake_up(&sess->core->hevc_dec_wq);
	}

	/*
	 * Wait for any in-flight threaded ISR to complete before
	 * clearing cur_sess and freeing session state.  MPSR=0 +
	 * mask=0 above prevents new IRQs, but a threaded ISR already
	 * dispatched by genirq may still be running.  Without this
	 * barrier, the ISR dereferences sess->priv while stop_streaming
	 * frees it -- use-after-free (KI-100, GXL MVC crash 2026-04-17).
	 */
	synchronize_irq(core->irq);

	/*
	 * The engine claim (core->cur_sess) is NOT released here.
	 *
	 * It used to be, right after this synchronize_irq() -- i.e. BEFORE
	 * cancel_work_sync(), BEFORE vdec_poweroff() (which halts the AMRISC,
	 * runs codec_ops->drain -- up to 4.6s on MPEG-4 -- codec_ops->stop,
	 * then vdec_ops->stop's DOS resets + power gating + clk_disable) and
	 * BEFORE the CAPTURE-side codec_ops->drain below.  The claim therefore
	 * did not cover the hardware teardown at all: a following open() +
	 * OUTPUT STREAMON could see cur_sess == NULL, claim the engine and
	 * vdec_poweron() it (firmware load + MPSR=1), and this teardown would
	 * then halt and power-gate the engine underneath the new session.  The
	 * new session's firmware is loaded and never runs: no IRQ ever arrives,
	 * and for a V4L2_FMT_FLAG_DYN_RESOLUTION format there is no
	 * early_src_change fallback, so no SOURCE_CHANGE is ever emitted and
	 * the client waits out its own deadline -- indistinguishable from a
	 * dead decoder (KI-148).  Worse, the incoming poweron's DOS writes can
	 * land while vdec_ops->stop() is gating the DOS power domain, which is
	 * the KI-121/KI-135 gated-bus shape that resets the SoC silently.
	 *
	 * This is reachable from a purely SEQUENTIAL client: the final fput()
	 * of an exiting task is deferred to the delayed_fput workqueue, so the
	 * driver teardown of a client that exits without STREAMOFF/close runs
	 * asynchronously, after the process has been reaped and the next one
	 * has started.
	 *
	 * The claim is released at the END of this function instead, once the
	 * engine is quiesced, powered off and its buffers freed, and any
	 * waiter in vdec_start_streaming() is woken there.
	 */

	/*
	 * sess->lock stays held from here to the end, so that no call of the
	 * client finds the decoder half taken down.  The feed and the stateless
	 * run want that lock too; they give up when they see sess->stopping.
	 *
	 * The drain first: it schedules the feed while it waits (HEVC).
	 *
	 * KI-191: a drain still pending when a capture-only (source-change)
	 * stop cancels it is carried to the CAPTURE resume, like one that
	 * deferred itself; a full stop ends the stream and drops it.
	 */
	WRITE_ONCE(sess->drain_cancel, true);
	wake_up(&sess->esparser_queue_done_wq);
	cancelled = cancel_work_sync(&sess->drain_work);
	if (capture_only)
		vdec_carry_drain(sess, cancelled);
	WRITE_ONCE(sess->drain_cancel, false);
	cancel_work_sync(&sess->esparser_queue_work);
	/*
	 * The m2m core has already finished any running job (job_abort) before
	 * stop_streaming, so a pending run need not execute.  One that is
	 * powering the engine on makes the status RUNNING here.
	 */
	cancel_work_sync(&sess->stateless_run_work);
	cancel_delayed_work_sync(&sess->stateless_stuck_work);

	if (sess->status == STATUS_NEEDS_START) {
		/* Deferred poweron: VIFIFO allocated but never powered on */
		dma_free_coherent(sess->core->dev, sess->vififo_size,
				  sess->vififo_vaddr, sess->vififo_paddr);
		/* engine claim released at the end of this function (KI-148) */
		sess->status = STATUS_STOPPED;
	} else if (capture_only) {
		/*
		 * Spec-shaped DRC stop: keep the engine, OUTPUT queue,
		 * VIFIFO and codec private state alive; the CAPTURE-side
		 * block below returns the dst bufs and clears
		 * streamon_cap.  Status becomes NEEDS_RESUME so the next
		 * CAPTURE start_streaming() runs codec_ops->resume()
		 * (canvases are rebuilt there by setup_buffers), and the
		 * engine claim is deliberately NOT released.
		 *
		 * v6: the canvas set is retained too (no vdec_free_canvas
		 * here) -- see the vdec_wait_inactive() call below.  Quiesce
		 * FIRST, free/reset nothing while an engine master can still
		 * be live; resume reprograms the ANC2AXI table against these
		 * same canvases.
		 */
		vdec_wait_inactive(sess);
		if (codec_ops->capture_stop)
			codec_ops->capture_stop(sess);
		/* the recycle thread runs until the end of this stop */
		mutex_lock(&sess->bufs_recycle_lock);
		vdec_reset_bufs_recycle(sess);
		mutex_unlock(&sess->bufs_recycle_lock);
		vdec_reset_pending_frames(sess);
		bitmap_zero(sess->drop_recycle, VB2_MAX_FRAME);
		/* not known any more: give each of them back once */
		bitmap_fill(sess->pic_out, VB2_MAX_FRAME);
		/*
		 * H.264: the decode was running, so its reference pictures are
		 * in the buffers this stop hands back. Resuming it would decode
		 * on against references the client may reallocate; restart it
		 * on the same input instead (vdec_h264_restart_decode).
		 */
		if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264 &&
		    sess->status == STATUS_RUNNING)
			sess->h264_restart = true;
		/*
		 * Re-arm the resume the next CAPTURE STREAMON claims. Only a
		 * source change cleared it (amvdec_src_change), so a client
		 * that restarts CAPTURE a second time with no new source
		 * change in between (Codec2 after a flush re-handles the
		 * change it already saw) found it still claimed:
		 * start_streaming skipped codec_ops->resume() and the session
		 * stayed parked at NEEDS_RESUME, decoding nothing.
		 */
		atomic_set(&sess->resumed, 0);
		sess->status = STATUS_NEEDS_RESUME;
	} else if (sess->status == STATUS_RUNNING ||
		   sess->status == STATUS_INIT ||
		   (sess->status == STATUS_NEEDS_RESUME &&
		    (!sess->streamon_out || !sess->streamon_cap))) {
		if (vdec_codec_needs_recycle(sess) && sess->recycle_thread) {
			kthread_stop(sess->recycle_thread);
			sess->recycle_thread = NULL;
		}

		vdec_poweroff(sess);
		amvdec_free_canvases(sess);
		dma_free_coherent(sess->core->dev, sess->vififo_size,
				  sess->vififo_vaddr, sess->vififo_paddr);
		vdec_reset_timestamps(sess);
		vdec_reset_bufs_recycle(sess);
		vdec_reset_pending_frames(sess);
		kfree(sess->priv);
		sess->priv = NULL;
		/* engine claim released at the end of this function (KI-148) */
		sess->status = STATUS_STOPPED;
	}

	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		while ((buf = v4l2_m2m_src_buf_remove(sess->m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);

		/* still on: a source change waits for the client's answer */
		if (sess->status == STATUS_NEEDS_RESUME && codec_ops->output_stop)
			codec_ops->output_stop(sess);
		/* told only after the check at the top: the session goes on */
		if (sess->status == STATUS_NEEDS_RESUME &&
		    codec_ops->input_drop && !aborted)
			WRITE_ONCE(sess->aborted, 0);

		sess->streamon_out = 0;
		atomic_set(&sess->stop_deferred, 0);
		atomic_set(&sess->stop_src, -1);
		/*
		 * The stream ends here: a new one raises its own event. While
		 * a source change waits for the client the session goes on,
		 * and the client may still wait for its LAST buffer.
		 */
		if (sess->status != STATUS_NEEDS_RESUME) {
			WRITE_ONCE(sess->cap_restart_owed, false);
			atomic_set(&sess->last_owed, 0);
		}
	} else {
		/*
		 * Stop the recycle thread before returning capture buffers.
		 * The recycle thread dereferences vb2_buffer objects; if we
		 * return them to VB2 first, the thread hits use-after-free.
		 * This must happen unconditionally -- the power-off block
		 * above may be skipped when status == STATUS_NEEDS_RESUME
		 * with both queues streaming, but the recycle thread is
		 * still running and must be stopped before buffer cleanup.
		 */
		if (sess->recycle_thread) {
			kthread_stop(sess->recycle_thread);
			sess->recycle_thread = NULL;
		}
		/* Filled also while the decoder is stopped; the buffers go now */
		vdec_reset_bufs_recycle(sess);

		/* Drain remaining refs if was still running */
		if (!capture_only && sess->status >= STATUS_RUNNING &&
		    codec_ops->drain)
			codec_ops->drain(sess);

		while ((buf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);

		vdec_cap_restart_done(sess);
		sess->streamon_cap = 0;
	}

	/*
	 * NOW release the engine claim -- the engine is quiesced, powered off
	 * and its buffers are freed, so a session that claims it next cannot
	 * be torn down underneath (KI-148).  Conditional so a teardown never
	 * clobbers a concurrent open's fresh claim, and it pairs with the
	 * check-and-claim in vdec_start_streaming().
	 *
	 * The early-return drain path above (OUTPUT STREAMOFF with
	 * should_stop && !aborted) deliberately does NOT reach here: that
	 * session still owns the engine until its CAPTURE STREAMOFF or
	 * vdec_close(), which is where the claim is dropped instead.
	 *
	 * Nor is it dropped by an OUTPUT STREAMOFF that found a source change
	 * waiting while CAPTURE streams: the engine is still on, and the stop
	 * of CAPTURE turns it off.
	 */
	spin_lock(&core->cur_sess_lock);
	if (core->cur_sess == sess && !capture_only) {
		if (sess->status == STATUS_STOPPED) {
			core->cur_sess = NULL;
			released = true;
		} else {
			kept = true;
		}
		WRITE_ONCE(core->cur_sess_tearing_down, false);
	}
	spin_unlock(&core->cur_sess_lock);
	/* a session that waits for the end of this teardown need not go on */
	if (kept)
		wake_up_all(&core->cur_sess_wq);
	if (released) {
		wake_up_all(&core->cur_sess_wq);
		dev_info(core->dev,
			 "KI148-LIFECYCLE-v2: engine released post-teardown (status=%d)\n",
			 sess->status);
	}

	WRITE_ONCE(sess->stopping, false);
}

static int vdec_vb2_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct amvdec_session *sess = vb2_get_drv_priv(vb->vb2_queue);
	struct amvdec_cap_room room, whole;
	bool size_known, direct, in_pieces;
	u32 width, height;

	vbuf->field = V4L2_FIELD_NONE;

	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return 0;

	/* Linear HEVC pictures are copied from the driver's own buffers */
	direct = sess->fmt_out->pixfmt != V4L2_PIX_FMT_HEVC ||
		 !vdec_cap_is_linear(sess->pixfmt_cap);
	vdec_cap_measure(vb, &whole, false);
	vdec_cap_measure(vb, &room, direct);

	/*
	 * Memory in pieces is refused in any state, as vb2 does for the luma.
	 * Buffers queued before the start are not judged below, and to wait for
	 * new ones is no help here: they would be the same again.  Not so after
	 * a source change: a buffer of the old set was made for another size.
	 */
	spin_lock(&sess->size_lock);
	vdec_cap_coded_size(sess, sess->pixfmt_cap, &width, &height);
	in_pieces = !(sess->streamon_cap && READ_ONCE(sess->cap_restart_owed)) &&
		    vdec_cap_room_fits(sess, &whole, width, height) &&
		    !vdec_cap_room_fits(sess, &room, width, height);
	if (in_pieces)
		sess->cap_room[vb->index].known = false;
	spin_unlock(&sess->size_lock);
	if (in_pieces) {
		dev_warn_ratelimited(sess->core->dev,
				     "CAPTURE buffer %u is not contiguous: %u of %u bytes in one piece; refusing it\n",
				     vb->index, room.size[0], whole.size[0]);
		return -EFAULT;
	}

	/*
	 * Under the lock: either amvdec_src_change() finds this buffer in
	 * cap_room, or the size of the stream is known here.  Codecs that do
	 * not report one decode at the size of the format.
	 *
	 * With CAPTURE off the others are left to STREAMON: the header may have
	 * come after the client made its buffers, as it can with FFmpeg.  The
	 * event tells the client then, and an error here would end it.
	 */
	spin_lock(&sess->size_lock);
	sess->cap_room[vb->index] = room;
	size_known = (sess->streamon_cap && vdec_stream_size_known(sess)) ||
		     amvdec_is_stateless(sess) ||
		     !(sess->fmt_out->flags & V4L2_FMT_FLAG_DYN_RESOLUTION);
	vdec_cap_coded_size(sess, sess->pixfmt_cap, &width, &height);
	spin_unlock(&sess->size_lock);

	/* STREAMON or the source change judges it again */
	if (!size_known || vdec_cap_room_fits(sess, &room, width, height))
		return 0;

	/*
	 * After a source change sess has the new size, but the client may
	 * still queue buffers of the old set until it has seen the event and
	 * LAST (Android's Codec2 queues LAST itself again).  They wait for
	 * the STREAMOFF; nothing is decoded into them.
	 * Pairs with the barrier in amvdec_src_change().
	 */
	smp_rmb();
	if (sess->streamon_cap && READ_ONCE(sess->cap_restart_owed)) {
		WRITE_ONCE(sess->cap_unfit, true);
		return 0;
	}

	spin_lock(&sess->size_lock);
	sess->cap_room[vb->index].known = false;
	spin_unlock(&sess->size_lock);
	dev_warn_ratelimited(sess->core->dev,
			     "KI-170: CAPTURE buffer %u has room for %u/%u/%u bytes%s, too small for %ux%u; refusing it\n",
			     vb->index, room.size[0], room.size[1],
			     room.size[2],
			     room.shared ? " (planes share them)" : "",
			     width, height);
	return -EINVAL;
}

static void vdec_vb2_buf_request_complete(struct vb2_buffer *vb)
{
	struct amvdec_session *sess = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &sess->ctrl_handler);
}

static int vdec_vb2_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static const struct vb2_ops vdec_vb2_ops = {
	.queue_setup = vdec_queue_setup,
	.start_streaming = vdec_start_streaming,
	.stop_streaming = vdec_stop_streaming,
	.buf_queue = vdec_vb2_buf_queue,
	.buf_prepare = vdec_vb2_buf_prepare,
	.buf_request_complete = vdec_vb2_buf_request_complete,
	.buf_out_validate = vdec_vb2_buf_out_validate,
};

static int
vdec_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);

	strscpy(cap->driver, "meson-vdec", sizeof(cap->driver));
	if (sess->stateless_node)
		strscpy(cap->card, "Amlogic Stateless Decoder", sizeof(cap->card));
	else if (sess->jpeg_node)
		strscpy(cap->card, "Amlogic MJPEG Decoder", sizeof(cap->card));
	else
		strscpy(cap->card, "Amlogic Video Decoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:meson-vdec", sizeof(cap->bus_info));

	return 0;
}

static const struct amvdec_format *
find_format(const struct amvdec_format *fmts, u32 size, u32 pixfmt,
	    bool jpeg_node, bool stateless_node)
{
	unsigned int i;

	for (i = 0; i < size; i++) {
		if (fmts[i].pixfmt == pixfmt &&
		    format_is_visible(&fmts[i], jpeg_node, stateless_node))
			return &fmts[i];
	}

	return NULL;
}

/* Find the first visible format (for default selection) */
static const struct amvdec_format *
first_visible_format(const struct amvdec_format *fmts, u32 size,
		     bool jpeg_node, bool stateless_node)
{
	unsigned int i;

	for (i = 0; i < size; i++) {
		if (format_is_visible(&fmts[i], jpeg_node, stateless_node))
			return &fmts[i];
	}

	return NULL;
}

static unsigned int
vdec_supports_pixfmt_cap(const struct amvdec_format *fmt_out, u32 pixfmt_cap)
{
	int i;

	for (i = 0; fmt_out->pixfmts_cap[i]; i++)
		if (fmt_out->pixfmts_cap[i] == pixfmt_cap)
			return 1;

	return 0;
}

/* Forward decl: definition is below, near vdec_enum_framesizes */
static void vdec_cma_clamp_hevc_engine(struct amvdec_core *core,
				       u32 pixfmt, u32 *max_w, u32 *max_h);
static void vdec_cma_clamp_mjpeg(struct amvdec_core *core,
				 u32 pixfmt, u32 *max_w, u32 *max_h);

/*
 * KI-108: the H.264-MVC (M264) firmware path HW-hung the decoder on >=G12A
 * (G12A/G12B/SM1) ONLY when the gxm_h264_mvc.bin firmware ran UNPATCHED: its
 * VLD start-code scan FSM wedged (VLD_STATUS=0x2b) after the base view because
 * M4_CONTROL bit13 (VLD h264_en) was never set, and the per-MB engine was
 * skip-gated at 0x1062, so a decode attempt reset the board.
 *
 * KI-108 D113 gxm + sm1 port (codec_h264_mvc.c load_extended_firmware): the two
 * guarded load-time patches -- M4_CONTROL bit13 (PC 0x0737) + slice skip-gate
 * 0x1062 (PC 0x1062 mfcr->li r8,0) -- now clear that wedge on the gxm AND sm1
 * firmware (both byte-identical to the board-validated GXL gxl_h264_mvc.bin at
 * the two patch sites + their decode-core context), so M264 is no longer
 * HW-unsafe on G12A/G12B or SM1.  Lift the refusal there; the patches are
 * guarded by firmware size + exact original bytes, so an unmodified/different
 * firmware still skips the patch (and dev_warns) rather than running blind.
 *
 * No refusal remains for any current SoC.  Kept as a hook for any future SoC
 * whose firmware lacks the patched decode core.
 */
static bool vdec_fmt_out_hw_unsafe(struct amvdec_session *sess, u32 pixfmt)
{
	return false;
}

/*
 * Shorten the shorter side of a picture with too large an area. The frame
 * sizes cannot name such a limit: they are one range for each side.
 */
static void vdec_reduce_area(const struct amvdec_format *fmt,
			     u32 *width, u32 *height)
{
	u32 *side = *height > *width ? width : height;

	*side = min(*side, amvdec_max_other_side(fmt, max(*width, *height)));
}

static const struct amvdec_format *
vdec_try_fmt_common(struct amvdec_session *sess, u32 size,
		    struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pixmp = &f->fmt.pix_mp;
	struct v4l2_plane_pix_format *pfmt = pixmp->plane_fmt;
	const struct amvdec_format *fmts = sess->core->platform->formats;
	const struct amvdec_format *fmt_out = NULL;
	u32 output_size = 0;

	memset(pfmt[0].reserved, 0, sizeof(pfmt[0].reserved));
	memset(pixmp->reserved, 0, sizeof(pixmp->reserved));

	switch (f->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		fmt_out = find_format(fmts, size, pixmp->pixelformat,
				      sess->jpeg_node, sess->stateless_node);
		if (!fmt_out) {
			fmt_out = first_visible_format(fmts, size,
						       sess->jpeg_node,
						       sess->stateless_node);
			if (!fmt_out)
				return NULL;
			pixmp->pixelformat = fmt_out->pixfmt;
		}
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		fmt_out = sess->fmt_out;
		break;
	default:
		return NULL;
	}

	{
		u32 min_w = fmt_out->min_width ? fmt_out->min_width : 256;
		u32 min_h = fmt_out->min_height ? fmt_out->min_height : 144;
		u32 max_w = fmt_out->max_width;
		u32 max_h = fmt_out->max_height;

		/*
		 * No minimum for CAPTURE where the stream gives the size: it
		 * may be a smaller one.  Raised to 256x144 it is not the size
		 * the hardware writes, a client that sets it back (codec2
		 * does) made 256x144 the visible size of a 128x128 stream, and
		 * one that compares it with what it asked for (FFmpeg) sees a
		 * size change that is none.
		 */
		if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
		    (sess->cap_set_up ||
		     fmt_out->flags & V4L2_FMT_FLAG_DYN_RESOLUTION)) {
			if (pixmp->width)
				min_w = 1;
			if (pixmp->height)
				min_h = 1;
		}

		vdec_cma_clamp_hevc_engine(sess->core, fmt_out->pixfmt,
					   &max_w, &max_h);
		vdec_cma_clamp_mjpeg(sess->core, fmt_out->pixfmt,
				     &max_w, &max_h);
		pixmp->width = clamp(pixmp->width, min_w, max_w);
		pixmp->height = clamp(pixmp->height, min_h, max_h);
		vdec_reduce_area(fmt_out, &pixmp->width, &pixmp->height);
	}
	output_size = get_output_size(pixmp->width, pixmp->height);

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		if (!pfmt[0].sizeimage)
			pfmt[0].sizeimage = sess->src_buffer_size;
		/*
		 * KI-115: cap an over-large requested compressed-input size.
		 * Userspace (e.g. gst v4l2*dec) can request a multi-MB OUTPUT
		 * buffer -- ~16.9 MB observed for a 1080p HEVC sink pool.  That
		 * single physically-contiguous CMA allocation fails once the
		 * codec pool is fragmented (cma __cma_alloc -ENOMEM), killing
		 * the decode at start (0 frames) or mid-stream (decode
		 * watchdog).  A compressed access unit can never exceed the
		 * uncompressed frame size, so cap sizeimage at output_size*3/2
		 * (NV12 bytes), floored at the SZ_1M default so small
		 * resolutions are never shrunk below it.  esparser_pad_start_code
		 * still appends its 512-byte search marker on top (queue_setup).
		 */
		{
			u32 cap = max_t(u32, output_size + output_size / 2,
					(u32)SZ_1M);

			if (pfmt[0].sizeimage > cap)
				pfmt[0].sizeimage = cap;
		}
		pfmt[0].bytesperline = 0;
		pixmp->num_planes = 1;
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		fmt_out = sess->fmt_out;
		if (!vdec_supports_pixfmt_cap(fmt_out, pixmp->pixelformat))
			pixmp->pixelformat = fmt_out->pixfmts_cap[0];

		memset(pfmt[1].reserved, 0, sizeof(pfmt[1].reserved));
		/* HEVC/VP9 SAO engine uses 64-byte aligned strides;
		 * VDEC_1 canvas requires >= 32-byte alignment.
		 * Use 64 to satisfy both.
		 */
		if (pixmp->pixelformat == V4L2_PIX_FMT_NV12 ||
		    pixmp->pixelformat == V4L2_PIX_FMT_NV21) {
			pfmt[0].sizeimage = output_size + output_size / 2;
			pfmt[0].bytesperline = ALIGN(pixmp->width, 64);
			pixmp->num_planes = 1;
		} else if (pixmp->pixelformat == V4L2_PIX_FMT_NV12M ||
			   pixmp->pixelformat == V4L2_PIX_FMT_NV21M) {
			pfmt[0].sizeimage = output_size;
			pfmt[0].bytesperline = ALIGN(pixmp->width, 64);

			pfmt[1].sizeimage = output_size / 2;
			pfmt[1].bytesperline = ALIGN(pixmp->width, 64);
			pixmp->num_planes = 2;
		} else if (pixmp->pixelformat == V4L2_PIX_FMT_YUV420M) {
			pfmt[0].sizeimage = output_size;
			pfmt[0].bytesperline = ALIGN(pixmp->width, 64);

			pfmt[1].sizeimage = output_size / 4;
			pfmt[1].bytesperline = ALIGN(pixmp->width, 64) / 2;

			pfmt[2].sizeimage = output_size / 4;
			pfmt[2].bytesperline = ALIGN(pixmp->width, 64) / 2;
			pixmp->num_planes = 3;
		} else if (pixmp->pixelformat == V4L2_PIX_FMT_MESON_FBC08_SCATTER ||
			   pixmp->pixelformat == V4L2_PIX_FMT_MESON_FBC10_SCATTER) {
			/* FBC body is an opaque compressed blob; bytesperline
			 * has no linear meaning.  Size is amvdec_am21c_size,
			 * which encodes resolution + bit depth via block count.
			 */
			bool is_10bit = pixmp->pixelformat ==
					V4L2_PIX_FMT_MESON_FBC10_SCATTER;

			pfmt[0].sizeimage = amvdec_am21c_size(pixmp->width,
							      pixmp->height,
							      is_10bit);
			pfmt[0].bytesperline = 0;
			pixmp->num_planes = 1;
		}
	}

	if (pixmp->field == V4L2_FIELD_ANY)
		pixmp->field = V4L2_FIELD_NONE;

	return fmt_out;
}

static int vdec_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    vdec_fmt_out_hw_unsafe(sess, f->fmt.pix_mp.pixelformat))
		return -EINVAL;

	vdec_try_fmt_common(sess, sess->core->platform->num_formats, f);

	return 0;
}

static int vdec_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	struct v4l2_pix_format_mplane *pixmp = &f->fmt.pix_mp;

	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		pixmp->pixelformat = sess->pixfmt_cap;
	else if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		pixmp->pixelformat = sess->fmt_out->pixfmt;

	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		/* KI-170: coded size; the visible size is G_SELECTION's */
		spin_lock(&sess->size_lock);
		vdec_cap_coded_size(sess, sess->pixfmt_cap,
				    &pixmp->width, &pixmp->height);
		spin_unlock(&sess->size_lock);
		pixmp->colorspace = sess->colorspace;
		pixmp->ycbcr_enc = sess->ycbcr_enc;
		pixmp->quantization = sess->quantization;
		pixmp->xfer_func = sess->xfer_func;
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		pixmp->width = sess->width;
		pixmp->height = sess->height;
		pixmp->colorspace = sess->colorspace;
		pixmp->ycbcr_enc = sess->ycbcr_enc;
		pixmp->quantization = sess->quantization;
		pixmp->xfer_func = sess->xfer_func;
	}

	vdec_try_fmt_common(sess, sess->core->platform->num_formats, f);

	return 0;
}

/*
 * Whether S_FMT(OUTPUT) may pick another codec.  Not while OUTPUT has buffers:
 * they were sized for the old one, and it may be decoding them.  Not while
 * CAPTURE streams either: an OUTPUT STREAMOFF during a drain leaves the engine
 * and its works running until CAPTURE stops (vdec_stop_streaming()), and they
 * would go on in the new codec, with no reference on the old one's module.
 *
 * CAPTURE buffers that are only allocated do not count: Chromium stops both
 * queues, frees OUTPUT and sets the next codec before it frees CAPTURE.
 */
static bool vdec_codec_change_ok(struct amvdec_session *sess)
{
	return !vb2_is_busy(v4l2_m2m_get_src_vq(sess->m2m_ctx)) &&
	       !vb2_is_streaming(v4l2_m2m_get_dst_vq(sess->m2m_ctx));
}

/*
 * The calls that come with core->lock and not with sess->lock, which is the
 * lock of the queues: START, STOP and S_FMT.  Without it they can come in the
 * middle of a stop of the queues in another thread.  The order is core->lock,
 * then sess->lock.
 *
 * The V4L2 core asked whether the device is still there before this waited.
 * An unbind in between has switched the engine off, but not the queues.
 */
static int vdec_lock_session(struct amvdec_session *sess)
{
	if (mutex_lock_interruptible(&sess->lock))
		return -ERESTARTSYS;

	if (READ_ONCE(sess->core->unbound)) {
		mutex_unlock(&sess->lock);
		return -ENODEV;
	}

	return 0;
}

static int vdec_set_fmt(struct amvdec_session *sess, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pixmp = &f->fmt.pix_mp;
	u32 num_formats = sess->core->platform->num_formats;
	const struct amvdec_format *fmt_out;
	struct v4l2_pix_format_mplane orig_pixmp;
	struct v4l2_format format;
	u32 pixfmt_out = 0, pixfmt_cap = 0;

	orig_pixmp = *pixmp;

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    vdec_fmt_out_hw_unsafe(sess, pixmp->pixelformat))
		return -EINVAL;

	fmt_out = vdec_try_fmt_common(sess, num_formats, f);
	if (!fmt_out)
		return -EINVAL;

	if (fmt_out != sess->fmt_out && !vdec_codec_change_ok(sess))
		return -EBUSY;

	/*
	 * The canvases and the motion vectors of a running stateless decoder
	 * have the size of the format.  Its client stops the queue to change
	 * it; a stateful one goes by the stream, see vdec_set_size().
	 */
	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    vdec_stateless_fixed_size(sess) && sess->streamon_out &&
	    (pixmp->width != sess->width || pixmp->height != sess->height))
		return -EBUSY;

	if (fmt_out != sess->fmt_out && !vdec_codec_get(fmt_out))
		return -ENODEV;

	if (fmt_out != sess->fmt_out) {
		sess->stream_width = 0;
		/* the headers kept are of the other codec */
		sess->ps_len = 0;
	}

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		pixfmt_out = pixmp->pixelformat;
		pixfmt_cap = sess->pixfmt_cap;
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		pixfmt_cap = pixmp->pixelformat;
		pixfmt_out = sess->fmt_out->pixfmt;
	}

	memset(&format, 0, sizeof(format));

	format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	format.fmt.pix_mp.pixelformat = pixfmt_out;
	format.fmt.pix_mp.width = orig_pixmp.width;
	format.fmt.pix_mp.height = orig_pixmp.height;
	vdec_try_fmt_common(sess, num_formats, &format);

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		vdec_set_size(sess, format.fmt.pix_mp.width,
			      format.fmt.pix_mp.height);
		sess->colorspace = pixmp->colorspace;
		sess->ycbcr_enc = pixmp->ycbcr_enc;
		sess->quantization = pixmp->quantization;
		sess->xfer_func = pixmp->xfer_func;
		sess->src_buffer_size = pixmp->plane_fmt[0].sizeimage;
	}

	/* Update fmt_out before capture re-validation so
	 * vdec_try_fmt_common checks pixfmt_cap against the
	 * new codec's supported capture formats, not the old one's.
	 */
	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		/* a new stream: its first header raises the event again */
		sess->cap_set_up = false;
		if (fmt_out != sess->fmt_out)
			vdec_codec_put(sess->fmt_out);
		sess->fmt_out = fmt_out;
		vdec_dbg_log_event(sess->core, VDEC_EVT_S_FMT_OUT, 0,
				   pixfmt_out);
		/*
		 * KI-171: a client may size CAPTURE from this before the
		 * first SOURCE_CHANGE; report the codec's pre-header minimum.
		 */
		if (sess->ctrl_min_buf_capture &&
		    (fmt_out->slots_min_capture || fmt_out->prehdr_min_capture))
			v4l2_ctrl_s_ctrl(sess->ctrl_min_buf_capture,
					 vdec_min_capture(fmt_out));
	}

	memset(&format, 0, sizeof(format));

	format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	format.fmt.pix_mp.pixelformat = pixfmt_cap;
	format.fmt.pix_mp.width = orig_pixmp.width;
	format.fmt.pix_mp.height = orig_pixmp.height;
	vdec_try_fmt_common(sess, num_formats, &format);

	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		vdec_cap_propose(sess, format.fmt.pix_mp.pixelformat,
				 format.fmt.pix_mp.width,
				 format.fmt.pix_mp.height);
	else
		vdec_set_size(sess, format.fmt.pix_mp.width,
			      format.fmt.pix_mp.height);

	/* Always update pixfmt_cap from the re-validated capture format.
	 * When S_FMT(OUTPUT) changes codec, the old pixfmt_cap may not
	 * be supported by the new codec (e.g. NV12M -> YUV420M for MJPEG).
	 * Not under a running CAPTURE queue: its buffers are of the old one.
	 */
	spin_lock(&sess->size_lock);
	if (!sess->streamon_cap || READ_ONCE(sess->cap_restart_owed))
		sess->pixfmt_cap = format.fmt.pix_mp.pixelformat;
	spin_unlock(&sess->size_lock);

	/* Hand back what G_FMT(CAPTURE) now reports (KI-170: coded size). */
	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		pixmp->pixelformat = sess->pixfmt_cap;
		spin_lock(&sess->size_lock);
		vdec_cap_coded_size(sess, sess->pixfmt_cap,
				    &pixmp->width, &pixmp->height);
		spin_unlock(&sess->size_lock);
		vdec_try_fmt_common(sess, num_formats, f);
	}

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		struct vb2_queue *src_vq;

		src_vq = v4l2_m2m_get_src_vq(sess->m2m_ctx);
		if (amvdec_is_stateless(sess)) {
			src_vq->supports_requests = true;
			src_vq->requires_requests = true;
			src_vq->min_queued_buffers = 0;
			if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264_SLICE ||
			    sess->fmt_out->pixfmt == V4L2_PIX_FMT_HEVC_SLICE ||
			    sess->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG2_SLICE)
				src_vq->subsystem_flags |=
					VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
			else
				src_vq->subsystem_flags &=
					~VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
		} else {
			src_vq->supports_requests = false;
			src_vq->requires_requests = false;
			src_vq->min_queued_buffers = 1;
			src_vq->subsystem_flags &=
				~VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
		}
	}

	return 0;
}

static int vdec_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	int ret;

	ret = vdec_lock_session(sess);
	if (ret)
		return ret;

	ret = vdec_set_fmt(sess, f);
	mutex_unlock(&sess->lock);
	return ret;
}

static int vdec_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	const struct vdec_platform *platform = sess->core->platform;
	const struct amvdec_format *fmt_out;

	memset(f->reserved, 0, sizeof(f->reserved));

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		unsigned int i, visible_idx = 0;

		for (i = 0; i < platform->num_formats; i++) {
			if (!format_is_visible(&platform->formats[i],
					       sess->jpeg_node,
					       sess->stateless_node))
				continue;
			if (visible_idx == f->index) {
				fmt_out = &platform->formats[i];
				f->pixelformat = fmt_out->pixfmt;
				f->flags = fmt_out->flags;
				return 0;
			}
			visible_idx++;
		}
		return -EINVAL;
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		fmt_out = sess->fmt_out;
		if (f->index >= ARRAY_SIZE(fmt_out->pixfmts_cap) ||
		    !fmt_out->pixfmts_cap[f->index])
			return -EINVAL;

		f->pixelformat = fmt_out->pixfmts_cap[f->index];
	} else {
		return -EINVAL;
	}

	return 0;
}

/*
 * HEVC-engine-formats product cap from probe-time CMA budget.  If
 * (max_w * max_h) exceeds core->hevc_engine_cma_max_pixels (or, with
 * scatter-gather FBC, core->vp9/hevc_sg_cma_max_pixels), shrink
 * both dimensions proportionally (preserve aspect) so the product
 * fits.  Operates in-place on *max_w, *max_h.  VDEC_1 codecs (H.264,
 * MPEG-1/2, MPEG-4, AVS) are not clamped here -- their CMA footprint is
 * dominated by NV12 capture only, no FBC.  MJPEG advertises an 8K HW
 * max and IS clamped, by the separate vdec_cma_clamp_mjpeg() below.
 */
static void vdec_cma_clamp_hevc_engine(struct amvdec_core *core,
				       u32 pixfmt, u32 *max_w, u32 *max_h)
{
	u64 budget = core->hevc_engine_cma_max_pixels;
	u64 product;
	u64 scale_1000;

	if (pixfmt != V4L2_PIX_FMT_VP9 && pixfmt != V4L2_PIX_FMT_HEVC)
		return;
	/*
	 * Scatter-gather FBC body (codec_hevc_fbc_sg=1) takes the FBC
	 * bodies out of CMA, but the vb2 NV12 capture buffers and the NV12
	 * shadow pool stay contiguous, so the size is still CMA-bound: on a
	 * 128 MB pool VP9 1440p fails in codec_hevc_setup_buffers. Use the
	 * per-codec scatter-gather budget instead of skipping the clamp.
	 * The cost was measured on G12A and SM1 only; GXL keeps the
	 * unclamped scatter-gather behaviour until it is measured there.
	 */
	if (codec_hevc_fbc_sg && core->platform->revision < VDEC_REVISION_G12A)
		return;
	if (codec_hevc_fbc_sg)
		budget = pixfmt == V4L2_PIX_FMT_VP9 ?
			 core->vp9_sg_cma_max_pixels :
			 core->hevc_sg_cma_max_pixels;
	if (!budget)
		return;

	product = (u64)*max_w * *max_h;
	if (product <= budget)
		return;

	/*
	 * Scale both dimensions by sqrt(budget / product), rounded down to
	 * 64 px (HEVC/VP9 SAO alignment).  int_sqrt() returns integer part;
	 * multiply numerator by 1e6 to preserve precision through the sqrt.
	 */
	scale_1000 = int_sqrt(product * 1000000 / budget);
	if (scale_1000 == 0)
		scale_1000 = 1;
	*max_w = round_down((u32)((u64)*max_w * 1000 / scale_1000), 64);
	*max_h = round_down((u32)((u64)*max_h * 1000 / scale_1000), 64);
}

/*
 * MJPEG product cap from probe-time CMA budget.  Mirror of the
 * HEVC-engine clamp but MJPEG-only (does not touch any other VDEC_1
 * codec) and uses core->mjpeg_cma_max_pixels (9 B/px planar-I420
 * budget, no FBC).  If (max_w * max_h) exceeds the budget, shrink both
 * dimensions proportionally (preserve aspect, round down to 16 px --
 * MJPEG MCU is 16x16 for 4:2:0) so the product fits.  Operates in-place.
 */
static void vdec_cma_clamp_mjpeg(struct amvdec_core *core,
				 u32 pixfmt, u32 *max_w, u32 *max_h)
{
	u64 budget = core->mjpeg_cma_max_pixels;
	u64 product;
	u64 scale_1000;

	if (!budget)
		return;
	if (pixfmt != V4L2_PIX_FMT_MJPEG)
		return;

	product = (u64)*max_w * *max_h;
	if (product <= budget)
		return;

	scale_1000 = int_sqrt(product * 1000000 / budget);
	if (scale_1000 == 0)
		scale_1000 = 1;
	*max_w = round_down((u32)((u64)*max_w * 1000 / scale_1000), 16);
	*max_h = round_down((u32)((u64)*max_h * 1000 / scale_1000), 16);
}

static int vdec_enum_framesizes(struct file *file, void *fh,
				struct v4l2_frmsizeenum *fsize)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	const struct amvdec_format *formats = sess->core->platform->formats;
	const struct amvdec_format *fmt;
	u32 num_formats = sess->core->platform->num_formats;
	u32 max_w, max_h;

	fmt = find_format(formats, num_formats, fsize->pixel_format,
			  sess->jpeg_node, sess->stateless_node);
	/*
	 * A raw (CAPTURE) fourcc reports the sizes of the coded format set on
	 * OUTPUT (stateful decoder spec, VIDIOC_ENUM_FRAMESIZES); codec2 asks
	 * with the CAPTURE fourcc and fell back to a guessed profile on -EINVAL.
	 */
	if (!fmt && sess->fmt_out &&
	    vdec_supports_pixfmt_cap(sess->fmt_out, fsize->pixel_format))
		fmt = sess->fmt_out;
	if (!fmt || fsize->index)
		return -EINVAL;

	max_w = fmt->max_width;
	max_h = fmt->max_height;
	vdec_cma_clamp_hevc_engine(sess->core, fmt->pixfmt, &max_w, &max_h);
	vdec_cma_clamp_mjpeg(sess->core, fmt->pixfmt, &max_w, &max_h);

	fsize->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;

	fsize->stepwise.min_width = fmt->min_width ? fmt->min_width : 256;
	fsize->stepwise.max_width = max_w;
	fsize->stepwise.step_width = 1;
	fsize->stepwise.min_height = fmt->min_height ? fmt->min_height : 144;
	fsize->stepwise.max_height = max_h;
	fsize->stepwise.step_height = 1;

	return 0;
}

/* The client has read the last source change, or did not ask for the event */
static bool vdec_src_change_read(struct amvdec_session *sess)
{
	struct v4l2_subscribed_event *sev;
	unsigned long flags;
	bool read;

	spin_lock(&sess->change_lock);
	read = sess->change_sent;
	spin_lock_irqsave(&sess->fh.vdev->fh_lock, flags);
	list_for_each_entry(sev, &sess->fh.subscribed, list)
		if (sev->type == V4L2_EVENT_SOURCE_CHANGE && sev->in_use)
			read = false;
	spin_unlock_irqrestore(&sess->fh.vdev->fh_lock, flags);
	spin_unlock(&sess->change_lock);
	return read;
}

/*
 * DEC_CMD_START as the answer to a source change (dev-decoder.rst, "Capture
 * Setup", step 6): the client found that its CAPTURE buffers do for the new
 * size and left the queue on.  FFmpeg does that when G_FMT gives what it had.
 * A START that crossed the event is not meant for it, as the client may still
 * stop CAPTURE, which would lose the pictures decoded until then.
 *
 * A STOP that the client sent before it read the event stays in force: the
 * drain waits for this answer.
 */
static bool vdec_start_answers_change(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	struct vb2_buffer *vb;
	unsigned long flags;
	int lasts = 0;
	u32 min;

	lockdep_assert_held(&sess->lock);

	if (READ_ONCE(sess->status) == STATUS_NEEDS_RESUME &&
	    sess->streamon_out && sess->streamon_cap &&
	    READ_ONCE(sess->cap_restart_owed) && !READ_ONCE(sess->aborted) &&
	    vdec_src_change_read(sess)) {
		min = v4l2_ctrl_g_ctrl(sess->ctrl_min_buf_capture);
		if (vb2_get_num_buffers(dst_vq) < min ||
		    !amvdec_cap_bufs_fit(sess, sess->stream_width,
					 sess->stream_height)) {
			dev_info(sess->core->dev,
				 "START after a source change: %ux%u needs %u or larger CAPTURE buffers, there are %u: waiting for new ones\n",
				 sess->stream_width, sess->stream_height, min,
				 vb2_get_num_buffers(dst_vq));
			return false;
		}

		WRITE_ONCE(sess->change_sent, false);
		/* also takes back a LAST buffer that is still owed */
		vdec_cap_restart_done(sess);

		/* no LAST from here on; is one on its way to the client? */
		spin_lock(&sess->change_lock);
		sess->start_answer = true;
		atomic_set(&sess->last_owed, 0);
		spin_lock_irqsave(&dst_vq->done_lock, flags);
		list_for_each_entry(vb, &dst_vq->done_list, done_entry)
			if (to_vb2_v4l2_buffer(vb)->flags & V4L2_BUF_FLAG_LAST)
				lasts++;
		/* those from before a seek are counted already */
		if (lasts > sess->old_lasts)
			sess->last_passed = true;
		spin_unlock_irqrestore(&dst_vq->done_lock, flags);
		spin_unlock(&sess->change_lock);
		/* a LAST sent just before that has marked it stopped again */
		v4l2_m2m_clear_state(sess->m2m_ctx);

		/*
		 * As at a STREAMOFF: VP9 marks the references that a picture
		 * of the new size still needs, and buffers the codec holds go
		 * back to the queue.
		 */
		if (codec_ops->capture_stop)
			codec_ops->capture_stop(sess);

		sess->sequence_cap = 0;
		vb2_clear_last_buffer_dequeued(dst_vq);
		vdec_start_answer_resume(sess);
		return true;
	}

	return false;
}

/*
 * No start or stop command while a drain is in progress (dev-decoder.rst,
 * Drain): its work would go on into the new input, and a start could free what
 * it uses.  An aborted session sends no LAST buffer that could end the drain.
 *
 * sess->lock held.
 */
static bool vdec_drain_in_progress(struct amvdec_session *sess)
{
	return sess->draining && !READ_ONCE(sess->aborted);
}

static int
vdec_decoder_cmd(struct file *file, void *fh, struct v4l2_decoder_cmd *cmd)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	struct device *dev = sess->core->dev;
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, fh, cmd);
	if (ret)
		return ret;

	if (cmd->cmd == V4L2_DEC_CMD_START) {
		struct vb2_queue *dst_vq;

		vdec_dbg_log_event(sess->core, VDEC_EVT_DEC_CMD_START, 0, 0);
		ret = vdec_lock_session(sess);
		if (ret)
			return ret;

		if (!amvdec_is_stateless(sess) &&
		    vdec_start_answers_change(sess)) {
			sess->drained = false;
			mutex_unlock(&sess->lock);
			return 0;
		}
		if (vdec_drain_in_progress(sess)) {
			mutex_unlock(&sess->lock);
			return -EBUSY;
		}
		sess->draining = false;
		sess->drained = false;
		if (sess->drain_carried) {
			/* its LAST may wait already: not of the new input */
			sess->drain_carried = false;
			WRITE_ONCE(sess->drain_cancel, true);
			wake_up(&sess->esparser_queue_done_wq);
			cancel_work_sync(&sess->drain_work);
			WRITE_ONCE(sess->drain_cancel, false);
			sess->old_lasts = atomic_read(&sess->drain_lasts);
		}
		v4l2_m2m_clear_state(sess->m2m_ctx);
		/*
		 * The watchdog did not run since the stop: count from now. Not
		 * before the first input, where zero keeps it from counting,
		 * nor for a START without a STOP: repeated, it would put the
		 * abort off for ever.
		 */
		if (sess->should_stop && sess->last_irq_jiffies)
			sess->last_irq_jiffies = get_jiffies_64();
		sess->should_stop = 0;
		/* Full barrier: seen before any buffer queued from now on. */
		atomic_inc_return(&sess->start_cmds);
		sess->eos_pending = false;
		sess->eos_fed = false;
		atomic_set(&sess->drain_deferred, 0);
		atomic_set(&sess->stop_deferred, 0);
		atomic_set(&sess->stop_src, -1);
		sess->aborted = 0;

		/*
		 * KI-109: clear the CAPTURE queue's sticky
		 * last_buffer_dequeued flag set by vb2 when userspace
		 * DQBUFed the V4L2_BUF_FLAG_LAST buffer from the prior
		 * DEC_CMD_STOP drain.  v4l2_m2m_clear_state above clears
		 * m2m_ctx state but NOT the vb2 sticky flag, leaving the
		 * CAPTURE queue wedged: every subsequent DQBUF returns
		 * -EPIPE per vb2-core.c __vb2_get_done_vb.  Matches the
		 * BSP aml_vcodec_dec.c::V4L2_DEC_CMD_START one-liner.
		 */
		dst_vq = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
		if (dst_vq)
			vb2_clear_last_buffer_dequeued(dst_vq);

		/*
		 * If drain_finalize halted the firmware (KI-VDEC-ARCH-001),
		 * un-halt it so the next queued input buffer can resume
		 * decode in the same session without STREAMOFF->STREAMON.
		 * HEVC-engine codecs (VP9, HEVC) restart here, as before.  A
		 * VDEC_1 session (H.264) restarts only once there is input to
		 * decode -- here if OUTPUT buffers are already waiting, else in
		 * vdec_vb2_buf_queue() -- because clients send START after
		 * every drain, including right before they close, and a
		 * restarted H.264 firmware parks running at the last MB.
		 */
		vdec_resume_halted_firmware(sess, false);

		/*
		 * Re-schedule esparser_queue_work so any OUTPUT buffers
		 * still in the m2m rdy_queue (queued by userspace but not
		 * yet consumed by esparser before drain -- e.g. VIFIFO
		 * filled up while firmware was halting) get pushed through
		 * now that firmware is resumed.  Without this, the V4L2
		 * stateful decoder spec contract for DEC_CMD_START "resume
		 * without STREAMOFF" breaks: stuck OUTPUT buffers never
		 * transition to DONE, userspace can never DQBUF or re-QBUF
		 * them, and decode stalls with no visible error.  Stateless
		 * decoders don't use the esparser_queue_work path, so this
		 * is a no-op for them.
		 */
		if (!amvdec_is_stateless(sess) &&
		    READ_ONCE(sess->status) >= STATUS_INIT)
			schedule_work(&sess->esparser_queue_work);
		mutex_unlock(&sess->lock);
		return 0;
	}

	/* Should not happen */
	if (cmd->cmd != V4L2_DEC_CMD_STOP)
		return -EINVAL;

	dev_dbg(dev, "Received V4L2_DEC_CMD_STOP\n");

	vdec_dbg_log_event(sess->core, VDEC_EVT_DEC_CMD_STOP, 0, 0);
	/* vdec_start_streaming() has the lock: it sees the flag, or we CAPTURE */
	ret = vdec_lock_session(sess);
	if (ret)
		return ret;

	if (vdec_drain_in_progress(sess)) {
		mutex_unlock(&sess->lock);
		return -EBUSY;
	}
	/*
	 * Stopped already.  Until a start command DQBUF gives -EPIPE, so the
	 * client could not take the LAST buffer of one more drain.
	 */
	if ((sess->drained || sess->drain_carried) &&
	    !READ_ONCE(sess->aborted)) {
		mutex_unlock(&sess->lock);
		return 0;
	}

	sess->should_stop = 1;
	if (!(sess->streamon_out & sess->streamon_cap)) {
		/*
		 * KI-192: a STOP between SOURCE_CHANGE and CAPTURE STREAMON
		 * (gst does this on a short stream) must not be lost. Without
		 * the EOS sequence the firmware cannot finish the last picture
		 * and the H.264 stall check aborts the session. Run it when
		 * CAPTURE resumes. Before any OUTPUT STREAMON there is no
		 * stream to stop.
		 */
		if (sess->streamon_out)
			atomic_set(&sess->stop_deferred, 1);
		mutex_unlock(&sess->lock);
		return 0;
	}
	/*
	 * In the same turn: a STREAMOFF in between would find no drain to
	 * cancel, and the drain would then start with the queue off.
	 */
	vdec_stop_begin(sess);
	mutex_unlock(&sess->lock);
	return 0;
}

/*
 * The DEC_CMD_STOP work once both queues stream: queue the codec's EOS
 * sequence and start drain_work. Called from vdec_decoder_cmd(), or from the
 * CAPTURE resume for a STOP that came before it (stop_deferred). sess->lock
 * held, which is the lock of both queues.
 */
static void vdec_stop_begin(struct amvdec_session *sess)
{
	struct amvdec_codec_ops *codec_ops = sess->fmt_out->codec_ops;

	lockdep_assert_held(&sess->lock);

	sess->draining = true;

	/*
	 * For codecs that use eos_sequence (e.g. H.264), push the EOS
	 * bitstream token into the esparser now so the firmware starts
	 * flushing.  For codecs with an active drain() callback (e.g.
	 * MPEG1/2), drain_work sends EOS itself -- do NOT send it here.
	 *
	 * NEVER call vdec_wait_inactive() or codec_ops->drain() here.
	 * Blocking in this ioctl prevents userspace from running its
	 * DQBUF/QBUF loop, which starves the firmware of canvas buffers.
	 * A stalled firmware never delivers its last frame, causing
	 * permanent 1-frame EOS loss (89/90 frames).  All drain work
	 * happens asynchronously in drain_work below.
	 */
	/*
	 * VP9 on GXL: the EOS sentinel (0x55555555 AMLV) races with
	 * decode -- the firmware's AMLV search between frames finds the
	 * sentinel mid-stream, causing spurious VP9_EOS (0xf2) and frame
	 * loss.  GXL VP9 relies on the flush_output sentinel injection
	 * instead, which runs after all frames are decoded.  G12A+ is
	 * fast enough that the sentinel is consumed after all real frames.
	 *
	 * All other codecs (H.264, MPEG1/2, etc.) need eos_sequence
	 * injected unconditionally -- their sequences are codec-specific
	 * EOS markers, not the VP9 AMLV sentinel, and the firmware drain
	 * depends on them on every platform.
	 */
	if (codec_ops->eos_sequence) {
		bool vp9_gxl_skip =
			sess->fmt_out->pixfmt == V4L2_PIX_FMT_VP9 &&
			sess->core->platform->revision < VDEC_REVISION_G12A;

		if (!vp9_gxl_skip) {
			u32 len;
			const u8 *data = codec_ops->eos_sequence(&len);

			/*
			 * The EOS sequence must enter the VIFIFO after every
			 * access unit queued before STOP: one fed behind it is
			 * never decoded (the firmware parks at EOS with the
			 * frame still in the FIFO).  Under sess->lock -- what
			 * esparser_queue_all_src() holds across its feed --
			 * send it now if no src buffer is waiting, else leave
			 * it to the feed, which sends it right after the last
			 * one (KI-172).  Lock order core->lock (ioctl) ->
			 * sess->lock, as STREAMOFF already takes them.
			 */
			if (v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx)) {
				sess->eos_pending = true;
				schedule_work(&sess->esparser_queue_work);
			} else {
				/*
				 * A client may send STOP again in the same
				 * drain, after a change of size for example.
				 */
				if (!sess->eos_fed)
					sess->eos_fed =
						esparser_queue_eos(sess->core,
								   data,
								   len) >= 0;
				if (codec_ops->eos_queued)
					codec_ops->eos_queued(sess);
			}
			sess->last_irq_jiffies = get_jiffies_64();
		}
	}

	/* Input queued from now on belongs behind the drain. */
	if (codec_ops->stop_holds_feed)
		atomic_set(&sess->stop_src,
			   v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx));

	schedule_work(&sess->drain_work);
}

static int vdec_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static int vdec_g_pixelaspect(struct file *file, void *fh, int type,
			      struct v4l2_fract *f)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);

	/* VIDIOC_CROPCAP asks with the single-planar type, whatever the node is */
	if (type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	*f = sess->pixelaspect;
	return 0;
}

/*
 * KI-170: the visible rectangle of the CAPTURE queue.  G_FMT(CAPTURE) reports
 * the coded size the hardware writes; COMPOSE/CROP report the picture inside
 * it, and the BOUNDS/PADDED targets the coded size.  The V4L2 core hands a
 * multi-planar driver the single-planar buffer type here.
 */
static int vdec_g_selection(struct file *file, void *fh,
			    struct v4l2_selection *s)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	u32 coded_w, coded_h, width, height;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	spin_lock(&sess->size_lock);
	vdec_cap_coded_size(sess, sess->pixfmt_cap, &coded_w, &coded_h);
	width = sess->width;
	height = sess->height;
	spin_unlock(&sess->size_lock);

	s->r.left = 0;
	s->r.top = 0;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		s->r.width = width;
		s->r.height = height;
		break;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.width = coded_w;
		s->r.height = coded_h;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

/*
 * Count the decoded frames the client takes (vdec_h264_restart_decode):
 * a frame done but not yet dequeued when the client stops CAPTURE is
 * lost to it, and a restart must deliver it again.
 */
static int vdec_dqbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	int ret = v4l2_m2m_ioctl_dqbuf(file, fh, buf);

	if (!ret && buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    !(buf->flags & (V4L2_BUF_FLAG_ERROR | V4L2_BUF_FLAG_LAST)))
		sess->dst_dequeued++;

	if (!ret && buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    buf->flags & V4L2_BUF_FLAG_LAST) {
		struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(sess->m2m_ctx);

		if (sess->old_lasts) {
			/* from before a seek: pictures of the new input follow */
			sess->old_lasts--;
			atomic_dec_if_positive(&sess->drain_lasts);
			vb2_clear_last_buffer_dequeued(dst_vq);
		} else if (sess->last_passed) {
			/* of a source change that a start command answered */
			sess->last_passed = false;
			vb2_clear_last_buffer_dequeued(dst_vq);
		} else if (atomic_dec_if_positive(&sess->drain_lasts) >= 0) {
			/* not so at any other source change: the drain goes on */
			sess->draining = false;
			sess->drain_carried = false;
			sess->drained = true;
		}
	}
	return ret;
}

static const struct v4l2_ioctl_ops vdec_ioctl_ops = {
	.vidioc_querycap = vdec_querycap,
	.vidioc_enum_fmt_vid_cap = vdec_enum_fmt,
	.vidioc_enum_fmt_vid_out = vdec_enum_fmt,
	.vidioc_s_fmt_vid_cap_mplane = vdec_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = vdec_s_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vdec_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = vdec_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = vdec_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = vdec_try_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_dqbuf = vdec_dqbuf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_enum_framesizes = vdec_enum_framesizes,
	.vidioc_subscribe_event = vdec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = vdec_decoder_cmd,
	.vidioc_g_pixelaspect = vdec_g_pixelaspect,
	.vidioc_g_selection = vdec_g_selection,
};

/*
 * Stateless Request-API decoder ioctl ops: omits stateful-only decoder_cmd
 * (STOP/START drain) and EOS/SOURCE_CHANGE events so v4l2-compliance
 * classifies the node cleanly as a STATELESS_DECODER.
 */
static const struct v4l2_ioctl_ops vdec_stateless_ioctl_ops = {
	.vidioc_querycap = vdec_querycap,
	.vidioc_enum_fmt_vid_cap = vdec_enum_fmt,
	.vidioc_enum_fmt_vid_out = vdec_enum_fmt,
	.vidioc_s_fmt_vid_cap_mplane = vdec_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = vdec_s_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vdec_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = vdec_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = vdec_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = vdec_try_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_remove_bufs = v4l2_m2m_ioctl_remove_bufs,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_enum_framesizes = vdec_enum_framesizes,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_g_pixelaspect = vdec_g_pixelaspect,
	.vidioc_g_selection = vdec_g_selection,
};

static int m2m_queue_init(void *priv, struct vb2_queue *src_vq,
			  struct vb2_queue *dst_vq)
{
	struct amvdec_session *sess = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->ops = &vdec_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	/*
	 * Clients may ask for more than the contiguous pool holds and get
	 * -ENOMEM. The fallback to the page allocator is then above its order
	 * limit, which would splat: a client must not be able to do that.
	 */
	src_vq->dma_attrs = DMA_ATTR_NO_WARN;
	src_vq->drv_priv = sess;
	src_vq->buf_struct_size = sizeof(struct dummy_buf);
	src_vq->min_queued_buffers = sess->stateless_node ? 0 : 1;
	src_vq->supports_requests = sess->stateless_node;
	src_vq->requires_requests = sess->stateless_node;
	src_vq->dev = sess->core->dev;
	src_vq->lock = &sess->lock;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->ops = &vdec_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->dma_attrs = DMA_ATTR_NO_WARN;
	dst_vq->drv_priv = sess;
	dst_vq->buf_struct_size = sizeof(struct dummy_buf);
	dst_vq->min_queued_buffers = 1;
	dst_vq->dev = sess->core->dev;
	dst_vq->lock = &sess->lock;
	return vb2_queue_init(dst_vq);
}

static int vdec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct amvdec_session *sess =
		container_of(ctrl->handler, struct amvdec_session, ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_MESON_VDEC_DECODE_TIMEOUT:
		sess->decode_timeout_ms = ctrl->val;
		dev_dbg(sess->core->dev, "decode_timeout_ms set to %u\n",
			sess->decode_timeout_ms);
		return 0;
	case V4L2_CID_MESON_VDEC_ERROR_POLICY:
		sess->error_proc_policy = ctrl->val;
		dev_dbg(sess->core->dev, "error_proc_policy set to 0x%x\n",
			sess->error_proc_policy);
		return 0;
	case V4L2_CID_MESON_VDEC_FAST_OUTPUT:
		sess->fast_output_enable = ctrl->val;
		return 0;
	case V4L2_CID_MESON_VDEC_I_ONLY:
		/* stored via ctrl framework, read by codec at start */
		return 0;
	case V4L2_CID_MESON_VDEC_MAX_ALLOC_BUFS:
		sess->max_alloc_buf_count = ctrl->val;
		break;
	case V4L2_CID_MESON_VDEC_DPB_MARGIN:
		sess->reorder_dpb_size_margin = ctrl->val;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct v4l2_ctrl_ops vdec_ctrl_ops = {
	.s_ctrl = vdec_s_ctrl,
};

/*
 * A stream's coded size comes from its SPS, not from the OUTPUT format:
 * vdec_try_fmt() clamps the format to the platform's min/max, but the SPS
 * still carries the real size and the firmware decodes whatever it says.
 * Refuse a size the platform table does not cover, so a stream below the
 * floor (SM1 H.264: 176 wide, 4-MB-wide pictures decode wrong) fails
 * cleanly instead of producing wrong pictures.  Only checked when the
 * session's OUTPUT format is the codec the SPS belongs to.
 */
static bool vdec_stateless_size_ok(struct v4l2_ctrl *ctrl, u32 pixfmt,
				   u32 width, u32 height)
{
	struct amvdec_session *sess =
		container_of(ctrl->handler, struct amvdec_session, ctrl_handler);
	const struct amvdec_format *fmt = sess->fmt_out;

	if (!fmt || fmt->pixfmt != pixfmt)
		return true;
	if ((fmt->min_width && width < fmt->min_width) ||
	    (fmt->min_height && height < fmt->min_height) ||
	    (fmt->max_width && width > fmt->max_width) ||
	    (fmt->max_height && height > fmt->max_height)) {
		dev_dbg(sess->core->dev,
			"stateless: SPS size %ux%u outside %ux%u..%ux%u, refused\n",
			width, height, fmt->min_width, fmt->min_height,
			fmt->max_width, fmt->max_height);
		return false;
	}
	return true;
}

static int vdec_stateless_try_ctrl(struct v4l2_ctrl *ctrl)
{
	switch (ctrl->id) {
	case V4L2_CID_STATELESS_H264_SPS: {
		const struct v4l2_ctrl_h264_sps *sps = ctrl->p_new.p_h264_sps;
		u32 w = (sps->pic_width_in_mbs_minus1 + 1) * 16;
		u32 h = (sps->pic_height_in_map_units_minus1 + 1) * 16 *
			((sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ? 1 : 2);

		/* VDEC_1 H.264 supports 8-bit 4:2:0 and 4:0:0 (monochrome);
		 * reject 10-bit, 4:2:2/4:4:4, and High 4:4:4 lossless bypass.
		 */
		if (sps->bit_depth_luma_minus8 != 0 ||
		    sps->bit_depth_chroma_minus8 != 0 ||
		    sps->chroma_format_idc > 1 ||
		    (sps->flags & V4L2_H264_SPS_FLAG_QPPRIME_Y_ZERO_TRANSFORM_BYPASS))
			return -EINVAL;
		if (!vdec_stateless_size_ok(ctrl, V4L2_PIX_FMT_H264_SLICE, w, h))
			return -EINVAL;
		break;
	}
	case V4L2_CID_STATELESS_HEVC_SPS: {
		const struct v4l2_ctrl_hevc_sps *sps = ctrl->p_new.p_hevc_sps;

		/* Linear NV12 path supports 8-bit 4:2:0 Main / Main Still. */
		if (sps->bit_depth_luma_minus8 != 0 ||
		    sps->bit_depth_chroma_minus8 != 0 ||
		    sps->chroma_format_idc != 1)
			return -EINVAL;
		if (!vdec_stateless_size_ok(ctrl, V4L2_PIX_FMT_HEVC_SLICE,
					    sps->pic_width_in_luma_samples,
					    sps->pic_height_in_luma_samples))
			return -EINVAL;
		break;
	}
	case V4L2_CID_STATELESS_VP9_FRAME: {
		const struct v4l2_ctrl_vp9_frame *frame = ctrl->p_new.p_vp9_frame;

		/* Linear NV12 path supports 8-bit 4:2:0 Profile 0 only. */
		if (frame->profile != 0 || frame->bit_depth != 8)
			return -EINVAL;
		break;
	}
	default:
		break;
	}
	return 0;
}

static int vdec_stateless_s_ctrl(struct v4l2_ctrl *ctrl)
{
	return 0;
}

static const struct v4l2_ctrl_ops vdec_stateless_ctrl_ops = {
	.try_ctrl = vdec_stateless_try_ctrl,
	.s_ctrl = vdec_stateless_s_ctrl,
};

static const struct v4l2_ctrl_config vdec_decode_timeout_ctrl = {
	.ops = &vdec_ctrl_ops,
	.id = V4L2_CID_MESON_VDEC_DECODE_TIMEOUT,
	.name = "Decode Timeout (ms)",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0,
	.max = DECODE_TIMEOUT_MAX,
	.step = 1,
	.def = DECODE_TIMEOUT_DEFAULT,
};

static const struct v4l2_ctrl_config vdec_error_policy_ctrl = {
	.ops = &vdec_ctrl_ops,
	.id = V4L2_CID_MESON_VDEC_ERROR_POLICY,
	.name = "Error Processing Policy",
	.type = V4L2_CTRL_TYPE_BITMASK,
	.max = ERROR_PROC_POLICY_MAX,
	.def = ERROR_PROC_POLICY_DEFAULT,
};

static const struct v4l2_ctrl_config vdec_ctrl_i_only = {
	.ops	= &vdec_ctrl_ops,
	.id	= V4L2_CID_MESON_VDEC_I_ONLY,
	.name	= "I-Frame Only Decode",
	.type	= V4L2_CTRL_TYPE_BOOLEAN,
	.min	= 0,
	.max	= 1,
	.step	= 1,
	.def	= 0,
};

/*
 * The value of a control must be one the driver accepts, also before anything
 * was set.  The core's default SPS is 0x0, which vdec_stateless_size_ok()
 * refuses, so start from 176x144, a size every platform decodes.
 */
static const struct v4l2_ctrl_h264_sps vdec_def_h264_sps = {
	.chroma_format_idc = 1,
	.pic_width_in_mbs_minus1 = 176 / 16 - 1,
	.pic_height_in_map_units_minus1 = 144 / 16 - 1,
	.flags = V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY,
};

static const struct v4l2_ctrl_hevc_sps vdec_def_hevc_sps = {
	.pic_width_in_luma_samples = 176,
	.pic_height_in_luma_samples = 144,
	.chroma_format_idc = 1,
};

static int vdec_init_ctrls(struct amvdec_session *sess)
{
	struct v4l2_ctrl_handler *ctrl_handler = &sess->ctrl_handler;
	int ret;

	ret = v4l2_ctrl_handler_init(ctrl_handler, 8);
	if (ret)
		return ret;

	/*
	 * V4L2_CID_MIN_BUFFERS_FOR_CAPTURE is a stateful-decoder control that
	 * informs userspace about the DPB size requirement.  JPEG and stateless
	 * decoders manage buffers in userspace, so the control must be absent
	 * (v4l2-compliance enforces this on JPEG_DECODER and STATELESS_DECODER).
	 */
	if (!sess->jpeg_node && !sess->stateless_node) {
		sess->ctrl_min_buf_capture =
			v4l2_ctrl_new_std(ctrl_handler, NULL,
					  V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
					  1, 32, 1, 1);
		/*
		 * H.264 only, read when the decoder starts.  The firmware puts
		 * the pictures in display order or hands each out as soon as it
		 * is decoded, so the one delay to choose is none.
		 */
		sess->ctrl_display_delay_enable =
			v4l2_ctrl_new_std(ctrl_handler, NULL,
					  V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE,
					  0, 1, 1, 0);
		v4l2_ctrl_new_std(ctrl_handler, NULL,
				  V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY,
				  0, 0, 1, 0);
	}

	v4l2_ctrl_new_custom(ctrl_handler, &vdec_decode_timeout_ctrl, NULL);
	v4l2_ctrl_new_custom(ctrl_handler, &vdec_error_policy_ctrl, NULL);
	sess->ctrl_i_only =
		v4l2_ctrl_new_custom(ctrl_handler, &vdec_ctrl_i_only, NULL);
	v4l2_ctrl_new_custom(ctrl_handler, &(struct v4l2_ctrl_config){
		.ops = &vdec_ctrl_ops,
		.id = V4L2_CID_MESON_VDEC_MAX_ALLOC_BUFS,
		.name = "Max Allocated Buffers",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min = 0, .max = 64, .step = 1, .def = 0,
	}, NULL);

	v4l2_ctrl_new_custom(ctrl_handler, &(struct v4l2_ctrl_config){
		.ops = &vdec_ctrl_ops,
		.id = V4L2_CID_MESON_VDEC_DPB_MARGIN,
		.name = "DPB Size Margin",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min = 0, .max = 32, .step = 1, .def = 7,
	}, NULL);

	v4l2_ctrl_new_custom(ctrl_handler, &(struct v4l2_ctrl_config){
		.id = V4L2_CID_MESON_VDEC_VP9_SHOW_EXISTING,
		.name = "VP9 Shows Existing Frames",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.flags = V4L2_CTRL_FLAG_READ_ONLY,
		.min = 1, .max = 1, .step = 1, .def = 1,
	}, NULL);

	/* Only register stateless controls on the stateless decoder node */
	if (sess->stateless_node) {
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_MPEG2_SEQUENCE,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_MPEG2_PICTURE,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_MPEG2_QUANTISATION,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));

		/* H.264 stateless control set (V4L2 Request API).
		 * Required by codec_h264_lc.c which calls
		 * v4l2_ctrl_find() for SPS/PPS/SCALING_MATRIX/SLICE_PARAMS/
		 * DECODE_PARAMS at decode time. Without these registered,
		 * userspace S_EXT_CTRLS fails with EINVAL and the firmware
		 * never boots (no QBUF-with-request -> no device_run -> no
		 * MBOX1). H264_PRED_WEIGHTS is conditional (weighted_pred
		 * only) -- driver allocates it on demand per session. */
		v4l2_ctrl_new_std_compound(ctrl_handler, &vdec_stateless_ctrl_ops,
					   V4L2_CID_STATELESS_H264_SPS,
					   v4l2_ctrl_ptr_create((void *)&vdec_def_h264_sps),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_H264_PPS,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_H264_SCALING_MATRIX,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_H264_SLICE_PARAMS,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_H264_DECODE_PARAMS,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		/* Set by slice-based userspace with every SLICE_PARAMS. */
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_H264_PRED_WEIGHTS,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		/*
		 * Slice-based only: the firmware moves the VLD past the slice
		 * header with vrd, which needs slice_params->header_bit_size,
		 * and userspace sends SLICE_PARAMS only in slice-based mode.
		 */
		v4l2_ctrl_new_std_menu(ctrl_handler, NULL,
				       V4L2_CID_STATELESS_H264_DECODE_MODE,
				       V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
				       0,
				       V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED);
		/*
		 * Annex B only: the VDEC_1 VLD finds a slice by scanning for
		 * the 00 00 01 start code, so a buffer without one is scanned
		 * to its end without a slice being found.
		 */
		v4l2_ctrl_new_std_menu(ctrl_handler, NULL,
				       V4L2_CID_STATELESS_H264_START_CODE,
				       V4L2_STATELESS_H264_START_CODE_ANNEX_B,
				       BIT(V4L2_STATELESS_H264_START_CODE_NONE),
				       V4L2_STATELESS_H264_START_CODE_ANNEX_B);
		v4l2_ctrl_new_std_menu(ctrl_handler, NULL,
				       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
				       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
				       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
				       V4L2_MPEG_VIDEO_H264_PROFILE_MAIN);

		/* HEVC stateless control set (V4L2 Request API) */
		v4l2_ctrl_new_std_compound(ctrl_handler, &vdec_stateless_ctrl_ops,
					   V4L2_CID_STATELESS_HEVC_SPS,
					   v4l2_ctrl_ptr_create((void *)&vdec_def_hevc_sps),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_HEVC_PPS,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_HEVC_SCALING_MATRIX,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_custom(ctrl_handler, &(struct v4l2_ctrl_config){
			.id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
			.dims = { 1 },
		}, NULL);
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_menu(ctrl_handler, NULL,
				       V4L2_CID_STATELESS_HEVC_DECODE_MODE,
				       V4L2_STATELESS_HEVC_DECODE_MODE_SLICE_BASED,
				       0,
				       V4L2_STATELESS_HEVC_DECODE_MODE_SLICE_BASED);
		v4l2_ctrl_new_std_menu(ctrl_handler, NULL,
				       V4L2_CID_STATELESS_HEVC_START_CODE,
				       V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
				       BIT(V4L2_STATELESS_HEVC_START_CODE_NONE),
				       V4L2_STATELESS_HEVC_START_CODE_ANNEX_B);
		v4l2_ctrl_new_std_menu(ctrl_handler, NULL,
				       V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
				       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE,
				       BIT(V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10),
				       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);

		/* VP9 stateless control set (V4L2 Request API) */
		v4l2_ctrl_new_std_compound(ctrl_handler, &vdec_stateless_ctrl_ops,
					   V4L2_CID_STATELESS_VP9_FRAME,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_compound(ctrl_handler, NULL,
					   V4L2_CID_STATELESS_VP9_COMPRESSED_HDR,
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL),
					   v4l2_ctrl_ptr_create(NULL));
		v4l2_ctrl_new_std_menu(ctrl_handler, NULL,
				       V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
				       V4L2_MPEG_VIDEO_VP9_PROFILE_0,
				       0,
				       V4L2_MPEG_VIDEO_VP9_PROFILE_0);
	}

	/* H.264 DPB output mode: bitmask controls frame release policy.
	 * bit[0]: output on IDR, bit[1]: output on POC+1,
	 * bit[2]: output on POC+2 (even-only), bit[3]: IP-only (no reorder)
	 */
	v4l2_ctrl_new_custom(ctrl_handler, &(struct v4l2_ctrl_config){
		.ops = &vdec_ctrl_ops,
		.id = V4L2_CID_MESON_VDEC_FAST_OUTPUT,
		.name = "Fast Output Enable",
		.type = V4L2_CTRL_TYPE_BITMASK,
		.max = 0xf,
		.def = 0,
	}, NULL);

	ret = ctrl_handler->error;
	if (ret) {
		v4l2_ctrl_handler_free(ctrl_handler);
		return ret;
	}

	return 0;
}

/*
 * Core lifetime (KI-162).  struct amvdec_core and the two m2m devices hanging
 * off it are CORE-owned but SESSION-referenced: vdec_close() runs
 * v4l2_m2m_ctx_release(), which dereferences m2m_ctx->m2m_dev, and it also
 * touches sess->core.  A platform unbind can happen while file handles are
 * open -- the V4L2 core keeps the video_device alive for them, but nothing
 * kept these alive, so an unbind used to leave every open fd pointing at
 * freed memory.  Refcount them instead: probe takes the initial reference and
 * hands it to devres (so every existing probe error path still unwinds
 * correctly, with no goto churn), each vdec_open() takes one, and the last
 * put frees.  The devres action runs after vdec_remove() returns.
 */
static void vdec_core_release(struct kref *ref)
{
	struct amvdec_core *core = container_of(ref, struct amvdec_core, ref);

	if (core->m2m_stateless)
		v4l2_m2m_release(core->m2m_stateless);
	if (core->m2m_mjpeg)
		v4l2_m2m_release(core->m2m_mjpeg);
	if (core->m2m_dev)
		v4l2_m2m_release(core->m2m_dev);
	/*
	 * N104: m2m_enc belongs here for the same reason the two decode m2m
	 * devices do -- amvenc_release() calls v4l2_m2m_ctx_release(), which
	 * dereferences m2m_ctx->m2m_dev.  amvenc_cleanup() used to free it
	 * inside vdec_remove(), i.e. before a still-open encoder fd's
	 * ->release ever ran.
	 */
	if (core->m2m_enc) {
		/* an IRQ racing a job's end can queue it once more (K1) */
		cancel_delayed_work_sync(&core->enc_job_work);
		v4l2_m2m_release(core->m2m_enc);
	}
	mutex_destroy(&core->sessions_lock);
	kfree(core);
}

void vdec_core_get(struct amvdec_core *core)
{
	kref_get(&core->ref);
}

void vdec_core_put(struct amvdec_core *core)
{
	kref_put(&core->ref, vdec_core_release);
}

static void vdec_core_devres_put(void *data)
{
	vdec_core_put(data);
}

static int vdec_open(struct file *file)
{
	struct amvdec_core *core = video_drvdata(file);
	struct device *dev = core->dev;
	const struct amvdec_format *formats = core->platform->formats;
	struct amvdec_session *sess;
	int ret;

	sess = kzalloc_obj(*sess);
	if (!sess)
		return -ENOMEM;

	sess->core = core;
	sess->jpeg_node = (video_devdata(file) == core->vdev_mjpeg);
	sess->stateless_node = (core->vdev_stateless &&
				video_devdata(file) == core->vdev_stateless);
	if (sess->stateless_node)
		sess->m2m_dev = core->m2m_stateless;
	else if (sess->jpeg_node)
		sess->m2m_dev = core->m2m_mjpeg;
	else
		sess->m2m_dev = core->m2m_dev;

	sess->fmt_out = first_visible_format(formats,
					     core->platform->num_formats,
					     sess->jpeg_node,
					     sess->stateless_node);
	if (!sess->fmt_out || !vdec_codec_get(sess->fmt_out)) {
		ret = -ENODEV;
		goto err_free_sess;
	}

	sess->m2m_ctx = v4l2_m2m_ctx_init(sess->m2m_dev, sess, m2m_queue_init);
	if (IS_ERR(sess->m2m_ctx)) {
		dev_err(dev, "Fail to v4l2_m2m_ctx_init\n");
		ret = PTR_ERR(sess->m2m_ctx);
		goto err_codec_put;
	}

	if (sess->fmt_out->pixfmt == V4L2_PIX_FMT_H264_SLICE)
		v4l2_m2m_get_src_vq(sess->m2m_ctx)->subsystem_flags |=
			VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;

	ret = vdec_init_ctrls(sess);
	if (ret)
		goto err_m2m_ctx_release;

	sess->pixfmt_cap = sess->fmt_out->pixfmts_cap[0];
	sess->width = 1280;
	sess->height = 720;
	sess->colorspace = V4L2_COLORSPACE_SRGB;
	sess->ycbcr_enc = V4L2_YCBCR_ENC_601;
	sess->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	sess->xfer_func = V4L2_XFER_FUNC_SRGB;
	sess->pixelaspect.numerator = 1;
	sess->pixelaspect.denominator = 1;
	sess->src_buffer_size = SZ_1M;
	sess->decode_timeout_ms = DECODE_TIMEOUT_DEFAULT;
	sess->error_proc_policy = ERROR_PROC_POLICY_DEFAULT;
	sess->reorder_dpb_size_margin = 7;
	timer_setup(&sess->decode_watchdog, vdec_watchdog_cb, 0);

	INIT_LIST_HEAD(&sess->timestamps);
	INIT_LIST_HEAD(&sess->bufs_recycle);
	INIT_LIST_HEAD(&sess->pending_frames);
	INIT_LIST_HEAD(&sess->es_units);
	INIT_LIST_HEAD(&sess->replay.units);
	spin_lock_init(&sess->pending_frames_lock);
	spin_lock_init(&sess->slot_lock);
	spin_lock_init(&sess->size_lock);
	spin_lock_init(&sess->change_lock);
	mutex_init(&sess->pending_flush_lock);
	init_waitqueue_head(&sess->recycle_wq);
	INIT_WORK(&sess->esparser_queue_work, esparser_queue_all_src);
	INIT_WORK(&sess->stateless_run_work, vdec_stateless_run);
	INIT_DELAYED_WORK(&sess->stateless_stuck_work, vdec_stateless_stuck);
	init_waitqueue_head(&sess->esparser_queue_done_wq);
	INIT_WORK(&sess->drain_work, vdec_drain_work);
	atomic_set(&sess->stop_src, -1);
	mutex_init(&sess->lock);
	mutex_init(&sess->bufs_recycle_lock);
	spin_lock_init(&sess->ts_spinlock);

	v4l2_fh_init(&sess->fh, video_devdata(file));
	sess->fh.ctrl_handler = &sess->ctrl_handler;
	v4l2_fh_add(&sess->fh, file);
	sess->fh.m2m_ctx = sess->m2m_ctx;

	/*
	 * Publish the session and take the core reference in one step.  The
	 * unbound check closes the one window v4l2_open()'s videodev_lock
	 * check leaves: a caller already past it when vdec_remove() ran.
	 */
	mutex_lock(&core->sessions_lock);
	if (core->unbound) {
		mutex_unlock(&core->sessions_lock);
		ret = -ENODEV;
		goto err_fh_del;
	}
	vdec_core_get(core);
	list_add_tail(&sess->core_entry, &core->sessions);
	mutex_unlock(&core->sessions_lock);

	vdec_dbg_log_event(core, VDEC_EVT_OPEN, 0, 0);

	return 0;

err_fh_del:
	v4l2_fh_del(&sess->fh, file);
	v4l2_fh_exit(&sess->fh);
	v4l2_ctrl_handler_free(&sess->ctrl_handler);
err_m2m_ctx_release:
	v4l2_m2m_ctx_release(sess->m2m_ctx);
err_codec_put:
	vdec_codec_put(sess->fmt_out);
err_free_sess:
	kfree(sess);
	return ret;
}

static int vdec_close(struct file *file)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	struct amvdec_core *core = sess->core;

	/*
	 * Leave the session list first.  If an unbind is in flight it holds
	 * sessions_lock while it quiesces every session, so this blocks until
	 * that is done -- after which sess->status is STATUS_STOPPED and the
	 * teardown below touches no hardware.
	 */
	mutex_lock(&core->sessions_lock);
	list_del(&sess->core_entry);
	mutex_unlock(&core->sessions_lock);

	vdec_dbg_log_event(core, VDEC_EVT_CLOSE, 0, 0);

	spin_lock(&core->cur_sess_lock);
	if (core->cur_sess == sess)
		WRITE_ONCE(core->cur_sess_tearing_down, true);
	spin_unlock(&core->cur_sess_lock);
	wake_up_all(&core->cur_sess_wq);

	/*
	 * Shut the decode watchdog down FIRST -- this is the teardown path
	 * that frees the session, so nothing below may leave the timer live.
	 *
	 * timer_shutdown_sync(), not timer_delete_sync():  vdec_watchdog_cb()
	 * re-arms itself unconditionally (every escape is `goto rearm` ->
	 * mod_timer), so a session parked in STATUS_INIT keeps the timer in
	 * the wheel forever.  timer_delete_sync() is documented as meaningless
	 * against such a timer -- "Callers must prevent restarting of the
	 * timer" -- because the callback can re-arm right after it drops the
	 * base lock.  Only timer_shutdown_sync() clears timer->function, so
	 * the callback's own mod_timer() becomes a no-op and the timer cannot
	 * be enqueued again.  The session is being freed; the watchdog is not
	 * required to be functional for the rest of teardown.
	 *
	 * The only timer_delete_sync() in this driver sits in
	 * vdec_stop_streaming() behind the `should_stop && !aborted` OUTPUT
	 * early return, so a session that drains and closes without a CAPTURE
	 * STREAMOFF reached kfree(sess) with decode_watchdog still armed --
	 * the timer wheel then walked freed memory (WARNING at
	 * kernel/time/timer.c __run_timer_base with LIST_POISON2, escalating
	 * to a fatal SP/PC alignment exception in interrupt context).  This is
	 * the same teardown window as the recycle_wq UAF reaped below; that
	 * fix missed the timer.  KI-139.
	 *
	 * Ordering: this must precede the cancel_work_sync() calls below.
	 * vdec_watchdog_cb() -> amvdec_abort() touches session state, so a
	 * callback landing after a cancel_work_sync() could resurrect work on
	 * a half-torn-down session.  It matches the ordering the timer core
	 * itself prescribes for the timer/workqueue circular dependency:
	 * timer_shutdown_sync() -> destroy the work -> free the object.
	 * vdec_close() does not hold the vb2 q->lock, so there is no
	 * del-from-callback deadlock here (unlike the KI-138 check_timer).
	 */
	timer_shutdown_sync(&sess->decode_watchdog);

	/*
	 * Reap recycle thread before v4l2_m2m_ctx_release frees vb2 buffers.
	 *
	 * The OUTPUT-drain early return in vdec_stop_streaming defers full
	 * teardown to a "subsequent STREAMOFF(CAPTURE)".  When CAPTURE was
	 * never streamed on or was already streamed off (typical for
	 * sessions that fail to advance past STATUS_INIT), no subsequent
	 * STREAMOFF arrives.  The recycle thread is still parked in
	 * wait_event_timeout(&sess->recycle_wq, ...) when vdec_close runs
	 * and frees sess via kfree(sess) below -- UAF on sess->recycle_wq.
	 *
	 * stop_streaming itself cannot reap the thread because it runs with
	 * sess->lock (the vb2 q->lock) held, and the thread's
	 * amvdec_flush_pending_frames calls v4l2_m2m_dst_buf_remove_by_idx
	 * which also requires that lock -- kthread_stop there deadlocks.
	 * vdec_close does not hold q->lock, so reaping is safe here.
	 *
	 * Set sess->aborted first so when kthread_stop wakes the thread
	 * out of wait_event_timeout, the iteration body short-circuits
	 * (`if (READ_ONCE(sess->aborted)) continue;`) and the thread heads
	 * straight to the kthread_should_stop check.
	 */
	if (sess->recycle_thread) {
		WRITE_ONCE(sess->aborted, 1);
		kthread_stop(sess->recycle_thread);
		sess->recycle_thread = NULL;
	}

	cancel_work_sync(&sess->esparser_queue_work);
	WRITE_ONCE(sess->drain_cancel, true);
	cancel_work_sync(&sess->drain_work);
	/*
	 * The release cancels the queues, which calls vdec_stop_streaming(), and
	 * that runs, as vb2 requires, with the queue lock held.  The job cancel
	 * inside cannot wait on sess->lock: job_abort finishes the job at once,
	 * and the works that take the lock are cancelled above or give up.
	 */
	mutex_lock(&sess->lock);
	v4l2_m2m_ctx_release(sess->m2m_ctx);
	mutex_unlock(&sess->lock);
	/*
	 * After the release no device_run can schedule it again. Nor the feed:
	 * the release powers the engine off, and that may still have given out
	 * a picture, which schedules it.
	 */
	cancel_work_sync(&sess->stateless_run_work);
	cancel_delayed_work_sync(&sess->stateless_stuck_work);
	cancel_work_sync(&sess->esparser_queue_work);
	/*
	 * Upstream releases sess->m2m_dev here. We must NOT: on this tree
	 * m2m_dev is CORE-owned (vdec_open picks core->m2m_dev or
	 * core->m2m_mjpeg), and vdec_remove releases it once. Releasing it
	 * per-close would free the shared device on the first close and
	 * use-after-free on every subsequent open.
	 */
	v4l2_fh_del(&sess->fh, file);
	v4l2_fh_exit(&sess->fh);
	/*
	 * Free the control handler, which this close never did. Its free
	 * unbinds and puts the request control objects still bound to it:
	 * those of requests userspace still holds (S_EXT_CTRLS into a request
	 * never queued), and those buf_request_complete bound while the ctx
	 * release above returned the queued buffers. Left bound, they outlived
	 * kfree(sess) below, and the request's next REINIT or close locked the
	 * freed handler's mutex. After v4l2_fh_exit(), so that a control event
	 * subscription is dropped while its control still exists.
	 */
	v4l2_ctrl_handler_free(&sess->ctrl_handler);

	esparser_forget_input(sess);

	mutex_destroy(&sess->lock);
	mutex_destroy(&sess->bufs_recycle_lock);

	/*
	 * Clear cur_sess if this session owns it.  vdec_stop_streaming()
	 * normally handles this, but there are paths where cur_sess is
	 * not cleared:
	 *  - The should_stop (drain) path skips cleanup on OUTPUT
	 *    STREAMOFF, deferring to CAPTURE STREAMOFF.  If the session
	 *    closes before CAPTURE STREAMOFF (e.g. ffmpeg exit during
	 *    drain), cur_sess is never cleared.
	 *  - If STREAMON never succeeded (EBUSY from a prior leaked
	 *    session), stop_streaming is never called.
	 *
	 * Without this, cur_sess becomes a dangling pointer after
	 * kfree(sess), causing every subsequent session to get -EBUSY
	 * on VIDIOC_STREAMON until the device node is re-opened or the
	 * module is reloaded.
	 */
	spin_lock(&core->cur_sess_lock);
	if (core->cur_sess == sess) {
		core->cur_sess = NULL;
		WRITE_ONCE(core->cur_sess_tearing_down, false);
	}
	spin_unlock(&core->cur_sess_lock);
	/* Wake anyone waiting for the engine handoff (KI-148). */
	wake_up_all(&core->cur_sess_wq);

	/* Nothing calls into the codec for this session any more. */
	vdec_codec_put(sess->fmt_out);
	kfree(sess);
	vdec_core_put(core);

	return 0;
}

static __poll_t vdec_poll(struct file *file, struct poll_table_struct *wait)
{
	struct amvdec_session *sess = file_to_amvdec_session(file);
	__poll_t ret = v4l2_m2m_fop_poll(file, wait);

	/*
	 * Suppress EPOLLERR from the capture queue not being set up yet.
	 * In the stateful decoder protocol, the capture queue is not
	 * streaming until after the SOURCE_CHANGE event. GStreamer checks
	 * EPOLLERR before EPOLLPRI and would abort without seeing the event.
	 *
	 * Suppress EPOLLERR when:
	 * - A SOURCE_CHANGE event is already pending (EPOLLPRI), OR
	 * - Capture is not yet streaming (waiting for SOURCE_CHANGE)
	 *
	 * Not after an abort: no SOURCE_CHANGE is coming, and EPOLLERR is the
	 * only way a client with an idle capture queue learns the session ended.
	 */
	if ((ret & EPOLLERR) && !sess->streamon_cap && !READ_ONCE(sess->aborted))
		ret &= ~EPOLLERR;

	return ret;
}

static const struct v4l2_file_operations vdec_fops = {
	.owner = THIS_MODULE,
	.open = vdec_open,
	.release = vdec_close,
	.unlocked_ioctl = video_ioctl2,
	.poll = vdec_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

static irqreturn_t vdec_isr(int irq, void *data)
{
	struct amvdec_core *core = data;
	struct amvdec_session *sess = core->cur_sess;

	/*
	 * KI-148: amvdec_abort() no longer drops the engine claim (doing so
	 * handed the engine to the next opener while this session was still
	 * powered), so the aborted flag -- set before the firmware halt, with a
	 * smp_wmb() -- is what silences the ISR now.
	 */
	if (!sess || READ_ONCE(sess->aborted))
		return IRQ_HANDLED;

	sess->last_irq_jiffies = get_jiffies_64();
	atomic_inc(&core->debugfs.irq.total);

	return sess->fmt_out->codec_ops->isr(sess);
}

static irqreturn_t vdec_threaded_isr(int irq, void *data)
{
	struct amvdec_core *core = data;
	struct amvdec_session *sess = core->cur_sess;

	/* KI-148: see vdec_isr() -- aborted, not a NULL claim, silences us. */
	if (!sess || READ_ONCE(sess->aborted))
		return IRQ_HANDLED;

	vdec_dbg_log_isr(sess);

	return sess->fmt_out->codec_ops->threaded_isr(sess);
}

static int vdec_request_validate(struct media_request *req)
{
	struct media_request_object *obj;
	struct amvdec_session *sess = NULL;
	struct v4l2_ctrl_handler *hdl;
	unsigned int count;
	bool valid = true;

	list_for_each_entry(obj, &req->objects, list) {
		if (vb2_request_object_is_buffer(obj)) {
			struct vb2_buffer *vb;

			vb = container_of(obj, struct vb2_buffer, req_obj);
			sess = vb2_get_drv_priv(vb->vb2_queue);
			break;
		}
	}

	if (!sess)
		return -ENOENT;

	count = vb2_request_buffer_cnt(req);
	if (!count)
		return -ENOENT;
	if (count > 1)
		return -EINVAL;

	/*
	 * Require the codec's mandatory per-request stateless controls so an
	 * empty/control-less request cannot reach hardware with stale or
	 * zero-defaulted parameters (also required by v4l2-compliance).
	 */
	hdl = v4l2_ctrl_request_hdl_find(req, &sess->ctrl_handler);
	if (!hdl)
		return -ENOENT;

	switch (sess->fmt_out->pixfmt) {
	case V4L2_PIX_FMT_H264_SLICE:
		/*
		 * In SLICE_BASED multi-slice frames, userspace (GStreamer
		 * v4l2slh264dec) sends DECODE_PARAMS on slice 0 and only
		 * SLICE_PARAMS on subsequent slices (matching HEVC below).
		 */
		if (!v4l2_ctrl_request_hdl_ctrl_find(hdl,
				V4L2_CID_STATELESS_H264_SLICE_PARAMS))
			valid = false;
		break;
	case V4L2_PIX_FMT_HEVC_SLICE:
		if (!v4l2_ctrl_request_hdl_ctrl_find(hdl,
				V4L2_CID_STATELESS_HEVC_SLICE_PARAMS))
			valid = false;
		break;
	case V4L2_PIX_FMT_VP9_FRAME:
		if (!v4l2_ctrl_request_hdl_ctrl_find(hdl,
				V4L2_CID_STATELESS_VP9_FRAME))
			valid = false;
		break;
	case V4L2_PIX_FMT_MPEG1_SLICE:
	case V4L2_PIX_FMT_MPEG2_SLICE:
		if (!v4l2_ctrl_request_hdl_ctrl_find(hdl,
				V4L2_CID_STATELESS_MPEG2_PICTURE))
			valid = false;
		break;
	default:
		break;
	}
	v4l2_ctrl_request_hdl_put(hdl);

	if (!valid)
		return -ENOENT;

	return vb2_request_validate(req);
}

static const struct media_device_ops vdec_media_ops = {
	.req_validate	= vdec_request_validate,
	.req_queue	= v4l2_m2m_request_queue,
};

static const struct of_device_id vdec_dt_match[] = {
	{ .compatible = "amlogic,gxbb-vdec",
	  .data = &vdec_platform_gxbb },
	{ .compatible = "amlogic,gxm-vdec",
	  .data = &vdec_platform_gxm },
	{ .compatible = "amlogic,gxl-vdec",
	  .data = &vdec_platform_gxl },
	{ .compatible = "amlogic,gxlx-vdec",
	  .data = &vdec_platform_gxlx },
	{ .compatible = "amlogic,g12a-vdec",
	  .data = &vdec_platform_g12a },
	{ .compatible = "amlogic,g12b-vdec",
	  .data = &vdec_platform_g12b },
	{ .compatible = "amlogic,sm1-vdec",
	  .data = &vdec_platform_sm1 },
	{ .compatible = "amlogic,a9-vdec",
	  .data = &vdec_platform_a9 },
	{}
};
MODULE_DEVICE_TABLE(of, vdec_dt_match);

static int vdec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct video_device *vdev;
	struct amvdec_core *core;
	bool a9;
	int irq;
	int ret;

	/*
	 * Not devm: an open file handle outlives the unbind (see
	 * vdec_core_release()).  devres still owns the INITIAL reference, so
	 * every error return below unwinds exactly as it did when this was a
	 * devm_kzalloc().
	 */
	core = kzalloc_obj(*core);
	if (!core)
		return -ENOMEM;

	kref_init(&core->ref);
	INIT_LIST_HEAD(&core->sessions);
	mutex_init(&core->sessions_lock);
	ret = devm_add_action_or_reset(dev, vdec_core_devres_put, core);
	if (ret)
		return ret;

	core->dev = dev;
	core->platform = of_device_get_match_data(dev);
	a9 = core->platform->revision == VDEC_REVISION_A9;
	platform_set_drvdata(pdev, core);

	core->dos_base = devm_platform_ioremap_resource_byname(pdev, "dos");
	if (IS_ERR(core->dos_base))
		return PTR_ERR(core->dos_base);

	/*
	 * The A9 has a power domain in place of the AO registers. Its HEVC core
	 * needs no canvas, and the CPU writes the stream in place of a parser.
	 */
	if (a9) {
		ret = devm_pm_runtime_enable(dev);
		if (ret)
			return ret;
		goto scratch;
	}

	core->esparser_base = devm_platform_ioremap_resource_byname(pdev, "esparser");
	if (IS_ERR(core->esparser_base))
		return PTR_ERR(core->esparser_base);

	/*
	 * Optional: the DT may be U-Boot's own, which can be older than this
	 * kernel. Without both, amvdec_hevc_port_off() does nothing.
	 */
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "dmc-req") &&
	    platform_get_resource_byname(pdev, IORESOURCE_MEM, "dmc-sts")) {
		core->dmc_req =
			devm_platform_ioremap_resource_byname(pdev, "dmc-req");
		core->dmc_sts =
			devm_platform_ioremap_resource_byname(pdev, "dmc-sts");
		if (IS_ERR(core->dmc_req) || IS_ERR(core->dmc_sts)) {
			core->dmc_req = NULL;
			core->dmc_sts = NULL;
		}
	}

	core->regmap_ao =
		syscon_regmap_lookup_by_phandle(dev->of_node,
						"amlogic,ao-sysctrl");
	if (IS_ERR(core->regmap_ao)) {
		dev_err(dev, "Couldn't regmap AO sysctrl\n");
		return PTR_ERR(core->regmap_ao);
	}

	core->canvas = meson_canvas_get(dev);
	if (IS_ERR(core->canvas))
		return PTR_ERR(core->canvas);

scratch:
	ret = amvdec_scratch_init(core);
	if (ret) {
		dev_err(dev, "Failed to init scratch buffer\n");
		return ret;
	}

	if (core->platform->revision >= VDEC_REVISION_G12A &&
	    core->platform->revision != VDEC_REVISION_A9 && !core->dmc_req)
		dev_info(dev, "no DMC registers in the device tree: at a stop of HEVC or VP9 the core is reset with its memory ports on\n");
	/*
	 * Compute HEVC-engine (VP9, HEVC) CMA-feasible resolution cap.
	 * Empirical per-pixel CMA budget at 10 capture buffers on SM1 VP9
	 * (verified 2026-04-20):
	 *   5120x2880 (14.7 MP)  decodes 30/30 bit-exact
	 *   6144x3456 (21.2 MP)  fails dma_alloc_attrs in codec_hevc_setup_buffers
	 *   7680x4320 (33.2 MP)  fails vp9_v4l2m2m open with ENOMEM
	 * Working point ~45 bytes/pixel for 10 bufs + FBC + fixed workspace.
	 *
	 * Read the REAL CMA total (totalcma_pages, the value /proc/meminfo
	 * reports as CmaTotal).  This used to be estimated as totalram_pages()
	 * * 1/4, on the assumption that Amlogic boards always get the default
	 * CMA sizing (cma=1G on 4GB boards, cma=256M on 1GB boards = ~25% of
	 * RAM).  That assumption breaks hard on any board whose bootloader
	 * writes a linux,cma size without widening alloc-ranges: the region is
	 * unsatisfiable, the kernel silently falls back to
	 * CONFIG_CMA_SIZE_MBYTES (128 MB), and the 25%-of-RAM proxy then
	 * over-reports the pool by ~7x on a 4 GB board -- advertising a
	 * 14 MP HEVC cap against a pool that cannot even hold the VP9
	 * workspace.  Sizing caps off a number that large is worse than
	 * useless: it turns a clean S_FMT reject into an ENOMEM/alloc WARNING
	 * deep in start_streaming.
	 *
	 * Keep the old proxy only as a fallback for !CONFIG_CMA kernels, where
	 * totalcma_pages is 0 and dma_alloc_* falls back to the buddy
	 * allocator, so RAM really is the right proxy.  Apply the same 70%
	 * headroom factor to leave room for concurrent allocations (GE2D,
	 * camera, mesa, fragmentation).
	 *
	 * PARTIAL: see struct amvdec_core "hevc_engine_cma_max_pixels"
	 * comment.  Remove or raise this cap once IOMMU/scatter-gather
	 * (cma-opt-sg in the design notes) lands and contiguous-CMA is no
	 * longer the binding constraint.
	 */
	{
		u64 ram_bytes = (u64)totalram_pages() << PAGE_SHIFT;
		u64 cma_bytes = (u64)totalcma_pages << PAGE_SHIFT;
		const char *cma_src = "CmaTotal";
		u64 usable;

		if (!cma_bytes) {
			/* !CONFIG_CMA: dma_alloc_* comes out of the buddy. */
			cma_bytes = ram_bytes / 4;
			cma_src = "25% RAM fallback";
		}
		usable = cma_bytes * 70 / 100;

		core->hevc_engine_cma_max_pixels = usable / 45;
		dev_info(dev,
			 "HEVC-engine CMA-feasible max pixels: %llu MP (RAM=%llu MB, CMA=%llu MB from %s, 70%% headroom, 45 B/px)\n",
			 core->hevc_engine_cma_max_pixels >> 20,
			 ram_bytes >> 20, cma_bytes >> 20, cma_src);

		/*
		 * Scatter-gather FBC (the default): only the NV12 capture
		 * buffers and the NV12 shadow pool are contiguous. Measured
		 * peak contiguous use per session is about 25 MB fixed plus
		 * 41 B/px (VP9) or 45 B/px (HEVC), on SM1 (128 MB CMA) and
		 * A311D (768 MB CMA). With no extra headroom that admits
		 * 1080p and refuses 1440p on a 128 MB pool, matching what
		 * decodes there.
		 */
		{
			u64 fixed = 25ULL << 20;
			u64 sg_usable = cma_bytes > fixed ? cma_bytes - fixed : 0;

			core->vp9_sg_cma_max_pixels = div_u64(sg_usable, 41) ?: 1;
			/* two more: a CAPTURE and a shadow buffer each, 3 B/px */
			core->vp9_sg_cma_full_pixels = div_u64(sg_usable, 47) ?: 1;
			core->hevc_sg_cma_max_pixels = div_u64(sg_usable, 45) ?: 1;
			dev_info(dev,
				 "HEVC-engine scatter-gather CMA-feasible max pixels: VP9 %llu, HEVC %llu (25 MB + 41/45 B/px)\n",
				 core->vp9_sg_cma_max_pixels,
				 core->hevc_sg_cma_max_pixels);
		}

		/*
		 * MJPEG CMA-feasible cap.  MJPEG has no FBC: the per-session
		 * footprint is min_buffers (4) planar-I420 capture frames at
		 * 1.5 B/px = 6 B/px, plus a roughly frame-sized compressed
		 * OUTPUT/VIFIFO allocation (capped at output_size*3/2 by the
		 * KI-115 sizeimage clamp ~ another 1.5 B/px) and the small
		 * fixed RP-workaround buffer.  Budget ~9 B/px covers capture +
		 * the largest contiguous OUTPUT alloc with margin; on a
		 * high-CMA board (cma=1G/4GB-RAM) this leaves the full
		 * 8192x2048 HW max reachable, while a small-CMA board is
		 * clamped here (clean S_FMT reject) instead of failing ENOMEM
		 * at start_streaming.
		 */
		core->mjpeg_cma_max_pixels = usable / 9;
		dev_info(dev,
			 "MJPEG CMA-feasible max pixels: %llu MP (9 B/px: 4 I420 bufs + OUTPUT/VIFIFO)\n",
			 core->mjpeg_cma_max_pixels >> 20);

		/*
		 * HCODEC/JPEG encoder CMA-feasible cap (KI-124).  The
		 * binding constraint is the LARGEST SINGLE contiguous
		 * allocation the encode path makes, not the sum: vb2
		 * dma_contig allocates each OUTPUT plane separately, and
		 * start_streaming allocs each internal sub-buffer with its
		 * own dma_alloc_coherent (KI-116 split).  Per-pixel single
		 * chunks: JPEG OUTPUT plane (single-plane NV12) = 1.5 B/px;
		 * H.264 internal DCT sub-buffer (mb_w*mb_h*1024) = 4 B/px
		 * (the largest single chunk on the H.264 path).  Budget at
		 * 4 B/px so the worst-case single chunk fits a fragmented
		 * pool; on a high-CMA board (cma=1G/4GB-RAM) this leaves the
		 * full 16368x8192 HW max reachable, while a small-CMA board
		 * (256 MB S805X) is clamped here (clean S_FMT/framesize
		 * reject) instead of WARNing in __alloc_pages_noprof at
		 * REQBUFS / start_streaming.
		 */
		core->enc_cma_max_pixels = usable / 4;
		dev_info(dev,
			 "Encoder CMA-feasible max pixels: %llu MP (4 B/px: largest single OUTPUT/DCT contiguous chunk)\n",
			 core->enc_cma_max_pixels >> 20);
	}

	if (a9) {
		core->dos_clk = devm_clk_get(dev, "dos");
		if (IS_ERR(core->dos_clk))
			return dev_err_probe(dev, PTR_ERR(core->dos_clk),
					     "no bus clock\n");

		core->vdec_hevc_clk = devm_clk_get(dev, "vdec_hevcf");
		if (IS_ERR(core->vdec_hevc_clk))
			return dev_err_probe(dev, PTR_ERR(core->vdec_hevc_clk),
					     "no HEVC clock\n");
		goto clocks_done;
	}

	if (core->platform->revision == VDEC_REVISION_G12A ||
	    core->platform->revision == VDEC_REVISION_G12B ||
	    core->platform->revision == VDEC_REVISION_SM1) {
		core->vdec_hevcf_clk = devm_clk_get(dev, "vdec_hevcf");
		if (IS_ERR(core->vdec_hevcf_clk))
			return -EPROBE_DEFER;
	}

	core->dos_parser_clk = devm_clk_get(dev, "dos_parser");
	if (IS_ERR(core->dos_parser_clk))
		return -EPROBE_DEFER;

	core->dos_clk = devm_clk_get(dev, "dos");
	if (IS_ERR(core->dos_clk))
		return -EPROBE_DEFER;

	core->vdec_1_clk = devm_clk_get(dev, "vdec_1");
	if (IS_ERR(core->vdec_1_clk))
		return -EPROBE_DEFER;

	core->vdec_hevc_clk = devm_clk_get(dev, "vdec_hevc");
	if (IS_ERR(core->vdec_hevc_clk))
		return -EPROBE_DEFER;

	/* fclk_div2p5 (800 MHz) for G12A+ clock boost -- optional */
	core->fclk_div2p5 = devm_clk_get_optional(dev, "fclk_div2p5");
	if (IS_ERR(core->fclk_div2p5))
		core->fclk_div2p5 = NULL;

	/* gp0_pll (programmable) for overclock above 800 MHz -- optional */
	core->gp0_pll = devm_clk_get_optional(dev, "gp0_pll");
	if (IS_ERR(core->gp0_pll))
		core->gp0_pll = NULL;

	/* HCODEC clock is optional - encoder won't be available without it */
	core->hcodec_clk = devm_clk_get_optional(dev, "hcodec");
	if (IS_ERR(core->hcodec_clk))
		return PTR_ERR(core->hcodec_clk);
	if (!core->hcodec_clk) {
		/*
		 * Fallback: get HHI syscon regmap for direct HCODEC clock
		 * control when DT doesn't have the hcodec clock entry.
		 */
		core->regmap_hhi = syscon_regmap_lookup_by_compatible(
				"amlogic,meson-gx-hhi-sysctrl");
		if (IS_ERR(core->regmap_hhi))
			core->regmap_hhi = NULL;
	}

clocks_done:
	irq = platform_get_irq_byname(pdev, "vdec");
	if (irq < 0)
		return irq;

	ret = devm_request_threaded_irq(core->dev, irq, vdec_isr,
					vdec_threaded_isr, IRQF_ONESHOT,
					"vdec", core);
	if (ret)
		return ret;

	core->irq = irq;

	ret = esparser_init(pdev, core);
	if (ret)
		return ret;

	/* the platform data cannot tell: G12B binds amlogic,g12a-vdec */
	if (core->dmc_req && !core->hevcb_dmc_pipl_reset &&
	    of_machine_is_compatible("amlogic,g12b"))
		dev_warn(dev, "no hevcb_dmc_pipl reset in the device tree: the SoC can hang after a stop in the middle of a picture\n");

	ret = v4l2_device_register(dev, &core->v4l2_dev);
	if (ret) {
		dev_err(dev, "Couldn't register v4l2 device\n");
		return -ENOMEM;
	}

	core->m2m_dev = v4l2_m2m_init(&vdec_m2m_ops);
	if (IS_ERR(core->m2m_dev)) {
		dev_err(dev, "Failed to init mem2mem device\n");
		ret = PTR_ERR(core->m2m_dev);
		core->m2m_dev = NULL;
		goto err_v4l2_unreg;
	}

	core->mdev.dev = dev;
	strscpy(core->mdev.model, "meson-vdec", sizeof(core->mdev.model));
	strscpy(core->mdev.bus_info, "platform:meson-vdec",
		sizeof(core->mdev.bus_info));
	media_device_init(&core->mdev);
	if (platform_has_stateless(core->platform))
		core->mdev.ops = &vdec_media_ops;
	core->v4l2_dev.mdev = &core->mdev;

	core->dev_dec = dev;
	mutex_init(&core->lock);
	mutex_init(&core->hw_lock);
	spin_lock_init(&core->cur_sess_lock);
	spin_lock_init(&core->dmc_lock);
	init_waitqueue_head(&core->cur_sess_wq);

	/* Initialize VDEC_1 and HEVC idle autosuspend work */
	vdec_1_power_init(core);
	vdec_hevc_power_init(core);
	vdec_cooling_init(core);

	/* The A9 has stateless formats only, so no other node. */
	if (a9)
		goto register_media;

	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto err_media_cleanup;
	}

	core->vdev_dec = vdev;
	strscpy(vdev->name, "meson-video-decoder", sizeof(vdev->name));
	vdev->release = video_device_release;
	vdev->fops = &vdec_fops;
	vdev->ioctl_ops = &vdec_ioctl_ops;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->v4l2_dev = &core->v4l2_dev;
	vdev->lock = &core->lock;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;

	video_set_drvdata(vdev, core);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(dev, "Failed registering video device\n");
		goto err_vdev_release;
	}

	ret = v4l2_m2m_register_media_controller(core->m2m_dev, vdev,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret) {
		dev_err(dev, "Failed to register media controller\n");
		goto err_video_unreg;
	}

register_media:
	ret = media_device_register(&core->mdev);
	if (ret) {
		dev_err(dev, "Failed to register media device\n");
		goto err_mc_unreg;
	}

	/* The debugfs files read VDEC_1 and parser registers. */
	if (a9)
		goto register_stateless;

	vdec_debugfs_init(core);

	/* Register MJPEG-only device node (separate from main decoder node to
	 * fix v4l2-compliance: JPEG_DECODER and STATEFUL_DECODER must not both
	 * be set on the same device node).  No media controller needed here
	 * since MJPEG is stateful and does not use the Request API.
	 */
	core->m2m_mjpeg = v4l2_m2m_init(&vdec_m2m_ops);
	if (IS_ERR(core->m2m_mjpeg)) {
		ret = PTR_ERR(core->m2m_mjpeg);
		core->m2m_mjpeg = NULL;
		goto err_media_unreg;
	}

	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto err_mjpeg_m2m;
	}

	core->vdev_mjpeg = vdev;
	strscpy(vdev->name, "meson-video-decoder-jpeg", sizeof(vdev->name));
	vdev->release = video_device_release;
	vdev->fops = &vdec_fops;
	vdev->ioctl_ops = &vdec_ioctl_ops;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->v4l2_dev = &core->v4l2_dev;
	vdev->lock = &core->lock;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, core);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(dev, "Failed registering MJPEG video device\n");
		goto err_mjpeg_vdev;
	}

	ret = v4l2_m2m_register_media_controller(core->m2m_mjpeg, vdev,
						  MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret) {
		dev_err(dev, "Failed to register MJPEG media controller: %d\n",
			ret);
		goto err_mjpeg_mc;
	}

register_stateless:
	/* Register separate stateless Request-API decoder node on platforms
	 * that have stateless codec entries (GXL/G12B/SM1/A9), keeping stateful
	 * and stateless formats cleanly separated for v4l2-compliance.
	 */
	if (platform_has_stateless(core->platform)) {
		core->m2m_stateless = v4l2_m2m_init(&vdec_m2m_ops);
		if (IS_ERR(core->m2m_stateless)) {
			ret = PTR_ERR(core->m2m_stateless);
			core->m2m_stateless = NULL;
			goto err_mjpeg_mc_unreg;
		}

		vdev = video_device_alloc();
		if (!vdev) {
			ret = -ENOMEM;
			goto err_stateless_m2m;
		}

		core->vdev_stateless = vdev;
		strscpy(vdev->name, "meson-video-decoder-stateless",
			sizeof(vdev->name));
		vdev->release = video_device_release;
		vdev->fops = &vdec_fops;
		vdev->ioctl_ops = &vdec_stateless_ioctl_ops;
		vdev->vfl_dir = VFL_DIR_M2M;
		vdev->v4l2_dev = &core->v4l2_dev;
		vdev->lock = &core->lock;
		vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE |
				    V4L2_CAP_STREAMING;
		video_set_drvdata(vdev, core);

		ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
		if (ret) {
			dev_err(dev, "Failed registering stateless video device\n");
			goto err_stateless_vdev;
		}

		ret = v4l2_m2m_register_media_controller(core->m2m_stateless,
							 vdev,
							 MEDIA_ENT_F_PROC_VIDEO_DECODER);
		if (ret) {
			dev_err(dev,
				"Failed to register stateless media controller: %d\n",
				ret);
			goto err_stateless_mc;
		}
	}

	/* Initialize HCODEC encoder if clock is available (DT or direct) */
	if (core->hcodec_clk || core->regmap_hhi) {
		int hcodec_irq;

		raw_spin_lock_init(&core->hcodec_irq_lock);
		hcodec_irq = platform_get_irq_byname_optional(pdev, "hcodec");
		if (hcodec_irq < 0) {
			/*
			 * Fallback: HCODEC uses GIC SPI 45 (Mailbox 2).
			 * Try to get it from the irq domain.
			 */
			struct irq_fwspec fwspec;
			struct device_node *gic;

			gic = of_irq_find_parent(dev->of_node);
			if (gic) {
				fwspec.fwnode = of_fwnode_handle(gic);
				fwspec.param_count = 3;
				fwspec.param[0] = 0; /* GIC_SPI */
				fwspec.param[1] = 45;
				fwspec.param[2] = IRQ_TYPE_EDGE_RISING;
				hcodec_irq = irq_create_fwspec_mapping(&fwspec);
				of_node_put(gic);
			}
		}
		if (hcodec_irq > 0) {
			ret = devm_request_threaded_irq(dev, hcodec_irq,
							amvenc_isr,
							amvenc_threaded_isr,
							IRQF_ONESHOT,
							"hcodec", core);
			if (ret) {
				dev_warn(dev,
					 "Failed to request HCODEC IRQ: %d\n",
					 ret);
			} else {
				hcodec_power_init(core);
				ret = amvenc_init(core);
				if (ret)
					dev_warn(dev,
						 "Encoder init failed: %d\n",
						 ret);
			}
		}
	}

	/* The test bench powers VDEC_1 through the AO registers. */
	if (core->regmap_ao)
		vdec_diag_init(core);
	/* Its decode path uses the parser. */
	if (!a9)
		core->twod_dec_reg =
			twod_decoder_register_global("meson-vdec", 100, 130000);

	return 0;

err_stateless_mc:
	video_unregister_device(core->vdev_stateless);
	goto err_stateless_m2m;
err_stateless_vdev:
	video_device_release(core->vdev_stateless);
err_stateless_m2m:
	v4l2_m2m_release(core->m2m_stateless);
	core->m2m_stateless = NULL;
err_mjpeg_mc_unreg:
	if (core->vdev_mjpeg)
		v4l2_m2m_unregister_media_controller(core->m2m_mjpeg);
err_mjpeg_mc:
	video_unregister_device(core->vdev_mjpeg);
	goto err_mjpeg_m2m;
err_mjpeg_vdev:
	video_device_release(core->vdev_mjpeg);
err_mjpeg_m2m:
	v4l2_m2m_release(core->m2m_mjpeg);
	core->m2m_mjpeg = NULL;
err_media_unreg:
	media_device_unregister(&core->mdev);
err_mc_unreg:
	if (core->vdev_dec)
		v4l2_m2m_unregister_media_controller(core->m2m_dev);
err_video_unreg:
	video_unregister_device(core->vdev_dec);
	goto err_media_cleanup;
err_vdev_release:
	video_device_release(vdev);
err_media_cleanup:
	vdec_cooling_exit(core);
	media_device_cleanup(&core->mdev);
	v4l2_m2m_release(core->m2m_dev);
	core->m2m_dev = NULL;
err_v4l2_unreg:
	v4l2_device_unregister(&core->v4l2_dev);
	return ret;
}

static bool vdec_engine_on(struct amvdec_session *sess)
{
	return sess->status == STATUS_RUNNING || sess->status == STATUS_INIT ||
	       sess->status == STATUS_NEEDS_RESUME;
}

static void vdec_halt_firmware(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	if (sess->fmt_out->vdec_ops == &vdec_hevc_ops) {
		amvdec_write_dos(core, HEVC_MPSR, 0);
		amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 0);
	} else {
		amvdec_write_dos(core, MPSR, 0);
		amvdec_write_dos(core, CPSR, 0);
		amvdec_write_dos(core, ASSIST_MBOX1_MASK, 0);
	}
}

/*
 * Force ONE session off the hardware from the driver-teardown path (KI-162).
 *
 * The defect this exists for: every armed timer in this driver is cancelled
 * only from a per-session path -- codec_h264_stop() for the H.264 decode-stall
 * watchdog, vdec_stop_streaming()/vdec_close() for the framework watchdog --
 * and vdec_remove() reaches none of them.  video_unregister_device() does NOT
 * stop a streaming session, and vb2_video_unregister_device(), which would,
 * only covers vdev->queue; an m2m driver keeps its queues per-file-handle, so
 * vdev->queue is NULL here and that helper is unavailable.  A timer left armed
 * across the unbind then fires on iomem devres has already unmapped and takes
 * a translation fault in interrupt context (Oops 96000007, pte=0, panic).
 *
 * This mirrors vdec_stop_streaming()'s teardown, in its order and for its
 * documented reasons, with two deliberate differences:
 *
 *  - It does NOT touch the vb2 queues.  Releasing them here would free
 *    CAPTURE buffers that userspace still has mmap()ed; the fd stays open
 *    across an unbind, so the buffers stay the file handle's until it closes.
 *  - It leaves sess->status == STATUS_STOPPED, which is what makes the LATER
 *    vdec_stop_streaming() (reached from vdec_close() via
 *    v4l2_m2m_ctx_release()) take its no-op branches and issue no MMIO after
 *    the device's resources are gone.
 *
 * Locking: sess->lock is the vb2 q->lock, so holding it serialises against a
 * concurrent STREAMOFF.  hw_lock is NOT held here -- vdec_ops->stop() takes it
 * internally (KI-118 power refcount), exactly as it does from stop_streaming.
 */
static void vdec_quiesce_session(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	mutex_lock(&sess->lock);

	/*
	 * Whatever the status: a stateless session is STOPPED until its first
	 * job, whose run may be powering the engine on right now.  The marks
	 * stay set, nothing starts in this session any more.
	 *
	 * sess->aborted is the contract both watchdogs already honour:
	 * codec_h264_check_timer() and vdec_watchdog_cb() return without
	 * touching DOS when it is set (KI-138).  Setting it before
	 * synchronize_irq() closes the window in which a timer that has already
	 * started could still read a register.
	 */
	WRITE_ONCE(sess->stopping, true);
	/* Halt the firmware first so no new IRQ can arrive. */
	if (vdec_engine_on(sess))
		vdec_halt_firmware(sess);
	WRITE_ONCE(sess->aborted, 1);
	wake_up(&core->hevc_dec_wq);	/* as vdec_stop_streaming() */
	synchronize_irq(core->irq);

	/* As vdec_stop_streaming(): the lock stays held, the drain first. */
	WRITE_ONCE(sess->drain_cancel, true);
	wake_up(&sess->esparser_queue_done_wq);
	cancel_work_sync(&sess->drain_work);
	cancel_work_sync(&sess->esparser_queue_work);
	cancel_work_sync(&sess->stateless_run_work);
	cancel_delayed_work_sync(&sess->stateless_stuck_work);

	/* only now: the run may have powered the engine on meanwhile */
	if (vdec_engine_on(sess)) {
		vdec_halt_firmware(sess);
		synchronize_irq(core->irq);

		spin_lock(&core->cur_sess_lock);
		if (core->cur_sess == sess)
			core->cur_sess = NULL;
		spin_unlock(&core->cur_sess_lock);

		if (sess->recycle_thread) {
			kthread_stop(sess->recycle_thread);
			sess->recycle_thread = NULL;
		}

		/* codec_ops->stop() is what disarms the codec-private timer. */
		vdec_poweroff(sess);
		amvdec_free_canvases(sess);
		dma_free_coherent(core->dev, sess->vififo_size,
				  sess->vififo_vaddr, sess->vififo_paddr);
		vdec_reset_timestamps(sess);
		vdec_reset_bufs_recycle(sess);
		vdec_reset_pending_frames(sess);
		kfree(sess->priv);
		sess->priv = NULL;
		sess->status = STATUS_STOPPED;
	} else if (sess->status == STATUS_NEEDS_START) {
		/* Deferred poweron: VIFIFO allocated, hardware never touched. */
		dma_free_coherent(core->dev, sess->vififo_size,
				  sess->vififo_vaddr, sess->vififo_paddr);
		spin_lock(&core->cur_sess_lock);
		if (core->cur_sess == sess)
			core->cur_sess = NULL;
		spin_unlock(&core->cur_sess_lock);
		sess->status = STATUS_STOPPED;
	}

	mutex_unlock(&sess->lock);

	/*
	 * Outside sess->lock, and timer_shutdown_sync() rather than
	 * timer_delete_sync(): vdec_watchdog_cb() re-arms unconditionally, so
	 * only clearing timer->function actually stops it (KI-139).  It is not
	 * inside the locked section because the callback path takes session
	 * state of its own.
	 */
	timer_shutdown_sync(&sess->decode_watchdog);
}

static void vdec_quiesce_sessions(struct amvdec_core *core)
{
	struct amvdec_session *sess;

	mutex_lock(&core->sessions_lock);
	list_for_each_entry(sess, &core->sessions, core_entry)
		vdec_quiesce_session(sess);
	mutex_unlock(&core->sessions_lock);
}

static void vdec_remove(struct platform_device *pdev)
{
	struct amvdec_core *core = platform_get_drvdata(pdev);

	/*
	 * Close the door BEFORE anything else (KI-162).  Once
	 * video_is_registered() is false the V4L2 core answers -ENODEV to
	 * every ioctl, mmap, read, write and poll on the node (v4l2-dev.c), so
	 * no new hardware access can enter the driver from userspace while the
	 * rest of remove() runs; ->release is the one file op that still
	 * arrives, and the open fd's reference keeps the video_device itself
	 * alive until then.  With the door shut, quiescing the live sessions
	 * is a one-shot job rather than a race: it halts the firmware, disarms
	 * the per-session timers that would otherwise fire on unmapped iomem,
	 * and leaves each session STATUS_STOPPED so its eventual close issues
	 * no MMIO.
	 */
	WRITE_ONCE(core->unbound, true);
	twod_decoder_unregister(core->twod_dec_reg);
	core->twod_dec_reg = NULL;
	if (core->vdev_stateless) {
		v4l2_m2m_unregister_media_controller(core->m2m_stateless);
		video_unregister_device(core->vdev_stateless);
	}
	if (core->vdev_mjpeg) {
		v4l2_m2m_unregister_media_controller(core->m2m_mjpeg);
		video_unregister_device(core->vdev_mjpeg);
	}
	/*
	 * N104: the ENCODER node shuts with the others.  It used to be
	 * unregistered by amvenc_cleanup() at the very END of remove(), i.e.
	 * after the power-off block below had already cut HCODEC -- so an
	 * encoder ioctl could still enter the driver against a dead block.
	 */
	if (core->vdev_enc) {
		v4l2_m2m_unregister_media_controller(core->m2m_enc);
		video_unregister_device(core->vdev_enc);
	}
	media_device_unregister(&core->mdev);
	if (core->vdev_dec) {
		v4l2_m2m_unregister_media_controller(core->m2m_dev);
		video_unregister_device(core->vdev_dec);
	}

	/*
	 * Tear down the diag bench BEFORE vdec_debugfs_remove(). diag->diag_dir
	 * is a child of the shared core->debugfs.root, and vdec_debugfs_remove()
	 * calls debugfs_remove_recursive(root), which frees diag_dir too. If diag
	 * runs after, its own debugfs_remove_recursive(diag_dir) double-frees an
	 * already-freed dentry -> down_write() on a freed inode -> Oops 96000004
	 * on every rmmod/rebind once diag is enabled. Order matters.
	 *
	 * And BOTH run before the power-off block below, not after it.  The
	 * debugfs MMIO readers decide whether a block is clocked and then read
	 * it, all under hw_lock -- and when this reorder was written the
	 * power-off calls below took no lock at all, so with the old order an
	 * rmmod racing a `cat` could drop the rail between that decision and the
	 * read, which on a DOS register resets the SoC.  N118 has since put that
	 * block under hw_lock too, which would close the same race a second way;
	 * the ordering stays because it is the one that also covers the
	 * NON-MMIO debugfs readers and needs no lock of its own.
	 * debugfs_remove_recursive() waits for every reader currently inside a
	 * file's ops to leave and lets no new one in, so after it returns there
	 * is nobody left to race: the ordering is the fix, and it needs no lock
	 * of its own.  vdec_diag_exit() manages its own engine power (it powers
	 * off only what it manual-powered), so it is indifferent to running
	 * before rather than after this block.
	 */
	vdec_diag_exit(core);
	vdec_debugfs_remove(core);

	/*
	 * Only now quiesce the sessions.  vdec_poweroff() drops rails, so it
	 * must not run while a debugfs MMIO reader can still be inside a
	 * file's ops -- the same window the reorder above closes, reached from
	 * the other side.
	 */
	vdec_quiesce_sessions(core);
	/*
	 * N104: and the encode session, for the same reason and before the
	 * same power-off block.  It stops the engine under hw_lock and drops
	 * the HCODEC power reference, so the stop_streaming() that arrives
	 * later from the fd's ->release issues no MMIO on unmapped iomem.
	 */
	amvenc_quiesce(core);

	/*
	 * N118: the three cancel_delayed_work_sync() calls stay OUTSIDE hw_lock
	 * -- each work function takes it, so cancelling under it is the ABBA
	 * deadlock hcodec_power_get()'s comment already documents -- but the
	 * power-off calls themselves now run UNDER it.
	 *
	 * Without the lock this block races a vdec_1_power_get() /
	 * hcodec_power_get() that is inside its own hw_lock section issuing
	 * poweron MMIO: a STREAMON arriving here (amvenc_start_streaming() ->
	 * hcodec_power_get() -> vdec_1_power_get() -> amvdec_write_dos()) took
	 * a synchronous external abort on the DOS bus whose clock this block
	 * had just dropped (Oops 96000047, GXL, N107).  Every one of these
	 * three functions is already called under hw_lock from its own idle
	 * work function, so this adds no new lock order -- it makes remove()
	 * use the one the rest of the driver already does.  Paired with the
	 * core->unbound test the *_power_get() functions now make under the
	 * same lock, the two paths are strictly ordered in both directions.
	 */
	cancel_delayed_work_sync(&core->hcodec_poweroff_work);
	cancel_delayed_work_sync(&core->vdec1_poweroff_work);
	cancel_delayed_work_sync(&core->hevc_poweroff_work);
	mutex_lock(&core->hw_lock);
	if (core->hcodec_powered) {
		hcodec_poweroff(core);
		core->hcodec_powered = false;
	}
	if (core->vdec1_powered) {
		vdec_1_poweroff(core);
		core->vdec1_powered = false;
	}
	if (core->hevc_powered) {
		vdec_hevc_power_off(core);
		core->hevc_powered = false;
	}
	mutex_unlock(&core->hw_lock);
	vdec_cooling_exit(core);
	amvenc_cleanup(core);
	media_device_cleanup(&core->mdev);
	v4l2_device_unregister(&core->v4l2_dev);
	amvdec_scratch_free(core);
	/*
	 * The m2m devices and struct amvdec_core itself are NOT freed here --
	 * a still-open file handle dereferences both from vdec_close().  The
	 * devres action drops probe's reference once this returns; the last
	 * close drops the rest.  See vdec_core_release().
	 */
}

static struct platform_driver meson_vdec_driver = {
	.probe = vdec_probe,
	.remove = vdec_remove,
	.driver = {
		.name = "meson-vdec",
		.of_match_table = vdec_dt_match,
	},
};
module_platform_driver(meson_vdec_driver);

/*
 * Codec registry -- allows per-codec modules to register/unregister their
 * amvdec_codec_ops at module load/unload time.  The core's format tables
 * start with codec_ops = NULL for dynamically-registered codecs; registration
 * fills them in, unregistration NULLs them out.
 *
 * The vdec_dt_match table lists all platforms; each platform's format array
 * is scanned on register/unregister.
 */

/* Scan a format array and set/clear codec_ops for matching pixfmt entries */
static int codec_registry_scan(struct amvdec_format *fmts, u32 num,
			       u32 pixfmt, struct amvdec_codec_ops *ops,
			       bool set)
{
	int j, found = 0;

	for (j = 0; j < num; j++) {
		struct amvdec_format *fmt = &fmts[j];

		if (set) {
			if (fmt->pixfmt == pixfmt && !fmt->codec_ops) {
				fmt->codec_ops = ops;
				found++;
			}
		} else {
			if (fmt->pixfmt == pixfmt && fmt->codec_ops == ops) {
				fmt->codec_ops = NULL;
				found++;
			}
		}
	}
	return found;
}

int __amvdec_register_codec(u32 pixfmt, struct amvdec_codec_ops *ops,
			    struct module *owner)
{
	int i, found = 0;

	mutex_lock(&codec_registry_lock);
	ops->owner = owner;
	for (i = 0; vdec_dt_match[i].compatible[0]; i++) {
		const struct vdec_platform *platform = vdec_dt_match[i].data;

		found += codec_registry_scan(platform->formats,
					     platform->num_formats,
					     pixfmt, ops, true);
		if (platform->formats_stateless)
			found += codec_registry_scan(platform->formats_stateless,
						     platform->num_formats_stateless,
						     pixfmt, ops, true);
	}
	mutex_unlock(&codec_registry_lock);

	return found ? 0 : -ENOENT;
}
EXPORT_SYMBOL_GPL(__amvdec_register_codec);

int amvdec_unregister_codec(u32 pixfmt, struct amvdec_codec_ops *ops)
{
	int i;

	mutex_lock(&codec_registry_lock);

	for (i = 0; vdec_dt_match[i].compatible[0]; i++) {
		const struct vdec_platform *platform = vdec_dt_match[i].data;

		codec_registry_scan(platform->formats,
				    platform->num_formats,
				    pixfmt, ops, false);
		if (platform->formats_stateless)
			codec_registry_scan(platform->formats_stateless,
					    platform->num_formats_stateless,
					    pixfmt, ops, false);
	}
	mutex_unlock(&codec_registry_lock);

	return 0;
}
EXPORT_SYMBOL_GPL(amvdec_unregister_codec);

MODULE_DESCRIPTION("Meson video decoder driver for GXBB/GXL/GXM/G12/SM1");
MODULE_AUTHOR("Maxime Jourdan <mjourdan@baylibre.com>");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_LICENSE("GPL");

/*
 * Per-codec modules (meson-vdec-h264, -hevc, -vp9, -mpeg12, -mjpeg, ...)
 * call amvdec_register_codec() to populate codec_ops on the platform
 * format table.  They have no MODULE_DEVICE_TABLE -- nothing triggers
 * their load otherwise.  Declare them as post-load softdeps so modprobe
 * meson-vdec-core (triggered by udev when the platform device matches)
 * automatically loads every per-codec module too.
 *
 * Without this, only the default sess->fmt_out (the first format in the
 * platform table -- HEVC on GXL) would have a chance of being usable,
 * and even then only if the HEVC codec module was loaded by some
 * unrelated means.  Userspace S_FMT to other codecs would find
 * codec_ops == NULL and the next QBUF would NULL-deref in
 * vdec_{1,hevc}_start().
 */
MODULE_SOFTDEP("post: meson-vdec-h264 meson-vdec-h264-mvc meson-vdec-h264-lc "
	       "meson-vdec-hevc meson-vdec-hevc-lc meson-vdec-vp9 meson-vdec-vp9-lc meson-vdec-mpeg12 meson-vdec-mpeg12-lc "
	       "meson-vdec-mpeg4 meson-vdec-mjpeg meson-vdec-avs wave420l");
