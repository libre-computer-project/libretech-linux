// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson writeback as a V4L2 capture device
 *
 * The display's output -- every plane, after the VPP blend -- as NV12 frames
 * from a video capture node, for whoever wants it without being the DRM
 * master: a USB camera gadget or a stream, under any compositor or none.
 * Each queued buffer is one job on the DRM writeback connector's VDIN queue
 * (meson_writeback_ext_queue()), so buffers queued ahead capture consecutive
 * frames, and a DRM writeback client and this node take turns on one queue.
 *
 * Format: NV12, one plane, CbCr after the Y rows. The size is the client's
 * (the CRTC's active size until it sets one), fixed while streaming: VDIN0
 * scales the display to it, so a display mode change under a running stream
 * keeps it -- down only, so a mode smaller than the size on either axis fails
 * the captures until it is large enough again. bytesperline the client's (at
 * least the width, a multiple of 64: VDIN0's NV12 odd rows need it), so a
 * buffer can be laid out as an encoder's input and handed to it by DMABUF --
 * up to the stride the canvas LUT can express, past which S_FMT refuses
 * rather than adjust, because there is no layout there to adjust to.
 * Whatever S_FMT accepted, queue_setup, buf_prepare and the queue itself
 * re-derive the length from the stride and the height (meson_wb_geom.h) and
 * refuse a buffer shorter than it. Colour:
 * limited-range BT.709, the VPP's own.
 *
 * Copyright (C) 2026 Libre Computer
 */

#include <linux/atomic.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/wait.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/videobuf2-dma-contig.h>

#include <linux/soc/amlogic/meson-canvas.h>

#include "meson_writeback.h"
#include "meson_wb_geom.h"	/* last: it includes nothing, the types come from above */

struct meson_wb_v4l2 {
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* the queue and the device */
	struct meson_wb_connector *wb;
	struct v4l2_pix_format fmt;
	u32 sequence;
	/* the CRTC's size and scan when it was last lit (meson_wb_v4l2_changed()) */
	u32 lit_w, lit_h;
	bool lit_interlaced;
	atomic_t outstanding;		/* buffers on the writeback queue */
	wait_queue_head_t idle;
	/* SM1: V4L2_CID_MESON_WB_SKIP_UNCHANGED, applied while streaming */
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *skip_ctrl;
};

/*
 * A queued buffer is filled only once the display's picture differs, by the
 * VPP's frame CRC, from the one the last buffer got: a still display fills
 * none, and costs no write and no wakeup. Default off; set to 0 again when
 * the stream stops, so the next client starts with every frame. The buffers
 * then capture one frame each at a vsync, not back to back. SM1 only (the
 * control is absent elsewhere); an interlaced mode is never held.
 */
#define V4L2_CID_MESON_WB_SKIP_UNCHANGED	(V4L2_CID_USER_MESON_WB_BASE + 0)

struct meson_wb_v4l2_buf {
	struct vb2_v4l2_buffer vb;
	struct meson_wb_v4l2 *wv;
};

static struct meson_wb_v4l2 *meson_wb_v4l2_dev;

/*
 * The format at @w x @h (0: the CRTC's current size), with at least @bpl bytes
 * a line. Even sizes up to the CRTC's current size on each axis, since VDIN0
 * only scales down: a larger request is adjusted to the mode, so a client is
 * told at S_FMT what it will get, rather than queueing captures that are all
 * refused. A later mode change under a running stream still fails the
 * captures until the mode is large enough again (the header). 4096 x 4096 is
 * VDIN0's line counters.
 *
 * At an interlaced mode a capture is both fields woven into one frame
 * (V4L2_FIELD_INTERLACED), each field's Y and CbCr rows on every other row
 * (meson_wb_vdin_canvases()), so the height is whole CbCr row pairs, a
 * multiple of 4. The node's SOURCE_CHANGE still says when the scan changes:
 * the field order and the frame's timing change with it.
 */
static int meson_wb_v4l2_fill_fmt(struct meson_wb_v4l2 *wv, struct v4l2_pix_format *pix,
				  u32 w, u32 h, u32 bpl)
{
	u32 mode_w, mode_h;
	u64 size;
	bool interlaced;
	int ret;

	if (!wv->wb)
		return -ENODEV;	/* meson-drm unbound (meson_wb_v4l2_gone()) */
	ret = meson_writeback_ext_mode(wv->wb, &mode_w, &mode_h, &interlaced);
	if (ret)
		return ret;
	w = clamp_t(u32, w ?: mode_w, 16, max_t(u32, 16, min_t(u32, mode_w, 4096))) & ~1u;
	h = clamp_t(u32, h ?: mode_h, 16, max_t(u32, 16, min_t(u32, mode_h, 4096))) &
	    (interlaced ? ~3u : ~1u);
	pix->width = w;
	pix->height = h;
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->field = interlaced ? V4L2_FIELD_INTERLACED : V4L2_FIELD_NONE;
	/*
	 * The stride the hardware needs, and the whole buffer that goes with
	 * it: the client's stride raised to hold its own line and aligned to
	 * 64 (VDIN0's NV12 odd rows), and the CbCr area's half an area added
	 * to the Y area -- in u64, because in u32 a client stride of
	 * 0x55555580 at height 16 came back as 1024 and the node then queued
	 * a 1 KiB buffer against a write that reaches about 1.4 GB past it
	 * (finding K77). A stride past the canvas LUT's width field, or one
	 * whose alignment wrapped, is refused here rather than adjusted: a
	 * size larger than the mode the node can scale to is a format it is
	 * worth telling the client about, a stride past 12 bits of 8-byte
	 * words is not a layout the hardware has at all.
	 */
	if (!meson_wb_nv12_geom(bpl, w, h, MESON_CANVAS_MAX_STRIDE, &pix->bytesperline,
				&size))
		return -EINVAL;
	pix->sizeimage = size;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_709;
	pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_709;
	return 0;
}

static int meson_wb_v4l2_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "meson-writeback", sizeof(cap->driver));
	strscpy(cap->card, "Meson display writeback", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:meson-writeback", sizeof(cap->bus_info));
	return 0;
}

static int meson_wb_v4l2_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int meson_wb_v4l2_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct meson_wb_v4l2 *wv = video_drvdata(file);

	if (vb2_is_busy(&wv->queue)) {
		f->fmt.pix = wv->fmt;
		return 0;
	}
	return meson_wb_v4l2_fill_fmt(wv, &f->fmt.pix, wv->fmt.width, wv->fmt.height,
				      wv->fmt.bytesperline);
}

static int meson_wb_v4l2_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct meson_wb_v4l2 *wv = video_drvdata(file);

	return meson_wb_v4l2_fill_fmt(wv, &f->fmt.pix, f->fmt.pix.width, f->fmt.pix.height,
				      f->fmt.pix.bytesperline);
}

static int meson_wb_v4l2_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct meson_wb_v4l2 *wv = video_drvdata(file);
	int ret;

	if (vb2_is_busy(&wv->queue))
		return -EBUSY;
	ret = meson_wb_v4l2_fill_fmt(wv, &f->fmt.pix, f->fmt.pix.width, f->fmt.pix.height,
				     f->fmt.pix.bytesperline);
	if (!ret)
		wv->fmt = f->fmt.pix;
	return ret;
}

static int meson_wb_v4l2_enum_input(struct file *file, void *fh, struct v4l2_input *inp)
{
	if (inp->index)
		return -EINVAL;
	strscpy(inp->name, "Display", sizeof(inp->name));
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	return 0;
}

static int meson_wb_v4l2_g_input(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int meson_wb_v4l2_s_input(struct file *file, void *fh, unsigned int i)
{
	return i ? -EINVAL : 0;
}

/* V4L2_EVENT_SOURCE_CHANGE: the display went off, or came up at another size */
static int meson_wb_v4l2_subscribe_event(struct v4l2_fh *fh,
					 const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);
	return -EINVAL;
}

static const struct v4l2_ioctl_ops meson_wb_v4l2_ioctl_ops = {
	.vidioc_querycap = meson_wb_v4l2_querycap,
	.vidioc_enum_fmt_vid_cap = meson_wb_v4l2_enum_fmt,
	.vidioc_g_fmt_vid_cap = meson_wb_v4l2_g_fmt,
	.vidioc_try_fmt_vid_cap = meson_wb_v4l2_try_fmt,
	.vidioc_s_fmt_vid_cap = meson_wb_v4l2_s_fmt,
	.vidioc_enum_input = meson_wb_v4l2_enum_input,
	.vidioc_g_input = meson_wb_v4l2_g_input,
	.vidioc_s_input = meson_wb_v4l2_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = meson_wb_v4l2_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int meson_wb_v4l2_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				     unsigned int *nplanes, unsigned int sizes[],
				     struct device *alloc_devs[])
{
	struct meson_wb_v4l2 *wv = vb2_get_drv_priv(q);

	if (!wv->fmt.sizeimage)
		return -EINVAL;	/* no format yet: S_FMT first, the size is the mode's */
	/* The length re-derived from the geometry rather than read back from
	 * the stored sizeimage, so a buffer is never admitted by comparing a
	 * number with itself (K77). */
	if (!meson_wb_nv12_fits(wv->fmt.bytesperline, wv->fmt.height,
				MESON_CANVAS_MAX_STRIDE,
				*nplanes ? sizes[0] : ~(u64)0))
		return -EINVAL;
	if (*nplanes)
		return 0;
	*nplanes = 1;
	sizes[0] = wv->fmt.sizeimage;
	return 0;
}

static int meson_wb_v4l2_buf_prepare(struct vb2_buffer *vb)
{
	struct meson_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);

	/*
	 * The length this buffer has, against the length the stride and the
	 * height the format was set with add up to -- both recomputed here,
	 * not read back from the stored sizeimage. vb2 checks an imported
	 * buffer only against what REQBUFS was given, so this is where a
	 * DMABUF shorter than the capture is refused (K77).
	 */
	if (!meson_wb_nv12_fits(wv->fmt.bytesperline, wv->fmt.height,
				MESON_CANVAS_MAX_STRIDE, vb2_plane_size(vb, 0)))
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, wv->fmt.sizeimage);
	return 0;
}

/*
 * The writeback found the post-blend empty (-ENODATA: no plane on the CRTC):
 * the screen shows the post-blend's dummy colour, limited-range black (Y 16,
 * CbCr 128), so that is the frame. Written through the kernel mapping and
 * cleaned to memory, as the hardware's write would be; a buffer with no
 * kernel mapping (an imported DMABUF) cannot be filled and fails as before.
 */
static int meson_wb_v4l2_fill_black(struct meson_wb_v4l2 *wv, struct vb2_buffer *vb)
{
	u8 *p = vb2_plane_vaddr(vb, 0);
	size_t y = (size_t)wv->fmt.bytesperline * wv->fmt.height;

	if (!p)
		return -ENODATA;
	memset(p, 0x10, y);
	memset(p + y, 0x80, y / 2);
	dma_sync_single_for_device(wv->queue.dev, vb2_dma_contig_plane_dma_addr(vb, 0),
				   y + y / 2, DMA_TO_DEVICE);
	return 0;
}

/* Process context, from the writeback queue's work: one frame written, or failed */
static void meson_wb_v4l2_done(void *ctx, int status)
{
	struct meson_wb_v4l2_buf *buf = ctx;
	struct meson_wb_v4l2 *wv = buf->wv;

	if (status == -ENODATA)
		status = meson_wb_v4l2_fill_black(wv, &buf->vb.vb2_buf);

	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	buf->vb.sequence = wv->sequence++;
	buf->vb.field = wv->fmt.field ?: V4L2_FIELD_NONE;	/* as S_FMT took it */
	vb2_buffer_done(&buf->vb.vb2_buf, status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	if (atomic_dec_and_test(&wv->outstanding))
		wake_up(&wv->idle);
}

static void meson_wb_v4l2_buf_queue(struct vb2_buffer *vb)
{
	struct meson_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct meson_wb_v4l2_buf *buf = container_of(vbuf, struct meson_wb_v4l2_buf, vb);
	dma_addr_t y = vb2_dma_contig_plane_dma_addr(vb, 0);
	u32 bpl = wv->fmt.bytesperline;
	u64 uv_off = (u64)bpl * wv->fmt.height;

	buf->wv = wv;
	atomic_inc(&wv->outstanding);
	/*
	 * The CbCr rows start a whole Y area past the Y rows, so the offset is
	 * 64-bit: in u32 the stride that wrapped the size wrapped this with it,
	 * and the job went out with a CbCr address about 1.4 GB below the buffer
	 * it was meant to fill (K77). The buffer's own length goes down with it,
	 * so the code that programs the write bounds it against the memory --
	 * the last point before the hardware where both numbers are in one
	 * place (meson_writeback_ext_queue()).
	 */
	if (!wv->wb || meson_writeback_ext_queue(wv->wb, y, y + uv_off, wv->fmt.width,
				      wv->fmt.height, bpl, vb2_plane_size(vb, 0),
				      meson_wb_v4l2_done, buf)) {
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
		if (atomic_dec_and_test(&wv->outstanding))
			wake_up(&wv->idle);
	}
}

/* Under wv->lock: the ioctls' lock, and stop_streaming()'s caller holds it */
static int meson_wb_v4l2_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct meson_wb_v4l2 *wv = container_of(ctrl->handler, struct meson_wb_v4l2, ctrls);

	if (ctrl->id != V4L2_CID_MESON_WB_SKIP_UNCHANGED)
		return -EINVAL;
	if (wv->wb && vb2_is_streaming(&wv->queue))
		return meson_writeback_ext_set_skip_unchanged(wv->wb, ctrl->val);
	return 0;
}

static const struct v4l2_ctrl_ops meson_wb_v4l2_ctrl_ops = {
	.s_ctrl = meson_wb_v4l2_s_ctrl,
};

static const struct v4l2_ctrl_config meson_wb_v4l2_skip_cfg = {
	.ops = &meson_wb_v4l2_ctrl_ops,
	.id = V4L2_CID_MESON_WB_SKIP_UNCHANGED,
	.name = "Skip Unchanged Frames",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 0,
};

static int meson_wb_v4l2_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct meson_wb_v4l2 *wv = vb2_get_drv_priv(q);

	wv->sequence = 0;
	if (wv->skip_ctrl && wv->wb && v4l2_ctrl_g_ctrl(wv->skip_ctrl))
		meson_writeback_ext_set_skip_unchanged(wv->wb, true);
	return 0;
}

/*
 * Cancel this queue's writeback jobs (a writing one has its write turned off)
 * and wait for their completions, which return the buffers: vb2 frees them
 * after this, so no job may still point at one. A job waits for vsync, which
 * a display that is off never gives, so waiting alone could hang here: after
 * 2 s the rest are detached, which returns their buffers at once and calls
 * nothing of this node's for them again. Returning with them still queued let
 * a late completion hand vb2 a buffer it had already taken back, or freed.
 */
static void meson_wb_v4l2_stop_streaming(struct vb2_queue *q)
{
	struct meson_wb_v4l2 *wv = vb2_get_drv_priv(q);
	int n;

	if (wv->skip_ctrl)
		v4l2_ctrl_s_ctrl(wv->skip_ctrl, 0);
	if (!wv->wb)
		return;	/* meson_wb_v4l2_gone() detached every job */
	meson_writeback_ext_set_skip_unchanged(wv->wb, false);
	meson_writeback_ext_cancel(wv->wb, meson_wb_v4l2_done);
	if (wait_event_timeout(wv->idle, !atomic_read(&wv->outstanding),
			       msecs_to_jiffies(2000)))
		return;
	n = meson_writeback_ext_detach(wv->wb, meson_wb_v4l2_done);
	v4l2_warn(&wv->v4l2_dev, "%d capture(s) still queued 2 s after stream off: returned\n", n);
}

/*
 * meson-drm unbinds (meson_writeback_destroy()): the queue fails from here
 * (a waiting DQBUF wakes with an error), every job is cancelled and detached,
 * so its buffer comes back now, and the node goes. The file handles still open
 * keep working against nothing until they close; loading the module again
 * after meson-drm binds again brings the node back.
 */
static void meson_wb_v4l2_gone(void *ctx)
{
	struct meson_wb_v4l2 *wv = ctx;

	mutex_lock(&wv->lock);
	vb2_queue_error(&wv->queue);
	meson_writeback_ext_cancel(wv->wb, meson_wb_v4l2_done);
	meson_writeback_ext_detach(wv->wb, meson_wb_v4l2_done);
	wv->wb = NULL;
	mutex_unlock(&wv->lock);
	video_unregister_device(&wv->vdev);
	v4l2_info(&wv->v4l2_dev, "display writeback gone (meson-drm unbound)\n");
}

/*
 * The CRTC went off or came up (meson_writeback_ext_set_changed(), from the
 * commit). VDIN0 keeps capturing through a mode change at the format's size,
 * scaling a larger mode into it, so without this a client could not tell.
 * V4L2_EVENT_SOURCE_CHANGE (V4L2_EVENT_SRC_CH_RESOLUTION, the signal lost or
 * resized) goes out when the display goes off, and when it comes up at a size
 * or a scan (interlaced or progressive) other than the one it was last lit at;
 * the same mode again is no change. The scan matters at one size too: 1080i
 * captures woven fields and 1080p frames (meson_wb_v4l2_fill_fmt()), with
 * their own field order and timing, so a client is told to read the format
 * again.
 * The scan is the one the commit just noted (meson_writeback_crtc_changed()
 * sets it before it calls this), read under the writeback's spinlock only.
 */
static void meson_wb_v4l2_changed(void *ctx, bool on, u32 width, u32 height)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	struct meson_wb_v4l2 *wv = ctx;

	if (on) {
		u32 w, h;
		bool interlaced = false;

		if (!wv->wb || meson_writeback_ext_mode(wv->wb, &w, &h, &interlaced))
			interlaced = false;
		if (width == wv->lit_w && height == wv->lit_h && interlaced == wv->lit_interlaced)
			return;
		wv->lit_w = width;
		wv->lit_h = height;
		wv->lit_interlaced = interlaced;
	}
	v4l2_event_queue(&wv->vdev, &ev);
}

static const struct vb2_ops meson_wb_v4l2_qops = {
	.queue_setup = meson_wb_v4l2_queue_setup,
	.buf_prepare = meson_wb_v4l2_buf_prepare,
	.buf_queue = meson_wb_v4l2_buf_queue,
	.start_streaming = meson_wb_v4l2_start_streaming,
	.stop_streaming = meson_wb_v4l2_stop_streaming,
};

static const struct v4l2_file_operations meson_wb_v4l2_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int __init meson_wb_v4l2_init(void)
{
	struct meson_wb_connector *wb = meson_writeback_ext_get();
	struct meson_wb_v4l2 *wv;
	struct device *dev;
	int ret;

	if (!wb)
		return -ENODEV;
	dev = meson_writeback_ext_device(wb);

	wv = kzalloc(sizeof(*wv), GFP_KERNEL);
	if (!wv)
		return -ENOMEM;
	wv->wb = wb;
	mutex_init(&wv->lock);
	init_waitqueue_head(&wv->idle);
	atomic_set(&wv->outstanding, 0);

	ret = v4l2_device_register(dev, &wv->v4l2_dev);
	if (ret)
		goto free;

	v4l2_ctrl_handler_init(&wv->ctrls, 1);
	if (meson_writeback_ext_has_crc(wb))
		wv->skip_ctrl = v4l2_ctrl_new_custom(&wv->ctrls, &meson_wb_v4l2_skip_cfg, NULL);
	ret = wv->ctrls.error;
	if (ret)
		goto unreg;
	if (wv->skip_ctrl)
		wv->vdev.ctrl_handler = &wv->ctrls;

	wv->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	wv->queue.io_modes = VB2_MMAP | VB2_DMABUF;
	wv->queue.drv_priv = wv;
	wv->queue.buf_struct_size = sizeof(struct meson_wb_v4l2_buf);
	wv->queue.ops = &meson_wb_v4l2_qops;
	wv->queue.mem_ops = &vb2_dma_contig_memops;
	wv->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	wv->queue.min_queued_buffers = 1;
	wv->queue.lock = &wv->lock;
	wv->queue.dev = dev;
	/*
	 * A client that reads the pictures with the CPU may ask for cacheable
	 * buffers (V4L2_MEMORY_FLAG_NON_COHERENT): vb2 syncs them around each
	 * capture. Coherent ones are uncached here, and a whole frame read out
	 * of one ran at about 135 MB/s on SM1 (usb-displayd's change detection).
	 */
	wv->queue.allow_cache_hints = 1;
	ret = vb2_queue_init(&wv->queue);
	if (ret)
		goto unreg;

	strscpy(wv->vdev.name, "meson-writeback", sizeof(wv->vdev.name));
	wv->vdev.v4l2_dev = &wv->v4l2_dev;
	wv->vdev.fops = &meson_wb_v4l2_fops;
	wv->vdev.ioctl_ops = &meson_wb_v4l2_ioctl_ops;
	wv->vdev.release = video_device_release_empty;
	wv->vdev.lock = &wv->lock;
	wv->vdev.queue = &wv->queue;
	wv->vdev.vfl_dir = VFL_DIR_RX;
	wv->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(&wv->vdev, wv);
	ret = video_register_device(&wv->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto unreg;

	meson_wb_v4l2_dev = wv;
	{
		/* the mode the display is lit at now: a later enable at it is no change */
		if (meson_writeback_ext_mode(wb, &wv->lit_w, &wv->lit_h, &wv->lit_interlaced)) {
			wv->lit_w = wv->lit_h = 0;
			wv->lit_interlaced = false;
		}
	}
	meson_writeback_ext_set_gone(wb, meson_wb_v4l2_gone, wv);
	meson_writeback_ext_set_changed(wb, meson_wb_v4l2_changed, wv);
	v4l2_info(&wv->v4l2_dev, "display writeback capture on %s\n",
		  video_device_node_name(&wv->vdev));
	return 0;

unreg:
	v4l2_ctrl_handler_free(&wv->ctrls);
	v4l2_device_unregister(&wv->v4l2_dev);
free:
	kfree(wv);
	return ret;
}

static void __exit meson_wb_v4l2_exit(void)
{
	struct meson_wb_v4l2 *wv = meson_wb_v4l2_dev;

	/* no file is open (the module is held while one is), so nothing is queued */
	if (wv->wb) {
		meson_writeback_ext_set_changed(wv->wb, NULL, NULL);
		meson_writeback_ext_set_gone(wv->wb, NULL, NULL);
	}
	if (video_is_registered(&wv->vdev))
		video_unregister_device(&wv->vdev);
	v4l2_ctrl_handler_free(&wv->ctrls);
	v4l2_device_unregister(&wv->v4l2_dev);
	kfree(wv);
}

module_init(meson_wb_v4l2_init);
module_exit(meson_wb_v4l2_exit);

MODULE_DESCRIPTION("Amlogic Meson display writeback as a V4L2 capture device");
MODULE_AUTHOR("Libre Computer");
MODULE_LICENSE("GPL");
