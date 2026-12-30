// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Allwinner DE2 writeback as a V4L2 capture device
 *
 * The display's output -- every layer, after the mixer's blend -- as NV12
 * frames from a video capture node, for whoever wants it without being the DRM
 * master: a USB display or camera gadget, under any compositor or none. Each
 * queued buffer is one capture on the writeback block (sun8i_wb_ext_queue()),
 * so buffers queued ahead capture consecutive frames; a DRM writeback job is
 * refused while this node streams.
 *
 * Format: NV12, one plane, CbCr after the Y rows (at bytesperline x height).
 * The size is the CRTC's active size or any smaller one the client asks for, at
 * most 2048 wide (4:2:0 leaves the block through a 2048-pixel line); the block's
 * coarse and fine scalers take the picture down to it. With none asked, the
 * CRTC's size, or for a mode over 2048 wide the largest that fits with the
 * same aspect. Fixed while streaming. bytesperline the client's, at least the
 * width and a multiple of 16, so a buffer can be an encoder's input as it is, handed over by DMABUF;
 * sizeimage carries 16 rows more than NV12 needs, since an encoder that codes
 * 16-row macroblocks reads past a 1080-line picture's chroma. Colour: BT.709
 * limited range, the block's CSC.
 *
 * A frame written at vblank is handed back from a work item, not the TCON's
 * interrupt: vb2_buffer_done() syncs the whole buffer for the CPU, a cache
 * invalidate of the picture that a client asking for cacheable buffers
 * otherwise pays inside the hard interrupt every frame.
 *
 * Copyright (C) 2026 Libre Computer
 */

#include <linux/atomic.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/videobuf2-dma-contig.h>

#include "sun8i_wb.h"

struct sun8i_wb_v4l2 {
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* the queue and the device */
	struct sun8i_wb *wb;
	struct v4l2_pix_format fmt;
	/* the CRTC size the format was chosen for: the jobs' source */
	u32 src_width, src_height;
	struct v4l2_rect crop;
	u32 sequence;
	/* frames written at vblank, handed back by done_work */
	spinlock_t done_lock;
	struct list_head done_list;
	struct work_struct done_work;
};

struct sun8i_wb_v4l2_buf {
	struct vb2_v4l2_buffer vb;
	struct sun8i_wb_ext_job job;
	struct sun8i_wb_v4l2 *wv;
	struct list_head done_entry;
	enum vb2_buffer_state state;
};

static struct sun8i_wb_v4l2 *sun8i_wb_v4l2_dev;

#define SUN8I_WB_V4L2_MAX_WIDTH		2048	/* 4:2:0 leaves the block through a 2048-pixel line */

/*
 * The format nearest @req_w x @req_h (0: the default) the block writes from the
 * CRTC's mode, with at least @bpl bytes a line; the mode in @src_w x @src_h
 */
static int sun8i_wb_v4l2_fill_fmt(struct sun8i_wb_v4l2 *wv, struct v4l2_pix_format *pix,
				  u32 req_w, u32 req_h, u32 bpl, u32 *src_w, u32 *src_h)
{
	u32 mw, mh, w, h;
	int ret;

	if (!wv->wb)
		return -ENODEV;	/* the display driver unbound (sun8i_wb_v4l2_gone()) */
	ret = sun8i_wb_ext_mode(wv->wb, &mw, &mh);
	if (ret)
		return ret;

	if (!req_w && !req_h) {
		/* the mode's size, or the largest same-aspect one that fits the line */
		w = min(mw, SUN8I_WB_V4L2_MAX_WIDTH);
		h = div_u64((u64)mh * w, mw);
	} else {
		w = req_w ? req_w : div_u64((u64)mw * req_h, mh);
		h = req_h ? req_h : div_u64((u64)mh * req_w, mw);
		w = min3(w, mw, SUN8I_WB_V4L2_MAX_WIDTH);
		h = min(h, mh);
	}
	w = max(w & ~1u, (u32)SUN8I_WB_MIN_WIDTH);
	h = max(h & ~1u, (u32)SUN8I_WB_MIN_HEIGHT);
	*src_w = mw;
	*src_h = mh;

	pix->width = w;
	pix->height = h;
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = ALIGN(max(bpl, pix->width), 16);
	pix->sizeimage = pix->bytesperline * (pix->height * 3 / 2 + 16);
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_709;
	pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_709;
	return 0;
}

static int sun8i_wb_v4l2_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "sun8i-writeback", sizeof(cap->driver));
	strscpy(cap->card, "Allwinner DE2 display writeback", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:sun8i-writeback", sizeof(cap->bus_info));
	return 0;
}

static int sun8i_wb_v4l2_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int sun8i_wb_v4l2_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct sun8i_wb_v4l2 *wv = video_drvdata(file);

	u32 sw, sh;

	if (vb2_is_busy(&wv->queue)) {
		f->fmt.pix = wv->fmt;
		return 0;
	}
	/* the size set last, against the CRTC as it is now */
	return sun8i_wb_v4l2_fill_fmt(wv, &f->fmt.pix, wv->fmt.width, wv->fmt.height,
				      wv->fmt.bytesperline, &sw, &sh);
}

static int sun8i_wb_v4l2_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct sun8i_wb_v4l2 *wv = video_drvdata(file);
	u32 sw, sh;

	return sun8i_wb_v4l2_fill_fmt(wv, &f->fmt.pix, f->fmt.pix.width, f->fmt.pix.height,
				      f->fmt.pix.bytesperline, &sw, &sh);
}

static int sun8i_wb_v4l2_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct sun8i_wb_v4l2 *wv = video_drvdata(file);
	u32 sw, sh;
	int ret;

	if (vb2_is_busy(&wv->queue))
		return -EBUSY;
	ret = sun8i_wb_v4l2_fill_fmt(wv, &f->fmt.pix, f->fmt.pix.width, f->fmt.pix.height,
				     f->fmt.pix.bytesperline, &sw, &sh);
	if (!ret) {
		wv->fmt = f->fmt.pix;
		wv->src_width = sw;
		wv->src_height = sh;
	}
	return ret;
}

static int sun8i_wb_v4l2_enum_input(struct file *file, void *fh, struct v4l2_input *inp)
{
	if (inp->index)
		return -EINVAL;
	strscpy(inp->name, "Display", sizeof(inp->name));
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	return 0;
}

static int sun8i_wb_v4l2_g_input(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int sun8i_wb_v4l2_s_input(struct file *file, void *fh, unsigned int i)
{
	return i ? -EINVAL : 0;
}

/* V4L2_EVENT_SOURCE_CHANGE: the display went off, or came up at another size */
static int sun8i_wb_v4l2_subscribe_event(struct v4l2_fh *fh,
					 const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);
	return -EINVAL;
}

static int sun8i_wb_v4l2_g_selection(struct file *file, void *priv,
				     struct v4l2_selection *s)
{
	struct sun8i_wb_v4l2 *wv = video_drvdata(file);
	u32 sw, sh;
	int ret;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	ret = sun8i_wb_ext_mode(wv->wb, &sw, &sh);
	if (ret)
		return ret;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = sw;
		s->r.height = sh;
		return 0;
	case V4L2_SEL_TGT_CROP:
		if (wv->crop.width && wv->crop.height &&
		    wv->crop.left + wv->crop.width <= sw &&
		    wv->crop.top + wv->crop.height <= sh) {
			s->r = wv->crop;
		} else {
			s->r.left = 0;
			s->r.top = 0;
			s->r.width = sw;
			s->r.height = sh;
		}
		return 0;
	default:
		return -EINVAL;
	}
}

static int sun8i_wb_v4l2_s_selection(struct file *file, void *priv,
				     struct v4l2_selection *s)
{
	struct sun8i_wb_v4l2 *wv = video_drvdata(file);
	u32 sw, sh;
	struct v4l2_rect r;
	int ret;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE ||
	    s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (vb2_is_busy(&wv->queue))
		return -EBUSY;
	ret = sun8i_wb_ext_mode(wv->wb, &sw, &sh);
	if (ret)
		return ret;

	r.left = clamp_t(u32, max(0, s->r.left), 0, sw - SUN8I_WB_MIN_WIDTH) & ~1U;
	r.top = clamp_t(u32, max(0, s->r.top), 0, sh - SUN8I_WB_MIN_HEIGHT) & ~1U;
	r.width = clamp_t(u32, s->r.width, SUN8I_WB_MIN_WIDTH, sw - r.left) & ~1U;
	r.height = clamp_t(u32, s->r.height, SUN8I_WB_MIN_HEIGHT, sh - r.top) & ~1U;
	if (r.width < SUN8I_WB_MIN_WIDTH)
		r.width = SUN8I_WB_MIN_WIDTH;
	if (r.height < SUN8I_WB_MIN_HEIGHT)
		r.height = SUN8I_WB_MIN_HEIGHT;

	wv->crop = r;
	s->r = r;
	return 0;
}

static const struct v4l2_ioctl_ops sun8i_wb_v4l2_ioctl_ops = {
	.vidioc_querycap = sun8i_wb_v4l2_querycap,
	.vidioc_enum_fmt_vid_cap = sun8i_wb_v4l2_enum_fmt,
	.vidioc_g_fmt_vid_cap = sun8i_wb_v4l2_g_fmt,
	.vidioc_try_fmt_vid_cap = sun8i_wb_v4l2_try_fmt,
	.vidioc_s_fmt_vid_cap = sun8i_wb_v4l2_s_fmt,
	.vidioc_g_selection = sun8i_wb_v4l2_g_selection,
	.vidioc_s_selection = sun8i_wb_v4l2_s_selection,
	.vidioc_enum_input = sun8i_wb_v4l2_enum_input,
	.vidioc_g_input = sun8i_wb_v4l2_g_input,
	.vidioc_s_input = sun8i_wb_v4l2_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = sun8i_wb_v4l2_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int sun8i_wb_v4l2_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				     unsigned int *nplanes, unsigned int sizes[],
				     struct device *alloc_devs[])
{
	struct sun8i_wb_v4l2 *wv = vb2_get_drv_priv(q);
	int ret;

	/* no format set: the CRTC's, as G_FMT reports it */
	if (!wv->fmt.sizeimage) {
		ret = sun8i_wb_v4l2_fill_fmt(wv, &wv->fmt, 0, 0, 0, &wv->src_width,
					     &wv->src_height);
		if (ret)
			return ret;
	}
	if (*nplanes)
		return sizes[0] < wv->fmt.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = wv->fmt.sizeimage;
	return 0;
}

static int sun8i_wb_v4l2_buf_prepare(struct vb2_buffer *vb)
{
	struct sun8i_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < wv->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, wv->fmt.bytesperline * wv->fmt.height * 3 / 2);
	return 0;
}

/*
 * The vblank interrupt (or the cancel, process context): one frame written, or
 * failed. Always handed back from done_work: a test of in_hardirq() would miss
 * the force-threaded handler on PREEMPT_RT, and both cancel callers flush the
 * work before they return.
 */
static void sun8i_wb_v4l2_done(void *ctx, int status)
{
	struct sun8i_wb_v4l2_buf *buf = ctx;
	struct sun8i_wb_v4l2 *wv = buf->wv;
	enum vb2_buffer_state state = status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE;
	unsigned long flags;

	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	buf->vb.sequence = wv->sequence++;
	buf->vb.field = V4L2_FIELD_NONE;
	buf->state = state;
	spin_lock_irqsave(&wv->done_lock, flags);
	list_add_tail(&buf->done_entry, &wv->done_list);
	spin_unlock_irqrestore(&wv->done_lock, flags);
	queue_work(system_highpri_wq, &wv->done_work);
}

static void sun8i_wb_v4l2_done_work(struct work_struct *work)
{
	struct sun8i_wb_v4l2 *wv = container_of(work, struct sun8i_wb_v4l2, done_work);
	struct sun8i_wb_v4l2_buf *buf, *tmp;
	LIST_HEAD(done);

	spin_lock_irq(&wv->done_lock);
	list_splice_init(&wv->done_list, &done);
	spin_unlock_irq(&wv->done_lock);
	list_for_each_entry_safe(buf, tmp, &done, done_entry) {
		list_del(&buf->done_entry);
		vb2_buffer_done(&buf->vb.vb2_buf, buf->state);
	}
}

static void sun8i_wb_v4l2_buf_queue(struct vb2_buffer *vb)
{
	struct sun8i_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct sun8i_wb_v4l2_buf *buf = container_of(vbuf, struct sun8i_wb_v4l2_buf, vb);
	dma_addr_t y = vb2_dma_contig_plane_dma_addr(vb, 0);
	u32 bpl = wv->fmt.bytesperline;

	buf->wv = wv;
	buf->job.y = y;
	buf->job.uv = y + bpl * wv->fmt.height;
	buf->job.width = wv->fmt.width;
	buf->job.height = wv->fmt.height;
	buf->job.src_width = wv->src_width;
	buf->job.src_height = wv->src_height;
	if (wv->crop.width && wv->crop.height &&
	    wv->crop.left + wv->crop.width <= wv->src_width &&
	    wv->crop.top + wv->crop.height <= wv->src_height) {
		buf->job.crop_x = wv->crop.left;
		buf->job.crop_y = wv->crop.top;
		buf->job.crop_w = wv->crop.width;
		buf->job.crop_h = wv->crop.height;
	} else {
		buf->job.crop_x = 0;
		buf->job.crop_y = 0;
		buf->job.crop_w = 0;
		buf->job.crop_h = 0;
	}
	buf->job.pitch = bpl;
	buf->job.done = sun8i_wb_v4l2_done;
	buf->job.ctx = buf;
	if (!wv->wb || sun8i_wb_ext_queue(wv->wb, &buf->job))
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
}

static int sun8i_wb_v4l2_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct sun8i_wb_v4l2 *wv = vb2_get_drv_priv(q);

	wv->sequence = 0;
	return 0;
}

/*
 * Cancel this queue's captures (the one being written is stopped): each is
 * completed, so vb2 has every buffer back before it frees them.
 */
static void sun8i_wb_v4l2_stop_streaming(struct vb2_queue *q)
{
	struct sun8i_wb_v4l2 *wv = vb2_get_drv_priv(q);

	if (wv->wb)
		sun8i_wb_ext_cancel(wv->wb, sun8i_wb_v4l2_done);
	/* and every frame written before the cancel handed back */
	flush_work(&wv->done_work);
}

/*
 * The display driver unbinds: the queue fails from here (a waiting DQBUF wakes
 * with an error), every capture is cancelled, and the node goes. Loading the
 * module again after the display binds again brings it back.
 */
static void sun8i_wb_v4l2_gone(void *ctx)
{
	struct sun8i_wb_v4l2 *wv = ctx;

	mutex_lock(&wv->lock);
	vb2_queue_error(&wv->queue);
	sun8i_wb_ext_cancel(wv->wb, sun8i_wb_v4l2_done);
	flush_work(&wv->done_work);
	wv->wb = NULL;
	mutex_unlock(&wv->lock);
	video_unregister_device(&wv->vdev);
	v4l2_info(&wv->v4l2_dev, "display writeback gone (the display driver unbound)\n");
}

/*
 * The CRTC went off or came up (sun8i_wb_ext_set_changed()). Through a mode
 * change the block keeps capturing at the format's old input size, so a
 * client learns of it here: V4L2_EVENT_SOURCE_CHANGE
 * (V4L2_EVENT_SRC_CH_RESOLUTION, the signal lost or resized) when the display
 * goes off, and when it comes up at a size other than the one the format was
 * chosen for. Coming back at that size is no change.
 */
static void sun8i_wb_v4l2_changed(void *ctx, bool on, u32 width, u32 height)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	struct sun8i_wb_v4l2 *wv = ctx;

	if (on && width == READ_ONCE(wv->src_width) &&
	    height == READ_ONCE(wv->src_height))
		return;
	v4l2_event_queue(&wv->vdev, &ev);
}

static const struct vb2_ops sun8i_wb_v4l2_qops = {
	.queue_setup = sun8i_wb_v4l2_queue_setup,
	.buf_prepare = sun8i_wb_v4l2_buf_prepare,
	.buf_queue = sun8i_wb_v4l2_buf_queue,
	.start_streaming = sun8i_wb_v4l2_start_streaming,
	.stop_streaming = sun8i_wb_v4l2_stop_streaming,
};

static const struct v4l2_file_operations sun8i_wb_v4l2_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int __init sun8i_wb_v4l2_init(void)
{
	struct sun8i_wb *wb = sun8i_wb_ext_get();
	struct sun8i_wb_v4l2 *wv;
	struct device *dev;
	int ret;

	if (!wb)
		return -ENODEV;
	dev = sun8i_wb_ext_device(wb);

	wv = kzalloc(sizeof(*wv), GFP_KERNEL);
	if (!wv)
		return -ENOMEM;
	wv->wb = wb;
	mutex_init(&wv->lock);
	spin_lock_init(&wv->done_lock);
	INIT_LIST_HEAD(&wv->done_list);
	INIT_WORK(&wv->done_work, sun8i_wb_v4l2_done_work);

	ret = v4l2_device_register(dev, &wv->v4l2_dev);
	if (ret)
		goto free;

	wv->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	wv->queue.io_modes = VB2_MMAP | VB2_DMABUF;
	wv->queue.drv_priv = wv;
	wv->queue.buf_struct_size = sizeof(struct sun8i_wb_v4l2_buf);
	wv->queue.ops = &sun8i_wb_v4l2_qops;
	wv->queue.mem_ops = &vb2_dma_contig_memops;
	wv->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	wv->queue.min_queued_buffers = 1;
	wv->queue.lock = &wv->lock;
	wv->queue.dev = dev;
	/* a client that reads the pictures with the CPU may ask for cacheable buffers */
	wv->queue.allow_cache_hints = 1;
	ret = vb2_queue_init(&wv->queue);
	if (ret)
		goto unreg;

	strscpy(wv->vdev.name, "sun8i-writeback", sizeof(wv->vdev.name));
	wv->vdev.v4l2_dev = &wv->v4l2_dev;
	wv->vdev.fops = &sun8i_wb_v4l2_fops;
	wv->vdev.ioctl_ops = &sun8i_wb_v4l2_ioctl_ops;
	wv->vdev.release = video_device_release_empty;
	wv->vdev.lock = &wv->lock;
	wv->vdev.queue = &wv->queue;
	wv->vdev.vfl_dir = VFL_DIR_RX;
	wv->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(&wv->vdev, wv);
	ret = video_register_device(&wv->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto unreg;

	sun8i_wb_v4l2_dev = wv;
	sun8i_wb_ext_set_gone(wb, sun8i_wb_v4l2_gone, wv);
	sun8i_wb_ext_set_changed(wb, sun8i_wb_v4l2_changed, wv);
	v4l2_info(&wv->v4l2_dev, "display writeback capture on %s\n",
		  video_device_node_name(&wv->vdev));
	return 0;

unreg:
	v4l2_device_unregister(&wv->v4l2_dev);
free:
	kfree(wv);
	return ret;
}

static void __exit sun8i_wb_v4l2_exit(void)
{
	struct sun8i_wb_v4l2 *wv = sun8i_wb_v4l2_dev;

	/* no file is open (the module is held while one is), so nothing is queued */
	if (wv->wb) {
		sun8i_wb_ext_set_changed(wv->wb, NULL, NULL);
		sun8i_wb_ext_set_gone(wv->wb, NULL, NULL);
	}
	cancel_work_sync(&wv->done_work);
	if (video_is_registered(&wv->vdev))
		video_unregister_device(&wv->vdev);
	v4l2_device_unregister(&wv->v4l2_dev);
	kfree(wv);
}

module_init(sun8i_wb_v4l2_init);
module_exit(sun8i_wb_v4l2_exit);

MODULE_DESCRIPTION("Allwinner DE2 display writeback as a V4L2 capture device");
MODULE_AUTHOR("Libre Computer");
MODULE_LICENSE("GPL");
