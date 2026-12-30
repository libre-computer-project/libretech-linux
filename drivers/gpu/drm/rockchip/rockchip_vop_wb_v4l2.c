// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rockchip VOP writeback as a V4L2 capture device
 *
 * The display's output -- every window, after the VOP's blend -- as NV12 frames
 * from a video capture node, for whoever wants it without being the DRM master:
 * a USB display or camera gadget, under any compositor or none. Each queued
 * buffer is one capture on the VOP_BIG writeback block (rockchip_vop_wb_queue()),
 * so buffers queued ahead capture consecutive frames; a DRM writeback job is
 * refused while this node streams.
 *
 * Format: NV12, one plane, the CbCr rows right after the Y rows. The block has
 * no stride: bytesperline is the width. The size is the CRTC's, or what the
 * block's scaler writes from it: a width that is a multiple of 16 (down to
 * just over a quarter), and the full or half height. It is fixed while
 * streaming, and a mode change fails the queued buffers (a buffer sized for an
 * earlier mode is never written: the block writes the mode's full height).
 * sizeimage carries 16 rows more than NV12 needs, for an encoder that codes
 * 16-row macroblocks. Colour: BT.709 limited range.
 *
 * Buffers are scatter-gather, mapped into the display's IOMMU domain like a
 * GEM object (rockchip_drm_iova_map()), MMAP or imported by DMABUF. A frame
 * written at frame start is handed back from a work item, not the VOP's
 * interrupt: vb2_buffer_done() syncs the whole buffer for the CPU, a cache
 * invalidate of about 1.9 MB that held the interrupt about 260 us a frame.
 *
 * Copyright (C) 2026 Libre Computer
 */

#include <linux/list.h>
#include <linux/module.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <drm/drm_device.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/videobuf2-dma-sg.h>

#include "rockchip_vop_wb.h"

struct rockchip_wb_v4l2 {
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* the queue and the device */
	struct vop *vop;
	struct drm_device *drm;
	struct v4l2_pix_format fmt;
	/* the mode the format was chosen for, and its generation */
	u32 src_width, src_height, gen;
	u32 sequence;
	/* frames written at frame start, handed back by done_work */
	spinlock_t done_lock;
	struct list_head done_list;
	struct work_struct done_work;
};

struct rockchip_wb_v4l2_buf {
	struct vb2_v4l2_buffer vb;
	struct rockchip_vop_wb_job job;
	struct rockchip_drm_iova iova;
	struct rockchip_wb_v4l2 *wv;
	struct list_head done_entry;
	enum vb2_buffer_state state;
};

static struct rockchip_wb_v4l2 *rockchip_wb_v4l2_dev;

/*
 * The format nearest @req_w x @req_h the block writes from the CRTC's mode:
 * the mode's width, or a smaller multiple of 16 the scaler takes (the mode's
 * when none is asked); the mode's height, or half of it when at most half
 * is asked.
 */
static int rockchip_wb_v4l2_fill_fmt(struct rockchip_wb_v4l2 *wv,
				     struct v4l2_pix_format *pix,
				     u32 req_w, u32 req_h, u32 *src_w,
				     u32 *src_h, u32 *gen)
{
	u32 mw, mh, w, h;
	int ret;

	if (!wv->vop)
		return -ENODEV;	/* the display driver unbound (rockchip_wb_v4l2_gone()) */
	ret = rockchip_vop_wb_mode(wv->vop, &mw, &mh, gen);
	if (ret)
		return ret;

	w = mw & ~1u;
	if (req_w && req_w < mw)
		w = max(ALIGN_DOWN(req_w, 16), 16u);
	/* below the scaler's 4:1 limit, or over the block's widest line: the nearest it takes */
	while (w < mw && !rockchip_vop_wb_size_ok(wv->vop, w, mh & ~1u, mw, mh & ~1u))
		w += 16;
	if (w > mw)
		w = mw & ~1u;
	while (!rockchip_vop_wb_size_ok(wv->vop, w, mh & ~1u, mw, mh & ~1u) && w > 16)
		w = ALIGN_DOWN(w - 1, 16);

	h = mh;
	if (req_h && req_h <= mh / 2 && !(mh & 1))
		h = mh / 2;
	h &= ~1u;
	if (!rockchip_vop_wb_size_ok(wv->vop, w, h, mw, mh))
		return -ERANGE;

	pix->width = w;
	pix->height = h;
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = w;
	pix->sizeimage = w * (h * 3 / 2 + 16);
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_709;
	pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_709;
	*src_w = mw;
	*src_h = mh;
	return 0;
}

static int rockchip_wb_v4l2_querycap(struct file *file, void *fh,
				     struct v4l2_capability *cap)
{
	strscpy(cap->driver, "rockchip-writeback", sizeof(cap->driver));
	strscpy(cap->card, "Rockchip VOP display writeback", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:rockchip-writeback", sizeof(cap->bus_info));
	return 0;
}

static int rockchip_wb_v4l2_enum_fmt(struct file *file, void *fh,
				     struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int rockchip_wb_v4l2_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct rockchip_wb_v4l2 *wv = video_drvdata(file);
	u32 sw, sh, gen;

	if (vb2_is_busy(&wv->queue) || wv->fmt.sizeimage) {
		f->fmt.pix = wv->fmt;
		return 0;
	}
	return rockchip_wb_v4l2_fill_fmt(wv, &f->fmt.pix, 0, 0, &sw, &sh, &gen);
}

static int rockchip_wb_v4l2_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct rockchip_wb_v4l2 *wv = video_drvdata(file);
	u32 sw, sh, gen;

	return rockchip_wb_v4l2_fill_fmt(wv, &f->fmt.pix, f->fmt.pix.width,
					 f->fmt.pix.height, &sw, &sh, &gen);
}

static int rockchip_wb_v4l2_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct rockchip_wb_v4l2 *wv = video_drvdata(file);
	u32 sw, sh, gen;
	int ret;

	if (vb2_is_busy(&wv->queue))
		return -EBUSY;
	ret = rockchip_wb_v4l2_fill_fmt(wv, &f->fmt.pix, f->fmt.pix.width,
					f->fmt.pix.height, &sw, &sh, &gen);
	if (ret)
		return ret;
	wv->fmt = f->fmt.pix;
	wv->src_width = sw;
	wv->src_height = sh;
	wv->gen = gen;
	return 0;
}

static int rockchip_wb_v4l2_enum_framesizes(struct file *file, void *fh,
					    struct v4l2_frmsizeenum *fs)
{
	struct rockchip_wb_v4l2 *wv = video_drvdata(file);
	u32 mw, mh, gen;
	int ret;

	if (fs->pixel_format != V4L2_PIX_FMT_NV12)
		return -EINVAL;
	if (!wv->vop)
		return -ENODEV;
	ret = rockchip_vop_wb_mode(wv->vop, &mw, &mh, &gen);
	if (ret)
		return ret;
	/* the mode's size, and its half height; the width as S_FMT rounds it */
	if (fs->index > 1 || (fs->index == 1 && (mh & 1)))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fs->discrete.width = mw & ~1u;
	fs->discrete.height = (fs->index ? mh / 2 : mh) & ~1u;
	return 0;
}

static int rockchip_wb_v4l2_enum_input(struct file *file, void *fh,
				       struct v4l2_input *inp)
{
	if (inp->index)
		return -EINVAL;
	strscpy(inp->name, "Display", sizeof(inp->name));
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	return 0;
}

static int rockchip_wb_v4l2_g_input(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int rockchip_wb_v4l2_s_input(struct file *file, void *fh, unsigned int i)
{
	return i ? -EINVAL : 0;
}

/* V4L2_EVENT_SOURCE_CHANGE: the display went off, or came up at another size */
static int rockchip_wb_v4l2_subscribe_event(struct v4l2_fh *fh,
					    const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);
	return -EINVAL;
}

static const struct v4l2_ioctl_ops rockchip_wb_v4l2_ioctl_ops = {
	.vidioc_querycap = rockchip_wb_v4l2_querycap,
	.vidioc_enum_fmt_vid_cap = rockchip_wb_v4l2_enum_fmt,
	.vidioc_g_fmt_vid_cap = rockchip_wb_v4l2_g_fmt,
	.vidioc_try_fmt_vid_cap = rockchip_wb_v4l2_try_fmt,
	.vidioc_s_fmt_vid_cap = rockchip_wb_v4l2_s_fmt,
	.vidioc_enum_framesizes = rockchip_wb_v4l2_enum_framesizes,
	.vidioc_enum_input = rockchip_wb_v4l2_enum_input,
	.vidioc_g_input = rockchip_wb_v4l2_g_input,
	.vidioc_s_input = rockchip_wb_v4l2_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = rockchip_wb_v4l2_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int rockchip_wb_v4l2_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
					unsigned int *nplanes, unsigned int sizes[],
					struct device *alloc_devs[])
{
	struct rockchip_wb_v4l2 *wv = vb2_get_drv_priv(q);
	int ret;

	/* no format set: the CRTC's, as G_FMT reports it */
	if (!wv->fmt.sizeimage) {
		ret = rockchip_wb_v4l2_fill_fmt(wv, &wv->fmt, 0, 0, &wv->src_width,
						&wv->src_height, &wv->gen);
		if (ret)
			return ret;
	}
	if (*nplanes)
		return sizes[0] < wv->fmt.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = wv->fmt.sizeimage;
	return 0;
}

/* Map the buffer for the display once, when vb2 first has its pages (MMAP or DMABUF) */
static int rockchip_wb_v4l2_buf_init(struct vb2_buffer *vb)
{
	struct rockchip_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct rockchip_wb_v4l2_buf *buf =
		container_of(vbuf, struct rockchip_wb_v4l2_buf, vb);
	struct sg_table *sgt = vb2_dma_sg_plane_desc(vb, 0);

	if (!wv->drm || !sgt)
		return -ENODEV;
	return rockchip_drm_iova_map(wv->drm, sgt, wv->fmt.sizeimage, &buf->iova);
}

static void rockchip_wb_v4l2_buf_cleanup(struct vb2_buffer *vb)
{
	struct rockchip_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct rockchip_wb_v4l2_buf *buf =
		container_of(vbuf, struct rockchip_wb_v4l2_buf, vb);

	if (wv->drm)
		rockchip_drm_iova_unmap(wv->drm, &buf->iova);
}

static int rockchip_wb_v4l2_buf_prepare(struct vb2_buffer *vb)
{
	struct rockchip_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < wv->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, wv->fmt.bytesperline * wv->fmt.height * 3 / 2);
	return 0;
}

/*
 * The frame-start interrupt (or a cancel or abort): one frame written, or
 * failed. Always handed back from done_work: a test of in_hardirq() would miss
 * the force-threaded handler on PREEMPT_RT, and stop_streaming and the unbind
 * flush the work after their cancel.
 */
static void rockchip_wb_v4l2_done(void *ctx, int status)
{
	struct rockchip_wb_v4l2_buf *buf = ctx;
	struct rockchip_wb_v4l2 *wv = buf->wv;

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

static void rockchip_wb_v4l2_done_work(struct work_struct *work)
{
	struct rockchip_wb_v4l2 *wv =
		container_of(work, struct rockchip_wb_v4l2, done_work);
	struct rockchip_wb_v4l2_buf *buf, *tmp;
	LIST_HEAD(done);

	spin_lock_irq(&wv->done_lock);
	list_splice_init(&wv->done_list, &done);
	spin_unlock_irq(&wv->done_lock);
	list_for_each_entry_safe(buf, tmp, &done, done_entry) {
		list_del(&buf->done_entry);
		vb2_buffer_done(&buf->vb.vb2_buf, buf->state);
	}
}

static void rockchip_wb_v4l2_buf_queue(struct vb2_buffer *vb)
{
	struct rockchip_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct rockchip_wb_v4l2_buf *buf =
		container_of(vbuf, struct rockchip_wb_v4l2_buf, vb);
	u32 w = wv->fmt.width, h = wv->fmt.height;
	u32 mw, mh, gen;
	int ret;

	buf->wv = wv;
	buf->job.y = buf->iova.addr;
	buf->job.uv = buf->iova.addr + w * h;
	buf->job.width = w;
	buf->job.height = h;
	buf->job.src_width = wv->src_width;
	buf->job.src_height = wv->src_height;
	buf->job.gen = wv->gen;
	buf->job.done = rockchip_wb_v4l2_done;
	buf->job.ctx = buf;
	if (!wv->vop) {
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
		return;
	}
	ret = rockchip_vop_wb_queue(wv->vop, &buf->job);
	/*
	 * The CRTC was turned off and on since the format was set (a session
	 * restart, a blank and wake), or is between the two in a modeset
	 * (-ENOLINK while it is off). rockchip_vop_wb_mode() waits for the
	 * CRTC's commit: at the same mode size the format still fits, so take
	 * up the new generation and queue again; a CRTC that stays off still
	 * answers -ENOLINK.
	 */
	if ((ret == -ESTALE || ret == -ENOLINK) &&
	    !rockchip_vop_wb_mode(wv->vop, &mw, &mh, &gen) &&
	    mw == wv->src_width && mh == wv->src_height) {
		wv->gen = gen;
		buf->job.gen = gen;
		ret = rockchip_vop_wb_queue(wv->vop, &buf->job);
	}
	if (!ret)
		return;
	/*
	 * No capture for this format: the CRTC is off (-ENOLINK), or its mode
	 * changed size (-ESTALE). Fail the queue, not just this buffer, so the
	 * consumer sees POLLERR and every QBUF fails until it stops streaming
	 * and sets a format again; requeueing an error buffer would only spin.
	 */
	if (ret == -ENOLINK || ret == -ESTALE)
		vb2_queue_error(vb->vb2_queue);
	vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
}

static int rockchip_wb_v4l2_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct rockchip_wb_v4l2 *wv = vb2_get_drv_priv(q);

	wv->sequence = 0;
	return 0;
}

/* Every capture of this queue completed (the running one let finish) before vb2 frees them */
static void rockchip_wb_v4l2_stop_streaming(struct vb2_queue *q)
{
	struct rockchip_wb_v4l2 *wv = vb2_get_drv_priv(q);

	if (wv->vop)
		rockchip_vop_wb_cancel(wv->vop);
	/* and every frame written before the cancel handed back */
	flush_work(&wv->done_work);
}

/*
 * The VOP unbinds: the queue fails from here (a waiting DQBUF wakes with an
 * error), every capture is cancelled, the buffers' display mappings go, and
 * the node goes. Loading the module again after the display binds again
 * brings it back.
 */
static void rockchip_wb_v4l2_gone(void *ctx)
{
	struct rockchip_wb_v4l2 *wv = ctx;

	mutex_lock(&wv->lock);
	vb2_queue_error(&wv->queue);
	rockchip_vop_wb_cancel(wv->vop);
	flush_work(&wv->done_work);
	vb2_queue_release(&wv->queue);
	wv->vop = NULL;
	wv->drm = NULL;
	mutex_unlock(&wv->lock);
	video_unregister_device(&wv->vdev);
	v4l2_info(&wv->v4l2_dev, "display writeback gone (the display driver unbound)\n");
}

/*
 * The CRTC went off, or came up (rockchip_vop_wb_set_changed()). A client
 * learns it from V4L2_EVENT_SOURCE_CHANGE (V4L2_EVENT_SRC_CH_RESOLUTION, the
 * signal lost or resized) instead of from a capture that fails: when the
 * display goes off, and when it comes up at a size other than the one the
 * format was chosen for. Coming back at the same size is no change.
 */
static void rockchip_wb_v4l2_changed(void *ctx, bool on, u32 width, u32 height)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	struct rockchip_wb_v4l2 *wv = ctx;

	if (on && width == READ_ONCE(wv->src_width) &&
	    height == READ_ONCE(wv->src_height))
		return;
	v4l2_event_queue(&wv->vdev, &ev);
}

static const struct vb2_ops rockchip_wb_v4l2_qops = {
	.queue_setup = rockchip_wb_v4l2_queue_setup,
	.buf_init = rockchip_wb_v4l2_buf_init,
	.buf_cleanup = rockchip_wb_v4l2_buf_cleanup,
	.buf_prepare = rockchip_wb_v4l2_buf_prepare,
	.buf_queue = rockchip_wb_v4l2_buf_queue,
	.start_streaming = rockchip_wb_v4l2_start_streaming,
	.stop_streaming = rockchip_wb_v4l2_stop_streaming,
};

static const struct v4l2_file_operations rockchip_wb_v4l2_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int __init rockchip_wb_v4l2_init(void)
{
	struct vop *vop = rockchip_vop_wb_get();
	struct rockchip_wb_v4l2 *wv;
	struct device *dev;
	int ret;

	if (!vop)
		return -ENODEV;

	wv = kzalloc(sizeof(*wv), GFP_KERNEL);
	if (!wv)
		return -ENOMEM;
	wv->vop = vop;
	wv->drm = rockchip_vop_wb_drm(vop);
	/* the display subsystem's device: no IOMMU of its own, so its sg mappings are the pages */
	dev = wv->drm->dev;
	mutex_init(&wv->lock);
	spin_lock_init(&wv->done_lock);
	INIT_LIST_HEAD(&wv->done_list);
	INIT_WORK(&wv->done_work, rockchip_wb_v4l2_done_work);

	ret = v4l2_device_register(dev, &wv->v4l2_dev);
	if (ret)
		goto free;

	wv->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	wv->queue.io_modes = VB2_MMAP | VB2_DMABUF;
	wv->queue.drv_priv = wv;
	wv->queue.buf_struct_size = sizeof(struct rockchip_wb_v4l2_buf);
	wv->queue.ops = &rockchip_wb_v4l2_qops;
	wv->queue.mem_ops = &vb2_dma_sg_memops;
	/*
	 * Userspace reads the captures (change detection) and never writes them, so the cache clean
	 * vb2 runs at each QBUF is wasted: let it say so with V4L2_BUF_FLAG_NO_CACHE_CLEAN, as the
	 * meson and sun8i writeback nodes do. dma-sg buffers are cacheable either way.
	 */
	wv->queue.allow_cache_hints = 1;
	wv->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	wv->queue.min_queued_buffers = 1;
	wv->queue.lock = &wv->lock;
	wv->queue.dev = dev;
	ret = vb2_queue_init(&wv->queue);
	if (ret)
		goto unreg;

	strscpy(wv->vdev.name, "rockchip-writeback", sizeof(wv->vdev.name));
	wv->vdev.v4l2_dev = &wv->v4l2_dev;
	wv->vdev.fops = &rockchip_wb_v4l2_fops;
	wv->vdev.ioctl_ops = &rockchip_wb_v4l2_ioctl_ops;
	wv->vdev.release = video_device_release_empty;
	wv->vdev.lock = &wv->lock;
	wv->vdev.queue = &wv->queue;
	wv->vdev.vfl_dir = VFL_DIR_RX;
	wv->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(&wv->vdev, wv);
	ret = video_register_device(&wv->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto unreg;

	rockchip_wb_v4l2_dev = wv;
	rockchip_vop_wb_set_gone(vop, rockchip_wb_v4l2_gone, wv);
	rockchip_vop_wb_set_changed(vop, rockchip_wb_v4l2_changed, wv);
	v4l2_info(&wv->v4l2_dev, "display writeback capture on %s\n",
		  video_device_node_name(&wv->vdev));
	return 0;

unreg:
	v4l2_device_unregister(&wv->v4l2_dev);
free:
	kfree(wv);
	return ret;
}

static void __exit rockchip_wb_v4l2_exit(void)
{
	struct rockchip_wb_v4l2 *wv = rockchip_wb_v4l2_dev;

	/* no file is open (the module is held while one is), so nothing is queued */
	if (wv->vop) {
		rockchip_vop_wb_set_changed(wv->vop, NULL, NULL);
		rockchip_vop_wb_set_gone(wv->vop, NULL, NULL);
	}
	cancel_work_sync(&wv->done_work);
	if (video_is_registered(&wv->vdev)) {
		vb2_queue_release(&wv->queue);
		video_unregister_device(&wv->vdev);
	}
	v4l2_device_unregister(&wv->v4l2_dev);
	kfree(wv);
}

module_init(rockchip_wb_v4l2_init);
module_exit(rockchip_wb_v4l2_exit);

MODULE_DESCRIPTION("Rockchip VOP display writeback as a V4L2 capture device");
MODULE_AUTHOR("Libre Computer");
MODULE_LICENSE("GPL");
