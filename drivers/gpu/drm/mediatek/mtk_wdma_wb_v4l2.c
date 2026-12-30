// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek DISP_WDMA writeback as a V4L2 capture device
 *
 * The display's output -- the CRTC's picture, every plane, after the blend --
 * as XRGB8888 frames from a video capture node, for whoever wants it without
 * being the DRM master: a USB display or camera gadget, under any compositor
 * or none. It rides the cross-system tap (MT8188: the vdosys1 HDMI CRTC into
 * vdosys0's DISP_WDMA0, mtk_wdma_wb.h): each queued buffer is one capture of a
 * settled frame, and buffers queued ahead take consecutive frames. A DRM
 * writeback job and a capture here refuse each other (-EBUSY).
 *
 * Format: XRGB8888 (V4L2_PIX_FMT_XBGR32), rows width * 4 bytes apart, the
 * CRTC's mode size, fixed while streaming. Colour: sRGB, full range.
 *
 * The engine writes each frame a few hundred bytes early (the link's skew):
 * every buffer is mapped for it with a private page in front of the picture,
 * which takes those bytes, so the buffer itself is a plain frame
 * (zero-copy, exportable by DMABUF). Buffers are MMAP only: the page in front
 * needs the buffer's own pages.
 *
 * A capture completes from the stream's mid-frame timer, in the frame after its
 * own; buffers are handed back, and new ones queued, from a work item. A CRTC
 * that goes off, or comes back at another size, fails the queue (POLLERR, QBUF
 * fails) and raises V4L2_EVENT_SOURCE_CHANGE.
 *
 * Copyright (C) 2026 Libre Computer
 */

#include <linux/dma-mapping.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-sg.h>

#include "mtk_wdma_wb.h"

struct mtk_wb_v4l2 {
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* the queue and the device */
	struct device *wdma;
	struct drm_crtc *crtc;
	struct v4l2_pix_format fmt;
	u32 sequence;

	spinlock_t slock;		/* the lists, inflight and streaming */
	struct list_head pending;	/* queued by vb2, not yet captured */
	struct list_head done_list;	/* captured or failed, to hand back */
	unsigned int inflight;		/* the tap's */
	bool streaming;
	struct work_struct work;
};

struct mtk_wb_v4l2_buf {
	struct vb2_v4l2_buffer vb;
	struct mtk_wdma_wb_client_job job;
	struct page *head_page;		/* takes the engine's early bytes */
	struct sg_table sgt;		/* the head page, then the buffer's pages */
	bool mapped;
	struct mtk_wb_v4l2 *wv;
	struct list_head entry;
	int status;
};

static struct mtk_wb_v4l2 *mtk_wb_v4l2_dev;

static int mtk_wb_v4l2_fill_fmt(struct mtk_wb_v4l2 *wv, struct v4l2_pix_format *pix)
{
	u32 w, h;
	int ret;

	ret = mtk_wdma_wb_client_mode(wv->crtc, &w, &h);
	if (ret)
		return ret;
	pix->width = w;
	pix->height = h;
	pix->pixelformat = V4L2_PIX_FMT_XBGR32;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = w * 4;
	pix->sizeimage = w * h * 4;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_SRGB;
	return 0;
}

static int mtk_wb_v4l2_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mediatek-writeback", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek display writeback", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mediatek-writeback", sizeof(cap->bus_info));
	return 0;
}

static int mtk_wb_v4l2_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_XBGR32;
	return 0;
}

static int mtk_wb_v4l2_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_wb_v4l2 *wv = video_drvdata(file);

	if (vb2_is_busy(&wv->queue) || wv->fmt.sizeimage) {
		f->fmt.pix = wv->fmt;
		return 0;
	}
	return mtk_wb_v4l2_fill_fmt(wv, &f->fmt.pix);
}

/* One size: the mode's */
static int mtk_wb_v4l2_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	return mtk_wb_v4l2_fill_fmt(video_drvdata(file), &f->fmt.pix);
}

static int mtk_wb_v4l2_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_wb_v4l2 *wv = video_drvdata(file);
	int ret;

	if (vb2_is_busy(&wv->queue))
		return -EBUSY;
	ret = mtk_wb_v4l2_fill_fmt(wv, &f->fmt.pix);
	if (ret)
		return ret;
	wv->fmt = f->fmt.pix;
	return 0;
}

static int mtk_wb_v4l2_enum_framesizes(struct file *file, void *fh,
				       struct v4l2_frmsizeenum *fs)
{
	struct mtk_wb_v4l2 *wv = video_drvdata(file);
	u32 w, h;
	int ret;

	if (fs->pixel_format != V4L2_PIX_FMT_XBGR32 || fs->index)
		return -EINVAL;
	ret = mtk_wdma_wb_client_mode(wv->crtc, &w, &h);
	if (ret)
		return ret;
	fs->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fs->discrete.width = w;
	fs->discrete.height = h;
	return 0;
}

static int mtk_wb_v4l2_enum_input(struct file *file, void *fh, struct v4l2_input *inp)
{
	if (inp->index)
		return -EINVAL;
	strscpy(inp->name, "Display", sizeof(inp->name));
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	return 0;
}

static int mtk_wb_v4l2_g_input(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int mtk_wb_v4l2_s_input(struct file *file, void *fh, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static int mtk_wb_v4l2_subscribe_event(struct v4l2_fh *fh,
				       const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);
	return -EINVAL;
}

static const struct v4l2_ioctl_ops mtk_wb_v4l2_ioctl_ops = {
	.vidioc_querycap = mtk_wb_v4l2_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_wb_v4l2_enum_fmt,
	.vidioc_g_fmt_vid_cap = mtk_wb_v4l2_g_fmt,
	.vidioc_try_fmt_vid_cap = mtk_wb_v4l2_try_fmt,
	.vidioc_s_fmt_vid_cap = mtk_wb_v4l2_s_fmt,
	.vidioc_enum_framesizes = mtk_wb_v4l2_enum_framesizes,
	.vidioc_enum_input = mtk_wb_v4l2_enum_input,
	.vidioc_g_input = mtk_wb_v4l2_g_input,
	.vidioc_s_input = mtk_wb_v4l2_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = mtk_wb_v4l2_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int mtk_wb_v4l2_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				   unsigned int *nplanes, unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct mtk_wb_v4l2 *wv = vb2_get_drv_priv(q);
	int ret;

	if (!wv->fmt.sizeimage) {
		ret = mtk_wb_v4l2_fill_fmt(wv, &wv->fmt);
		if (ret)
			return ret;
	}
	if (*nplanes)
		return sizes[0] < wv->fmt.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = wv->fmt.sizeimage;
	return 0;
}

/*
 * Map the buffer for the engine once, with the head page in front: one IOVA
 * range, the picture a page in. The engine's early bytes land in that page.
 */
static int mtk_wb_v4l2_buf_init(struct vb2_buffer *vb)
{
	struct mtk_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_wb_v4l2_buf *buf =
		container_of(to_vb2_v4l2_buffer(vb), struct mtk_wb_v4l2_buf, vb);
	struct sg_table *src = vb2_dma_sg_plane_desc(vb, 0);
	struct scatterlist *s, *d;
	dma_addr_t next = 0;
	unsigned int i;
	size_t total = 0;
	int ret;

	if (!src)
		return -EINVAL;
	buf->head_page = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!buf->head_page)
		return -ENOMEM;
	ret = sg_alloc_table(&buf->sgt, src->orig_nents + 1, GFP_KERNEL);
	if (ret)
		goto free_page;
	d = buf->sgt.sgl;
	sg_set_page(d, buf->head_page, PAGE_SIZE, 0);
	for_each_sg(src->sgl, s, src->orig_nents, i) {
		d = sg_next(d);
		sg_set_page(d, sg_page(s), s->length, s->offset);
	}

	ret = dma_map_sgtable(wv->wdma, &buf->sgt, DMA_BIDIRECTIONAL,
			      DMA_ATTR_SKIP_CPU_SYNC);
	if (ret)
		goto free;
	/* the engine takes one address: the range must be contiguous (an IOMMU) */
	for_each_sgtable_dma_sg(&buf->sgt, s, i) {
		if (i && sg_dma_address(s) != next) {
			ret = -EINVAL;
			goto unmap;
		}
		next = sg_dma_address(s) + sg_dma_len(s);
		total += sg_dma_len(s);
	}
	if (total < PAGE_SIZE + wv->fmt.sizeimage) {
		ret = -EINVAL;
		goto unmap;
	}

	buf->job.vaddr = vb2_plane_vaddr(vb, 0);
	if (!buf->job.vaddr) {
		ret = -ENOMEM;
		goto unmap;
	}
	buf->job.addr = sg_dma_address(buf->sgt.sgl) + PAGE_SIZE;
	buf->job.vhead = page_address(buf->head_page) + PAGE_SIZE -
			 mtk_wdma_wb_client_head(wv->crtc);
	/* no dirty line left to land on the engine's bytes */
	dma_sync_single_for_device(wv->wdma, buf->job.addr - PAGE_SIZE,
				   PAGE_SIZE, DMA_BIDIRECTIONAL);
	buf->mapped = true;
	return 0;

unmap:
	dma_unmap_sgtable(wv->wdma, &buf->sgt, DMA_BIDIRECTIONAL, DMA_ATTR_SKIP_CPU_SYNC);
free:
	sg_free_table(&buf->sgt);
free_page:
	__free_page(buf->head_page);
	return ret;
}

static void mtk_wb_v4l2_buf_cleanup(struct vb2_buffer *vb)
{
	struct mtk_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_wb_v4l2_buf *buf =
		container_of(to_vb2_v4l2_buffer(vb), struct mtk_wb_v4l2_buf, vb);

	if (!buf->mapped)
		return;
	dma_unmap_sgtable(wv->wdma, &buf->sgt, DMA_BIDIRECTIONAL, DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(&buf->sgt);
	__free_page(buf->head_page);
	buf->mapped = false;
}

static int mtk_wb_v4l2_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < wv->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, wv->fmt.sizeimage);
	return 0;
}

/* The tap's completion (any context): hand the buffer to the work item */
static void mtk_wb_v4l2_done(void *ctx, int status)
{
	struct mtk_wb_v4l2_buf *buf = ctx;
	struct mtk_wb_v4l2 *wv = buf->wv;
	unsigned long flags;

	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	buf->vb.field = V4L2_FIELD_NONE;
	buf->status = status;
	spin_lock_irqsave(&wv->slock, flags);
	wv->inflight--;
	list_add_tail(&buf->entry, &wv->done_list);
	spin_unlock_irqrestore(&wv->slock, flags);
	queue_work(system_highpri_wq, &wv->work);
}

/* The CRTC is off, or at another size than the format: no capture will fit */
static bool mtk_wb_v4l2_lost(struct mtk_wb_v4l2 *wv)
{
	u32 w, h;

	return mtk_wdma_wb_client_mode(wv->crtc, &w, &h) ||
	       w != wv->fmt.width || h != wv->fmt.height;
}

static void mtk_wb_v4l2_fail_queue(struct mtk_wb_v4l2 *wv)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	vb2_queue_error(&wv->queue);
	v4l2_event_queue(&wv->vdev, &ev);
}

/*
 * Hand back what the tap finished, then queue what is pending
 * (process context: queueing may open the tap's route).
 */
static void mtk_wb_v4l2_work(struct work_struct *work)
{
	struct mtk_wb_v4l2 *wv = container_of(work, struct mtk_wb_v4l2, work);
	struct mtk_wb_v4l2_buf *buf, *tmp;
	bool lost = false;
	LIST_HEAD(done);
	int ret;

	spin_lock_irq(&wv->slock);
	list_splice_init(&wv->done_list, &done);
	spin_unlock_irq(&wv->slock);
	list_for_each_entry_safe(buf, tmp, &done, entry) {
		list_del(&buf->entry);
		if (!buf->status) {
			buf->vb.sequence = wv->sequence++;
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
			continue;
		}
		/* a tap closed under it: by a modeset, or by this node's stop */
		if (READ_ONCE(wv->streaming) && mtk_wb_v4l2_lost(wv))
			lost = true;
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}

	spin_lock_irq(&wv->slock);
	while (wv->streaming && !list_empty(&wv->pending)) {
		buf = list_first_entry(&wv->pending, struct mtk_wb_v4l2_buf, entry);
		list_del(&buf->entry);
		wv->inflight++;
		spin_unlock_irq(&wv->slock);

		ret = lost ? -ENOLINK :
		      mtk_wdma_wb_client_queue(wv->wdma, wv->crtc, &buf->job);

		spin_lock_irq(&wv->slock);
		if (!ret)
			continue;
		wv->inflight--;
		spin_unlock_irq(&wv->slock);
		if (ret == -ENOLINK || ret == -ESTALE)
			lost = true;
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		spin_lock_irq(&wv->slock);
	}
	spin_unlock_irq(&wv->slock);

	if (lost)
		mtk_wb_v4l2_fail_queue(wv);
}

static void mtk_wb_v4l2_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_wb_v4l2 *wv = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_wb_v4l2_buf *buf =
		container_of(to_vb2_v4l2_buffer(vb), struct mtk_wb_v4l2_buf, vb);

	buf->wv = wv;
	buf->job.width = wv->fmt.width;
	buf->job.height = wv->fmt.height;
	buf->job.done = mtk_wb_v4l2_done;
	buf->job.ctx = buf;
	spin_lock_irq(&wv->slock);
	list_add_tail(&buf->entry, &wv->pending);
	spin_unlock_irq(&wv->slock);
	queue_work(system_highpri_wq, &wv->work);
}

static int mtk_wb_v4l2_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_wb_v4l2 *wv = vb2_get_drv_priv(q);

	if (mtk_wb_v4l2_lost(wv))
		return -ENOLINK;	/* vb2 hands the queued buffers back */
	wv->sequence = 0;
	spin_lock_irq(&wv->slock);
	wv->streaming = true;
	spin_unlock_irq(&wv->slock);
	queue_work(system_highpri_wq, &wv->work);
	return 0;
}

static void mtk_wb_v4l2_return_pending(struct mtk_wb_v4l2 *wv,
				       enum vb2_buffer_state state)
{
	struct mtk_wb_v4l2_buf *buf, *tmp;
	LIST_HEAD(pending);

	spin_lock_irq(&wv->slock);
	list_splice_init(&wv->pending, &pending);
	spin_unlock_irq(&wv->slock);
	list_for_each_entry_safe(buf, tmp, &pending, entry) {
		list_del(&buf->entry);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

/*
 * Every buffer handed back before vb2 frees them: no more queued, those in
 * flight ended by closing the tap (their done runs before that returns), and
 * the work's hand-backs flushed.
 */
static void mtk_wb_v4l2_stop_streaming(struct vb2_queue *q)
{
	struct mtk_wb_v4l2 *wv = vb2_get_drv_priv(q);
	bool inflight;

	spin_lock_irq(&wv->slock);
	wv->streaming = false;
	spin_unlock_irq(&wv->slock);
	flush_work(&wv->work);

	spin_lock_irq(&wv->slock);
	inflight = wv->inflight;
	spin_unlock_irq(&wv->slock);
	if (inflight)
		mtk_wdma_wb_client_cancel(wv->wdma, wv->crtc);
	flush_work(&wv->work);
	mtk_wb_v4l2_return_pending(wv, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops mtk_wb_v4l2_qops = {
	.queue_setup = mtk_wb_v4l2_queue_setup,
	.buf_init = mtk_wb_v4l2_buf_init,
	.buf_cleanup = mtk_wb_v4l2_buf_cleanup,
	.buf_prepare = mtk_wb_v4l2_buf_prepare,
	.buf_queue = mtk_wb_v4l2_buf_queue,
	.start_streaming = mtk_wb_v4l2_start_streaming,
	.stop_streaming = mtk_wb_v4l2_stop_streaming,
};

static const struct v4l2_file_operations mtk_wb_v4l2_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int __init mtk_wb_v4l2_init(void)
{
	struct mtk_wb_v4l2 *wv;
	struct drm_crtc *crtc;
	struct device *wdma;
	int ret;

	wdma = mtk_wdma_wb_client_get(&crtc);
	if (!wdma)
		return -ENODEV;

	wv = kzalloc(sizeof(*wv), GFP_KERNEL);
	if (!wv)
		return -ENOMEM;
	wv->wdma = wdma;
	wv->crtc = crtc;
	mutex_init(&wv->lock);
	spin_lock_init(&wv->slock);
	INIT_LIST_HEAD(&wv->pending);
	INIT_LIST_HEAD(&wv->done_list);
	INIT_WORK(&wv->work, mtk_wb_v4l2_work);

	ret = v4l2_device_register(mtk_wdma_wb_client_drm_dev(crtc), &wv->v4l2_dev);
	if (ret)
		goto free;

	wv->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	wv->queue.io_modes = VB2_MMAP;
	wv->queue.drv_priv = wv;
	wv->queue.buf_struct_size = sizeof(struct mtk_wb_v4l2_buf);
	wv->queue.ops = &mtk_wb_v4l2_qops;
	wv->queue.mem_ops = &vb2_dma_sg_memops;
	/* userspace reads the captures and never writes them (as the other writeback nodes) */
	wv->queue.allow_cache_hints = 1;
	wv->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	wv->queue.min_queued_buffers = 1;
	wv->queue.lock = &wv->lock;
	wv->queue.dev = wdma;
	ret = vb2_queue_init(&wv->queue);
	if (ret)
		goto unreg;

	strscpy(wv->vdev.name, "mediatek-writeback", sizeof(wv->vdev.name));
	wv->vdev.v4l2_dev = &wv->v4l2_dev;
	wv->vdev.fops = &mtk_wb_v4l2_fops;
	wv->vdev.ioctl_ops = &mtk_wb_v4l2_ioctl_ops;
	wv->vdev.release = video_device_release_empty;
	wv->vdev.lock = &wv->lock;
	wv->vdev.queue = &wv->queue;
	wv->vdev.vfl_dir = VFL_DIR_RX;
	wv->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(&wv->vdev, wv);
	ret = video_register_device(&wv->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto unreg;

	mtk_wb_v4l2_dev = wv;
	v4l2_info(&wv->v4l2_dev, "display writeback capture on %s\n",
		  video_device_node_name(&wv->vdev));
	return 0;

unreg:
	v4l2_device_unregister(&wv->v4l2_dev);
free:
	kfree(wv);
	return ret;
}

static void __exit mtk_wb_v4l2_exit(void)
{
	struct mtk_wb_v4l2 *wv = mtk_wb_v4l2_dev;

	/* no file is open (the module is held while one is), so nothing is queued */
	cancel_work_sync(&wv->work);
	vb2_queue_release(&wv->queue);
	video_unregister_device(&wv->vdev);
	v4l2_device_unregister(&wv->v4l2_dev);
	kfree(wv);
}

module_init(mtk_wb_v4l2_init);
module_exit(mtk_wb_v4l2_exit);

MODULE_DESCRIPTION("MediaTek DISP_WDMA display writeback as a V4L2 capture device");
MODULE_AUTHOR("Libre Computer");
MODULE_LICENSE("GPL");
