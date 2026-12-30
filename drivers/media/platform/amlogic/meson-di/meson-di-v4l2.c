// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic G12A/G12B/SM1 VPU Hardware Deinterlacer (DI) V4L2 mem2mem client.
 *
 * Auxiliary driver bound to twod_core.meson_di_v4l2; submits jobs through the
 * shared drm/twod engine so V4L2 M2M (ffmpeg/gstreamer) and libtwod clients
 * serialize cleanly on the hardware.
 */

#include <linux/auxiliary_bus.h>
#include <linux/kref.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/slab.h>

#include <drm/drm_fourcc.h>
#include <drm/twod.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "meson-di.h"

struct meson_di_v4l2 {
	struct kref ref;
	bool bound;
	struct device *dev;
	struct twod_engine *eng;
	struct v4l2_device v4l2_dev;
	struct video_device *vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex mutex;
};

struct meson_di_v4l2_ctx {
	struct v4l2_fh fh;
	struct meson_di_v4l2 *v4l2;
	struct twod_queue *queue;
	struct v4l2_pix_format src_fmt;
	struct v4l2_pix_format dst_fmt;
};

static const u32 meson_di_v4l2_formats[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_NV21,
	V4L2_PIX_FMT_YUYV,
};

static inline struct meson_di_v4l2_ctx *file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file),
			    struct meson_di_v4l2_ctx, fh);
}

static u32 v4l2_to_drm_fourcc(u32 pixfmt)
{
	switch (pixfmt) {
	case V4L2_PIX_FMT_NV12:
		return DRM_FORMAT_NV12;
	case V4L2_PIX_FMT_NV21:
		return DRM_FORMAT_NV21;
	case V4L2_PIX_FMT_YUYV:
		return DRM_FORMAT_YUYV;
	default:
		return 0;
	}
}

static bool meson_di_v4l2_fmt_ok(u32 pixfmt)
{
	return v4l2_to_drm_fourcc(pixfmt) != 0;
}

static void meson_di_v4l2_prepare_fmt(struct v4l2_pix_format *pix,
				      enum v4l2_buf_type type)
{
	u32 w = round_down(clamp(pix->width, MESON_DI_MIN_WIDTH,
				 MESON_DI_MAX_WIDTH), 4);
	u32 h = round_down(clamp(pix->height, MESON_DI_MIN_HEIGHT,
				 MESON_DI_MAX_HEIGHT), 4);
	u32 bpp, bpl, sz;

	if (!meson_di_v4l2_fmt_ok(pix->pixelformat))
		pix->pixelformat = V4L2_PIX_FMT_NV12;

	bpp = (pix->pixelformat == V4L2_PIX_FMT_YUYV) ? 2 : 1;
	bpl = ALIGN(w * bpp, 8);
	sz = (pix->pixelformat == V4L2_PIX_FMT_YUYV) ?
		bpl * h : (bpl * h * 3) / 2;

	pix->width = w;
	pix->height = h;
	pix->bytesperline = bpl;
	pix->sizeimage = sz;
	if (V4L2_TYPE_IS_OUTPUT(type)) {
		if (pix->field != V4L2_FIELD_INTERLACED_TB &&
		    pix->field != V4L2_FIELD_INTERLACED_BT &&
		    pix->field != V4L2_FIELD_INTERLACED)
			pix->field = V4L2_FIELD_INTERLACED;
	} else {
		pix->field = V4L2_FIELD_NONE;
	}
}

static void meson_di_v4l2_free(struct kref *ref)
{
	struct meson_di_v4l2 *v4l2 =
		container_of(ref, struct meson_di_v4l2, ref);

	if (v4l2->m2m_dev)
		v4l2_m2m_release(v4l2->m2m_dev);
	twod_engine_put(v4l2->eng);
	kfree(v4l2);
}

static void meson_di_v4l2_job_done(struct twod_job *job, int status)
{
	struct meson_di_hwjob *hw = twod_job_priv(job);
	struct meson_di_v4l2_ctx *ctx = hw->v4l2_ctx;
	enum vb2_buffer_state bstate = status ?
		VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE;

	v4l2_m2m_buf_copy_metadata(hw->src_buf, hw->dst_buf);
	hw->dst_buf->field = V4L2_FIELD_NONE;
	v4l2_m2m_buf_done(hw->src_buf, bstate);
	v4l2_m2m_buf_done(hw->dst_buf, bstate);
	v4l2_m2m_job_finish(ctx->v4l2->m2m_dev, ctx->fh.m2m_ctx);
}

static void meson_di_v4l2_device_run(void *priv)
{
	struct meson_di_v4l2_ctx *ctx = priv;
	struct vb2_v4l2_buffer *src, *dst;
	struct meson_di_hwjob *hw;
	struct twod_job *job;
	int ret;

	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!src || !dst) {
		if (src)
			v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		if (dst)
			v4l2_m2m_buf_done(dst, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(ctx->v4l2->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	job = twod_job_alloc(ctx->queue, sizeof(*hw), GFP_KERNEL);
	if (!job) {
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(ctx->v4l2->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	hw = twod_job_priv(job);
	hw->v4l2_job = true;
	hw->v4l2_ctx = ctx;
	hw->tj = job;
	hw->src_buf = src;
	hw->dst_buf = dst;
	hw->src_dma = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	hw->dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	hw->width = ctx->src_fmt.width;
	hw->height = ctx->src_fmt.height;
	hw->src_stride = ctx->src_fmt.bytesperline;
	hw->dst_stride = ctx->dst_fmt.bytesperline;
	hw->src_fourcc = v4l2_to_drm_fourcc(ctx->src_fmt.pixelformat);
	hw->dst_fourcc = v4l2_to_drm_fourcc(ctx->dst_fmt.pixelformat);

	job->done = meson_di_v4l2_job_done;
	job->client = ctx;
	job->timeout_ms = 500;

	ret = twod_job_submit(job);
	twod_job_put(job);
	if (ret) {
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(ctx->v4l2->m2m_dev, ctx->fh.m2m_ctx);
	}
}

static const struct v4l2_m2m_ops meson_di_v4l2_m2m_ops = {
	.device_run = meson_di_v4l2_device_run,
};

static int meson_di_v4l2_querycap(struct file *file, void *priv,
				  struct v4l2_capability *cap)
{
	strscpy(cap->driver, MESON_DI_V4L2_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Amlogic Meson DI", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info),
		 "platform:%s", MESON_DI_V4L2_NAME);
	return 0;
}

static int meson_di_v4l2_enum_fmt(struct file *file, void *priv,
				  struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(meson_di_v4l2_formats))
		return -EINVAL;
	f->pixelformat = meson_di_v4l2_formats[f->index];
	return 0;
}

static int meson_di_v4l2_g_fmt(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	struct meson_di_v4l2_ctx *ctx = file2ctx(file);

	f->fmt.pix = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->src_fmt : ctx->dst_fmt;
	return 0;
}

static int meson_di_v4l2_try_fmt(struct file *file, void *priv,
				 struct v4l2_format *f)
{
	meson_di_v4l2_prepare_fmt(&f->fmt.pix, f->type);
	return 0;
}

static int meson_di_v4l2_s_fmt(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	struct meson_di_v4l2_ctx *ctx = file2ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;

	meson_di_v4l2_prepare_fmt(&f->fmt.pix, f->type);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->src_fmt = f->fmt.pix;
		ctx->dst_fmt.width = ctx->src_fmt.width;
		ctx->dst_fmt.height = ctx->src_fmt.height;
		meson_di_v4l2_prepare_fmt(&ctx->dst_fmt,
					  V4L2_BUF_TYPE_VIDEO_CAPTURE);
	} else {
		f->fmt.pix.width = ctx->src_fmt.width;
		f->fmt.pix.height = ctx->src_fmt.height;
		meson_di_v4l2_prepare_fmt(&f->fmt.pix, f->type);
		ctx->dst_fmt = f->fmt.pix;
	}
	return 0;
}

static const struct v4l2_ioctl_ops meson_di_v4l2_ioctl_ops = {
	.vidioc_querycap		= meson_di_v4l2_querycap,
	.vidioc_enum_fmt_vid_cap	= meson_di_v4l2_enum_fmt,
	.vidioc_enum_fmt_vid_out	= meson_di_v4l2_enum_fmt,
	.vidioc_g_fmt_vid_cap		= meson_di_v4l2_g_fmt,
	.vidioc_g_fmt_vid_out		= meson_di_v4l2_g_fmt,
	.vidioc_try_fmt_vid_cap		= meson_di_v4l2_try_fmt,
	.vidioc_try_fmt_vid_out		= meson_di_v4l2_try_fmt,
	.vidioc_s_fmt_vid_cap		= meson_di_v4l2_s_fmt,
	.vidioc_s_fmt_vid_out		= meson_di_v4l2_s_fmt,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

static int meson_di_v4l2_queue_setup(struct vb2_queue *vq,
				     unsigned int *nbuffers,
				     unsigned int *nplanes,
				     unsigned int sizes[],
				     struct device *alloc_devs[])
{
	struct meson_di_v4l2_ctx *ctx = vb2_get_drv_priv(vq);
	u32 size = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		ctx->src_fmt.sizeimage : ctx->dst_fmt.sizeimage;

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int meson_di_v4l2_buf_prepare(struct vb2_buffer *vb)
{
	struct meson_di_v4l2_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		ctx->src_fmt.sizeimage : ctx->dst_fmt.sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void meson_di_v4l2_buf_queue(struct vb2_buffer *vb)
{
	struct meson_di_v4l2_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void meson_di_v4l2_stop_streaming(struct vb2_queue *vq)
{
	struct meson_di_v4l2_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops meson_di_v4l2_qops = {
	.queue_setup	= meson_di_v4l2_queue_setup,
	.buf_prepare	= meson_di_v4l2_buf_prepare,
	.buf_queue	= meson_di_v4l2_buf_queue,
	.stop_streaming	= meson_di_v4l2_stop_streaming,
};

static int meson_di_v4l2_queue_init(void *priv, struct vb2_queue *src_vq,
				    struct vb2_queue *dst_vq)
{
	struct meson_di_v4l2_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &meson_di_v4l2_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->v4l2->mutex;
	src_vq->dev = ctx->v4l2->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &meson_di_v4l2_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->v4l2->mutex;
	dst_vq->dev = ctx->v4l2->dev;
	return vb2_queue_init(dst_vq);
}

static int meson_di_v4l2_open(struct file *file)
{
	struct meson_di_v4l2 *v4l2 = video_drvdata(file);
	struct meson_di_v4l2_ctx *ctx;
	int ret;

	if (!v4l2->bound)
		return -ENODEV;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	kref_get(&v4l2->ref);
	ctx->v4l2 = v4l2;
	ctx->src_fmt.width = 720;
	ctx->src_fmt.height = 480;
	ctx->src_fmt.pixelformat = V4L2_PIX_FMT_NV12;
	meson_di_v4l2_prepare_fmt(&ctx->src_fmt, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	ctx->dst_fmt = ctx->src_fmt;
	meson_di_v4l2_prepare_fmt(&ctx->dst_fmt, V4L2_BUF_TYPE_VIDEO_CAPTURE);

	ctx->queue = twod_queue_create(v4l2->eng, "meson-di-v4l2", 2);
	if (IS_ERR(ctx->queue)) {
		ret = PTR_ERR(ctx->queue);
		goto err_ctx;
	}

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(v4l2->m2m_dev, ctx,
					    meson_di_v4l2_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}

	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_fh:
	v4l2_fh_exit(&ctx->fh);
	twod_queue_destroy(ctx->queue);
err_ctx:
	kref_put(&v4l2->ref, meson_di_v4l2_free);
	kfree(ctx);
	return ret;
}

static int meson_di_v4l2_release(struct file *file)
{
	struct meson_di_v4l2_ctx *ctx = file2ctx(file);
	struct meson_di_v4l2 *v4l2 = ctx->v4l2;

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	twod_queue_destroy(ctx->queue);
	kfree(ctx);
	kref_put(&v4l2->ref, meson_di_v4l2_free);
	return 0;
}

static const struct v4l2_file_operations meson_di_v4l2_fops = {
	.owner		= THIS_MODULE,
	.open		= meson_di_v4l2_open,
	.release	= meson_di_v4l2_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static const struct video_device meson_di_v4l2_videodev = {
	.name		= MESON_DI_V4L2_NAME,
	.vfl_dir	= VFL_DIR_M2M,
	.fops		= &meson_di_v4l2_fops,
	.ioctl_ops	= &meson_di_v4l2_ioctl_ops,
	.minor		= -1,
	.release	= video_device_release,
	.device_caps	= V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
};

static int meson_di_v4l2_probe(struct auxiliary_device *adev,
			       const struct auxiliary_device_id *id)
{
	struct twod_engine *eng = twod_client_engine(adev);
	struct meson_di *di = twod_engine_priv(eng);
	struct meson_di_v4l2 *v4l2;
	struct video_device *vfd;
	int ret;

	v4l2 = kzalloc(sizeof(*v4l2), GFP_KERNEL);
	if (!v4l2)
		return -ENOMEM;

	kref_init(&v4l2->ref);
	v4l2->bound = true;
	mutex_init(&v4l2->mutex);
	v4l2->eng = twod_engine_get(eng);
	if (!v4l2->eng) {
		kfree(v4l2);
		return -ENODEV;
	}
	v4l2->dev = di->dev;

	snprintf(v4l2->v4l2_dev.name, sizeof(v4l2->v4l2_dev.name), "%s %s",
		 dev_driver_string(v4l2->dev), dev_name(v4l2->dev));
	ret = v4l2_device_register(NULL, &v4l2->v4l2_dev);
	if (ret)
		goto err_eng;

	vfd = video_device_alloc();
	if (!vfd) {
		ret = -ENOMEM;
		goto err_v4l2;
	}
	*vfd = meson_di_v4l2_videodev;
	vfd->lock = &v4l2->mutex;
	vfd->v4l2_dev = &v4l2->v4l2_dev;
	vfd->dev_parent = v4l2->dev;
	video_set_drvdata(vfd, v4l2);
	v4l2->vfd = vfd;

	v4l2->m2m_dev = v4l2_m2m_init(&meson_di_v4l2_m2m_ops);
	if (IS_ERR(v4l2->m2m_dev)) {
		ret = PTR_ERR(v4l2->m2m_dev);
		v4l2->m2m_dev = NULL;
		goto err_vfd;
	}

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	auxiliary_set_drvdata(adev, v4l2);
	v4l2_info(&v4l2->v4l2_dev, "registered meson-di as /dev/video%d\n",
		  vfd->num);
	return 0;

err_m2m:
	v4l2_m2m_release(v4l2->m2m_dev);
	v4l2->m2m_dev = NULL;
err_vfd:
	video_device_release(vfd);
err_v4l2:
	v4l2_device_unregister(&v4l2->v4l2_dev);
err_eng:
	twod_engine_put(v4l2->eng);
	kfree(v4l2);
	return ret;
}

static void meson_di_v4l2_remove(struct auxiliary_device *adev)
{
	struct meson_di_v4l2 *v4l2 = auxiliary_get_drvdata(adev);

	v4l2->bound = false;
	video_unregister_device(v4l2->vfd);
	v4l2_device_unregister(&v4l2->v4l2_dev);
	kref_put(&v4l2->ref, meson_di_v4l2_free);
}

static int meson_di_v4l2_suspend(struct device *dev)
{
	struct meson_di_v4l2 *v4l2 = dev_get_drvdata(dev);

	v4l2_m2m_suspend(v4l2->m2m_dev);
	return 0;
}

static int meson_di_v4l2_resume(struct device *dev)
{
	struct meson_di_v4l2 *v4l2 = dev_get_drvdata(dev);

	v4l2_m2m_resume(v4l2->m2m_dev);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(meson_di_v4l2_pm, meson_di_v4l2_suspend,
				meson_di_v4l2_resume);

static const struct auxiliary_device_id meson_di_v4l2_ids[] = {
	{ .name = "twod_core.meson_di_v4l2" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, meson_di_v4l2_ids);

static struct auxiliary_driver meson_di_v4l2_driver = {
	.probe = meson_di_v4l2_probe,
	.remove = meson_di_v4l2_remove,
	.id_table = meson_di_v4l2_ids,
	.driver = {
		.pm = pm_sleep_ptr(&meson_di_v4l2_pm),
	},
};
module_auxiliary_driver(meson_di_v4l2_driver);

MODULE_DESCRIPTION("Amlogic Meson DI V4L2 mem2mem client");
MODULE_LICENSE("GPL");
