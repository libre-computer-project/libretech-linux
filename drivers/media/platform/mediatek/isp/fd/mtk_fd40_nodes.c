// SPDX-License-Identifier: GPL-2.0
/*
 * Three V4L2 nodes for FDVT 4.0: image, parameters, results.
 * One client at a time. A job is the head buffer of each node, run by
 * mtk_fd40_hw.c one at a time. The parameters buffer is checked in
 * buf_prepare, and its kernel copy again when the job starts.
 */

#include <linux/bug.h>
#include <linux/build_bug.h>
#include <linux/minmax.h>
#include <linux/sched.h>
#include <linux/string.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_fd.h"
#include "mtk_fd40_params.h"

/* Largest parameters buffer queue_setup will ask for. */
#define MTK_FD_PARAMS_BYTES_MAX		(16U << 20)

static const struct v4l2_pix_format_mplane mtk_fd_img_fmts[] = {
	{ .pixelformat = V4L2_PIX_FMT_VYUY, .num_planes = 1 },
	{ .pixelformat = V4L2_PIX_FMT_YUYV, .num_planes = 1 },
	{ .pixelformat = V4L2_PIX_FMT_YVYU, .num_planes = 1 },
	{ .pixelformat = V4L2_PIX_FMT_UYVY, .num_planes = 1 },
	{ .pixelformat = V4L2_PIX_FMT_NV16M, .num_planes = 2 },
	{ .pixelformat = V4L2_PIX_FMT_NV61M, .num_planes = 2 },
};

static struct mtk_fd_node *file_node(struct file *file)
{
	return video_drvdata(file);
}

static struct mtk_fd_buf *to_fd_buf(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct mtk_fd_buf, vb);
}

static u32 mtk_fd_held(struct vb2_buffer *vb, unsigned int plane)
{
	unsigned long n = vb2_plane_size(vb, plane);
	unsigned long used = vb->planes[plane].bytesused;

	if (used && used < n)
		n = used;
	if (n > U32_MAX)
		return U32_MAX;
	return n;
}

static const struct v4l2_pix_format_mplane *mtk_fd_find_fmt(u32 format)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_fd_img_fmts); i++)
		if (mtk_fd_img_fmts[i].pixelformat == format)
			return &mtk_fd_img_fmts[i];
	return NULL;
}

static void mtk_fd_fill_pixfmt(struct v4l2_pix_format_mplane *dfmt,
			       const struct v4l2_pix_format_mplane *sfmt)
{
	unsigned int i;

	dfmt->pixelformat = sfmt->pixelformat;
	dfmt->field = V4L2_FIELD_NONE;
	dfmt->colorspace = V4L2_COLORSPACE_BT2020;
	dfmt->num_planes = sfmt->num_planes;
	dfmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	dfmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	dfmt->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(dfmt->colorspace);
	dfmt->width = clamp(dfmt->width, MTK_FD_OUTPUT_MIN_WIDTH,
			    MTK_FD_OUTPUT_MAX_WIDTH);
	dfmt->height = clamp(dfmt->height, MTK_FD_OUTPUT_MIN_HEIGHT,
			     MTK_FD_OUTPUT_MAX_HEIGHT);

	for (i = 0; i < sfmt->num_planes; i++) {
		if (sfmt->num_planes == 2)
			dfmt->plane_fmt[i].bytesperline = dfmt->width;
		else
			dfmt->plane_fmt[i].bytesperline = dfmt->width * 2;
		dfmt->plane_fmt[i].sizeimage =
			dfmt->height * dfmt->plane_fmt[i].bytesperline;
	}
}

static void mtk_fd_default_image(struct v4l2_pix_format_mplane *pix)
{
	memset(pix, 0, sizeof(*pix));
	pix->width = MTK_FD_OUTPUT_MAX_WIDTH;
	pix->height = MTK_FD_OUTPUT_MAX_HEIGHT;
	mtk_fd_fill_pixfmt(pix, &mtk_fd_img_fmts[0]);
}

static void mtk_fd_default_params(struct v4l2_meta_format *meta)
{
	meta->dataformat = V4L2_META_FMT_MTFD_PARAMS;
	meta->buffersize = sizeof(struct mtk_fd40_params_v2);
}

static void mtk_fd_default_result(struct v4l2_meta_format *meta)
{
	meta->dataformat = V4L2_META_FMT_MTFD_RESULT;
	meta->buffersize = sizeof(struct fd_user_output);
}

/*
 * Finish the running job: copy the raw results, capped at the capture
 * buffer's capacity, and complete its three buffers. Under @lock.
 */
void mtk_fd40_job_done(struct mtk_fd_dev *fd, bool ok, u32 number)
{
	struct mtk_fd_buf *res = fd->job[MTK_FD_NODE_RESULT];
	enum vb2_buffer_state st = ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;
	unsigned int i;

	if (ok && res) {
		struct fd_user_output *o = vb2_plane_vaddr(&res->vb.vb2_buf, 0);
		u32 n = min_t(u32, number, MTK_FD_MAX_RESULT_NUM);

		if (o) {
			memcpy(o->results, fd->rlt, n * MTK_FD40_RESULT_BYTES);
			o->number = n;
			vb2_set_plane_payload(&res->vb.vb2_buf, 0, sizeof(*o));
		} else {
			st = VB2_BUF_STATE_ERROR;
		}
	}
	for (i = 0; i < MTK_FD_NODE_COUNT; i++) {
		if (fd->job[i])
			vb2_buffer_done(&fd->job[i]->vb.vb2_buf, st);
		fd->job[i] = NULL;
	}
	WRITE_ONCE(fd->busy, false);
}

/*
 * Start the next job when every node has a buffer and the block is idle.
 * A set the kernel refuses at start completes with an error. Under @lock.
 */
void mtk_fd_try_job(struct mtk_fd_dev *fd)
{
	struct mtk_fd_node *img = &fd->node[MTK_FD_NODE_IMAGE];
	struct mtk_fd_node *par = &fd->node[MTK_FD_NODE_PARAMS];
	struct mtk_fd_node *res = &fd->node[MTK_FD_NODE_RESULT];
	struct mtk_fd_buf *bufs[MTK_FD_NODE_COUNT];
	unsigned int i;
	int ret;

	while (!fd->busy && img->streaming && par->streaming && res->streaming &&
	       !list_empty(&img->pending) && !list_empty(&par->pending) &&
	       !list_empty(&res->pending)) {
		bufs[MTK_FD_NODE_IMAGE] =
			list_first_entry(&img->pending, struct mtk_fd_buf, list);
		bufs[MTK_FD_NODE_PARAMS] =
			list_first_entry(&par->pending, struct mtk_fd_buf, list);
		bufs[MTK_FD_NODE_RESULT] =
			list_first_entry(&res->pending, struct mtk_fd_buf, list);
		for (i = 0; i < MTK_FD_NODE_COUNT; i++)
			list_del_init(&bufs[i]->list);
		ret = mtk_fd40_hw_start(fd, bufs);
		if (!ret)
			return;
		dev_dbg(fd->dev, "job refused at start: %d\n", ret);
		for (i = 0; i < MTK_FD_NODE_COUNT; i++)
			vb2_buffer_done(&bufs[i]->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static int mtk_fd_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			      unsigned int *num_planes, unsigned int sizes[],
			      struct device *alloc_devs[])
{
	struct mtk_fd_node *node = q->drv_priv;
	unsigned int i;

	if (*num_planes == 0) {
		if (node->id == MTK_FD_NODE_IMAGE) {
			*num_planes = node->fmt.pix.num_planes;
			for (i = 0; i < *num_planes; i++)
				sizes[i] = node->fmt.pix.plane_fmt[i].sizeimage;
		} else {
			*num_planes = 1;
			sizes[0] = node->fmt.meta.buffersize;
		}
		return 0;
	}

	if (node->id == MTK_FD_NODE_IMAGE) {
		if (*num_planes != node->fmt.pix.num_planes)
			return -EINVAL;
		for (i = 0; i < *num_planes; i++)
			if (sizes[i] < node->fmt.pix.plane_fmt[i].sizeimage)
				return -EINVAL;
	} else if (*num_planes != 1 || sizes[0] < node->fmt.meta.buffersize) {
		return -EINVAL;
	}
	return 0;
}

static int mtk_fd_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return 0;
	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;
	if (vbuf->field != V4L2_FIELD_NONE)
		return -EINVAL;
	return 0;
}

static int mtk_fd_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_fd_node *node = vb->vb2_queue->drv_priv;
	struct mtk_fd_dev *fd = node->fd;
	struct mtk_fd_node *img = &fd->node[MTK_FD_NODE_IMAGE];

	switch (node->id) {
	case MTK_FD_NODE_IMAGE: {
		u32 sizes[2];
		unsigned int i;
		bool packed = img->fmt.pix.num_planes == 1;

		if (vb->num_planes != img->fmt.pix.num_planes || vb->num_planes > 2)
			return -EINVAL;
		for (i = 0; i < vb->num_planes; i++)
			sizes[i] = mtk_fd_held(vb, i);
		return mtk_fd40_image_check(img->fmt.pix.width,
					    img->fmt.pix.height, packed, sizes,
					    vb->num_planes);
	}
	case MTK_FD_NODE_PARAMS: {
		struct mtk_fd40_params_v2 params;
		struct mtk_fd40_addr a = { .rs_size = MTK_FD_RS_BUF_SIZE };
		void *addr;
		size_t len;
		u32 levels;

		if (vb2_plane_size(vb, 0) < sizeof(params))
			return -EINVAL;
		addr = vb2_plane_vaddr(vb, 0);
		len = vb->planes[0].bytesused;
		if (!len)
			len = vb2_plane_size(vb, 0);
		if (!addr)
			return -EINVAL;
		/* Early refusal; the job start checks the kernel's own copy. */
		return mtk_fd40_job_build(addr, len, img->fmt.pix.width,
					  img->fmt.pix.height, &a, &params,
					  NULL, NULL, &levels);
	}
	case MTK_FD_NODE_RESULT:
		if (vb2_plane_size(vb, 0) < sizeof(struct fd_user_output))
			return -EINVAL;
		return 0;
	default:
		return -EINVAL;
	}
}

static void mtk_fd_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_fd_node *node = vb->vb2_queue->drv_priv;
	struct mtk_fd_buf *buf = to_fd_buf(vb);

	list_add_tail(&buf->list, &node->pending);
	mtk_fd_try_job(node->fd);
}

static int mtk_fd_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_fd_node *node = q->drv_priv;

	node->streaming = true;
	mtk_fd_try_job(node->fd);
	return 0;
}

static void mtk_fd_stop_streaming(struct vb2_queue *q)
{
	struct mtk_fd_node *node = q->drv_priv;
	struct mtk_fd_buf *buf, *tmp;

	node->streaming = false;
	mtk_fd40_hw_abort(node->fd);
	list_for_each_entry_safe(buf, tmp, &node->pending, list) {
		list_del_init(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops mtk_fd_vb2_ops = {
	.queue_setup = mtk_fd_queue_setup,
	.buf_out_validate = mtk_fd_buf_out_validate,
	.buf_prepare = mtk_fd_buf_prepare,
	.buf_queue = mtk_fd_buf_queue,
	.start_streaming = mtk_fd_start_streaming,
	.stop_streaming = mtk_fd_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int mtk_fd_querycap(struct file *file, void *fh,
			   struct v4l2_capability *cap)
{
	struct mtk_fd_dev *fd = file_node(file)->fd;

	strscpy(cap->driver, "mtk-fd-4.0", sizeof(cap->driver));
	strscpy(cap->card, "mtk-fd", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(fd->dev));
	return 0;
}

static int mtk_fd_enum_fmt_out(struct file *file, void *fh,
			       struct v4l2_fmtdesc *f)
{
	if (file_node(file)->id != MTK_FD_NODE_IMAGE)
		return -EINVAL;
	if (f->index >= ARRAY_SIZE(mtk_fd_img_fmts))
		return -EINVAL;
	f->pixelformat = mtk_fd_img_fmts[f->index].pixelformat;
	return 0;
}

static int mtk_fd_try_fmt_out(struct file *file, void *fh,
			      struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct v4l2_pix_format_mplane *fmt;

	fmt = mtk_fd_find_fmt(pix->pixelformat);
	if (!fmt)
		fmt = &mtk_fd_img_fmts[0];
	mtk_fd_fill_pixfmt(pix, fmt);
	return 0;
}

static int mtk_fd_g_fmt_out(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_node(file)->fmt.pix;
	return 0;
}

static int mtk_fd_s_fmt_out(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_fd_node *node = file_node(file);

	if (node->id != MTK_FD_NODE_IMAGE)
		return -EINVAL;
	if (vb2_is_busy(&node->q))
		return -EBUSY;
	mtk_fd_try_fmt_out(file, fh, f);
	node->fmt.pix = f->fmt.pix_mp;
	return 0;
}

static int mtk_fd_enum_fmt_meta_out(struct file *file, void *fh,
				    struct v4l2_fmtdesc *f)
{
	if (file_node(file)->id != MTK_FD_NODE_PARAMS)
		return -EINVAL;
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_MTFD_PARAMS;
	return 0;
}

static int mtk_fd_try_fmt_meta_out(struct file *file, void *fh,
				   struct v4l2_format *f)
{
	struct v4l2_meta_format *meta = &f->fmt.meta;

	meta->dataformat = V4L2_META_FMT_MTFD_PARAMS;
	if (meta->buffersize < sizeof(struct mtk_fd40_params_v2))
		meta->buffersize = sizeof(struct mtk_fd40_params_v2);
	if (meta->buffersize > MTK_FD_PARAMS_BYTES_MAX)
		meta->buffersize = MTK_FD_PARAMS_BYTES_MAX;
	return 0;
}

static int mtk_fd_g_fmt_meta_out(struct file *file, void *fh,
				 struct v4l2_format *f)
{
	f->fmt.meta = file_node(file)->fmt.meta;
	return 0;
}

static int mtk_fd_s_fmt_meta_out(struct file *file, void *fh,
				 struct v4l2_format *f)
{
	struct mtk_fd_node *node = file_node(file);

	if (node->id != MTK_FD_NODE_PARAMS)
		return -EINVAL;
	if (vb2_is_busy(&node->q))
		return -EBUSY;
	mtk_fd_try_fmt_meta_out(file, fh, f);
	node->fmt.meta = f->fmt.meta;
	return 0;
}

static int mtk_fd_enum_fmt_meta_cap(struct file *file, void *fh,
				    struct v4l2_fmtdesc *f)
{
	if (file_node(file)->id != MTK_FD_NODE_RESULT)
		return -EINVAL;
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_MTFD_RESULT;
	return 0;
}

static int mtk_fd_g_fmt_meta_cap(struct file *file, void *fh,
				 struct v4l2_format *f)
{
	f->fmt.meta.dataformat = V4L2_META_FMT_MTFD_RESULT;
	f->fmt.meta.buffersize = sizeof(struct fd_user_output);
	return 0;
}

static const struct v4l2_ioctl_ops mtk_fd_ioctl_ops = {
	.vidioc_querycap = mtk_fd_querycap,
	.vidioc_enum_fmt_vid_out = mtk_fd_enum_fmt_out,
	.vidioc_g_fmt_vid_out_mplane = mtk_fd_g_fmt_out,
	.vidioc_s_fmt_vid_out_mplane = mtk_fd_s_fmt_out,
	.vidioc_try_fmt_vid_out_mplane = mtk_fd_try_fmt_out,
	.vidioc_enum_fmt_meta_out = mtk_fd_enum_fmt_meta_out,
	.vidioc_g_fmt_meta_out = mtk_fd_g_fmt_meta_out,
	.vidioc_s_fmt_meta_out = mtk_fd_s_fmt_meta_out,
	.vidioc_try_fmt_meta_out = mtk_fd_try_fmt_meta_out,
	.vidioc_enum_fmt_meta_cap = mtk_fd_enum_fmt_meta_cap,
	.vidioc_g_fmt_meta_cap = mtk_fd_g_fmt_meta_cap,
	.vidioc_s_fmt_meta_cap = mtk_fd_g_fmt_meta_cap,
	.vidioc_try_fmt_meta_cap = mtk_fd_g_fmt_meta_cap,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static int mtk_fd_node_open(struct file *file)
{
	struct mtk_fd_node *node = file_node(file);
	struct mtk_fd_dev *fd = node->fd;
	int ret;

	mutex_lock(&fd->lock);
	if (node->opened || (fd->owner_tgid && fd->owner_tgid != current->tgid)) {
		mutex_unlock(&fd->lock);
		return -EBUSY;
	}
	ret = v4l2_fh_open(file);
	if (ret) {
		mutex_unlock(&fd->lock);
		return ret;
	}
	node->opened = true;
	fd->owner_tgid = current->tgid;
	fd->open_count++;
	mutex_unlock(&fd->lock);
	return 0;
}

static int mtk_fd_node_release(struct file *file)
{
	struct mtk_fd_node *node = file_node(file);
	struct mtk_fd_dev *fd = node->fd;

	vb2_fop_release(file);
	mutex_lock(&fd->lock);
	node->opened = false;
	node->streaming = false;
	if (fd->open_count)
		fd->open_count--;
	if (!fd->open_count)
		fd->owner_tgid = 0;
	mutex_unlock(&fd->lock);
	return 0;
}

static const struct v4l2_file_operations mtk_fd_fops = {
	.owner = THIS_MODULE,
	.open = mtk_fd_node_open,
	.release = mtk_fd_node_release,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static void mtk_fd_node_put(struct mtk_fd_node *node)
{
	if (node->registered)
		video_unregister_device(&node->vfd);
	if (node->queue_ready)
		vb2_queue_release(&node->q);
	if (node->entity_ready)
		media_entity_cleanup(&node->vfd.entity);
	node->registered = false;
	node->queue_ready = false;
	node->entity_ready = false;
}

static int mtk_fd_node_add(struct mtk_fd_dev *fd, enum mtk_fd_node_id id)
{
	static const char * const names[] = {
		"mtk-fd-image", "mtk-fd-params", "mtk-fd-result",
	};
	static const enum v4l2_buf_type types[] = {
		V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		V4L2_BUF_TYPE_META_OUTPUT,
		V4L2_BUF_TYPE_META_CAPTURE,
	};
	struct mtk_fd_node *node = &fd->node[id];
	struct video_device *vfd = &node->vfd;
	struct vb2_queue *q = &node->q;
	u32 caps;
	int ret;

	node->fd = fd;
	node->id = id;
	INIT_LIST_HEAD(&node->pending);

	if (id == MTK_FD_NODE_IMAGE)
		mtk_fd_default_image(&node->fmt.pix);
	else if (id == MTK_FD_NODE_PARAMS)
		mtk_fd_default_params(&node->fmt.meta);
	else
		mtk_fd_default_result(&node->fmt.meta);

	q->type = types[id];
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = node;
	q->ops = &mtk_fd_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct mtk_fd_buf);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &fd->lock;
	q->dev = fd->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;
	node->queue_ready = true;

	if (id == MTK_FD_NODE_RESULT) {
		node->pad.flags = MEDIA_PAD_FL_SINK;
		caps = V4L2_CAP_STREAMING | V4L2_CAP_META_CAPTURE;
		vfd->vfl_dir = VFL_DIR_RX;
	} else if (id == MTK_FD_NODE_PARAMS) {
		node->pad.flags = MEDIA_PAD_FL_SOURCE;
		caps = V4L2_CAP_STREAMING | V4L2_CAP_META_OUTPUT;
		vfd->vfl_dir = VFL_DIR_TX;
	} else {
		node->pad.flags = MEDIA_PAD_FL_SOURCE;
		caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_OUTPUT_MPLANE;
		vfd->vfl_dir = VFL_DIR_TX;
	}

	vfd->entity.function = MEDIA_ENT_F_IO_V4L;
	ret = media_entity_pads_init(&vfd->entity, 1, &node->pad);
	if (ret)
		return ret;
	node->entity_ready = true;

	vfd->fops = &mtk_fd_fops;
	vfd->ioctl_ops = &mtk_fd_ioctl_ops;
	vfd->release = video_device_release_empty;
	vfd->lock = &fd->lock;
	vfd->v4l2_dev = &fd->v4l2_dev;
	vfd->queue = q;
	vfd->device_caps = caps;
	strscpy(vfd->name, names[id], sizeof(vfd->name));
	video_set_drvdata(vfd, node);

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;
	node->registered = true;
	return 0;
}

int mtk_fd40_nodes_register(struct mtk_fd_dev *fd)
{
	struct media_device *mdev = &fd->mdev;
	unsigned int i;
	int ret;

	BUILD_BUG_ON(MTK_FD40_MIN_WIDTH != MTK_FD_OUTPUT_MIN_WIDTH);
	BUILD_BUG_ON(MTK_FD40_MIN_HEIGHT != MTK_FD_OUTPUT_MIN_HEIGHT);
	BUILD_BUG_ON(MTK_FD40_MAX_WIDTH != MTK_FD_OUTPUT_MAX_WIDTH);
	BUILD_BUG_ON(MTK_FD40_MAX_HEIGHT != MTK_FD_OUTPUT_MAX_HEIGHT);

	ret = v4l2_device_register(fd->dev, &fd->v4l2_dev);
	if (ret)
		return ret;

	mdev->dev = fd->dev;
	strscpy(mdev->model, "mtk-fd", sizeof(mdev->model));
	media_device_init(mdev);
	fd->v4l2_dev.mdev = mdev;

	for (i = 0; i < MTK_FD_NODE_COUNT; i++) {
		ret = mtk_fd_node_add(fd, i);
		if (ret) {
			mtk_fd_node_put(&fd->node[i]);
			goto err_prev;
		}
	}

	ret = media_device_register(mdev);
	if (ret)
		goto err_all;

	fd->v4l_ok = true;
	return 0;

err_all:
	i = MTK_FD_NODE_COUNT;
err_prev:
	while (i--)
		mtk_fd_node_put(&fd->node[i]);
	media_device_cleanup(mdev);
	v4l2_device_unregister(&fd->v4l2_dev);
	return ret;
}

void mtk_fd40_nodes_unregister(struct mtk_fd_dev *fd)
{
	unsigned int i;

	if (!fd->v4l_ok)
		return;
	for (i = MTK_FD_NODE_COUNT; i--;)
		mtk_fd_node_put(&fd->node[i]);
	media_device_unregister(&fd->mdev);
	media_device_cleanup(&fd->mdev);
	v4l2_device_unregister(&fd->v4l2_dev);
	fd->v4l_ok = false;
}
