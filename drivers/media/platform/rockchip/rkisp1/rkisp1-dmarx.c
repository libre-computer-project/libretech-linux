// SPDX-License-Identifier: (GPL-2.0+ OR MIT)
/*
 * Rockchip ISP1 Driver - Memory input video device
 *
 * The memory interface of the ISP has a read port next to its write ports. It
 * feeds raw frames from memory to the ISP input in place of the CSI-2 receiver
 * or the parallel port, and the whole pipeline processes them as if they came
 * from a sensor.
 *
 * A sensor sets the pace of the ISP, but here the driver does. One frame is
 * started at a time, and only when the previous one has left every block: the
 * read port has fetched it, the ISP has signalled its end (statistics read,
 * parameters of the next frame written) and each streaming capture device has
 * completed its buffer. Input buffer N hence always gives output, statistics
 * and parameters with the same sequence number.
 */

#include <linux/wait.h>

#include <media/v4l2-common.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#include "rkisp1-common.h"

#define RKISP1_DMARX_DEV_NAME		RKISP1_DRIVER_NAME "_dmarx"

/* The largest frame takes less than 100 ms at the lowest ISP clock. */
#define RKISP1_DMARX_TIMEOUT		msecs_to_jiffies(500)

#define RKISP1_DMARX_MAX_STRIDE		32768U

struct rkisp1_dmarx_fmt {
	u32 fourcc;
	u32 mbus;
	u32 dma_ctrl;
	u8 bpp;
};

/*
 * The 16-bit formats carry 12 significant bits in the most significant bits of
 * each sample. The ISP ignores the 4 least significant bits.
 *
 * The read port takes the samples as big-endian. Its byte swap is no way to
 * little-endian ones: it reverses 8 bytes, and with them the order of 4 pixels.
 * As for V4L2_PIX_FMT_Y16_BE, bit 31 marks the big-endian variant of a format.
 */
#define RKISP1_DMARX_FMT_BE(fourcc)	((fourcc) | BIT(31))

static const struct rkisp1_dmarx_fmt rkisp1_dmarx_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_SRGGB8,
		.mbus = MEDIA_BUS_FMT_SRGGB8_1X8,
		.dma_ctrl = RKISP1_CIF_MI_DMA_CTRL_RGB_BAYER_8BIT,
		.bpp = 1,
	}, {
		.fourcc = V4L2_PIX_FMT_SGRBG8,
		.mbus = MEDIA_BUS_FMT_SGRBG8_1X8,
		.dma_ctrl = RKISP1_CIF_MI_DMA_CTRL_RGB_BAYER_8BIT,
		.bpp = 1,
	}, {
		.fourcc = V4L2_PIX_FMT_SGBRG8,
		.mbus = MEDIA_BUS_FMT_SGBRG8_1X8,
		.dma_ctrl = RKISP1_CIF_MI_DMA_CTRL_RGB_BAYER_8BIT,
		.bpp = 1,
	}, {
		.fourcc = V4L2_PIX_FMT_SBGGR8,
		.mbus = MEDIA_BUS_FMT_SBGGR8_1X8,
		.dma_ctrl = RKISP1_CIF_MI_DMA_CTRL_RGB_BAYER_8BIT,
		.bpp = 1,
	}, {
		.fourcc = RKISP1_DMARX_FMT_BE(V4L2_PIX_FMT_SRGGB16),
		.mbus = MEDIA_BUS_FMT_SRGGB12_1X12,
		.dma_ctrl = RKISP1_CIF_MI_DMA_CTRL_RGB_BAYER_16BIT,
		.bpp = 2,
	}, {
		.fourcc = RKISP1_DMARX_FMT_BE(V4L2_PIX_FMT_SGRBG16),
		.mbus = MEDIA_BUS_FMT_SGRBG12_1X12,
		.dma_ctrl = RKISP1_CIF_MI_DMA_CTRL_RGB_BAYER_16BIT,
		.bpp = 2,
	}, {
		.fourcc = RKISP1_DMARX_FMT_BE(V4L2_PIX_FMT_SGBRG16),
		.mbus = MEDIA_BUS_FMT_SGBRG12_1X12,
		.dma_ctrl = RKISP1_CIF_MI_DMA_CTRL_RGB_BAYER_16BIT,
		.bpp = 2,
	}, {
		.fourcc = RKISP1_DMARX_FMT_BE(V4L2_PIX_FMT_SBGGR16),
		.mbus = MEDIA_BUS_FMT_SBGGR12_1X12,
		.dma_ctrl = RKISP1_CIF_MI_DMA_CTRL_RGB_BAYER_16BIT,
		.bpp = 2,
	},
};

static inline struct rkisp1_buffer *
to_rkisp1_buffer(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct rkisp1_buffer, vb);
}

/* ----------------------------------------------------------------------------
 * Frame scheduling
 */

/* Start the next frame if everything it needs is ready. */
static void rkisp1_dmarx_run(struct rkisp1_dmarx *dmarx)
{
	struct rkisp1_device *rkisp1 = dmarx->rkisp1;
	struct rkisp1_buffer *buf;
	unsigned int i;
	u32 pending = 0;

	lockdep_assert_held(&dmarx->lock);

	if (!dmarx->isp_running || !dmarx->is_streaming || dmarx->paused ||
	    dmarx->hung || dmarx->pending)
		return;

	buf = list_first_entry_or_null(&dmarx->queue, struct rkisp1_buffer,
				       queue);
	if (!buf)
		return;

	for (i = 0; i < rkisp1_path_count(rkisp1); i++) {
		if (rkisp1->capture_devs[i].is_streaming)
			pending |= RKISP1_DMARX_PENDING_CAP(i);
	}

	if (!pending)
		return;

	list_del(&buf->queue);
	dmarx->curr = buf;
	dmarx->pending = pending | RKISP1_DMARX_PENDING_READ |
			 RKISP1_DMARX_PENDING_ISP;

	/* The vertical sync interrupt is off, the frame starts here. */
	rkisp1_isp_sof(&rkisp1->isp);

	rkisp1_write(rkisp1, RKISP1_CIF_MI_DMA_Y_PIC_START_AD,
		     buf->buff_addr[0]);
	rkisp1_write(rkisp1, RKISP1_CIF_MI_DMA_START,
		     RKISP1_CIF_MI_DMA_START_ENABLE);
}

static void rkisp1_dmarx_complete(struct rkisp1_dmarx *dmarx,
				  enum vb2_buffer_state state)
{
	struct rkisp1_buffer *buf = dmarx->curr;

	lockdep_assert_held(&dmarx->lock);

	dmarx->pending = 0;
	dmarx->curr = NULL;

	if (buf) {
		buf->vb.sequence = dmarx->rkisp1->isp.frame_sequence;
		buf->vb.field = V4L2_FIELD_NONE;
		buf->vb.vb2_buf.timestamp = ktime_get_ns();
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}

	wake_up(&dmarx->idle);
}

/* Called from the interrupt handlers when a block is done with the frame. */
void rkisp1_dmarx_frame_done(struct rkisp1_device *rkisp1, u32 mask)
{
	struct rkisp1_dmarx *dmarx = &rkisp1->dmarx;
	unsigned long flags;

	if (!rkisp1_has_feature(rkisp1, DMA_READ))
		return;

	spin_lock_irqsave(&dmarx->lock, flags);

	if (dmarx->pending) {
		dmarx->pending &= ~mask;
		if (!dmarx->pending) {
			rkisp1_dmarx_complete(dmarx, VB2_BUF_STATE_DONE);
			rkisp1_dmarx_run(dmarx);
		}
	}

	spin_unlock_irqrestore(&dmarx->lock, flags);
}

/*
 * Wait for the frame being processed. If it never ends, give its buffer up and
 * start no other frame until the ISP has been reset.
 */
static void rkisp1_dmarx_wait_idle(struct rkisp1_dmarx *dmarx)
{
	if (wait_event_timeout(dmarx->idle, !READ_ONCE(dmarx->pending),
			       RKISP1_DMARX_TIMEOUT))
		return;

	spin_lock_irq(&dmarx->lock);
	if (dmarx->pending) {
		dev_err(dmarx->rkisp1->dev,
			"memory input frame %u timed out, pending 0x%x\n",
			dmarx->rkisp1->isp.frame_sequence, dmarx->pending);
		dmarx->hung = true;
		rkisp1_dmarx_complete(dmarx, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irq(&dmarx->lock);
}

/* Tell if the ISP input is linked to the memory input. */
bool rkisp1_dmarx_is_source(struct rkisp1_device *rkisp1)
{
	struct media_pad *pad;

	if (!rkisp1_has_feature(rkisp1, DMA_READ))
		return false;

	pad = media_pad_remote_pad_unique(&rkisp1->isp.pads[RKISP1_ISP_PAD_SINK_VIDEO]);

	return !IS_ERR_OR_NULL(pad) &&
	       pad->entity == &rkisp1->dmarx.vnode.vdev.entity;
}

/*
 * Hold the ISP between two frames, so that a capture device can be started or
 * stopped while the other one keeps streaming.
 */
void rkisp1_dmarx_pause(struct rkisp1_device *rkisp1)
{
	struct rkisp1_dmarx *dmarx = &rkisp1->dmarx;

	spin_lock_irq(&dmarx->lock);
	dmarx->paused = true;
	spin_unlock_irq(&dmarx->lock);

	rkisp1_dmarx_wait_idle(dmarx);
}

void rkisp1_dmarx_resume(struct rkisp1_device *rkisp1)
{
	struct rkisp1_dmarx *dmarx = &rkisp1->dmarx;

	spin_lock_irq(&dmarx->lock);
	dmarx->paused = false;
	rkisp1_dmarx_run(dmarx);
	spin_unlock_irq(&dmarx->lock);
}

/* Called when the ISP has been configured and enabled. */
void rkisp1_dmarx_isp_start(struct rkisp1_device *rkisp1)
{
	struct rkisp1_dmarx *dmarx = &rkisp1->dmarx;
	const struct v4l2_pix_format_mplane *pixm = &dmarx->fmt;
	u32 llength = pixm->plane_fmt[0].bytesperline / dmarx->info->bpp;

	/* The picture size counts the padding of the lines too. */
	rkisp1_write(rkisp1, RKISP1_CIF_MI_DMA_Y_PIC_WIDTH, pixm->width);
	rkisp1_write(rkisp1, RKISP1_CIF_MI_DMA_Y_LLENGTH, llength);
	rkisp1_write(rkisp1, RKISP1_CIF_MI_DMA_Y_PIC_SIZE,
		     llength * pixm->height);
	rkisp1_write(rkisp1, RKISP1_CIF_MI_DMA_CTRL,
		     RKISP1_CIF_MI_DMA_CTRL_READ_FMT_PACKED |
		     dmarx->info->dma_ctrl |
		     RKISP1_CIF_MI_DMA_CTRL_BURST_LEN_LUM_64 |
		     RKISP1_CIF_MI_DMA_CTRL_BURST_LEN_CHROM_64);

	rkisp1_write(rkisp1, RKISP1_CIF_MI_ICR, RKISP1_CIF_MI_DMA_READY);
	rkisp1_write(rkisp1, RKISP1_CIF_MI_IMSC,
		     rkisp1_read(rkisp1, RKISP1_CIF_MI_IMSC) |
		     RKISP1_CIF_MI_DMA_READY);

	spin_lock_irq(&dmarx->lock);
	dmarx->hung = false;
	dmarx->isp_running = true;
	rkisp1_dmarx_run(dmarx);
	spin_unlock_irq(&dmarx->lock);
}

/*
 * Called before the ISP is stopped. Returns true if a frame got stuck and the
 * memory interface has to be reset with the ISP.
 */
bool rkisp1_dmarx_isp_stop(struct rkisp1_device *rkisp1)
{
	struct rkisp1_dmarx *dmarx = &rkisp1->dmarx;

	if (!rkisp1_has_feature(rkisp1, DMA_READ) || !dmarx->isp_running)
		return false;

	spin_lock_irq(&dmarx->lock);
	dmarx->isp_running = false;
	spin_unlock_irq(&dmarx->lock);

	rkisp1_dmarx_wait_idle(dmarx);

	return dmarx->hung;
}

/* ----------------------------------------------------------------------------
 * vb2 operations
 */

static int rkisp1_dmarx_queue_setup(struct vb2_queue *vq,
				    unsigned int *num_buffers,
				    unsigned int *num_planes,
				    unsigned int sizes[],
				    struct device *alloc_devs[])
{
	struct rkisp1_dmarx *dmarx = vb2_get_drv_priv(vq);
	u32 size = dmarx->fmt.plane_fmt[0].sizeimage;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;

	return 0;
}

static int rkisp1_dmarx_buf_init(struct vb2_buffer *vb)
{
	struct rkisp1_buffer *buf = to_rkisp1_buffer(to_vb2_v4l2_buffer(vb));

	buf->buff_addr[0] = vb2_dma_contig_plane_dma_addr(vb, 0);

	return 0;
}

static int rkisp1_dmarx_buf_prepare(struct vb2_buffer *vb)
{
	struct rkisp1_dmarx *dmarx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = dmarx->fmt.plane_fmt[0].sizeimage;

	if (vb2_get_plane_payload(vb, 0) < size) {
		dev_dbg(dmarx->rkisp1->dev,
			"memory input buffer too small (%lu < %u)\n",
			vb2_get_plane_payload(vb, 0), size);
		return -EINVAL;
	}

	return 0;
}

static void rkisp1_dmarx_buf_queue(struct vb2_buffer *vb)
{
	struct rkisp1_dmarx *dmarx = vb2_get_drv_priv(vb->vb2_queue);
	struct rkisp1_buffer *buf = to_rkisp1_buffer(to_vb2_v4l2_buffer(vb));

	spin_lock_irq(&dmarx->lock);
	list_add_tail(&buf->queue, &dmarx->queue);
	rkisp1_dmarx_run(dmarx);
	spin_unlock_irq(&dmarx->lock);
}

static int rkisp1_dmarx_start_streaming(struct vb2_queue *vq,
					unsigned int count)
{
	struct rkisp1_dmarx *dmarx = vb2_get_drv_priv(vq);

	/*
	 * The capture devices own the pipeline and power the ISP. Frames start
	 * once both sides are streaming, whichever came first.
	 */
	spin_lock_irq(&dmarx->lock);
	dmarx->is_streaming = true;
	rkisp1_dmarx_run(dmarx);
	spin_unlock_irq(&dmarx->lock);

	return 0;
}

static void rkisp1_dmarx_stop_streaming(struct vb2_queue *vq)
{
	struct rkisp1_dmarx *dmarx = vb2_get_drv_priv(vq);
	struct rkisp1_buffer *buf, *tmp;

	spin_lock_irq(&dmarx->lock);
	dmarx->is_streaming = false;
	spin_unlock_irq(&dmarx->lock);

	rkisp1_dmarx_wait_idle(dmarx);

	spin_lock_irq(&dmarx->lock);
	list_for_each_entry_safe(buf, tmp, &dmarx->queue, queue) {
		list_del(&buf->queue);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irq(&dmarx->lock);
}

static const struct vb2_ops rkisp1_dmarx_vb2_ops = {
	.queue_setup = rkisp1_dmarx_queue_setup,
	.buf_init = rkisp1_dmarx_buf_init,
	.buf_prepare = rkisp1_dmarx_buf_prepare,
	.buf_queue = rkisp1_dmarx_buf_queue,
	.start_streaming = rkisp1_dmarx_start_streaming,
	.stop_streaming = rkisp1_dmarx_stop_streaming,
};

/* ----------------------------------------------------------------------------
 * ioctls
 */

static const struct rkisp1_dmarx_fmt *
rkisp1_dmarx_try_fmt(const struct rkisp1_dmarx *dmarx,
		     struct v4l2_pix_format_mplane *pixm)
{
	const struct rkisp1_info *info = dmarx->rkisp1->info;
	const struct rkisp1_dmarx_fmt *fmt = &rkisp1_dmarx_fmts[0];
	struct v4l2_plane_pix_format *plane = &pixm->plane_fmt[0];
	unsigned int i;
	u32 stride;

	for (i = 0; i < ARRAY_SIZE(rkisp1_dmarx_fmts); i++) {
		if (rkisp1_dmarx_fmts[i].fourcc == pixm->pixelformat) {
			fmt = &rkisp1_dmarx_fmts[i];
			break;
		}
	}

	pixm->pixelformat = fmt->fourcc;
	pixm->width = ALIGN_DOWN(clamp_t(u32, pixm->width,
					 RKISP1_ISP_MIN_WIDTH,
					 info->max_width), 2);
	pixm->height = ALIGN_DOWN(clamp_t(u32, pixm->height,
					  RKISP1_ISP_MIN_HEIGHT,
					  info->max_height), 2);
	pixm->field = V4L2_FIELD_NONE;
	pixm->colorspace = V4L2_COLORSPACE_RAW;
	pixm->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pixm->quantization = V4L2_QUANTIZATION_DEFAULT;
	pixm->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	pixm->flags = 0;
	pixm->num_planes = 1;

	stride = clamp(plane->bytesperline, pixm->width * fmt->bpp,
		       RKISP1_DMARX_MAX_STRIDE);
	memset(pixm->plane_fmt, 0, sizeof(pixm->plane_fmt));
	plane->bytesperline = ALIGN(stride, 8);
	plane->sizeimage = plane->bytesperline * pixm->height;

	return fmt;
}

static int rkisp1_dmarx_querycap(struct file *file, void *priv,
				 struct v4l2_capability *cap)
{
	strscpy(cap->driver, RKISP1_DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, RKISP1_DRIVER_NAME, sizeof(cap->card));
	strscpy(cap->bus_info, RKISP1_BUS_INFO, sizeof(cap->bus_info));

	return 0;
}

static int rkisp1_dmarx_enum_fmt(struct file *file, void *priv,
				 struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(rkisp1_dmarx_fmts); i++) {
		if (f->mbus_code && f->mbus_code != rkisp1_dmarx_fmts[i].mbus)
			continue;

		if (n++ == f->index) {
			f->pixelformat = rkisp1_dmarx_fmts[i].fourcc;
			/* The core has no names for the big-endian formats. */
			if (rkisp1_dmarx_fmts[i].bpp == 2)
				strscpy(f->description, "16-bit Bayer BE");
			return 0;
		}
	}

	return -EINVAL;
}

static int rkisp1_dmarx_enum_framesizes(struct file *file, void *priv,
					struct v4l2_frmsizeenum *fsize)
{
	struct rkisp1_dmarx *dmarx = video_drvdata(file);
	unsigned int i;

	if (fsize->index)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(rkisp1_dmarx_fmts); i++) {
		if (rkisp1_dmarx_fmts[i].fourcc == fsize->pixel_format)
			break;
	}

	if (i == ARRAY_SIZE(rkisp1_dmarx_fmts))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = RKISP1_ISP_MIN_WIDTH;
	fsize->stepwise.max_width = dmarx->rkisp1->info->max_width;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = RKISP1_ISP_MIN_HEIGHT;
	fsize->stepwise.max_height = dmarx->rkisp1->info->max_height;
	fsize->stepwise.step_height = 2;

	return 0;
}

static int rkisp1_dmarx_g_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct rkisp1_dmarx *dmarx = video_drvdata(file);

	f->fmt.pix_mp = dmarx->fmt;

	return 0;
}

static int rkisp1_dmarx_try_fmt_ioctl(struct file *file, void *priv,
				      struct v4l2_format *f)
{
	struct rkisp1_dmarx *dmarx = video_drvdata(file);

	rkisp1_dmarx_try_fmt(dmarx, &f->fmt.pix_mp);

	return 0;
}

static int rkisp1_dmarx_s_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct rkisp1_dmarx *dmarx = video_drvdata(file);

	/*
	 * The capture devices may have started the pipeline, with this format
	 * validated and written to the hardware, before buffers exist here.
	 */
	if (vb2_is_busy(&dmarx->vnode.buf_queue) ||
	    media_entity_is_streaming(&dmarx->vnode.vdev.entity))
		return -EBUSY;

	dmarx->info = rkisp1_dmarx_try_fmt(dmarx, &f->fmt.pix_mp);
	dmarx->fmt = f->fmt.pix_mp;

	return 0;
}

static const struct v4l2_ioctl_ops rkisp1_dmarx_ioctl_ops = {
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_querycap = rkisp1_dmarx_querycap,
	.vidioc_enum_fmt_vid_out = rkisp1_dmarx_enum_fmt,
	.vidioc_enum_framesizes = rkisp1_dmarx_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane = rkisp1_dmarx_g_fmt,
	.vidioc_s_fmt_vid_out_mplane = rkisp1_dmarx_s_fmt,
	.vidioc_try_fmt_vid_out_mplane = rkisp1_dmarx_try_fmt_ioctl,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations rkisp1_dmarx_fops = {
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/* ----------------------------------------------------------------------------
 * Media entity
 */

static int rkisp1_dmarx_link_validate(struct media_link *link)
{
	struct video_device *vdev =
		media_entity_to_video_device(link->source->entity);
	struct v4l2_subdev *sd =
		media_entity_to_v4l2_subdev(link->sink->entity);
	struct rkisp1_dmarx *dmarx = video_get_drvdata(vdev);
	struct v4l2_subdev_format sd_fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = link->sink->index,
	};
	int ret;

	ret = v4l2_subdev_call_state_active(sd, pad, get_fmt, &sd_fmt);
	if (ret)
		return ret;

	if (sd_fmt.format.width != dmarx->fmt.width ||
	    sd_fmt.format.height != dmarx->fmt.height ||
	    sd_fmt.format.code != dmarx->info->mbus) {
		dev_dbg(dmarx->rkisp1->dev,
			"memory input 0x%04x/%ux%u != isp 0x%04x/%ux%u\n",
			dmarx->info->mbus, dmarx->fmt.width, dmarx->fmt.height,
			sd_fmt.format.code, sd_fmt.format.width,
			sd_fmt.format.height);
		return -EPIPE;
	}

	return 0;
}

static const struct media_entity_operations rkisp1_dmarx_media_ops = {
	.link_validate = rkisp1_dmarx_link_validate,
};

int rkisp1_dmarx_register(struct rkisp1_device *rkisp1)
{
	struct rkisp1_dmarx *dmarx = &rkisp1->dmarx;
	struct rkisp1_vdev_node *node = &dmarx->vnode;
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->buf_queue;
	int ret;

	dmarx->rkisp1 = rkisp1;
	mutex_init(&node->vlock);
	INIT_LIST_HEAD(&dmarx->queue);
	init_waitqueue_head(&dmarx->idle);
	spin_lock_init(&dmarx->lock);

	dmarx->fmt.pixelformat = V4L2_PIX_FMT_SRGGB8;
	dmarx->fmt.width = RKISP1_DEFAULT_WIDTH;
	dmarx->fmt.height = RKISP1_DEFAULT_HEIGHT;
	dmarx->info = rkisp1_dmarx_try_fmt(dmarx, &dmarx->fmt);

	strscpy(vdev->name, RKISP1_DMARX_DEV_NAME, sizeof(vdev->name));
	vdev->ioctl_ops = &rkisp1_dmarx_ioctl_ops;
	vdev->fops = &rkisp1_dmarx_fops;
	vdev->release = video_device_release_empty;
	vdev->lock = &node->vlock;
	vdev->v4l2_dev = &rkisp1->v4l2_dev;
	vdev->queue = q;
	vdev->device_caps = V4L2_CAP_VIDEO_OUTPUT_MPLANE |
			    V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	vdev->vfl_dir = VFL_DIR_TX;
	vdev->entity.ops = &rkisp1_dmarx_media_ops;
	video_set_drvdata(vdev, dmarx);

	q->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = dmarx;
	q->ops = &rkisp1_dmarx_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct rkisp1_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &node->vlock;
	q->dev = rkisp1->dev;
	ret = vb2_queue_init(q);
	if (ret)
		goto error;

	node->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->pad);
	if (ret)
		goto error;

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(rkisp1->dev, "failed to register %s, ret=%d\n",
			vdev->name, ret);
		goto error;
	}

	return 0;

error:
	media_entity_cleanup(&vdev->entity);
	mutex_destroy(&node->vlock);
	return ret;
}

void rkisp1_dmarx_unregister(struct rkisp1_device *rkisp1)
{
	struct rkisp1_vdev_node *node = &rkisp1->dmarx.vnode;

	if (!video_is_registered(&node->vdev))
		return;

	vb2_video_unregister_device(&node->vdev);
	media_entity_cleanup(&node->vdev.entity);
	mutex_destroy(&node->vlock);
}
