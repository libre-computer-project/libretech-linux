// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT8183 DPE (depth engine): stereo disparity (DVE) as a V4L2 mem2mem device.
 *
 * DVE matches a rectified left/right pair and writes one 16-bit word per pixel of the left
 * image. The register map and the reset / start / interrupt sequence follow
 * MediaTek's public MT6771 driver (cameraisp/dpe/isp_50/camera_dpe.c), the same die. That
 * driver also names a weighted median filter (WMFE); on MT8183 its per-pass registers
 * ignore writes and the vendor driver compiles it out, so this driver runs DVE only.
 *
 * Measurements behind the choices
 * below:
 *  - DVE_ORG_SIZE is the size of the frame the images stand for, 8 times the images DVE
 *    reads (DVE_CTRL Horz_Ds_Mode 0): MediaTek's camera HAL (DpeDrvImp::checkDVESetting)
 *    sizes every plane, the images included, at ORG_SIZE / 8 per axis. So the driver
 *    programs ORG_SIZE and the bounding boxes at 8 times the eye, and DVE writes one
 *    vector per eye pixel.
 *  - The tuning registers keep whatever a job writes across jobs and the block's reset
 *    does not restore them, and several are not 0 at power-on. Every job writes all of
 *    them, at the values the block holds at power-on (dpe_tune[]).
 *  - Accuracy at these settings, per pixel against Middlebury ground truth: 5.1 %
 *    (sawtooth) to 8.5 % (Tsukuba) of pixels more than 1 px off; a uniform shift and a
 *    two-disparity split of a noise pair read exactly.
 *
 * Formats:
 *   OUTPUT  GREY W x 2H, W and H multiples of 8, W 128 .. 640, H 64 .. 768,
 *           bytesperline >= W: the left
 *           image in rows 0..H-1, the right image in rows H..2H-1, 8 bits a pixel.
 *   CAPTURE Y16 W x H: one little-endian word per pixel of the left image,
 *           bits 0-9 the horizontal disparity, signed, in 1/8 pixel (a left pixel at x is
 *           seen in the right image at x + value / 8, so values are negative for objects in
 *           front of infinity), bits 10-15 a signed vertical component.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define DPE_NAME		"mtk-dpe"

/* register names and offsets as MediaTek's MT6771 camera_dpe.c (DPE_*_HW) */
#define DPE_RST			0x000
#define DPE_RST_REQ		BIT(0)
#define DPE_RST_DONE		BIT(1)
#define DPE_RST_HOLD		BIT(4)	/* the vendor's release writes 0x11, 0x10, 0 */
#define DPE_INT_READ_CLEAR	BIT(0)	/* in DPE_INT_CTL and DPE_DVE_INT_CTRL */
#define DPE_ENG_START		BIT(0)	/* in DPE_DVE_START and DPE_WMFE_START */
#define DPE_INT_CTL		0x008
#define DPE_INT_STATUS		0x018
#define DPE_DVE_START		0x020
#define DPE_DVE_INT_CTRL	0x024	/* 1: read-clear */
#define DPE_DVE_INT_STATUS	0x028
#define DPE_DVE_INT_DONE	BIT(0)
#define DPE_DVE_CTRL		0x02c
#define DPE_DVE_CTRL_RESET	0x03920000	/* its reset value; fields not documented */
#define DPE_DVE_ORG_L_HORZ_BBOX	0x030
#define DPE_DVE_ORG_L_VERT_BBOX	0x034
#define DPE_DVE_ORG_R_HORZ_BBOX	0x038
#define DPE_DVE_ORG_R_VERT_BBOX	0x03c
#define DPE_DVE_BBOX_END	GENMASK(31, 16)	/* [31:16] end, [15:0] start (measured) */
#define DPE_DVE_ORG_SIZE	0x040
#define DPE_DVE_ORG_SIZE_H	GENMASK(31, 16)
#define DPE_DVE_ORG_SIZE_W	GENMASK(15, 0)
#define DPE_DVE_ORG_SR_0	0x044
#define DPE_DVE_ORG_SR_1	0x048
#define DPE_DVE_ORG_SV		0x04c
#define DPE_DVE_CAND_NUM	0x050
#define DPE_DVE_CAND_SEL(n)	(0x054 + 4 * (n))	/* n = 0 .. 2 */
#define DPE_DVE_CAND_TYPE(n)	(0x060 + 4 * (n))	/* n = 0 .. 1 */
#define DPE_DVE_RAND_LUT	0x068
#define DPE_DVE_GMV		0x06c
#define DPE_DVE_DV_INI		0x070
#define DPE_DVE_BLK_VAR_CTRL	0x074
#define DPE_DVE_SMTH_LUMA_CTRL	0x078
#define DPE_DVE_SMTH_DV_CTRL	0x07c
#define DPE_DVE_ORD_CTRL	0x080
#define DPE_DVE_TYPE_CTRL_0	0x084
#define DPE_DVE_TYPE_CTRL_1	0x088
#define DPE_DVE_TYPE_CTRL_2	0x0ec
#define DPE_DVE_ORD_CTRL_1	0x0f0
#define DPE_DVE_ORD_AS_MASK(n)	(0x120 + 4 * (n))	/* n = 0 .. 3 */
#define DPE_DVE_ORD_REF_MASK_A(n) (0x130 + 4 * (n))	/* n = 0 .. 6 */
#define DPE_DVE_ORD_REF_MASK_B(n) (0x14c + 4 * (n))	/* n = 0 .. 6 */
#define DPE_DVE_ORD_REF_MASK_C(n) (0x168 + 4 * (n))	/* n = 0 .. 6 */
#define DPE_DVE_ORD_REF_MASK_D(n) (0x184 + 4 * (n))	/* n = 0 .. 2 written here */
#define DPE_DVE_BUF_BASE(i)	(0x08c + 8 * (i))
#define DPE_DVE_BUF_STRIDE(i)	(0x090 + 8 * (i))
#define DPE_WMFE_START		0x220

/* DVE buffer slots, in register order */
enum {
	DPE_IMGI_L, DPE_IMGI_R, DPE_DVI_L, DPE_DVI_R, DPE_MASKI_L, DPE_MASKI_R,
	DPE_DVO_L, DPE_DVO_R, DPE_CONFO_L, DPE_CONFO_R, DPE_RESPO_L, DPE_RESPO_R,
	DPE_NBUF,
};

/*
 * Eye sizes, measured on a uniform shift: 128 .. 640 wide and 64 .. 768 high read right in
 * >= 99.8 % of pixels; 768 wide reads 95.4 %, 1016 and 1024 wide and 1024 high time out with
 * no interrupt.
 */
#define DPE_MIN_W		128
#define DPE_MIN_H		64
#define DPE_MAX_W		640
#define DPE_MAX_H		768
#define DPE_DEF_W		384
#define DPE_DEF_H		288
#define DPE_ORG_SCALE		8	/* DVE_ORG_SIZE over the eye size, Horz_Ds_Mode 0 */
#define DPE_MAX_IMG		(DPE_MAX_W * DPE_MAX_H)
/*
 * vector planes: one word per eye pixel, rows at a 2 x width stride (the HAL asks for at
 * least that, 16-byte aligned; widths are multiples of 8)
 */
#define DPE_VSTRIDE(w)		(2 * (w))
#define DPE_MAX_VEC		(DPE_VSTRIDE(DPE_MAX_W) * DPE_MAX_H)
#define DPE_TIMEOUT_MS		1000

/*
 * Every tuning register, at the value the block holds at power-on (read on a
 * MED-MT83-ACE).
 */
static const struct {
	u16 off;
	u32 val;
} dpe_tune[] = {
	{ DPE_DVE_ORG_SR_0, 0x01ff01ff },	   { DPE_DVE_ORG_SR_1, 0x00000018 },
	{ DPE_DVE_ORG_SV, 0x00000000 },		   { DPE_DVE_CAND_NUM, 0x00000007 },
	{ DPE_DVE_CAND_SEL(0), 0x1f07120b },	   { DPE_DVE_CAND_SEL(1), 0x1c1c1a19 },
	{ DPE_DVE_CAND_SEL(2), 0x10081206 },	   { DPE_DVE_CAND_TYPE(0), 0x44336121 },
	{ DPE_DVE_CAND_TYPE(1), 0x00002121 },	   { DPE_DVE_RAND_LUT, 0x2b1f170b },
	{ DPE_DVE_GMV, 0x00000000 },		   { DPE_DVE_DV_INI, 0x00000000 },
	{ DPE_DVE_BLK_VAR_CTRL, 0x00020010 },	   { DPE_DVE_SMTH_LUMA_CTRL, 0x000c0001 },
	{ DPE_DVE_SMTH_DV_CTRL, 0x00c05121 },	   { DPE_DVE_ORD_CTRL, 0x01000041 },
	{ DPE_DVE_TYPE_CTRL_0, 0x22220222 },	   { DPE_DVE_TYPE_CTRL_1, 0x18335351 },
	{ DPE_DVE_TYPE_CTRL_2, 0x000020a0 },	   { DPE_DVE_ORD_CTRL_1, 0x00000000 },
	{ DPE_DVE_ORD_AS_MASK(0), 0x001c1c1c },	   { DPE_DVE_ORD_AS_MASK(1), 0x001c1c1c },
	{ DPE_DVE_ORD_AS_MASK(2), 0x001c1c1c },	   { DPE_DVE_ORD_AS_MASK(3), 0x001c1c1c },
	{ DPE_DVE_ORD_REF_MASK_A(0), 0x00000000 }, { DPE_DVE_ORD_REF_MASK_A(1), 0x007e007e },
	{ DPE_DVE_ORD_REF_MASK_A(2), 0x007e007e }, { DPE_DVE_ORD_REF_MASK_A(3), 0x00000000 },
	{ DPE_DVE_ORD_REF_MASK_A(4), 0x00000000 }, { DPE_DVE_ORD_REF_MASK_A(5), 0x00000000 },
	{ DPE_DVE_ORD_REF_MASK_A(6), 0x00000000 }, { DPE_DVE_ORD_REF_MASK_B(0), 0x00000000 },
	{ DPE_DVE_ORD_REF_MASK_B(1), 0x007e007e }, { DPE_DVE_ORD_REF_MASK_B(2), 0x007e007e },
	{ DPE_DVE_ORD_REF_MASK_B(3), 0x00000000 }, { DPE_DVE_ORD_REF_MASK_B(4), 0x00000000 },
	{ DPE_DVE_ORD_REF_MASK_B(5), 0x00000000 }, { DPE_DVE_ORD_REF_MASK_B(6), 0x00000000 },
	{ DPE_DVE_ORD_REF_MASK_C(0), 0x00000000 }, { DPE_DVE_ORD_REF_MASK_C(1), 0x007e007e },
	{ DPE_DVE_ORD_REF_MASK_C(2), 0x007e007e }, { DPE_DVE_ORD_REF_MASK_C(3), 0x00000000 },
	{ DPE_DVE_ORD_REF_MASK_C(4), 0x00000000 }, { DPE_DVE_ORD_REF_MASK_C(5), 0x00000000 },
	{ DPE_DVE_ORD_REF_MASK_C(6), 0x00000000 }, { DPE_DVE_ORD_REF_MASK_D(0), 0x00000000 },
	{ DPE_DVE_ORD_REF_MASK_D(1), 0x007e007e }, { DPE_DVE_ORD_REF_MASK_D(2), 0x007e007e },
};

struct mtk_dpe {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex dev_lock;		/* serialises open/release and the video device */
	struct workqueue_struct *wq;
	struct work_struct job_work;
	struct completion done;
	int irq;
	/* driver-owned: the two eyes (CPU-written) and the planes the API does not carry */
	u8 *img[2];
	dma_addr_t img_iova[2];
	void *aux;			/* DVI, MASKI, DVO, CONFO, RESPO planes, coherent */
	dma_addr_t aux_iova;
};

struct mtk_dpe_ctx {
	struct v4l2_fh fh;
	struct mtk_dpe *dpe;
	struct mutex vb_lock;		/* the vb2 queues' lock */
	u32 width;			/* eye width and height, multiples of 8 */
	u32 height;
	u32 bpl;			/* OUTPUT bytesperline */
};

/* aux layout: DVI_L, DVI_R, DVO_L, DVO_R, CONFO_L, CONFO_R, RESPO_L, RESPO_R, then MASKI */
#define DPE_AUX_VEC(n)		((n) * DPE_MAX_VEC)
#define DPE_AUX_MASKI		DPE_AUX_VEC(8)
#define DPE_AUX_SIZE		(DPE_AUX_MASKI + DPE_MAX_IMG)

static inline struct mtk_dpe_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mtk_dpe_ctx, fh);
}

static int dpe_reset(struct mtk_dpe *dpe)
{
	u32 val;
	int ret;

	writel(DPE_RST_REQ, dpe->base + DPE_RST);
	ret = readl_poll_timeout(dpe->base + DPE_RST, val, val & DPE_RST_DONE, 10, 10000);
	writel(DPE_RST_HOLD | DPE_RST_REQ, dpe->base + DPE_RST);
	writel(DPE_RST_HOLD, dpe->base + DPE_RST);
	writel(0, dpe->base + DPE_RST);
	writel(0, dpe->base + DPE_DVE_START);
	writel(0, dpe->base + DPE_WMFE_START);
	return ret;
}

static irqreturn_t dpe_irq(int irq, void *data)
{
	struct mtk_dpe *dpe = data;
	u32 st;

	readl(dpe->base + DPE_INT_STATUS);	/* read-clear */
	st = readl(dpe->base + DPE_DVE_INT_STATUS);
	if (!(st & DPE_DVE_INT_DONE))
		return IRQ_NONE;
	writel(0, dpe->base + DPE_DVE_START);
	complete(&dpe->done);
	return IRQ_HANDLED;
}

static void dpe_set_buf(struct mtk_dpe *dpe, int slot, dma_addr_t iova, u32 stride)
{
	writel(lower_32_bits(iova), dpe->base + DPE_DVE_BUF_BASE(slot));
	writel(stride, dpe->base + DPE_DVE_BUF_STRIDE(slot));
}

/* one DVE job on the driver-owned eyes of w x h */
static int dpe_run_hw(struct mtk_dpe *dpe, u32 w, u32 h)
{
	u32 ow = DPE_ORG_SCALE * w, oh = DPE_ORG_SCALE * h, vs = DPE_VSTRIDE(w);
	static const int vec_slot[8] = { DPE_DVI_L, DPE_DVI_R, DPE_DVO_L, DPE_DVO_R,
					 DPE_CONFO_L, DPE_CONFO_R, DPE_RESPO_L, DPE_RESPO_R };
	int i, ret;

	ret = dpe_reset(dpe);
	if (ret) {
		dev_err(dpe->dev, "reset did not complete\n");
		return ret;
	}
	dpe_set_buf(dpe, DPE_IMGI_L, dpe->img_iova[0], w);
	dpe_set_buf(dpe, DPE_IMGI_R, dpe->img_iova[1], w);
	dpe_set_buf(dpe, DPE_MASKI_L, dpe->aux_iova + DPE_AUX_MASKI, w);
	dpe_set_buf(dpe, DPE_MASKI_R, dpe->aux_iova + DPE_AUX_MASKI, w);
	for (i = 0; i < 8; i++)
		dpe_set_buf(dpe, vec_slot[i], dpe->aux_iova + DPE_AUX_VEC(i), vs);

	writel(DPE_INT_READ_CLEAR, dpe->base + DPE_INT_CTL);
	writel(DPE_INT_READ_CLEAR, dpe->base + DPE_DVE_INT_CTRL);
	writel(DPE_DVE_CTRL_RESET, dpe->base + DPE_DVE_CTRL);
	writel(FIELD_PREP(DPE_DVE_BBOX_END, ow - 1), dpe->base + DPE_DVE_ORG_L_HORZ_BBOX);
	writel(FIELD_PREP(DPE_DVE_BBOX_END, oh - 1), dpe->base + DPE_DVE_ORG_L_VERT_BBOX);
	writel(FIELD_PREP(DPE_DVE_BBOX_END, ow - 1), dpe->base + DPE_DVE_ORG_R_HORZ_BBOX);
	writel(FIELD_PREP(DPE_DVE_BBOX_END, oh - 1), dpe->base + DPE_DVE_ORG_R_VERT_BBOX);
	writel(FIELD_PREP(DPE_DVE_ORG_SIZE_H, oh) | FIELD_PREP(DPE_DVE_ORG_SIZE_W, ow),
	       dpe->base + DPE_DVE_ORG_SIZE);
	for (i = 0; i < ARRAY_SIZE(dpe_tune); i++)
		writel(dpe_tune[i].val, dpe->base + dpe_tune[i].off);

	reinit_completion(&dpe->done);
	/* the line is enabled only while the block is powered and a job runs */
	enable_irq(dpe->irq);
	writel(DPE_ENG_START, dpe->base + DPE_DVE_START);
	ret = wait_for_completion_timeout(&dpe->done, msecs_to_jiffies(DPE_TIMEOUT_MS)) ?
		0 : -ETIMEDOUT;
	disable_irq(dpe->irq);
	if (ret) {
		writel(0, dpe->base + DPE_DVE_START);
		dev_err(dpe->dev, "DVE job timed out, status %08x\n",
			readl(dpe->base + DPE_DVE_INT_STATUS));
		dpe_reset(dpe);
	}
	return ret;
}

/* one eye: h rows of w pixels from src at bpl */
static void dpe_copy_eye(u8 *dst, const u8 *src, u32 w, u32 h, u32 bpl)
{
	u32 row;

	for (row = 0; row < h; row++)
		memcpy(dst + row * w, src + row * bpl, w);
}

static void dpe_job_work(struct work_struct *work)
{
	struct mtk_dpe *dpe = container_of(work, struct mtk_dpe, job_work);
	struct mtk_dpe_ctx *ctx = v4l2_m2m_get_curr_priv(dpe->m2m_dev);
	struct vb2_v4l2_buffer *src, *dst;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	u32 w, h, img_size, map_size;
	const u8 *in;
	u8 *out;
	int e, ret;

	if (!ctx)
		return;
	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	w = ctx->width;
	h = ctx->height;
	img_size = w * h;
	map_size = DPE_VSTRIDE(w) * h;
	in = vb2_plane_vaddr(&src->vb2_buf, 0);
	out = vb2_plane_vaddr(&dst->vb2_buf, 0);

	ret = in && out ? 0 : -ENOMEM;
	if (!ret) {
		for (e = 0; e < 2; e++) {
			dpe_copy_eye(dpe->img[e], in + e * h * ctx->bpl, w, h, ctx->bpl);
			dma_sync_single_for_device(dpe->dev, dpe->img_iova[e], img_size,
						   DMA_TO_DEVICE);
		}
		ret = pm_runtime_resume_and_get(dpe->dev);
	}
	if (!ret) {
		ret = dpe_run_hw(dpe, w, h);
		pm_runtime_put_autosuspend(dpe->dev);
	}
	if (!ret) {
		/* DVO_L: h rows of w words; the vector stride is the packed CAPTURE row */
		memcpy(out, dpe->aux + DPE_AUX_VEC(2), map_size);
		vb2_set_plane_payload(&dst->vb2_buf, 0, map_size);
		state = VB2_BUF_STATE_DONE;
	}
	v4l2_m2m_buf_copy_metadata(src, dst, true);
	v4l2_m2m_buf_done_and_job_finish(dpe->m2m_dev, ctx->fh.m2m_ctx, state);
}

static void dpe_device_run(void *priv)
{
	struct mtk_dpe_ctx *ctx = priv;

	queue_work(ctx->dpe->wq, &ctx->dpe->job_work);
}

static const struct v4l2_m2m_ops dpe_m2m_ops = {
	.device_run = dpe_device_run,
};

static void dpe_fill_fmt(u32 type, u32 w, u32 h, u32 bpl, struct v4l2_pix_format *pix)
{
	memset(pix, 0, sizeof(*pix));
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	if (V4L2_TYPE_IS_OUTPUT(type)) {
		pix->pixelformat = V4L2_PIX_FMT_GREY;
		pix->width = w;
		pix->height = 2 * h;
		pix->bytesperline = bpl;
	} else {
		pix->pixelformat = V4L2_PIX_FMT_Y16;
		pix->width = w;
		pix->height = h;
		pix->bytesperline = 2 * pix->width;
	}
	pix->sizeimage = pix->bytesperline * pix->height;
}

/* the nearest supported OUTPUT: eye width 128 .. 640 and height 64 .. 768, multiples of 8 */
static void dpe_try_out(struct v4l2_pix_format *pix, u32 *w, u32 *h, u32 *bpl)
{
	*w = clamp_t(u32, ALIGN_DOWN(pix->width, 8), DPE_MIN_W, DPE_MAX_W);
	*h = pix->height ? clamp_t(u32, ALIGN_DOWN(pix->height / 2, 8), DPE_MIN_H,
				   DPE_MAX_H) : DPE_DEF_H;
	*bpl = clamp_t(u32, max(pix->bytesperline, *w), *w, 2 * DPE_MAX_W);
}

static int dpe_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, DPE_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT8183 DPE stereo disparity", sizeof(cap->card));
	return 0;
}

static int dpe_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_GREY;
	return 0;
}

static int dpe_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_Y16;
	return 0;
}

/* G (both queues) and TRY/S on CAPTURE: the CAPTURE format follows the OUTPUT size */
static int dpe_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_dpe_ctx *ctx = file_to_ctx(file);

	dpe_fill_fmt(f->type, ctx->width, ctx->height, ctx->bpl, &f->fmt.pix);
	return 0;
}

static int dpe_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	u32 w, h, bpl;

	dpe_try_out(&f->fmt.pix, &w, &h, &bpl);
	dpe_fill_fmt(f->type, w, h, bpl, &f->fmt.pix);
	return 0;
}

static int dpe_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_dpe_ctx *ctx = file_to_ctx(file);
	u32 w, h, bpl;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT)) ||
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE)))
		return -EBUSY;
	dpe_try_out(&f->fmt.pix, &w, &h, &bpl);
	ctx->width = w;
	ctx->height = h;
	ctx->bpl = bpl;
	dpe_fill_fmt(f->type, w, h, bpl, &f->fmt.pix);
	return 0;
}

static int dpe_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	if (fs->index || fs->pixel_format != V4L2_PIX_FMT_GREY)
		return -EINVAL;
	/* the OUTPUT buffer: two eyes stacked */
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = DPE_MIN_W;
	fs->stepwise.max_width = DPE_MAX_W;
	fs->stepwise.step_width = 8;
	fs->stepwise.min_height = 2 * DPE_MIN_H;
	fs->stepwise.max_height = 2 * DPE_MAX_H;
	fs->stepwise.step_height = 16;
	return 0;
}

static const struct v4l2_ioctl_ops dpe_ioctl_ops = {
	.vidioc_querycap = dpe_querycap,
	.vidioc_enum_fmt_vid_cap = dpe_enum_fmt_cap,
	.vidioc_enum_fmt_vid_out = dpe_enum_fmt_out,
	.vidioc_g_fmt_vid_cap = dpe_g_fmt,
	.vidioc_try_fmt_vid_cap = dpe_g_fmt,
	.vidioc_s_fmt_vid_cap = dpe_g_fmt,
	.vidioc_g_fmt_vid_out = dpe_g_fmt,
	.vidioc_try_fmt_vid_out = dpe_try_fmt_out,
	.vidioc_s_fmt_vid_out = dpe_s_fmt_out,
	.vidioc_enum_framesizes = dpe_enum_framesizes,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int dpe_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct mtk_dpe_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format pix;

	dpe_fill_fmt(vq->type, ctx->width, ctx->height, ctx->bpl, &pix);
	if (*nplanes)
		return (*nplanes == 1 && sizes[0] >= pix.sizeimage) ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = pix.sizeimage;
	return 0;
}

static int dpe_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_dpe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format pix;

	dpe_fill_fmt(vb->vb2_queue->type, ctx->width, ctx->height, ctx->bpl, &pix);
	if (vb2_plane_size(vb, 0) < pix.sizeimage)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) &&
	    vb2_get_plane_payload(vb, 0) < pix.sizeimage)
		return -EINVAL;
	return 0;
}

static void dpe_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_dpe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void dpe_stop_streaming(struct vb2_queue *vq)
{
	struct mtk_dpe_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vb;

	for (;;) {
		vb = V4L2_TYPE_IS_OUTPUT(vq->type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
						     v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vb)
			break;
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops dpe_vb2_ops = {
	.queue_setup = dpe_queue_setup,
	.buf_prepare = dpe_buf_prepare,
	.buf_queue = dpe_buf_queue,
	.stop_streaming = dpe_stop_streaming,
};

static int dpe_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct mtk_dpe_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->ops = &dpe_vb2_ops;
	src->mem_ops = &vb2_dma_contig_memops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->vb_lock;
	src->dev = ctx->dpe->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &dpe_vb2_ops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->vb_lock;
	dst->dev = ctx->dpe->dev;
	return vb2_queue_init(dst);
}

static int dpe_open(struct file *file)
{
	struct mtk_dpe *dpe = video_drvdata(file);
	struct mtk_dpe_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->dpe = dpe;
	mutex_init(&ctx->vb_lock);
	ctx->width = DPE_DEF_W;
	ctx->height = DPE_DEF_H;
	ctx->bpl = DPE_DEF_W;
	v4l2_fh_init(&ctx->fh, video_devdata(file));

	mutex_lock(&dpe->dev_lock);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dpe->m2m_dev, ctx, dpe_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&dpe->dev_lock);
		v4l2_fh_exit(&ctx->fh);
		mutex_destroy(&ctx->vb_lock);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&dpe->dev_lock);
	return 0;
}

static int dpe_release(struct file *file)
{
	struct mtk_dpe_ctx *ctx = file_to_ctx(file);
	struct mtk_dpe *dpe = ctx->dpe;

	mutex_lock(&dpe->dev_lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&dpe->dev_lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	mutex_destroy(&ctx->vb_lock);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations dpe_fops = {
	.owner = THIS_MODULE,
	.open = dpe_open,
	.release = dpe_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int dpe_runtime_suspend(struct device *dev)
{
	struct mtk_dpe *dpe = dev_get_drvdata(dev);

	clk_disable_unprepare(dpe->clk);
	return 0;
}

static int dpe_runtime_resume(struct device *dev)
{
	struct mtk_dpe *dpe = dev_get_drvdata(dev);

	return clk_prepare_enable(dpe->clk);
}

static void dpe_free_img(void *data)
{
	struct mtk_dpe *dpe = data;
	int e;

	for (e = 0; e < 2; e++)
		if (dpe->img[e])
			dma_free_noncoherent(dpe->dev, DPE_MAX_IMG, dpe->img[e], dpe->img_iova[e],
					     DMA_TO_DEVICE);
}

static int dpe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_dpe *dpe;
	int e, ret;

	dpe = devm_kzalloc(dev, sizeof(*dpe), GFP_KERNEL);
	if (!dpe)
		return -ENOMEM;
	dpe->dev = dev;
	platform_set_drvdata(pdev, dpe);
	mutex_init(&dpe->dev_lock);
	INIT_WORK(&dpe->job_work, dpe_job_work);
	init_completion(&dpe->done);

	dpe->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dpe->base))
		return PTR_ERR(dpe->base);
	dpe->irq = platform_get_irq(pdev, 0);
	if (dpe->irq < 0)
		return dpe->irq;
	ret = devm_request_irq(dev, dpe->irq, dpe_irq, IRQF_NO_AUTOEN, DPE_NAME, dpe);
	if (ret)
		return dev_err_probe(dev, ret, "IRQ %d\n", dpe->irq);
	dpe->clk = devm_clk_get(dev, "dpe");
	if (IS_ERR(dpe->clk))
		return dev_err_probe(dev, PTR_ERR(dpe->clk), "no dpe clock\n");
	/* the buffer address registers are 32 bits wide */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "DMA mask\n");

	dpe->aux = dmam_alloc_coherent(dev, DPE_AUX_SIZE, &dpe->aux_iova, GFP_KERNEL);
	if (!dpe->aux)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, dpe_free_img, dpe);
	if (ret)
		return ret;
	for (e = 0; e < 2; e++) {
		dpe->img[e] = dma_alloc_noncoherent(dev, DPE_MAX_IMG, &dpe->img_iova[e],
						    DMA_TO_DEVICE, GFP_KERNEL);
		if (!dpe->img[e])
			return -ENOMEM;
	}

	dpe->wq = alloc_ordered_workqueue(DPE_NAME, WQ_MEM_RECLAIM);
	if (!dpe->wq)
		return -ENOMEM;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto err_wq;

	ret = v4l2_device_register(dev, &dpe->v4l2_dev);
	if (ret)
		goto err_wq;
	dpe->m2m_dev = v4l2_m2m_init(&dpe_m2m_ops);
	if (IS_ERR(dpe->m2m_dev)) {
		ret = PTR_ERR(dpe->m2m_dev);
		goto err_v4l2;
	}

	dpe->vdev.fops = &dpe_fops;
	dpe->vdev.ioctl_ops = &dpe_ioctl_ops;
	dpe->vdev.release = video_device_release_empty;
	dpe->vdev.lock = &dpe->dev_lock;
	dpe->vdev.v4l2_dev = &dpe->v4l2_dev;
	dpe->vdev.vfl_dir = VFL_DIR_M2M;
	dpe->vdev.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	strscpy(dpe->vdev.name, DPE_NAME, sizeof(dpe->vdev.name));
	video_set_drvdata(&dpe->vdev, dpe);
	ret = video_register_device(&dpe->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;
	dev_info(dev, "DVE stereo disparity on %s\n", video_device_node_name(&dpe->vdev));
	return 0;

err_m2m:
	v4l2_m2m_release(dpe->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&dpe->v4l2_dev);
err_wq:
	destroy_workqueue(dpe->wq);
	return ret;
}

static void dpe_remove(struct platform_device *pdev)
{
	struct mtk_dpe *dpe = platform_get_drvdata(pdev);

	video_unregister_device(&dpe->vdev);
	v4l2_m2m_release(dpe->m2m_dev);
	v4l2_device_unregister(&dpe->v4l2_dev);
	destroy_workqueue(dpe->wq);
}

static const struct dev_pm_ops dpe_pm_ops = {
	RUNTIME_PM_OPS(dpe_runtime_suspend, dpe_runtime_resume, NULL)
};

static const struct of_device_id dpe_of_match[] = {
	{ .compatible = "mediatek,mt8183-dpe" },
	{ }
};
MODULE_DEVICE_TABLE(of, dpe_of_match);

static struct platform_driver dpe_driver = {
	.probe = dpe_probe,
	.remove = dpe_remove,
	.driver = {
		.name = DPE_NAME,
		.of_match_table = dpe_of_match,
		.pm = pm_ptr(&dpe_pm_ops),
	},
};
module_platform_driver(dpe_driver);

MODULE_DESCRIPTION("MediaTek MT8183 DPE stereo disparity (DVE) driver");
MODULE_LICENSE("GPL");
