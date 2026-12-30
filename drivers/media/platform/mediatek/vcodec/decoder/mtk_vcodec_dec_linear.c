// SPDX-License-Identifier: GPL-2.0
/*
 * Linear capture for the stateless decoder, through MDP3: NV12 / NV12M for
 * an 8-bit sequence, P010 for a 10-bit one.
 *
 * The decoder hardware writes only its block formats (MM21, or MT2110T for
 * a 10-bit AV1 sequence). When the client picks a linear capture format,
 * each capture buffer gets shadow block planes: the hardware decodes into,
 * and takes its references from, the shadows, and MDP3 converts the finished
 * shadow into the client's buffer before it is returned. The shadows are
 * allocated by the capture queue's own memory ops, so they are dma-bufs MDP3
 * can import.
 */

#include <linux/dma-buf.h>
#include <linux/fcntl.h>
#include <linux/module.h>
#include <linux/vmalloc.h>
#include <media/v4l2-av1.h>
#include <media/videobuf2-dma-contig.h>

#include "../../mdp3/mtk-mdp3-kapi.h"
#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_dec_drv.h"

MODULE_IMPORT_NS("DMA_BUF");

/*
 * AV1 film grain for the MDP3 pass. The MDP_FG engine (as
 * measured) takes the AV1 grain templates
 * as s16 arrays and the three scaling functions as 256-entry u32 arrays, and
 * runs the per-block random offsets itself from GRAIN_SEED; the templates and
 * scaling functions are the spec's, from the shared V4L2 AV1 helpers. At
 * 10 bits the scaling functions stay 256 entries: with BIT_DEPTH 10 the
 * engine interpolates them itself, as the spec's scale_lut() does.
 *
 */
#define MTK_FG_LUMA_W		82
#define MTK_FG_LUMA_H		73
#define MTK_FG_CHROMA_W		44
#define MTK_FG_CHROMA_H		38

#define MTK_FG_PPS0_OVERLAP	BIT(24)
#define MTK_FG_PPS0_CLIP	BIT(28)
#define MTK_FG_PIC0_420		0x10	/* 4:2:0; BIT_DEPTH is bits 3:0 */
/*
 * PPS_3 MATRIX_COEFFICIENTS only chooses the clipped chroma maximum (240,
 * or 235 for MC_IDENTITY). V4L2 does not pass matrix_coefficients to the
 * decoder, so a non-identity matrix (1) is assumed.
 */
#define MTK_FG_PPS3_MC		(1 << 4)

struct mtk_vdec_fg {
	s32 luma[MTK_FG_LUMA_H][MTK_FG_LUMA_W];
	s32 cb[MTK_FG_CHROMA_H][MTK_FG_CHROMA_W];
	s32 cr[MTK_FG_CHROMA_H][MTK_FG_CHROMA_W];
	s16 luma16[MTK_FG_LUMA_H * MTK_FG_LUMA_W];
	s16 cb16[MTK_FG_CHROMA_H * MTK_FG_CHROMA_W];
	s16 cr16[MTK_FG_CHROMA_H * MTK_FG_CHROMA_W];
	u8 lut8[3][256];
	u32 lut[3 * 256];
	struct mtk_mdp3_fg fg;
};

/* The MDP_FG state for one @bd-bit 4:2:0 frame of @w x @h, or NULL for none. */
static const struct mtk_mdp3_fg *
mtk_vdec_fg_build(struct mtk_vdec_fg *st, const struct v4l2_ctrl_av1_film_grain *g,
		  u32 bd, u32 w, u32 h)
{
	bool csfl = g->flags & V4L2_AV1_FILM_GRAIN_FLAG_CHROMA_SCALING_FROM_LUMA;
	s32 ar_y[24], ar_cb[25], ar_cr[25];
	s32 shift = g->ar_coeff_shift_minus_6 + 6;
	/* grain_min / grain_max of 7.18.3.3 */
	s32 gmin = -(128 << (bd - 8)), gmax = (128 << (bd - 8)) - 1;
	u32 ncb, ncr, chroma_idx;
	int i;

	if (!(g->flags & V4L2_AV1_FILM_GRAIN_FLAG_APPLY_GRAIN))
		return NULL;

	for (i = 0; i < 25; i++) {
		if (i < 24)
			ar_y[i] = g->ar_coeffs_y_plus_128[i] - 128;
		ar_cb[i] = g->ar_coeffs_cb_plus_128[i] - 128;
		ar_cr[i] = g->ar_coeffs_cr_plus_128[i] - 128;
	}
	v4l2_av1_generate_luma_grain_block(&st->luma, bd, g->num_y_points,
					   g->grain_scale_shift, g->ar_coeff_lag,
					   &ar_y, shift, gmin, gmax, g->grain_seed);
	v4l2_av1_generate_chroma_grain_block(&st->luma, &st->cb, &st->cr, bd,
					     g->num_y_points, g->num_cb_points,
					     g->num_cr_points, g->grain_scale_shift,
					     g->ar_coeff_lag, &ar_cb, &ar_cr, shift,
					     gmin, gmax, csfl, g->grain_seed);
	for (i = 0; i < MTK_FG_LUMA_H * MTK_FG_LUMA_W; i++)
		st->luma16[i] = st->luma[i / MTK_FG_LUMA_W][i % MTK_FG_LUMA_W];
	for (i = 0; i < MTK_FG_CHROMA_H * MTK_FG_CHROMA_W; i++) {
		st->cb16[i] = st->cb[i / MTK_FG_CHROMA_W][i % MTK_FG_CHROMA_W];
		st->cr16[i] = st->cr[i / MTK_FG_CHROMA_W][i % MTK_FG_CHROMA_W];
	}

	v4l2_av1_init_scaling_function(g->point_y_value, g->point_y_scaling,
				       g->num_y_points, st->lut8[0]);
	if (csfl) {
		memcpy(st->lut8[1], st->lut8[0], 256);
		memcpy(st->lut8[2], st->lut8[0], 256);
	} else {
		v4l2_av1_init_scaling_function(g->point_cb_value, g->point_cb_scaling,
					       g->num_cb_points, st->lut8[1]);
		v4l2_av1_init_scaling_function(g->point_cr_value, g->point_cr_scaling,
					       g->num_cr_points, st->lut8[2]);
	}
	for (i = 0; i < 3 * 256; i++)
		st->lut[i] = st->lut8[i / 256][i % 256];

	memset(&st->fg, 0, sizeof(st->fg));
	st->fg.ctrl_0 = 0;		/* RELAY_MODE off: apply film grain */
	st->fg.pic_info[0] = MTK_FG_PIC0_420 | bd;
	st->fg.pic_info[1] = (h << 16) | w;
	st->fg.pps[0] = g->grain_seed |
		((g->flags & V4L2_AV1_FILM_GRAIN_FLAG_OVERLAP) ? MTK_FG_PPS0_OVERLAP : 0) |
		((g->flags & V4L2_AV1_FILM_GRAIN_FLAG_CLIP_TO_RESTRICTED_RANGE) ?
		 MTK_FG_PPS0_CLIP : 0);
	if (csfl) {
		/*
		 * Chroma scaled from luma: the engine's chroma index, (luma *
		 * (luma_mult - 128) + chroma * (mult - 128)) >> 6 + offset - 256,
		 * is the average luma itself with mult 128, luma_mult 192,
		 * offset 256 -- the spec's merged value for this case -- and the
		 * Cb/Cr scaling functions above are the luma one. The engine
		 * gates a plane's noise on its point count, so give it one.
		 */
		chroma_idx = (256 << 16) | (192 << 8) | 128;
		st->fg.pps[1] = chroma_idx;
		st->fg.pps[2] = chroma_idx;
		ncb = 1;
		ncr = 1;
	} else {
		st->fg.pps[1] = (g->cb_offset << 16) | (g->cb_luma_mult << 8) | g->cb_mult;
		st->fg.pps[2] = (g->cr_offset << 16) | (g->cr_luma_mult << 8) | g->cr_mult;
		ncb = g->num_cb_points;
		ncr = g->num_cr_points;
	}
	st->fg.pps[3] = (min_t(u32, ncr, 15) << 20) | (min_t(u32, ncb, 15) << 16) |
			(min_t(u32, g->num_y_points, 15) << 12) | MTK_FG_PPS3_MC |
			(g->grain_scaling_minus_8 & 0xf);
	st->fg.tbl[MTK_MDP3_FG_LUMA] = st->luma16;
	st->fg.tbl_size[MTK_MDP3_FG_LUMA] = sizeof(st->luma16);
	st->fg.tbl[MTK_MDP3_FG_CB] = st->cb16;
	st->fg.tbl_size[MTK_MDP3_FG_CB] = sizeof(st->cb16);
	st->fg.tbl[MTK_MDP3_FG_CR] = st->cr16;
	st->fg.tbl_size[MTK_MDP3_FG_CR] = sizeof(st->cr16);
	st->fg.tbl[MTK_MDP3_FG_LUT] = st->lut;
	st->fg.tbl_size[MTK_MDP3_FG_LUT] = sizeof(st->lut);
	return &st->fg;
}

static bool mtk_vdec_fg_debug;
module_param_named(av1_fg_debug, mtk_vdec_fg_debug, bool, 0644);
MODULE_PARM_DESC(av1_fg_debug, "log the AV1 film grain each linear capture takes");

/*
 * The film grain of the frame being returned, or NULL. The AV1 backend
 * points ctx->cap_fg at its copy of the frame's control, taken at LAT time:
 * the control handler's current value (and a request handler's control,
 * which is the same object) belongs to a later frame by now.
 */
static const struct mtk_mdp3_fg *mtk_vdec_fg_of(struct mtk_vcodec_dec_ctx *ctx,
						struct vb2_buffer *vb,
						u32 w, u32 h)
{
	const struct v4l2_ctrl_av1_film_grain *g = ctx->cap_fg;
	const struct mtk_mdp3_fg *fg = NULL;

	if (g && ctx->fg)
		fg = mtk_vdec_fg_build(ctx->fg, g, ctx->is_10bit_bitstream ? 10 : 8,
				       w, h);
	if (mtk_vdec_fg_debug)
		mtk_v4l2_vdec_err(ctx, "av1 fg: cap=%u ts=%llu flags=%#x seed=%u ny=%u -> %s",
				  vb->index, vb->timestamp, g ? g->flags : 0,
				  g ? g->grain_seed : 0, g ? g->num_y_points : 0,
				  fg ? "grain" : "none");
	return fg;
}

static struct mtk_video_dec_buf *to_dec_buf(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *v = container_of(vb, struct vb2_v4l2_buffer, vb2_buf);

	return container_of(v, struct mtk_video_dec_buf, m2m_buf.vb);
}

/*
 * The chips with this pass: the lat+core SoCs whose MDP3 this driver drives
 * (MT8195, MT8188). MT8196 has no MDP3 support, so no linear capture and no
 * AV1 film grain.
 */
bool mtk_vdec_linear_chip(struct mtk_vcodec_dec_dev *dev)
{
	return IS_REACHABLE(CONFIG_VIDEO_MEDIATEK_MDP3) &&
	       (dev->chip_name == MTK_VDEC_MT8195 ||
		dev->chip_name == MTK_VDEC_MT8188);
}

bool mtk_vdec_linear_allowed(struct mtk_vcodec_dec_ctx *ctx)
{
	const struct mtk_video_fmt *src = ctx->q_data[MTK_Q_DATA_SRC].fmt;

	/*
	 * Only the backends that resolve their references through
	 * mtk_vdec_cap_plane_addr(): AV1 and H.264.
	 */
	return mtk_vdec_linear_chip(ctx->dev) && src &&
	       (src->fourcc == V4L2_PIX_FMT_AV1_FRAME ||
		src->fourcc == V4L2_PIX_FMT_H264_SLICE);
}

/* A linear format this context can produce: P010 for 10-bit, NV12(M) for 8-bit. */
bool mtk_vdec_linear_fourcc_ok(struct mtk_vcodec_dec_ctx *ctx, u32 fourcc)
{
	return mtk_vdec_is_linear_fourcc(fourcc) && mtk_vdec_linear_allowed(ctx) &&
	       (fourcc == V4L2_PIX_FMT_P010) == ctx->is_10bit_bitstream;
}

/*
 * The capture queue's P010 geometry: two bytes a sample, Y then CbCr in one
 * plane. The decoder places a single-plane capture's CbCr at bytesperline x
 * coded height, so its MT2110T shadow fits in the same size.
 */
void mtk_vdec_linear_size_p010(struct mtk_vcodec_dec_ctx *ctx)
{
	struct mtk_q_data *q = &ctx->q_data[MTK_Q_DATA_DST];

	if (!q->fmt || q->fmt->fourcc != V4L2_PIX_FMT_P010)
		return;
	q->bytesperline[0] = ctx->picinfo.buf_w * 2;
	q->sizeimage[0] = q->bytesperline[0] * ctx->picinfo.buf_h * 3 / 2;
}

int mtk_vdec_linear_select(struct mtk_vcodec_dec_ctx *ctx, bool on)
{
	struct mdp_dev *mdp;

	ctx->cap_linear = false;
	if (!on)
		return 0;
	if (!ctx->fg) {
		ctx->fg = vzalloc(sizeof(struct mtk_vdec_fg));
		if (!ctx->fg)
			return -ENOMEM;
	}
	if (!ctx->mdp) {
		mdp = mtk_mdp3_attach(&ctx->dev->plat_dev->dev);
		if (IS_ERR(mdp))
			return PTR_ERR(mdp);
		ctx->mdp = mdp;
	}
	ctx->cap_linear = true;
	return 0;
}

void mtk_vdec_linear_release(struct mtk_vcodec_dec_ctx *ctx)
{
	if (ctx->mdp)
		mtk_mdp3_detach(ctx->mdp);
	ctx->mdp = NULL;
	vfree(ctx->fg);
	ctx->fg = NULL;
	ctx->cap_linear = false;
}

void mtk_vdec_linear_buf_cleanup(struct vb2_buffer *vb)
{
	struct mtk_vdec_shadow *s = &to_dec_buf(vb)->shadow;
	const struct vb2_mem_ops *ops = vb->vb2_queue->mem_ops;
	int i;

	for (i = 0; i < MTK_VDEC_SHADOW_PLANES; i++) {
		mtk_mdp3_unmap_dmabuf(s->src_map[i]);
		mtk_mdp3_unmap_dmabuf(s->dst_map[i]);
		if (s->cap_dbuf[i])
			dma_buf_put(s->cap_dbuf[i]);
		if (s->dbuf[i])
			dma_buf_put(s->dbuf[i]);
		if (s->priv[i])
			ops->put(s->priv[i]);
	}
	memset(s, 0, sizeof(*s));
}

int mtk_vdec_linear_buf_init(struct mtk_vcodec_dec_ctx *ctx, struct vb2_buffer *vb)
{
	struct mtk_vdec_shadow *s = &to_dec_buf(vb)->shadow;
	struct vb2_queue *q = vb->vb2_queue;
	const struct vb2_mem_ops *ops = q->mem_ops;
	int i, ret;

	if (!ctx->cap_linear || V4L2_TYPE_IS_OUTPUT(q->type))
		return 0;
	if (!vb->num_planes || vb->num_planes > MTK_VDEC_SHADOW_PLANES)
		return -EINVAL;

	/* One shadow per client plane: a contiguous NV12 client gets one
	 * contiguous MM21 shadow (Y, then CbCr at the luma size), which is how
	 * the decoder lays out a single-plane capture. */
	s->n = vb->num_planes;
	for (i = 0; i < s->n; i++) {
		struct device *dev = q->alloc_devs[i] ?: q->dev;
		unsigned long size = PAGE_ALIGN(ctx->q_data[MTK_Q_DATA_DST].sizeimage[i]);
		void *priv;

		priv = ops->alloc(vb, dev, size);
		if (IS_ERR_OR_NULL(priv)) {
			ret = priv ? PTR_ERR(priv) : -ENOMEM;
			goto err;
		}
		s->priv[i] = priv;
		s->dma[i] = *(dma_addr_t *)ops->cookie(vb, priv);
		s->dbuf[i] = ops->get_dmabuf(vb, priv, O_RDWR);
		if (IS_ERR_OR_NULL(s->dbuf[i])) {
			ret = s->dbuf[i] ? PTR_ERR(s->dbuf[i]) : -ENOMEM;
			s->dbuf[i] = NULL;
			goto err;
		}
		if (q->memory == VB2_MEMORY_MMAP) {
			s->cap_dbuf[i] = ops->get_dmabuf(vb, vb->planes[i].mem_priv,
							 O_RDWR);
			if (IS_ERR_OR_NULL(s->cap_dbuf[i])) {
				ret = s->cap_dbuf[i] ? PTR_ERR(s->cap_dbuf[i]) : -ENOMEM;
				s->cap_dbuf[i] = NULL;
				goto err;
			}
		}
		/*
		 * Map both for MDP3 now rather than per conversion. A DMABUF
		 * client plane is attached when vb2 calls buf_init, and a new
		 * dma-buf on it goes through buf_cleanup + buf_init again.
		 */
		s->src_map[i] = mtk_mdp3_map_dmabuf(ctx->mdp, s->dbuf[i]);
		if (IS_ERR(s->src_map[i])) {
			ret = PTR_ERR(s->src_map[i]);
			s->src_map[i] = NULL;
			goto err;
		}
		s->dst_map[i] = mtk_mdp3_map_dmabuf(ctx->mdp,
						    s->cap_dbuf[i] ?: vb->planes[i].dbuf);
		if (IS_ERR(s->dst_map[i])) {
			ret = PTR_ERR(s->dst_map[i]);
			s->dst_map[i] = NULL;
			goto err;
		}
	}
	return 0;
err:
	mtk_v4l2_vdec_err(ctx, "linear capture: shadow %d alloc failed %d", i, ret);
	mtk_vdec_linear_buf_cleanup(vb);
	return ret;
}

dma_addr_t mtk_vdec_cap_plane_addr(struct vb2_buffer *vb, unsigned int plane)
{
	struct mtk_vdec_shadow *s = &to_dec_buf(vb)->shadow;

	if (plane < s->n && s->priv[plane])
		return s->dma[plane];
	return vb2_dma_contig_plane_dma_addr(vb, plane);
}

void *mtk_vdec_cap_plane_uncached_vaddr(struct vb2_buffer *vb, unsigned int plane)
{
	struct mtk_vdec_shadow *s = &to_dec_buf(vb)->shadow;
	struct vb2_queue *q = vb->vb2_queue;

	/* a coherent dma-contig buffer is mapped uncached on this device */
	if (q->non_coherent_mem)
		return NULL;
	if (plane < s->n && s->priv[plane])
		return q->mem_ops->vaddr(vb, s->priv[plane]);
	if (vb->memory != V4L2_MEMORY_MMAP)
		return NULL;
	return vb2_plane_vaddr(vb, plane);
}

/*
 * Monochrome (4:0:0) chroma fill for the LAT/core decoders (AV1 mono_chrome,
 * H.264 chroma_format_idc 0).
 *
 * A monochrome stream codes no chroma, and the decoder writes only the luma
 * plane: the capture buffer's chroma keeps whatever it held -- 0 on MT8195,
 * with luma bit-exact, so the picture is green. A 4:0:0 frame is presented
 * with chroma 1 << (BitDepth - 1): 128, or 512 for 10 bits (AV1 7.18.2).
 *
 * The caller names the block chroma plane the hardware writes. In MM21 the
 * value is 0x80 throughout; in MT2110T / MT2110R every 80-byte 16x4
 * partition holds 16 bytes of low bits, then 64 bytes of high bits, so 512 is
 * 0x00 x 16 then 0x80 x 64 (the low bits are 0 in either low-bit layout). A
 * constant is invariant under the tiling and the CbCr interleave. For linear
 * capture the plane is the shadow, which MDP3 then converts.
 *
 * Called after core decode-done, before the frame goes to the MDP3 pass or
 * the client. Only an uncached plane is written
 * (mtk_vdec_cap_plane_uncached_vaddr); any other is counted in
 * mono_chroma_skip and left as decoded.
 */
static int mono_chroma_fill = 1;
module_param(mono_chroma_fill, int, 0644);
MODULE_PARM_DESC(mono_chroma_fill,
		 "4:0:0 (AV1 mono_chrome, H.264 chroma_format_idc 0): fill the capture chroma with neutral chroma after decode (default 1)");

static int mono_chroma_done;
module_param(mono_chroma_done, int, 0444);
MODULE_PARM_DESC(mono_chroma_done, "4:0:0 frames whose chroma plane was filled");

static int mono_chroma_skip;
module_param(mono_chroma_skip, int, 0444);
MODULE_PARM_DESC(mono_chroma_skip,
		 "4:0:0 frames not filled (cached or imported plane, or no room)");

void mtk_vdec_mono_chroma_fill(struct mtk_vcodec_dec_ctx *ctx, unsigned int bitdepth,
			       size_t single_off, size_t len)
{
	struct mtk_q_data *q = &ctx->q_data[MTK_Q_DATA_DST];
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	bool b10 = bitdepth == 10;
	unsigned int plane = 1;
	size_t off = 0, i;
	u8 *c;

	if (!mono_chroma_fill)
		return;
	if (q->fmt->num_planes == 1) {
		plane = 0;
		off = single_off;
	}
	c = dst ? mtk_vdec_cap_plane_uncached_vaddr(&dst->vb2_buf, plane) : NULL;
	if (!c || off + len > q->sizeimage[plane] || (b10 && len % 80)) {
		mono_chroma_skip++;
		return;
	}
	c += off;
	if (!b10) {
		memset(c, 0x80, len);
	} else {
		for (i = 0; i < len; i += 80) {
			memset(c + i, 0x00, 16);
			memset(c + i + 16, 0x80, 64);
		}
	}
	mono_chroma_done++;
}

bool mtk_vdec_is_linear_fourcc(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_NV12 || fourcc == V4L2_PIX_FMT_NV12M ||
	       fourcc == V4L2_PIX_FMT_P010;
}

static void mtk_vdec_linear_pix(struct mtk_vcodec_dec_ctx *ctx,
				struct v4l2_pix_format_mplane *pix, u32 fourcc)
{
	struct mtk_q_data *q = &ctx->q_data[MTK_Q_DATA_DST];
	u32 bpl = q->bytesperline[0], ysize;

	/* a shadow's pitch is its block format's, whatever the client's is */
	if (fourcc == V4L2_PIX_FMT_MT2110T)
		bpl = q->coded_width * 5 / 4;
	else if (fourcc == V4L2_PIX_FMT_MM21)
		bpl = q->coded_width;
	ysize = bpl * q->coded_height;

	memset(pix, 0, sizeof(*pix));
	pix->pixelformat = fourcc;
	pix->width = q->coded_width;
	pix->height = q->coded_height;
	pix->colorspace = ctx->colorspace;
	pix->ycbcr_enc = ctx->ycbcr_enc;
	pix->quantization = ctx->quantization;
	pix->xfer_func = ctx->xfer_func;
	if (fourcc == V4L2_PIX_FMT_NV12 || fourcc == V4L2_PIX_FMT_P010) {
		pix->num_planes = 1;
		pix->plane_fmt[0].bytesperline = bpl;
		pix->plane_fmt[0].sizeimage = ysize + ysize / 2;
	} else {	/* MM21 / MT2110T / NV12M: two planes */
		pix->num_planes = 2;
		pix->plane_fmt[0].bytesperline = bpl;
		pix->plane_fmt[0].sizeimage = ysize;
		pix->plane_fmt[1].bytesperline = bpl;
		pix->plane_fmt[1].sizeimage = ysize / 2;
	}
}

/*
 * An AV1 frame smaller than the CAPTURE format (a mid-stream size decrease the
 * client did not answer with a new format, as ffmpeg's VA-API path does not)
 * is written by the decoder at its own 64-aligned size, with the block pitch of
 * the sequence's maximum frame width (the firmware picks the pitch, and a
 * frame below that maximum keeps it), and its CbCr stays where the buffer's
 * is. Read it at that size and pitch, and
 * write it top-left in the client buffer with the CbCr at the buffer's own
 * offset, as a two-plane frame over the one buffer. A single-plane P010 client
 * has no two-plane twin here, so it keeps the format's size.
 *
 * The job is the full pitch wide, not the frame: the MDP3 kernel-direct detile
 * takes a block source only when its stride is its own width's (a narrower
 * frame at a wider pitch falls to the SCP config path, whose INIT no longer
 * answers on MT8195), and the columns past the frame land outside the image
 * the client reads.
 */
static int mtk_vdec_linear_frame_size(struct mtk_vcodec_dec_ctx *ctx,
				      struct mtk_mdp3_frame *src,
				      struct mtk_mdp3_frame *dst)
{
	struct mtk_q_data *q = &ctx->q_data[MTK_Q_DATA_DST];
	u32 fw = ALIGN(ctx->cap_w, VCODEC_DEC_ALIGNED_64);
	u32 fh = ALIGN(ctx->cap_h, VCODEC_DEC_ALIGNED_64);
	u32 pw = ALIGN(max(ctx->cap_w, ctx->cap_max_w), VCODEC_DEC_ALIGNED_64);
	u32 sbpl, dbpl = q->bytesperline[0];

	if (!ctx->cap_w || !ctx->cap_h ||
	    (fw >= q->coded_width && fh >= q->coded_height))
		return 0;
	fw = min(fw, q->coded_width);
	fh = min(fh, q->coded_height);
	pw = min(pw, q->coded_width);
	if (dst->fmt.pixelformat == V4L2_PIX_FMT_P010)
		return 0;

	fw = pw;
	sbpl = src->fmt.pixelformat == V4L2_PIX_FMT_MT2110T ? pw * 5 / 4 : pw;
	src->fmt.width = fw;
	src->fmt.height = fh;
	src->fmt.plane_fmt[0].bytesperline = sbpl;
	src->fmt.plane_fmt[0].sizeimage = sbpl * fh;
	src->fmt.plane_fmt[1].bytesperline = sbpl;
	src->fmt.plane_fmt[1].sizeimage = sbpl * fh / 2;

	dst->fmt.width = fw;
	dst->fmt.height = fh;
	if (dst->fmt.num_planes == 1) {
		dst->fmt.pixelformat = V4L2_PIX_FMT_NV12M;
		dst->fmt.num_planes = 2;
		dst->dbuf[1] = dst->dbuf[0];
		dst->map[1] = dst->map[0];
		dst->offset[1] = dst->offset[0] + dbpl * q->coded_height;
	}
	dst->fmt.plane_fmt[0].bytesperline = dbpl;
	dst->fmt.plane_fmt[0].sizeimage = dbpl * fh;
	dst->fmt.plane_fmt[1].bytesperline = dbpl;
	dst->fmt.plane_fmt[1].sizeimage = dbpl * fh / 2;

	if (mtk_mdp3_try_fmt(ctx->mdp, &src->fmt, false) ||
	    mtk_mdp3_try_fmt(ctx->mdp, &dst->fmt, true))
		return -EINVAL;
	return 0;
}

struct mtk_vdec_linear_job {
	struct mtk_vcodec_dec_ctx *ctx;
	struct vb2_v4l2_buffer *dst;
	struct media_request *req;
};

/* The MDP3 pass is done (from the MDP3 completion work): return the frame. */
static void mtk_vdec_linear_done(void *priv, int ret)
{
	struct mtk_vdec_linear_job *job = priv;
	struct mtk_vcodec_dec_ctx *ctx = job->ctx;

	if (ret)
		mtk_v4l2_vdec_err(ctx, "linear capture: MDP3 pass failed %d", ret);
	/* 7.4: the buffer, then the frame's hold on its request (refcount) */
	mtk_vdec_stateless_cap_finish(ctx, job->dst, job->req, ret != 0);
	if (job->req)
		media_request_put(job->req);
	kfree(job);
	if (atomic_dec_and_test(&ctx->linear_inflight))
		wake_up(&ctx->linear_wq);
}

void mtk_vdec_linear_drain(struct mtk_vcodec_dec_ctx *ctx)
{
	wait_event(ctx->linear_wq, !atomic_read(&ctx->linear_inflight));
}

/* Shadow -> client buffer: the whole coded frame, so crop/compose stay the MM21 ones. */
int mtk_vdec_linear_convert(struct mtk_vcodec_dec_ctx *ctx, struct vb2_v4l2_buffer *vdst,
			    struct media_request *req)
{
	struct vb2_buffer *vb = &vdst->vb2_buf;
	struct mtk_vdec_shadow *s = &to_dec_buf(vb)->shadow;
	struct mtk_mdp3_frame src = {}, dst = {};
	struct mtk_vdec_linear_job *job;
	struct v4l2_rect crop;
	int i, ret;

	if (!ctx->mdp || !s->priv[0])
		return -EINVAL;

	mtk_vdec_linear_pix(ctx, &src.fmt, ctx->is_10bit_bitstream ?
			    V4L2_PIX_FMT_MT2110T : V4L2_PIX_FMT_MM21);
	mtk_vdec_linear_pix(ctx, &dst.fmt, ctx->q_data[MTK_Q_DATA_DST].fmt->fourcc);
	if (dst.fmt.num_planes != s->n)
		return -EINVAL;
	ret = mtk_mdp3_try_fmt(ctx->mdp, &src.fmt, false);
	if (!ret)
		ret = mtk_mdp3_try_fmt(ctx->mdp, &dst.fmt, true);
	if (ret)
		return ret;
	/* Block source: two planes; a single shadow carries CbCr where the
	 * decoder put it, at the client's bytesperline x coded height. */
	for (i = 0; i < 2; i++) {
		src.dbuf[i] = s->dbuf[min_t(int, i, s->n - 1)];
		src.map[i] = s->src_map[min_t(int, i, s->n - 1)];
		src.offset[i] = (s->n == 1 && i == 1) ?
			ctx->q_data[MTK_Q_DATA_DST].bytesperline[0] *
			ctx->q_data[MTK_Q_DATA_DST].coded_height : 0;
	}
	for (i = 0; i < s->n; i++) {
		dst.dbuf[i] = s->cap_dbuf[i] ?: vb->planes[i].dbuf;
		dst.map[i] = s->dst_map[i];
		if (!dst.dbuf[i])
			return -EINVAL;
	}
	ret = mtk_vdec_linear_frame_size(ctx, &src, &dst);
	if (ret)
		return ret;
	crop = (struct v4l2_rect){ 0, 0, src.fmt.width, src.fmt.height };

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job)
		return -ENOMEM;
	job->ctx = ctx;
	job->dst = vdst;
	job->req = req;
	if (req)
		media_request_get(req);
	atomic_inc(&ctx->linear_inflight);
	/* the grain tables are copied into the job before this returns */
	ret = mtk_mdp3_convert_async(ctx->mdp, &src, &crop, &dst,
				     mtk_vdec_fg_of(ctx, vb, crop.width, crop.height),
				     mtk_vdec_linear_done, job);
	if (ret) {
		mtk_v4l2_vdec_err(ctx, "linear capture: MDP3 convert %ux%u failed %d",
				  crop.width, crop.height, ret);
		if (req)
			media_request_put(req);
		kfree(job);
		if (atomic_dec_and_test(&ctx->linear_inflight))
			wake_up(&ctx->linear_wq);
	}
	return ret;
}
