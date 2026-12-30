// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip VEPU580 (RKVENC) hardware backend
 *
 * The power, clock, reset and error recovery sequences follow the Rockchip
 * BSP mpp_rkvenc2 driver as found in its out-of-tree port.
 *
 * The register meanings and the default tuning values below were derived
 * from the Rockchip MPP user space library (hal_h264e_vepu580.c,
 * vepu5xx_common.c, hal_h264e_vepu580_tune.c, hal_h265e_vepu580.c), which
 * is the only documentation of this block. The values are expressed as named fields
 * or as formulas instead of register dumps.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>

#include "rkvenc.h"

unsigned int rkvenc_row_rc_qp_range = 2;
module_param_named(row_rc_qp_range, rkvenc_row_rc_qp_range, uint, 0644);
MODULE_PARM_DESC(row_rc_qp_range,
		 "CBR: maximum per-row QP change by the hardware rate control (0 = frame-level rate control only)");

int rkvenc_alloc_aux(struct rkvenc_dev *rkvenc, struct rkvenc_aux_buf *buf,
		     size_t size, bool kernel_mapping)
{
	struct device *dev = rkvenc->main_core->dev;

	buf->attrs = kernel_mapping ? 0 : DMA_ATTR_NO_KERNEL_MAPPING;
	buf->size = size;
	buf->cpu = dma_alloc_attrs(dev, size, &buf->dma, GFP_KERNEL, buf->attrs);
	if (!buf->cpu)
		return -ENOMEM;

	return 0;
}

void rkvenc_free_aux(struct rkvenc_dev *rkvenc, struct rkvenc_aux_buf *buf)
{
	if (!buf->cpu)
		return;

	dma_free_attrs(rkvenc->main_core->dev, buf->size, buf->cpu, buf->dma,
		       buf->attrs);
	buf->cpu = NULL;
}

dma_addr_t rkvenc_dst_addr(struct rkvenc_run *run)
{
	return vb2_dma_contig_plane_dma_addr(&run->dst->vb2_buf, 0);
}

size_t rkvenc_dst_size(struct rkvenc_run *run)
{
	return vb2_plane_size(&run->dst->vb2_buf, 0);
}

/* Addresses and strides of the planes of the source picture. */
void rkvenc_src_planes(struct rkvenc_ctx *ctx, struct rkvenc_run *run,
		       struct rkvenc_planes *planes)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->src_fmt.fmt.pix_mp;
	const struct v4l2_format_info *info = v4l2_format_info(pix->pixelformat);
	struct vb2_buffer *vb = &run->src->vb2_buf;
	unsigned int ystride = pix->plane_fmt[0].bytesperline;
	unsigned int cstride = 0;
	dma_addr_t *addr = planes->addr;
	unsigned int i;

	memset(planes, 0, sizeof(*planes));

	for (i = 0; i < pix->num_planes; i++)
		addr[i] = vb2_dma_contig_plane_dma_addr(vb, i);

	if (info->comp_planes > 1) {
		if (pix->num_planes > 1)
			cstride = pix->plane_fmt[1].bytesperline;
		else if (info->comp_planes == 2)
			cstride = ystride * info->bpp[1] / info->hdiv;
		else
			cstride = ystride / info->hdiv;
	}

	if (pix->num_planes == 1 && info->comp_planes > 1) {
		addr[1] = addr[0] + ystride * pix->height;
		if (info->comp_planes > 2)
			addr[2] = addr[1] + cstride * pix->height / info->vdiv;
	}

	planes->ystride = ystride;
	planes->cstride = cstride;
}

static void vepu580_setup_ctl(struct rkvenc_core *core)
{
	/*
	 * Bitstream writes are byte swapped within 64 bits (bsw_bus_edin = 7);
	 * every other port uses the natural order.
	 */
	rkvenc_set(core, VEPU580_DTRNS_MAP,
		   FIELD_PREP(VEPU580_DTRNS_MAP_BSW_BUS_EDIN, 7) |
		   VEPU580_DTRNS_MAP_AFBC_BSIZE);
	rkvenc_set(core, VEPU580_DTRNS_CFG, VEPU580_DTRNS_CFG_DSPR_OTSD);
	rkvenc_set(core, VEPU580_FUNC_EN,
		   VEPU580_FUNC_EN_CKE | VEPU580_FUNC_EN_RESETN_HW_EN |
		   VEPU580_FUNC_EN_ENC_DONE_TMVP_EN);
}

static void vepu580_setup_src(struct rkvenc_ctx *ctx, struct rkvenc_core *core,
			      struct rkvenc_run *run)
{
	const struct rkvenc_raw_fmt *fmt = ctx->raw_fmt;
	unsigned int width = ctx->coded_fmt.fmt.pix_mp.width;
	unsigned int height = ctx->coded_fmt.fmt.pix_mp.height;
	unsigned int align = ctx->coded_fmt_desc->size_align;
	struct rkvenc_planes src;

	rkvenc_set(core, VEPU580_ENC_RSL,
		   FIELD_PREP(VEPU580_ENC_RSL_PIC_WD8_M1, ALIGN(width, align) / 8 - 1) |
		   FIELD_PREP(VEPU580_ENC_RSL_PIC_HD8_M1, ALIGN(height, align) / 8 - 1));
	rkvenc_set(core, VEPU580_SRC_FILL,
		   FIELD_PREP(VEPU580_SRC_FILL_PIC_WFILL, ALIGN(width, align) - width) |
		   FIELD_PREP(VEPU580_SRC_FILL_PIC_HFILL, ALIGN(height, align) - height));

	/* MPP sets src_range for every YUV input; out_fmt selects 4:2:0. */
	rkvenc_set(core, VEPU580_SRC_FMT,
		   FIELD_PREP(VEPU580_SRC_FMT_SRC_CFMT, fmt->hw_fmt) |
		   (fmt->rbuv_swap ? VEPU580_SRC_FMT_RBUV_SWAP : 0) |
		   VEPU580_SRC_FMT_SRC_RANGE | VEPU580_SRC_FMT_OUT_FMT);

	/* BT.601 limited range RGB to YUV, unused for YUV input. */
	rkvenc_set(core, VEPU580_SRC_UDFY,
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_R, 66) |
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_G, 129) |
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_B, 25));
	rkvenc_set(core, VEPU580_SRC_UDFU,
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_R, -38 & 0x1ff) |
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_G, -74 & 0x1ff) |
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_B, 112));
	rkvenc_set(core, VEPU580_SRC_UDFV,
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_R, 112) |
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_G, -94 & 0x1ff) |
		   FIELD_PREP(VEPU580_SRC_UDF_WGT_B, -18 & 0x1ff));
	rkvenc_set(core, VEPU580_SRC_UDFO,
		   FIELD_PREP(VEPU580_SRC_UDFO_OFST_Y, 16) |
		   FIELD_PREP(VEPU580_SRC_UDFO_OFST_U, 128) |
		   FIELD_PREP(VEPU580_SRC_UDFO_OFST_V, 128));

	rkvenc_src_planes(ctx, run, &src);
	rkvenc_set(core, VEPU580_ADR_SRC0, src.addr[0]);
	rkvenc_set(core, VEPU580_ADR_SRC1, src.addr[1]);
	rkvenc_set(core, VEPU580_ADR_SRC2, src.addr[2]);
	rkvenc_set(core, VEPU580_SRC_STRD0,
		   FIELD_PREP(VEPU580_SRC_STRD0_STRD, src.ystride));
	rkvenc_set(core, VEPU580_SRC_STRD1,
		   FIELD_PREP(VEPU580_SRC_STRD1_STRD, src.cstride));
	rkvenc_set(core, VEPU580_PIC_OFST, 0);
	rkvenc_set(core, VEPU580_SRC_PROC, 0);
}

static void vepu580_setup_bitstream(struct rkvenc_core *core,
				    struct rkvenc_run *run)
{
	dma_addr_t base = rkvenc_dst_addr(run);
	size_t size = rkvenc_dst_size(run);

	/*
	 * The bitstream buffer is a ring: bottom/top are its bounds (top is the
	 * address of the last byte), bsbr the read pointer and bsbs the write
	 * start. Software headers occupy the first hdr_bytes bytes.
	 */
	rkvenc_set(core, VEPU580_BSBB_ADDR, base);
	rkvenc_set(core, VEPU580_BSBT_ADDR, base + size - 1);
	rkvenc_set(core, VEPU580_BSBR_ADDR, base);
	rkvenc_set(core, VEPU580_ADR_BSBS, base + run->hdr_bytes);
}

/*
 * Clear the shadow registers and program everything that is not codec
 * specific: control class, source picture, bitstream buffer and slices.
 */
static void vepu580_setup_common(struct rkvenc_ctx *ctx, struct rkvenc_core *core,
				 struct rkvenc_run *run)
{
	memset(core->shadow, 0, VEPU580_SHADOW_SIZE);

	vepu580_setup_ctl(core);
	vepu580_setup_src(ctx, core, run);
	vepu580_setup_bitstream(core, run);

	/* Single slice, deblocking across slice boundaries allowed. */
	rkvenc_set(core, VEPU580_SLI_SPLT, 0);
	rkvenc_set(core, VEPU580_SLI_CFG, VEPU580_SLI_CFG_SLI_CRS_EN);

	/* The external line buffer: top is the exclusive end, 0 when unused. */
	if (ctx->line_buf.cpu) {
		rkvenc_set(core, VEPU580_EBUFT_ADDR,
			   ctx->line_buf.dma + ctx->line_buf.size);
		rkvenc_set(core, VEPU580_EBUFB_ADDR, ctx->line_buf.dma);
	} else {
		rkvenc_set(core, VEPU580_EBUFT_ADDR, 0);
		rkvenc_set(core, VEPU580_EBUFB_ADDR, 0);
	}
}

/*
 * The internal line buffers cover pictures up to 4096 pixels wide. Wider
 * pictures need an external one of 480 bytes per 64-pixel column. Its
 * address registers hold bits 31:8 only, hence the 256-byte rounding (the
 * DMA allocation itself is page aligned). The content does not outlive a
 * picture, and a context runs one picture at a time, so one buffer per
 * context is enough.
 */
static int vepu580_alloc_line_buf(struct rkvenc_ctx *ctx)
{
	unsigned int width = ALIGN(ctx->coded_fmt.fmt.pix_mp.width,
				   ctx->coded_fmt_desc->size_align);

	if (!ctx->coded_fmt_desc->ext_line_buf ||
	    width <= VEPU580_LINE_BUF_MAX_WIDTH)
		return 0;

	return rkvenc_alloc_aux(ctx->dev, &ctx->line_buf,
				ALIGN(DIV_ROUND_UP(width, 64) * 480, 256),
				false);
}

static void vepu580_free_line_buf(struct rkvenc_ctx *ctx)
{
	rkvenc_free_aux(ctx->dev, &ctx->line_buf);
}

/*
 * Size the coarse integer motion estimation (CIME) cache for a search
 * window of +-4*srch_h by +-4*srch_v pixels and a zero global MV.
 */
static void vepu580_setup_cime_cache(struct rkvenc_core *core,
				     unsigned int width_mbs,
				     unsigned int srch_h, unsigned int srch_v)
{
	const unsigned int cache_max = 2464;
	unsigned int s = 4 * srch_h, h = 4 * srch_v;
	unsigned int cols = ALIGN(width_mbs * 16, 64) / 64;
	unsigned int rx = (16 - s % 16) % 16;
	unsigned int ry = (4 - h % 4) % 4;
	unsigned int cur_w, rows0, rama_h, ramb_h;

	cur_w = min(DIV_ROUND_UP(rx + 2 * s, 16) + 1, cols);
	rows0 = DIV_ROUND_UP(ry + 2 * h, 4) + 1;

	rama_h = 1;
	ramb_h = rows0;
	while (rama_h < rows0 &&
	       cache_max > (rama_h - 1) * cols * 4 + ramb_h * 4 * cur_w) {
		rama_h++;
		ramb_h = ramb_h > 2 ? ramb_h - 1 : 1;
	}

	if (rows0 == 1) {
		rama_h++;
		ramb_h = 0;
	}

	if (cache_max < (rama_h - 1) * cols * 4 + ramb_h * 4 * cur_w)
		rama_h--;

	rkvenc_set(core, VEPU580_ME_CACH,
		   FIELD_PREP(VEPU580_ME_CACH_CME_RAMA_MAX,
			      (rama_h - 1) * cols + cur_w) |
		   FIELD_PREP(VEPU580_ME_CACH_CME_RAMA_H, rama_h) |
		   FIELD_PREP(VEPU580_ME_CACH_CME_LINEBUF_W, cols));
}

static void vepu580_setup_me(struct rkvenc_core *core, unsigned int width_mbs,
			     unsigned int height_mbs, unsigned int level_idc,
			     bool intra)
{
	unsigned int srch_h, srch_v;
	unsigned int mv_limit;

	rkvenc_h264_search_range(width_mbs, height_mbs, level_idc,
				 &srch_h, &srch_v);

	rkvenc_set(core, VEPU580_ME_RNGE,
		   FIELD_PREP(VEPU580_ME_RNGE_CME_SRCH_H, srch_h) |
		   FIELD_PREP(VEPU580_ME_RNGE_CME_SRCH_V, srch_v) |
		   FIELD_PREP(VEPU580_ME_RNGE_RME_SRCH_H, 7) |
		   FIELD_PREP(VEPU580_ME_RNGE_RME_SRCH_V, 5));

	if (level_idc > 20)
		mv_limit = 2;
	else if (level_idc >= 11)
		mv_limit = 1;
	else
		mv_limit = 0;

	rkvenc_set(core, VEPU580_ME_CFG,
		   FIELD_PREP(VEPU580_ME_CFG_PMV_MDST_H, intra ? 0 : 5) |
		   FIELD_PREP(VEPU580_ME_CFG_PMV_MDST_V, intra ? 0 : 5) |
		   FIELD_PREP(VEPU580_ME_CFG_MV_LIMIT, mv_limit) |
		   FIELD_PREP(VEPU580_ME_CFG_PMV_NUM, 2));

	vepu580_setup_cime_cache(core, width_mbs, srch_h, srch_v);
}

/*
 * H.264 RDO lambda per QP, growing by 2^(1/3) per QP step. The hardware
 * table is indexed by QP 0..51 and starts at entry 6 of this list.
 */
const u32 vepu580_h264_lambda[58] = {
	3, 5, 6, 7, 9, 11, 14, 18, 22, 28, 36, 45, 57, 72, 91, 115, 145, 182,
	230, 290, 365, 460, 580, 731, 921, 1161, 1462, 1843, 2322, 2925, 3686,
	4644, 5851, 7372, 9289, 11703, 14745, 18578, 23407, 29491, 37156,
	46814, 58982, 74313, 93628, 117964, 148626, 187257, 235929, 297252,
	374514, 471859, 594505, 749029, 943718, 1189010, 1498059, 1887436,
};

/*
 * Chroma distortion weights (about 16 * 2^(k/3), saturated to 18 bits),
 * packed three per two registers. Intra frames start at entry 0, inter
 * frames at entry 6.
 */
static const u32 vepu580_chroma_klut[45] = {
	16, 20, 25, 32, 40, 50, 64, 80, 101, 128, 161, 203, 256, 322, 406,
	512, 645, 812, 1024, 1290, 1625, 2048, 2580, 3250, 4096, 5160, 6501,
	8192, 10321, 13003, 16384, 20642, 26007, 32768, 41285, 52015, 65535,
	82570, 104030, 131070, 165141, 208896, 262143, 262143, 0,
};

/* Texture adaptive QP: MADI thresholds and QP steps. */
static const u8 vepu580_aq_tthd[16] = {
	0, 0, 0, 0, 3, 3, 5, 5, 8, 8, 8, 15, 15, 20, 25, 35,
};

static const s8 vepu580_aq_step_i[16] = {
	-8, -7, -6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 6, 8,
};

static const s8 vepu580_aq_step_p[16] = {
	-8, -7, -6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 7, 8,
};

static u32 pack4(u32 a, u32 b, u32 c, u32 d)
{
	return (a & 0xff) | (b & 0xff) << 8 | (c & 0xff) << 16 |
	       (d & 0xff) << 24;
}

static u32 pack2x12(u32 lo, u32 hi)
{
	return (lo & 0xfff) | (hi & 0xfff) << 16;
}

/* Fill the 24 weight registers from @reg with the list from entry @first. */
void rkvenc_set_klut(struct rkvenc_core *core, u32 reg, unsigned int first)
{
	const u32 *w = &vepu580_chroma_klut[first];
	unsigned int i;

	for (i = 0; i < VEPU580_KLUT_WGT_NUM; i += 2) {
		const u32 *t = &w[i / 2 * 3];

		rkvenc_set(core, reg + 4 * i,
			   (t[0] & 0x3ffff) | (t[1] & 0x1ff) << 23);
		rkvenc_set(core, reg + 4 * i + 4,
			   (t[1] >> 9) | t[2] << 14);
	}
}

static void vepu580_setup_klut(struct rkvenc_core *core, bool intra)
{
	rkvenc_set(core, VEPU580_KLUT_OFST, intra ? 0 : 3);
	rkvenc_set_klut(core, VEPU580_KLUT_WGT(0), intra ? 0 : 6);
}

static void vepu580_setup_h264_tuning(struct rkvenc_dev *rkvenc,
				      struct rkvenc_core *core, bool intra)
{
	const s8 *aq_step = intra ? vepu580_aq_step_i : vepu580_aq_step_p;
	unsigned int i;

	/*
	 * MPP has two H.264 tuning sets and picks one per picture from a
	 * motion detector: one for still scenes (surveillance cameras), which
	 * biases the mode decision towards intra and skip blocks against
	 * flicker, and a neutral one for moving content. The neutral one is
	 * used for every picture: at the same QP it needs 7-11% fewer bits
	 * for the same PSNR on moving clips. With it the intra prediction
	 * cost thresholds are 0 and the chroma weights start at entry 0.
	 */
	rkvenc_set(core, VEPU580_IPRD_CSTS, 0);

	vepu580_setup_klut(core, true);

	rkvenc_set(core, VEPU580_MADI_CFG, FIELD_PREP(VEPU580_MADI_CFG_MADI_THD, 25));
	rkvenc_set(core, VEPU580_MD_SAD_THD, pack4(4, 9, 15, 0));
	rkvenc_set(core, VEPU580_MADI_THD, pack4(4, 9, 15, 0));

	for (i = 0; i < 4; i++) {
		rkvenc_set(core, VEPU580_AQ_TTHD(i),
			   pack4(vepu580_aq_tthd[4 * i], vepu580_aq_tthd[4 * i + 1],
				 vepu580_aq_tthd[4 * i + 2], vepu580_aq_tthd[4 * i + 3]));
		rkvenc_set(core, VEPU580_AQ_STEP(i),
			   pack4(aq_step[4 * i] & 0x3f, aq_step[4 * i + 1] & 0x3f,
				 aq_step[4 * i + 2] & 0x3f, aq_step[4 * i + 3] & 0x3f));
	}

	/* Intra cost thresholds (1, 4, 9, 36) and weights */
	rkvenc_set(core, VEPU580_LVL32_INTRA_CST_THD0, pack2x12(1, 4));
	rkvenc_set(core, VEPU580_LVL32_INTRA_CST_THD1, pack2x12(9, 36));
	rkvenc_set(core, VEPU580_LVL16_INTRA_CST_THD0, pack2x12(1, 4));
	rkvenc_set(core, VEPU580_LVL16_INTRA_CST_THD1, pack2x12(9, 36));
	rkvenc_set(core, VEPU580_LVL8_INTRA_CST_THD0, pack2x12(1, 4));
	rkvenc_set(core, VEPU580_LVL8_INTRA_CST_THD1, pack2x12(9, 36));
	rkvenc_set(core, VEPU580_LVL16_INTRA_UL_CST_THD, 2501);
	rkvenc_set(core, VEPU580_LVL32_INTRA_CST_WGT0, pack4(48, 60, 40, 48));
	rkvenc_set(core, VEPU580_LVL32_INTRA_CST_WGT1, pack4(48, 60, 40, 48));
	rkvenc_set(core, VEPU580_LVL16_INTRA_CST_WGT0, pack4(48, 60, 40, 48));
	rkvenc_set(core, VEPU580_LVL16_INTRA_CST_WGT1, pack4(36, 42, 28, 32));

	/* Quantisation dead zone: 683/1024 (I) or 583/1024, 341/1024 (P) */
	rkvenc_set(core, VEPU580_RDO_QUANT,
		   FIELD_PREP(VEPU580_RDO_QUANT_F_BIAS_I, intra ? 683 : 583) |
		   FIELD_PREP(VEPU580_RDO_QUANT_F_BIAS_P, 341));

	/* Adaptive transform (H.264 only) */
	if (intra) {
		rkvenc_set(core, VEPU580_ATR_THD0, pack2x12(1, 4));
		rkvenc_set(core, VEPU580_ATR_THD1,
			   FIELD_PREP(VEPU580_ATR_THD1_THD2, 36) |
			   FIELD_PREP(VEPU580_ATR_THD1_THDQP, 51));
		rkvenc_set(core, VEPU580_LVL16_ATR_WGT, pack4(16, 16, 16, 0));
		rkvenc_set(core, VEPU580_LVL8_ATR_WGT, pack4(22, 21, 20, 0));
		rkvenc_set(core, VEPU580_LVL4_ATR_WGT, pack4(20, 18, 16, 0));
	} else {
		rkvenc_set(core, VEPU580_ATR_THD0, pack2x12(4, 16));
		rkvenc_set(core, VEPU580_ATR_THD1,
			   FIELD_PREP(VEPU580_ATR_THD1_THD2, 81) |
			   FIELD_PREP(VEPU580_ATR_THD1_THDQP, 51));
		rkvenc_set(core, VEPU580_LVL16_ATR_WGT, pack4(20, 20, 20, 0));
		rkvenc_set(core, VEPU580_LVL8_ATR_WGT, pack4(20, 20, 20, 0));
		rkvenc_set(core, VEPU580_LVL4_ATR_WGT, pack4(20, 20, 20, 0));
	}

	/* Motion search quality / cost multipliers (neutral set) */
	rkvenc_set(core, VEPU580_CIME_SQI_CFG,
		   VEPU580_CIME_SQI_CFG_SAD_BIG_BLOCK |
		   FIELD_PREP(VEPU580_CIME_SQI_CFG_PMV_NUM, 3));
	rkvenc_set(core, VEPU580_CIME_SQI_THD,
		   FIELD_PREP(VEPU580_CIME_SQI_THD_MVD_TH0, 32) |
		   FIELD_PREP(VEPU580_CIME_SQI_THD_MVD_TH1, 80) |
		   FIELD_PREP(VEPU580_CIME_SQI_THD_MVD_TH2, 128));
	rkvenc_set(core, VEPU580_CIME_SQI_MULTI0,
		   FIELD_PREP(VEPU580_CIME_SQI_MULTI_LO, 4) |
		   FIELD_PREP(VEPU580_CIME_SQI_MULTI_HI, 4));
	rkvenc_set(core, VEPU580_CIME_SQI_MULTI1,
		   FIELD_PREP(VEPU580_CIME_SQI_MULTI_LO, 4) |
		   FIELD_PREP(VEPU580_CIME_SQI_MULTI_HI, 4));
	rkvenc_set(core, VEPU580_RIME_SQI_THD,
		   FIELD_PREP(VEPU580_RIME_SQI_THD_MVD_TH0, 3) |
		   FIELD_PREP(VEPU580_RIME_SQI_THD_MVD_TH1, 8));
	rkvenc_set(core, VEPU580_RIME_SQI_MULTI,
		   FIELD_PREP(VEPU580_RIME_SQI_MULTI0, 4) |
		   FIELD_PREP(VEPU580_RIME_SQI_MULTI1, 4) |
		   FIELD_PREP(VEPU580_RIME_SQI_MULTI2, 4));
	rkvenc_set(core, VEPU580_FME_SQI_THD0, 0);
	rkvenc_set(core, VEPU580_FME_SQI_THD1,
		   FIELD_PREP(VEPU580_FME_SQI_THD1_MOVE_LAMBDA, 8));

	/*
	 * RDO lambda, intra prediction weights stay zero for H.264. MPP
	 * starts at entry 6 (its lambda_idx); entry 5, one 2^(1/3) step
	 * lower, saves 3-4% of the bits at the same PSNR.
	 */
	for (i = 0; i < 52; i++)
		rkvenc_set(core, VEPU580_RDO_WGTA_QP(i), vepu580_h264_lambda[i + 5]);

	/* RDO intra / skip thresholds and weights; no anti-flicker skips */
	rkvenc_set(core, VEPU580_RDO_SQI_CFG, 0);
	rkvenc_set(core, VEPU580_RDO_INTRA_CIME_THD0, pack2x12(28, 44));
	rkvenc_set(core, VEPU580_RDO_INTRA_CIME_THD1, pack2x12(72, 0));
	rkvenc_set(core, VEPU580_RDO_INTRA_VAR_THD(0), pack2x12(25, 64));
	rkvenc_set(core, VEPU580_RDO_INTRA_VAR_THD(1), pack2x12(25, 64));
	rkvenc_set(core, VEPU580_RDO_INTRA_VAR_THD(2), pack2x12(70, 100));
	rkvenc_set(core, VEPU580_RDO_INTRA_VAR_THD(3), pack2x12(70, 100));
	for (i = 0; i < 4; i++)
		rkvenc_set(core, VEPU580_RDO_INTRA_ATF_WGT(i), pack4(16, 16, 16, 0));
	rkvenc_set(core, VEPU580_RDO_SKIP_CIME_THD0, pack2x12(10, 8));
	rkvenc_set(core, VEPU580_RDO_SKIP_CIME_THD1, pack2x12(15, 25));
	rkvenc_set(core, VEPU580_RDO_SKIP_VAR_THD(0), pack2x12(25, 40));
	rkvenc_set(core, VEPU580_RDO_SKIP_VAR_THD(1), pack2x12(25, 40));
	rkvenc_set(core, VEPU580_RDO_SKIP_VAR_THD(2), pack2x12(70, 100));
	rkvenc_set(core, VEPU580_RDO_SKIP_VAR_THD(3), pack2x12(70, 100));
	rkvenc_set(core, VEPU580_RDO_SKIP_ATF_WGT(0), pack4(16, 16, 16, 16));
	for (i = 1; i < 4; i++)
		rkvenc_set(core, VEPU580_RDO_SKIP_ATF_WGT(i), pack4(16, 16, 16, 0));

	/* Flat quantisation tables */
	memcpy(&core->shadow[VEPU580_SCL_START / 4], rkvenc->h264_scl,
	       VEPU580_SCL_H264_WORDS * sizeof(u32));
}

/*
 * HEVC coarse integer motion estimation (CIME) cache, sized in 64x64 CTU
 * columns and 4-line row groups, for the CTU columns the search window can
 * reach from a tile of @tile_w CTU columns starting at column @tile_x (the
 * whole picture when it is not split into tiles).
 */
static void vepu580_setup_hevc_cime(struct rkvenc_core *core, unsigned int width,
				    unsigned int tile_x, unsigned int tile_w)
{
	const unsigned int cache_max = 2464;
	u32 rnge = core->shadow[VEPU580_ME_RNGE / 4];
	unsigned int srch_w = FIELD_GET(VEPU580_ME_RNGE_CME_SRCH_H, rnge) * 4;
	unsigned int srch_h = FIELD_GET(VEPU580_ME_RNGE_CME_SRCH_V, rnge) * 4;
	unsigned int pic_cols = DIV_ROUND_UP(width, 64);
	unsigned int reach = DIV_ROUND_UP(srch_w, 16);
	unsigned int first, last, cols;
	unsigned int rx, ry, cur_w, rows, rows_max;
	unsigned int rama_h, ramb_h, l2_tag;

	/* Search window in pixels, with a zero global motion vector. */
	first = tile_x > reach ? tile_x - reach : 0;
	last = min(tile_x + tile_w - 1 + reach, pic_cols - 1);
	cols = last - first + 1;

	rx = (16 - srch_w % 16) % 16;
	ry = (4 - srch_h % 4) % 4;
	cur_w = min(DIV_ROUND_UP(rx + 2 * srch_w, 16) + 1, cols);
	rows = DIV_ROUND_UP(ry + 2 * srch_h, 4) + 4;
	rows_max = ALIGN(rows, 4);

	rama_h = 4;
	ramb_h = rows;
	while (rama_h < rows_max &&
	       cache_max > (rama_h - 4) * cols * 4 + ramb_h * 4 * cur_w) {
		rama_h += 4;
		ramb_h = max(ramb_h, 8U) - 4;
	}

	if (rows == 4) {
		rama_h += 4;
		ramb_h = 0;
	}

	if (cache_max < (rama_h - 4) * cols * 4 + ramb_h * 4 * cur_w)
		rama_h -= 4;

	/*
	 * The L2 cache maps at most 4096 pixel columns: wider pictures (which
	 * are split into tiles) keep the default mapping, as in MPP.
	 */
	if (pic_cols <= 8)
		l2_tag = 0;
	else if (pic_cols <= 16)
		l2_tag = 1;
	else if (pic_cols <= 32)
		l2_tag = 2;
	else if (pic_cols <= 64)
		l2_tag = 3;
	else
		l2_tag = 0;

	rkvenc_set(core, VEPU580_ME_CACH,
		   FIELD_PREP(VEPU580_ME_CACH_CME_RAMA_MAX,
			      (rama_h - 4) / 4 * cols + cur_w) |
		   FIELD_PREP(VEPU580_ME_CACH_CME_RAMA_H, rama_h) |
		   FIELD_PREP(VEPU580_ME_CACH_CACH_L2_TAG, l2_tag) |
		   FIELD_PREP(VEPU580_ME_CACH_CME_LINEBUF_W, cols));
}

/*
 * HEVC motion estimation: the same search window as H.264 (+-44 x +-28
 * pixels). The CIME cache depends on the tile, see vepu580_setup_hevc_cime().
 */
static void vepu580_setup_hevc_me(struct rkvenc_core *core, unsigned int width,
				  unsigned int height, bool colmv_stor, bool colmv_load)
{
	unsigned int width_mbs = DIV_ROUND_UP(width, 16);
	unsigned int height_mbs = DIV_ROUND_UP(height, 16);
	unsigned int blk_w = 44, blk_h = 28, hal;

	if (blk_w / 4 * 2 > (width_mbs * 2 + 1) / 2)
		blk_w = (width_mbs * 2 + 1) / 2 / 2 * 4;

	hal = ALIGN(height_mbs * 16, 64);
	if (blk_h / 4 > hal / 128 * 4)
		blk_h = hal / 128 * 16;

	rkvenc_set(core, VEPU580_ME_RNGE,
		   FIELD_PREP(VEPU580_ME_RNGE_CME_SRCH_H, blk_w / 4) |
		   FIELD_PREP(VEPU580_ME_RNGE_CME_SRCH_V, blk_h / 4) |
		   FIELD_PREP(VEPU580_ME_RNGE_RME_SRCH_H, 7) |
		   FIELD_PREP(VEPU580_ME_RNGE_RME_SRCH_V, 5) |
		   FIELD_PREP(VEPU580_ME_RNGE_DLT_FRM_NUM, 1));

	rkvenc_set(core, VEPU580_ME_CFG,
		   FIELD_PREP(VEPU580_ME_CFG_PMV_MDST_H, 5) |
		   FIELD_PREP(VEPU580_ME_CFG_PMV_MDST_V, 5) |
		   FIELD_PREP(VEPU580_ME_CFG_PMV_NUM, 2) |
		   (colmv_stor ? VEPU580_ME_CFG_COLMV_STOR : 0) |
		   (colmv_load ? VEPU580_ME_CFG_COLMV_LOAD : 0));
}

/*
 * Scale a lambda table entry: base[] holds three (or six) consecutive
 * entries starting at QP @first, and the table doubles every @period QPs.
 */
static u32 rkvenc_lambda(const u32 *base, unsigned int period,
			 unsigned int first, unsigned int qp)
{
	int shift = (int)(qp / period) - (int)(first / period);
	u32 v = base[qp % period];

	if (shift >= 0)
		return v << shift;

	return (v + BIT(-shift - 1)) >> -shift;
}

/* HEVC RDO lambdas (mode decision, intra and inter) and SATD weights. */
static const u32 vepu580_hevc_lambda_intra[3] = { 0x48f5c3, 0x5bec81, 0x73d119 };
static const u32 vepu580_hevc_lambda_inter[3] = { 112, 137, 176 };
static const u32 vepu580_hevc_lambda_satd[6] = {
	0xc147, 0xd8f2, 0xf383, 0x11155, 0x132ce, 0x15861,
};

/* SATD weights grow by 2^(1/6) per QP. */
u32 rkvenc_hevc_lambda_satd(unsigned int qp)
{
	return rkvenc_lambda(vepu580_hevc_lambda_satd, 6, 42, qp);
}

/* Mode decision lambdas grow by 2^(1/3) per QP. */
u32 rkvenc_hevc_lambda_rdo(bool intra, unsigned int qp)
{
	return intra ? rkvenc_lambda(vepu580_hevc_lambda_intra, 3, 48, qp) :
		       rkvenc_lambda(vepu580_hevc_lambda_inter, 3, 0, qp);
}

/* AQ QP steps (the same for I and P pictures) */
static const s8 vepu580_hevc_aq_step[16] = {
	-8, -7, -6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 5, 7, 8, 9,
};

/* Intra pre-selection: candidate directions m0..m9 per edge class */
static const u8 vepu580_hevc_pre_intra_cla[9][10] = {
	{ 10, 11, 12, 13, 14,  9, 15,  8, 16,  7 },
	{ 10,  9,  8,  7,  6, 11,  5, 12,  4, 13 },
	{ 18, 17, 16, 15, 14, 19, 13, 20, 12, 21 },
	{ 18, 19, 20, 21, 22, 17, 23, 16, 24, 15 },
	{ 25, 26, 24, 23, 22, 27, 21, 28, 20, 29 },
	{ 27, 26, 28, 29, 30, 25, 31, 24, 32, 23 },
	{ 34, 33, 32, 31, 30,  2, 29,  3, 28,  4 },
	{ 34,  2,  3,  4,  5, 33,  6, 32,  7, 31 },
	{ 10, 26, 18, 34,  6, 14, 22, 30,  2, 24 },
};

static u32 pack5x6(const u8 *v)
{
	return (v[0] & 0x3f) | (v[1] & 0x3f) << 6 | (v[2] & 0x3f) << 12 |
	       (v[3] & 0x3f) << 18 | (v[4] & 0x3f) << 24;
}

static u32 pack2x15(u32 lo, u32 hi)
{
	return (lo & 0x7fff) | (hi & 0x7fff) << 16;
}

/*
 * Intra pre-selection classes and Sobel edge weights. @cla and @sobel: distance
 * of the two tables from their place in the VEPU580. @t2, @t3 and @c32: two
 * thresholds and a weight of 32x32 blocks.
 */
void rkvenc_set_hevc_intra_modes(struct rkvenc_core *core, int cla, int sobel,
				 u16 t2, u16 t3, u8 c32)
{
	static const u8 sobel_a16[5] = { 32, 32, 32, 32, 32 };
	static const u8 sobel_c16[5] = { 13, 13, 13, 13, 13 };
	static const u8 sobel_a32[5] = { 18, 18, 18, 18, 18 };
	const u8 sobel_c32[5] = { c32, c32, c32, c32, c32 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vepu580_hevc_pre_intra_cla); i++) {
		rkvenc_set(core, cla + VEPU580_HEVC_PRE_INTRA_CLA(i, 0),
			   pack5x6(&vepu580_hevc_pre_intra_cla[i][0]));
		rkvenc_set(core, cla + VEPU580_HEVC_PRE_INTRA_CLA(i, 1),
			   pack5x6(&vepu580_hevc_pre_intra_cla[i][5]));
	}

	rkvenc_set(core, sobel + VEPU580_HEVC_I16_SOBEL_T, pack2x12(64, 200));
	rkvenc_set(core, sobel + VEPU580_HEVC_I16_SOBEL_A(0), pack5x6(sobel_a16));
	rkvenc_set(core, sobel + VEPU580_HEVC_I16_SOBEL_A(1),
		   pack5x6(sobel_a16) & 0xffffff);
	rkvenc_set(core, sobel + VEPU580_HEVC_I16_SOBEL_C(0), pack5x6(sobel_c16));
	rkvenc_set(core, sobel + VEPU580_HEVC_I16_SOBEL_C(1),
		   pack5x6(sobel_c16) & 0xffffff);
	for (i = 0; i < 4; i++)
		rkvenc_set(core, sobel + VEPU580_HEVC_I16_SOBEL_D(i),
			   pack2x15(23750, 23750));
	rkvenc_set(core, sobel + VEPU580_HEVC_I16_SOBEL_D(4), pack2x15(23750, 0));
	for (i = 0; i < 9; i++)
		rkvenc_set(core, sobel + VEPU580_HEVC_I16_SOBEL_E_LOW(i), 20000);

	rkvenc_set(core, sobel + VEPU580_HEVC_I32_SOBEL_T(0), pack2x12(t2, t3));
	rkvenc_set(core, sobel + VEPU580_HEVC_I32_SOBEL_T(1), 8);
	rkvenc_set(core, sobel + VEPU580_HEVC_I32_SOBEL_T(2), pack2x12(100, 100));
	rkvenc_set(core, sobel + VEPU580_HEVC_I32_SOBEL_A, pack5x6(sobel_a32));
	rkvenc_set(core, sobel + VEPU580_HEVC_I32_SOBEL_C, pack5x6(sobel_c32));
	for (i = 0; i < 5; i++)
		rkvenc_set(core, sobel + VEPU580_HEVC_I32_SOBEL_E_LOW(i), 20000);
}

/* RDO weights of a CU size: four rows of three */
struct vepu580_hevc_atf {
	u16 cime[4];
	u8 wgt00;
	u8 wgt[4][3];
};

static const struct vepu580_hevc_atf vepu580_hevc_atf_inter = {
	.cime = { 32, 144, 300 },
	.wgt = { { 16, 16, 16 }, { 16, 16, 16 }, { 16, 16, 16 }, { 16, 16, 16 } },
};

static const struct vepu580_hevc_atf vepu580_hevc_atf_intra = {
	.cime = { 24, 48, 64 },
	.wgt = { { 26, 25, 25 }, { 25, 24, 23 }, { 21, 19, 18 }, { 16, 16, 16 } },
};

static const struct vepu580_hevc_atf vepu580_hevc_atf_skip64 = {
	.cime = { 24, 4, 6, 8 },
	.wgt00 = 16,
	.wgt = { { 10, 10, 10 }, { 14, 14, 15 }, { 15, 15, 16 }, { 16, 16, 16 } },
};

static const struct vepu580_hevc_atf vepu580_hevc_atf_skip32 = {
	.cime = { 24, 4, 6, 8 },
	.wgt00 = 18,
	.wgt = { { 11, 11, 11 }, { 13, 13, 13 }, { 15, 15, 15 }, { 16, 16, 16 } },
};

static const struct vepu580_hevc_atf vepu580_hevc_atf_skip16 = {
	.cime = { 24, 24, 48, 96 },
	.wgt00 = 16,
	.wgt = { { 16, 16, 16 }, { 16, 16, 16 }, { 16, 16, 16 }, { 16, 16, 16 } },
};

static void vepu580_hevc_set_atf(struct rkvenc_core *core, u32 base,
				 const struct vepu580_hevc_atf *atf, bool skip)
{
	unsigned int i;

	rkvenc_set(core, base, pack2x12(atf->cime[0], atf->cime[1]));
	rkvenc_set(core, base + 4, skip ? pack2x12(atf->cime[2], atf->cime[3]) :
					  atf->cime[2]);
	/* Variance thresholds */
	for (i = 0; i < 4; i++)
		rkvenc_set(core, base + 8 + 4 * i, pack2x12(31, 400));

	for (i = 0; i < 4; i++) {
		const u8 *w = atf->wgt[i];

		if (skip && !i)
			rkvenc_set(core, base + 24,
				   pack4(atf->wgt00, w[0], w[1], w[2]));
		else
			rkvenc_set(core, base + 24 + 4 * i,
				   pack4(w[0], w[1], w[2], 0));
	}
}

static void vepu580_setup_hevc_tuning(struct rkvenc_core *core, bool intra)
{
	unsigned int i;

	vepu580_setup_klut(core, intra);

	/* Texture statistics and adaptive QP */
	rkvenc_set(core, VEPU580_MADI_CFG, FIELD_PREP(VEPU580_MADI_CFG_MADI_THD, 25));
	rkvenc_set(core, VEPU580_MD_SAD_THD, pack4(20, 30, 40, 0));
	rkvenc_set(core, VEPU580_MADI_THD, pack4(25, 35, 45, 0));
	for (i = 0; i < 4; i++) {
		const s8 *st = &vepu580_hevc_aq_step[4 * i];

		rkvenc_set(core, VEPU580_AQ_TTHD(i),
			   pack4(vepu580_aq_tthd[4 * i], vepu580_aq_tthd[4 * i + 1],
				 vepu580_aq_tthd[4 * i + 2], vepu580_aq_tthd[4 * i + 3]));
		rkvenc_set(core, VEPU580_AQ_STEP(i),
			   pack4(st[0] & 0x3f, st[1] & 0x3f, st[2] & 0x3f,
				 st[3] & 0x3f));
	}

	/* Intra cost thresholds (2, 6, 16, 36) and weights of 32x32 and 16x16 */
	rkvenc_set(core, VEPU580_LVL32_INTRA_CST_THD0, pack2x12(2, 6));
	rkvenc_set(core, VEPU580_LVL32_INTRA_CST_THD1, pack2x12(16, 36));
	rkvenc_set(core, VEPU580_LVL16_INTRA_CST_THD0, pack2x12(2, 6));
	rkvenc_set(core, VEPU580_LVL16_INTRA_CST_THD1, pack2x12(16, 36));
	rkvenc_set(core, VEPU580_LVL32_INTRA_CST_WGT0, pack4(23, 22, 21, 20));
	rkvenc_set(core, VEPU580_LVL32_INTRA_CST_WGT1, pack4(22, 24, 26, 0));
	rkvenc_set(core, VEPU580_LVL16_INTRA_CST_WGT0, pack4(17, 17, 17, 18));
	rkvenc_set(core, VEPU580_LVL16_INTRA_CST_WGT1, pack4(17, 18, 18, 0));

	/* Quantisation dead zone: 171/1024 (I), 85/1024 (P) */
	rkvenc_set(core, VEPU580_RDO_QUANT,
		   FIELD_PREP(VEPU580_RDO_QUANT_F_BIAS_I, 171) |
		   FIELD_PREP(VEPU580_RDO_QUANT_F_BIAS_P, 85));

	/* Motion search quality / cost multipliers */
	rkvenc_set(core, VEPU580_CIME_SQI_CFG,
		   VEPU580_CIME_SQI_CFG_PMV_SET_ZERO |
		   FIELD_PREP(VEPU580_CIME_SQI_CFG_PMV_NUM, 3));
	rkvenc_set(core, VEPU580_CIME_SQI_THD,
		   FIELD_PREP(VEPU580_CIME_SQI_THD_MVD_TH0, 32) |
		   FIELD_PREP(VEPU580_CIME_SQI_THD_MVD_TH1, 80) |
		   FIELD_PREP(VEPU580_CIME_SQI_THD_MVD_TH2, 128));
	rkvenc_set(core, VEPU580_CIME_SQI_MULTI0,
		   FIELD_PREP(VEPU580_CIME_SQI_MULTI_LO, 16) |
		   FIELD_PREP(VEPU580_CIME_SQI_MULTI_HI, 32));
	rkvenc_set(core, VEPU580_CIME_SQI_MULTI1,
		   FIELD_PREP(VEPU580_CIME_SQI_MULTI_LO, 96) |
		   FIELD_PREP(VEPU580_CIME_SQI_MULTI_HI, 96));
	rkvenc_set(core, VEPU580_RIME_SQI_THD,
		   FIELD_PREP(VEPU580_RIME_SQI_THD_CIME_SAD_TH0, 48) |
		   FIELD_PREP(VEPU580_RIME_SQI_THD_MVD_TH0, 3) |
		   FIELD_PREP(VEPU580_RIME_SQI_THD_MVD_TH1, 8));
	rkvenc_set(core, VEPU580_RIME_SQI_MULTI,
		   FIELD_PREP(VEPU580_RIME_SQI_MULTI0, 16) |
		   FIELD_PREP(VEPU580_RIME_SQI_MULTI1, 16) |
		   FIELD_PREP(VEPU580_RIME_SQI_MULTI2, 128));
	rkvenc_set(core, VEPU580_FME_SQI_THD0,
		   FIELD_PREP(VEPU580_FME_SQI_THD0_PU16_TH, 16) |
		   FIELD_PREP(VEPU580_FME_SQI_THD0_PU32_TH, 16));
	rkvenc_set(core, VEPU580_FME_SQI_THD1,
		   FIELD_PREP(VEPU580_FME_SQI_THD1_PU64_TH, 16) |
		   FIELD_PREP(VEPU580_FME_SQI_THD1_MOVE_LAMBDA, 1));

	for (i = 0; i < 52; i++) {
		rkvenc_set(core, VEPU580_IPRD_WGT_QP(i), rkvenc_hevc_lambda_satd(i));
		rkvenc_set(core, VEPU580_RDO_WGTA_QP(i),
			   rkvenc_hevc_lambda_rdo(intra, i));
	}

	rkvenc_set_hevc_intra_modes(core, 0, 0, 64, 400, 16);

	/* RDO thresholds and weights per CU size */
	rkvenc_set(core, VEPU580_RDO_SQI_CFG,
		   VEPU580_HEVC_RDO_SQI_CFG_SEGMENT_EN |
		   VEPU580_HEVC_RDO_SQI_CFG_SMEAR_EN);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B64_INTER, &vepu580_hevc_atf_inter, false);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B64_SKIP, &vepu580_hevc_atf_skip64, true);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B32_INTRA, &vepu580_hevc_atf_intra, false);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B32_INTER, &vepu580_hevc_atf_inter, false);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B32_SKIP, &vepu580_hevc_atf_skip32, true);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B16_INTRA, &vepu580_hevc_atf_intra, false);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B16_INTER, &vepu580_hevc_atf_inter, false);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B16_SKIP, &vepu580_hevc_atf_skip16, true);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B8_INTRA, &vepu580_hevc_atf_intra, false);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B8_INTER, &vepu580_hevc_atf_inter, false);
	vepu580_hevc_set_atf(core, VEPU580_HEVC_RDO_B8_SKIP, &vepu580_hevc_atf_skip16, true);

	/* Segment (th3..th6 are 4-bit fields for CU64, 2-bit for CU32) */
	rkvenc_set(core, VEPU580_HEVC_RDO_SEGMENT_B64_THD0, pack2x12(160, 96));
	rkvenc_set(core, VEPU580_HEVC_RDO_SEGMENT_B64_THD1,
		   30 | 0 << 16 | 1 << 20 | 4 << 24 | 11 << 28);
	rkvenc_set(core, VEPU580_HEVC_RDO_SEGMENT_B32_THD0, pack2x12(160, 96));
	rkvenc_set(core, VEPU580_HEVC_RDO_SEGMENT_B32_THD1,
		   30 | 0 << 16 | 1 << 20 | 2 << 24 | 3 << 28);
	rkvenc_set(core, VEPU580_HEVC_RDO_SEGMENT_MULTI, pack4(22, 22, 6, 0));
	rkvenc_set(core, VEPU580_HEVC_RDO_B16_SMEAR_THD0, pack2x12(64, 32));
	rkvenc_set(core, VEPU580_HEVC_RDO_B16_SMEAR_THD1, pack2x12(36, 64));

	/* Pre-intra: variance thresholds 9/4, mode threshold 5, weights 31/25 */
	rkvenc_set(core, VEPU580_HEVC_PREINTRA_B32_CST_VAR_THD,
		   pack2x12(9, 4) | 5 << 29);
	rkvenc_set(core, VEPU580_HEVC_PREINTRA_B32_CST_WGT, 31 | 25 << 16);
	rkvenc_set(core, VEPU580_HEVC_PREINTRA_B16_CST_VAR_THD,
		   pack2x12(9, 4) | 5 << 29);
	rkvenc_set(core, VEPU580_HEVC_PREINTRA_B16_CST_WGT, 31 | 25 << 16);

	/*
	 * The scaling list block is left at zero: with scl_lst_sel = 0 the
	 * hardware quantises with flat matrices.
	 */
}

/*
 * Frame-level QP with the hardware row rate control: each block row
 * (macroblock row for H.264, CTU row for HEVC) gets target_bits /
 * num_blocks bits per block; the cumulative deviation from that target
 * selects one of nine QP adjustments, bounded by qp_range around the frame
 * QP and by [qp_min, qp_max].
 */
const struct vepu580_row_rc vepu580_h264_row_rc = {
	.qp_adj = { -2, -1, 0, 1, 2, 0, 0, 0, 1 },
	.dthd_outer = 4,
};

static void vepu580_setup_row_rc(struct rkvenc_core *core,
				 const struct vepu580_row_rc *cfg, unsigned int qp,
				 unsigned int qp_min, unsigned int qp_max,
				 unsigned int qp_range, u64 target_bits,
				 unsigned int num_blocks, unsigned int blocks_per_row)
{
	u64 ebit16 = div_u64(target_bits << 4, num_blocks);
	s32 row_bits, thd;
	unsigned int i;

	if (ebit16 >= 0x100000)
		ebit16 = 0x50000;

	row_bits = (ebit16 * blocks_per_row) >> 4;
	thd = 5 * row_bits / 16;

	rkvenc_or(core, VEPU580_ENC_PIC, FIELD_PREP(VEPU580_ENC_PIC_PIC_QP, qp));
	/*
	 * MPP also enables the texture adaptive QP here (aq_en). With its
	 * tables that costs 0.3-1.3 dB of PSNR at the same bitrate (and SSIM
	 * for H.264), so the QP only follows the row size deviation.
	 */
	rkvenc_set(core, VEPU580_RC_CFG,
		   VEPU580_RC_CFG_RC_EN |
		   FIELD_PREP(VEPU580_RC_CFG_RC_CTU_NUM, blocks_per_row));
	rkvenc_set(core, VEPU580_RC_QP,
		   FIELD_PREP(VEPU580_RC_QP_RANGE, qp_range) |
		   FIELD_PREP(VEPU580_RC_QP_MAX, qp_max) |
		   FIELD_PREP(VEPU580_RC_QP_MIN, qp_min));
	rkvenc_set(core, VEPU580_RC_TGT, FIELD_PREP(VEPU580_RC_TGT_CTU_EBIT, ebit16));

	rkvenc_set(core, VEPU580_RC_ADJ0, 0);
	rkvenc_set(core, VEPU580_RC_ADJ1, 0);
	for (i = 0; i < 9; i++)
		rkvenc_or(core, i < 5 ? VEPU580_RC_ADJ0 : VEPU580_RC_ADJ1,
			  VEPU580_RC_ADJ_QP(i < 5 ? i : i - 5, cfg->qp_adj[i]));

	rkvenc_set(core, VEPU580_RC_DTHD(0), -cfg->dthd_outer * thd);
	rkvenc_set(core, VEPU580_RC_DTHD(1), -thd);
	rkvenc_set(core, VEPU580_RC_DTHD(2), thd);
	rkvenc_set(core, VEPU580_RC_DTHD(3), cfg->dthd_outer * thd);
	for (i = 4; i < 9; i++)
		rkvenc_set(core, VEPU580_RC_DTHD(i), 0x7fffffff);

	for (i = 0; i < 4; i++)
		rkvenc_set(core, VEPU580_ROI_QTHD(i), 0);
	/* All eight ROI areas use the frame QP bounds, qpmap_mode = 1. */
	rkvenc_set(core, VEPU580_ROI_QTHD(0),
		   qp_min | qp_max << 6 | qp_min << 12 | qp_max << 18 |
		   qp_min << 24);
	rkvenc_set(core, VEPU580_ROI_QTHD(1),
		   qp_max | qp_min << 6 | qp_max << 12 | qp_min << 18 |
		   qp_max << 24);
	rkvenc_set(core, VEPU580_ROI_QTHD(2),
		   qp_min | qp_max << 6 | qp_min << 12 | qp_max << 18 |
		   qp_min << 24);
	rkvenc_set(core, VEPU580_ROI_QTHD(3), qp_max | 1 << 30);
}

static void vepu580_setup_fixed_qp(struct rkvenc_core *core, unsigned int qp)
{
	rkvenc_or(core, VEPU580_ENC_PIC, FIELD_PREP(VEPU580_ENC_PIC_PIC_QP, qp));
	rkvenc_set(core, VEPU580_RC_CFG, 0);
	rkvenc_set(core, VEPU580_RC_QP,
		   FIELD_PREP(VEPU580_RC_QP_MAX, qp) |
		   FIELD_PREP(VEPU580_RC_QP_MIN, qp));
	rkvenc_set(core, VEPU580_ROI_QTHD(0),
		   qp | qp << 6 | qp << 12 | qp << 18 | qp << 24);
	rkvenc_set(core, VEPU580_ROI_QTHD(1),
		   qp | qp << 6 | qp << 12 | qp << 18 | qp << 24);
	rkvenc_set(core, VEPU580_ROI_QTHD(2),
		   qp | qp << 6 | qp << 12 | qp << 18 | qp << 24);
	rkvenc_set(core, VEPU580_ROI_QTHD(3), qp | 1 << 30);
}

/*
 * H.264 8x8 forward quantisation multipliers (ITU-T H.264 8.5.12.1
 * normAdjust8x8 counterparts) for QP % 6, per position class v0..v5.
 */
static const u16 h264_quant8[6][6] = {
	{ 13107, 11428, 20972, 12222, 16777, 15481 },
	{ 11916, 10826, 19174, 11058, 14980, 14290 },
	{ 10082,  8943, 15978,  9675, 12710, 11985 },
	{  9362,  8228, 14913,  8931, 11984, 11259 },
	{  8192,  7346, 13159,  7740, 10486,  9777 },
	{  7282,  6428, 11570,  6830,  9118,  8640 },
};

static unsigned int h264_quant8_class(unsigned int i, unsigned int j)
{
	if (i % 4 == 0 && j % 4 == 0)
		return 0;
	if (i % 2 == 1 && j % 2 == 1)
		return 1;
	if (i % 4 == 2 && j % 4 == 2)
		return 2;
	if ((i % 4 == 0 && j % 2 == 1) || (i % 2 == 1 && j % 4 == 0))
		return 3;
	if ((i % 4 == 0 && j % 4 == 2) || (i % 4 == 2 && j % 4 == 0))
		return 4;
	return 5;
}

/*
 * Build the scaling list block for flat matrices: three groups of six 8x8
 * tables (QP % 6 = 0..5, raster order, two 16-bit entries per word). The
 * first group holds the multipliers, the second their low byte and the
 * third their high byte, which is the layout the MPP library programs.
 */
static u32 *vepu580_gen_h264_scl(struct device *dev)
{
	u16 *tab;
	unsigned int g, q, i, j;

	tab = devm_kcalloc(dev, VEPU580_SCL_H264_WORDS, sizeof(u32), GFP_KERNEL);
	if (!tab)
		return NULL;

	for (g = 0; g < 3; g++)
		for (q = 0; q < 6; q++)
			for (i = 0; i < 8; i++)
				for (j = 0; j < 8; j++) {
					u16 v = h264_quant8[q][h264_quant8_class(i, j)];

					if (g == 1)
						v &= 0xff;
					else if (g == 2)
						v >>= 8;
					tab[(g * 6 + q) * 64 + i * 8 + j] = v;
				}

	return (u32 *)tab;
}

static int vepu580_init(struct rkvenc_dev *rkvenc)
{
	rkvenc->h264_scl = vepu580_gen_h264_scl(rkvenc->dev);

	return rkvenc->h264_scl ? 0 : -ENOMEM;
}

/* ---- hardware ---- */

static void vepu580_write_range(struct rkvenc_core *core, u32 start, u32 end)
{
	u32 reg;

	for (reg = start; reg < end; reg += 4)
		writel_relaxed(core->shadow[reg / 4], core->regs + reg);
}

static u32 vepu580_wdg_threshold(struct rkvenc_core *core)
{
	/* Hardware watchdog per picture size, as in the BSP driver. */
	static const struct {
		u32 pixels;
		u32 ms;
	} timeouts[] = {
		{ 1920 * 1088, 50 },
		{ 2560 * 1440, 100 },
		{ 4096 * 2304, 200 },
		{ 8192 * 8192, 400 },
	};
	unsigned long rate = core->core_clk ? clk_get_rate(core->core_clk) : 0;
	u32 rsl = core->shadow[VEPU580_ENC_RSL / 4];
	u32 pixels = (FIELD_GET(VEPU580_ENC_RSL_PIC_WD8_M1, rsl) + 1) *
		     (FIELD_GET(VEPU580_ENC_RSL_PIC_HD8_M1, rsl) + 1) * 64;
	u32 ms = 800;
	unsigned int i;
	u64 thd;

	if (!rate)
		return VEPU580_ENC_WDG_VS_LOAD_THD;

	for (i = 0; i < ARRAY_SIZE(timeouts); i++) {
		if (pixels <= timeouts[i].pixels) {
			ms = timeouts[i].ms;
			break;
		}
	}

	/*
	 * The BSP counts in units of 256 core clock cycles, its out-of-tree
	 * port in units of 1024. Using the former errs on the long side.
	 */
	thd = (u64)ms * (rate / 256000);
	return min_t(u64, thd, VEPU580_ENC_WDG_VS_LOAD_THD);
}

static void vepu580_hw_start(struct rkvenc_core *core)
{
	/*
	 * VEPU580 erratum: force-clear the core before every frame or stale
	 * state may cause IOMMU page faults.
	 */
	writel(VEPU580_ENC_CLR_FORCE, core->regs + VEPU580_ENC_CLR);
	udelay(5);
	writel(0, core->regs + VEPU580_ENC_CLR);

	writel_relaxed(VEPU580_DBG_AXIP0_CLR, core->regs + VEPU580_DBG_AXIP0_CMD);

	writel_relaxed(VEPU580_INT_ENC_DONE | VEPU580_INT_ERROR,
		       core->regs + VEPU580_INT_EN);
	writel_relaxed(0, core->regs + VEPU580_INT_MSK);
	writel_relaxed(VEPU580_INT_ALL, core->regs + VEPU580_INT_CLR);

	vepu580_write_range(core, VEPU580_CTL_START, VEPU580_CTL_END);
	writel_relaxed(FIELD_PREP(VEPU580_ENC_WDG_VS_LOAD_THD,
				  vepu580_wdg_threshold(core)),
		       core->regs + VEPU580_ENC_WDG);
	vepu580_write_range(core, VEPU580_FRAME_START, VEPU580_FRAME_END);
	vepu580_write_range(core, VEPU580_KLUT_START, VEPU580_KLUT_END);
	vepu580_write_range(core, VEPU580_PARAM_START, VEPU580_PARAM_END);
	if (FIELD_GET(VEPU580_ENC_PIC_ENC_STND, core->shadow[VEPU580_ENC_PIC / 4]) ==
	    VEPU580_ENC_STND_HEVC)
		vepu580_write_range(core, VEPU580_HEVC_WGT_START,
				    VEPU580_HEVC_WGT_END);
	vepu580_write_range(core, VEPU580_RDO_START, VEPU580_RDO_END);
	vepu580_write_range(core, VEPU580_SCL_START, VEPU580_SCL_END);

	rkvenc_arm_watchdog(core);

	/* writel() orders all the relaxed writes above before the start. */
	writel(FIELD_PREP(VEPU580_ENC_STRT_VEPU_CMD, 1),
	       core->regs + VEPU580_ENC_STRT);
}

static void vepu580_iommu_restore(struct rkvenc_core *core)
{
	struct iommu_domain *domain = core->rkvenc->iommu_domain;
	int ret;

	if (!core->empty_domain || !domain)
		return;

	/*
	 * A CRU reset also clears the IOMMU. Attaching an empty domain and
	 * then the shared domain again reprograms the page table base and
	 * flushes the TLB of this core's IOMMU.
	 */
	iommu_detach_device(domain, core->dev);
	ret = iommu_attach_device(core->empty_domain, core->dev);
	if (ret)
		dev_warn(core->dev, "cannot attach empty domain: %d\n", ret);
	iommu_detach_device(core->empty_domain, core->dev);
	ret = iommu_attach_device(domain, core->dev);
	if (ret)
		dev_warn(core->dev, "cannot attach shared domain: %d\n", ret);
}

static void vepu580_hw_reset(struct rkvenc_core *core)
{
	u32 sta;
	int ret;

	/* Report safe-clear completion in the status, without an interrupt. */
	writel(VEPU580_INT_ALL, core->regs + VEPU580_INT_MSK);
	writel(VEPU580_INT_ALL, core->regs + VEPU580_INT_EN);
	writel(VEPU580_ENC_CLR_SAFE, core->regs + VEPU580_ENC_CLR);
	ret = readl_poll_timeout_atomic(core->regs + VEPU580_INT_STA, sta,
					sta & VEPU580_INT_SCLR_DONE, 1, 100);
	writel(VEPU580_ENC_CLR_FORCE, core->regs + VEPU580_ENC_CLR);
	udelay(5);
	writel(0, core->regs + VEPU580_ENC_CLR);
	writel(VEPU580_INT_ALL, core->regs + VEPU580_INT_CLR);
	writel(0, core->regs + VEPU580_INT_STA);

	if (ret && core->rstc) {
		dev_warn(core->dev, "safe clear timed out, resetting the core\n");
		reset_control_assert(core->rstc);
		udelay(5);
		reset_control_deassert(core->rstc);
		vepu580_iommu_restore(core);
	}
}

static void vepu580_read_feedback(struct rkvenc_core *core,
				  struct rkvenc_feedback *fb)
{
	void __iomem *r = core->regs;
	u32 sse_bsl = readl_relaxed(r + VEPU580_ST_SSE_BSL);
	unsigned int i;

	fb->bs_len = readl_relaxed(r + VEPU580_ST_BS_LGTH_L32) |
		     (u64)FIELD_GET(VEPU580_ST_BS_LGTH_H8, sse_bsl) << 32;
	fb->sse = (u64)readl_relaxed(r + VEPU580_ST_SSE_H32) << 16 |
		  FIELD_GET(VEPU580_ST_SSE_L16, sse_bsl);
	fb->qp_sum = readl_relaxed(r + VEPU580_ST_QP_SUM);
	fb->madi = readl_relaxed(r + VEPU580_ST_MADI);
	fb->madp = readl_relaxed(r + VEPU580_ST_MADP);
	for (i = 0; i < RKVENC_PNUM_COUNT; i++)
		fb->pnum[i] = readl_relaxed(r + VEPU580_ST_PNUM_P64 + 4 * i);
	fb->intra_blocks = fb->pnum[RKVENC_PNUM_I16] + fb->pnum[RKVENC_PNUM_I8] +
			   fb->pnum[RKVENC_PNUM_I4];

	fb->qp_min = -1;
	fb->qp_max = -1;
	for (i = 0; i < 52; i++) {
		if (!readl_relaxed(r + VEPU580_ST_B8_QP(i)))
			continue;
		if (fb->qp_min < 0)
			fb->qp_min = i;
		fb->qp_max = i;
	}
	fb->cycles = readl_relaxed(r + VEPU580_DBG_FRAME_CYC);
}

static const struct rkvenc_h264_regs vepu580_h264_regs = {
	.enc_pic = VEPU580_ENC_PIC,
	.rfpw_h = VEPU580_RFPW_H_ADDR,
	.rfpw_b = VEPU580_RFPW_B_ADDR,
	.rfpr_h = VEPU580_RFPR_H_ADDR,
	.rfpr_b = VEPU580_RFPR_B_ADDR,
	.dspw = VEPU580_DSPW_ADDR,
	.dspr = VEPU580_DSPR_ADDR,
	.rdo_cfg = VEPU580_RDO_CFG,
	.nal = VEPU580_H264_SYNT_NAL,
	.sps = VEPU580_H264_SYNT_SPS,
	.pps = VEPU580_H264_SYNT_PPS,
	.sli0 = VEPU580_H264_SYNT_SLI0,
	.sli1 = VEPU580_H264_SYNT_SLI1,
	.sli2 = VEPU580_H264_SYNT_SLI2,
	.refm0 = VEPU580_H264_SYNT_REFM0,
	.refm1 = VEPU580_H264_SYNT_REFM1,
	.refm2 = VEPU580_H264_SYNT_REFM2,
};

static const struct rkvenc_hevc_regs vepu580_hevc_regs = {
	.enc_pic = VEPU580_ENC_PIC,
	.dtrns_cfg = VEPU580_DTRNS_CFG,
	.src_proc = VEPU580_SRC_PROC,
	.rfpw_h = VEPU580_RFPW_H_ADDR,
	.rfpw_b = VEPU580_RFPW_B_ADDR,
	.rfpr_h = VEPU580_RFPR_H_ADDR,
	.rfpr_b = VEPU580_RFPR_B_ADDR,
	.dspw = VEPU580_DSPW_ADDR,
	.dspr = VEPU580_DSPR_ADDR,
	.cmvw = VEPU580_CMVW_ADDR,
	.cmvr = VEPU580_CMVR_ADDR,
	.lpfw = VEPU580_LPFW_ADDR,
	.lpfr = VEPU580_LPFR_ADDR,
	.bsbs = VEPU580_ADR_BSBS,
	.rdo_cfg = VEPU580_RDO_CFG,
	.tile_pos = VEPU580_TILE_POS,
	.nal = VEPU580_HEVC_SYNT_NAL,
	.sps = VEPU580_HEVC_SYNT_SPS,
	.pps = VEPU580_HEVC_SYNT_PPS,
	.sli0 = VEPU580_HEVC_SYNT_SLI0,
	.sli1 = VEPU580_HEVC_SYNT_SLI1,
	.sli2 = VEPU580_HEVC_SYNT_SLI2,
	.refm0 = VEPU580_HEVC_SYNT_REFM0,
	.refm1 = VEPU580_HEVC_SYNT_REFM1,
	.refm2 = VEPU580_HEVC_SYNT_REFM2,
	.refm3 = VEPU580_HEVC_SYNT_REFM3,
	.long_refm0 = VEPU580_HEVC_SYNT_LONG_REFM0,
	.long_refm1 = VEPU580_HEVC_SYNT_LONG_REFM1,
	.tile_cfg = VEPU580_HEVC_TILE_CFG,
	.rdo_cu_inter = FIELD_PREP_CONST(VEPU580_HEVC_RDO_CFG_CU_INTER_E, 0x6db),
};

static const struct rkvenc_coded_fmt_desc * const vepu580_coded_fmts[] = {
	&rkvenc_h264_fmt_desc,
	&rkvenc_hevc_fmt_desc,
};

const struct rkvenc_variant vepu580_variant = {
	.card = "rockchip,vepu580",
	.coded_fmts = vepu580_coded_fmts,
	.num_coded_fmts = ARRAY_SIZE(vepu580_coded_fmts),
	.num_raw_fmts = 7,
	.shadow_size = VEPU580_SHADOW_SIZE,
	.int_msk = VEPU580_INT_MSK,
	.int_clr = VEPU580_INT_CLR,
	.int_sta = VEPU580_INT_STA,
	.init = vepu580_init,
	.alloc_line_buf = vepu580_alloc_line_buf,
	.free_line_buf = vepu580_free_line_buf,
	.hw_start = vepu580_hw_start,
	.hw_reset = vepu580_hw_reset,
	.read_feedback = vepu580_read_feedback,
	.h264_regs = &vepu580_h264_regs,
	.h264_rec_height_align = 16,
	.hevc_regs = &vepu580_hevc_regs,
	.setup_common = vepu580_setup_common,
	.setup_h264_me = vepu580_setup_me,
	.setup_h264_tuning = vepu580_setup_h264_tuning,
	.setup_hevc_me = vepu580_setup_hevc_me,
	.setup_hevc_cime = vepu580_setup_hevc_cime,
	.setup_hevc_tuning = vepu580_setup_hevc_tuning,
	.setup_row_rc = vepu580_setup_row_rc,
	.setup_fixed_qp = vepu580_setup_fixed_qp,
};
