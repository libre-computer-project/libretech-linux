// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip VEPU540 (RKVENC v1) hardware backend
 *
 * The encoder of the RK3566 and RK3568. It has one core, a register map of
 * its own and a second register block for the tuning values. The syntax
 * registers have the fields of the VEPU580, so rkvenc-h264.c and
 * rkvenc-hevc.c fill them for both.
 *
 * Supported so far, with a fixed QP, in NV12, up to 1920x1088: I and P pictures
 * of H.264 in sizes that are multiples of 16, and of HEVC in sizes that are
 * multiples of 8. MPP splits wider HEVC pictures into tiles.
 *
 * The values are those of Rockchip's open sources. A bracket behind a value
 * is the line it comes from:
 *
 *   [n]   MPP 9b56348cc613, mpp/hal/rkenc/h264e/hal_h264e_vepu541.c
 *   [Hn]  MPP, mpp/hal/rkenc/h265e/hal_h265e_vepu541.c
 *   [Kn]  Rockchip's kernel 5.10, drivers/video/rockchip/mpp/mpp_rkvenc.c
 *
 * "Not described" marks a value the vendor sets without saying what it does.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/reset.h>
#include <linux/string.h>
#include <soc/rockchip/pm_domains.h>
#include <soc/rockchip/rockchip_iommu.h>

#include "rkvenc.h"
#include "rkvenc-vepu540-regs.h"

static void vepu540_set_l2(struct rkvenc_core *core, u32 reg, u32 val)
{
	rkvenc_set(core, VEPU540_SHADOW_L2(reg), val);
}

static u32 pack2x16(u16 lo, u16 hi)
{
	return lo | (u32)hi << 16;
}

static u32 pack4x8(u8 a, u8 b, u8 c, u8 d)
{
	return a | (u32)b << 8 | (u32)c << 16 | (u32)d << 24;
}

/* ---- job ---- */

/*
 * Clear the shadow registers and program everything that is not codec
 * specific: bus, source picture, bitstream buffer and slices.
 */
static void vepu540_setup_common(struct rkvenc_ctx *ctx,
				 struct rkvenc_core *core,
				 struct rkvenc_run *run)
{
	unsigned int width = ctx->coded_fmt.fmt.pix_mp.width;
	unsigned int height = ctx->coded_fmt.fmt.pix_mp.height;
	unsigned int align = ctx->coded_fmt_desc->size_align;
	dma_addr_t dst = rkvenc_dst_addr(run);
	struct rkvenc_planes src;

	memset(core->shadow, 0, VEPU540_SHADOW_SIZE);

	/* Bitstream bytes swapped within 64 bits [452], [456] */
	rkvenc_set(core, VEPU540_DTRNS_MAP,
		   FIELD_PREP(VEPU580_DTRNS_MAP_BSW_BUS_EDIN, 7) |
		   VEPU580_DTRNS_MAP_AFBC_BSIZE);
	rkvenc_set(core, VEPU540_DTRNS_CFG, VEPU580_DTRNS_CFG_DSPR_OTSD); /* [462] */
	/* No limit for loading the source and the reference [443] */
	rkvenc_set(core, VEPU540_ENC_WDG, 0);

	/* [490] */
	rkvenc_set(core, VEPU540_ENC_RSL,
		   FIELD_PREP(VEPU540_ENC_RSL_PIC_WD8_M1, ALIGN(width, align) / 8 - 1) |
		   FIELD_PREP(VEPU540_ENC_RSL_PIC_WFILL, ALIGN(width, align) - width) |
		   FIELD_PREP(VEPU540_ENC_RSL_PIC_HD8_M1, ALIGN(height, align) / 8 - 1) |
		   FIELD_PREP(VEPU540_ENC_RSL_PIC_HFILL, ALIGN(height, align) - height));

	/*
	 * MPP leaves src_range at 0 for every YUV format [502], and the
	 * register's description says that 0 clips the source to 16..235. OUT_FMT
	 * is the other way round than in the VEPU580: set, it drops the chroma.
	 */
	rkvenc_set(core, VEPU540_SRC_FMT,
		   FIELD_PREP(VEPU580_SRC_FMT_SRC_CFMT, ctx->raw_fmt->hw_fmt) |
		   (ctx->raw_fmt->rbuv_swap ? VEPU580_SRC_FMT_RBUV_SWAP : 0));
	rkvenc_set(core, VEPU540_SRC_PROC, VEPU580_SRC_PROC_TXA_EN); /* [565] */

	rkvenc_src_planes(ctx, run, &src);
	rkvenc_set(core, VEPU540_ADR_SRC0, src.addr[0]);
	rkvenc_set(core, VEPU540_ADR_SRC1, src.addr[1]);
	/* MPP repeats the chroma address of a two-plane format here [970] */
	rkvenc_set(core, VEPU540_ADR_SRC2, src.addr[2] ?: src.addr[1]);
	rkvenc_set(core, VEPU540_SRC_STRID,
		   FIELD_PREP(VEPU540_SRC_STRID_STRD0, src.ystride) |
		   FIELD_PREP(VEPU540_SRC_STRID_STRD1, src.cstride)); /* [560] */

	/* A ring, as in the VEPU580: the top is the last byte [996] */
	rkvenc_set(core, VEPU540_BSBB_ADDR, dst);
	rkvenc_set(core, VEPU540_BSBT_ADDR, dst + rkvenc_dst_size(run) - 1);
	rkvenc_set(core, VEPU540_BSBR_ADDR, dst);
	rkvenc_set(core, VEPU540_ADR_BSBS, dst + run->hdr_bytes);

	/* One slice, which ends above a width of 1920 [1619], [567] */
	rkvenc_set(core, VEPU540_SLI_SPLT, 0);
	rkvenc_set(core, VEPU540_SLI_CFG, VEPU580_SLI_CFG_SLI_CRS_EN);
}

/*
 * Share of the coarse motion search's memory taken by @rows rows of the
 * window, for a picture of @cols columns of 64 pixels [1338]
 */
static unsigned int vepu540_cme_ram(unsigned int rows, unsigned int cols)
{
	return (rows - 1) * cols * 4 + (18 - rows) * 4 * 7;
}

static void vepu540_setup_me(struct rkvenc_core *core, unsigned int width_mbs,
			     unsigned int height_mbs, unsigned int level_idc,
			     bool intra)
{
	const unsigned int ram_size = 1296;	/* [1328] */
	unsigned int cols = DIV_ROUND_UP(width_mbs, 4);
	unsigned int srch_h, srch_v, window, rows = 1;

	rkvenc_h264_search_range(width_mbs, height_mbs, level_idc,
				 &srch_h, &srch_v);

	rkvenc_set(core, VEPU540_ME_RNGE,
		   FIELD_PREP(VEPU580_ME_RNGE_CME_SRCH_H, srch_h) |
		   FIELD_PREP(VEPU580_ME_RNGE_CME_SRCH_V, srch_v) |
		   FIELD_PREP(VEPU580_ME_RNGE_RME_SRCH_H, 7) |
		   FIELD_PREP(VEPU580_ME_RNGE_RME_SRCH_V, 5)); /* [1313] */
	rkvenc_set(core, VEPU540_ME_CNST,
		   FIELD_PREP(VEPU580_ME_CFG_PMV_MDST_H, intra ? 0 : 5) |
		   FIELD_PREP(VEPU580_ME_CFG_PMV_MDST_V, intra ? 0 : 5) |
		   FIELD_PREP(VEPU580_ME_CFG_MV_LIMIT, 2) |
		   FIELD_PREP(VEPU580_ME_CFG_PMV_NUM, 2)); /* [1324] */

	/* The most rows of the search window that fit [1338] */
	while (rows < 17 && vepu540_cme_ram(rows, cols) < ram_size)
		rows++;
	if (vepu540_cme_ram(rows, cols) > ram_size)
		rows--;

	window = (srch_h + 3) / 4 * 2 + 1;
	if (cols < window)
		window = cols * 2;	/* not described [1357] */

	rkvenc_set(core, VEPU540_ME_RAM,
		   FIELD_PREP(VEPU580_ME_CACH_CME_RAMA_MAX,
			      cols * (min(2 * srch_v + 1, rows) - 1) + window) |
		   FIELD_PREP(VEPU580_ME_CACH_CME_RAMA_H, rows) |
		   FIELD_PREP(VEPU580_ME_CACH_CME_LINEBUF_W, cols));
}

static void vepu540_set_aq(struct rkvenc_core *core, const u8 *tthd,
			   const s8 *step)
{
	unsigned int i;

	for (i = 0; i < 16; i += 4) {
		vepu540_set_l2(core, VEPU540_L2_AQ_TTHD + i,
			       pack4x8(tthd[i], tthd[i + 1], tthd[i + 2],
				       tthd[i + 3]));
		vepu540_set_l2(core, VEPU540_L2_AQ_STP + i,
			       pack4x8(step[i] & 0x3f, step[i + 1] & 0x3f,
				       step[i + 2] & 0x3f, step[i + 3] & 0x3f));
	}
}

static void vepu540_setup_h264_tuning(struct rkvenc_dev *rkvenc,
				      struct rkvenc_core *core, bool intra)
{
	/* Texture thresholds and steps of the adaptive QP [128], [135], [142] */
	static const u8 aq_tthd[16] = {
		0, 0, 0, 0, 3, 3, 5, 5, 8, 8, 8, 15, 15, 20, 25, 25,
	};
	static const s8 aq_step_i[16] = {
		-8, -7, -6, -5, -4, -3, -2, -1, 0, 1, 3, 3, 4, 5, 8, 8,
	};
	static const s8 aq_step_p[16] = {
		-8, -7, -6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 7, 8,
	};
	unsigned int i;

	/* The set for everything but surveillance cameras [816] */
	rkvenc_set(core, VEPU540_IPRD_CSTS,
		   FIELD_PREP(VEPU580_IPRD_CSTS_VTHD_Y, 2501) |
		   FIELD_PREP(VEPU580_IPRD_CSTS_VTHD_C, 2501));

	/* Chroma weights: the list from its start, for P pictures too [806] */
	rkvenc_set(core, VEPU540_KLUT_OFST, intra ? 0 : 3);
	rkvenc_set_klut(core, VEPU540_KLUT_WGT0, 0);

	/* Intra prediction: texture thresholds and cost weights [1405] */
	for (i = 0; i < 3; i++) {
		u32 reg = VEPU540_L2_IPRD_TTHDY4 + 8 * i;

		vepu540_set_l2(core, reg, pack2x16(1, 4));
		vepu540_set_l2(core, reg + 4, pack2x16(9, 36));
	}
	vepu540_set_l2(core, VEPU540_L2_IPRD_TTHD_UL, 2501); /* [1474] */
	vepu540_set_l2(core, VEPU540_L2_IPRD_WGTY8, pack4x8(48, 60, 40, 48));
	vepu540_set_l2(core, VEPU540_L2_IPRD_WGTY4, pack4x8(48, 60, 40, 48));
	vepu540_set_l2(core, VEPU540_L2_IPRD_WGTY16, pack4x8(48, 60, 40, 48));
	vepu540_set_l2(core, VEPU540_L2_IPRD_WGTC8, pack4x8(36, 42, 28, 32));

	/* Quantisation dead zone in 1/1024 [1478], [1509] */
	vepu540_set_l2(core, VEPU540_L2_QNT_BIAS,
		       FIELD_PREP(VEPU580_RDO_QUANT_F_BIAS_I, intra ? 683 : 583) |
		       FIELD_PREP(VEPU580_RDO_QUANT_F_BIAS_P, 171));

	/* Against ringing [1480], [1515], [1574] */
	vepu540_set_l2(core, VEPU540_L2_ATR_THD0, pack2x16(1, 4));
	vepu540_set_l2(core, VEPU540_L2_ATR_THD1,
		       FIELD_PREP(VEPU580_ATR_THD1_THD2, intra ? 36 : 81) |
		       FIELD_PREP(VEPU580_ATR_THD1_THDQP, 45));
	vepu540_set_l2(core, VEPU540_L2_ATR_WGT16,
		       intra ? pack4x8(16, 16, 16, 0) : pack4x8(18, 17, 16, 0));
	vepu540_set_l2(core, VEPU540_L2_ATR_WGT8, pack4x8(20, 20, 20, 0));
	vepu540_set_l2(core, VEPU540_L2_ATR_WGT4,
		       intra ? pack4x8(20, 18, 16, 0) : pack4x8(18, 17, 16, 0));
	vepu540_set_l2(core, VEPU540_L2_ATR1_THD0, pack2x16(1, 4));
	vepu540_set_l2(core, VEPU540_L2_ATR1_THD1, 49);

	/* Against flicker; switched off in the RDO configuration [834] */
	vepu540_set_l2(core, VEPU540_L2_ATF_TTHD, pack2x16(0, 64));
	vepu540_set_l2(core, VEPU540_L2_ATF_TTHD + 4, pack2x16(144, 2500));
	vepu540_set_l2(core, VEPU540_L2_ATF_STHD0, pack2x16(80, 280));
	vepu540_set_l2(core, VEPU540_L2_ATF_STHD1, pack2x16(144, 192));
	vepu540_set_l2(core, VEPU540_L2_ATF_WGT0, pack2x16(26, 24));
	vepu540_set_l2(core, VEPU540_L2_ATF_WGT1, pack2x16(19, 22));
	vepu540_set_l2(core, VEPU540_L2_ATF_WGT2, pack2x16(19, 19));
	vepu540_set_l2(core, VEPU540_L2_ATF_OFST0, pack2x16(3500, 3500));
	vepu540_set_l2(core, VEPU540_L2_ATF_OFST1, pack2x16(0, 3500));
	vepu540_set_l2(core, VEPU540_L2_ATF_OFST2, pack2x16(1000, 0));

	/* RDO lambda: group A for I, group B for P pictures [585] */
	if (!intra)
		rkvenc_or(core, VEPU540_ENC_PIC, VEPU540_ENC_PIC_LAMB_MOD_SEL);
	/* Group A is one step of 2^(1/3) above group B [1551] */
	for (i = 0; i < 52; i++) {
		vepu540_set_l2(core, VEPU540_L2_RDO_WGTA_QP(i),
			       vepu580_h264_lambda[i + 6]);
		vepu540_set_l2(core, VEPU540_L2_RDO_WGTB_QP(i),
			       vepu580_h264_lambda[i + 5]);
	}

	vepu540_set_aq(core, aq_tthd, intra ? aq_step_i : aq_step_p);

	/* The penalty itself is off [1475], its constant is set [1570] */
	vepu540_set_l2(core, VEPU540_L2_RME_MVD_PNSH,
		       FIELD_PREP(VEPU540_L2_RME_MVD_PNSH_CNST, 16000));
}

/*
 * HEVC motion search. The registers are set for I pictures too, as in MPP. The
 * range is in units of 32 pixels here [H1300], one less than half of the area.
 */
static void vepu540_setup_hevc_me(struct rkvenc_core *core, unsigned int width,
				  unsigned int height, bool colmv_stor,
				  bool colmv_load)
{
	unsigned int range_w = 384, range_h = 256;	/* [H1260] */

	if (width < range_w + 60)
		range_w = min(width, range_w) / 4 * 2;
	if (height < range_h + 60)
		range_h = min(height, range_h) / 4 * 2;

	rkvenc_set(core, VEPU540_ME_RNGE,
		   FIELD_PREP(VEPU580_ME_RNGE_CME_SRCH_H, (range_w / 2 - 1) / 16) |
		   FIELD_PREP(VEPU580_ME_RNGE_CME_SRCH_V, (range_h / 2 - 1) / 16) |
		   FIELD_PREP(VEPU580_ME_RNGE_RME_SRCH_H, 7) |
		   FIELD_PREP(VEPU580_ME_RNGE_RME_SRCH_V, 5) |
		   FIELD_PREP(VEPU580_ME_RNGE_DLT_FRM_NUM, 1));
	rkvenc_set(core, VEPU540_ME_CNST,
		   FIELD_PREP(VEPU580_ME_CFG_PMV_MDST_H, 5) |
		   FIELD_PREP(VEPU580_ME_CFG_PMV_MDST_V, 5) |
		   FIELD_PREP(VEPU580_ME_CFG_PMV_NUM, 2) |
		   (colmv_stor ? VEPU580_ME_CFG_COLMV_STOR : 0) |
		   (colmv_load ? VEPU580_ME_CFG_COLMV_LOAD : 0)); /* [H1307] */
}

/* Memory of the coarse motion search. There is one tile, the whole picture. */
static void vepu540_setup_hevc_cime(struct rkvenc_core *core, unsigned int width,
				    unsigned int tile_x, unsigned int tile_w)
{
	const unsigned int ram_size = 1296;	/* [H1384] */
	/* For the largest search range, whatever is set [H1402] */
	const unsigned int window = 7, window_rows = 5;
	unsigned int cols = tile_w, rows = 4, used, l2_tag;

	/* The most rows of the search window that fit, in steps of 4 [H1389] */
	for (;;) {
		used = (rows - 4) * cols * 4 + (24 - rows) * 4 * 7;
		if (used >= ram_size || rows >= 17)
			break;
		rows += 4;
	}
	if (used > ram_size)
		rows -= 4;

	/* [H1344] */
	if (cols <= 8)
		l2_tag = 0;
	else if (cols <= 16)
		l2_tag = 1;
	else
		l2_tag = 2;

	/* The doubled width of a narrow picture is not described [H1408] */
	rkvenc_set(core, VEPU540_ME_RAM,
		   FIELD_PREP(VEPU580_ME_CACH_CME_RAMA_MAX,
			      cols * (min(window_rows, rows / 4) - 1) +
			      (cols >= window ? window : cols * 2)) |
		   FIELD_PREP(VEPU580_ME_CACH_CME_RAMA_H, rows) |
		   FIELD_PREP(VEPU580_ME_CACH_CACH_L2_TAG, l2_tag) |
		   FIELD_PREP(VEPU580_ME_CACH_CME_LINEBUF_W, cols));
}

/*
 * Chroma weights of HEVC [H1615], another list than that of H.264: 128, 161 and
 * 204, doubled again and again up to the 18 bits of a weight, the last one 0.
 * Three weights in two registers, the second one split after its 9 low bits.
 */
static const u32 vepu540_hevc_klut[] = {
	0x50800080, 0x00330000, 0xa1000100, 0x00660000, 0x42000200, 0x00cc0001,
	0x84000400, 0x01980002, 0x08000800, 0x03300005, 0x10001000, 0x0660000a,
	0x20002000, 0x0cc00014, 0x40004000, 0x19800028, 0x80008000, 0x33000050,
	0x00010000, 0x660000a1, 0x00020000, 0xcc000142, 0xff83ffff, 0x000001ff,
};

static void vepu540_setup_hevc_tuning(struct rkvenc_core *core, bool intra)
{
	/* Texture thresholds and steps of the adaptive QP [H138], [H145] */
	static const u8 aq_tthd[16] = {
		0, 0, 0, 0, 3, 3, 5, 5, 8, 8, 8, 15, 15, 20, 25, 35,
	};
	static const s8 aq_step[16] = {
		-8, -7, -6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 7, 8,
	};
	unsigned int i;

	/* Chroma weights: the list from its start or 3 further on [H1614] */
	rkvenc_set(core, VEPU540_KLUT_OFST, intra ? 0 : 3);
	for (i = 0; i < ARRAY_SIZE(vepu540_hevc_klut); i++)
		rkvenc_set(core, VEPU540_KLUT_WGT0 + 4 * i, vepu540_hevc_klut[i]);

	/* Intra cost thresholds and weights of 32x32 and 16x16 [H538] */
	vepu540_set_l2(core, VEPU540_L2_HEVC_LVL32_CST_THD, pack2x16(2, 6));
	vepu540_set_l2(core, VEPU540_L2_HEVC_LVL32_CST_THD + 4, pack2x16(16, 36));
	vepu540_set_l2(core, VEPU540_L2_HEVC_LVL16_CST_THD, pack2x16(2, 6));
	vepu540_set_l2(core, VEPU540_L2_HEVC_LVL16_CST_THD + 4, pack2x16(16, 36));
	vepu540_set_l2(core, VEPU540_L2_HEVC_LVL32_CST_WGT, pack4x8(23, 22, 21, 20));
	vepu540_set_l2(core, VEPU540_L2_HEVC_LVL32_CST_WGT + 4, pack4x8(22, 24, 26, 0));
	vepu540_set_l2(core, VEPU540_L2_HEVC_LVL16_CST_WGT, pack4x8(17, 17, 17, 18));
	vepu540_set_l2(core, VEPU540_L2_HEVC_LVL16_CST_WGT + 4, pack4x8(17, 18, 18, 0));

	/* Quantisation dead zone in 1/1024 [H542] */
	vepu540_set_l2(core, VEPU540_L2_QNT_BIAS,
		       FIELD_PREP(VEPU580_RDO_QUANT_F_BIAS_I, 171) |
		       FIELD_PREP(VEPU580_RDO_QUANT_F_BIAS_P, 85));

	/* Against flicker, I32, I16, P64, P32, P16; not described [H560], [H580] */
	for (i = 0; i < VEPU540_L2_HEVC_ATF_THD_NUM; i++)
		vepu540_set_l2(core, VEPU540_L2_HEVC_ATF_THD(i), pack2x16(0, 63));
	vepu540_set_l2(core, VEPU540_L2_HEVC_ATF_WGT_I, pack2x16(16, 16));
	vepu540_set_l2(core, VEPU540_L2_HEVC_ATF_WGT_P, pack2x16(16, 16));
	vepu540_set_l2(core, VEPU540_L2_HEVC_ATF_WGT_P16, 16);

	/*
	 * RDO lambda: group A for I, group B for P pictures [H588], [H1580].
	 * Some differ by 1 from MPP's, which rounds in another way.
	 */
	if (!intra)
		rkvenc_or(core, VEPU540_ENC_PIC, VEPU540_ENC_PIC_LAMB_MOD_SEL);
	for (i = 0; i < 52; i++) {
		vepu540_set_l2(core, VEPU540_L2_HEVC_IPRD_WGT_QP(i),
			       rkvenc_hevc_lambda_satd(i));
		vepu540_set_l2(core, VEPU540_L2_RDO_WGTA_QP(i),
			       rkvenc_hevc_lambda_rdo(true, i));
		vepu540_set_l2(core, VEPU540_L2_RDO_WGTB_QP(i),
			       rkvenc_hevc_lambda_rdo(false, i));
	}

	vepu540_set_aq(core, aq_tthd, aq_step);

	/* The values that are not the VEPU580's: 640, 0 and 18 [H491], [H509] */
	rkvenc_set_hevc_intra_modes(core,
				    VEPU540_SHADOW_L2(VEPU540_L2_HEVC_PRE_INTRA_CLA) -
				    VEPU580_HEVC_PRE_INTRA_CLA(0, 0),
				    VEPU540_SHADOW_L2(VEPU540_L2_HEVC_SOBEL) -
				    VEPU580_HEVC_I16_SOBEL_T, 640, 0, 18);
}

/* The codec of the picture that is being set up or started */
static bool vepu540_is_hevc(struct rkvenc_core *core)
{
	return FIELD_GET(VEPU580_ENC_PIC_ENC_STND,
			 core->shadow[VEPU540_ENC_PIC / 4]) == VEPU580_ENC_STND_HEVC;
}

/*
 * MPP leaves the row rate control and the adaptive QP on and pins the QP with
 * equal limits [871]. Here both are off, as in the RK3588's fixed QP mode, and
 * the limits are the same.
 */
static void vepu540_setup_fixed_qp(struct rkvenc_core *core, unsigned int qp)
{
	u32 five = qp | qp << 6 | qp << 12 | qp << 18 | qp << 24;

	rkvenc_or(core, VEPU540_ENC_PIC, FIELD_PREP(VEPU580_ENC_PIC_PIC_QP, qp));
	rkvenc_set(core, VEPU540_RC_CFG, 0);
	rkvenc_set(core, VEPU540_RC_QP,
		   FIELD_PREP(VEPU580_RC_QP_MAX, qp) |
		   FIELD_PREP(VEPU580_RC_QP_MIN, qp));
	/* For HEVC, MPP has both off too and leaves the areas at 0 [H1015] */
	if (vepu540_is_hevc(core))
		return;

	/* The limits of the eight areas, qpmap_mode 1 [903] */
	rkvenc_set(core, VEPU540_ROI_QTHD0, five);
	rkvenc_set(core, VEPU540_ROI_QTHD0 + 4, five);
	rkvenc_set(core, VEPU540_ROI_QTHD0 + 8, five);
	rkvenc_set(core, VEPU540_ROI_QTHD0 + 12, qp | 1 << 30);
}

/*
 * The row rate control. RC_TGT is the target of a block, and after each row
 * the hardware compares the size with it, in bits, and changes the QP by one
 * of the nine steps, of which five are used.
 *
 * The thresholds are our own. A QP step changes the size by about 12%, so
 * half a picture makes up for a deviation of 1/16 of the picture with one
 * step and of 1/8 with two. Half a row is the least that means anything.
 * The text of MPP does not say whether the deviation is that of the picture
 * so far or of the last row; for the last row these thresholds are seldom
 * reached, and the QP then stays that of the picture.
 */
static void vepu540_setup_row_rc(struct rkvenc_core *core,
				 const struct vepu580_row_rc *cfg,
				 unsigned int qp, unsigned int qp_min,
				 unsigned int qp_max, unsigned int qp_range,
				 u64 target_bits, unsigned int num_blocks,
				 unsigned int blocks_per_row)
{
	u32 max_tgt = FIELD_MAX(VEPU580_RC_TGT_CTU_EBIT);
	u32 tgt = min_t(u64, div_u64(target_bits << 4, num_blocks), max_tgt);
	u32 pic_bits = div_u64((u64)tgt * num_blocks, 16);
	u32 row_bits = div_u64((u64)tgt * blocks_per_row, 16);
	s32 thd = clamp_t(u32, max(pic_bits / 16, row_bits / 2), 1, S32_MAX / 2);
	unsigned int i;

	rkvenc_or(core, VEPU540_ENC_PIC, FIELD_PREP(VEPU580_ENC_PIC_PIC_QP, qp));
	rkvenc_set(core, VEPU540_RC_CFG,
		   VEPU580_RC_CFG_RC_EN |
		   FIELD_PREP(VEPU540_RC_CFG_RC_CTU_NUM, blocks_per_row));
	rkvenc_set(core, VEPU540_RC_QP,
		   FIELD_PREP(VEPU580_RC_QP_RANGE, qp_range) |
		   FIELD_PREP(VEPU580_RC_QP_MAX, qp_max) |
		   FIELD_PREP(VEPU580_RC_QP_MIN, qp_min));
	rkvenc_set(core, VEPU540_RC_TGT, FIELD_PREP(VEPU580_RC_TGT_CTU_EBIT, tgt));

	rkvenc_set(core, VEPU540_RC_ADJ0, 0);
	rkvenc_set(core, VEPU540_RC_ADJ1, 0);
	for (i = 0; i < 9; i++)
		rkvenc_or(core, i < 5 ? VEPU540_RC_ADJ0 : VEPU540_RC_ADJ1,
			  VEPU580_RC_ADJ_QP(i < 5 ? i : i - 5, cfg->qp_adj[i]));

	rkvenc_set(core, VEPU540_RC_DTHD(0), -2 * thd);
	rkvenc_set(core, VEPU540_RC_DTHD(1), -thd);
	rkvenc_set(core, VEPU540_RC_DTHD(2), thd);
	rkvenc_set(core, VEPU540_RC_DTHD(3), 2 * thd);
	for (i = 4; i < 9; i++)
		rkvenc_set(core, VEPU540_RC_DTHD(i), S32_MAX);

	if (vepu540_is_hevc(core))
		return;

	/* The limits of the eight areas, qpmap_mode 1 [903] */
	rkvenc_set(core, VEPU540_ROI_QTHD0,
		   qp_min | qp_max << 6 | qp_min << 12 | qp_max << 18 |
		   qp_min << 24);
	rkvenc_set(core, VEPU540_ROI_QTHD0 + 4,
		   qp_max | qp_min << 6 | qp_max << 12 | qp_min << 18 |
		   qp_max << 24);
	rkvenc_set(core, VEPU540_ROI_QTHD0 + 8,
		   qp_min | qp_max << 6 | qp_min << 12 | qp_max << 18 |
		   qp_min << 24);
	rkvenc_set(core, VEPU540_ROI_QTHD0 + 12, qp_max | 1 << 30);
}

/* ---- hardware ---- */

static void vepu540_hw_start(struct rkvenc_core *core)
{
	bool hevc = vepu540_is_hevc(core);
	u32 l2_end = hevc ? VEPU540_L2_HEVC_END : VEPU540_L2_END;
	u32 reg;

	writel_relaxed(1, core->regs + VEPU540_CLR_CACHE); /* [K437] */

	/*
	 * The palette of the overlay must not run on the core clock while the
	 * registers are written [K446].
	 */
	writel(0, core->regs + VEPU540_OSD_CFG);

	for (reg = VEPU540_L2_START; reg < l2_end; reg += 4) {
		writel_relaxed(reg, core->regs + VEPU540_L2_ADDR);
		writel_relaxed(core->shadow[VEPU540_SHADOW_L2(reg) / 4],
			       core->regs + VEPU540_L2_WDATA);
	}

	/* From the last register to the first, the reason not described [K467] */
	for (reg = VEPU540_FRAME_END; reg > VEPU540_FRAME_START; reg -= 4)
		writel_relaxed(core->shadow[reg / 4 - 1], core->regs + reg - 4);

	writel_relaxed(0, core->regs + VEPU540_INT_STA);
	writel_relaxed(VEPU540_INT_ALL, core->regs + VEPU540_INT_CLR);
	writel_relaxed(0, core->regs + VEPU540_INT_MSK);
	writel_relaxed(VEPU580_INT_ENC_DONE | (VEPU580_INT_ERROR & VEPU540_INT_ALL),
		       core->regs + VEPU540_INT_EN);
	writel_relaxed(0, core->regs + VEPU540_LKT_ADDR);
	writel_relaxed(0, core->regs + VEPU540_ENC_CLR);

	rkvenc_arm_watchdog(core);

	/*
	 * writel() orders all the relaxed writes above before the start [406].
	 * For HEVC, MPP leaves DONE_TMVP_EN off [H1551].
	 */
	writel(FIELD_PREP(VEPU540_ENC_STRT_CMD, VEPU540_ENC_STRT_CMD_ONE_FRAME) |
	       VEPU540_ENC_STRT_CLK_GATE_EN |
	       (hevc ? 0 : VEPU540_ENC_STRT_DONE_TMVP_EN),
	       core->regs + VEPU540_ENC_STRT);
}

/*
 * Reset the block and its IOMMU. The bus is held idle meanwhile: resetting a
 * bus master with transactions in flight can hang the interconnect. While it
 * is held, no register of the power domain can be reached. The domain holds
 * the encoder and its IOMMU only.
 */
static int vepu540_cru_reset(struct rkvenc_core *core)
{
	int ret;

	ret = rockchip_pmu_idle_request(core->dev, true);
	if (ret && ret != -EOPNOTSUPP) {
		dev_err(core->dev, "bus did not go idle (%d), no reset\n", ret);
	} else {
		reset_control_assert(core->rstc);
		udelay(5);
		reset_control_deassert(core->rstc);
		if (ret)
			return 0;
	}

	/* Also after a failed request, which would keep the bus closed */
	if (rockchip_pmu_idle_request(core->dev, false)) {
		dev_err(core->dev, "bus did not leave idle, giving up\n");
		core->bus_closed = true;
		return -EIO;
	}

	return ret;
}

/*
 * The vendor resets the block after every error [K536], [K1266]. The caller
 * keeps the interrupt handler from running.
 */
static void vepu540_hw_reset(struct rkvenc_core *core)
{
	u32 sta;
	int ret;

	core->reset_failed = true;

	/* Let the DMA end its transactions; masked, but seen in the status */
	writel(VEPU540_INT_ALL, core->regs + VEPU540_INT_MSK);
	writel(VEPU540_INT_ALL, core->regs + VEPU540_INT_EN);
	writel(VEPU540_ENC_CLR_SAFE, core->regs + VEPU540_ENC_CLR);
	if (readl_poll_timeout_atomic(core->regs + VEPU540_INT_STA, sta,
				      sta & VEPU580_INT_SCLR_DONE, 1, 100))
		dev_warn(core->dev, "safe clear timed out, irq status %#x\n", sta);
	writel(0, core->regs + VEPU540_ENC_CLR);
	writel(VEPU540_INT_ALL, core->regs + VEPU540_INT_CLR);
	writel(0, core->regs + VEPU540_INT_STA);

	ret = vepu540_cru_reset(core);
	if (ret) {
		/* The handler reads a register: keep it off for good */
		if (core->bus_closed)
			disable_irq_nosync(core->irq);
		return;
	}

	/* The reset turned the IOMMU's paging off */
	ret = rockchip_iommu_restore(core->dev);
	if (ret) {
		dev_err(core->dev, "cannot restore the IOMMU: %d\n", ret);
		return;
	}

	core->reset_failed = false;
}

/*
 * After a reset that failed the block may be busy or its IOMMU off, and a
 * picture would go to physical addresses: reset again, or refuse the job.
 */
static int vepu540_hw_prepare(struct rkvenc_core *core)
{
	if (core->bus_closed)
		return -EIO;
	if (core->reset_failed) {
		disable_irq(core->irq);
		vepu540_hw_reset(core);
		enable_irq(core->irq);
		if (core->reset_failed)
			return -EIO;
	}

	/* After a system resume it can be off with the core on */
	if (rockchip_iommu_bypassed(core->dev)) {
		dev_err_ratelimited(core->dev, "the IOMMU is off, job refused\n");
		return -EIO;
	}

	return 0;
}

static void vepu540_read_feedback(struct rkvenc_core *core,
				  struct rkvenc_feedback *fb)
{
	void __iomem *r = core->regs;
	u32 sse_qp = readl_relaxed(r + VEPU540_ST_SSE_QP);
	unsigned int i;

	fb->bs_len = FIELD_GET(VEPU540_ST_BSL_BS_LGTH,
			       readl_relaxed(r + VEPU540_ST_BSL));
	fb->sse = readl_relaxed(r + VEPU540_ST_SSE_L32) |
		  (u64)FIELD_GET(VEPU540_ST_SSE_QP_SSE_H8, sse_qp) << 32;
	fb->qp_sum = FIELD_GET(VEPU540_ST_SSE_QP_QP_SUM, sse_qp);
	fb->madi = readl_relaxed(r + VEPU540_ST_MADI);
	fb->madp = readl_relaxed(r + VEPU540_ST_MADP);
	for (i = 0; i < RKVENC_PNUM_COUNT; i++)
		fb->pnum[i] = readl_relaxed(r + VEPU540_ST_PNUM_P64 + 4 * i);
	fb->intra_blocks = fb->pnum[RKVENC_PNUM_I16] + fb->pnum[RKVENC_PNUM_I8] +
			   fb->pnum[RKVENC_PNUM_I4];

	fb->qp_min = -1;
	fb->qp_max = -1;
	for (i = 0; i < 52; i++) {
		if (!FIELD_GET(VEPU540_ST_B8_QP_NUM,
			       readl_relaxed(r + VEPU540_ST_B8_QP(i))))
			continue;
		if (fb->qp_min < 0)
			fb->qp_min = i;
		fb->qp_max = i;
	}
}

static const struct rkvenc_h264_regs vepu540_h264_regs = {
	.enc_pic = VEPU540_ENC_PIC,
	.rfpw_h = VEPU540_RFPW_H_ADDR,
	.rfpw_b = VEPU540_RFPW_B_ADDR,
	.rfpr_h = VEPU540_RFPR_H_ADDR,
	.rfpr_b = VEPU540_RFPR_B_ADDR,
	.dspw = VEPU540_DSPW_ADDR,
	.dspr = VEPU540_DSPR_ADDR,
	.rdo_cfg = VEPU540_RDO_CFG,
	.nal = VEPU540_H264_SYNT_NAL,
	.sps = VEPU540_H264_SYNT_SPS,
	.pps = VEPU540_H264_SYNT_PPS,
	.sli0 = VEPU540_H264_SYNT_SLI0,
	.sli1 = VEPU540_H264_SYNT_SLI1,
	.sli2 = VEPU540_H264_SYNT_SLI2,
	.refm0 = VEPU540_H264_SYNT_REFM0,
	.refm1 = VEPU540_H264_SYNT_REFM1,
	.refm2 = VEPU540_H264_SYNT_REFM2,
};

static const struct rkvenc_hevc_regs vepu540_hevc_regs = {
	.enc_pic = VEPU540_ENC_PIC,
	.dtrns_cfg = VEPU540_DTRNS_CFG,
	.src_proc = VEPU540_SRC_PROC,
	.rfpw_h = VEPU540_RFPW_H_ADDR,
	.rfpw_b = VEPU540_RFPW_B_ADDR,
	.rfpr_h = VEPU540_RFPR_H_ADDR,
	.rfpr_b = VEPU540_RFPR_B_ADDR,
	.dspw = VEPU540_DSPW_ADDR,
	.dspr = VEPU540_DSPR_ADDR,
	.cmvw = VEPU540_CMVW_ADDR,
	.cmvr = VEPU540_CMVR_ADDR,
	.lpfw = VEPU540_LPFW_ADDR,
	.lpfr = VEPU540_LPFR_ADDR,
	.bsbs = VEPU540_ADR_BSBS,
	.rdo_cfg = VEPU540_RDO_CFG,
	.tile_pos = VEPU540_HEVC_TILE_POS,
	.nal = VEPU540_HEVC_SYNT_NAL,
	.sps = VEPU540_HEVC_SYNT_SPS,
	.pps = VEPU540_HEVC_SYNT_PPS,
	.sli0 = VEPU540_HEVC_SYNT_SLI0,
	.sli1 = VEPU540_HEVC_SYNT_SLI1,
	.sli2 = VEPU540_HEVC_SYNT_SLI2,
	.refm0 = VEPU540_HEVC_SYNT_REFM0,
	.refm1 = VEPU540_HEVC_SYNT_REFM1,
	.refm2 = VEPU540_HEVC_SYNT_REFM2,
	.refm3 = VEPU540_HEVC_SYNT_REFM3,
	.long_refm0 = VEPU540_HEVC_SYNT_LONG_REFM0,
	.long_refm1 = VEPU540_HEVC_SYNT_LONG_REFM1,
	.tile_cfg = VEPU540_HEVC_TILE_CFG,
	.rdo_cu_inter = FIELD_PREP_CONST(VEPU540_HEVC_RDO_CFG_CU_INTER_EN, 0xf), /* [H1626] */
};

static const struct rkvenc_coded_fmt_desc * const vepu540_coded_fmts[] = {
	&rkvenc_vepu540_h264_fmt_desc,
	&rkvenc_vepu540_hevc_fmt_desc,
};

const struct rkvenc_variant vepu540_variant = {
	.card = "rockchip,vepu540",
	.coded_fmts = vepu540_coded_fmts,
	.num_coded_fmts = ARRAY_SIZE(vepu540_coded_fmts),
	.num_raw_fmts = 2,
	.shadow_size = VEPU540_SHADOW_SIZE,
	.int_msk = VEPU540_INT_MSK,
	.int_clr = VEPU540_INT_CLR,
	.int_sta = VEPU540_INT_STA,
	.reset_closes_bus = true,
	.hw_prepare = vepu540_hw_prepare,
	.hw_start = vepu540_hw_start,
	.hw_reset = vepu540_hw_reset,
	.read_feedback = vepu540_read_feedback,
	.h264_regs = &vepu540_h264_regs,
	.h264_rec_height_align = 64,	/* [255] */
	.hevc_regs = &vepu540_hevc_regs,
	.hevc_all_refs = true,		/* [H1437] */
	.hevc_min_p_rows = 2,
	.setup_common = vepu540_setup_common,
	.setup_h264_me = vepu540_setup_me,
	.setup_h264_tuning = vepu540_setup_h264_tuning,
	.setup_hevc_me = vepu540_setup_hevc_me,
	.setup_hevc_cime = vepu540_setup_hevc_cime,
	.setup_hevc_tuning = vepu540_setup_hevc_tuning,
	.setup_row_rc = vepu540_setup_row_rc,
	.setup_fixed_qp = vepu540_setup_fixed_qp,
};
