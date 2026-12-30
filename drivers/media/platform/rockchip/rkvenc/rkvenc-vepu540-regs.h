/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Rockchip VEPU540 (RKVENC v1, RK3566/RK3568) register definitions
 *
 * The manual of the chip has no register chapter for this block. Offsets and
 * fields come from Rockchip's open sources; the number behind an entry is the
 * line of the register's description:
 *
 *   [n]   MPP 9b56348cc613, mpp/hal/rkenc/h264e/hal_h264e_vepu541_reg.h
 *   [Ln]  MPP, the same directory, hal_h264e_vepu541_reg_l2.h
 *   [Hn]  MPP, mpp/hal/rkenc/h265e/hal_h265e_vepu541_reg.h
 *   [Mn]  MPP, the same directory, hal_h265e_vepu54x_reg_l2.h
 *   [Kn]  Rockchip's kernel 5.10, drivers/video/rockchip/mpp/mpp_rkvenc.c
 *
 * MPP drives the VEPU541 and the VEPU540 with the same code, hence the names.
 *
 * Where a field has the same position as in the VEPU580, the VEPU580_* mask
 * is used, and the entry says so. That holds for all of the syntax.
 */

#ifndef RKVENC_VEPU540_REGS_H_
#define RKVENC_VEPU540_REGS_H_

#include <linux/bits.h>

/* Control */
#define VEPU540_ENC_STRT			0x0004	/* [68] */
#define   VEPU540_ENC_STRT_CMD			GENMASK(9, 8)
#define     VEPU540_ENC_STRT_CMD_ONE_FRAME	1
#define   VEPU540_ENC_STRT_CLK_GATE_EN		BIT(16)
#define   VEPU540_ENC_STRT_DONE_TMVP_EN		BIT(18)
#define VEPU540_ENC_CLR				0x0008	/* [98] */
#define   VEPU540_ENC_CLR_SAFE			BIT(0)
#define VEPU540_LKT_ADDR			0x000c	/* [119] */
/* The interrupt bits are VEPU580_INT_*, without VEPU580_INT_LKT_ERR. */
#define VEPU540_INT_EN				0x0010	/* [132] */
#define VEPU540_INT_MSK				0x0014	/* [159] */
#define VEPU540_INT_CLR				0x0018	/* [186] */
#define VEPU540_INT_STA				0x001c	/* [213] */
#define   VEPU540_INT_ALL			GENMASK(8, 0)

/* Frame configuration */
#define VEPU540_ENC_RSL				0x0030	/* [243] */
#define   VEPU540_ENC_RSL_PIC_WD8_M1		GENMASK(8, 0)
#define   VEPU540_ENC_RSL_PIC_WFILL		GENMASK(15, 10)
#define   VEPU540_ENC_RSL_PIC_HD8_M1		GENMASK(24, 16)
#define   VEPU540_ENC_RSL_PIC_HFILL		GENMASK(31, 26)
#define VEPU540_ENC_PIC				0x0034	/* [261], as VEPU580 but for: */
#define   VEPU540_ENC_PIC_LAMB_MOD_SEL		BIT(5)
#define VEPU540_ENC_WDG				0x0038	/* [302] */
#define VEPU540_DTRNS_MAP			0x003c	/* [322], VEPU580_DTRNS_MAP_* */
#define VEPU540_DTRNS_CFG			0x0040	/* [392], VEPU580_DTRNS_CFG_* */
#define VEPU540_SRC_FMT				0x0044	/* [446], as VEPU580 but for: */
#define   VEPU540_SRC_FMT_OUT_YUV400		BIT(7)
#define VEPU540_SRC_PROC			0x0058	/* [554], VEPU580_SRC_PROC_* */
#define VEPU540_SLI_CFG				0x005c	/* [578], VEPU580_SLI_CFG_* */
#define VEPU540_HEVC_TILE_CFG			0x005c	/* [H245], VEPU540_SLI_CFG for H.264 */
#define VEPU540_HEVC_TILE_POS			0x0060	/* [H253] */
#define VEPU540_KLUT_OFST			0x0064	/* [595] */
#define VEPU540_KLUT_WGT0			0x0068	/* [606] */
#define VEPU540_RC_CFG				0x00c8	/* [916] */
#define VEPU540_RC_QP				0x00cc	/* [937], VEPU580_RC_QP_* */
#define   VEPU540_RC_CFG_RC_CTU_NUM		GENMASK(31, 16)
#define VEPU540_RC_TGT				0x00d0	/* VEPU580_RC_TGT_* */
#define VEPU540_RC_ADJ0				0x00d4	/* VEPU580_RC_ADJ_QP() */
#define VEPU540_RC_ADJ1				0x00d8
#define VEPU540_RC_DTHD(i)			(0x00dc + 4 * (i)) /* i < 9 */
#define VEPU540_ROI_QTHD0			0x0100	/* [1015] */
#define VEPU540_PIC_OFST			0x0110	/* [1091] */
#define VEPU540_SRC_STRID			0x0114	/* [1105] */
#define   VEPU540_SRC_STRID_STRD0		GENMASK(15, 0)
#define   VEPU540_SRC_STRID_STRD1		GENMASK(31, 16)
#define VEPU540_ADR_SRC0			0x0118	/* [1125] */
#define VEPU540_ADR_SRC1			0x011c	/* [1146] */
#define VEPU540_ADR_SRC2			0x0120	/* [1159] */
#define VEPU540_RFPW_H_ADDR			0x0128	/* [1182] */
#define VEPU540_RFPW_B_ADDR			0x012c	/* [1196] */
#define VEPU540_RFPR_H_ADDR			0x0130	/* [1210] */
#define VEPU540_RFPR_B_ADDR			0x0134	/* [1224] */
#define VEPU540_CMVW_ADDR			0x0138	/* [H546] */
#define VEPU540_CMVR_ADDR			0x013c	/* [H547] */
#define VEPU540_DSPW_ADDR			0x0140	/* [1258] */
#define VEPU540_DSPR_ADDR			0x0144	/* [1268] */
#define VEPU540_BSBT_ADDR			0x014c	/* [1288] */
#define VEPU540_BSBB_ADDR			0x0150	/* [1298] */
#define VEPU540_BSBR_ADDR			0x0154	/* [1308] */
#define VEPU540_ADR_BSBS			0x0158	/* [1324] */
#define VEPU540_SLI_SPLT			0x015c	/* [1339] */
#define VEPU540_ME_RNGE				0x0164	/* [1378], VEPU580_ME_RNGE_* */
#define VEPU540_ME_CNST				0x0168	/* [1397], VEPU580_ME_CFG_* */
#define VEPU540_ME_RAM				0x016c	/* [1437], VEPU580_ME_CACH_* */
#define VEPU540_LPFW_ADDR			0x017c	/* [H622] */
#define VEPU540_LPFR_ADDR			0x0180	/* [H623] */
#define VEPU540_IPRD_CSTS			0x0194	/* [1523], VEPU580_IPRD_CSTS_* */

/* H.264 syntax, all with the fields of the VEPU580 */
#define VEPU540_RDO_CFG				0x0198	/* [1537], VEPU580_RDO_CFG_* */
#define VEPU540_H264_SYNT_NAL			0x019c	/* [1597] */
#define VEPU540_H264_SYNT_SPS			0x01a0	/* [1610] */
#define VEPU540_H264_SYNT_PPS			0x01a4	/* [1625] */
#define VEPU540_H264_SYNT_SLI0			0x01a8	/* [1654] */
#define VEPU540_H264_SYNT_SLI1			0x01ac	/* [1675] */
#define VEPU540_H264_SYNT_SLI2			0x01b0	/* [1687] */
#define VEPU540_H264_SYNT_REFM0			0x01b4	/* [1708] */
#define VEPU540_H264_SYNT_REFM1			0x01b8	/* [1739] */
#define VEPU540_H264_SYNT_REFM2			0x01c8	/* [1815] */
#define VEPU540_OSD_CFG				0x01c0	/* [1766] */

/* HEVC syntax, all with the fields of the VEPU580 */
#define VEPU540_HEVC_SYNT_LONG_REFM0		0x0170	/* [H608] */
#define VEPU540_HEVC_SYNT_LONG_REFM1		0x0174	/* [H614] */
#define VEPU540_HEVC_SYNT_NAL			0x019c	/* [H649] */
#define VEPU540_HEVC_SYNT_SPS			0x01a0	/* [H661] */
#define VEPU540_HEVC_SYNT_PPS			0x01a4	/* [H680] */
#define VEPU540_HEVC_SYNT_SLI0			0x01a8	/* [H702] */
#define VEPU540_HEVC_SYNT_SLI1			0x01ac	/* [H718] */
#define VEPU540_HEVC_SYNT_SLI2			0x01b0	/* [H725] */
#define VEPU540_HEVC_SYNT_REFM0			0x01b4	/* [H735] */
#define VEPU540_HEVC_SYNT_REFM1			0x01b8	/* [H749] */
#define VEPU540_HEVC_SYNT_REFM2			0x01c8	/* [H778] */
#define VEPU540_HEVC_SYNT_REFM3			0x01cc	/* [H784] */
/*
 * VEPU540_RDO_CFG for HEVC [H643]: VEPU580_HEVC_RDO_CFG_*, but for the inter CU
 * shapes. VEPU580_HEVC_RDO_CFG_CCWA_E is called chrm_klut_en here.
 */
#define   VEPU540_HEVC_RDO_CFG_CU_INTER_EN	GENMASK(9, 6)

#define VEPU540_FRAME_START			VEPU540_ENC_RSL
#define VEPU540_FRAME_END			0x0210

/* Status */
#define VEPU540_ST_BSL				0x0210	/* [1855] */
#define   VEPU540_ST_BSL_BS_LGTH		GENMASK(26, 0)
#define VEPU540_ST_SSE_L32			0x0214	/* [1866] */
#define VEPU540_ST_SSE_QP			0x0218	/* [1875] */
#define   VEPU540_ST_SSE_QP_QP_SUM		GENMASK(21, 0)
#define   VEPU540_ST_SSE_QP_SSE_H8		GENMASK(31, 24)
/* P64, P32, P16, P8, I32, I16, I8, I4: the order of enum rkvenc_pnum */
#define VEPU540_ST_PNUM_P64			0x0244	/* [2039] */
#define VEPU540_ST_B8_QP(qp)			(0x0264 + 4 * (qp))	/* [2127] */
#define   VEPU540_ST_B8_QP_NUM			GENMASK(17, 0)
#define VEPU540_ST_MADP				0x0334	/* [2142] */
#define VEPU540_ST_MADI				0x033c	/* [2167] */

/*
 * The second register block is reached through an address and a data register,
 * one word at a time [L24], [K381].
 */
#define VEPU540_L2_ADDR				0x03f0
#define VEPU540_L2_WDATA			0x03f4

#define VEPU540_L2_IPRD_TTHDY4			0x0004	/* [L54] */
#define VEPU540_L2_IPRD_TTHDC8			0x000c	/* [L61] */
#define VEPU540_L2_IPRD_TTHDY8			0x0014	/* [L68] */
#define VEPU540_L2_IPRD_TTHD_UL			0x001c	/* [L75] */
#define VEPU540_L2_IPRD_WGTY8			0x0020	/* [L82] */
#define VEPU540_L2_IPRD_WGTY4			0x0024	/* [L89] */
#define VEPU540_L2_IPRD_WGTY16			0x0028	/* [L96] */
#define VEPU540_L2_IPRD_WGTC8			0x002c	/* [L103] */
#define VEPU540_L2_QNT_BIAS			0x0030	/* [L110], VEPU580_RDO_QUANT_* */
#define VEPU540_L2_ATR_THD0			0x0034	/* [L123] */
#define VEPU540_L2_ATR_THD1			0x0038	/* [L137], VEPU580_ATR_THD1_* */
#define VEPU540_L2_ATR_WGT16			0x003c	/* [L151] */
#define VEPU540_L2_ATR_WGT8			0x0040	/* [L166] */
#define VEPU540_L2_ATR_WGT4			0x0044	/* [L181] */
#define VEPU540_L2_ATF_TTHD			0x0048	/* [L196] */
#define VEPU540_L2_ATF_STHD0			0x0050	/* [L203] */
#define VEPU540_L2_ATF_STHD1			0x0054	/* [L217] */
#define VEPU540_L2_ATF_WGT0			0x0058	/* [L231] */
#define VEPU540_L2_ATF_WGT1			0x005c	/* [L245] */
#define VEPU540_L2_ATF_WGT2			0x0060	/* [L259] */
#define VEPU540_L2_ATF_OFST0			0x0064	/* [L273] */
#define VEPU540_L2_ATF_OFST1			0x0068	/* [L287] */
#define VEPU540_L2_ATF_OFST2			0x006c	/* [L301] */
#define VEPU540_L2_RDO_WGTA_QP(qp)		(0x0140 + 4 * (qp))	/* [L322] */
#define VEPU540_L2_RDO_WGTB_QP(qp)		(0x0210 + 4 * (qp))	/* [L329] */
#define VEPU540_L2_AQ_TTHD			0x02e4	/* [L348] */
#define VEPU540_L2_AQ_STP			0x02f4	/* [L356] */
#define VEPU540_L2_RME_MVD_PNSH			0x0304	/* [L369] */
#define   VEPU540_L2_RME_MVD_PNSH_CNST		GENMASK(19, 6)
#define VEPU540_L2_ATR1_THD0			0x0308	/* [L388] */
#define VEPU540_L2_ATR1_THD1			0x030c	/* [L402] */
#define VEPU540_L2_START			VEPU540_L2_IPRD_TTHDY4
#define VEPU540_L2_END				0x0310

/* The second block for HEVC */
#define VEPU540_L2_HEVC_LVL32_CST_THD		0x0004	/* [M114] */
#define VEPU540_L2_HEVC_LVL16_CST_THD		0x000c	/* [M128] */
#define VEPU540_L2_HEVC_LVL32_CST_WGT		0x0020	/* [M147] */
#define VEPU540_L2_HEVC_LVL16_CST_WGT		0x0028	/* [M161] */
/* VEPU540_L2_QNT_BIAS [M175] */
#define VEPU540_L2_HEVC_ATF_THD(n)		(0x0048 + 4 * (n))	/* [M65] */
#define VEPU540_L2_HEVC_ATF_THD_NUM		5
#define VEPU540_L2_HEVC_ATF_WGT_I		0x005c	/* [M228] */
#define VEPU540_L2_HEVC_ATF_WGT_P		0x0060	/* [M235] */
#define VEPU540_L2_HEVC_ATF_WGT_P16		0x0064	/* [M242] */
#define VEPU540_L2_HEVC_IPRD_WGT_QP(qp)		(0x0070 + 4 * (qp))	/* [M261] */
/* VEPU540_L2_RDO_WGTA_QP, _WGTB_QP, _AQ_TTHD, _AQ_STP [M264], [M276] */
/*
 * The tables of the intra modes, in the order and with the fields of
 * VEPU580_HEVC_PRE_INTRA_CLA() and VEPU580_HEVC_I16_SOBEL_T to _I32_SOBEL_E.
 */
#define VEPU540_L2_HEVC_PRE_INTRA_CLA		0x0310	/* [M296] */
#define VEPU540_L2_HEVC_SOBEL			0x0410	/* [M643] */
#define VEPU540_L2_HEVC_END			0x04e8

/*
 * Written with 1 before each frame by Rockchip's kernel [K437], which calls
 * it "clear cache" [K58]. Neither source describes it.
 */
#define VEPU540_CLR_CACHE			0x0884

/* The software shadow holds the frame registers, then the second block. */
#define VEPU540_SHADOW_L2(reg)			(0x0400 + (reg))
#define VEPU540_SHADOW_SIZE			VEPU540_SHADOW_L2(VEPU540_L2_HEVC_END)

#endif /* RKVENC_VEPU540_REGS_H_ */
