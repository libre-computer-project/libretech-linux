// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 Libre Computer Project
 *
 * Amlogic VDEC_HEVC stateless HEVC decoder (V4L2_PIX_FMT_HEVC_SLICE).
 * Drives the flat 16 KiB custom AMRISC firmware lc_<soc>_hevc.bin.
 */

#include <linux/module.h>
#include <linux/dma-mapping.h>
#include <linux/slab.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "vdec.h"
#include "vdec_helpers.h"
#include "hevc_regs.h"
#include "dos_regs.h"
#include "codec_hevc_common.h"

#define LC_HEVC_CMD_IDLE	0x00
#define LC_HEVC_CMD_DECODE	0x01
#define LC_HEVC_CMD_DONE	0x02
#define LC_HEVC_CMD_PING	0x50

/* Workspace sub-regions (8 MiB contiguous DMA buffer) */
#define LC_HEVC_WS_SIZE		(8 * SZ_1M)
#define LC_HEVC_IPP_OFFSET	0x000000
#define LC_HEVC_SAO_UP_OFFSET	0x040000
#define LC_HEVC_DBLK_PARA_OFF	0x080000
#define LC_HEVC_DBLK_DATA_OFF	0x100000
#define LC_HEVC_DBLK_DATA2_OFF	0x200000
#define LC_HEVC_MMU_MAP_OFF	0x300000
#define LC_HEVC_MPRED_ABV_OFF	0x400000
#define LC_HEVC_MPRED_MV_OFF	0x500000
#define LC_HEVC_MPRED_MV_SIZE	0x100000
#define LC_HEVC_SAO_ABV_OFF	0x600000
#define LC_HEVC_SAO_VB_OFF	0x640000
#define LC_HEVC_TILE_INFO_OFF	0x6f0000

static bool hevc_lc_ping;
module_param(hevc_lc_ping, bool, 0644);
MODULE_PARM_DESC(hevc_lc_ping,
		 "Send LC_HEVC_CMD_PING (0x50) instead of DECODE for M1 IMEM+MBOX1 test");

static bool hevc_lc_dbg;
module_param(hevc_lc_dbg, bool, 0644);
MODULE_PARM_DESC(hevc_lc_dbg,
		 "Log per-slice HEVC stateless decode parameters");

struct codec_hevc_lc {
	void		*ws_vaddr;
	dma_addr_t	 ws_paddr;
	void		*mv_pool_vaddr;
	dma_addr_t	 mv_pool_paddr;
	size_t		 mv_pool_size;
	u32		 mv_slot_size;
	u32		 mv_num_slots;
	bool		 buf_is_intra[VIDEO_MAX_FRAME];
	u32		 buf_lt_ref[VIDEO_MAX_FRAME];
	u32		 cur_dst_idx;
	bool		 last_slice;
	/* the picture whose first slice came, and its blocks */
	bool		 pic_open;
	u64		 pic_ts;
	u32		 pic_ctbs;
	u32		 pic_lcu_log2;
	u32		 ctbs_done;
};

static int codec_hevc_lc_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc_lc *hevc;
	dma_addr_t wk;
	u32 val;
	int i;

	hevc = kzalloc_obj(*hevc);
	if (!hevc)
		return -ENOMEM;

	hevc->ws_vaddr = dma_alloc_coherent(core->dev, LC_HEVC_WS_SIZE,
					    &hevc->ws_paddr, GFP_KERNEL);
	if (!hevc->ws_vaddr) {
		kfree(hevc);
		return -ENOMEM;
	}

	wk = hevc->ws_paddr;
	sess->priv = hevc;

	/* Mirror codec_hevc_setup_workspace() + codec_hevc_start() order */
	amvdec_write_dos(core, HEVCD_IPP_LINEBUFF_BASE, wk + LC_HEVC_IPP_OFFSET);
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_6, wk + LC_HEVC_SAO_UP_OFFSET);
	amvdec_write_dos(core, HEVC_DBLK_CFG4, wk + LC_HEVC_DBLK_PARA_OFF);
	amvdec_write_dos(core, HEVC_DBLK_CFG5, wk + LC_HEVC_DBLK_DATA_OFF);
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, HEVC_DBLK_CFGE,
				 wk + LC_HEVC_DBLK_DATA2_OFF);
	amvdec_write_dos(core, HEVC_MPRED_ABV_START_ADDR,
			 wk + LC_HEVC_MPRED_ABV_OFF);

	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, HEVC_ASSIST_MMU_MAP_ADDR,
				 wk + LC_HEVC_MMU_MAP_OFF);

	/* Reset IQIT and configure parser/shifter/CABAC (codec_hevc.c:1887-1960) */
	amvdec_write_dos(core, DOS_SW_RESET3, BIT(14));
	amvdec_clear_dos_bits(core, HEVC_CABAC_CONTROL, BIT(0));
	amvdec_clear_dos_bits(core, HEVC_PARSER_CORE_CONTROL, BIT(0));

	val = amvdec_read_dos(core, HEVC_STREAM_CONTROL);
	val |= BIT(0);
	if (core->platform->revision >= VDEC_REVISION_G12A)
		val |= (0xf << 25);
	amvdec_write_dos(core, HEVC_STREAM_CONTROL, val);

	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos_bits(core, HEVC_STREAM_FIFO_CTL, BIT(29));

	val = amvdec_read_dos(core, HEVC_PARSER_INT_CONTROL) & 0x03ffffff;
	val |= (3 << 29) | (2 << 26) | BIT(24) | BIT(22) |
	       BIT(15) | BIT(7) | BIT(4) | BIT(0);
	amvdec_write_dos(core, HEVC_PARSER_INT_CONTROL, val);
	amvdec_write_dos_bits(core, HEVC_SHIFT_STATUS, BIT(1) | BIT(0));
	amvdec_write_dos(core, HEVC_SHIFT_CONTROL,
			 BIT(15) | (3 << 6) | (2 << 4) | (2 << 1) | BIT(0));
	amvdec_write_dos(core, HEVC_CABAC_CONTROL, BIT(13) | BIT(0));
	/* The vendor driver leaves the enable bit clear on the A9. */
	amvdec_write_dos(core, HEVC_PARSER_CORE_CONTROL,
			 core->platform->revision == VDEC_REVISION_A9 ?
			 BIT(15) : BIT(15) | BIT(0));
	amvdec_write_dos(core, HEVC_SHIFT_STARTCODE, 0x00000100);
	amvdec_write_dos(core, HEVC_SHIFT_EMULATECODE, 0x00000300);

	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_0, LC_HEVC_CMD_IDLE);

	/* Zero IQIT_SCALELUT and initialize scale LUT indices (stock 0x0036) */
	amvdec_write_dos(core, HEVC_IQIT_SCALELUT_WR_ADDR, 0);
	for (i = 0; i < 1024; i++)
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_DATA, 0);
	amvdec_write_dos(core, HEVC_IQIT_SCALELUT_IDX_4, 0xfefffeee);
	amvdec_write_dos(core, HEVC_IQIT_SCALELUT_IDX_8, 0xfefffeee);
	amvdec_write_dos(core, HEVC_IQIT_SCALELUT_IDX_16_32, 0xfefffeee);

	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_N, 0);

	amvdec_write_dos(core, HEVC_PARSER_CMD_WRITE, BIT(16));
	for (i = 0; i < VDEC_HEVC_PARSER_CMD_LEN; i++)
		amvdec_write_dos(core, HEVC_PARSER_CMD_WRITE,
				 vdec_hevc_parser_cmd[i]);

	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_0, PARSER_CMD_SKIP_CFG_0);
	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_1, PARSER_CMD_SKIP_CFG_1);
	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_2, PARSER_CMD_SKIP_CFG_2);
	amvdec_write_dos(core, HEVC_PARSER_IF_CONTROL,
			 BIT(5) | BIT(2) | BIT(0));

	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, BIT(0));
	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, BIT(1));

	/* Unmask MBOX1 interrupt to host */
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_CLR_REG, 1);
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 1);
	amvdec_write_dos(core, HEVC_PSCALE_CTRL, 0);
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_J, 0);

	/* Force clocks on for ALL HEVC submodules (codec_hevc_init_decoder) */
	amvdec_write_dos_bits(core, HEVC_IQIT_CLK_RST_CTRL, BIT(2));
	amvdec_write_dos_bits(core, HEVC_DBLK_CFG0, BIT(2));
	amvdec_write_dos_bits(core, HEVC_SAO_CTRL1, BIT(2));
	amvdec_write_dos_bits(core, HEVC_MPRED_CTRL1, BIT(24));
	amvdec_write_dos_bits(core, HEVC_STREAM_CONTROL, BIT(15));
	amvdec_write_dos_bits(core, HEVC_SHIFT_CONTROL, BIT(15));
	amvdec_write_dos_bits(core, HEVC_CABAC_CONTROL, BIT(13));
	amvdec_write_dos_bits(core, HEVC_PARSER_CORE_CONTROL, BIT(15));
	amvdec_write_dos_bits(core, HEVC_PARSER_INT_CONTROL, BIT(15));
	amvdec_write_dos_bits(core, HEVC_PARSER_IF_CONTROL,
			      BIT(5) | BIT(4) | BIT(3) | BIT(2) | BIT(1) | BIT(0));
	amvdec_write_dos(core, HEVCD_IPP_DYNCLKGATE_CONFIG, 0xffffffff);

	if (core->platform->revision >= VDEC_REVISION_SM1) {
		amvdec_write_dos(core, HEVC_DBLK_CFGB,
				 DBLK_CFGB_SM1_DW_FIFO_THRES);
		if (core->platform->revision == VDEC_REVISION_SM1)
			amvdec_write_dos(core, HEVC_DBLK_CFG3,
					 DBLK_CFG3_SM1_PIPELINE);
	} else if (core->platform->revision >= VDEC_REVISION_G12A) {
		amvdec_write_dos(core, HEVC_DBLK_CFGB, DBLK_CFGB_G12A_INIT);
	} else {
		amvdec_write_dos(core, HEVC_DBLK_CFGB, DBLK_CFGB_PRE_G12A_INIT);
	}

	return 0;
}

static int codec_hevc_lc_stop(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc_lc *hevc = sess->priv;

	amvdec_complete_held_src(sess, VB2_BUF_STATE_ERROR);

	if (!hevc)
		return 0;

	if (core->hevc_powered &&
	    amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_0) != LC_HEVC_CMD_IDLE)
		dev_info(core->dev,
			 "hevc lc: stop diag s0=%#x s6=%#x s7=%u mpc=%#x lvl=%#x shft=%#x pint=%#x sao=%#x lcu=%#x\n",
			 amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_0),
			 amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_6),
			 amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_7),
			 amvdec_read_dos(core, HEVC_MPC_E),
			 amvdec_read_dos(core, HEVC_STREAM_LEVEL),
			 amvdec_read_dos(core, HEVC_SHIFT_BYTE_COUNT),
			 amvdec_read_dos(core, HEVC_PARSER_INT_STATUS),
			 amvdec_read_dos(core, HEVC_SAO_IF_STATUS),
			 amvdec_read_dos(core, HEVC_MPRED_CURR_LCU));

	if (hevc->mv_pool_vaddr)
		dma_free_coherent(core->dev, hevc->mv_pool_size,
				  hevc->mv_pool_vaddr, hevc->mv_pool_paddr);
	if (hevc->ws_vaddr)
		dma_free_coherent(core->dev, LC_HEVC_WS_SIZE,
				  hevc->ws_vaddr, hevc->ws_paddr);
	kfree(hevc);
	sess->priv = NULL;
	return 0;
}

static void codec_hevc_lc_program_output(struct amvdec_session *sess,
					 struct vb2_buffer *dst_vb,
					 u32 width, u32 height)
{
	struct amvdec_core *core = sess->core;
	dma_addr_t y_addr, uv_addr;
	u32 y_size, uv_size, stride, aligned_h;

	stride = ALIGN(width, 64);
	aligned_h = ALIGN(height, 32);
	y_size = stride * aligned_h;
	uv_size = y_size / 2;

	amvdec_nv12_addr(dst_vb, y_size, &y_addr, &uv_addr);

	/* G12A+ SAO double-write sentinel activation (HEVC_SAO_C_WPTR is RO) */
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, HEVC_SAO_Y_START_ADDR, 0xffffffff);

	amvdec_write_dos(core, HEVC_SAO_Y_START_ADDR, y_addr);
	amvdec_write_dos(core, HEVC_SAO_Y_LENGTH, y_size);
	amvdec_write_dos(core, HEVC_SAO_C_START_ADDR, uv_addr);
	amvdec_write_dos(core, HEVC_SAO_C_LENGTH, uv_size);
	amvdec_write_dos(core, HEVC_SAO_Y_WPTR, y_addr);
	amvdec_write_dos(core, HEVC_SAO_C_WPTR, uv_addr);

	/* Program SAO linear double-write (cm_disable=1, dw_disable=0) + DBLK_CFGB + IPP AXI */
	if (core->platform->revision >= VDEC_REVISION_G12A) {
		amvdec_clear_dos_bits(core, HEVC_DBLK_CFGB,
				      DBLK_CFGB_PIPELINE_MODE | BIT(5) |
				      DBLK_CFGB_COMPRESS_WR |
				      DBLK_CFGB_DOUBLE_WR);
		amvdec_write_dos_bits(core, HEVC_DBLK_CFGB, DBLK_CFGB_DOUBLE_WR);
		if (width >= 1280)
			amvdec_write_dos_bits(core, HEVC_DBLK_CFGB,
					      DBLK_CFGB_PIPELINE_MODE);
	}

	{
		u32 v = amvdec_read_dos(core, HEVC_SAO_CTRL1) & ~0xffff;

		v |= SAO_CTRL1_CM_DISABLE | SAO_CTRL1_CLK_FORCEON |
		     SAO_CTRL1_AXI_ALIGN_64 | SAO_CTRL1_ENDIAN_MASK;
		amvdec_write_dos(core, HEVC_SAO_CTRL1, v);

		amvdec_write_dos(core, HEVC_SAO_CTRL5, 0);

		v = amvdec_read_dos(core, HEVCD_IPP_AXIIF_CONFIG);
		v &= ~(IPP_AXIIF_ENDIAN_MASK | (3 << 8) | IPP_AXIIF_UV_SWAP);
		v |= IPP_AXIIF_ENDIAN_MASK | IPP_AXIIF_ALIGN_64;
		if (core->platform->revision == VDEC_REVISION_A9) {
			v &= ~IPP_AXIIF_A9_ENDIAN_MASK;
			v |= IPP_AXIIF_A9_ENDIAN;
		}
		amvdec_write_dos(core, HEVCD_IPP_AXIIF_CONFIG, v);
	}
}

/*
 * The engine gets the address it writes motion vectors to with the first slice
 * of a picture and keeps it for the others, so the pool may move only then.
 */
static int codec_hevc_lc_ensure_mv_pool(struct amvdec_session *sess,
					struct codec_hevc_lc *hevc,
					u32 pic_w_ctb, u32 pic_h_ctb,
					u32 lcu_log2)
{
	struct amvdec_core *core = sess->core;
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	u32 mv_unit = lcu_log2 == 6 ? 0x200 : lcu_log2 == 5 ? 0x80 : 0x20;
	u32 slot_sz = ALIGN(pic_w_ctb * pic_h_ctb * mv_unit, SZ_4K);
	/* most clients need no more than 24; grow once for the others */
	u32 nslots = vb2_get_num_buffers(cap_vq) > 24 ? 32 : 24;
	size_t need = (size_t)slot_sz * nslots;
	void *new_vaddr;
	dma_addr_t new_paddr;

	if (hevc->mv_pool_vaddr && hevc->mv_slot_size >= slot_sz &&
	    hevc->mv_num_slots >= nslots)
		return 0;

	new_vaddr = dma_alloc_coherent(core->dev, need, &new_paddr, GFP_KERNEL);
	if (!new_vaddr)
		return -ENOMEM;

	if (hevc->mv_pool_vaddr) {
		if (hevc->mv_slot_size == slot_sz)
			memcpy(new_vaddr, hevc->mv_pool_vaddr,
			       min(hevc->mv_pool_size, need));
		dma_free_coherent(core->dev, hevc->mv_pool_size,
				  hevc->mv_pool_vaddr, hevc->mv_pool_paddr);
	}

	hevc->mv_pool_vaddr = new_vaddr;
	hevc->mv_pool_paddr = new_paddr;
	hevc->mv_pool_size = need;
	hevc->mv_slot_size = slot_sz;
	hevc->mv_num_slots = nslots;
	return 0;
}

static void codec_hevc_lc_setup_anc2axi_nv12(
		struct amvdec_session *sess,
		const struct v4l2_ctrl_hevc_decode_params *dec,
		struct vb2_buffer *dst_vb, u32 width, u32 height)
{
	struct amvdec_core *core = sess->core;
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	u32 y_size = ALIGN(width, 64) * ALIGN(height, 32);
	u32 i, n = min_t(u32, dec->num_active_dpb_entries,
			 V4L2_HEVC_DPB_ENTRIES_NUM_MAX);

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR,
			 ANC2AXI_CONF_AUTO_INC);

	for (i = 0; i < n; i++) {
		struct vb2_buffer *vb = vb2_find_buffer(cap_vq,
							dec->dpb[i].timestamp);
		dma_addr_t y_addr, uv_addr;

		/* a missing reference: the picture's own memory, not address 0 */
		amvdec_nv12_addr(vb ?: dst_vb, y_size, &y_addr, &uv_addr);
		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA,
				 y_addr >> 5);
		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA,
				 uv_addr >> 5);
	}

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 1);
}

/* HEVC up-right diagonal scan order (bitstream/IQIT order) -> raster index */
static const u8 hevc_diag_scan_4x4[16] = {
	0, 4, 1, 8, 5, 2, 12, 9, 6, 3, 13, 10, 7, 14, 11, 15,
};

static const u8 hevc_diag_scan_8x8[64] = {
	 0,  8,  1, 16,  9,  2, 24, 17,
	10,  3, 32, 25, 18, 11,  4, 40,
	33, 26, 19, 12,  5, 48, 41, 34,
	27, 20, 13,  6, 56, 49, 42, 35,
	28, 21, 14,  7, 57, 50, 43, 36,
	29, 22, 15, 58, 51, 44, 37, 30,
	23, 59, 52, 45, 38, 31, 60, 53,
	46, 39, 61, 54, 47, 62, 55, 63,
};

static void codec_hevc_lc_load_scaling_list(
		struct amvdec_core *core,
		const struct v4l2_ctrl_hevc_scaling_matrix *sm)
{
	u32 m, k;

	amvdec_write_dos(core, HEVC_IQIT_SCALELUT_IDX_4, 0x00543210);
	amvdec_write_dos(core, HEVC_IQIT_SCALELUT_IDX_8, 0x00543210);
	amvdec_write_dos(core, HEVC_IQIT_SCALELUT_IDX_16_32, 0x10543210);

	/* 8x8 matrices: LUT offset 0 + m*64 */
	for (m = 0; m < 6; m++) {
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_WR_ADDR, m * 64);
		for (k = 0; k < 64; k++)
			amvdec_write_dos(core, HEVC_IQIT_SCALELUT_DATA,
					 sm->scaling_list_8x8[m][hevc_diag_scan_8x8[k]]);
	}
	/* 16x16 matrices: LUT offset 384 + m*64, DC at 992 + m */
	for (m = 0; m < 6; m++) {
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_WR_ADDR, 384 + m * 64);
		for (k = 0; k < 64; k++)
			amvdec_write_dos(core, HEVC_IQIT_SCALELUT_DATA,
					 sm->scaling_list_16x16[m][hevc_diag_scan_8x8[k]]);
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_WR_ADDR, 992 + m);
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_DATA,
				 sm->scaling_list_dc_coef_16x16[m]);
	}
	/* 32x32 matrices: LUT offset 768 + m*64, DC at 998 + m */
	for (m = 0; m < 2; m++) {
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_WR_ADDR, 768 + m * 64);
		for (k = 0; k < 64; k++)
			amvdec_write_dos(core, HEVC_IQIT_SCALELUT_DATA,
					 sm->scaling_list_32x32[m][hevc_diag_scan_8x8[k]]);
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_WR_ADDR, 998 + m);
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_DATA,
				 sm->scaling_list_dc_coef_32x32[m]);
	}
	/* 4x4 matrices: LUT offset 896 + m*16 */
	for (m = 0; m < 6; m++) {
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_WR_ADDR, 896 + m * 16);
		for (k = 0; k < 16; k++)
			amvdec_write_dos(core, HEVC_IQIT_SCALELUT_DATA,
					 sm->scaling_list_4x4[m][hevc_diag_scan_4x4[k]]);
	}
}

static void codec_hevc_lc_setup_weights(
		struct amvdec_core *core,
		const struct v4l2_ctrl_hevc_pps *pps,
		const struct v4l2_ctrl_hevc_slice_params *sp,
		u32 slice_type, u32 num_ref_l0, u32 num_ref_l1)
{
	const struct v4l2_hevc_pred_weight_table *wt = &sp->pred_weight_table;
	bool wp_en = (slice_type == 1 &&
		      (pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED)) ||
		     (slice_type == 0 &&
		      (pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED));
	u32 l0_flag = 0, l1_flag = 0, i;
	int cdenom;

	if (!wp_en) {
		amvdec_write_dos(core, HEVCD_MPP_WEIGHTPRED_CNTL_ADDR, 0);
		amvdec_write_dos(core, HEVCD_MPP_L0_WEIGHT_FLAG_ADDR, 0);
		amvdec_write_dos(core, HEVCD_MPP_L1_WEIGHT_FLAG_ADDR, 0);
		return;
	}

	cdenom = clamp_t(int, (int)wt->luma_log2_weight_denom +
			 (int)wt->delta_chroma_log2_weight_denom, 0, 7);

	amvdec_write_dos(core, HEVCD_MPP_WEIGHTPRED_CNTL_ADDR, 1);
	amvdec_write_dos(core, HEVCD_MPP_YLOG2WGHTDENOM_ADDR,
			 wt->luma_log2_weight_denom & 0x7);
	amvdec_write_dos(core, HEVCD_MPP_DELTACLOG2WGHTDENOM_ADDR,
			 (u32)(s32)wt->delta_chroma_log2_weight_denom);

	amvdec_write_dos(core, HEVCD_MPP_WEIGHT_ADDR, 0x00);
	for (i = 0; i < num_ref_l0; i++) {
		s32 dw_y = wt->delta_luma_weight_l0[i];
		s32 off_y = wt->luma_offset_l0[i];
		s32 dw_cb = wt->delta_chroma_weight_l0[i][0];
		s32 dw_cr = wt->delta_chroma_weight_l0[i][1];
		s32 doff_cb = (s32)wt->chroma_offset_l0[i][0] + (dw_cb << (7 - cdenom));
		s32 doff_cr = (s32)wt->chroma_offset_l0[i][1] + (dw_cr << (7 - cdenom));
		u32 w0 = 0, w1 = 0;

		if (dw_y != 0 || off_y != 0) {
			l0_flag |= BIT(i);
			w0 |= (u32)dw_y & 0xff;
			w1 |= (u32)off_y & 0xff;
		}
		if (dw_cb != 0 || dw_cr != 0 ||
		    wt->chroma_offset_l0[i][0] != 0 ||
		    wt->chroma_offset_l0[i][1] != 0) {
			l0_flag |= BIT(16 + i);
			w0 |= ((u32)dw_cb & 0xff) << 8;
			w0 |= ((u32)dw_cr & 0xff) << 16;
			w1 |= ((u32)doff_cb & 0x3ff) << 8;
			w1 |= ((u32)doff_cr & 0x3ff) << 18;
		}
		amvdec_write_dos(core, HEVCD_MPP_WEIGHT_DATA, w0);
		amvdec_write_dos(core, HEVCD_MPP_WEIGHT_DATA, w1);
	}
	amvdec_write_dos(core, HEVCD_MPP_L0_WEIGHT_FLAG_ADDR, l0_flag);

	if (slice_type == 0) {
		amvdec_write_dos(core, HEVCD_MPP_WEIGHT_ADDR, 0x20);
		for (i = 0; i < num_ref_l1; i++) {
			s32 dw_y = wt->delta_luma_weight_l1[i];
			s32 off_y = wt->luma_offset_l1[i];
			s32 dw_cb = wt->delta_chroma_weight_l1[i][0];
			s32 dw_cr = wt->delta_chroma_weight_l1[i][1];
			s32 doff_cb = (s32)wt->chroma_offset_l1[i][0] + (dw_cb << (7 - cdenom));
			s32 doff_cr = (s32)wt->chroma_offset_l1[i][1] + (dw_cr << (7 - cdenom));
			u32 w0 = 0, w1 = 0;

			if (dw_y != 0 || off_y != 0) {
				l1_flag |= BIT(i);
				w0 |= (u32)dw_y & 0xff;
				w1 |= (u32)off_y & 0xff;
			}
			if (dw_cb != 0 || dw_cr != 0 ||
			    wt->chroma_offset_l1[i][0] != 0 ||
			    wt->chroma_offset_l1[i][1] != 0) {
				l1_flag |= BIT(16 + i);
				w0 |= ((u32)dw_cb & 0xff) << 8;
				w0 |= ((u32)dw_cr & 0xff) << 16;
				w1 |= ((u32)doff_cb & 0x3ff) << 8;
				w1 |= ((u32)doff_cr & 0x3ff) << 18;
			}
			amvdec_write_dos(core, HEVCD_MPP_WEIGHT_DATA, w0);
			amvdec_write_dos(core, HEVCD_MPP_WEIGHT_DATA, w1);
		}
		amvdec_write_dos(core, HEVCD_MPP_L1_WEIGHT_FLAG_ADDR, l1_flag);
	} else {
		amvdec_write_dos(core, HEVCD_MPP_L1_WEIGHT_FLAG_ADDR, 0);
	}
}

static void codec_hevc_lc_write_tile_table(
		struct codec_hevc_lc *hevc,
		const struct v4l2_ctrl_hevc_pps *pps,
		u32 pic_w_ctb, u32 pic_h_ctb)
{
	u16 raw[128] = { 0 };
	u16 *dst = hevc->ws_vaddr + LC_HEVC_TILE_INFO_OFF;
	u32 num_cols = 1, num_rows = 1;
	u32 i, sum;

	if (pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED) {
		num_cols = clamp_t(u32, pps->num_tile_columns_minus1 + 1, 1, 20);
		num_rows = clamp_t(u32, pps->num_tile_rows_minus1 + 1, 1, 22);
	}

	raw[0] = num_cols;
	raw[1] = num_rows;

	/* col_w[0..19] at raw[2..21], col_x[0..20] at raw[22..42] */
	sum = 0;
	for (i = 0; i < num_cols; i++) {
		u32 w;

		if (!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED)) {
			w = pic_w_ctb;
		} else if (pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING) {
			w = ((i + 1) * pic_w_ctb) / num_cols -
			    (i * pic_w_ctb) / num_cols;
		} else if (i < num_cols - 1) {
			w = pps->column_width_minus1[i] + 1;
		} else {
			w = pic_w_ctb > sum ? pic_w_ctb - sum : 1;
		}
		raw[2 + i] = w;
		raw[22 + i] = sum;
		sum += w;
	}
	raw[22 + num_cols] = sum;

	/* row_h[0..21] at raw[43..64], row_y[0..22] at raw[65..87] */
	sum = 0;
	for (i = 0; i < num_rows; i++) {
		u32 h;

		if (!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED)) {
			h = pic_h_ctb;
		} else if (pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING) {
			h = ((i + 1) * pic_h_ctb) / num_rows -
			    (i * pic_h_ctb) / num_rows;
		} else if (i < num_rows - 1) {
			h = pps->row_height_minus1[i] + 1;
		} else {
			h = pic_h_ctb > sum ? pic_h_ctb - sum : 1;
		}
		raw[43 + i] = h;
		raw[65 + i] = sum;
		sum += h;
	}
	raw[65 + num_rows] = sum;

	/* LMEM_DMA reverses each 4 x u16 quadword (matches codec_hevc_fetch_rpm) */
	for (i = 0; i < 128; i += 4) {
		dst[i + 0] = raw[i + 3];
		dst[i + 1] = raw[i + 2];
		dst[i + 2] = raw[i + 1];
		dst[i + 3] = raw[i + 0];
	}
	dma_wmb();
}

static int codec_hevc_lc_pre_queue(struct amvdec_session *sess,
				   struct vb2_buffer *src_vb)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc_lc *hevc = sess->priv;
	struct vb2_v4l2_buffer *src_vbuf = to_vb2_v4l2_buffer(src_vb);
	struct vb2_v4l2_buffer *dst_vbuf = v4l2_m2m_next_dst_buf(sess->m2m_ctx);
	struct vb2_buffer *dst_vb = dst_vbuf ? &dst_vbuf->vb2_buf : NULL;
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	struct v4l2_ctrl *ctrl_sps, *ctrl_pps, *ctrl_dec, *ctrl_slice, *ctrl_sm;
	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	const struct v4l2_ctrl_hevc_decode_params *dec;
	const struct v4l2_ctrl_hevc_slice_params *sp;
	const struct v4l2_ctrl_hevc_scaling_matrix *sm = NULL;
	u32 lcu_log2, lcu_size, pic_w, pic_h, pic_w_ctb, pic_h_ctb;
	u32 start_ctb, start_x, start_y, hdr_skip, flags;
	u32 slice_type;
	int ret;

	if (!hevc || !dst_vb)
		return -EINVAL;

	hevc->cur_dst_idx = dst_vb->index;
	hevc->last_slice = !(src_vbuf->flags &
			     V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF);

	if (hevc_lc_ping)
		return 0;

	ctrl_sps = v4l2_ctrl_find(&sess->ctrl_handler,
				  V4L2_CID_STATELESS_HEVC_SPS);
	ctrl_pps = v4l2_ctrl_find(&sess->ctrl_handler,
				  V4L2_CID_STATELESS_HEVC_PPS);
	ctrl_dec = v4l2_ctrl_find(&sess->ctrl_handler,
				  V4L2_CID_STATELESS_HEVC_DECODE_PARAMS);
	ctrl_slice = v4l2_ctrl_find(&sess->ctrl_handler,
				    V4L2_CID_STATELESS_HEVC_SLICE_PARAMS);
	ctrl_sm = v4l2_ctrl_find(&sess->ctrl_handler,
				 V4L2_CID_STATELESS_HEVC_SCALING_MATRIX);
	if (!ctrl_sps || !ctrl_pps || !ctrl_dec || !ctrl_slice) {
		dev_err(core->dev, "hevc lc: missing mandatory HEVC controls\n");
		return -EINVAL;
	}

	sps = ctrl_sps->p_cur.p_hevc_sps;
	pps = ctrl_pps->p_cur.p_hevc_pps;
	dec = ctrl_dec->p_cur.p;
	sp = ctrl_slice->p_cur.p_hevc_slice_params;
	if (ctrl_sm)
		sm = ctrl_sm->p_cur.p;

	pic_w = sps->pic_width_in_luma_samples;
	pic_h = sps->pic_height_in_luma_samples;
	lcu_log2 = sps->log2_min_luma_coding_block_size_minus3 + 3 +
		   sps->log2_diff_max_min_luma_coding_block_size;
	if (lcu_log2 < 4 || lcu_log2 > 6)
		lcu_log2 = 6;
	lcu_size = 1U << lcu_log2;
	pic_w_ctb = DIV_ROUND_UP(pic_w, lcu_size);
	pic_h_ctb = DIV_ROUND_UP(pic_h, lcu_size);

	start_ctb = sp->slice_segment_addr;
	start_x = pic_w_ctb ? (start_ctb % pic_w_ctb) : 0;
	start_y = pic_w_ctb ? (start_ctb / pic_w_ctb) : 0;

	/* V4L2 HEVC slice_type: 0=B, 1=P, 2=I (matches HEVC_MPRED_CTRL0[1:0]) */
	slice_type = sp->slice_type & 0x3;

	/*
	 * The first slice sets where the picture goes.  Without it the engine
	 * would write the others into the picture before this one, which the
	 * client has by now.
	 */
	if (start_ctb == 0) {
		ret = codec_hevc_lc_ensure_mv_pool(sess, hevc, pic_w_ctb,
						   pic_h_ctb, lcu_log2);
		if (ret)
			return ret;
		if (dst_vb->index < VIDEO_MAX_FRAME)
			hevc->buf_is_intra[dst_vb->index] = (slice_type == 2);
		codec_hevc_lc_setup_anc2axi_nv12(sess, dec, dst_vb,
						 pic_w, pic_h);
		hevc->pic_open = true;
		hevc->pic_ts = dst_vb->timestamp;
		hevc->pic_ctbs = pic_w_ctb * pic_h_ctb;
		hevc->pic_lcu_log2 = lcu_log2;
		hevc->ctbs_done = 0;
	} else if (!hevc->pic_open || hevc->pic_ts != dst_vb->timestamp ||
		   hevc->pic_ctbs != pic_w_ctb * pic_h_ctb ||
		   hevc->pic_lcu_log2 != lcu_log2) {
		dev_warn_ratelimited(core->dev,
				     "hevc lc: slice at block %u of a picture without its first slice\n",
				     start_ctb);
		return -EINVAL;
	} else if (slice_type != 2 && dst_vb->index < VIDEO_MAX_FRAME) {
		/* an intra first slice does not make the picture intra */
		hevc->buf_is_intra[dst_vb->index] = false;
	}

	/* Program IPP + parser picture/SPS/PPS/slice geometry + MPRED + output NV12 */
	{
		u32 slice_qp = (pps->init_qp_minus26 + 26 + sp->slice_qp_delta) & 0x3f;
		u32 min_cb_m3 = sps->log2_min_luma_coding_block_size_minus3 & 0x3;
		u32 diff_cb = sps->log2_diff_max_min_luma_coding_block_size & 0x3;
		u32 max_cb_m3 = (min_cb_m3 + diff_cb) & 0x3;
		u32 min_tb_m2 = sps->log2_min_luma_transform_block_size_minus2 & 0x3;
		u32 diff_tb = sps->log2_diff_max_min_luma_transform_block_size & 0x3;
		u32 max_tb_m2 = (min_tb_m2 + diff_tb) & 0x3;
		u32 sao_luma = !!(sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA);
		u32 sao_chroma = !!(sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_CHROMA);
		u32 cb_qp_off = (u32)(pps->pps_cb_qp_offset + sp->slice_cb_qp_offset) & 0x7f;
		u32 cr_qp_off = (u32)(pps->pps_cr_qp_offset + sp->slice_cr_qp_offset) & 0x7f;
		u32 slice_info = slice_type |
				 (slice_qp << 2) |
				 (sao_chroma << 8) |
				 (sao_luma << 9) |
				 (min_cb_m3 << 10) |
				 (max_cb_m3 << 12) |
				 (min_tb_m2 << 14) |
				 (max_tb_m2 << 16) |
				 (cb_qp_off << 18) |
				 (cr_qp_off << 25);
		u32 sign_hide = !!(pps->flags & V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED);
		u32 cu_qp_en = !!(pps->flags & V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED);
		u32 tskip_en = !!(pps->flags & V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED);
		u32 cip_en = !!(pps->flags & V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED);
		u32 tqb_en = !!(pps->flags & V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED);
		u32 amp_en = !!(sps->flags & V4L2_HEVC_SPS_FLAG_AMP_ENABLED);
		u32 sis_en = !!(sps->flags & V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED);
		u32 dq_depth = cu_qp_en ? (pps->diff_cu_qp_delta_depth & 0x3) : 0;
		u32 num_ref_l0 = (slice_type != 2) ?
				 min_t(u32, sp->num_ref_idx_l0_active_minus1 + 1, 16) : 0;
		u32 num_ref_l1 = (slice_type == 0) ?
				 min_t(u32, sp->num_ref_idx_l1_active_minus1 + 1, 16) : 0;
		u32 mvd_l1_zero = (slice_type == 0 &&
				   (sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_MVD_L1_ZERO)) ? 1 : 0;
		u32 cabac_init = (slice_type != 2 &&
				  (sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_CABAC_INIT)) ? 1 : 0;
		u32 tmvp_en = (slice_type != 2 &&
			       (sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_TEMPORAL_MVP_ENABLED)) ? 1 : 0;
		u32 col_from_l0 = (slice_type == 1) ? 1 :
				  !!(sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0);
		u32 plevel = pps->log2_parallel_merge_level_minus2 + 2;
		u32 max_merge = clamp_t(u32, 5 - sp->five_minus_max_num_merge_cand, 1, 5);
		/* Exact g12a_hevc_mmu.bin 0x05b9..0x05ce + 0x0ee5..0x0f34 bit layout */
		u32 hdr_info = sign_hide |
			       (tskip_en << 1) |
			       (cip_en << 2) |
			       (tqb_en << 3) |
			       ((sps->max_transform_hierarchy_depth_intra & 0x7) << 4) |
			       ((sps->max_transform_hierarchy_depth_inter & 0x7) << 7) |
			       ((num_ref_l0 & 0x3f) << 10) |
			       ((num_ref_l1 & 0x3f) << 16) |
			       (mvd_l1_zero << 22) |
			       ((slice_type != 2 ? (max_merge & 0x7) : 0) << 23) |
			       (amp_en << 26) |
			       (cu_qp_en << 27) |
			       (((max_cb_m3 - dq_depth) & 0x3) << 28);
		/* Stock 0x05cf..0x05ec: PCM fields[15:0] + max_qp=51 in bits[29:24] */
		u32 pcm_en = !!(sps->flags & V4L2_HEVC_SPS_FLAG_PCM_ENABLED);
		u32 pcm_lf_dis = !!(sps->flags & V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED);
		u32 pcm_min_m3 = sps->log2_min_pcm_luma_coding_block_size_minus3 & 0x3;
		u32 pcm_max_m3 = (pcm_min_m3 + sps->log2_diff_max_min_pcm_luma_coding_block_size) & 0x3;
		u32 pcm_bd_y = (sps->pcm_sample_bit_depth_luma_minus1 + 1) & 0xf;
		u32 pcm_bd_c = (sps->pcm_sample_bit_depth_chroma_minus1 + 1) & 0xf;
		u32 hdr_info2 = (51U << 24) |
				(pcm_en ? (1U | (pcm_min_m3 << 4) |
					   (pcm_max_m3 << 6) |
					   (pcm_bd_y << 8) |
					   (pcm_bd_c << 12)) : 0);
		u32 slist_en = !!(sps->flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED);
		u32 dblk_cfg1 = (lcu_size == 64 ? 0 : (lcu_size == 32 ? 1 : 2)) |
				((pcm_en && pcm_lf_dis) ? BIT(3) : 0) |
				(((u32)pps->pps_cb_qp_offset & 0x1f) << 4) |
				(((u32)pps->pps_cr_qp_offset & 0x1f) << 9) |
				(core->platform->revision == VDEC_REVISION_A9 ?
				 BIT(21) | BIT(20) :
				 pic_w <= 64 ? BIT(20) : 0);
		u32 min_cb_log2 = min_cb_m3 + 3;
		u32 new_pic = (start_ctb == 0) ? 1 : 0;
		u32 dblk_disabled = !!(sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_DEBLOCKING_FILTER_DISABLED);
		u32 lf_slices = !!(sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED);
		u32 tiles_en = !!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED);
		u32 lf_tiles = tiles_en ?
			       !!(pps->flags & V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED) : 0;
		u32 dblk_cfg9 = (lf_tiles & 1) |
				((lf_slices & 1) << 1) |
				((dblk_disabled & 1) << 2);
		u32 sao_ctrl0, ldc_flag = 0, lt_ref = 0;
		u32 ref_en_l0 = 0, ref_en_l1 = 0;
		u32 mv_unit = lcu_log2 == 6 ? 0x200 : lcu_log2 == 5 ? 0x80 : 0x20;
		u32 mv_win = pic_w_ctb * pic_h_ctb * mv_unit;
		u32 mv_rd_en = (slice_type != 2) ? 1 : 0;
		u32 col_is_intra = 0;
		s32 cur_poc = dec->pic_order_cnt_val;
		s32 col_poc = 0;
		s32 l0_poc[16] = { 0 }, l1_poc[16] = { 0 };
		int l0_buf[16], l1_buf[16];
		int col_buf_idx = -1;
		bool has_col_ref = false;
		dma_addr_t abv_base = hevc->ws_paddr + LC_HEVC_MPRED_ABV_OFF;
		dma_addr_t mv_wr_start = hevc->mv_pool_paddr +
					 (dma_addr_t)dst_vb->index * hevc->mv_slot_size;
		dma_addr_t mv_rd_start = mv_wr_start;
		dma_addr_t sao_abv = hevc->ws_paddr + LC_HEVC_SAO_ABV_OFF;
		dma_addr_t sao_vb = hevc->ws_paddr + LC_HEVC_SAO_VB_OFF;
		/* BSP vh265.c:7947 exact SAO per-CTB unit & per-tile-col VB stride */
		u32 sao_mem_unit = (lcu_size == 16 ? 9 :
				    lcu_size == 32 ? 14 : 24) << 4;
		u32 sao_vb_size = (sao_mem_unit + 32) * pic_h_ctb;
		bool is_dep = !!(sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT);
		u32 mpred_ctrl0, mpred_ctrl1, i;

		for (i = 0; i < 16; i++) {
			l0_buf[i] = -1;
			l1_buf[i] = -1;
		}

		/* Resolve L0 / L1 DPB entries to capture buffer indices & POCs */
		if (slice_type != 2) {
			ldc_flag = 1;
			for (i = 0; i < num_ref_l0; i++) {
				u8 dpb_i = sp->ref_idx_l0[i];

				ref_en_l0 |= BIT(i);
				if (dpb_i < dec->num_active_dpb_entries) {
					const struct v4l2_hevc_dpb_entry *e = &dec->dpb[dpb_i];
					struct vb2_buffer *rvb = vb2_find_buffer(cap_vq, e->timestamp);

					l0_poc[i] = e->pic_order_cnt_val;
					if (l0_poc[i] > cur_poc)
						ldc_flag = 0;
					if (e->flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE)
						lt_ref |= BIT(i);
					if (rvb)
						l0_buf[i] = rvb->index;
				}
			}
			for (i = 0; i < num_ref_l1; i++) {
				u8 dpb_i = sp->ref_idx_l1[i];

				ref_en_l1 |= BIT(i);
				if (dpb_i < dec->num_active_dpb_entries) {
					const struct v4l2_hevc_dpb_entry *e = &dec->dpb[dpb_i];
					struct vb2_buffer *rvb = vb2_find_buffer(cap_vq, e->timestamp);

					l1_poc[i] = e->pic_order_cnt_val;
					if (l1_poc[i] > cur_poc)
						ldc_flag = 0;
					if (e->flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE)
						lt_ref |= BIT(i + 16);
					if (rvb)
						l1_buf[i] = rvb->index;
				}
			}

			/* Collocated reference selection */
			if (col_from_l0 && sp->collocated_ref_idx < num_ref_l0) {
				col_buf_idx = l0_buf[sp->collocated_ref_idx];
				col_poc = l0_poc[sp->collocated_ref_idx];
			} else if (!col_from_l0 && sp->collocated_ref_idx < num_ref_l1) {
				col_buf_idx = l1_buf[sp->collocated_ref_idx];
				col_poc = l1_poc[sp->collocated_ref_idx];
			}

			if (col_buf_idx >= 0 && col_buf_idx < hevc->mv_num_slots) {
				mv_rd_start = hevc->mv_pool_paddr +
					      (dma_addr_t)col_buf_idx * hevc->mv_slot_size;
				has_col_ref = true;
				if (col_buf_idx < VIDEO_MAX_FRAME &&
				    hevc->buf_is_intra[col_buf_idx])
					col_is_intra = 1;
			} else {
				col_is_intra = 1;
				mv_rd_en = 0;
			}
		}

		mpred_ctrl0 = slice_type |
			      (new_pic << 2) |
			      (tmvp_en << 5) |
			      (ldc_flag << 6) |
			      (col_from_l0 << 7) |
			      (1 << 9) |		/* above_en */
			      (1 << 10) |		/* mv_wr_en */
			      (mv_rd_en << 11) |
			      (col_is_intra << 12) |
			      (1 << 13) |		/* buffer_linear */
			      ((lcu_log2 & 0xf) << 16) |
			      ((min_cb_log2 & 0xf) << 20) |
			      ((plevel & 0x7) << 24);
		mpred_ctrl1 = max_merge |
			      MPRED_CTRL1_AMVP_MAX |
			      MPRED_CTRL1_AMVP_MAX_MEM |
			      MPRED_CTRL1_NUM_CHROMA |
			      MPRED_CTRL1_DM_CHROMA_IDX |
			      MPRED_CTRL1_CLK_FORCEON;

		if (!dblk_disabled) {
			dblk_cfg9 |= ((u32)(sp->slice_beta_offset_div2) & 0xf) << 3;
			dblk_cfg9 |= ((u32)(sp->slice_tc_offset_div2) & 0xf) << 7;
		}

		amvdec_write_dos(core, HEVCD_IPP_TOP_FRMCONFIG,
				 (pic_h << 16) | pic_w);
		amvdec_write_dos(core, HEVCD_IPP_TOP_LCUCONFIG, lcu_size);
		amvdec_write_dos(core, HEVCD_IPP_BITDEPTH_CONFIG, 0);
		amvdec_write_dos(core, HEVCD_IPP_CONFIG, sis_en | (cip_en << 1));
		/* 2-plane linear NV12 reference mode (no FBC / no MMU) */
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, BIT(31));
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL2, 0);

		/* Program ANC_CANVAS L0 (0..15) and L1 (16..31) using DPB slot indices (0..15 -> ANC2AXI 0..31) */
		if (slice_type != 2 && num_ref_l0 > 0) {
			amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR,
					 (0 << 8) | 1);
			for (i = 0; i < num_ref_l0; i++) {
				u32 idx = sp->ref_idx_l0[i] < dec->num_active_dpb_entries ?
					  sp->ref_idx_l0[i] : 0;
				u32 id_y = idx * 2;
				u32 id_uv = id_y + 1;

				amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR,
						 (id_uv << 16) | (id_uv << 8) | id_y);
			}
			if (slice_type == 0 && num_ref_l1 > 0) {
				amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR,
						 (16 << 8) | 1);
				for (i = 0; i < num_ref_l1; i++) {
					u32 idx = sp->ref_idx_l1[i] < dec->num_active_dpb_entries ?
						  sp->ref_idx_l1[i] : 0;
					u32 id_y = idx * 2;
					u32 id_uv = id_y + 1;

					amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR,
							 (id_uv << 16) | (id_uv << 8) | id_y);
				}
			}
		}

		/* Reset + program MCRCC from first two ANC canvas entries */
		amvdec_write_dos(core, HEVCD_MCRCC_CTL1, MCRCC_CTL1_RESET);
		if (slice_type != 2 && num_ref_l0 > 0) {
			u32 c0, c1;

			amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, BIT(1));
			c0 = amvdec_read_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR) & 0xffff;
			c1 = amvdec_read_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR) & 0xffff;
			amvdec_write_dos(core, HEVCD_MCRCC_CTL2, c0 | (c0 << 16));
			amvdec_write_dos(core, HEVCD_MCRCC_CTL3,
					 (num_ref_l0 > 1 ? c1 : c0) |
					 ((num_ref_l0 > 1 ? c1 : c0) << 16));
		}
		amvdec_write_dos(core, HEVCD_MCRCC_CTL1, MCRCC_CTL1_ENABLE);

		codec_hevc_lc_setup_weights(core, pps, sp, slice_type,
					    num_ref_l0, num_ref_l1);

		if (slist_en && sm && start_ctb == 0)
			codec_hevc_lc_load_scaling_list(core, sm);
		amvdec_write_dos(core, HEVC_IQIT_DEQUANT_CTRL,
				 (slist_en ? 0x7 : 0x0) | (max_cb_m3 << 4));
		amvdec_write_dos(core, HEVC_IQIT_BITDEPTH, 0);

		amvdec_write_dos(core, HEVC_PARSER_PICTURE_SIZE,
				 (pic_h << 16) | pic_w);
		if (!is_dep) {
			amvdec_write_dos(core, HEVC_PARSER_SLICE_INFO, slice_info);
			if (cabac_init)
				amvdec_write_dos_bits(core, HEVC_CABAC_CONTROL, BIT(12));
			else
				amvdec_clear_dos_bits(core, HEVC_CABAC_CONTROL, BIT(12));
		}
		amvdec_write_dos(core, HEVC_PARSER_HEADER_INFO, hdr_info);
		amvdec_write_dos(core, HEVC_PARSER_HEADER_INFO2, hdr_info2);

		/* DBLK + SAO geometry & loop-filter controls */
		if (start_ctb == 0) {
			amvdec_write_dos(core, HEVC_DBLK_CFG1, dblk_cfg1);
			amvdec_write_dos(core, HEVC_DBLK_CFG2, (pic_h << 16) | pic_w);
			amvdec_write_dos(core, HEVC_DBLK_CFG4,
					 hevc->ws_paddr + LC_HEVC_DBLK_PARA_OFF);
			amvdec_write_dos(core, HEVC_DBLK_CFG5,
					 hevc->ws_paddr + LC_HEVC_DBLK_DATA_OFF);
			if (core->platform->revision >= VDEC_REVISION_G12A) {
				amvdec_write_dos(core, HEVC_DBLK_CFGE,
						 hevc->ws_paddr + LC_HEVC_DBLK_DATA2_OFF);
				if (core->platform->revision != VDEC_REVISION_A9)
					amvdec_write_dos(core, HEVC_DBLK_STS1 + 4,
							 BIT(28));
			}
		}
		amvdec_write_dos(core, HEVC_DBLK_CFG9, dblk_cfg9);

		sao_ctrl0 = amvdec_read_dos(core, HEVC_SAO_CTRL0);
		sao_ctrl0 &= ~(0xf | BIT(8) | BIT(9));
		sao_ctrl0 |= (lcu_log2 & 0xf) |
			     ((lf_tiles & 1) << 8) |
			     ((lf_slices & 1) << 9);
		amvdec_write_dos(core, HEVC_SAO_CTRL0, sao_ctrl0);
		if (start_ctb == 0) {
			amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_9, sao_mem_unit);
			amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_A, sao_abv);
			amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_B, sao_vb_size);
			amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_C, sao_vb);
			amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_D,
					 hevc->ws_paddr + LC_HEVC_TILE_INFO_OFF);
			codec_hevc_lc_write_tile_table(hevc, pps,
						       pic_w_ctb, pic_h_ctb);
			amvdec_write_dos(core, HEVC_SAO_ABV_START_ADDR, sao_abv);
			amvdec_write_dos(core, HEVC_SAO_ABV_RPTR, sao_abv);
			amvdec_write_dos(core, HEVC_SAO_ABV_WPTR, sao_abv);
			amvdec_write_dos(core, HEVC_SAO_VB_WR_START_ADDR, sao_vb);
			amvdec_write_dos(core, HEVC_SAO_VB_WPTR, sao_vb);
			amvdec_write_dos(core, HEVC_SAO_VB_RD_START_ADDR, sao_vb);
			amvdec_write_dos(core, HEVC_SAO_VB_RPTR, sao_vb);
		}

		amvdec_write_dos(core, HEVC_MPRED_CTRL3, MPRED_CTRL3_DEFAULT);
		amvdec_write_dos(core, HEVC_MPRED_CTRL0, mpred_ctrl0);
		amvdec_write_dos(core, HEVC_MPRED_CTRL1, mpred_ctrl1);
		amvdec_write_dos(core, HEVC_MPRED_REF_NUM,
				 num_ref_l0 | (num_ref_l1 << 8));
		amvdec_write_dos(core, HEVC_MPRED_REF_EN_L0, ref_en_l0);
		amvdec_write_dos(core, HEVC_MPRED_REF_EN_L1, ref_en_l1);
		amvdec_write_dos(core, HEVC_MPRED_LT_REF, lt_ref);
		if (start_ctb == 0 && dst_vb->index < VIDEO_MAX_FRAME)
			hevc->buf_lt_ref[dst_vb->index] = lt_ref;
		amvdec_write_dos(core, HEVC_MPRED_LT_COLREF,
				 (has_col_ref && col_buf_idx >= 0 &&
				  col_buf_idx < VIDEO_MAX_FRAME) ?
				 hevc->buf_lt_ref[col_buf_idx] : 0);
		amvdec_write_dos(core, HEVC_MPRED_CUR_POC, cur_poc);
		if (has_col_ref && !col_is_intra)
			amvdec_write_dos(core, HEVC_MPRED_COL_POC, col_poc);
		for (i = 0; i < 16; i++) {
			amvdec_write_dos(core, HEVC_MPRED_L0_REF00_POC + i * 4,
					 l0_poc[i]);
			amvdec_write_dos(core, HEVC_MPRED_L1_REF00_POC + i * 4,
					 l1_poc[i]);
		}
		if (start_ctb == 0) {
			amvdec_write_dos(core, HEVC_MPRED_ABV_START_ADDR, abv_base);
			amvdec_write_dos(core, HEVC_MPRED_ABV_WPTR, abv_base);
			amvdec_write_dos(core, HEVC_MPRED_ABV_RPTR, abv_base);
			amvdec_write_dos(core, HEVC_MPRED_MV_WR_START_ADDR, mv_wr_start);
			amvdec_write_dos(core, HEVC_MPRED_MV_WPTR, mv_wr_start);
			amvdec_write_dos(core, HEVC_MPRED_MV_RPTR, mv_rd_start);
			amvdec_write_dos(core, HEVC_MPRED_MV_RD_START_ADDR, mv_rd_start);
			amvdec_write_dos(core, HEVC_MPRED_MV_RD_END_ADDR,
					 mv_rd_start + min_t(u32, mv_win, hevc->mv_slot_size));
			amvdec_write_dos(core, HEVC_MPRED_MV_WR_ROW_JUMP, 0);
			amvdec_write_dos(core, HEVC_MPRED_MV_RD_ROW_JUMP, 0);
		} else if (!is_dep) {
			amvdec_write_dos(core, HEVC_MPRED_MV_RD_START_ADDR, mv_rd_start);
			amvdec_write_dos(core, HEVC_MPRED_MV_RD_END_ADDR,
					 mv_rd_start + min_t(u32, mv_win, hevc->mv_slot_size));
			amvdec_write_dos(core, HEVC_MPRED_MV_RPTR,
					 mv_rd_start + start_ctb * mv_unit);
		}
		if (hevc_lc_dbg)
			dev_info(core->dev,
				 "hevc lc: poc=%d st=%u ctb=%u dep=%d mvd1z=%u nr=%u/%u col=%d(i=%u) lt=%#x hdr=%#x si=%#x dbo=%u len=%lu\n",
				 cur_poc, slice_type, start_ctb, is_dep,
				 mvd_l1_zero, num_ref_l0, num_ref_l1,
				 col_buf_idx, col_is_intra, lt_ref,
				 hdr_info, slice_info, sp->data_byte_offset,
				 vb2_get_plane_payload(src_vb, 0));
		amvdec_clear_dos_bits(core, HEVC_MPRED_CTRL4, BIT(6));
		if (slice_type != 2 && has_col_ref && !col_is_intra)
			amvdec_write_dos_bits(core, HEVC_MPRED_CTRL4, BIT(6));
	}

	if (start_ctb == 0)
		codec_hevc_lc_program_output(sess, dst_vb, pic_w, pic_h);

	/* Pack compact per-slice geometry into HEVC_ASSIST_SCRATCH_1..5.
	 * Subtract emulation-prevention 0x03 bytes inside [0..data_byte_offset)
	 * because the hardware shifter strips 00 00 03 before HEVC_SHIFT_COMMAND.
	 */
	{
		const u8 *src = vb2_plane_vaddr(src_vb, 0);
		u32 scan_len = min_t(u32, sp->data_byte_offset,
				     vb2_get_plane_payload(src_vb, 0));
		u32 epb = 0, k;

		if (src) {
			for (k = 2; k < scan_len; k++) {
				if (src[k - 2] == 0 && src[k - 1] == 0 &&
				    src[k] == 3)
					epb++;
			}
		}
		hdr_skip = (sp->data_byte_offset > epb ?
			    sp->data_byte_offset - epb : 0) * 8;
	}
	flags = (start_ctb == 0) ? BIT(0) : 0;
	if (sp->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT)
		flags |= BIT(1);
	if (pps->flags & V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED)
		flags |= BIT(2);
	if (pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED)
		flags |= BIT(3);

	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_1,
			 (pic_h_ctb << 16) | (pic_w_ctb & 0xffff));
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_2,
			 (start_y << 16) | (start_x & 0xffff));
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_3,
			 (slice_type << 24) | (lcu_log2 << 16) |
			 (start_ctb & 0xffff));
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_4,
			 (pic_h << 16) | (pic_w & 0xffff));
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_5,
			 (hdr_skip << 16) | (flags & 0xffff));

	/* Firmware kick happens in codec_hevc_lc_post_queue() AFTER esparser_write_data() */
	return 0;
}

static void codec_hevc_lc_post_queue(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	dma_wmb();	/* the tile table before the command */
	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_0,
			 hevc_lc_ping ? LC_HEVC_CMD_PING : LC_HEVC_CMD_DECODE);
}

static irqreturn_t codec_hevc_lc_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_CLR_REG, 1);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t codec_hevc_lc_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc_lc *hevc = sess->priv;
	u32 status, stage, ctbs;
	bool damaged = false;

	if (!hevc)
		return IRQ_HANDLED;

	status = amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_0);
	stage = amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_6);
	ctbs = amvdec_read_dos(core, HEVC_ASSIST_SCRATCH_7);

	dev_dbg(core->dev,
		"hevc lc: done status=%#x stage=%#x ctbs=%u last=%d\n",
		status, stage, ctbs, hevc->last_slice);

	amvdec_write_dos(core, HEVC_ASSIST_SCRATCH_0, LC_HEVC_CMD_IDLE);

	/* the count is the slice's: a picture is whole when all blocks came */
	hevc->ctbs_done += ctbs;
	if (hevc->last_slice) {
		damaged = !hevc_lc_ping && (status != LC_HEVC_CMD_DONE ||
					    hevc->ctbs_done < hevc->pic_ctbs);
		hevc->pic_open = false;
		if (damaged)
			dev_warn_ratelimited(core->dev,
					     "hevc lc: %u of %u blocks decoded, status %#x\n",
					     hevc->ctbs_done, hevc->pic_ctbs,
					     status);
	}

	{
		struct vb2_v4l2_buffer *dst_vbuf;
		struct amvdec_timestamp *ts = NULL;
		unsigned long irqflags;
		struct vb2_v4l2_buffer *src = xchg(&sess->held_src, NULL);

		spin_lock_irqsave(&sess->ts_spinlock, irqflags);
		if (!list_empty(&sess->timestamps)) {
			ts = list_first_entry(&sess->timestamps,
					      struct amvdec_timestamp, list);
			list_del(&ts->list);
		}
		spin_unlock_irqrestore(&sess->ts_spinlock, irqflags);
		kfree(ts);

		if (!hevc->last_slice) {
			dst_vbuf = v4l2_m2m_next_dst_buf(sess->m2m_ctx);
			if (dst_vbuf) {
				if (src)
					v4l2_m2m_buf_copy_metadata(src, dst_vbuf);
				dst_vbuf->is_held = true;
			}
		} else {
			dst_vbuf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx);
			if (dst_vbuf) {
				u32 ysz = amvdec_get_output_size(sess);

				if (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M) {
					vb2_set_plane_payload(&dst_vbuf->vb2_buf, 0, ysz);
					vb2_set_plane_payload(&dst_vbuf->vb2_buf, 1, ysz / 2);
				} else {
					vb2_set_plane_payload(&dst_vbuf->vb2_buf, 0,
							      ysz + ysz / 2);
				}
				if (src)
					v4l2_m2m_buf_copy_metadata(src, dst_vbuf);
				dst_vbuf->is_held = false;
				dst_vbuf->sequence = sess->sequence_cap++;
				dst_vbuf->field = V4L2_FIELD_NONE;
				if (damaged)
					amvdec_lose_picture(sess, dst_vbuf);
				v4l2_m2m_buf_done(dst_vbuf,
						  amvdec_picture_state(sess, dst_vbuf));
				sess->dst_delivered++;
			}
		}

		amvdec_complete_src_req(sess, src, VB2_BUF_STATE_DONE);
		atomic_dec_if_positive(&sess->esparser_queued_bufs);
	}

	v4l2_m2m_job_finish_capture_later(sess->m2m_dev, sess->m2m_ctx);

	return IRQ_HANDLED;
}

static struct amvdec_codec_ops codec_hevc_lc_ops = {
	.start = codec_hevc_lc_start,
	.stop = codec_hevc_lc_stop,
	.pre_queue = codec_hevc_lc_pre_queue,
	.post_queue = codec_hevc_lc_post_queue,
	.isr = codec_hevc_lc_isr,
	.threaded_isr = codec_hevc_lc_threaded_isr,
};

static int __init codec_hevc_lc_init(void)
{
	return amvdec_register_codec(V4L2_PIX_FMT_HEVC_SLICE,
				     &codec_hevc_lc_ops);
}

static void __exit codec_hevc_lc_exit(void)
{
	amvdec_unregister_codec(V4L2_PIX_FMT_HEVC_SLICE, &codec_hevc_lc_ops);
}

module_init(codec_hevc_lc_init);
module_exit(codec_hevc_lc_exit);

MODULE_DESCRIPTION("Amlogic VDEC_HEVC stateless HEVC codec driver (LC firmware)");
MODULE_AUTHOR("Libre Computer Project");
MODULE_LICENSE("GPL");
