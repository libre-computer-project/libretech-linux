// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) Rockchip Electronics Co., Ltd.
 * Author: Jacob Chen <jacob-chen@iotwrt.com>
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/pm_runtime.h>

#include <media/v4l2-common.h>

#include "rga-hw.h"
#include "rga.h"

enum e_rga_start_pos {
	LT = 0,
	LB = 1,
	RT = 2,
	RB = 3,
};

struct rga_corners_addrs {
	struct rga_addrs left_top;
	struct rga_addrs right_top;
	struct rga_addrs left_bottom;
	struct rga_addrs right_bottom;
};

static unsigned int rga_get_scaling(unsigned int src, unsigned int dst)
{
	/*
	 * The rga hw scaling factor is a normalized inverse of the
	 * scaling factor.
	 * For example: When source width is 100 and destination width is 200
	 * (scaling of 2x), then the hw factor is NC * 100 / 200.
	 * The normalization factor (NC) is 2^16 = 0x10000.
	 */

	return (src > dst) ? ((dst << 16) / src) : ((src << 16) / dst);
}

static struct rga_corners_addrs
rga_get_corner_addrs(const struct rga_frame *frm, const struct rga_addrs *addrs,
		     unsigned int x, unsigned int y, unsigned int w, unsigned int h)
{
	struct rga_corners_addrs corner_addrs;
	struct rga_addrs *lt, *lb, *rt, *rb;
	const struct v4l2_format_info *format_info;
	unsigned int x_div = 0,
		     y_div = 0, y_stride = 0, uv_stride = 0, pixel_width = 0;

	lt = &corner_addrs.left_top;
	lb = &corner_addrs.left_bottom;
	rt = &corner_addrs.right_top;
	rb = &corner_addrs.right_bottom;

	format_info = v4l2_format_info(frm->pix.pixelformat);
	/* x_div is only used for the u/v planes.
	 * When the format doesn't have these, use 1 to avoid a division by zero.
	 */
	x_div = rga_info_chroma_xdiv(format_info);
	y_div = format_info->vdiv;
	y_stride = frm->pix.plane_fmt[0].bytesperline;
	uv_stride = y_stride / x_div;
	pixel_width = rga_info_pixel_bytes(format_info);

	lt->y_addr = addrs->y_addr + y * y_stride + x * pixel_width;
	lt->u_addr = addrs->u_addr + (y / y_div) * uv_stride + x / x_div;
	lt->v_addr = addrs->v_addr + (y / y_div) * uv_stride + x / x_div;

	lb->y_addr = lt->y_addr + (h - 1) * y_stride;
	lb->u_addr = lt->u_addr + (h / y_div - 1) * uv_stride;
	lb->v_addr = lt->v_addr + (h / y_div - 1) * uv_stride;

	rt->y_addr = lt->y_addr + (w - 1) * pixel_width;
	rt->u_addr = lt->u_addr + w / x_div - 1;
	rt->v_addr = lt->v_addr + w / x_div - 1;

	rb->y_addr = lb->y_addr + (w - 1) * pixel_width;
	rb->u_addr = lb->u_addr + w / x_div - 1;
	rb->v_addr = lb->v_addr + w / x_div - 1;

	return corner_addrs;
}

static struct rga_addrs *rga_lookup_draw_pos(struct rga_corners_addrs *corner_addrs,
					     u32 rotate_mode,
					     u32 mirr_mode)
{
	static enum e_rga_start_pos rot_mir_point_matrix[4][4] = {
		{
			LT, RT, LB, RB,
		},
		{
			RT, LT, RB, LB,
		},
		{
			RB, LB, RT, LT,
		},
		{
			LB, RB, LT, RT,
		},
	};

	if (!corner_addrs)
		return NULL;

	switch (rot_mir_point_matrix[rotate_mode][mirr_mode]) {
	case LT:
		return &corner_addrs->left_top;
	case LB:
		return &corner_addrs->left_bottom;
	case RT:
		return &corner_addrs->right_top;
	case RB:
		return &corner_addrs->right_bottom;
	}

	return NULL;
}

/*
 * Each surface's MMU_CTRL1 nibble: the enable bit alone, as the vendor driver
 * programs it (librga's mmu_flag gives src0/dst_mmu_flag = 1, and
 * rga2_set_mmu_reg_info() writes that nibble). With flush and prefetch set as
 * well (0x7), RK3328 returned a quarter of its frames as done without writing
 * them, its chains timed out several times a minute, and the engine wrote its
 * output into kernel memory
 * (B277).
 */
#define RGA_MMU_SURFACE_EN	0x1

static void rga_cmd_set_src_addr(u32 *dest, dma_addr_t dma_addr)
{
	unsigned int reg;

	reg = RGA_MMU_SRC_BASE - RGA_MODE_BASE_REG;
	dest[reg >> 2] = dma_addr >> 4;

	reg = RGA_MMU_CTRL1 - RGA_MODE_BASE_REG;
	dest[reg >> 2] |= RGA_MMU_SURFACE_EN;
}

static void rga_cmd_set_src1_addr(u32 *dest, dma_addr_t dma_addr)
{
	unsigned int reg;

	reg = RGA_MMU_SRC1_BASE - RGA_MODE_BASE_REG;
	dest[reg >> 2] = dma_addr >> 4;

	reg = RGA_MMU_CTRL1 - RGA_MODE_BASE_REG;
	dest[reg >> 2] |= RGA_MMU_SURFACE_EN << 4;
}

static void rga_cmd_set_dst_addr(u32 *dest, dma_addr_t dma_addr)
{
	unsigned int reg;

	reg = RGA_MMU_DST_BASE - RGA_MODE_BASE_REG;
	dest[reg >> 2] = dma_addr >> 4;

	reg = RGA_MMU_CTRL1 - RGA_MODE_BASE_REG;
	dest[reg >> 2] |= RGA_MMU_SURFACE_EN << 8;
}

static void rga_cmd_set_trans_info(u32 *dest, const struct rga_params *p)
{
	unsigned int scale_dst_w, scale_dst_h;
	unsigned int src_h, src_w, dst_h, dst_w;
	union rga_src_info src_info;
	union rga_dst_info dst_info;
	union rga_src_x_factor x_factor;
	union rga_src_y_factor y_factor;
	union rga_src_vir_info src_vir_info;
	union rga_src_act_info src_act_info;
	union rga_dst_vir_info dst_vir_info;
	union rga_dst_act_info dst_act_info;
	u32 in_stride, out_stride;
	struct rga_fmt *in_fmt = p->in.fmt;
	struct rga_fmt *out_fmt = p->out.fmt;

	src_h = p->in.crop.height;
	src_w = p->in.crop.width;
	dst_h = p->out.crop.height;
	dst_w = p->out.crop.width;

	src_info.val = dest[(RGA_SRC_INFO - RGA_MODE_BASE_REG) >> 2];
	dst_info.val = dest[(RGA_DST_INFO - RGA_MODE_BASE_REG) >> 2];
	x_factor.val = dest[(RGA_SRC_X_FACTOR - RGA_MODE_BASE_REG) >> 2];
	y_factor.val = dest[(RGA_SRC_Y_FACTOR - RGA_MODE_BASE_REG) >> 2];
	src_vir_info.val = dest[(RGA_SRC_VIR_INFO - RGA_MODE_BASE_REG) >> 2];
	src_act_info.val = dest[(RGA_SRC_ACT_INFO - RGA_MODE_BASE_REG) >> 2];
	dst_vir_info.val = dest[(RGA_DST_VIR_INFO - RGA_MODE_BASE_REG) >> 2];
	dst_act_info.val = dest[(RGA_DST_ACT_INFO - RGA_MODE_BASE_REG) >> 2];

	src_info.data.format = in_fmt->hw_format;
	src_info.data.swap = in_fmt->color_swap;
	dst_info.data.format = out_fmt->hw_format;
	dst_info.data.swap = out_fmt->color_swap;

	/*
	 * CSC mode must only be set when the colorspace families differ between
	 * input and output. It must remain unset (zeroed) if both are the same.
	 */

	if (RGA_COLOR_FMT_IS_YUV(in_fmt->hw_format) &&
	    RGA_COLOR_FMT_IS_RGB(out_fmt->hw_format)) {
		/*
		 * Measured on the RK3328 RGA2 (a fit of the RGB output on Y, Cb,
		 * Cr): the source BT601_R0 and BT709_R0 decode LIMITED-range
		 * BT.601 / BT.709.  BT601_R1 takes full-range BT.601; the 2-bit
		 * field has no full-range BT.709 (RGA_SRC_CSC_MODE_BT709_R1 does
		 * not fit), so rga_adjust_and_map_format() answers that with
		 * limited range.
		 */
		if (p->in.pix.colorspace == V4L2_COLORSPACE_REC709)
			src_info.data.csc_mode = RGA_SRC_CSC_MODE_BT709_R0;
		else if (p->in.pix.quantization == V4L2_QUANTIZATION_FULL_RANGE)
			src_info.data.csc_mode = RGA_SRC_CSC_MODE_BT601_R1;
		else
			src_info.data.csc_mode = RGA_SRC_CSC_MODE_BT601_R0;
	}

	if (RGA_COLOR_FMT_IS_RGB(in_fmt->hw_format) &&
	    RGA_COLOR_FMT_IS_YUV(out_fmt->hw_format)) {
		/*
		 * Measured on the RK3328 RGA2: BT601_R0 writes full-range BT.601
		 * and BT601_R1 limited-range BT.601 (each within 1 code value).
		 * Mode 3 (BT709_R0) is neither BT.709 range: full-range BT.709
		 * coefficients with the output clipped to 16-235/240 (13-14 code
		 * values off on saturated colours), so RGB -> YUV is always
		 * BT.601, and rga_adjust_and_map_format() never reports REC709
		 * for it.  Program the range the capture format reports: full
		 * only when it says so, otherwise limited (a YUV format's
		 * default quantization).
		 */
		if (p->out.pix.quantization == V4L2_QUANTIZATION_FULL_RANGE)
			dst_info.data.csc_mode = RGA_DST_CSC_MODE_BT601_R0;
		else
			dst_info.data.csc_mode = RGA_DST_CSC_MODE_BT601_R1;
	}

	/*
	 * MIRR_MODE_X mirrors along x (a horizontal flip), MIRR_MODE_Y along y,
	 * as the start-corner table in rga_lookup_draw_pos() assumes.
	 */
	if (p->hflip)
		src_info.data.mir_mode |= RGA_SRC_MIRR_MODE_X;

	if (p->vflip)
		src_info.data.mir_mode |= RGA_SRC_MIRR_MODE_Y;

	switch (p->rotate) {
	case 90:
		src_info.data.rot_mode = RGA_SRC_ROT_MODE_90_DEGREE;
		break;
	case 180:
		src_info.data.rot_mode = RGA_SRC_ROT_MODE_180_DEGREE;
		break;
	case 270:
		src_info.data.rot_mode = RGA_SRC_ROT_MODE_270_DEGREE;
		break;
	default:
		src_info.data.rot_mode = RGA_SRC_ROT_MODE_0_DEGREE;
		break;
	}

	/*
	 * Calculate the up/down scaling mode/factor.
	 *
	 * RGA used to scale the picture first, and then rotate second,
	 * so we need to swap the w/h when rotate degree is 90/270.
	 */
	if (src_info.data.rot_mode == RGA_SRC_ROT_MODE_90_DEGREE ||
	    src_info.data.rot_mode == RGA_SRC_ROT_MODE_270_DEGREE) {
		scale_dst_h = dst_w;
		scale_dst_w = dst_h;
	} else {
		scale_dst_w = dst_w;
		scale_dst_h = dst_h;
	}

	if (src_w == scale_dst_w) {
		src_info.data.hscl_mode = RGA_SRC_HSCL_MODE_NO;
		x_factor.val = 0;
	} else if (src_w > scale_dst_w) {
		src_info.data.hscl_mode = RGA_SRC_HSCL_MODE_DOWN;
		x_factor.data.down_scale_factor =
			rga_get_scaling(src_w, scale_dst_w) + 1;
	} else {
		src_info.data.hscl_mode = RGA_SRC_HSCL_MODE_UP;
		x_factor.data.up_scale_factor =
			rga_get_scaling(src_w - 1, scale_dst_w - 1);
	}

	if (src_h == scale_dst_h) {
		src_info.data.vscl_mode = RGA_SRC_VSCL_MODE_NO;
		y_factor.val = 0;
	} else if (src_h > scale_dst_h) {
		src_info.data.vscl_mode = RGA_SRC_VSCL_MODE_DOWN;
		y_factor.data.down_scale_factor =
			rga_get_scaling(src_h, scale_dst_h) + 1;
	} else {
		src_info.data.vscl_mode = RGA_SRC_VSCL_MODE_UP;
		y_factor.data.up_scale_factor =
			rga_get_scaling(src_h - 1, scale_dst_h - 1);
	}

	/*
	 * Calculate the framebuffer virtual strides and active size,
	 * note that the step of vir_stride / vir_width is 4 byte words
	 */
	in_stride = p->in.pix.plane_fmt[0].bytesperline;
	src_vir_info.data.vir_stride = in_stride >> 2;
	src_vir_info.data.vir_width = in_stride >> 2;

	src_act_info.data.act_height = src_h - 1;
	src_act_info.data.act_width = src_w - 1;

	out_stride = p->out.pix.plane_fmt[0].bytesperline;
	dst_vir_info.data.vir_stride = out_stride >> 2;
	dst_act_info.data.act_height = dst_h - 1;
	dst_act_info.data.act_width = dst_w - 1;

	dest[(RGA_SRC_X_FACTOR - RGA_MODE_BASE_REG) >> 2] = x_factor.val;
	dest[(RGA_SRC_Y_FACTOR - RGA_MODE_BASE_REG) >> 2] = y_factor.val;
	dest[(RGA_SRC_VIR_INFO - RGA_MODE_BASE_REG) >> 2] = src_vir_info.val;
	dest[(RGA_SRC_ACT_INFO - RGA_MODE_BASE_REG) >> 2] = src_act_info.val;

	dest[(RGA_SRC_INFO - RGA_MODE_BASE_REG) >> 2] = src_info.val;

	dest[(RGA_DST_VIR_INFO - RGA_MODE_BASE_REG) >> 2] = dst_vir_info.val;
	dest[(RGA_DST_ACT_INFO - RGA_MODE_BASE_REG) >> 2] = dst_act_info.val;

	dest[(RGA_DST_INFO - RGA_MODE_BASE_REG) >> 2] = dst_info.val;
}

static void rga_cmd_set_src_info(u32 *dest, const struct rga_params *p,
				 const struct rga_addrs *addrs)
{
	struct rga_corners_addrs src_corner_addrs;
	unsigned int src_h, src_w, src_x, src_y;

	src_h = p->in.crop.height;
	src_w = p->in.crop.width;
	src_x = p->in.crop.left;
	src_y = p->in.crop.top;

	/*
	 * Calculate the source framebuffer base address with offset pixel.
	 */
	src_corner_addrs = rga_get_corner_addrs(&p->in, addrs,
						src_x, src_y, src_w, src_h);

	dest[(RGA_SRC_Y_RGB_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		src_corner_addrs.left_top.y_addr;
	dest[(RGA_SRC_CB_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		src_corner_addrs.left_top.u_addr;
	dest[(RGA_SRC_CR_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		src_corner_addrs.left_top.v_addr;
}

static void rga_cmd_set_dst_info(u32 *dest, const struct rga_params *p,
				 const struct rga_addrs *addrs)
{
	struct rga_addrs *dst_addrs;
	struct rga_corners_addrs corner_addrs;
	unsigned int dst_h, dst_w, dst_x, dst_y;
	unsigned int mir_mode = 0;
	unsigned int rot_mode = 0;

	dst_h = p->out.crop.height;
	dst_w = p->out.crop.width;
	dst_x = p->out.crop.left;
	dst_y = p->out.crop.top;

	if (p->hflip)
		mir_mode |= RGA_SRC_MIRR_MODE_X;
	if (p->vflip)
		mir_mode |= RGA_SRC_MIRR_MODE_Y;

	switch (p->rotate) {
	case 90:
		rot_mode = RGA_SRC_ROT_MODE_90_DEGREE;
		break;
	case 180:
		rot_mode = RGA_SRC_ROT_MODE_180_DEGREE;
		break;
	case 270:
		rot_mode = RGA_SRC_ROT_MODE_270_DEGREE;
		break;
	default:
		rot_mode = RGA_SRC_ROT_MODE_0_DEGREE;
		break;
	}

	/*
	 * Configure the dest framebuffer base address with pixel offset.
	 */
	corner_addrs = rga_get_corner_addrs(&p->out, addrs, dst_x, dst_y, dst_w, dst_h);
	dst_addrs = rga_lookup_draw_pos(&corner_addrs, rot_mode, mir_mode);

	dest[(RGA_DST_Y_RGB_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		dst_addrs->y_addr;
	/*
	 * The destination UV-swap bit is ignored for planar YUV420 (measured on
	 * the RK3328: a YVU420 capture came out in YUV420 plane order with the bit
	 * set or clear), so write YVU420's V plane through the Cb base address and
	 * its U plane through the Cr base address instead.
	 */
	if (p->out.pix.pixelformat == V4L2_PIX_FMT_YVU420)
		swap(dst_addrs->u_addr, dst_addrs->v_addr);
	dest[(RGA_DST_CB_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		dst_addrs->u_addr;
	dest[(RGA_DST_CR_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		dst_addrs->v_addr;
}

static void rga_cmd_set_mode(u32 *dest, const struct rga_params *p)
{
	union rga_mode_ctrl mode;
	union rga_alpha_ctrl0 alpha_ctrl0;
	union rga_alpha_ctrl1 alpha_ctrl1;

	mode.val = 0;
	alpha_ctrl0.val = 0;
	alpha_ctrl1.val = 0;

	mode.data.gradient_sat = 1;
	mode.data.render = RGA_MODE_RENDER_BITBLT;
	mode.data.bitblt = RGA_MODE_BITBLT_MODE_SRC_TO_DST;

	if (p->alpha < 255) {
		/*
		 * Enable global alpha blending.  Program the alpha/ROP block
		 * to multiply source pixels by the global alpha value.
		 *
		 * ALPHA_CTRL0: enable the alpha/ROP block, select alpha mode
		 * (not ROP), and set the source global alpha value.
		 *
		 * ALPHA_CTRL1: configure source channel for global alpha
		 * blend with color pre-multiplication.  Destination channel
		 * is unused in SRC_TO_DST bitblt mode.
		 */
		alpha_ctrl0.data.rop_en = 1;
		alpha_ctrl0.data.rop_select = RGA_ALPHA_SELECT_ALPHA;
		alpha_ctrl0.data.src_fading_val = p->alpha;

		alpha_ctrl1.data.src_blend_m0 = RGA_ALPHA_BLEND_GLOBAL;
		alpha_ctrl1.data.src_alpha_m0 = RGA_ALPHA_NORMAL;
		alpha_ctrl1.data.src_factor_m0 = RGA_ALPHA_FACTOR_ONE;
		alpha_ctrl1.data.src_alpha_cal_m0 = RGA_ALPHA_CAL_NORMAL;
		alpha_ctrl1.data.src_color_m0 = RGA_ALPHA_COLOR_MULTIPLY_CAL;
	}

	dest[(RGA_ALPHA_CTRL0 - RGA_MODE_BASE_REG) >> 2] = alpha_ctrl0.val;
	dest[(RGA_ALPHA_CTRL1 - RGA_MODE_BASE_REG) >> 2] = alpha_ctrl1.val;

	dest[(RGA_MODE_CTRL - RGA_MODE_BASE_REG) >> 2] = mode.val;
}

/*
 * Build one job's command at slot @idx of the command buffer (each slot
 * one 32-word command, RGA_CMDBUF_SIZE): memory only, no engine register
 * written. @src and @dst are the buffers' RGA MMU tables, the addresses
 * each plane's start in its mapping.
 */
static void rga_hw_build(struct rockchip_rga *rga, unsigned int idx,
			 const struct rga_params *p,
			 dma_addr_t src, const struct rga_addrs *src_addrs,
			 dma_addr_t dst, const struct rga_addrs *dst_addrs)
{
	u32 *dest = rga->cmdbuf_virt + idx * RGA_CMDBUF_SIZE;

	memset(dest, 0, RGA_CMDBUF_SIZE);

	if (src)
		rga_cmd_set_src_addr(dest, src);
	if (dst) {
		/*
		 * Due to hardware bug,
		 * src1 mmu also should be configured when using alpha blending.
		 */
		rga_cmd_set_src1_addr(dest, dst);
		rga_cmd_set_dst_addr(dest, dst);
	}
	rga_cmd_set_mode(dest, p);

	rga_cmd_set_src_info(dest, p, src_addrs);
	rga_cmd_set_dst_info(dest, p, dst_addrs);
	rga_cmd_set_trans_info(dest, p);
}

/*
 * Run the first @n commands of the command buffer as one chain: CMD_BASE at
 * the buffer, then CMD_CTRL with INCR_NUM = n - 1 (bits 12:3) and
 * CMD_LINE_ST_P (bit 0). One interrupt (ALL_CMD_DONE) ends the chain;
 * RGA_STATUS1 counts the finished commands (rga_hw_chain_progress()).
 */
/*
 * The block's own protected soft reset, the one the BSP issues (rga3/rga2_reg_info.c
 * rga2_soft_reset()): both clock domains, with RST_PROTECT_P, then wait for
 * SYS_CTRL bit 0 to fall. Callable in atomic context: it busy-waits at most
 * RGA_SOFT_RESET_TIMEOUT_US. Returns true when the reset completed.
 */
static bool rga_hw_soft_reset(struct rockchip_rga *rga)
{
	unsigned int i;

	rga_write(rga, RGA_SYS_CTRL, RGA_SYS_CTRL_ACLK_SRESET_P |
		  RGA_SYS_CTRL_CCLK_SRESET_P | RGA_SYS_CTRL_RST_PROTECT_P);

	for (i = 0; i < RGA_SOFT_RESET_TIMEOUT_US; i++) {
		if (!(rga_read(rga, RGA_SYS_CTRL) & RGA_SYS_CTRL_OP_ST_P))
			return true;
		udelay(1);
	}
	return false;
}

/* The block still reports a chain running (RGA_STATUS1 SW_RGA_STA) */
static bool rga_hw_running(struct rockchip_rga *rga)
{
	return rga_read(rga, RGA_STATUS1) & RGA_STATUS1_SW_RGA_STA;
}

/*
 * The start sequence, as the BSP runs it for RGA 3.2.63318 (rga3/rga_drv.c sets
 * RGA_HW_ISSUE_DIS_AUTO_RST for that version; rga2_reg_info.c rga2_set_reg()):
 * AUTO_RST is never enabled on this block. Instead, with the interrupt enables
 * and the mode control cleared, a protected soft reset precedes every start;
 * then master mode with automatic clock gating, the done and error interrupts,
 * and the BSP's read-outstanding limit.
 *
 * B263/B277: the driver used to start with SYS_CTRL 0x22 -- CMD_MODE|AUTO_RST,
 * without RST_PROTECT_P -- and a chain kicked after a timeout's reset then ran
 * with none of its command loaded, until the RGA's bus could no longer idle and
 * the machine stopped.
 *
 *
 * A soft reset that does not complete leaves the block still running whatever
 * it was on, so the chain is not started over it: its jobs stay unstarted, and
 * the core's watchdog ends them through rga_be_reset(), which goes on to the CRU
 * lines and marks the engine dead if they fail too.
 */
static void rga_hw_kick_chain(struct rockchip_rga *rga, unsigned int n)
{
	rga_write(rga, RGA_INT, 0);
	rga_write(rga, RGA_MODE_BASE_REG, 0);
	if (!rga_hw_soft_reset(rga)) {
		dev_err_ratelimited(rga->dev,
				    "soft reset before start did not complete: chain not started\n");
		return;
	}

	rga_write(rga, RGA_CMD_BASE, rga->cmdbuf_phy);

	/* sync CMD buf for RGA */
	dma_sync_single_for_device(rga->dev, rga->cmdbuf_phy,
				   n * RGA_CMDBUF_SIZE, DMA_BIDIRECTIONAL);

	rga_write(rga, RGA_SYS_CTRL, RGA_SYS_CTRL_AUTO_CKG | RGA_SYS_CTRL_CMD_MODE);

	rga_write(rga, RGA_INT, RGA_INT_ALL_CMD_DONE_EN | RGA_INT_MMU_EN |
		  RGA_INT_ERROR_EN);

	rga_write(rga, RGA_CMD_CTRL,
		  FIELD_PREP(RGA_CMD_CTRL_MAX_RD_OUTSTANDING, 0x3f) |
		  FIELD_PREP(RGA_CMD_CTRL_INCR_NUM, n - 1) | RGA_CMD_CTRL_CMD_LINE_ST_P);
}

/* How many commands of the running (or last) chain have finished */
static unsigned int rga_hw_chain_progress(struct rockchip_rga *rga)
{
	return FIELD_GET(RGA_STATUS1_SW_CMD_CUR_NUM, rga_read(rga, RGA_STATUS1));
}

/*
 * The chain's interrupt: clear what it raised, and say whether the chain ended
 * and how many of its commands finished.
 *
 * B261: an error or MMU fault ends the chain here, as the BSP's rga2_irq() does.
 * The block stays running after one and raises it again, so a handler that only
 * clears the flag and waits for ALL_CMD_DONE turns a faulting block into an
 * interrupt storm (RCU stalled for 190 s). Read the progress first,
 * then stop the block with its protected soft reset. The command it was on is
 * the failing one, so it does not count as finished.
 */
static bool rga_hw_chain_irq(struct rockchip_rga *rga, unsigned int *finished,
			     int *err_status)
{
	unsigned int cur;
	int intr;

	intr = rga_read(rga, RGA_INT) & 0xf;

	rga_mod(rga, RGA_INT, intr << 4, 0xf << 4);

	if (intr & (RGA_INT_ERROR_FLAG | RGA_INT_MMU_FLAG)) {
		cur = rga_hw_chain_progress(rga);
		/*
		 * D1 (R2-RM-7): mask RGA interrupts immediately and defer soft
		 * reset to twod_core's process-context reset worker instead of
		 * busy-waiting up to 1000 us in hard IRQ.
		 */
		rga_write(rga, RGA_INT, 0);
		dev_err_ratelimited(rga->dev, "%s interrupt after %u commands: scheduling reset\n",
				    intr & RGA_INT_ERROR_FLAG ? "bus error" : "MMU fault", cur);
		*finished = cur ? cur - 1 : 0;
		*err_status = (intr & RGA_INT_MMU_FLAG) ? -EFAULT : -EIO;
		return true;
	}

	/* ALL_CMD_DONE: the chain ended; STATUS1 says how many commands finished */
	if (intr & RGA_INT_ALL_CMD_DONE_FLAG) {
		*finished = rga_hw_chain_progress(rga);
		*err_status = 0;
		return true;
	}

	return false;
}

static bool rga_handle_irq(struct rockchip_rga *rga)
{
	int intr;

	intr = rga_read(rga, RGA_INT) & 0xf;

	rga_mod(rga, RGA_INT, intr << 4, 0xf << 4);

	return intr & RGA_INT_COMMAND_FINISHED;
}

static void rga_get_version(struct rockchip_rga *rga)
{
	rga->version.major = (rga_read(rga, RGA_VERSION_INFO) >> 24) & 0xFF;
	rga->version.minor = (rga_read(rga, RGA_VERSION_INFO) >> 20) & 0x0F;
}

static struct rga_fmt formats[] = {
	{
		.fourcc = V4L2_PIX_FMT_ARGB32,
		.color_swap = RGA_COLOR_ALPHA_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR8888,
	},
	{
		.fourcc = V4L2_PIX_FMT_ABGR32,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR8888,
	},
	{
		.fourcc = V4L2_PIX_FMT_XBGR32,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_XBGR8888,
	},
	{
		.fourcc = V4L2_PIX_FMT_RGB24,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_RGB888,
	},
	{
		.fourcc = V4L2_PIX_FMT_BGR24,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_RGB888,
	},
	/*
	 * The 16-bit ARGB formats are not symmetric. With the same format and
	 * swap the engine WRITES A,R,G,B (ARGB444 / ARGB555) but READS R,G,B,A
	 * (RGBA444 / RGBA555), and no source swap value reads A,R,G,B (all eight
	 * measured on the RK3328). So each fourcc is offered on one queue only.
	 */
	{
		.fourcc = V4L2_PIX_FMT_ARGB444,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR4444,
		.dir = RGA_FMT_DST,
	},
	{
		.fourcc = V4L2_PIX_FMT_ARGB555,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR1555,
		.dir = RGA_FMT_DST,
	},
	{
		.fourcc = V4L2_PIX_FMT_RGBA444,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR4444,
		.dir = RGA_FMT_SRC,
	},
	{
		.fourcc = V4L2_PIX_FMT_RGBA555,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_ABGR1555,
		.dir = RGA_FMT_SRC,
	},
	{
		.fourcc = V4L2_PIX_FMT_RGB565,
		.color_swap = RGA_COLOR_RB_SWAP,
		.hw_format = RGA_COLOR_FMT_BGR565,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV21,
		.color_swap = RGA_COLOR_UV_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420SP,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV61,
		.color_swap = RGA_COLOR_UV_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV422SP,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420SP,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV12M,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420SP,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV422SP,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV420,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420P,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV422P,
		.color_swap = RGA_COLOR_NONE_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV422P,
	},
	{
		.fourcc = V4L2_PIX_FMT_YVU420,
		.color_swap = RGA_COLOR_UV_SWAP,
		.hw_format = RGA_COLOR_FMT_YUV420P,
	},
};

static bool rga_fmt_dir_ok(const struct rga_fmt *fmt, bool is_output)
{
	return !fmt->dir || (fmt->dir & (is_output ? RGA_FMT_SRC : RGA_FMT_DST));
}

static void *rga_adjust_and_map_format(struct rga_ctx *ctx,
				       struct v4l2_pix_format_mplane *format,
				       bool is_output)
{
	const struct v4l2_pix_format_mplane *other_format;
	const struct v4l2_format_info *format_info, *other_format_info;
	unsigned int i;

	if (!format)
		return &formats[0];

	/*
	 * The RGA2's colour conversions, as measured on the RK3328 (see
	 * rga_cmd_set_trans_info()): RGB -> YUV writes BT.601 only, and
	 * YUV -> RGB has no full-range BT.709 decode.  Report what the
	 * engine does; YUV -> YUV converts no colour and is left alone.
	 *
	 * A YUV capture of an RGB source keeps the source's colorspace (the
	 * core copies it there, and the primaries are the source's), so the
	 * encoding is what says BT.601: set it explicitly.  Left at DEFAULT,
	 * a REC709 colorspace implies BT.709, and a SET_CSC request for
	 * BT.709 or BT.2020 would be granted while BT.601 is written.
	 */
	format_info = v4l2_format_info(format->pixelformat);
	other_format = is_output ? &ctx->out.pix : &ctx->in.pix;
	other_format_info = v4l2_format_info(other_format->pixelformat);
	if (v4l2_is_format_yuv(format_info) &&
	    v4l2_is_format_rgb(other_format_info)) {
		if (!is_output)
			format->ycbcr_enc = V4L2_YCBCR_ENC_601;
		else if (format->colorspace == V4L2_COLORSPACE_REC709)
			format->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	}

	for (i = 0; i < ARRAY_SIZE(formats); i++) {
		if (formats[i].fourcc == format->pixelformat &&
		    rga_fmt_dir_ok(&formats[i], is_output))
			return &formats[i];
	}

	format->pixelformat = formats[0].fourcc;
	return &formats[0];
}

static int rga_enum_format(struct v4l2_fmtdesc *f)
{
	bool is_output = V4L2_TYPE_IS_OUTPUT(f->type);
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(formats); i++) {
		if (!rga_fmt_dir_ok(&formats[i], is_output))
			continue;
		if (n++ == f->index) {
			f->pixelformat = formats[i].fourcc;
			return 0;
		}
	}

	return -EINVAL;
}

const struct rga_hw rga2_hw = {
	.card_type = "rga2",
	.has_internal_iommu = true,
	.cmdbuf_size = RGA_CMDBUF_SIZE,
	.min_width = MIN_WIDTH,
	.max_width = MAX_WIDTH,
	.min_height = MIN_HEIGHT,
	.max_height = MAX_HEIGHT,
	.max_scaling_factor = MAX_SCALING_FACTOR,
	.stride_alignment = 4,
	.features = RGA_FEATURE_FLIP
		  | RGA_FEATURE_ROTATE
		  | RGA_FEATURE_BG_COLOR,

	.handle_irq = rga_handle_irq,
	.get_version = rga_get_version,
	.adjust_and_map_format = rga_adjust_and_map_format,
	.enum_format = rga_enum_format,

	/* RGA2 runs its jobs through the twod core, in chains */
	.chain_depth = RGA_CHAIN_DEPTH,
	.build = rga_hw_build,
	.kick_chain = rga_hw_kick_chain,
	.chain_progress = rga_hw_chain_progress,
	.chain_irq = rga_hw_chain_irq,
	.soft_reset = rga_hw_soft_reset,
	.running = rga_hw_running,
};
