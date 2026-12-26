// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) Rockchip Electronics Co., Ltd.
 * Author: Jacob Chen <jacob-chen@iotwrt.com>
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/pm_runtime.h>

#include "rga-hw.h"
#include "rga-mmu.h"
#include "rga.h"

enum e_rga_start_pos {
	LT = 0,
	LB = 1,
	RT = 2,
	RB = 3,
};

struct rga_corners_addr_offset {
	struct rga_addr_offset left_top;
	struct rga_addr_offset right_top;
	struct rga_addr_offset left_bottom;
	struct rga_addr_offset right_bottom;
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

static struct rga_corners_addr_offset
rga_get_addr_offset(const struct rga_frame *frm, const struct rga_addr_offset *offset,
		    unsigned int x, unsigned int y, unsigned int w, unsigned int h)
{
	struct rga_corners_addr_offset offsets;
	struct rga_addr_offset *lt, *lb, *rt, *rb;
	unsigned int x_div = 0,
		     y_div = 0, uv_stride = 0, pixel_width = 0;

	lt = &offsets.left_top;
	lb = &offsets.left_bottom;
	rt = &offsets.right_top;
	rb = &offsets.right_bottom;

	x_div = frm->fmt->x_div;
	y_div = frm->fmt->y_div;
	uv_stride = frm->stride / x_div;
	pixel_width = rga_luma_pixel_width(frm->fmt);

	/*
	 * The chroma terms are production's, unchanged, and the board is why: a
	 * corner address is where the block STARTS an access (rga_lookup_draw_pos()
	 * hands it to the base-address register for a mirrored or rotated
	 * destination), and a paired
	 * run on the board
	 * showed that moving it onto the U/V pair's own start makes the destination
	 * write its entire chroma plane one byte off while production is
	 * byte-perfect. The corner names the pair's END, so it stays as it was.
	 *
	 * What does change is pixel_width: the format's depth, not the padded
	 * stride / frame_w. Once the padding exceeds one pixel's worth that
	 * quotient stops being a bytes-per-pixel -- 1920 / 640 reads as 3 for an
	 * RGB565 row -- and the last luma pixel of a right-hand corner was carried
	 * past a table that is fine. Same expression as
	 * rga_mmu_walk_inside_table()'s, so the byte programmed here and the byte
	 * refused there cannot drift apart.
	 */
	lt->y_off = offset->y_off + y * frm->stride + x * pixel_width;
	lt->u_off = offset->u_off + (y / y_div) * uv_stride + x / x_div;
	lt->v_off = offset->v_off + (y / y_div) * uv_stride + x / x_div;

	lb->y_off = lt->y_off + (h - 1) * frm->stride;
	lb->u_off = lt->u_off + (h / y_div - 1) * uv_stride;
	lb->v_off = lt->v_off + (h / y_div - 1) * uv_stride;

	rt->y_off = lt->y_off + (w - 1) * pixel_width;
	rt->u_off = lt->u_off + w / x_div - 1;
	rt->v_off = lt->v_off + w / x_div - 1;

	rb->y_off = lb->y_off + (w - 1) * pixel_width;
	rb->u_off = lb->u_off + w / x_div - 1;
	rb->v_off = lb->v_off + w / x_div - 1;

	return offsets;
}

static struct rga_addr_offset *rga_lookup_draw_pos(struct
		rga_corners_addr_offset
		* offsets, u32 rotate_mode,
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

	if (!offsets)
		return NULL;

	switch (rot_mir_point_matrix[rotate_mode][mirr_mode]) {
	case LT:
		return &offsets->left_top;
	case LB:
		return &offsets->left_bottom;
	case RT:
		return &offsets->right_top;
	case RB:
		return &offsets->right_bottom;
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

static void rga_cmd_set_src_addr(struct rockchip_rga *rga, dma_addr_t dma_addr)
{
	u32 *dest = rga->cmd;
	unsigned int reg;

	reg = RGA_MMU_SRC_BASE - RGA_MODE_BASE_REG;
	dest[reg >> 2] = dma_addr >> 4;

	reg = RGA_MMU_CTRL1 - RGA_MODE_BASE_REG;
	dest[reg >> 2] |= RGA_MMU_SURFACE_EN;
}

static void rga_cmd_set_src1_addr(struct rockchip_rga *rga, dma_addr_t dma_addr)
{
	u32 *dest = rga->cmd;
	unsigned int reg;

	reg = RGA_MMU_SRC1_BASE - RGA_MODE_BASE_REG;
	dest[reg >> 2] = dma_addr >> 4;

	reg = RGA_MMU_CTRL1 - RGA_MODE_BASE_REG;
	dest[reg >> 2] |= RGA_MMU_SURFACE_EN << 4;
}

static void rga_cmd_set_dst_addr(struct rockchip_rga *rga, dma_addr_t dma_addr)
{
	u32 *dest = rga->cmd;
	unsigned int reg;

	reg = RGA_MMU_DST_BASE - RGA_MODE_BASE_REG;
	dest[reg >> 2] = dma_addr >> 4;

	reg = RGA_MMU_CTRL1 - RGA_MODE_BASE_REG;
	dest[reg >> 2] |= RGA_MMU_SURFACE_EN << 8;
}

static void rga_cmd_set_trans_info(struct rockchip_rga *rga, const struct rga_params *p)
{
	u32 *dest = rga->cmd;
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

	src_info.data.format = p->in.fmt->hw_format;
	src_info.data.swap = p->in.fmt->color_swap;
	dst_info.data.format = p->out.fmt->hw_format;
	dst_info.data.swap = p->out.fmt->color_swap;

	/*
	 * CSC mode must only be set when the colorspace families differ between
	 * input and output. It must remain unset (zeroed) if both are the same.
	 */

	if (RGA_COLOR_FMT_IS_YUV(p->in.fmt->hw_format) &&
	    RGA_COLOR_FMT_IS_RGB(p->out.fmt->hw_format)) {
		/*
		 * Measured on the RK3328 RGA2 (a fit of the RGB output on Y, Cb,
		 * Cr): the source BT601_R0 and BT709_R0 decode LIMITED-range
		 * BT.601 / BT.709.  BT601_R1 takes full-range BT.601; the 2-bit
		 * field has no full-range BT.709 (RGA_SRC_CSC_MODE_BT709_R1 does
		 * not fit), so vidioc_try_fmt() answers that with limited range.
		 */
		if (p->in.colorspace == V4L2_COLORSPACE_REC709)
			src_info.data.csc_mode = RGA_SRC_CSC_MODE_BT709_R0;
		else if (p->in.quantization == V4L2_QUANTIZATION_FULL_RANGE)
			src_info.data.csc_mode = RGA_SRC_CSC_MODE_BT601_R1;
		else
			src_info.data.csc_mode = RGA_SRC_CSC_MODE_BT601_R0;
	}

	if (RGA_COLOR_FMT_IS_RGB(p->in.fmt->hw_format) &&
	    RGA_COLOR_FMT_IS_YUV(p->out.fmt->hw_format)) {
		/*
		 * Measured on the RK3328 RGA2: BT601_R0 writes full-range BT.601
		 * and BT601_R1 limited-range BT.601 (each within 1 code value).
		 * Mode 3 (BT709_R0) is neither BT.709 range: full-range BT.709
		 * coefficients with the output clipped to 16-235/240 (13-14 code
		 * values off on saturated colours), so RGB -> YUV is always
		 * BT.601, and the driver never reports REC709 for it
		 * (vidioc_try_fmt(), vidioc_s_fmt()).  Program the range the
		 * capture format reports: limited unless the client asked for
		 * full.
		 */
		if (p->out.quantization == V4L2_QUANTIZATION_FULL_RANGE)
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
	src_vir_info.data.vir_stride = p->in.stride >> 2;
	src_vir_info.data.vir_width = p->in.stride >> 2;

	src_act_info.data.act_height = src_h - 1;
	src_act_info.data.act_width = src_w - 1;

	dst_vir_info.data.vir_stride = p->out.stride >> 2;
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

static void rga_cmd_set_src_info(struct rockchip_rga *rga, const struct rga_params *p,
				 const struct rga_addr_offset *offset)
{
	struct rga_corners_addr_offset src_offsets;
	u32 *dest = rga->cmd;
	unsigned int src_h, src_w, src_x, src_y;

	src_h = p->in.crop.height;
	src_w = p->in.crop.width;
	src_x = p->in.crop.left;
	src_y = p->in.crop.top;

	/*
	 * Calculate the source framebuffer base address with offset pixel.
	 */
	src_offsets = rga_get_addr_offset(&p->in, offset,
					  src_x, src_y, src_w, src_h);

	dest[(RGA_SRC_Y_RGB_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		src_offsets.left_top.y_off;
	dest[(RGA_SRC_CB_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		src_offsets.left_top.u_off;
	dest[(RGA_SRC_CR_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		src_offsets.left_top.v_off;
}

static void rga_cmd_set_dst_info(struct rockchip_rga *rga, const struct rga_params *p,
				 const struct rga_addr_offset *offset)
{
	struct rga_addr_offset *dst_offset;
	struct rga_corners_addr_offset offsets;
	u32 *dest = rga->cmd;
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
	offsets = rga_get_addr_offset(&p->out, offset, dst_x, dst_y, dst_w, dst_h);
	dst_offset = rga_lookup_draw_pos(&offsets, rot_mode, mir_mode);

	dest[(RGA_DST_Y_RGB_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		dst_offset->y_off;
	/*
	 * The destination UV-swap bit is ignored for planar YUV420 (measured on
	 * the RK3328: a YVU420 capture came out in YUV420 plane order with the bit
	 * set or clear), so write YVU420's V plane through the Cb base address and
	 * its U plane through the Cr base address instead.
	 */
	if (p->out.fmt->fourcc == V4L2_PIX_FMT_YVU420)
		swap(dst_offset->u_off, dst_offset->v_off);
	dest[(RGA_DST_CB_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		dst_offset->u_off;
	dest[(RGA_DST_CR_BASE_ADDR - RGA_MODE_BASE_REG) >> 2] =
		dst_offset->v_off;
}

static void rga_cmd_set_mode(struct rockchip_rga *rga, const struct rga_params *p)
{
	u32 *dest = rga->cmd;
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
 * written. @src and @dst are the buffers' RGA MMU tables, the offsets each
 * plane's start in its mapping.
 */
void rga_hw_build(struct rockchip_rga *rga, unsigned int idx,
		  const struct rga_params *p,
		  dma_addr_t src, const struct rga_addr_offset *src_off,
		  dma_addr_t dst, const struct rga_addr_offset *dst_off)
{
	rga->cmd = rga->cmdbuf_virt + idx * RGA_CMDBUF_SIZE;
	memset(rga->cmd, 0, RGA_CMDBUF_SIZE);

	if (src)
		rga_cmd_set_src_addr(rga, src);
	if (dst) {
		/*
		 * Due to hardware bug,
		 * src1 mmu also should be configured when using alpha blending.
		 */
		rga_cmd_set_src1_addr(rga, dst);
		rga_cmd_set_dst_addr(rga, dst);
	}
	rga_cmd_set_mode(rga, p);

	rga_cmd_set_src_info(rga, p, src_off);
	rga_cmd_set_dst_info(rga, p, dst_off);
	rga_cmd_set_trans_info(rga, p);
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
bool rga_hw_soft_reset(struct rockchip_rga *rga)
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
 * A soft reset that does not complete leaves the block still running whatever
 * it was on, so the chain is not started over it: its jobs stay unstarted, and
 * the core's watchdog ends them through rga_be_reset(), which goes on to the CRU
 * lines and marks the engine dead if they fail too.
 */
void rga_hw_kick_chain(struct rockchip_rga *rga, unsigned int n)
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
unsigned int rga_hw_chain_progress(struct rockchip_rga *rga)
{
	return FIELD_GET(RGA_STATUS1_SW_CMD_CUR_NUM, rga_read(rga, RGA_STATUS1));
}
