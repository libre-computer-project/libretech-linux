// SPDX-License-Identifier: GPL-2.0
/*
 * ARM Mali-C55 ISP Driver - Configuration parameters output device
 *
 * Copyright (C) 2025 Ideas on Board Oy
 */
#include <linux/bitfield.h>
#include <linux/media/arm/mali-c55-config.h>
#include <linux/pm_runtime.h>

#include <media/media-entity.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-dma-contig.h>

#include "mali-c55-common.h"
#include "mali-c55-registers.h"

/**
 * union mali_c55_params_block - Generalisation of a parameter block
 *
 * This union allows the driver to treat a block as a generic pointer to this
 * union and safely access the header and block-specific struct without having
 * to resort to casting. The header member is accessed first, and the type field
 * checked which allows the driver to determine which of the other members
 * should be used. The data member at the end allows a pointer to an address
 * within the data member of :c:type:`mali_c55_params_buffer` to initialise a
 * union variable.
 *
 * @header:		Pointer to the shared header struct embedded as the
 *			first member of all the possible other members (except
 *			@data). This member would be accessed first and the type
 *			field checked to determine which of the other members
 *			should be accessed.
 * @sensor_offs:	For header->type == MALI_C55_PARAM_BLOCK_SENSOR_OFFS
 * @aexp_hist:		For header->type == MALI_C55_PARAM_BLOCK_AEXP_HIST and
 *			header->type == MALI_C55_PARAM_BLOCK_AEXP_IHIST
 * @aexp_weights:	For header->type == MALI_C55_PARAM_BLOCK_AEXP_HIST_WEIGHTS
 *			and header->type =  MALI_C55_PARAM_BLOCK_AEXP_IHIST_WEIGHTS
 * @digital_gain:	For header->type == MALI_C55_PARAM_BLOCK_DIGITAL_GAIN
 * @awb_gains:		For header->type == MALI_C55_PARAM_BLOCK_AWB_GAINS and
 *			header->type = MALI_C55_PARAM_BLOCK_AWB_GAINS_AEXP
 * @awb_config:		For header->type == MALI_C55_PARAM_BLOCK_AWB_CONFIG
 * @shading_config:	For header->type == MALI_C55_PARAM_MESH_SHADING_CONFIG
 * @shading_selection:	For header->type == MALI_C55_PARAM_MESH_SHADING_SELECTION
 * @ccm:		For header->type == MALI_C55_PARAM_BLOCK_CCM
 * @gamma:		For header->type == MALI_C55_PARAM_BLOCK_GAMMA_FR and
 *			header->type = MALI_C55_PARAM_BLOCK_GAMMA_DS
 * @raw_fe:		For header->type == MALI_C55_PARAM_BLOCK_RAW_FRONTEND
 * @sinter:		For header->type == MALI_C55_PARAM_BLOCK_SINTER
 * @demosaic_np:	For header->type == MALI_C55_PARAM_BLOCK_DEMOSAIC_NP
 * @iridix:		For header->type == MALI_C55_PARAM_BLOCK_IRIDIX
 * @cnr:		For header->type == MALI_C55_PARAM_BLOCK_CNR
 * @nonequ_gamma:	For header->type == MALI_C55_PARAM_BLOCK_NONEQU_GAMMA
 * @pf:		For header->type == MALI_C55_PARAM_BLOCK_PF_CORRECTION
 * @ca:		For header->type == MALI_C55_PARAM_BLOCK_CA_CORRECTION
 * @lut3d:		For header->type == MALI_C55_PARAM_BLOCK_LUT3D
 * @sharpen:		For header->type == MALI_C55_PARAM_BLOCK_FR_SHARPEN
 * @temper:		For header->type == MALI_C55_PARAM_BLOCK_TEMPER
 * @radial:		For header->type == MALI_C55_PARAM_BLOCK_RADIAL_SHADING
 * @static_dp:		For header->type == MALI_C55_PARAM_BLOCK_STATIC_DEFECT_PIXELS
 * @companding:	For header->type == MALI_C55_PARAM_BLOCK_COMPANDING
 * @demosaic:	For header->type == MALI_C55_PARAM_BLOCK_DEMOSAIC
 * @data:		Allows easy initialisation of a union variable with a
 *			pointer into a __u8 array.
 */
union mali_c55_params_block {
	const struct v4l2_isp_params_block_header *header;
	const struct mali_c55_params_sensor_off_preshading *sensor_offs;
	const struct mali_c55_params_aexp_hist *aexp_hist;
	const struct mali_c55_params_aexp_weights *aexp_weights;
	const struct mali_c55_params_digital_gain *digital_gain;
	const struct mali_c55_params_awb_gains *awb_gains;
	const struct mali_c55_params_awb_config *awb_config;
	const struct mali_c55_params_mesh_shading_config *shading_config;
	const struct mali_c55_params_mesh_shading_selection *shading_selection;
	const struct mali_c55_params_ccm *ccm;
	const struct mali_c55_params_gamma *gamma;
	const struct mali_c55_params_raw_frontend *raw_fe;
	const struct mali_c55_params_sinter *sinter;
	const struct mali_c55_params_demosaic_np *demosaic_np;
	const struct mali_c55_params_iridix *iridix;
	const struct mali_c55_params_cnr *cnr;
	const struct mali_c55_params_nonequ_gamma *nonequ_gamma;
	const struct mali_c55_params_pf_correction *pf;
	const struct mali_c55_params_ca_correction *ca;
	const struct mali_c55_params_lut3d *lut3d;
	const struct mali_c55_params_sharpen *sharpen;
	const struct mali_c55_params_temper *temper;
	const struct mali_c55_params_radial_shading *radial;
	const struct mali_c55_params_static_defect_pixels *static_dp;
	const struct mali_c55_params_companding *companding;
	const struct mali_c55_params_demosaic *demosaic;
	const __u8 *data;
};

typedef void (*mali_c55_params_handler)(struct mali_c55 *mali_c55,
					union mali_c55_params_block block);

#define to_mali_c55_params_buf(vbuf) \
	container_of(vbuf, struct mali_c55_params_buf, vb)

/*
 * Zero the per-channel sensor offsets and the digital gain block's global
 * offset. The sensor offset bypass (BYPASS_3) does not cover the global
 * offset, so it must be cleared for a bypassed block to mean no offset.
 */
static void mali_c55_params_sensor_offs_zero(struct mali_c55 *mali_c55)
{
	u32 base = mali_c55->hw->sensor_offs_base ?:
		   MALI_C55_REG_SENSOR_OFF_PRE_SHA_00;
	unsigned int i;

	for (i = 0; i < 4; i++)
		mali_c55_ctx_write(mali_c55, base + i * 4, 0);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_DIGITAL_GAIN_OFFSET,
				 MALI_C55_DIGITAL_GAIN_OFFSET_MASK, 0);
}

static void mali_c55_params_sensor_offs(struct mali_c55 *mali_c55,
					union mali_c55_params_block block)
{
	const struct mali_c55_params_sensor_off_preshading *p;
	__u32 global_offset;
	u32 base;

	p = block.sensor_offs;

	/* Disabled, or all offsets zero: bypass the block with no offset */
	if ((block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) ||
	    !(p->chan00 || p->chan01 || p->chan10 || p->chan11)) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_3,
			MALI_C55_REG_BYPASS_3_SENSOR_OFFSET_PRE_SH,
			MALI_C55_REG_BYPASS_3_SENSOR_OFFSET_PRE_SH);
		mali_c55_params_sensor_offs_zero(mali_c55);
		return;
	}

	/* 00, 01, 10, 11 at consecutive registers from the ISP's own base */
	base = mali_c55->hw->sensor_offs_base ?: MALI_C55_REG_SENSOR_OFF_PRE_SHA_00;
	mali_c55_ctx_write(mali_c55, base,
			   p->chan00 & MALI_C55_SENSOR_OFF_PRE_SHA_MASK);
	mali_c55_ctx_write(mali_c55, base + 4,
			   p->chan01 & MALI_C55_SENSOR_OFF_PRE_SHA_MASK);
	mali_c55_ctx_write(mali_c55, base + 8,
			   p->chan10 & MALI_C55_SENSOR_OFF_PRE_SHA_MASK);
	mali_c55_ctx_write(mali_c55, base + 12,
			   p->chan11 & MALI_C55_SENSOR_OFF_PRE_SHA_MASK);

	/*
	 * The average offset is applied as a global offset for the digital
	 * gain block
	 */
	global_offset = (p->chan00 + p->chan01 + p->chan10 + p->chan11) >> 2;
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_DIGITAL_GAIN_OFFSET,
				 MALI_C55_DIGITAL_GAIN_OFFSET_MASK,
				 global_offset);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_3,
				 MALI_C55_REG_BYPASS_3_SENSOR_OFFSET_PRE_SH,
				 0x00);
}

static void mali_c55_params_aexp_hist(struct mali_c55 *mali_c55,
				      union mali_c55_params_block block)
{
	const struct mali_c55_params_aexp_hist *params;
	u32 disable_mask;
	u32 disable_val;
	u32 base;

	if (block.header->type == MALI_C55_PARAM_BLOCK_AEXP_HIST) {
		disable_mask = MALI_C55_AEXP_HIST_DISABLE_MASK;
		disable_val = MALI_C55_AEXP_HIST_DISABLE;
		base = MALI_C55_REG_AEXP_HIST_BASE;
	} else {
		disable_mask = MALI_C55_AEXP_IHIST_DISABLE_MASK;
		disable_val = MALI_C55_AEXP_IHIST_DISABLE;
		base = MALI_C55_REG_AEXP_IHIST_BASE;
	}

	params = block.aexp_hist;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
					 disable_mask, disable_val);
		return;
	}

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
				 disable_mask, false);

	mali_c55_ctx_update_bits(mali_c55, base + MALI_C55_AEXP_HIST_SKIP_OFFSET,
				 MALI_C55_AEXP_HIST_SKIP_X_MASK, params->skip_x);
	mali_c55_ctx_update_bits(mali_c55, base + MALI_C55_AEXP_HIST_SKIP_OFFSET,
				 MALI_C55_AEXP_HIST_OFFSET_X_MASK,
				 MALI_C55_AEXP_HIST_OFFSET_X(params->offset_x));
	mali_c55_ctx_update_bits(mali_c55, base + MALI_C55_AEXP_HIST_SKIP_OFFSET,
				 MALI_C55_AEXP_HIST_SKIP_Y_MASK,
				 MALI_C55_AEXP_HIST_SKIP_Y(params->skip_y));
	mali_c55_ctx_update_bits(mali_c55, base + MALI_C55_AEXP_HIST_SKIP_OFFSET,
				 MALI_C55_AEXP_HIST_OFFSET_Y_MASK,
				 MALI_C55_AEXP_HIST_OFFSET_Y(params->offset_y));

	mali_c55_ctx_update_bits(mali_c55, base + MALI_C55_AEXP_HIST_SCALE_OFFSET,
				 MALI_C55_AEXP_HIST_SCALE_BOTTOM_MASK,
				 params->scale_bottom);
	mali_c55_ctx_update_bits(mali_c55, base + MALI_C55_AEXP_HIST_SCALE_OFFSET,
				 MALI_C55_AEXP_HIST_SCALE_TOP_MASK,
				 MALI_C55_AEXP_HIST_SCALE_TOP(params->scale_top));

	mali_c55_ctx_update_bits(mali_c55, base + MALI_C55_AEXP_HIST_PLANE_MODE_OFFSET,
				 MALI_C55_AEXP_HIST_PLANE_MODE_MASK,
				 params->plane_mode);

	if (block.header->type == MALI_C55_PARAM_BLOCK_AEXP_HIST)
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
					 MALI_C55_AEXP_HIST_SWITCH_MASK,
					 MALI_C55_AEXP_HIST_SWITCH(params->tap_point));
}

static void
mali_c55_params_aexp_hist_weights(struct mali_c55 *mali_c55,
				  union mali_c55_params_block block)
{
	const struct mali_c55_params_aexp_weights *params;
	u32 base, val, addr;

	params = block.aexp_weights;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
		return;

	base = block.header->type == MALI_C55_PARAM_BLOCK_AEXP_HIST_WEIGHTS ?
				      MALI_C55_REG_AEXP_HIST_BASE :
				      MALI_C55_REG_AEXP_IHIST_BASE;

	mali_c55_ctx_update_bits(mali_c55,
				 base + MALI_C55_AEXP_HIST_NODES_USED_OFFSET,
				 MALI_C55_AEXP_HIST_NODES_USED_HORIZ_MASK,
				 params->nodes_used_horiz);
	mali_c55_ctx_update_bits(mali_c55,
				 base + MALI_C55_AEXP_HIST_NODES_USED_OFFSET,
				 MALI_C55_AEXP_HIST_NODES_USED_VERT_MASK,
				 MALI_C55_AEXP_HIST_NODES_USED_VERT(params->nodes_used_vert));

	/*
	 * The zone weights array is a 225-element array of u8 values, but that
	 * is a bit annoying to handle given the ISP expects 32-bit writes. We
	 * just reinterpret it as 56-element array of 32-bit values for the
	 * purposes of this transaction. The last register is handled separately
	 * to stop static analysers worrying about buffer overflow. The 3 bytes
	 * of additional space at the end of the write is just padding for the
	 * array of weights in the ISP memory space anyway, so there's no risk
	 * of overwriting other registers.
	 */
	for (unsigned int i = 0; i < 56; i++) {
		val = ((u32 *)params->zone_weights)[i]
			    & MALI_C55_AEXP_HIST_ZONE_WEIGHT_MASK;
		addr = base + MALI_C55_AEXP_HIST_ZONE_WEIGHTS_OFFSET + (4 * i);

		mali_c55_ctx_write(mali_c55, addr, val);
	}

	val = params->zone_weights[MALI_C55_MAX_ZONES - 1];
	addr = base + MALI_C55_AEXP_HIST_ZONE_WEIGHTS_OFFSET + (4 * 56);
	mali_c55_ctx_write(mali_c55, addr, val & MALI_C55_AEXP_HIST_ZONE_WEIGHT_MASK);
}

static void mali_c55_params_digital_gain(struct mali_c55 *mali_c55,
					 union mali_c55_params_block block)
{
	const struct mali_c55_params_digital_gain *dgain;
	u32 gain;

	dgain = block.digital_gain;

	/*
	 * If the block is flagged as disabled we write a gain of 1.0, which in
	 * Q5.8 format is 256.
	 */
	gain = block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE ?
	       256 : dgain->gain;

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_DIGITAL_GAIN,
				 MALI_C55_DIGITAL_GAIN_MASK,
				 gain);
}

static void mali_c55_params_awb_gains(struct mali_c55 *mali_c55,
				      union mali_c55_params_block block)
{
	const struct mali_c55_params_awb_gains *gains;
	u32 gain00, gain01, gain10, gain11;

	gains = block.awb_gains;

	/*
	 * There are two places AWB gains can be set in the ISP; one affects the
	 * image output data and the other affects the statistics for the
	 * AEXP-0 tap point.
	 */
	u32 addr1 = block.header->type == MALI_C55_PARAM_BLOCK_AWB_GAINS ?
					   MALI_C55_REG_AWB_GAINS1 :
					   MALI_C55_REG_AWB_GAINS1_AEXP;
	u32 addr2 = block.header->type == MALI_C55_PARAM_BLOCK_AWB_GAINS ?
					   MALI_C55_REG_AWB_GAINS2 :
					   MALI_C55_REG_AWB_GAINS2_AEXP;

	/* If the block is flagged disabled, set all of the gains to 1.0 */
	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		gain00 = 256;
		gain01 = 256;
		gain10 = 256;
		gain11 = 256;
	} else {
		gain00 = gains->gain00;
		gain01 = gains->gain01;
		gain10 = gains->gain10;
		gain11 = gains->gain11;
	}

	mali_c55_ctx_update_bits(mali_c55, addr1, MALI_C55_AWB_GAIN00_MASK,
				 gain00);
	mali_c55_ctx_update_bits(mali_c55, addr1, MALI_C55_AWB_GAIN01_MASK,
				 MALI_C55_AWB_GAIN01(gain01));
	mali_c55_ctx_update_bits(mali_c55, addr2, MALI_C55_AWB_GAIN10_MASK,
				 gain10);
	mali_c55_ctx_update_bits(mali_c55, addr2, MALI_C55_AWB_GAIN11_MASK,
				 MALI_C55_AWB_GAIN11(gain11));
}

static void mali_c55_params_awb_config(struct mali_c55 *mali_c55,
				       union mali_c55_params_block block)
{
	const struct mali_c55_params_awb_config *params;

	params = block.awb_config;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
					 MALI_C55_AWB_DISABLE_MASK,
					 MALI_C55_AWB_DISABLE_MASK);
		return;
	}

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
				 MALI_C55_AWB_DISABLE_MASK, false);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_STATS_MODE,
				 MALI_C55_AWB_STATS_MODE_MASK, params->stats_mode);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_WHITE_LEVEL,
				 MALI_C55_AWB_WHITE_LEVEL_MASK, params->white_level);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_BLACK_LEVEL,
				 MALI_C55_AWB_BLACK_LEVEL_MASK, params->black_level);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_CR_MAX,
				 MALI_C55_AWB_CR_MAX_MASK, params->cr_max);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_CR_MIN,
				 MALI_C55_AWB_CR_MIN_MASK, params->cr_min);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_CB_MAX,
				 MALI_C55_AWB_CB_MAX_MASK, params->cb_max);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_CB_MIN,
				 MALI_C55_AWB_CB_MIN_MASK, params->cb_min);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_NODES_USED,
				 MALI_C55_AWB_NODES_USED_HORIZ_MASK,
				 params->nodes_used_horiz);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_NODES_USED,
				 MALI_C55_AWB_NODES_USED_VERT_MASK,
				 MALI_C55_AWB_NODES_USED_VERT(params->nodes_used_vert));

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_CR_HIGH,
				 MALI_C55_AWB_CR_HIGH_MASK, params->cr_high);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_CR_LOW,
				 MALI_C55_AWB_CR_LOW_MASK, params->cr_low);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_CB_HIGH,
				 MALI_C55_AWB_CB_HIGH_MASK, params->cb_high);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_CB_LOW,
				 MALI_C55_AWB_CB_LOW_MASK, params->cb_low);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
				 MALI_C55_AWB_SWITCH_MASK,
				 MALI_C55_AWB_SWITCH(params->tap_point));
}

static void mali_c55_params_lsc_config(struct mali_c55 *mali_c55,
				       union mali_c55_params_block block)
{
	const struct mali_c55_params_mesh_shading_config *params;
	unsigned int i;
	u32 addr;

	params = block.shading_config;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
					 MALI_C55_MESH_SHADING_ENABLE_MASK,
					 false);
		return;
	}

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_ENABLE_MASK, true);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_MESH_SHOW_MASK,
				 MALI_C55_MESH_SHADING_MESH_SHOW(params->mesh_show));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_SCALE_MASK,
				 MALI_C55_MESH_SHADING_SCALE(params->mesh_scale));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_PAGE_R_MASK,
				 MALI_C55_MESH_SHADING_PAGE_R(params->mesh_page_r));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_PAGE_G_MASK,
				 MALI_C55_MESH_SHADING_PAGE_G(params->mesh_page_g));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_PAGE_B_MASK,
				 MALI_C55_MESH_SHADING_PAGE_B(params->mesh_page_b));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_MESH_WIDTH_MASK,
				 MALI_C55_MESH_SHADING_MESH_WIDTH(params->mesh_width));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_MESH_HEIGHT_MASK,
				 MALI_C55_MESH_SHADING_MESH_HEIGHT(params->mesh_height));

	for (i = 0; i < MALI_C55_NUM_MESH_SHADING_ELEMENTS; i++) {
		addr = MALI_C55_REG_MESH_SHADING_TABLES + (i * 4);
		mali_c55_ctx_write(mali_c55, addr, params->mesh[i]);
	}
}

static void mali_c55_params_lsc_selection(struct mali_c55 *mali_c55,
					  union mali_c55_params_block block)
{
	const struct mali_c55_params_mesh_shading_selection *params;

	params = block.shading_selection;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
		return;

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_ALPHA_BANK,
				 MALI_C55_MESH_SHADING_ALPHA_BANK_R_MASK,
				 params->mesh_alpha_bank_r);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_ALPHA_BANK,
				 MALI_C55_MESH_SHADING_ALPHA_BANK_G_MASK,
				 MALI_C55_MESH_SHADING_ALPHA_BANK_G(params->mesh_alpha_bank_g));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_ALPHA_BANK,
				 MALI_C55_MESH_SHADING_ALPHA_BANK_B_MASK,
				 MALI_C55_MESH_SHADING_ALPHA_BANK_B(params->mesh_alpha_bank_b));

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_ALPHA,
				 MALI_C55_MESH_SHADING_ALPHA_R_MASK,
				 params->mesh_alpha_r);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_ALPHA,
				 MALI_C55_MESH_SHADING_ALPHA_G_MASK,
				 MALI_C55_MESH_SHADING_ALPHA_G(params->mesh_alpha_g));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_ALPHA,
				 MALI_C55_MESH_SHADING_ALPHA_B_MASK,
				 MALI_C55_MESH_SHADING_ALPHA_B(params->mesh_alpha_b));

	mali_c55_ctx_update_bits(mali_c55,
				 MALI_C55_REG_MESH_SHADING_MESH_STRENGTH,
				 MALI_c55_MESH_STRENGTH_MASK,
				 params->mesh_strength);
}

static void mali_c55_params_ccm(struct mali_c55 *mali_c55,
				union mali_c55_params_block block)
{
	const struct mali_c55_params_ccm *params = block.ccm;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_write(mali_c55, MALI_C55_REG_CCM_ENABLE, 0);
		return;
	}

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_R_R,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[0][0]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_R_G,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[0][1]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_R_B,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[0][2]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_G_R,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[1][0]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_G_G,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[1][1]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_G_B,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[1][2]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_B_R,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[2][0]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_B_G,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[2][1]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_COEF_B_B,
				 MALI_C55_CCM_COEF_MASK, params->coeffs[2][2]);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_ANTIFOG_GAIN_R,
				 MALI_C55_CCM_ANTIFOG_GAIN_MASK, params->gains[0]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_ANTIFOG_GAIN_G,
				 MALI_C55_CCM_ANTIFOG_GAIN_MASK, params->gains[1]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_ANTIFOG_GAIN_B,
				 MALI_C55_CCM_ANTIFOG_GAIN_MASK, params->gains[2]);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_ANTIFOG_OFFSET_R,
				 MALI_C55_CCM_ANTIFOG_OFFSET_MASK, params->offs[0]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_ANTIFOG_OFFSET_G,
				 MALI_C55_CCM_ANTIFOG_OFFSET_MASK, params->offs[1]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_CCM_ANTIFOG_OFFSET_B,
				 MALI_C55_CCM_ANTIFOG_OFFSET_MASK, params->offs[2]);

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CCM_ENABLE, 1);
}

static void mali_c55_params_gamma(struct mali_c55 *mali_c55,
				  union mali_c55_params_block block,
				  __u32 offset, __u32 lut_base)
{
	const struct mali_c55_params_gamma *params = block.gamma;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55,
					 MALI_C55_REG_GAMMA_RGB_ENABLE + offset,
					 MALI_C55_GAMMA_ENABLE_MASK, 0x00);
		return;
	}

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_GAMMA_GAINS_RG + offset,
				 MALI_C55_GAMMA_GAIN_R_MASK, params->gains[0]);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_GAMMA_GAINS_RG + offset,
				 MALI_C55_GAMMA_GAIN_G_MASK,
				 MALI_C55_GAMMA_GAIN_G(params->gains[1]));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_GAMMA_GAINS_B + offset,
				 MALI_C55_GAMMA_GAIN_B_MASK, params->gains[2]);
	mali_c55_ctx_update_bits(mali_c55,
				 MALI_C55_REG_GAMMA_OFFSETS_RG + offset,
				 MALI_C55_GAMMA_OFFSET_R_MASK,
				 params->offs[0]);
	mali_c55_ctx_update_bits(mali_c55,
				 MALI_C55_REG_GAMMA_OFFSETS_RG + offset,
				 MALI_C55_GAMMA_OFFSET_G_MASK,
				 MALI_C55_GAMMA_OFFSET_G(params->offs[1]));
	mali_c55_ctx_update_bits(mali_c55,
				 MALI_C55_REG_GAMMA_OFFSETS_B + offset,
				 MALI_C55_GAMMA_OFFSET_B_MASK,
				 params->offs[2]);

	for (unsigned int i = 0; i < MALI_C55_NUM_GAMMA_LUT_ELEMENTS; i++) {
		__u32 addr = lut_base + (i * 4);

		mali_c55_ctx_write(mali_c55, addr, params->lut[i]);
	}

	mali_c55_ctx_update_bits(mali_c55,
				 MALI_C55_REG_GAMMA_RGB_ENABLE + offset,
				 MALI_C55_GAMMA_ENABLE_MASK, 0x1);
}

static void mali_c55_params_gamma_fr(struct mali_c55 *mali_c55,
				     union mali_c55_params_block block)
{
	return mali_c55_params_gamma(mali_c55, block,
				     MALI_C55_CAP_DEV_FR_REG_OFFSET,
				     MALI_C55_REG_FR_GAMMA_RGB_MEM);
}

static void mali_c55_params_gamma_ds(struct mali_c55 *mali_c55,
				     union mali_c55_params_block block)
{
	/* We cannot apply parameters to DS if it is not fitted. */
	if (!(mali_c55->capabilities & MALI_C55_GPS_DS_PIPE_FITTED))
		return;

	return mali_c55_params_gamma(mali_c55, block,
				     MALI_C55_CAP_DEV_DS_REG_OFFSET,
				     MALI_C55_REG_DS_GAMMA_RGB_MEM);
}

static void mali_c55_params_raw_frontend(struct mali_c55 *mali_c55,
					 union mali_c55_params_block block)
{
	const struct mali_c55_params_raw_frontend *p = block.raw_fe;
	u32 enable = 0;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_1,
					 MALI_C55_REG_BYPASS_1_RAW_FE,
					 MALI_C55_REG_BYPASS_1_RAW_FE);
		return;
	}

	if (p->ge_enable)
		enable |= MALI_C55_RAW_FE_GE_ENABLE;
	if (p->dp_enable)
		enable |= MALI_C55_RAW_FE_DP_ENABLE;
	if (p->show_dynamic_dp)
		enable |= MALI_C55_RAW_FE_SHOW_DYNAMIC_DP;
	if (p->dark_disable)
		enable |= MALI_C55_RAW_FE_DARK_DISABLE;
	if (p->bright_disable)
		enable |= MALI_C55_RAW_FE_BRIGHT_DISABLE;
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_RAW_FE_ENABLE,
				 MALI_C55_RAW_FE_ENABLE_MASK, enable);

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_RAW_FE_DP,
		FIELD_PREP(MALI_C55_RAW_FE_DP_SLOPE_MASK, p->dp_slope) |
		FIELD_PREP(MALI_C55_RAW_FE_DP_THRESHOLD_MASK, p->dp_threshold));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_RAW_FE_HP,
		FIELD_PREP(MALI_C55_RAW_FE_HPDEV_THRESHOLD_MASK, p->hpdev_threshold) |
		FIELD_PREP(MALI_C55_RAW_FE_HP_BLEND_MASK, p->hp_blend));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_RAW_FE_GE,
		FIELD_PREP(MALI_C55_RAW_FE_GE_STRENGTH_MASK, p->ge_strength) |
		FIELD_PREP(MALI_C55_RAW_FE_GE_THRESHOLD_MASK, p->ge_threshold));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_RAW_FE_GE_SLOPE,
		FIELD_PREP(MALI_C55_RAW_FE_GE_SLOPE_MASK, p->ge_slope) |
		FIELD_PREP(MALI_C55_RAW_FE_GE_SENS_MASK, p->ge_sens));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_RAW_FE_LINE,
		FIELD_PREP(MALI_C55_RAW_FE_LINE_THRESH_MASK, p->line_thresh) |
		FIELD_PREP(MALI_C55_RAW_FE_SIGMA_IN_MASK, p->sigma_in));

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_1,
				 MALI_C55_REG_BYPASS_1_RAW_FE, 0x00);
}

/* A 128-entry noise profile LUT, packed four bytes to a word, low byte first */
static void mali_c55_params_np_lut(struct mali_c55 *mali_c55, u32 reg,
				   const __u8 *lut)
{
	unsigned int i;

	for (i = 0; i < MALI_C55_NUM_NP_LUT_ELEMENTS; i += 4)
		mali_c55_ctx_write(mali_c55, reg + i,
				   lut[i] | lut[i + 1] << 8 |
				   lut[i + 2] << 16 | lut[i + 3] << 24);
}

/* Four bytes of a block, for filters 0, 1, 2 and 4, low byte first */
static u32 mali_c55_params_bytes(const __u8 b[4])
{
	return b[0] | b[1] << 8 | b[2] << 16 | b[3] << 24;
}

static void mali_c55_params_sinter(struct mali_c55 *mali_c55,
				   union mali_c55_params_block block)
{
	const struct mali_c55_params_sinter *p = block.sinter;
	u32 np = 0;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_SINTER_CONFIG,
					 MALI_C55_SINTER_ENABLE_MASK, 0);
		return;
	}

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_SINTER_CONFIG2,
		MALI_C55_SINTER_INT_CONFIG_MASK | MALI_C55_SINTER_NLM_EN_MASK |
		MALI_C55_SINTER_NONLINEAR_WKGEN_MASK,
		FIELD_PREP(MALI_C55_SINTER_INT_CONFIG_MASK, p->int_config) |
		(p->nlm_en ? MALI_C55_SINTER_NLM_EN_MASK : 0) |
		(p->nonlinear_wkgen ? MALI_C55_SINTER_NONLINEAR_WKGEN_MASK : 0));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_SAD_FILT_THRESH,
			   p->sad_filt_thresh);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_THRESH_H,
			   mali_c55_params_bytes(p->thresh_h));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_THRESH_V,
			   mali_c55_params_bytes(p->thresh_v));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_STRENGTH,
			   mali_c55_params_bytes(p->strength));

	if (p->np_use_lut)
		np |= MALI_C55_SINTER_NP_USE_LUT;
	if (p->np_use_exp_mask)
		np |= MALI_C55_SINTER_NP_USE_EXP_MASK;
	if (p->np_black_reflect)
		np |= MALI_C55_SINTER_NP_BLACK_REFLECT;
	np |= FIELD_PREP(MALI_C55_SINTER_NP_GLOBAL_OFFSET_MASK,
			 p->np_global_offset);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_NP_CONFIG, np);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_NP_BLACK_LEVEL,
			   p->np_black_level);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_NP_THRESH1,
			   p->np_thresh[0]);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_NP_THRESH2,
			   p->np_thresh[1]);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_NP_THRESH3,
			   p->np_thresh[2]);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SINTER_NP_NOISE_LEVEL,
			   mali_c55_params_bytes(p->np_noise_level));
	mali_c55_params_np_lut(mali_c55, MALI_C55_REG_SINTER_NP_LUT, p->np_lut);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_SINTER_CONFIG,
		MALI_C55_SINTER_CONFIG_MASK,
		FIELD_PREP(MALI_C55_SINTER_VIEW_FILTER_MASK, p->view_filter) |
		FIELD_PREP(MALI_C55_SINTER_SCALE_MODE_MASK, p->scale_mode) |
		MALI_C55_SINTER_ENABLE_MASK |
		(p->filter_select ? MALI_C55_SINTER_FILTER_SELECT_MASK : 0) |
		(p->int_select ? MALI_C55_SINTER_INT_SELECT_MASK : 0));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_2,
				 MALI_C55_REG_BYPASS_2_SINTER, 0x00);
}

static void mali_c55_params_demosaic_np(struct mali_c55 *mali_c55,
					union mali_c55_params_block block)
{
	const struct mali_c55_params_demosaic_np *p = block.demosaic_np;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
		return;

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_DEMOSAIC_SHARP_ALT,
		MALI_C55_DEMOSAIC_NP_OFFSET_MASK,
		FIELD_PREP(MALI_C55_DEMOSAIC_NP_OFFSET_MASK, p->np_offset));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_DEMOSAIC_NP_OFF,
		FIELD_PREP(MALI_C55_DEMOSAIC_NP_OFF_MASK, p->np_off) |
		(p->np_off_reflect ? MALI_C55_DEMOSAIC_NP_OFF_REFLECT : 0));
	mali_c55_params_np_lut(mali_c55, MALI_C55_REG_DEMOSAIC_NP_LUT,
			       p->np_lut);
}

static void mali_c55_params_iridix(struct mali_c55 *mali_c55,
				   union mali_c55_params_block block)
{
	const struct mali_c55_params_iridix *p = block.iridix;
	const u32 bypass = MALI_C55_REG_BYPASS_3_IRIDIX |
			   MALI_C55_REG_BYPASS_3_IRIDIX_GAIN;
	unsigned int i;
	u32 cfg = MALI_C55_IRIDIX_ENABLE;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_3,
					 bypass, bypass);
		return;
	}

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_GAIN,
			   FIELD_PREP(MALI_C55_IRIDIX_GAIN_MASK, p->iridix_gain));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_GAIN_OFFSET,
		p->iridix_gain_offset & MALI_C55_IRIDIX_LEVEL_MASK);

	if (p->max_alg_type)
		cfg |= MALI_C55_IRIDIX_MAX_ALG_TYPE;
	if (p->black_level_amp0)
		cfg |= MALI_C55_IRIDIX_BLACK_LEVEL_AMP0;
	if (p->postgamma_pos)
		cfg |= MALI_C55_IRIDIX_POSTGAMMA_POS;
	if (p->collect_ovl)
		cfg |= MALI_C55_IRIDIX_COLLECT_OVL;
	if (p->collect_rnd)
		cfg |= MALI_C55_IRIDIX_COLLECT_RND;
	if (p->stat_norm)
		cfg |= MALI_C55_IRIDIX_STAT_NORM;
	cfg |= FIELD_PREP(MALI_C55_IRIDIX_STAT_MULT_MASK, p->stat_mult);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_CONFIG, cfg);

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_VARIANCE,
		FIELD_PREP(MALI_C55_IRIDIX_VARIANCE_SPACE_MASK, p->variance_space) |
		FIELD_PREP(MALI_C55_IRIDIX_VARIANCE_INTENSITY_MASK,
			   p->variance_intensity) |
		FIELD_PREP(MALI_C55_IRIDIX_SLOPE_MAX_MASK, p->slope_max) |
		FIELD_PREP(MALI_C55_IRIDIX_SLOPE_MIN_MASK, p->slope_min));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_BLACK_LEVEL,
			   p->black_level & MALI_C55_IRIDIX_LEVEL_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_WHITE_LEVEL,
			   p->white_level & MALI_C55_IRIDIX_LEVEL_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_COLLECTION_CORRECTION,
			   p->collection_correction &
			   MALI_C55_IRIDIX_COLLECTION_CORRECTION_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_PERCEPT,
		FIELD_PREP(MALI_C55_IRIDIX_FWD_PERCEPT_MASK,
			   p->fwd_percept_control) |
		FIELD_PREP(MALI_C55_IRIDIX_REV_PERCEPT_MASK,
			   p->rev_percept_control) |
		FIELD_PREP(MALI_C55_IRIDIX_STRENGTH_INROI_MASK,
			   p->strength_inroi));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_STRENGTH_OUTROI,
		FIELD_PREP(MALI_C55_IRIDIX_STRENGTH_MASK, p->strength_outroi));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_ROI_HOR,
		FIELD_PREP(MALI_C55_IRIDIX_ROI_START_MASK, p->roi_hor_start) |
		FIELD_PREP(MALI_C55_IRIDIX_ROI_END_MASK, p->roi_hor_end));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_ROI_VER,
		FIELD_PREP(MALI_C55_IRIDIX_ROI_START_MASK, p->roi_ver_start) |
		FIELD_PREP(MALI_C55_IRIDIX_ROI_END_MASK, p->roi_ver_end));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_FILTER,
		(p->filter_mux ? MALI_C55_IRIDIX_FILTER_MUX : 0) |
		FIELD_PREP(MALI_C55_IRIDIX_SVARIANCE_MASK, p->svariance) |
		FIELD_PREP(MALI_C55_IRIDIX_BRIGHT_PR_MASK, p->bright_pr) |
		FIELD_PREP(MALI_C55_IRIDIX_CONTRAST_MASK, p->contrast));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_DARK_ENH, p->dark_enh);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_FWD_ALPHA,
			   p->fwd_alpha & MALI_C55_IRIDIX_ALPHA_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_REV_ALPHA,
			   p->rev_alpha & MALI_C55_IRIDIX_ALPHA_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_CONTEXT_NO,
			   p->context_no & MALI_C55_IRIDIX_CONTEXT_NO_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_WB_OFFSET,
			   p->wb_offset & MALI_C55_IRIDIX_LEVEL_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_GAIN_R_GR,
		FIELD_PREP(MALI_C55_IRIDIX_GAIN_LO_MASK, p->gain_r) |
		FIELD_PREP(MALI_C55_IRIDIX_GAIN_HI_MASK, p->gain_gr));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_GAIN_GB_B,
		FIELD_PREP(MALI_C55_IRIDIX_GAIN_LO_MASK, p->gain_gb) |
		FIELD_PREP(MALI_C55_IRIDIX_GAIN_HI_MASK, p->gain_b));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_IRIDIX_GTM_SELECT,
			   p->gtm_select ? 1 : 0);

	for (i = 0; i < MALI_C55_NUM_IRIDIX_ASYMMETRY_ELEMENTS; i++)
		mali_c55_ctx_write(mali_c55,
				   MALI_C55_REG_IRIDIX_ASYMMETRY_LUT + 4 * i,
				   p->asymmetry[i]);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_3, bypass, 0x00);
}

static void mali_c55_params_cnr_segment(struct mali_c55 *mali_c55, u32 reg,
					const struct mali_c55_cnr_segment *s)
{
	mali_c55_ctx_write(mali_c55, reg, s->threshold & MALI_C55_CNR_12BIT_MASK);
	mali_c55_ctx_write(mali_c55, reg + 4, s->offset & MALI_C55_CNR_12BIT_MASK);
	mali_c55_ctx_write(mali_c55, reg + 8, s->slope);
}

static void mali_c55_params_cnr(struct mali_c55 *mali_c55,
				union mali_c55_params_block block)
{
	const struct mali_c55_params_cnr *p = block.cnr;
	unsigned int i;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_4,
					 MALI_C55_REG_BYPASS_4_CNR,
					 MALI_C55_REG_BYPASS_4_CNR);
		return;
	}

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_SQUARE_ROOT_ENABLE,
			   p->square_root_enable ? 1 : 0);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_MODE, p->mode);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_DELTA_FACTOR,
			   p->delta_factor & MALI_C55_CNR_12BIT_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_EFFECTIVE_KERNEL,
		FIELD_PREP(MALI_C55_CNR_EFFECTIVE_KERNEL_MASK,
			   p->effective_kernel));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_U_CENTER,
			   p->u_center & MALI_C55_CNR_12BIT_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_V_CENTER,
			   p->v_center & MALI_C55_CNR_12BIT_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_GLOBAL_OFFSET,
			   p->global_offset & MALI_C55_CNR_12BIT_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_GLOBAL_SLOPE,
			   p->global_slope);

	for (i = 0; i < MALI_C55_CNR_NUM_FIRST_SEGMENTS; i++)
		mali_c55_params_cnr_segment(mali_c55, MALI_C55_REG_CNR_SEGMENTS +
					    i * MALI_C55_CNR_SEGMENT_STRIDE,
					    &p->segments[i]);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_UV_VAR_SCALE,
		FIELD_PREP(MALI_C55_CNR_UV_VAR1_SCALE_MASK, p->uv_var1_scale) |
		FIELD_PREP(MALI_C55_CNR_UV_VAR2_SCALE_MASK, p->uv_var2_scale));
	for (i = MALI_C55_CNR_UV_DELTA1; i < MALI_C55_CNR_NUM_SEGMENTS; i++)
		mali_c55_params_cnr_segment(mali_c55,
			MALI_C55_REG_CNR_DELTA_SEGMENTS +
			(i - MALI_C55_CNR_UV_DELTA1) * MALI_C55_CNR_SEGMENT_STRIDE,
			&p->segments[i]);

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CNR_ENABLE, 1);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_4,
				 MALI_C55_REG_BYPASS_4_CNR, 0x00);
}

static void mali_c55_params_nonequ_gamma(struct mali_c55 *mali_c55,
					 union mali_c55_params_block block)
{
	const struct mali_c55_params_nonequ_gamma *p = block.nonequ_gamma;
	unsigned int i;

	if (!mali_c55->hw->nonequ_gamma_g12b)
		return;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_NONEQU_GAMMA_ENABLE, 0);
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_4,
					 MALI_C55_G12B_BYPASS_4_NONEQU_GAMMA,
					 MALI_C55_G12B_BYPASS_4_NONEQU_GAMMA);
		return;
	}

	for (i = 0; i < MALI_C55_NONEQU_GAMMA_NODES; i++)
		mali_c55_ctx_write(mali_c55,
				   MALI_C55_G12B_REG_NONEQU_GAMMA_LUT + i * 4,
				   p->lut[i] & MALI_C55_G12B_NONEQU_GAMMA_LUT_MASK);

	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_NONEQU_GAMMA_ENABLE, 1);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_4,
				 MALI_C55_G12B_BYPASS_4_NONEQU_GAMMA, 0x00);
}

static void mali_c55_params_pf_correction(struct mali_c55 *mali_c55,
					  union mali_c55_params_block block)
{
	const struct mali_c55_params_pf_correction *p = block.pf;
	unsigned int i;

	if (!mali_c55->hw->pf_correction_g12b)
		return;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_4,
					 MALI_C55_REG_BYPASS_4_PF_CORRECTION,
					 MALI_C55_REG_BYPASS_4_PF_CORRECTION);
		return;
	}

	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_PF_USE_COLOR_CORRECTED_RGB,
			   !!p->use_color_corrected_rgb);
	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_PF_HUE_STRENGTH,
			   p->hue_strength & MALI_C55_G12B_PF_12BIT_MASK);
	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_PF_SAT_LUMA_STRENGTH,
		FIELD_PREP(MALI_C55_G12B_PF_SAT_STRENGTH_MASK, p->sat_strength) |
		FIELD_PREP(MALI_C55_G12B_PF_LUMA_STRENGTH_MASK, p->luma_strength));
	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_PF_PURPLE_STRENGTH,
		FIELD_PREP(MALI_C55_G12B_PF_PURPLE_STRENGTH_MASK, p->purple_strength) |
		FIELD_PREP(MALI_C55_G12B_PF_SATURATION_STRENGTH_MASK,
			   p->saturation_strength));
	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_PF_OFF_CENTER_MULT,
			   p->off_center_mult);
	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_PF_CENTER,
		FIELD_PREP(MALI_C55_G12B_PF_CENTER_X_MASK, p->center_x) |
		FIELD_PREP(MALI_C55_G12B_PF_CENTER_Y_MASK, p->center_y));

	for (i = 0; i < ARRAY_SIZE(p->ccm); i++)
		mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_PF_CCM_COEFF + i * 4,
				   p->ccm[i] & MALI_C55_G12B_PF_CCM_COEFF_MASK);

	for (i = 0; i < MALI_C55_PF_NUM_SEGMENTS; i++) {
		const struct mali_c55_pf_segment *sg = &p->segments[i];
		u32 reg = MALI_C55_G12B_REG_PF_SEGMENTS +
			  i * MALI_C55_G12B_PF_SEGMENT_STRIDE;

		mali_c55_ctx_write(mali_c55, reg,
			FIELD_PREP(MALI_C55_G12B_PF_SLOPE_MASK, sg->slope) |
			FIELD_PREP(MALI_C55_G12B_PF_OFFSET_MASK, sg->offset));
		mali_c55_ctx_write(mali_c55, reg + 4,
			FIELD_PREP(MALI_C55_G12B_PF_THRESH_MASK, sg->threshold));
	}

	for (i = 0; i < MALI_C55_PF_RADIAL_LUT_NODES; i += 4) {
		u32 word = 0;
		unsigned int j;

		for (j = 0; j < 4 && i + j < MALI_C55_PF_RADIAL_LUT_NODES; j++)
			word |= (u32)p->radial_lut[i + j] << (j * 8);
		mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_PF_RADIAL_LUT + i,
				   word);
	}

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_4,
				 MALI_C55_REG_BYPASS_4_PF_CORRECTION, 0x00);
}

static void mali_c55_params_ca_correction(struct mali_c55 *mali_c55,
					  union mali_c55_params_block block)
{
	const struct mali_c55_params_ca_correction *p = block.ca;
	unsigned int i;

	if (!mali_c55->hw->ca_correction_g12b)
		return;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_2,
					 MALI_C55_G12B_BYPASS_2_CA_CORRECTION,
					 MALI_C55_G12B_BYPASS_2_CA_CORRECTION);
		return;
	}

	for (i = 0; i < MALI_C55_CA_FILTER_NODES; i++)
		mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_CA_FILTER_MEM + i * 4,
				   p->filter[i]);
	for (i = 0; i < MALI_C55_CA_MESH_WORDS; i++)
		mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_CA_MESH_MEM + i * 4,
				   p->mesh[i]);

	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_CA_MESH_SIZE,
		FIELD_PREP(MALI_C55_G12B_CA_MESH_WIDTH_MASK, p->mesh_width) |
		FIELD_PREP(MALI_C55_G12B_CA_MESH_HEIGHT_MASK, p->mesh_height));
	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_CA_OFFSETS,
		FIELD_PREP(MALI_C55_G12B_CA_LINE_OFFSET_MASK, p->line_offset) |
		FIELD_PREP(MALI_C55_G12B_CA_PLANE_OFFSET_MASK, p->plane_offset));
	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_CA_MESH_RELOAD, 0);
	mali_c55_ctx_write(mali_c55, MALI_C55_G12B_REG_CA_CONFIG,
		MALI_C55_G12B_CA_ENABLE |
		FIELD_PREP(MALI_C55_G12B_CA_MESH_SCALE_MASK, p->mesh_scale));

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_2,
				 MALI_C55_G12B_BYPASS_2_CA_CORRECTION, 0x00);
}

static void mali_c55_params_lut3d(struct mali_c55 *mali_c55,
				  union mali_c55_params_block block)
{
	const struct mali_c55_params_lut3d *p = block.lut3d;
	unsigned int i;

	if (!mali_c55->hw->lut3d_g12b)
		return;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_4,
					 MALI_C55_G12B_BYPASS_4_3D_LUT,
					 MALI_C55_G12B_BYPASS_4_3D_LUT);
		return;
	}

	/* The table is a memory, not configuration space: write it now */
	for (i = 0; i < MALI_C55_LUT3D_NODES; i++)
		mali_c55_write(mali_c55, MALI_C55_G12B_REG_LUT3D_MEM + i * 4,
			       p->lut[i]);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_4,
				 MALI_C55_G12B_BYPASS_4_3D_LUT, 0x00);
}

static void mali_c55_params_fr_sharpen(struct mali_c55 *mali_c55,
				       union mali_c55_params_block block)
{
	const struct mali_c55_params_sharpen *p = block.sharpen;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_ENABLE, 0);
		return;
	}

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_STRENGTH,
		FIELD_PREP(MALI_C55_FR_SHARPEN_STRENGTH_MASK, p->strength));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_CONTROL,
		FIELD_PREP(MALI_C55_FR_SHARPEN_CONTROL_R_MASK, p->control_r) |
		FIELD_PREP(MALI_C55_FR_SHARPEN_CONTROL_B_MASK, p->control_b) |
		FIELD_PREP(MALI_C55_FR_SHARPEN_ALPHA_UNDERSHOOT_MASK,
			   p->alpha_undershoot));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_LUMA_LOW,
		FIELD_PREP(MALI_C55_FR_SHARPEN_LUMA_THRESH_LOW_MASK,
			   p->luma_thresh_low) |
		FIELD_PREP(MALI_C55_FR_SHARPEN_LUMA_OFFSET_LOW_MASK,
			   p->luma_offset_low));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_LUMA_SLOPE_LOW,
		FIELD_PREP(MALI_C55_FR_SHARPEN_LUMA_SLOPE_LOW_MASK,
			   p->luma_slope_low) |
		FIELD_PREP(MALI_C55_FR_SHARPEN_LUMA_THRESH_HIGH_MASK,
			   p->luma_thresh_high));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_LUMA_HIGH,
		FIELD_PREP(MALI_C55_FR_SHARPEN_LUMA_OFFSET_HIGH_MASK,
			   p->luma_offset_high) |
		FIELD_PREP(MALI_C55_FR_SHARPEN_LUMA_SLOPE_HIGH_MASK,
			   p->luma_slope_high));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_CLIP,
		FIELD_PREP(MALI_C55_FR_SHARPEN_CLIP_STR_MAX_MASK, p->clip_str_max) |
		FIELD_PREP(MALI_C55_FR_SHARPEN_CLIP_STR_MIN_MASK, p->clip_str_min));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_ENABLE, 1);
}

static void mali_c55_params_temper(struct mali_c55 *mali_c55,
				   union mali_c55_params_block block)
{
	const struct mali_c55_params_temper *p = block.temper;
	/* Pairs with the release in __mali_c55_temper_alloc() */
	void *buf = smp_load_acquire(&mali_c55->temper_buf);
	u32 cfg2 = 0, np = 0;

	if ((block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) || !buf) {
		mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_DMA_IO, 0);
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_TEMPER_CONFIG,
					 MALI_C55_TEMPER_ENABLE, 0);
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_2,
					 MALI_C55_REG_BYPASS_2_TEMPER,
					 MALI_C55_REG_BYPASS_2_TEMPER);
		return;
	}

	if (p->frame_delay)
		cfg2 |= MALI_C55_TEMPER_FRAME_DELAY;
	if (p->log_enable)
		cfg2 |= MALI_C55_TEMPER_LOG_ENABLE;
	if (p->mixer_select)
		cfg2 |= MALI_C55_TEMPER_MIXER_SELECT;
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_CONFIG2, cfg2);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_RECURSION,
		FIELD_PREP(MALI_C55_TEMPER_RECURSION_LIMIT_MASK,
			   p->recursion_limit) |
		FIELD_PREP(MALI_C55_TEMPER_DELTA_MASK, p->delta));

	/* The noise profile registers are laid out as sinter's */
	if (p->np_use_lut)
		np |= MALI_C55_SINTER_NP_USE_LUT;
	if (p->np_use_exp_mask)
		np |= MALI_C55_SINTER_NP_USE_EXP_MASK;
	if (p->np_black_reflect)
		np |= MALI_C55_SINTER_NP_BLACK_REFLECT;
	np |= FIELD_PREP(MALI_C55_SINTER_NP_GLOBAL_OFFSET_MASK,
			 p->np_global_offset);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_NP_CONFIG, np);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_NP_BLACK_LEVEL,
			   p->np_black_level);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_NP_THRESH1,
			   p->np_thresh[0]);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_NP_THRESH1 + 4,
			   p->np_thresh[1]);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_NP_THRESH1 + 8,
			   p->np_thresh[2]);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_NP_NOISE_LEVEL,
			   mali_c55_params_bytes(p->np_noise_level));
	mali_c55_params_np_lut(mali_c55, MALI_C55_REG_TEMPER_NP_LUT, p->np_lut);

	/* The frame buffer, the LSB bank's reader and writer (temper2) */
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_DMA_LSB_WRITER,
			   lower_32_bits(mali_c55->temper_dma));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_DMA_LSB_READER,
			   lower_32_bits(mali_c55->temper_dma));
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_DMA_LINE_OFFSET,
			   mali_c55->temper_line);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_DMA_FORMAT,
			   MALI_C55_G12B_TEMPER_DMA_FORMAT_12BIT);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_TEMPER_CONFIG,
				 MALI_C55_TEMPER_TEMPER2_MODE,
				 MALI_C55_TEMPER_TEMPER2_MODE);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_DMA_IO,
			   MALI_C55_G12B_TEMPER_DMA_WRITE_LSB |
			   MALI_C55_G12B_TEMPER_DMA_READ_LSB |
			   MALI_C55_G12B_TEMPER_DMA_DW);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_TEMPER_CONFIG,
				 MALI_C55_TEMPER_ENABLE, MALI_C55_TEMPER_ENABLE);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_2,
				 MALI_C55_REG_BYPASS_2_TEMPER, 0x00);
}

static void mali_c55_params_radial_shading(struct mali_c55 *mali_c55,
					   union mali_c55_params_block block)
{
	const struct mali_c55_params_radial_shading *p = block.radial;
	unsigned int c, i;

	/* The G12B's block: on the C55 these addresses hold the sensor offsets */
	if (!mali_c55->hw->radial_shading_g12b)
		return;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_ctx_write(mali_c55, MALI_C55_REG_RADIAL_SHADING_ENABLE, 0);
		return;
	}

	for (c = 0; c < 4; c++) {
		mali_c55_ctx_write(mali_c55,
			MALI_C55_REG_RADIAL_SHADING_CENTER + 4 * c,
			FIELD_PREP(MALI_C55_RADIAL_SHADING_X_MASK, p->center[c][0]) |
			FIELD_PREP(MALI_C55_RADIAL_SHADING_Y_MASK, p->center[c][1]));
		mali_c55_ctx_write(mali_c55,
			MALI_C55_REG_RADIAL_SHADING_MULT + 4 * c,
			FIELD_PREP(MALI_C55_RADIAL_SHADING_X_MASK, p->mult[c][0]) |
			FIELD_PREP(MALI_C55_RADIAL_SHADING_Y_MASK, p->mult[c][1]));
	}

	for (c = 0; c < 3; c++)
		for (i = 0; i < MALI_C55_NUM_RADIAL_SHADING_ELEMENTS; i++)
			mali_c55_ctx_write(mali_c55,
				MALI_C55_REG_RADIAL_SHADING_MEM +
				4 * (c * MALI_C55_RADIAL_SHADING_BANK_WORDS + i),
				p->lut[c][i]);

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_RADIAL_SHADING_ENABLE, 1);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_3,
				 MALI_C55_G12B_BYPASS_3_RADIAL_SHADING, 0x00);
}

static void mali_c55_params_static_dp(struct mali_c55 *mali_c55,
				      union mali_c55_params_block block)
{
	const struct mali_c55_params_static_defect_pixels *p = block.static_dp;
	unsigned int count, i;

	/* Only the G12B's table layout is known */
	if (!mali_c55->hw->static_dp_g12b)
		return;

	/* A disabled block may be its header alone: read no further into it */
	count = block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE ? 0 :
		min(p->count, MALI_C55_MAX_STATIC_DEFECT_PIXELS);
	if (!count) {
		mali_c55_ctx_write(mali_c55, MALI_C55_REG_STATIC_DP_CONFIG, 0);
		return;
	}

	for (i = 0; i < count; i++)
		mali_c55_ctx_write(mali_c55, MALI_C55_REG_STATIC_DP_MEM + 4 * i,
			FIELD_PREP(MALI_C55_STATIC_DP_X_MASK,
				   p->pixels[i].x + MALI_C55_STATIC_DP_ORIGIN) |
			FIELD_PREP(MALI_C55_STATIC_DP_Y_MASK,
				   p->pixels[i].y + MALI_C55_STATIC_DP_ORIGIN));

	mali_c55_ctx_write(mali_c55, MALI_C55_REG_STATIC_DP_COUNT_IN, count);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_STATIC_DP_POINTER_RESET, 1);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_STATIC_DP_CONFIG,
			   MALI_C55_STATIC_DP_CORRECT |
			   (p->show ? MALI_C55_STATIC_DP_SHOW : 0));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_1,
				 MALI_C55_REG_BYPASS_1_STATIC_DP, 0x00);
}

static void mali_c55_params_companding_bypass(struct mali_c55 *mali_c55,
					      bool bypass)
{
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_1,
				 MALI_C55_REG_BYPASS_1_FE_SQRT,
				 bypass ? MALI_C55_REG_BYPASS_1_FE_SQRT : 0);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_3,
				 MALI_C55_REG_BYPASS_3_SQUARE_BE,
				 bypass ? MALI_C55_REG_BYPASS_3_SQUARE_BE : 0);
}

static void mali_c55_params_companding(struct mali_c55 *mali_c55,
				       union mali_c55_params_block block)
{
	const struct mali_c55_params_companding *p = block.companding;
	u32 linear;

	/* Only the G12B's registers are known */
	if (!mali_c55->hw->companding_g12b)
		return;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		mali_c55_params_companding_bypass(mali_c55, true);
		return;
	}

	linear = p->black_level & MALI_C55_COMPANDING_LINEAR_BLACK_MASK;
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SQRT_BLACK_LEVEL_IN, linear);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SQRT_BLACK_LEVEL_OUT,
			   p->black_level_out);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SQUARE_BE_BLACK_LEVEL_IN,
			   p->black_level_out);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_SQUARE_BE_BLACK_LEVEL_OUT,
			   linear);
	mali_c55_params_companding_bypass(mali_c55, false);
}

/* The G12B demosaic's reset values */
static const struct mali_c55_params_demosaic mali_c55_demosaic_reset = {
	.vh_slope = 0xc0,
	.aa_slope = 0xc0,
	.va_slope = 0xaa,
	.uu_slope = 0xad,
	.sat_slope = 0x5d,
	.ac_slope = 0xcf,
	.fc_slope = 0x80,
	.fc_alias_slope = 0x55,
	.uu_sh_slope = 0x80,
	.sharp_alt_d = 0x30,
	.sharp_alt_ud = 0x20,
	.sharp_alt_ld = 0x10,
	.sharp_alt_ldu = 0x10,
	.sharp_alt_lu = 0x10,
	.sad_amp = 0x10,
	.sharpen_alg_select = 1,
	.lg_det_thresh = 0x08,
	.grey_det_thresh = 0x08,
	.vh_thresh = 0x131,
	.aa_thresh = 0xa0,
	.va_thresh = 0x70,
	.uu_thresh = 0x171,
	.sat_thresh = 0x171,
	.lum_thresh = 0x60,
	.ac_thresh = 0x1b3,
	.uu_sh_thresh = 0x8,
	.vh_offset = 0x800,
	.aa_offset = 0x800,
	.va_offset = 0x800,
	.lg_det_slope = 0x8000,
	.grey_det_slope = 0x1068,
	.min_d_strength = -205,
	.min_ud_strength = -184,
	.max_d_strength = 0x333,
	.max_ud_strength = 0x333,
	.luma_thresh_low_d = 0x8,
	.luma_thresh_low_ud = 0x8,
	.luma_thresh_high_d = 0xfa0,
	.luma_thresh_high_ud = 0xfa0,
	.luma_slope_low_d = 0x4000,
	.luma_slope_low_ud = 0x4000,
	.luma_slope_high_d = 0x4000,
	.luma_slope_high_ud = 0x4000,
};

static void
mali_c55_params_write_demosaic(struct mali_c55 *mali_c55,
			       const struct mali_c55_params_demosaic *p)
{
	const struct {
		u32 addr;
		u32 val;
	} regs[] = {
		{ MALI_C55_REG_DEMOSAIC_SLOPES,
		  MALI_C55_DEMOSAIC_BYTE(0, p->vh_slope) |
		  MALI_C55_DEMOSAIC_BYTE(1, p->aa_slope) |
		  MALI_C55_DEMOSAIC_BYTE(2, p->va_slope) |
		  MALI_C55_DEMOSAIC_BYTE(3, p->uu_slope) },
		{ MALI_C55_REG_DEMOSAIC_SAT_SLOPE, p->sat_slope },
		{ MALI_C55_REG_DEMOSAIC_VH_AA_THRESH,
		  MALI_C55_DEMOSAIC_LO(p->vh_thresh) |
		  MALI_C55_DEMOSAIC_HI(p->aa_thresh) },
		{ MALI_C55_REG_DEMOSAIC_VA_UU_THRESH,
		  MALI_C55_DEMOSAIC_LO(p->va_thresh) |
		  MALI_C55_DEMOSAIC_HI(p->uu_thresh) },
		{ MALI_C55_REG_DEMOSAIC_SAT_LUM_THRESH,
		  MALI_C55_DEMOSAIC_LO(p->sat_thresh) |
		  MALI_C55_DEMOSAIC_HI(p->lum_thresh) },
		{ MALI_C55_REG_DEMOSAIC_VH_AA_OFFSET,
		  MALI_C55_DEMOSAIC_LO(p->vh_offset) |
		  MALI_C55_DEMOSAIC_HI(p->aa_offset) },
		{ MALI_C55_REG_DEMOSAIC_VA_UU_OFFSET,
		  MALI_C55_DEMOSAIC_LO(p->va_offset) |
		  MALI_C55_DEMOSAIC_HI(p->uu_offset) },
		{ MALI_C55_REG_DEMOSAIC_SAT_AC_OFFSET,
		  MALI_C55_DEMOSAIC_LO(p->sat_offset) |
		  MALI_C55_DEMOSAIC_HI(p->ac_offset) },
		{ MALI_C55_REG_DEMOSAIC_DMSC_CONFIG, p->dmsc_config },
		{ MALI_C55_REG_DEMOSAIC_AC,
		  MALI_C55_DEMOSAIC_LO(p->ac_thresh) |
		  MALI_C55_DEMOSAIC_BYTE(2, p->ac_slope) },
		{ MALI_C55_REG_DEMOSAIC_FC,
		  MALI_C55_DEMOSAIC_BYTE(0, p->fc_slope) |
		  MALI_C55_DEMOSAIC_BYTE(1, p->fc_alias_slope) |
		  MALI_C55_DEMOSAIC_BYTE(2, p->fc_alias_thresh) },
		{ MALI_C55_REG_DEMOSAIC_SHARP_ALT_L,
		  MALI_C55_DEMOSAIC_BYTE(0, p->sharp_alt_ld) |
		  MALI_C55_DEMOSAIC_BYTE(1, p->sharp_alt_ldu) |
		  MALI_C55_DEMOSAIC_BYTE(2, p->sharp_alt_lu) |
		  MALI_C55_DEMOSAIC_BYTE(3, p->sad_amp) },
		{ MALI_C55_REG_DEMOSAIC_MIN_D_STRENGTH,
		  MALI_C55_DEMOSAIC_LO(p->min_d_strength) },
		{ MALI_C55_REG_DEMOSAIC_MIN_UD_STRENGTH,
		  MALI_C55_DEMOSAIC_LO(p->min_ud_strength) },
		{ MALI_C55_REG_DEMOSAIC_SHARPEN_ALG, p->sharpen_alg_select & 1 },
		{ MALI_C55_REG_DEMOSAIC_UU_SH_SLOPE,
		  MALI_C55_DEMOSAIC_BYTE(0, p->uu_sh_slope) |
		  MALI_C55_DEMOSAIC_BYTE(1, p->lg_det_thresh) |
		  MALI_C55_DEMOSAIC_BYTE(2, p->grey_det_thresh) },
		{ MALI_C55_REG_DEMOSAIC_UU_SH,
		  MALI_C55_DEMOSAIC_LO(p->uu_sh_thresh) |
		  MALI_C55_DEMOSAIC_HI(p->uu_sh_offset) },
		{ MALI_C55_REG_DEMOSAIC_DET_SLOPES,
		  p->lg_det_slope | (u32)p->grey_det_slope << 16 },
		{ MALI_C55_REG_DEMOSAIC_MAX_STRENGTH,
		  MALI_C55_DEMOSAIC_LO(p->max_d_strength) |
		  MALI_C55_DEMOSAIC_HI(p->max_ud_strength) },
		{ MALI_C55_REG_DEMOSAIC_LUMA_LOW_D,
		  MALI_C55_DEMOSAIC_LO(p->luma_thresh_low_d) |
		  MALI_C55_DEMOSAIC_BYTE(2, p->luma_offset_low_d) },
		{ MALI_C55_REG_DEMOSAIC_LUMA_SLOPE_LOW_D,
		  MALI_C55_DEMOSAIC_LUMA_SLOPE(p->luma_slope_low_d) },
		/* The one luminance threshold in the high half */
		{ MALI_C55_REG_DEMOSAIC_LUMA_THRESH_HIGH_D,
		  MALI_C55_DEMOSAIC_HI(p->luma_thresh_high_d) },
		{ MALI_C55_REG_DEMOSAIC_LUMA_SLOPE_HIGH_D,
		  MALI_C55_DEMOSAIC_LUMA_SLOPE(p->luma_slope_high_d) },
		{ MALI_C55_REG_DEMOSAIC_LUMA_LOW_UD,
		  MALI_C55_DEMOSAIC_LO(p->luma_thresh_low_ud) |
		  MALI_C55_DEMOSAIC_BYTE(2, p->luma_offset_low_ud) },
		{ MALI_C55_REG_DEMOSAIC_LUMA_SLOPE_LOW_UD,
		  MALI_C55_DEMOSAIC_LUMA_SLOPE(p->luma_slope_low_ud) },
		{ MALI_C55_REG_DEMOSAIC_LUMA_THRESH_HIGH_UD,
		  MALI_C55_DEMOSAIC_LO(p->luma_thresh_high_ud) },
		{ MALI_C55_REG_DEMOSAIC_LUMA_SLOPE_HIGH_UD,
		  MALI_C55_DEMOSAIC_LUMA_SLOPE(p->luma_slope_high_ud) },
	};

	/* The noise profile block sets the rest of this register */
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_DEMOSAIC_SHARP_ALT,
				 MALI_C55_DEMOSAIC_SHARP_ALT_MASK,
				 MALI_C55_DEMOSAIC_BYTE(0, p->sharp_alt_d) |
				 MALI_C55_DEMOSAIC_BYTE(1, p->sharp_alt_ud));

	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++)
		mali_c55_ctx_write(mali_c55, regs[i].addr, regs[i].val);
}

static void mali_c55_params_demosaic(struct mali_c55 *mali_c55,
				     union mali_c55_params_block block)
{
	/* Only the G12B's registers are known */
	if (!mali_c55->hw->demosaic_g12b)
		return;

	mali_c55_params_write_demosaic(mali_c55,
		block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE ?
		&mali_c55_demosaic_reset : block.demosaic);
}

static const mali_c55_params_handler mali_c55_params_handlers[] = {
	[MALI_C55_PARAM_BLOCK_SENSOR_OFFS] = &mali_c55_params_sensor_offs,
	[MALI_C55_PARAM_BLOCK_AEXP_HIST] = &mali_c55_params_aexp_hist,
	[MALI_C55_PARAM_BLOCK_AEXP_IHIST] = &mali_c55_params_aexp_hist,
	[MALI_C55_PARAM_BLOCK_AEXP_HIST_WEIGHTS] = &mali_c55_params_aexp_hist_weights,
	[MALI_C55_PARAM_BLOCK_AEXP_IHIST_WEIGHTS] = &mali_c55_params_aexp_hist_weights,
	[MALI_C55_PARAM_BLOCK_DIGITAL_GAIN] = &mali_c55_params_digital_gain,
	[MALI_C55_PARAM_BLOCK_AWB_GAINS] = &mali_c55_params_awb_gains,
	[MALI_C55_PARAM_BLOCK_AWB_CONFIG] = &mali_c55_params_awb_config,
	[MALI_C55_PARAM_BLOCK_AWB_GAINS_AEXP] = &mali_c55_params_awb_gains,
	[MALI_C55_PARAM_MESH_SHADING_CONFIG] = &mali_c55_params_lsc_config,
	[MALI_C55_PARAM_MESH_SHADING_SELECTION] = &mali_c55_params_lsc_selection,
	[MALI_C55_PARAM_BLOCK_CCM] = &mali_c55_params_ccm,
	[MALI_C55_PARAM_BLOCK_GAMMA_FR] = &mali_c55_params_gamma_fr,
	[MALI_C55_PARAM_BLOCK_GAMMA_DS] = &mali_c55_params_gamma_ds,
	[MALI_C55_PARAM_BLOCK_RAW_FRONTEND] = &mali_c55_params_raw_frontend,
	[MALI_C55_PARAM_BLOCK_SINTER] = &mali_c55_params_sinter,
	[MALI_C55_PARAM_BLOCK_DEMOSAIC_NP] = &mali_c55_params_demosaic_np,
	[MALI_C55_PARAM_BLOCK_IRIDIX] = &mali_c55_params_iridix,
	[MALI_C55_PARAM_BLOCK_CNR] = &mali_c55_params_cnr,
	[MALI_C55_PARAM_BLOCK_NONEQU_GAMMA] = &mali_c55_params_nonequ_gamma,
	[MALI_C55_PARAM_BLOCK_PF_CORRECTION] = &mali_c55_params_pf_correction,
	[MALI_C55_PARAM_BLOCK_CA_CORRECTION] = &mali_c55_params_ca_correction,
	[MALI_C55_PARAM_BLOCK_LUT3D] = &mali_c55_params_lut3d,
	[MALI_C55_PARAM_BLOCK_FR_SHARPEN] = &mali_c55_params_fr_sharpen,
	[MALI_C55_PARAM_BLOCK_TEMPER] = &mali_c55_params_temper,
	[MALI_C55_PARAM_BLOCK_RADIAL_SHADING] = &mali_c55_params_radial_shading,
	[MALI_C55_PARAM_BLOCK_STATIC_DEFECT_PIXELS] = &mali_c55_params_static_dp,
	[MALI_C55_PARAM_BLOCK_COMPANDING] = &mali_c55_params_companding,
	[MALI_C55_PARAM_BLOCK_DEMOSAIC] = &mali_c55_params_demosaic,
};

static const struct v4l2_isp_params_block_type_info
mali_c55_params_block_types_info[] = {
	[MALI_C55_PARAM_BLOCK_SENSOR_OFFS] = {
		.size = sizeof(struct mali_c55_params_sensor_off_preshading),
	},
	[MALI_C55_PARAM_BLOCK_AEXP_HIST] = {
		.size = sizeof(struct mali_c55_params_aexp_hist),
	},
	[MALI_C55_PARAM_BLOCK_AEXP_IHIST] = {
		.size = sizeof(struct mali_c55_params_aexp_hist),
	},
	[MALI_C55_PARAM_BLOCK_AEXP_HIST_WEIGHTS] = {
		.size = sizeof(struct mali_c55_params_aexp_weights),
	},
	[MALI_C55_PARAM_BLOCK_AEXP_IHIST_WEIGHTS] = {
		.size = sizeof(struct mali_c55_params_aexp_weights),
	},
	[MALI_C55_PARAM_BLOCK_DIGITAL_GAIN] = {
		.size = sizeof(struct mali_c55_params_digital_gain),
	},
	[MALI_C55_PARAM_BLOCK_AWB_GAINS] = {
		.size = sizeof(struct mali_c55_params_awb_gains),
	},
	[MALI_C55_PARAM_BLOCK_AWB_CONFIG] = {
		.size = sizeof(struct mali_c55_params_awb_config),
	},
	[MALI_C55_PARAM_BLOCK_AWB_GAINS_AEXP] = {
		.size = sizeof(struct mali_c55_params_awb_gains),
	},
	[MALI_C55_PARAM_MESH_SHADING_CONFIG] = {
		.size = sizeof(struct mali_c55_params_mesh_shading_config),
	},
	[MALI_C55_PARAM_MESH_SHADING_SELECTION] = {
		.size = sizeof(struct mali_c55_params_mesh_shading_selection),
	},
	[MALI_C55_PARAM_BLOCK_CCM] = {
		.size = sizeof(struct mali_c55_params_ccm),
	},
	[MALI_C55_PARAM_BLOCK_GAMMA_FR] = {
		.size = sizeof(struct mali_c55_params_gamma),
	},
	[MALI_C55_PARAM_BLOCK_GAMMA_DS] = {
		.size = sizeof(struct mali_c55_params_gamma),
	},
	[MALI_C55_PARAM_BLOCK_RAW_FRONTEND] = {
		.size = sizeof(struct mali_c55_params_raw_frontend),
	},
	[MALI_C55_PARAM_BLOCK_SINTER] = {
		.size = sizeof(struct mali_c55_params_sinter),
	},
	[MALI_C55_PARAM_BLOCK_DEMOSAIC_NP] = {
		.size = sizeof(struct mali_c55_params_demosaic_np),
	},
	[MALI_C55_PARAM_BLOCK_IRIDIX] = {
		.size = sizeof(struct mali_c55_params_iridix),
	},
	[MALI_C55_PARAM_BLOCK_CNR] = {
		.size = sizeof(struct mali_c55_params_cnr),
	},
	[MALI_C55_PARAM_BLOCK_NONEQU_GAMMA] = {
		.size = sizeof(struct mali_c55_params_nonequ_gamma),
	},
	[MALI_C55_PARAM_BLOCK_PF_CORRECTION] = {
		.size = sizeof(struct mali_c55_params_pf_correction),
	},
	[MALI_C55_PARAM_BLOCK_CA_CORRECTION] = {
		.size = sizeof(struct mali_c55_params_ca_correction),
	},
	[MALI_C55_PARAM_BLOCK_LUT3D] = {
		.size = sizeof(struct mali_c55_params_lut3d),
	},
	[MALI_C55_PARAM_BLOCK_FR_SHARPEN] = {
		.size = sizeof(struct mali_c55_params_sharpen),
	},
	[MALI_C55_PARAM_BLOCK_TEMPER] = {
		.size = sizeof(struct mali_c55_params_temper),
	},
	[MALI_C55_PARAM_BLOCK_RADIAL_SHADING] = {
		.size = sizeof(struct mali_c55_params_radial_shading),
	},
	[MALI_C55_PARAM_BLOCK_STATIC_DEFECT_PIXELS] = {
		.size = sizeof(struct mali_c55_params_static_defect_pixels),
	},
	[MALI_C55_PARAM_BLOCK_COMPANDING] = {
		.size = sizeof(struct mali_c55_params_companding),
	},
	[MALI_C55_PARAM_BLOCK_DEMOSAIC] = {
		.size = sizeof(struct mali_c55_params_demosaic),
	},
};

static_assert(ARRAY_SIZE(mali_c55_params_handlers) ==
	      ARRAY_SIZE(mali_c55_params_block_types_info));

static int mali_c55_params_enum_fmt_meta_out(struct file *file, void *fh,
					     struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	if (f->mbus_code && f->mbus_code != MEDIA_BUS_FMT_METADATA_FIXED)
		return -EINVAL;

	f->pixelformat = V4L2_META_FMT_MALI_C55_PARAMS;

	return 0;
}

static int mali_c55_params_g_fmt_meta_out(struct file *file, void *fh,
					  struct v4l2_format *f)
{
	static const struct v4l2_meta_format mfmt = {
		.dataformat = V4L2_META_FMT_MALI_C55_PARAMS,
		.buffersize = v4l2_isp_buffer_size(MALI_C55_PARAMS_MAX_SIZE),
	};

	f->fmt.meta = mfmt;

	return 0;
}

static int mali_c55_params_querycap(struct file *file,
				    void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, MALI_C55_DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, "ARM Mali-C55 ISP", sizeof(cap->card));

	return 0;
}

static const struct v4l2_ioctl_ops mali_c55_params_v4l2_ioctl_ops = {
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_enum_fmt_meta_out = mali_c55_params_enum_fmt_meta_out,
	.vidioc_g_fmt_meta_out = mali_c55_params_g_fmt_meta_out,
	.vidioc_s_fmt_meta_out = mali_c55_params_g_fmt_meta_out,
	.vidioc_try_fmt_meta_out = mali_c55_params_g_fmt_meta_out,
	.vidioc_querycap = mali_c55_params_querycap,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations mali_c55_params_v4l2_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = video_ioctl2,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

static int
mali_c55_params_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	if (*num_planes && *num_planes > 1)
		return -EINVAL;

	if (sizes[0] && sizes[0] < v4l2_isp_buffer_size(MALI_C55_PARAMS_MAX_SIZE))
		return -EINVAL;

	*num_planes = 1;

	if (!sizes[0])
		sizes[0] = v4l2_isp_buffer_size(MALI_C55_PARAMS_MAX_SIZE);

	return 0;
}

static int mali_c55_params_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mali_c55_params_buf *buf = to_mali_c55_params_buf(vbuf);

	buf->config = kvmalloc(v4l2_isp_buffer_size(MALI_C55_PARAMS_MAX_SIZE),
			       GFP_KERNEL);
	if (!buf->config)
		return -ENOMEM;

	return 0;
}

static void mali_c55_params_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mali_c55_params_buf *buf = to_mali_c55_params_buf(vbuf);

	kvfree(buf->config);
	buf->config = NULL;
}

/*
 * A validated buffer that enables temper needs temper's frame buffer; get it
 * here, in process context, since the blocks are applied from the interrupt
 * handler. Without one the handler keeps temper bypassed.
 */
static void mali_c55_params_temper_request(struct mali_c55 *mali_c55,
					   const struct v4l2_isp_params_buffer *config)
{
	size_t block_offset = 0;

	while (block_offset < config->data_size) {
		const struct v4l2_isp_params_block_header *block =
			(const void *)&config->data[block_offset];

		if (block->type == MALI_C55_PARAM_BLOCK_TEMPER &&
		    !(block->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)) {
			mali_c55_temper_request(mali_c55);
			return;
		}

		block_offset += block->size;
	}
}

static int mali_c55_params_buf_prepare(struct vb2_buffer *vb)
{
	struct mali_c55_params *params = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mali_c55_params_buf *buf = to_mali_c55_params_buf(vbuf);
	struct v4l2_isp_params_buffer *config = vb2_plane_vaddr(vb, 0);
	struct mali_c55 *mali_c55 = params->mali_c55;
	int ret;

	if (!config)
		return -EFAULT;

	ret = v4l2_isp_params_validate_buffer_size(mali_c55->dev, vb,
			v4l2_isp_buffer_size(MALI_C55_PARAMS_MAX_SIZE));
	if (ret)
		return ret;

	/*
	 * Copy the parameters buffer provided by userspace to the internal
	 * scratch buffer. This protects against the chance of userspace making
	 * changed to the buffer content whilst the driver processes it.
	 */

	memcpy(buf->config, config, v4l2_isp_buffer_size(MALI_C55_PARAMS_MAX_SIZE));

	ret = v4l2_isp_params_validate_buffer(mali_c55->dev, vb, buf->config,
					      mali_c55_params_block_types_info,
					      ARRAY_SIZE(mali_c55_params_block_types_info));
	if (ret)
		return ret;

	mali_c55_params_temper_request(mali_c55, buf->config);

	return 0;
}

static void mali_c55_params_buf_queue(struct vb2_buffer *vb)
{
	struct mali_c55_params *params = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mali_c55_params_buf *buf = to_mali_c55_params_buf(vbuf);

	spin_lock(&params->buffers.lock);
	list_add_tail(&buf->queue, &params->buffers.queue);
	spin_unlock(&params->buffers.lock);
}

static void mali_c55_params_return_buffers(struct mali_c55_params *params,
					   enum vb2_buffer_state state)
{
	struct mali_c55_params_buf *buf, *tmp;

	guard(spinlock)(&params->buffers.lock);

	list_for_each_entry_safe(buf, tmp, &params->buffers.queue, queue) {
		list_del(&buf->queue);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int mali_c55_params_start_streaming(struct vb2_queue *q,
					   unsigned int count)
{
	struct mali_c55_params *params = vb2_get_drv_priv(q);
	struct mali_c55 *mali_c55 = params->mali_c55;
	struct mali_c55_isp *isp = &mali_c55->isp;
	int ret;

	guard(mutex)(&isp->capture_lock);

	ret = pm_runtime_resume_and_get(mali_c55->dev);
	if (ret)
		goto err_return_buffers;

	ret = video_device_pipeline_alloc_start(&params->vdev);
	if (ret)
		goto err_pm_put;

	isp->nodes_streaming |= MALI_C55_NODE_PARAMS;
	if (mali_c55_pipeline_ready(mali_c55)) {
		ret = v4l2_subdev_enable_streams(&mali_c55->isp.sd,
						 MALI_C55_ISP_PAD_SOURCE_VIDEO,
						 BIT(0));
		if (ret < 0)
			goto err_stop_pipeline;
	}

	return 0;

err_stop_pipeline:
	isp->nodes_streaming &= ~MALI_C55_NODE_PARAMS;
	video_device_pipeline_stop(&params->vdev);
err_pm_put:
	pm_runtime_put_autosuspend(mali_c55->dev);
err_return_buffers:
	mali_c55_params_return_buffers(params, VB2_BUF_STATE_QUEUED);

	return ret;
}

static void mali_c55_params_stop_streaming(struct vb2_queue *q)
{
	struct mali_c55_params *params = vb2_get_drv_priv(q);
	struct mali_c55 *mali_c55 = params->mali_c55;
	struct mali_c55_isp *isp = &mali_c55->isp;

	guard(mutex)(&isp->capture_lock);

	if (mali_c55_pipeline_ready(mali_c55)) {
		if (v4l2_subdev_is_streaming(&isp->sd))
			v4l2_subdev_disable_streams(&isp->sd,
						    MALI_C55_ISP_PAD_SOURCE_VIDEO,
						    BIT(0));
	}
	isp->nodes_streaming &= ~MALI_C55_NODE_PARAMS;

	video_device_pipeline_stop(&params->vdev);
	mali_c55_params_return_buffers(params, VB2_BUF_STATE_ERROR);
	pm_runtime_put_autosuspend(params->mali_c55->dev);
}

static const struct vb2_ops mali_c55_params_vb2_ops = {
	.queue_setup = mali_c55_params_queue_setup,
	.buf_init = mali_c55_params_buf_init,
	.buf_cleanup = mali_c55_params_buf_cleanup,
	.buf_queue = mali_c55_params_buf_queue,
	.buf_prepare = mali_c55_params_buf_prepare,
	.start_streaming = mali_c55_params_start_streaming,
	.stop_streaming = mali_c55_params_stop_streaming,
};

void mali_c55_params_write_config(struct mali_c55 *mali_c55)
{
	struct mali_c55_params *params = &mali_c55->params;
	struct v4l2_isp_params_buffer *config;
	struct mali_c55_params_buf *buf;
	size_t block_offset = 0;
	size_t max_offset;

	spin_lock(&params->buffers.lock);

	buf = list_first_entry_or_null(&params->buffers.queue,
				       struct mali_c55_params_buf, queue);
	if (buf)
		list_del(&buf->queue);
	spin_unlock(&params->buffers.lock);

	if (!buf)
		return;

	buf->vb.sequence = mali_c55->isp.frame_sequence;
	config = buf->config;

	max_offset = config->data_size;

	/*
	 * Walk the list of parameter blocks and process them. No validation is
	 * done here, as the contents of the config buffer are already checked
	 * when the buffer is queued.
	 */
	while (max_offset && block_offset < max_offset) {
		union mali_c55_params_block block;
		mali_c55_params_handler handler;

		block.data = &config->data[block_offset];

		/* We checked the array index already in .buf_queue() */
		handler = mali_c55_params_handlers[block.header->type];
		handler(mali_c55, block);

		block_offset += block.header->size;
	}

	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

void mali_c55_params_init_isp_config(struct mali_c55 *mali_c55,
				     const struct v4l2_subdev_state *state)
{
	const struct mali_c55_isp_format_info *cfg;
	const struct v4l2_mbus_framefmt *format;
	const struct v4l2_rect *crop;
	u32 width, height, input_height;

	/* Apply input windowing */
	crop = v4l2_subdev_state_get_crop(state, MALI_C55_ISP_PAD_SINK_VIDEO);
	format = v4l2_subdev_state_get_format(state,
					      MALI_C55_ISP_PAD_SINK_VIDEO);
	cfg = mali_c55_isp_get_mbus_config_by_code(format->code);

	/*
	 * The G12B input port keeps HC_LIMIT in the low half of the HC_START
	 * register (BSP ISP_INPUT_PORT_HC_LIMIT, default 0xffff); writing the
	 * start alone would zero it.
	 */
	mali_c55_write(mali_c55, MALI_C55_REG_HC_START,
		       MALI_C55_HC_START(crop->left) |
		       (mali_c55->hw->input_port_g12b ? MALI_C55_G12B_HC_LIMIT_MAX : 0));
	mali_c55_write(mali_c55, MALI_C55_REG_HC_SIZE,
		       MALI_C55_HC_SIZE(crop->width));
	input_height = mali_c55_isp_input_height(mali_c55, state);
	mali_c55_write(mali_c55, MALI_C55_REG_VC_START_SIZE,
		       MALI_C55_VC_START(crop->top) |
		       MALI_C55_VC_SIZE(input_height));

	/*
	 * The G12B checks the active size against what leaves the input port,
	 * the window, and raises a broken frame error on a mismatch.
	 */
	if (mali_c55->hw->input_port_g12b) {
		width = crop->width;
		height = input_height;
	} else {
		width = format->width;
		height = format->height;
	}
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BASE_ADDR,
				 MALI_C55_REG_ACTIVE_WIDTH_MASK, width);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BASE_ADDR,
				 MALI_C55_REG_ACTIVE_HEIGHT_MASK, height << 16);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BAYER_ORDER,
				 MALI_C55_BAYER_ORDER_MASK, cfg->order);
	if (mali_c55->hw->bayer_post_mirror)
		mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BAYER_ORDER,
					 MALI_C55_BAYER_ORDER_POST_MIRROR_MASK,
					 MALI_C55_BAYER_ORDER_POST_MIRROR(cfg->order));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_INPUT_WIDTH,
				 MALI_C55_INPUT_WIDTH_MASK,
				 cfg->bits == 8 ? MALI_C55_INPUT_WIDTH_8BIT :
				 cfg->bits == 10 ? MALI_C55_INPUT_WIDTH_10BIT :
				 cfg->bits == 12 ? MALI_C55_INPUT_WIDTH_12BIT :
				 MALI_C55_INPUT_WIDTH_20BIT);

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_ISP_RAW_BYPASS,
				 MALI_C55_ISP_RAW_BYPASS_BYPASS_MASK,
				 cfg->bypass ? MALI_C55_ISP_RAW_BYPASS_BYPASS_MASK :
					     0x00);

	/*
	 * Some features of the ISP need to be disabled by default and only
	 * enabled at the same time as they're configured by a parameters buffer
	 */

	/* Bypass the sqrt and square compression and expansion modules */
	mali_c55_params_companding_bypass(mali_c55, true);

	/*
	 * Bypass the sensor offset correction (BLS) module, and zero its
	 * offsets. The bypass does not cover the digital gain block's global
	 * offset, which the sensor offset block also sets, so without this a
	 * stream with no BLC parameters keeps the previous stream's offset.
	 */
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_3,
		MALI_C55_REG_BYPASS_3_SENSOR_OFFSET_PRE_SH,
		MALI_C55_REG_BYPASS_3_SENSOR_OFFSET_PRE_SH);
	mali_c55_params_sensor_offs_zero(mali_c55);

	/* Configure 1x digital gain. */
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_DIGITAL_GAIN,
				 MALI_C55_DIGITAL_GAIN_MASK, 256);

	/* Set all AWB gains to 1x. at both AWB configuration points*/
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_GAINS1,
				 MALI_C55_AWB_GAIN00_MASK, 256);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_GAINS1,
				 MALI_C55_AWB_GAIN01_MASK,
				 MALI_C55_AWB_GAIN01(256));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_GAINS2,
				 MALI_C55_AWB_GAIN10_MASK, 256);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_GAINS2,
				 MALI_C55_AWB_GAIN11_MASK,
				 MALI_C55_AWB_GAIN11(256));

	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_GAINS1_AEXP,
				 MALI_C55_AWB_GAIN00_MASK, 256);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_GAINS1_AEXP,
				 MALI_C55_AWB_GAIN01_MASK,
				 MALI_C55_AWB_GAIN01(256));
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_GAINS2_AEXP,
				 MALI_C55_AWB_GAIN10_MASK, 256);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_AWB_GAINS2_AEXP,
				 MALI_C55_AWB_GAIN11_MASK,
				 MALI_C55_AWB_GAIN11(256));

	/* Bypass mesh shading corrections (LSC). */
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_MESH_SHADING_CONFIG,
				 MALI_C55_MESH_SHADING_ENABLE_MASK,
				 false);

	/* Bypass the temper module */
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_BYPASS_2,
			   MALI_C55_REG_BYPASS_2_TEMPER |
			   mali_c55->hw->bypass_2_extra);

	/* Disable the temper module's DMA read/write */
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_TEMPER_DMA_IO, 0x0);

	/* Disable IRIDIX module. */
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_BYPASS_3,
				 MALI_C55_REG_BYPASS_3_IRIDIX,
				 MALI_C55_REG_BYPASS_3_IRIDIX);

	/*
	 * Bypass the colour noise reduction and the PF modules, and the blocks
	 * of this ISP the driver does not program
	 */
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_BYPASS_4,
			   MALI_C55_REG_BYPASS_4_CNR |
			   MALI_C55_REG_BYPASS_4_PF_CORRECTION |
			   mali_c55->hw->bypass_4_extra);

	/* Disable the sinter module */
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_SINTER_CONFIG,
				 MALI_C55_SINTER_ENABLE_MASK, 0);

	/* No static defect pixels until the params block brings a table */
	if (mali_c55->hw->static_dp_g12b)
		mali_c55_ctx_write(mali_c55, MALI_C55_REG_STATIC_DP_CONFIG, 0);

	/* The demosaic keeps no values of the previous stream */
	if (mali_c55->hw->demosaic_g12b)
		mali_c55_params_write_demosaic(mali_c55, &mali_c55_demosaic_reset);

	/* Disable the FR sharpener; the params block enables it */
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_SHARPEN_ENABLE, 0);

	/* Disable the RGB Gamma module for each output */
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_FR_GAMMA_RGB_ENABLE, 0);
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_DS_GAMMA_RGB_ENABLE, 0);

	/* Disable the colour correction matrix */
	mali_c55_ctx_write(mali_c55, MALI_C55_REG_CCM_ENABLE, 0);

	/* Disable AWB stats. */
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
				 MALI_C55_AWB_DISABLE_MASK,
				 MALI_C55_AWB_DISABLE_MASK);

	/* Disable auto-exposure 1024-bin histograms at both tap points. */
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
				 MALI_C55_AEXP_HIST_DISABLE_MASK,
				 MALI_C55_AEXP_HIST_DISABLE);
	mali_c55_ctx_update_bits(mali_c55, MALI_C55_REG_METERING_CONFIG,
				 MALI_C55_AEXP_IHIST_DISABLE_MASK,
				 MALI_C55_AEXP_IHIST_DISABLE);
}

void mali_c55_unregister_params(struct mali_c55 *mali_c55)
{
	struct mali_c55_params *params = &mali_c55->params;

	if (!video_is_registered(&params->vdev))
		return;

	vb2_video_unregister_device(&params->vdev);
	media_entity_cleanup(&params->vdev.entity);
	mutex_destroy(&params->lock);
}

int mali_c55_register_params(struct mali_c55 *mali_c55)
{
	struct mali_c55_params *params = &mali_c55->params;
	struct video_device *vdev = &params->vdev;
	struct vb2_queue *vb2q = &params->queue;
	int ret;

	mutex_init(&params->lock);
	INIT_LIST_HEAD(&params->buffers.queue);
	spin_lock_init(&params->buffers.lock);

	params->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&params->vdev.entity, 1, &params->pad);
	if (ret)
		goto err_destroy_mutex;

	vb2q->type = V4L2_BUF_TYPE_META_OUTPUT;
	vb2q->io_modes = VB2_MMAP | VB2_DMABUF;
	vb2q->drv_priv = params;
	vb2q->mem_ops = &vb2_dma_contig_memops;
	vb2q->ops = &mali_c55_params_vb2_ops;
	vb2q->buf_struct_size = sizeof(struct mali_c55_params_buf);
	vb2q->min_queued_buffers = 1;
	vb2q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	vb2q->lock = &params->lock;
	vb2q->dev = mali_c55->dev;

	ret = vb2_queue_init(vb2q);
	if (ret) {
		dev_err(mali_c55->dev, "params vb2 queue init failed\n");
		goto err_cleanup_entity;
	}

	strscpy(params->vdev.name, "mali-c55 3a params",
		sizeof(params->vdev.name));
	vdev->release = video_device_release_empty;
	vdev->fops = &mali_c55_params_v4l2_fops;
	vdev->ioctl_ops = &mali_c55_params_v4l2_ioctl_ops;
	vdev->lock = &params->lock;
	vdev->v4l2_dev = &mali_c55->v4l2_dev;
	vdev->queue = &params->queue;
	vdev->device_caps = V4L2_CAP_META_OUTPUT | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	vdev->vfl_dir = VFL_DIR_TX;
	video_set_drvdata(vdev, params);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(mali_c55->dev,
			"failed to register params video device\n");
		goto err_release_vb2q;
	}

	params->mali_c55 = mali_c55;

	return 0;

err_release_vb2q:
	vb2_queue_release(vb2q);
err_cleanup_entity:
	media_entity_cleanup(&params->vdev.entity);
err_destroy_mutex:
	mutex_destroy(&params->lock);

	return ret;
}
