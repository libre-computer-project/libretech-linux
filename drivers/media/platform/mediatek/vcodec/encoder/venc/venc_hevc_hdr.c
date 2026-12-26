// SPDX-License-Identifier: GPL-2.0
/*
 * HEVC VPS/SPS/PPS writer for the MT8195 open-SCP HEVC encoder.
 *
 * Every field value is the one MediaTek's vpud (MT8395 libvpud_vcodec.so)
 * writes for the same encode, so the parameter sets agree with the slice
 * headers the VENC hardware writes. The file has no kernel dependency, so
 * a userspace test can compare its output with vpud's bytes byte for byte.
 */
#include "venc_hevc_hdr.h"

struct hevc_bw {
	unsigned char *buf;
	unsigned int cap, pos;
	unsigned int acc;	/* pending bits, MSB first */
	int nacc;
	int zeros;		/* trailing zero bytes, for emulation prevention */
	int overflow;
};

static void bw_raw(struct hevc_bw *w, unsigned char b)
{
	if (w->pos >= w->cap) {
		w->overflow = 1;
		return;
	}
	w->buf[w->pos++] = b;
}

static void bw_byte(struct hevc_bw *w, unsigned char b)
{
	if (w->zeros >= 2 && b <= 3) {
		bw_raw(w, 3);
		w->zeros = 0;
	}
	bw_raw(w, b);
	w->zeros = b ? 0 : w->zeros + 1;
}

static void bw_u(struct hevc_bw *w, unsigned int n, unsigned int v)
{
	while (n--) {
		w->acc = (w->acc << 1) | ((v >> n) & 1);
		if (++w->nacc == 8) {
			bw_byte(w, w->acc & 0xff);
			w->acc = 0;
			w->nacc = 0;
		}
	}
}

static void bw_ue(struct hevc_bw *w, unsigned int v)
{
	unsigned int x = v + 1, len = 0;

	while ((x >> len) > 1)
		len++;
	bw_u(w, len, 0);
	bw_u(w, len + 1, x);
}

static void bw_se(struct hevc_bw *w, int v)
{
	bw_ue(w, v > 0 ? 2 * v - 1 : -2 * v);
}

static void bw_trailing(struct hevc_bw *w)
{
	bw_u(w, 1, 1);
	while (w->nacc)
		bw_u(w, 1, 0);
}

/* start code, then the two-byte NAL unit header (layer 0, temporal id 0) */
static void bw_nal(struct hevc_bw *w, unsigned int type)
{
	bw_raw(w, 0);
	bw_raw(w, 0);
	bw_raw(w, 0);
	bw_raw(w, 1);
	w->zeros = 0;
	bw_u(w, 1, 0);
	bw_u(w, 6, type);
	bw_u(w, 6, 0);
	bw_u(w, 3, 1);
}

/* profile_tier_level(1, 0): Main, Main and Main 10 compatible; or Main 10,
 * Main 10 compatible (as vpud's 10-bit header) */
static void bw_ptl(struct hevc_bw *w, const struct venc_hevc_hdr_params *p)
{
	int main10 = p->bit_depth == 10;

	bw_u(w, 2, 0);			/* general_profile_space */
	bw_u(w, 1, p->tier);		/* general_tier_flag */
	bw_u(w, 5, main10 ? 2 : 1);	/* general_profile_idc */
	bw_u(w, 32, main10 ? 0x20000000 : 0x60000000);	/* compatibility flags */
	bw_u(w, 4, 0);			/* progressive, interlaced, non_packed, frame_only */
	bw_u(w, 22, 0);			/* 43 reserved zero bits and general_inbld_flag */
	bw_u(w, 22, 0);
	bw_u(w, 8, p->level_idc);
}

unsigned int venc_hevc_level_for_size(unsigned int width, unsigned int height, unsigned int req)
{
	unsigned int ps = width * height, l;

	if (ps <= 552960)
		l = 90;		/* 3 */
	else if (ps <= 983040)
		l = 93;		/* 3.1 */
	else if (ps <= 2228224)
		l = 123;	/* 4.1, as vpud */
	else if (ps <= 8912896)
		l = 150;	/* 5, as vpud from 2560x1440 to 4096x2160 */
	else
		l = 153;	/* 5.1 */
	return req > l ? req : l;
}

static void write_vps(struct hevc_bw *w, const struct venc_hevc_hdr_params *p)
{
	bw_nal(w, 32);
	bw_u(w, 4, 0);		/* vps_video_parameter_set_id */
	bw_u(w, 1, 1);		/* vps_base_layer_internal_flag */
	bw_u(w, 1, 1);		/* vps_base_layer_available_flag */
	bw_u(w, 6, 0);		/* vps_max_layers_minus1 */
	bw_u(w, 3, 0);		/* vps_max_sub_layers_minus1 */
	bw_u(w, 1, 1);		/* vps_temporal_id_nesting_flag */
	bw_u(w, 16, 0xffff);
	bw_ptl(w, p);
	bw_u(w, 1, 0);		/* vps_sub_layer_ordering_info_present_flag */
	bw_ue(w, 1);		/* vps_max_dec_pic_buffering_minus1 */
	bw_ue(w, 0);		/* vps_max_num_reorder_pics */
	bw_ue(w, 0);		/* vps_max_latency_increase_plus1 */
	bw_u(w, 6, 0);		/* vps_max_layer_id */
	bw_ue(w, 0);		/* vps_num_layer_sets_minus1 */
	bw_u(w, 1, 0);		/* vps_timing_info_present_flag */
	bw_u(w, 1, 0);		/* vps_extension_flag */
	bw_trailing(w);
}

static void write_sps(struct hevc_bw *w, const struct venc_hevc_hdr_params *p)
{
	unsigned int cw = (p->width + 15) & ~15u, ch = (p->height + 15) & ~15u;

	bw_nal(w, 33);
	bw_u(w, 4, 0);		/* sps_video_parameter_set_id */
	bw_u(w, 3, 0);		/* sps_max_sub_layers_minus1 */
	bw_u(w, 1, 1);		/* sps_temporal_id_nesting_flag */
	bw_ptl(w, p);
	bw_ue(w, 0);		/* sps_seq_parameter_set_id */
	bw_ue(w, 1);		/* chroma_format_idc: 4:2:0 */
	bw_ue(w, cw);		/* pic_width_in_luma_samples */
	bw_ue(w, ch);		/* pic_height_in_luma_samples */
	bw_u(w, 1, 1);		/* conformance_window_flag */
	bw_ue(w, 0);		/* conf_win_left_offset */
	bw_ue(w, (cw - p->width) / 2);
	bw_ue(w, 0);		/* conf_win_top_offset */
	bw_ue(w, (ch - p->height) / 2);
	bw_ue(w, p->bit_depth == 10 ? 2 : 0);	/* bit_depth_luma_minus8 */
	bw_ue(w, p->bit_depth == 10 ? 2 : 0);	/* bit_depth_chroma_minus8 */
	bw_ue(w, 4);		/* log2_max_pic_order_cnt_lsb_minus4 */
	bw_u(w, 1, 1);		/* sps_sub_layer_ordering_info_present_flag */
	bw_ue(w, 1);		/* sps_max_dec_pic_buffering_minus1 */
	bw_ue(w, 0);		/* sps_max_num_reorder_pics */
	bw_ue(w, 0);		/* sps_max_latency_increase_plus1 */
	bw_ue(w, 1);		/* log2_min_luma_coding_block_size_minus3: 16 */
	bw_ue(w, 1);		/* log2_diff_max_min_luma_coding_block_size: CTB 32 */
	bw_ue(w, 1);		/* log2_min_luma_transform_block_size_minus2: 8 */
	bw_ue(w, 1);		/* log2_diff_max_min_luma_transform_block_size: 16 */
	bw_ue(w, 1);		/* max_transform_hierarchy_depth_inter */
	bw_ue(w, 0);		/* max_transform_hierarchy_depth_intra */
	bw_u(w, 1, 0);		/* scaling_list_enabled_flag */
	bw_u(w, 1, 0);		/* amp_enabled_flag */
	bw_u(w, 1, 1);		/* sample_adaptive_offset_enabled_flag */
	bw_u(w, 1, 0);		/* pcm_enabled_flag */
	bw_ue(w, 1);		/* num_short_term_ref_pic_sets */
	bw_ue(w, 1);		/* st_ref_pic_set(0): num_negative_pics */
	bw_ue(w, 0);		/* num_positive_pics */
	bw_ue(w, 0);		/* delta_poc_s0_minus1[0] */
	bw_u(w, 1, 1);		/* used_by_curr_pic_s0_flag[0] */
	bw_u(w, 1, 0);		/* long_term_ref_pics_present_flag */
	bw_u(w, 1, 1);		/* sps_temporal_mvp_enabled_flag */
	bw_u(w, 1, 1);		/* strong_intra_smoothing_enabled_flag */
	bw_u(w, 1, 1);		/* vui_parameters_present_flag */
	bw_u(w, 1, 1);		/* aspect_ratio_info_present_flag */
	bw_u(w, 8, 0);		/* aspect_ratio_idc: unspecified */
	bw_u(w, 1, 0);		/* overscan_info_present_flag */
	bw_u(w, 1, 1);		/* video_signal_type_present_flag */
	bw_u(w, 3, p->video_format);
	bw_u(w, 1, p->full_range);
	bw_u(w, 1, 1);		/* colour_description_present_flag */
	bw_u(w, 8, p->colour_primaries);
	bw_u(w, 8, p->transfer_characteristics);
	bw_u(w, 8, p->matrix_coefficients);
	bw_u(w, 1, 0);		/* chroma_loc_info_present_flag */
	bw_u(w, 1, 0);		/* neutral_chroma_indication_flag */
	bw_u(w, 1, 0);		/* field_seq_flag */
	bw_u(w, 1, 0);		/* frame_field_info_present_flag */
	bw_u(w, 1, 0);		/* default_display_window_flag */
	bw_u(w, 1, 1);		/* vui_timing_info_present_flag */
	bw_u(w, 32, 90000 / (p->fps ? p->fps : 30));	/* vui_num_units_in_tick */
	bw_u(w, 32, 90000);	/* vui_time_scale */
	bw_u(w, 1, 0);		/* vui_poc_proportional_to_timing_flag */
	bw_u(w, 1, 0);		/* vui_hrd_parameters_present_flag */
	bw_u(w, 1, 0);		/* bitstream_restriction_flag */
	bw_u(w, 1, 0);		/* sps_extension_present_flag */
	bw_trailing(w);
}

static void write_pps(struct hevc_bw *w)
{
	bw_nal(w, 34);
	bw_ue(w, 0);		/* pps_pic_parameter_set_id */
	bw_ue(w, 0);		/* pps_seq_parameter_set_id */
	bw_u(w, 1, 0);		/* dependent_slice_segments_enabled_flag */
	bw_u(w, 1, 0);		/* output_flag_present_flag */
	bw_u(w, 3, 0);		/* num_extra_slice_header_bits */
	bw_u(w, 1, 1);		/* sign_data_hiding_enabled_flag */
	bw_u(w, 1, 0);		/* cabac_init_present_flag */
	bw_ue(w, 0);		/* num_ref_idx_l0_default_active_minus1 */
	bw_ue(w, 0);		/* num_ref_idx_l1_default_active_minus1 */
	bw_se(w, 0);		/* init_qp_minus26 */
	bw_u(w, 1, 0);		/* constrained_intra_pred_flag */
	bw_u(w, 1, 0);		/* transform_skip_enabled_flag */
	bw_u(w, 1, 1);		/* cu_qp_delta_enabled_flag */
	bw_ue(w, 0);		/* diff_cu_qp_delta_depth */
	bw_se(w, 0);		/* pps_cb_qp_offset */
	bw_se(w, 0);		/* pps_cr_qp_offset */
	bw_u(w, 1, 0);		/* pps_slice_chroma_qp_offsets_present_flag */
	bw_u(w, 1, 0);		/* weighted_pred_flag */
	bw_u(w, 1, 0);		/* weighted_bipred_flag */
	bw_u(w, 1, 0);		/* transquant_bypass_enabled_flag */
	bw_u(w, 1, 0);		/* tiles_enabled_flag */
	bw_u(w, 1, 0);		/* entropy_coding_sync_enabled_flag */
	bw_u(w, 1, 1);		/* pps_loop_filter_across_slices_enabled_flag */
	bw_u(w, 1, 1);		/* deblocking_filter_control_present_flag */
	bw_u(w, 1, 1);		/* deblocking_filter_override_enabled_flag */
	bw_u(w, 1, 0);		/* pps_deblocking_filter_disabled_flag */
	bw_se(w, 0);		/* pps_beta_offset_div2 */
	bw_se(w, 0);		/* pps_tc_offset_div2 */
	bw_u(w, 1, 0);		/* pps_scaling_list_data_present_flag */
	bw_u(w, 1, 0);		/* lists_modification_present_flag */
	bw_ue(w, 3);		/* log2_parallel_merge_level_minus2 */
	bw_u(w, 1, 0);		/* slice_segment_header_extension_present_flag */
	bw_u(w, 1, 0);		/* pps_extension_present_flag */
	bw_trailing(w);
}

int venc_hevc_write_headers(const struct venc_hevc_hdr_params *p, unsigned char *buf, unsigned int cap)
{
	struct hevc_bw w = { .buf = buf, .cap = cap };

	write_vps(&w, p);
	write_sps(&w, p);
	write_pps(&w);
	return w.overflow ? -1 : (int)w.pos;
}
