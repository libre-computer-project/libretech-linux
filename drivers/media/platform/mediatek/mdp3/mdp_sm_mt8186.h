/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * DRAFT -- MT8186 MDP3 <-> SCP shared-memory ABI, recovered by static
 * reverse engineering of linux-firmware mediatek/mt8186/scp.img
 * (419348 B). Vaddrs below: 0x0000xxxx = first LOAD segment (file 0x10000),
 * 0x1000xxxx = fourth LOAD segment (file 0x30000, R E code).
 *
 * Every field comment cites the firmware instruction that proves it.
 * "UNPROVEN" = inferred from the surrounding proven offsets / the size
 * equation, not seen accessed.
 *
 * Shape: this is the OLD (pre-upstream, MT8183-v1 era) "narrow" ABI --
 * u8 header counters, u16 widths/heights, 24-byte img_crop, 45-byte
 * subframe -- with MT8195-style per-engine data for RDMA/HDR/AAL/TDSHP/
 * COLOR and MT8183-style data for RSZ/WROT. IMG_MAX_SUBFRAMES = 14.
 */

#ifndef __MDP_SM_MT8186_H__
#define __MDP_SM_MT8186_H__

#include <linux/types.h>

#define IMG_MAX_HW_INPUTS_8186	3	/* 0x18c2e: index = (ptr-(fp+28))/46 < num_inputs */
#define IMG_MAX_HW_OUTPUTS_8186	4	/* 0x18cbe: outputs[] @+8, num_outputs @+24 */
#define IMG_MAX_PLANES_8186	3	/* UNPROVEN (size fits 3) */
#define IMG_MAX_COMPONENTS_8186	20	/* 0x18b60: num_components @ 20*1155 */
#define IMG_MAX_SUBFRAMES_8186	14	/* ctrls 23104..29880 = 14*484 */

/* ---------------- kernel -> SCP: frame parameters (510 B) ---------------- */

struct img_timeval_8186 {
	u32 tv_sec;
	u32 tv_usec;
} __packed;

struct img_addr_8186 {			/* UNPROVEN: same as kernel img_addr */
	u64 va;
	u32 pa;
	u32 iova;
} __packed;

struct tuning_addr_8186 {		/* UNPROVEN: same as kernel tuning_addr */
	u64 present;
	u32 pa;
	u32 iova;
} __packed;

struct img_sw_addr_8186 {
	u64 va;
	u32 pa;			/* 0x188cc..0x188e6: u32 LE at frameparam+494 */
} __packed;

struct img_crop_8186 {			/* 24 B */
	s16 left;		/* 0xd416: ldrb [out,#44..45], sxth */
	s16 top;		/* 0xd44a: ldrb [out,#46..47], sxth */
	u16 width;		/* 0xd45e: ldrb [out,#48..49] */
	u16 height;		/* 0xd462: ldrb [out,#50..51] */
	u32 left_subpix;	/* 0xd42c: u32 [out,#52..55] */
	u32 top_subpix;		/* 0xd45a: u32 [out,#56..59] */
	u32 width_subpix;	/* UNPROVEN @60 */
	u32 height_subpix;	/* UNPROVEN @64 (rotation proven @68) */
} __packed;

struct img_plane_format_8186 {		/* UNPROVEN: 6 B, fits 8..39 */
	u32 size;
	u16 stride;
} __packed;

struct img_pix_format_8186 {		/* 28 B */
	u16 width;		/* 0xd3ea: ldrb [out,#0..1] */
	u16 height;		/* 0xd3ee: ldrb [out,#2..3] */
	u32 colorformat;	/* 0xd3d8: u32 [out,#4..7]; 0xd41a input [in,#4] */
	u16 ycbcr_prof;		/* UNPROVEN @8 */
	struct img_plane_format_8186 plane_fmt[IMG_MAX_PLANES_8186]; /* UNPROVEN @10 */
} __packed;

struct img_image_buffer_8186 {		/* 44 B */
	struct img_pix_format_8186 format;
	u32 iova[IMG_MAX_PLANES_8186];	/* UNPROVEN @28 */
	u32 usage;		/* 0xd552: u32 [out,#40..43]; 0xd528 input [in,#40] */
} __packed;

struct img_input_8186 {			/* 46 B: 0x18c1c *0xe9bd37a7 (=1/23) after asr #1 */
	struct img_image_buffer_8186 buffer;
	u16 flags;		/* UNPROVEN @44 (size proven) */
} __packed;

struct img_output_8186 {		/* 72 B: 0xd77c..0xd784 mla 72; 0x18ca8 >>3 *1/9 */
	struct img_image_buffer_8186 buffer;
	struct img_crop_8186 crop;	/* @44 */
	s16 rotation;		/* 0xd3c2: ldrb [out,#68..69], cmp #90 / #270 */
	u16 flags;		/* 0xd496: ldrb [out,#70..71], tst #16 (sharpness) */
} __packed;

struct img_ipi_frameparam_8186 {	/* 510 B: 0x18960 mov r1,#510 (cache op) */
	u32 index;			/* UNPROVEN @0 */
	u32 frame_no;			/* UNPROVEN @4 */
	struct img_timeval_8186 timestamp; /* UNPROVEN @8 */
	u8 type;			/* 0xd712: ldrb [fp,#16] -> stream type switch @0xd530 */
	u8 state;			/* 0x18942: strb r3,[r4,#17] (status written back) */
	u8 num_inputs;			/* 0x18c2e: ldrb [lr,#18] bounds input index */
	u8 num_outputs;			/* 0xd730: ldrb [r3,#19] output loop count */
	u64 drv_data;			/* UNPROVEN @20 (span 20..27 forced by inputs@28) */
	struct img_input_8186 inputs[IMG_MAX_HW_INPUTS_8186];	/* @28: 0xd75c add fp,r2,#28 */
	struct img_output_8186 outputs[IMG_MAX_HW_OUTPUTS_8186]; /* @166: 0xd77c add r9,r3,#166 */
	struct tuning_addr_8186 tuning_data;	/* UNPROVEN @454 */
	struct img_addr_8186 subfrm_data;	/* UNPROVEN @470 */
	struct img_sw_addr_8186 config_data;	/* @486: pa read @494 (0x188cc) */
	struct img_sw_addr_8186 self_data;	/* @498: UNPROVEN content, tail to 510 */
} __packed;

/* ---------------- SCP -> kernel: config (59768 B) ---------------- */

struct img_region_8186 {		/* 8 B */
	s16 left;
	s16 right;
	s16 top;
	s16 bottom;
} __packed;

struct img_offset_8186 {		/* 12 B */
	s16 left;
	s16 top;
	u32 left_subpix;
	u32 top_subpix;
} __packed;

struct img_comp_frame_8186 {		/* 37 B, comp+28 */
	u8 flags;		/* comp+28: bit0 output_disable (0xcdf6 bfi), bit1 bypass (0xce0e bfi) */
	u16 in_width;		/* UNPROVEN @29 */
	u16 in_height;		/* UNPROVEN @31 */
	u16 out_width;		/* UNPROVEN @33 */
	u16 out_height;		/* UNPROVEN @35 */
	struct img_crop_8186 crop;	/* @37: 0xce1e left, 0xce34 top, 0xce4a width, 0xce66 height */
	u16 in_total_width;	/* UNPROVEN @61 */
	u16 out_total_width;	/* UNPROVEN @63 (subfrms proven @65) */
} __packed;

struct img_comp_subfrm_8186 {		/* 45 B: 0xad20 movs r4,#45; 0x184fa mov fp,#45 */
	u8 tile_disable;	/* 0xad2e..0xad36: bit0 of byte comp+65 */
	struct img_region_8186 in;	/* 0xadac..0xadea: s16 @66,68,70,72 */
	struct img_region_8186 out;	/* 0xadf6..0xae32: s16 @74..80 */
	struct img_offset_8186 luma;	/* 0xae3e..0xae96: s16 @82,84, u32 @86,90 */
	struct img_offset_8186 chroma;	/* 0xaea2..0xaefa: s16 @94,96, u32 @98,102 */
	s16 out_vertical;	/* 0x186ca: strb [sub,#106/107] */
	s16 out_horizontal;	/* 0x186de: strb [sub,#108/109] */
} __packed;

/* RDMA: 8195 header (first 15 words), 8183 subframe. 452 B. Code: seg4 */
struct mdp_rdma_subfrm_8186 {		/* 28 B: 0x10005712 movs r2,#28; mla */
	u32 offset[IMG_MAX_PLANES_8186];	/* 0x10005722..0x1000579a: @759,763,767 */
	u32 offset_0_p;		/* 0x1000589e: @771 */
	u32 src;		/* 0x100057ae: @775 */
	u32 clip;		/* 0x100057e0: @779 */
	u32 clip_ofst;		/* 0x10005810: @783 */
} __packed;

struct mdp_rdma_data_8186 {
	u32 src_ctrl;		/* 0x1000f300: @699 */
	u32 comp_ctrl;		/* 0x1000f38e: @703 (name UNPROVEN, slot proven) */
	u32 control;		/* 0x1000f3b0: @707 */
	u32 iova[IMG_MAX_PLANES_8186];	/* 0x1000f3ca/3e6/402: @711,715,719 */
	u32 iova_end[IMG_MAX_PLANES_8186]; /* 0x1000f426/446/466: iova+size @723..731 */
	u32 mf_bkgd;		/* 0x1000f480: @735 */
	u32 mf_bkgd_in_pxl;	/* 0x1000f370: @739 */
	u32 sf_bkgd;		/* 0x1000f49e: @743 */
	u32 ufo_dec_y;		/* 0x1000f326: @747 */
	u32 ufo_dec_c;		/* 0x1000f344: @751 */
	u32 transform;		/* 0x1000f4c4: @755 */
	struct mdp_rdma_subfrm_8186 subfrms[IMG_MAX_SUBFRAMES_8186];
} __packed;

/* RSZ: identical to mdp_rsz_data_8183. 184 B */
struct mdp_rsz_subfrm_8186 {		/* 12 B: 0xa952 movs r6,#12; mla */
	u32 control2;		/* 0xa968: @715 */
	u32 src;		/* 0xa974: @719 */
	u32 clip;		/* 0xa992: @723 */
} __packed;

struct mdp_rsz_data_8186 {
	u32 coeff_step_x;	/* 0xa77a: @699 */
	u32 coeff_step_y;	/* 0xa802: @703 */
	u32 control1;		/* 0xa852: @707 */
	u32 control2;		/* UNPROVEN @711 (subfrms proven @715) */
	struct mdp_rsz_subfrm_8186 subfrms[IMG_MAX_SUBFRAMES_8186];
} __packed;

/* WROT: identical to mdp_wrot_data_8183. 432 B. Code: seg4 */
struct mdp_wrot_subfrm_8186 {		/* 28 B: 0x10015c6c movs r1,#28; mla */
	u32 offset[IMG_MAX_PLANES_8186];	/* 0x10015c7e..0x10015cb6: @739,743,747 */
	u32 src;		/* 0x10015cca: @751 */
	u32 clip;		/* 0x10015cf4: @755 */
	u32 clip_ofst;		/* 0x10015d1e: @759 */
	u32 main_buf;		/* 0x10015ebe: @763 */
} __packed;

struct mdp_wrot_data_8186 {
	u32 iova[IMG_MAX_PLANES_8186];	/* 0x1000f7ae/7ce/7ec: @699,703,707 */
	u32 control;		/* 0x1000f824: @711 */
	u32 stride[IMG_MAX_PLANES_8186];	/* 0x1000f842/860/87e: @715,719,723 */
	u32 mat_ctrl;		/* 0x1000f8a0: @727 */
	u32 fifo_test;		/* 0x1000f8ba: @731 */
	u32 filter;		/* UNPROVEN @735 (subfrms proven @739) */
	struct mdp_wrot_subfrm_8186 subfrms[IMG_MAX_SUBFRAMES_8186];
} __packed;

/* TDSHP: = mdp_tdshp_data_8195 with 14 subframes. 284 B */
struct mdp_tdshp_subfrm_8186 {		/* 20 B: 0xaa00 movs r1,#20; mla */
	u32 src;		/* 0xaa1e: @703 */
	u32 clip;		/* 0xaa76: @707 */
	u32 clip_ofst;		/* 0xaa48: @711 */
	u32 hist_cfg_0;		/* 0xaab2: @715 */
	u32 hist_cfg_1;		/* 0xaade: @719 */
} __packed;

struct mdp_tdshp_data_8186 {
	u32 cfg;		/* 0xa9dc: @699 */
	struct mdp_tdshp_subfrm_8186 subfrms[IMG_MAX_SUBFRAMES_8186];
} __packed;

/* HDR: = mdp_hdr_data_8195 with 14 subframes. 456 B (largest member) */
struct mdp_hdr_subfrm_8186 {		/* 32 B: 0xa31a add r2,r1,r7,lsl #5 */
	u32 win_size;		/* 0xa322: @707 */
	u32 src;		/* 0xa34e: @711 */
	u32 clip_ofst0;		/* 0xa388: @715 */
	u32 clip_ofst1;		/* 0xa3ae/0xa37c: @719 */
	u32 hist_ctrl_0;	/* 0xa3d4: @723 */
	u32 hist_ctrl_1;	/* 0xa3f4: @727 */
	u32 hdr_top;		/* 0xa432: @731 */
	u32 hist_addr;		/* 0xa444: @735 */
} __packed;

struct mdp_hdr_data_8186 {
	u32 top;		/* UNPROVEN name @699 */
	u32 relay;		/* 0xa2ec: @703 = 1 (relay) */
	struct mdp_hdr_subfrm_8186 subfrms[IMG_MAX_SUBFRAMES_8186];
} __packed;

/* AAL: = mdp_aal_data_8195 with 14 subframes. 176 B */
struct mdp_aal_subfrm_8186 {		/* 12 B: 0xa502 movs r1,#12; mla */
	u32 src;		/* 0xa51c: @707 */
	u32 clip;		/* 0xa578: strb [r4+704,#7] = @711 */
	u32 clip_ofst;		/* 0xa54e: strb [r4+712,#3] = @715 */
} __packed;

struct mdp_aal_data_8186 {
	u32 cfg_main;		/* 0xa4bc: @699 */
	u32 cfg;		/* 0xa4e6: @703 */
	struct mdp_aal_subfrm_8186 subfrms[IMG_MAX_SUBFRAMES_8186];
} __packed;

/* COLOR: = mdp_color_data_8195 with 14 subframes. 116 B */
struct mdp_color_subfrm_8186 {		/* 8 B: 0xa5d4 add r3,r3,r1,lsl #3 */
	u32 in_hsize;		/* 0xa5e8: @703 */
	u32 in_vsize;		/* 0xa5dc: @707 */
} __packed;

struct mdp_color_data_8186 {
	u32 start;		/* 0xa5aa: @699 */
	struct mdp_color_subfrm_8186 subfrms[IMG_MAX_SUBFRAMES_8186];
} __packed;

struct img_compparam_8186 {		/* 1155 B: 0x18bd4 movw r2,#1155; mul */
	u16 type;		/* 0x18bf4: comp+0 <- engine u16 [+8] */
	u16 id;			/* 0x18c02: comp+2 <- engine u16 [+0] */
	u32 input;		/* 0x18c3a: comp+4, input index */
	u32 outputs[IMG_MAX_HW_OUTPUTS_8186];	/* 0x18cca: comp+8+4*i */
	u32 num_outputs;	/* 0x18c72: comp+24 */
	struct img_comp_frame_8186 frame;	/* @28 */
	struct img_comp_subfrm_8186 subfrms[IMG_MAX_SUBFRAMES_8186]; /* @65 */
	u32 num_subfrms;	/* 0xaf60: comp+695 */
	union {				/* @699: every engine writer starts at 699 */
		struct mdp_rdma_data_8186 rdma;
		struct mdp_rsz_data_8186 rsz;
		struct mdp_wrot_data_8186 wrot;
		struct mdp_tdshp_data_8186 tdshp;
		struct mdp_hdr_data_8186 hdr;
		struct mdp_aal_data_8186 aal;
		struct mdp_color_data_8186 color;
	};
} __packed;

struct img_mux_8186 {			/* 12 B: 0x164d0 movs r2,#12; mla */
	u32 reg;		/* 0x164e4: @+0 */
	u32 value;		/* 0x16502: @+4 */
	u32 subsys_id;		/* 0x1651c: @+8 (= 6) */
} __packed;

struct img_mmsys_ctrl_8186 {		/* 484 B: 0x164b0 mov r7,#484 */
	struct img_mux_8186 sets[IMG_MAX_COMPONENTS_8186 * 2];
	u32 num_sets;		/* 0x1666c: ctrls+480 (cfg+23584) */
} __packed;

/*
 * One path's config: 29884 B. The firmware cache-maintains 59768 B
 * (0x1896c movw r1,#59768) = 2 x 29884, i.e. room for two paths; the
 * FRAME path seen writes only the first (config pointer r6 fixed,
 * 0x189ec..0x18b38).
 */
struct img_config_8186 {
	struct img_compparam_8186 components[IMG_MAX_COMPONENTS_8186]; /* @0 */
	u32 num_components;	/* 0x18b60: cfg+0x5a3c (23100) */
	struct img_mmsys_ctrl_8186 ctrls[IMG_MAX_SUBFRAMES_8186]; /* @23104: 0x164bc */
	u32 num_subfrms;	/* 0x18ba8: cfg+0x74b8 (29880) */
} __packed;

#define IMG_CONFIG_8186_FW_SYNC	59768	/* bytes the firmware syncs: 2 configs */

#endif /* __MDP_SM_MT8186_H__ */
