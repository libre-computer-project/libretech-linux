/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 */

#ifndef __MESON_DRV_H
#define __MESON_DRV_H

#include <linux/device.h>
#include <linux/of.h>
#include <linux/regmap.h>

struct clk;
struct drm_crtc;
struct drm_device;
struct drm_plane;
struct drm_writeback_connector;
struct meson_drm;
struct meson_afbcd_ops;
struct twod_kclient;

enum vpu_compatible {
	VPU_COMPATIBLE_GXBB = 0,
	VPU_COMPATIBLE_GXL  = 1,
	VPU_COMPATIBLE_GXM  = 2,
	VPU_COMPATIBLE_G12A = 3,
	VPU_COMPATIBLE_A9   = 4,
};

enum {
	MESON_ENC_CVBS = 0,
	MESON_ENC_HDMI,
	MESON_ENC_DSI,
	MESON_ENC_LAST,
};

struct meson_drm_match_data {
	enum vpu_compatible compat;
	struct meson_afbcd_ops *afbcd_ops;
};

struct meson_drm_soc_limits {
	unsigned long long max_hdmi_phy_freq;
};

struct meson_drm {
	struct device *dev;
	enum vpu_compatible compat;
	/*
	 * Largest htotal/vtotal the encoder's 13-bit ENCP counters take (8192), on
	 * SoCs where that and the 4096-wide CEA VICs were measured (SM1); 0 keeps
	 * the 4096-active cap and the VIC table without VIC 98-102.
	 */
	unsigned int venc_max_total;
	void __iomem *io_base;
	struct regmap *hhi;	/* NULL on A9 */
	int vsync_irq;

	/* A9: the pixel clock path, which older SoCs have in HHI (meson_vclk.c) */
	struct clk *vclk;
	unsigned long vpu_rate;
	struct clk *enc_clk;

	/*
	 * vclk2 as the clock framework left it, kept while CVBS has it
	 * (G12A and later, where MIPI DSI shares it): meson_vclk.c.
	 */
	struct {
		bool saved;
		u32 viid_clk_cntl;
		u32 viid_clk_div;
	} cvbs_vclk2;

	struct meson_canvas *canvas;	/* NULL on A9 */
	u8 canvas_id_osd1;
	u8 canvas_id_osd2;
	u8 canvas_id_osd3;
	u8 canvas_id_vd1_0;
	u8 canvas_id_vd1_1;
	u8 canvas_id_vd1_2;
	u8 canvas_id_vd2_0;
	u8 canvas_id_vd2_1;
	u8 canvas_id_vd2_2;

	struct drm_device *drm;
	struct drm_crtc *crtc;
	struct drm_plane *primary_plane;
	struct drm_plane *overlay_plane;
	struct drm_plane *overlay2_plane;
	struct drm_plane *osd3_plane;
	struct drm_plane *cursor_plane;	/* A9: OSD2 */
	void *encoders[MESON_ENC_LAST];
	struct drm_writeback_connector *writeback;
	struct twod_kclient *ge2d;	/* the writeback's handle on GE2D's engine */

	const struct meson_drm_soc_limits *limits;

	/* Components Data */
	struct {
		bool osd1_enabled;
		bool osd1_interlace;
		bool osd1_commit;
		bool osd1_afbcd;
		/* GXL/GXM: re-arm the OSD1 matrix enable once OSD1 scans (meson_viu_load_matrix()) */
		bool osd1_matrix_rearm;
		uint32_t osd1_ctrl_stat;
		uint32_t osd1_ctrl_stat2;
		uint32_t osd1_blk0_cfg[5];
		uint32_t osd1_blk1_cfg4;
		uint32_t osd1_blk2_cfg4;
		uint32_t osd1_addr;
		uint32_t osd1_stride;
		uint32_t osd1_height;
		uint32_t osd1_width;
		uint32_t osd_sc_ctrl0;
		uint32_t osd_sc_i_wh_m1;
		uint32_t osd_sc_o_h_start_end;
		uint32_t osd_sc_o_v_start_end;
		uint32_t osd_sc_v_ini_phase;
		uint32_t osd_sc_v_phase_step;
		uint32_t osd_sc_h_ini_phase;
		uint32_t osd_sc_h_phase_step;
		uint32_t osd_sc_h_ctrl0;
		uint32_t osd_sc_v_ctrl0;
		uint32_t osd_blend_din0_scope_h;
		uint32_t osd_blend_din0_scope_v;
		uint32_t osb_blend0_size;
		uint32_t osb_blend1_size;

		/* Plane z-order (raw zpos property values). osd1/osd2 drive the
		 * OSD-blender REORDER (stage 1); vd1/vd2 + the OSDs drive the VPP
		 * post-blend port assignment (stage 2). G12A commit path only. */
		uint32_t osd1_zpos;
		uint32_t osd2_zpos;
		uint32_t osd3_zpos;
		uint32_t vd1_zpos;
		uint32_t vd2_zpos;

		/* A9: OSD1 and OSD2 */
		struct meson_a9_osd {
			u32 ctrl_stat;
			u32 ctrl_stat2;
			u32 blk0_cfg[3];
			u32 addr;
			u32 stride;
			u32 scope_h;
			u32 scope_v;
			bool premult;
		} a9_osd[2];

		bool osd2_enabled;
		bool osd2_commit;
		bool osd2_afbcd;
		uint32_t osd2_ctrl_stat;
		uint32_t osd2_ctrl_stat2;
		uint32_t osd2_blk0_cfg[5];
		uint32_t osd2_blk1_cfg4;
		uint32_t osd2_blk2_cfg4;
		uint32_t osd2_addr;
		uint32_t osd2_stride;
		uint32_t osd2_height;
		uint32_t osd2_width;
		uint32_t osd_blend_din1_scope_h;
		uint32_t osd_blend_din1_scope_v;
		uint32_t osd2_bld_h_scope;	/* VPP-level OSD2 blend output window */
		uint32_t osd2_bld_v_scope;
		uint32_t osd2_sc_ctrl0;
		uint32_t osd2_sc_i_wh_m1;
		uint32_t osd2_sc_o_h_start_end;
		uint32_t osd2_sc_o_v_start_end;
		uint32_t osd2_sc_v_ctrl0;
		uint32_t osd2_sc_v_phase_step;
		uint32_t osd2_sc_v_ini_phase;
		uint32_t osd2_sc_h_ctrl0;
		uint32_t osd2_sc_h_phase_step;
		uint32_t osd2_sc_h_ini_phase;

		/* OSD3: third OSD overlay plane (G12A/G12B/SM1, unscaled) */
		bool osd3_enabled;
		bool osd3_commit;
		bool osd3_afbcd;
		uint32_t osd3_ctrl_stat;
		uint32_t osd3_ctrl_stat2;
		uint32_t osd3_blk0_cfg[5];
		uint32_t osd3_blk1_cfg4;
		uint32_t osd3_blk2_cfg4;
		uint32_t osd3_addr;
		uint32_t osd3_stride;
		uint32_t osd3_height;
		uint32_t osd3_width;
		uint32_t osd_blend_din2_scope_h;
		uint32_t osd_blend_din2_scope_v;

		bool vd1_enabled;
		bool vd1_commit;
		/* VD1 source YCbCr: drm_color_encoding * 2 + drm_color_range (G12A+) */
		unsigned int vd1_csc;
		bool vd1_afbc;
		unsigned int vd1_planes;
		uint32_t vd1_if0_gen_reg;
		uint32_t vd1_if0_luma_x0;
		uint32_t vd1_if0_luma_y0;
		uint32_t vd1_if0_chroma_x0;
		uint32_t vd1_if0_chroma_y0;
		uint32_t vd1_if0_repeat_loop;
		uint32_t vd1_if0_luma0_rpt_pat;
		uint32_t vd1_if0_chroma0_rpt_pat;
		uint32_t vd1_range_map_y;
		uint32_t vd1_range_map_cb;
		uint32_t vd1_range_map_cr;
		uint32_t viu_vd1_fmt_w;
		uint32_t vd1_if0_canvas0;
		uint32_t vd1_if0_gen_reg2;
		uint32_t viu_vd1_fmt_ctrl;
		uint32_t vd1_addr0;
		uint32_t vd1_addr1;
		uint32_t vd1_addr2;
		uint32_t vd1_stride0;
		uint32_t vd1_stride1;
		uint32_t vd1_stride2;
		uint32_t vd1_height0;
		uint32_t vd1_height1;
		uint32_t vd1_height2;
		uint32_t vd1_afbc_mode;
		uint32_t vd1_afbc_en;
		uint32_t vd1_afbc_head_addr;
		uint32_t vd1_afbc_body_addr;
		uint32_t vd1_afbc_conv_ctrl;
		uint32_t vd1_afbc_dec_def_color;
		uint32_t vd1_afbc_vd_cfmt_ctrl;
		uint32_t vd1_afbc_vd_cfmt_w;
		uint32_t vd1_afbc_vd_cfmt_h;
		uint32_t vd1_afbc_mif_hor_scope;
		uint32_t vd1_afbc_mif_ver_scope;
		uint32_t vd1_afbc_size_out;
		uint32_t vd1_afbc_pixel_hor_scope;
		uint32_t vd1_afbc_pixel_ver_scope;
		uint32_t vd1_afbc_size_in;
		uint32_t vpp_pic_in_height;
		uint32_t vpp_postblend_vd1_h_start_end;
		uint32_t vpp_postblend_vd1_v_start_end;
		uint32_t vpp_hsc_region12_startp;
		uint32_t vpp_hsc_region34_startp;
		uint32_t vpp_hsc_region4_endp;
		uint32_t vpp_hsc_start_phase_step;
		uint32_t vpp_hsc_region1_phase_slope;
		uint32_t vpp_hsc_region3_phase_slope;
		uint32_t vpp_line_in_length;
		uint32_t vpp_preblend_h_size;
		uint32_t vpp_vsc_region12_startp;
		uint32_t vpp_vsc_region34_startp;
		uint32_t vpp_vsc_region4_endp;
		uint32_t vpp_vsc_start_phase_step;
		uint32_t vpp_vsc_ini_phase;
		uint32_t vpp_vsc_phase_ctrl;
		uint32_t vpp_hsc_phase_ctrl;
		uint32_t vpp_blend_vd2_h_start_end;
		uint32_t vpp_blend_vd2_v_start_end;

		/* VD2: independent second video overlay plane */
		bool vd2_enabled;
		bool vd2_commit;
		unsigned int vd2_planes;
		uint32_t vd2_if0_gen_reg;
		uint32_t vd2_if0_gen_reg2;
		uint32_t vd2_if0_canvas0;
		uint32_t viu_vd2_fmt_ctrl;
		uint32_t viu_vd2_fmt_w;
		uint32_t vd2_if0_luma_x0;
		uint32_t vd2_if0_luma_y0;
		uint32_t vd2_if0_chroma_x0;
		uint32_t vd2_if0_chroma_y0;
		uint32_t vd2_if0_repeat_loop;
		uint32_t vd2_if0_luma0_rpt_pat;
		uint32_t vd2_if0_chroma0_rpt_pat;
		uint32_t vd2_addr0;
		uint32_t vd2_addr1;
		uint32_t vd2_addr2;
		uint32_t vd2_stride0;
		uint32_t vd2_stride1;
		uint32_t vd2_stride2;
		uint32_t vd2_height0;
		uint32_t vd2_height1;
		uint32_t vd2_height2;
		uint32_t vd2_dst_h_start_end;
		uint32_t vd2_dst_v_start_end;

		/* VD2's own scaler (G12A+); vd2_sc_misc carries its enables */
		uint32_t vd2_hdr_in_size;
		uint32_t vd2_hsc_region34_startp;
		uint32_t vd2_hsc_region4_endp;
		uint32_t vd2_hsc_start_phase_step;
		uint32_t vd2_hsc_phase_ctrl;
		uint32_t vd2_vsc_region34_startp;
		uint32_t vd2_vsc_region4_endp;
		uint32_t vd2_vsc_start_phase_step;
		uint32_t vd2_vsc_ini_phase;
		uint32_t vd2_vsc_phase_ctrl;
		uint32_t vd2_sc_misc;

		/* A9: VD2 reads its buffer linearly and has a matrix into RGB */
		uint32_t vd2_if0_gen_reg3;
		bool vd2_hsc_soft;
		bool vd2_vsc_soft;
		const int *vd2_mtx_coef;
		const int *vd2_mtx_preoff;

		/* VD2 AFBC (AFBC-002), mirror of the vd1_afbc_* state */
		bool vd2_afbc;
		uint32_t vd2_afbc_mode;
		uint32_t vd2_afbc_en;
		uint32_t vd2_afbc_head_addr;
		uint32_t vd2_afbc_body_addr;
		uint32_t vd2_afbc_conv_ctrl;
		uint32_t vd2_afbc_dec_def_color;
		uint32_t vd2_afbc_vd_cfmt_ctrl;
		uint32_t vd2_afbc_vd_cfmt_w;
		uint32_t vd2_afbc_vd_cfmt_h;
		uint32_t vd2_afbc_mif_hor_scope;
		uint32_t vd2_afbc_mif_ver_scope;
		uint32_t vd2_afbc_size_out;
		uint32_t vd2_afbc_pixel_hor_scope;
		uint32_t vd2_afbc_pixel_ver_scope;
		uint32_t vd2_afbc_size_in;

		/*
		 * Colour-management state cache (audit #6/#7/#8/#9/#10). The
		 * active CTM/gamma LUT are cached here -- not read back from
		 * drm_crtc_state, which the vsync IRQ must never touch
		 * unlocked (#26) -- so they can be:
		 *   - written by the vsync IRQ instead of synchronously from
		 *     atomic_flush, deferred like every other register in
		 *     this driver (#8);
		 *   - reapplied after meson_viu_osd1_reset() rewrites the
		 *     EOTF matrix to bypass (#6, GXL/GXM only);
		 *   - reapplied after meson_viu_init() runs at probe/resume,
		 *     when hardware is neutral again but drm_crtc_state /
		 *     the user's last CTM/gamma still report the old values
		 *     (#10).
		 * Protected by priv->drm->event_lock -- see meson_crtc.c
		 * atomic_flush (writer) and meson_crtc_irq (reader), #26.
		 */
		bool cm_commit;		/* pending write, consumed by the vsync IRQ */
		bool cm_ctm_active;	/* false: EOTF matrix bypassed */
		int cm_ctm_coeffs[10];	/* must match EOTF_COEFF_SIZE in meson_viu.c */
		s64 cm_ctm_q16[9];	/* the CTM in signed Q16, for the G12A+ post matrix */
		bool cm_gamma_active;	/* false: L_GAMMA disabled */
		unsigned int cm_gamma_size;
		u16 cm_gamma_r[256];
		u16 cm_gamma_g[256];
		u16 cm_gamma_b[256];
	} viu;

	struct {
		unsigned int current_mode;
		bool hdmi_repeat;
		bool venc_repeat;
		bool hdmi_use_enci;

		/* VENC test-pattern-generator debugfs state (audit #25): the
		 * ENCP_VIDEO_MODE_ADV bit3 gate value saved when the TPG is
		 * turned on, so "off" can restore exactly that value instead
		 * of force-setting bit3. */
		bool tpg_active;
		u32 tpg_saved_mode_adv;
	} venc;

	/*
	 * The HDMI TX glue's FreeSync InfoFrame update, for a VRR toggle that
	 * needs no modeset. meson_dw_hdmi is its own module, so it registers
	 * this at bind and clears it at unbind; NULL without it. The CRTC
	 * calls it from atomic_flush and atomic_disable, where it may sleep.
	 * @min_hz/@max_hz are the range the VRR loop will drive, not the
	 * sink's; they are ignored when @on is false.
	 */
	struct {
		void (*update)(void *ctx, bool on, u16 min_hz, u16 max_hz);
		void *ctx;
	} hdmi_freesync;

	struct {
		dma_addr_t addr_dma;
		uint32_t *addr;
		unsigned int offset;
	} rdma;

	struct {
		struct meson_afbcd_ops *ops;
		u64 modifier;
		u32 format;
		u64 modifier2;
		u32 format2;
		u32 aligned_height2;
		u64 modifier3;
		u32 format3;
		u32 aligned_height3;
		u32 aligned_height;
	} afbcd;
};

static inline int meson_vpu_is_compatible(struct meson_drm *priv,
					  enum vpu_compatible family)
{
	return priv->compat == family;
}

#endif /* __MESON_DRV_H */
