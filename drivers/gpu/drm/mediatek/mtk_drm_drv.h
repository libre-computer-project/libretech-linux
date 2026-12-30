/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#ifndef MTK_DRM_DRV_H
#define MTK_DRM_DRV_H

#include <linux/io.h>
#include "mtk_ddp_comp.h"

#define MAX_CONNECTOR	2
#define DDP_COMPONENT_DRM_OVL_ADAPTOR (DDP_COMPONENT_ID_MAX + 1)
#define DDP_COMPONENT_DRM_OVLSYS_ADAPTOR0 (DDP_COMPONENT_DRM_OVL_ADAPTOR + 1)
#define DDP_COMPONENT_DRM_OVLSYS_ADAPTOR1 (DDP_COMPONENT_DRM_OVLSYS_ADAPTOR0 + 1)
#define DDP_COMPONENT_DRM_ID_MAX (DDP_COMPONENT_DRM_OVLSYS_ADAPTOR1 + 1)

enum mtk_crtc_path {
	CRTC_MAIN,
	CRTC_EXT,
	CRTC_THIRD,
	MAX_CRTC,
};

struct device;
struct device_node;
struct drm_crtc;
struct drm_device;
struct drm_fb_helper;
struct drm_property;
struct regmap;

struct mtk_drm_route {
	const unsigned int crtc_id;
	const unsigned int route_ddp;
};

struct mtk_mmsys_driver_data {
	const unsigned int *main_path;
	unsigned int main_len;
	const unsigned int *ext_path;
	unsigned int ext_len;
	const unsigned int *third_path;
	unsigned int third_len;
	const struct mtk_drm_route *conn_routes;
	unsigned int num_conn_routes;

	/*
	 * Writeback (WDMA) tap components. These bind to the main-path CRTC
	 * (their writeback connector attaches there) but are NOT part of the
	 * display pipe -- they are an opt-in OVL->WDMA fan-out, programmed only
	 * when a writeback job is queued, so the normal scanout path is
	 * untouched when idle.
	 */
	const unsigned int *wb_path;
	unsigned int wb_len;
	/* The main-path component whose output the tap copies (last blender) */
	unsigned int wb_src;
	/*
	 * The ext path can carry the tap too, copying wb_src_ext (its last
	 * blender): the writeback connector may then attach to either CRTC.
	 */
	bool wb_on_ext;
	unsigned int wb_src_ext;
	/*
	 * The tap can also copy another mmsys' CRTC, through the cross-system
	 * link (MT8188: vdosys1's MERGE5 into vdosys0's VPP_MERGE0 and on to
	 * WDMA0). wb_cross_src is the component on that CRTC's path the link
	 * leaves from, wb_cross_merge the merge here it enters through (a
	 * wb_path entry, so it binds here), and wb_cross_skew the pixels by
	 * which the link's frame leads the picture's: each frame starts with
	 * the previous picture's last wb_cross_skew pixels.
	 */
	bool wb_cross;
	unsigned int wb_cross_src;
	unsigned int wb_cross_merge;
	unsigned int wb_cross_skew;

	bool shadow_register;
	unsigned int mmsys_id;
	unsigned int mmsys_dev_num;

	u16 max_width;
	u16 min_width;
	u16 min_height;

	/* display registers come out of reset secure; ask TF-A to clear it */
	bool default_sec_mode;

	/*
	 * The main path spans several mmsys (MT8196): every mmsys holds one
	 * segment, and the segments joined in @main_order make one CRTC.
	 * all_drm_private[] is then indexed by mmsys_id.
	 */
	bool join_main_path;
	unsigned int main_order;
	/*
	 * With a joined main path, the ext segments joined in @main_order
	 * make a second CRTC that ends in @join_ext_output. A board that
	 * leaves that output's node disabled gets no ext path at all: the
	 * mmsys then drops its ext segment at probe.
	 */
	unsigned int join_ext_output;
};

struct mtk_drm_private {
	struct drm_device *drm;
	bool mtk_drm_bound;
	bool drm_master;
	/* a joined-path segment of async relays only: no component master */
	bool no_components;
	struct device *dev;
	struct device_node *mutex_node;
	struct device *mutex_dev;
	struct device *mmsys_dev;
	struct device_node *comp_node[DDP_COMPONENT_DRM_ID_MAX];
	struct mtk_ddp_comp ddp_comp[DDP_COMPONENT_DRM_ID_MAX];
	struct mtk_mmsys_driver_data *data;
	struct drm_atomic_commit *suspend_state;
	unsigned int mbox_index;
	struct mtk_drm_private **all_drm_private;
};

extern struct platform_driver mtk_disp_aal_driver;
extern struct platform_driver mtk_disp_blender_driver;
extern struct platform_driver mtk_disp_ccorr_driver;
extern struct platform_driver mtk_disp_color_driver;
extern struct platform_driver mtk_disp_dither_driver;
extern struct platform_driver mtk_disp_exdma_driver;
extern struct platform_driver mtk_disp_gamma_driver;
extern struct platform_driver mtk_disp_merge_driver;
extern struct platform_driver mtk_disp_outproc_driver;
extern struct platform_driver mtk_disp_ovl_adaptor_driver;
extern struct platform_driver mtk_disp_ovlsys_adaptor_driver;
extern struct platform_driver mtk_disp_ovl_driver;
extern struct platform_driver mtk_disp_postmask_driver;
extern struct platform_driver mtk_disp_rdma_driver;
extern struct platform_driver mtk_disp_wdma_driver;
extern struct platform_driver mtk_dpi_driver;
extern struct platform_driver mtk_dsi_driver;
extern struct platform_driver mtk_dvo_driver;
extern struct platform_driver mtk_dp_intf_v2_driver;
extern struct platform_driver mtk_ethdr_driver;
extern struct platform_driver mtk_mdp_rdma_driver;
extern struct platform_driver mtk_padding_driver;
#endif /* MTK_DRM_DRV_H */
