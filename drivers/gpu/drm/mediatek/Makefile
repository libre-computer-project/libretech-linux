# SPDX-License-Identifier: GPL-2.0

mediatek-drm-y := mtk_crtc.o \
		  mtk_ddp_comp.o \
		  mtk_disp_aal.o \
		  mtk_disp_blender.o \
		  mtk_disp_ccorr.o \
		  mtk_disp_color.o \
		  mtk_disp_dither.o \
		  mtk_disp_exdma.o \
		  mtk_disp_gamma.o \
		  mtk_disp_merge.o \
		  mtk_disp_outproc.o \
		  mtk_disp_ovl.o \
		  mtk_disp_ovl_adaptor.o \
		  mtk_disp_ovlsys_adaptor.o \
		  mtk_disp_postmask.o \
		  mtk_disp_rdma.o \
		  mtk_disp_wdma.o \
		  mtk_drm_drv.o \
		  mtk_dsi.o \
		  mtk_dpi.o \
		  mtk_dp_intf_v2.o \
		  mtk_dvo.o \
		  mtk_ethdr.o \
		  mtk_mdp_rdma.o \
		  mtk_padding.o \
		  mtk_plane.o

obj-$(CONFIG_DRM_MEDIATEK) += mediatek-drm.o
obj-$(CONFIG_DRM_MEDIATEK_WB_V4L2) += mtk_wdma_wb_v4l2.o

obj-$(CONFIG_DRM_MEDIATEK_HDMI_COMMON) += mtk_hdmi_common.o
obj-$(CONFIG_DRM_MEDIATEK_HDMI) += mtk_cec.o
obj-$(CONFIG_DRM_MEDIATEK_HDMI) += mtk_hdmi.o
obj-$(CONFIG_DRM_MEDIATEK_HDMI) += mtk_hdmi_ddc.o
obj-$(CONFIG_DRM_MEDIATEK_HDMI_V2) += mtk_hdmi_v2.o
obj-$(CONFIG_DRM_MEDIATEK_HDMI_V2) += mtk_hdmi_ddc_v2.o

obj-$(CONFIG_DRM_MEDIATEK_DP) += mtk_dp.o
obj-$(CONFIG_DRM_MEDIATEK_DP) += mtk_dp_tx_v2.o
