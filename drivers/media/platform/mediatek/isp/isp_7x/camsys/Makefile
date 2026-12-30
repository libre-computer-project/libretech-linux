# SPDX-License-Identifier: GPL-2.0
mtk_camsys-y := mtk_cam.o mtk_cam-raw.o mtk_cam-pool.o mtk_cam-video.o \
		mtk_cam-ctrl.o mtk_cam-seninf-route.o mtk_cam-seninf-drv.o \
		mtk_cam-debug.o mtk_cam-raw_debug.o mtk_cam-feature.o \
		mtk_cam-timesync.o mtk_cam-plat-util.o \
		mtk_csi_phy_2_0/mtk_cam-seninf-hw_phy_2_0.o

ccflags-y += -DISP7_1 -I$(src) -I$(src)/mtk_csi_phy_2_0

obj-$(CONFIG_VIDEO_MTK_ISP_71_CAMSYS) += mtk_camsys.o
