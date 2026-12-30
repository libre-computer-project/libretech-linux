# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -DIMGSYS_VER_ISP71 -DIMGSYS_WPE_NUM=2 -DIMGSYS_TRAW_NUM=2
ccflags-y += -I$(src)

mtk_imgsys-y := mtk_imgsys-debug.o \
	mtk_imgsys-dev.o \
	mtk_imgsys-sys.o \
	mtk_imgsys-v4l2.o \
	mtk_imgsys-cmdq.o \
	mtk_imgsys-of.o \
	mtk_imgsys-formats.o \
	mtk_imgsys-scp.o \
	modules/mtk_imgsys-dip.o \
	modules/mtk_imgsys-traw.o \
	modules/mtk_imgsys-pqdip.o \
	modules/mtk_imgsys-wpe.o \
	modules/mtk_imgsys-adl.o \
	modules/mtk_imgsys-me.o

obj-$(CONFIG_VIDEO_MTK_ISP_71_IMGSYS) += mtk_imgsys.o
