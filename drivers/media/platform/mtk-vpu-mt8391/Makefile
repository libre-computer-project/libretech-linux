# SPDX-License-Identifier: GPL-2.0-only
#
# Vendor MT8189 / MT8391 /dev/vcu provider, imported from the MediaTek AIoT
# mtk-vcu-driver repo, branch mtk-v6.6-mt8391 (7559663). Flags mirror that
# repo's out-of-tree Makefile.

obj-$(CONFIG_VIDEO_MEDIATEK_VCU_MT8391) += mtk-vcu-mt8391.o
mtk-vcu-mt8391-y := mtk_vcu.o mtk_vcodec_mem.o

ccflags-y += -include $(src)/../mtk-vcodec-mt8391/mtk_vcodec_mt8391_rename.h
ccflags-y += -DCONFIG_VIDEO_MEDIATEK_VCU
ccflags-y += -DDEFAULT_SYMBOL_NAMESPACE=\"MTK_VCU_MT8391\"
ccflags-y += -Wno-enum-conversion
# the probe prints a build stamp
ccflags-y += -Wno-error=date-time
ccflags-y += -I$(src)
# mtk_vcu_controls.h: the mt8391 uapi copy kept in this dir, ahead of the
# global include/uapi/linux/mtk_vcu_controls.h (the MT8365 stack's version).
ccflags-y += -I$(src)/external_include/uapi
ccflags-y += -I$(src)/external_include/uapi/linux
