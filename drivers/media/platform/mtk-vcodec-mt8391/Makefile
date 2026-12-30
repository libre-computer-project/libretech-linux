# SPDX-License-Identifier: GPL-2.0-only
#
# Vendor MT8189 / MT8391 V4L2 decoder and encoder over the VCU, imported from
# the MediaTek AIoT mtk-vcodec-driver repo, branch mtk-v6.6-mt8391 (ad4e684).
# Object lists and flags mirror that repo's out-of-tree Makefile for
# MTK_PLATFORM_VER=v2 / MTK_IOT_PLATFORM=mt8391 with the VCU transport.

obj-$(CONFIG_VIDEO_MEDIATEK_VCODEC_MT8391) += mtk-vcodec-common-mt8391.o \
					      mtk-vcodec-dec-v2-mt8391.o \
					      mtk-vcodec-enc-v2-mt8391.o

mtk-vcodec-common-mt8391-y := mtk_vcodec_intr.o \
			      mtk_vcodec_util.o \
			      mtk_vcodec_fence.o \
			      mtk_vcodec_trace.o

mtk-vcodec-dec-v2-mt8391-y := v2/mtk_vcodec_dec_pm_plat.o \
			      v2/vcodec_dvfs.o \
			      mtk_vcodec_dec_drv.o \
			      vdec_drv_if.o \
			      mtk_vcodec_dec.o \
			      mtk_vcodec_dec_pm.o \
			      mtk_vcodec_dec_slc.o \
			      v2/mtk_sub_pm.o \
			      vdec/vdec_common_if.o \
			      vdec/vdec_vcu_if.o

mtk-vcodec-enc-v2-mt8391-y := v2/mtk_vcodec_enc_pm_plat.o \
			      v2/vcodec_dvfs.o \
			      mtk_vcodec_enc_drv.o \
			      venc_drv_if.o \
			      mtk_vcodec_enc.o \
			      mtk_vcodec_enc_pm.o \
			      venc/venc_common_if.o \
			      venc/venc_vcu_if.o

ccflags-y += -include $(src)/mtk_vcodec_mt8391_rename.h
ccflags-y += -DCONFIG_VIDEO_MEDIATEK_VCU
ccflags-y += -DCONFIG_VIDEO_MEDIATEK_VCODEC_v2
ccflags-y += -DDEFAULT_SYMBOL_NAMESPACE=\"MTK_VCODEC_MT8391\"
ccflags-y += -DVDEC_USE_SBLC=0
ccflags-y += -DGIT_COMMIT_HASH_STR=\"ad4e684\"
ccflags-y += -DGIT_COMMIT_TIME_STR=\"2026-05-28\"
ccflags-y += -Wno-error=unused-variable
# the probe prints a build stamp
ccflags-y += -Wno-error=date-time
ccflags-y += -I$(src)
ccflags-y += -I$(src)/external_include
ccflags-y += -I$(src)/external_include/mtk-vcu-mt8391
ccflags-y += -I$(src)/external_include/iommu
# mtk_vcu_controls.h: the mt8391 uapi copy kept in this dir (see the VCU dir).
ccflags-y += -I$(src)/external_include/uapi
ccflags-y += -I$(src)/external_include/uapi/linux
