/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Tiffany Lin <tiffany.lin@mediatek.com>
 */

#ifndef _MTK_VCODEC_DEC_PM_PLAT_H_
#define _MTK_VCODEC_DEC_PM_PLAT_H_

#include "mtk_vcodec_drv.h"
#if IS_ENABLED(CONFIG_MTK_MMDVFS)
#define DEC_DVFS	1
#else
#define DEC_DVFS	0
#endif

#if IS_ENABLED(CONFIG_INTERCONNECT_MTK_MMQOS_COMMON)
#define DEC_EMI_BW	1
#else
#define DEC_EMI_BW	0
#endif

#define MTK_VDEC_CHECK_ACTIVE_INTERVAL 2000 // ms
#define VDEC_CHECK_ALIVE 0 /* vdec check alive have to enable DEC_DVFS first */

void mtk_prepare_vdec_dvfs(struct mtk_vcodec_dev *dev);
void mtk_unprepare_vdec_dvfs(struct mtk_vcodec_dev *dev);
void mtk_prepare_vdec_emi_bw(struct mtk_vcodec_dev *dev);
void mtk_unprepare_vdec_emi_bw(struct mtk_vcodec_dev *dev);
void mtk_vdec_force_update_freq(struct mtk_vcodec_dev *dev);

void mtk_vdec_dvfs_begin_inst(struct mtk_vcodec_ctx *ctx);
void mtk_vdec_dvfs_end_inst(struct mtk_vcodec_ctx *ctx);
void mtk_vdec_pmqos_begin_inst(struct mtk_vcodec_ctx *ctx);
void mtk_vdec_pmqos_end_inst(struct mtk_vcodec_ctx *ctx);
void mtk_vdec_dvfs_begin_frame(struct mtk_vcodec_ctx *ctx, int hw_id);
void mtk_vdec_dvfs_end_frame(struct mtk_vcodec_ctx *ctx, int hw_id);
void mtk_vdec_pmqos_begin_frame(struct mtk_vcodec_ctx *ctx);
void mtk_vdec_pmqos_end_frame(struct mtk_vcodec_ctx *ctx);
void mtk_vdec_prepare_vcp_dvfs_data(struct mtk_vcodec_ctx *ctx, unsigned long *in);
void mtk_vdec_unprepare_vcp_dvfs_data(struct mtk_vcodec_ctx *ctx, unsigned long *in);
void mtk_vdec_dvfs_sync_vsi_data(struct mtk_vcodec_ctx *ctx);
void mtk_vdec_dvfs_update_dvfs_params(struct mtk_vcodec_ctx *ctx);
bool mtk_vdec_dvfs_monitor_op_rate(struct mtk_vcodec_ctx *ctx, int buf_type);
bool mtk_vdec_check_mmdvfs_always_on(struct mtk_vcodec_ctx *ctx);
void mtk_vdec_close_mmdvfs(struct mtk_vcodec_ctx *ctx);
#endif /* _MTK_VCODEC_DEC_PM_PLAT_H_ */
