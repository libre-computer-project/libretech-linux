/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2024 MediaTek Inc.
 * Author: jia Zeng <jia.zeng@mediatek.com>
 */


#ifndef _MTK_SUB_PM_H_
#define _MTK_SUB_PM_H_

#include "mtk_vcodec_drv.h"

enum dvfs_ctr {
	DVFS_START,
	DVFS_END,
};
void mtk_vdec_update_target_dvfs(struct mtk_vcodec_ctx *ctx, u32 freq);
void mtk_vdec_check_dvfs_update(struct mtk_vcodec_ctx *ctx, enum dvfs_ctr ctr_id);
void mtk_vdec_init_freq_table(struct mtk_vcodec_dev *dev);
void mtk_vdec_deinit_freq_table(struct mtk_vcodec_dev *dev);
void mtk_vdec_get_mmdvfs_mode(struct mtk_vcodec_dev *dev);
bool mtk_vdec_check_clk_always_on(struct mtk_vcodec_ctx *ctx);

#endif /* _MTK_SUB_PM_H_ */
