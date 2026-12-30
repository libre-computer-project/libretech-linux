/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exported names the MT8391 vendor VCU stack shares with the other in-tree
 * MediaTek codec stacks (mainline mtk-vcodec, the MT8365 vendor stack).
 * Exports are global across modules, so they get an _mt8391 suffix here.
 * Force-included into mtk-vcodec-mt8391/ and mtk-vpu-mt8391/.
 */
#ifndef _MTK_VCODEC_MT8391_RENAME_H
#define _MTK_VCODEC_MT8391_RENAME_H

#define mtk_v4l2_dbg_level		mtk_v4l2_dbg_level_mt8391
#define mtk_vcodec_dbg			mtk_vcodec_dbg_mt8391
#define mtk_vcodec_get_curr_ctx		mtk_vcodec_get_curr_ctx_mt8391
#define mtk_vcodec_set_curr_ctx		mtk_vcodec_set_curr_ctx_mt8391
#define mtk_vcodec_mem_alloc		mtk_vcodec_mem_alloc_mt8391
#define mtk_vcodec_mem_free		mtk_vcodec_mem_free_mt8391
#define mtk_vcodec_wait_for_done_ctx	mtk_vcodec_wait_for_done_ctx_mt8391
#define mtk_vcodec_perf			mtk_vcodec_perf_mt8391
#define vcu_get_task			vcu_get_task_mt8391

#endif
