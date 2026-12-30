// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2024 MediaTek Inc.
 * Author: jia Zeng <jia.zeng@mediatek.com>
 */

#include <linux/vmalloc.h>
#include "mtk_sub_pm.h"
#include "mtk_vcodec_util.h"

#define VCODEC_DEFAULT_OP_RATE 30
#define VCODEC_SMALL_CODEC_LEVEL 2
#define VCODEC_INSTANCE_THRESHOLD 8
#define VCODEC_FPS_THRESHOLD 240

/*
 *	Function name: mtk_vdec_dvfs_get_freq
 *	Description: This function get the frequency according to total throughput of multi-decoder inst.
 *			1. default frequency: min frequency
 *			2. throughput and level is defined in dts by project
 *			3. some specical fourcc will use the second max frequency levle
 *	Returns: u32, the frequecny value
 */
static u32 mtk_vdec_dvfs_get_freq(struct mtk_vcodec_ctx *ctx)
{
	struct mtk_vcodec_dev *dev = 0;
	struct mtk_vcodec_ctx *ctx_interator = 0;
	unsigned int area = 0;
	unsigned int vdec_freq_index = 0;
	unsigned int i = 0;
	u32 fourcc = 0;

	dev = ctx->dev;
	mutex_lock(&dev->ctx_mutex);
	list_for_each_entry(ctx_interator, &dev->ctx_list, list) {
		if (ctx_interator->op_rate_adaptive <= 0)
			ctx_interator->op_rate_adaptive = VCODEC_DEFAULT_OP_RATE;
		area += ctx_interator->q_data[MTK_Q_DATA_DST].coded_width *
			ctx_interator->q_data[MTK_Q_DATA_DST].coded_height *
			ctx_interator->op_rate_adaptive;
	mtk_v4l2_debug(4, "%u x %u frame_rate %d\n",
		ctx_interator->q_data[MTK_Q_DATA_DST].coded_width,
		ctx_interator->q_data[MTK_Q_DATA_DST].coded_height,
		ctx_interator->op_rate_adaptive);
	}
	mutex_unlock(&dev->ctx_mutex);

	/* opp table at least > 1, otherwise only one vcore no need mmdvfs */
	if (dev->vdec_freq_cnt > 1) {
		/* get dynamic clk level for different throughput */
		vdec_freq_index = dev->vdec_freq_cnt - 1;
		for (i = 0; i < (dev->vdec_freq_cnt - 1); i++) {
			if (area <= dev->vdec_cfg[i].mb_thresh) {
				vdec_freq_index = dev->vdec_cfg[i].config_2;
				break;
			}
		}

		/* get second max freq for some special foucc */
		fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
		if (((fourcc == V4L2_PIX_FMT_VP8) ||
			(fourcc == V4L2_PIX_FMT_MPEG2) ||
			(fourcc == V4L2_PIX_FMT_MPEG4) ||
			(fourcc == V4L2_PIX_FMT_H263)) &&
			(vdec_freq_index < (dev->vdec_freq_cnt - VCODEC_SMALL_CODEC_LEVEL)))
			vdec_freq_index = dev->vdec_freq_cnt - VCODEC_SMALL_CODEC_LEVEL;

		if (vdec_freq_index > (dev->vdec_freq_cnt - 1)) {
			mtk_v4l2_debug(0, "wrong vdec_freq_index: %d\n", vdec_freq_index);
			vdec_freq_index = 0;
		}
	} else
		mtk_v4l2_debug(0, "%d opp table <= 1, no need mmdvfs\n", dev->vdec_freq_cnt);

	/* freq set to max when clk always on set */
	if (dev->mmdvfs_always_on)
		vdec_freq_index = dev->vdec_freq_cnt - 1;

	return dev->vdec_freqs[vdec_freq_index];
}

/*
 *	Function name: mtk_vdec_dvfs_update
 *	Description: This function will update target_freq.
 *			1. begin dvfs, use max freq
 *			2. end dvfs, use min freq
 *	Returns: void
 */
void mtk_vdec_update_target_dvfs(struct mtk_vcodec_ctx *ctx, u32 freq)
{
	struct mtk_vcodec_dev *dev = 0;

	dev = ctx->dev;
	dev->vdec_dvfs_params.target_freq = freq;
}

/*
 *	Function name: mtk_vdec_check_dvfs_update
 *	Description: This function will get the frequency and update flag for tune MMDVFS.
 *			1. tb's tune rule is not same as sp's rule
 *			2. use this api to replace
 *	Returns: void
 */
void mtk_vdec_check_dvfs_update(struct mtk_vcodec_ctx *ctx, enum dvfs_ctr ctr_id)
{
	struct mtk_vcodec_dev *dev = 0;
	u32 max_freq = 0;
	u32 cur_freq = 0;

	dev = ctx->dev;
	mutex_lock(&dev->dec_dvfs_mutex);
	if (ctr_id == DVFS_START) {
		/* find max freq in lat/core or single core */
		max_freq = dev->vdec_dvfs_params.target_freq;
		cur_freq = mtk_vdec_dvfs_get_freq(ctx);
		mtk_vdec_update_target_dvfs(ctx, MAX(cur_freq, max_freq));
		dev->vdec_dvfs_params.frame_need_update = (max_freq == cur_freq) ? 0 : 1;
	} else {
		/* clk always on no need to update */
		if (dev->mmdvfs_always_on)
			dev->vdec_dvfs_params.frame_need_update = 0;
		else {
			/* only lat and core all off,set to min freq */
			if (!dev->vdec_dvfs_params.lock_cnt[0] && !dev->vdec_dvfs_params.lock_cnt[1])
				dev->vdec_dvfs_params.frame_need_update = 1;
		}
	}

	/* TODO: clock always on can use this flag */
	dev->vdec_dvfs_params.per_frame_adjust = 1;
	mutex_unlock(&dev->dec_dvfs_mutex);
}

/*
 *	Function name: mtk_vdec_check_clk_always_on
 *	Description: This function check need clk/power always on.
 *			1. decoder instance > 8 need always on
 *			2. total fps > 240 need always on
 *	Returns: Boolean
 */
bool mtk_vdec_check_clk_always_on(struct mtk_vcodec_ctx *ctx)
{
	bool check_value = FALSE;
	unsigned int total_fps = 0;
	struct mtk_vcodec_dev *dev = 0;
	struct mtk_vcodec_ctx *ctx_interator = 0;

	dev = ctx->dev;
	mutex_lock(&dev->ctx_mutex);
	list_for_each_entry(ctx_interator, &dev->ctx_list, list) {
		if (ctx_interator->op_rate_adaptive <= 0)
			ctx_interator->op_rate_adaptive = VCODEC_DEFAULT_OP_RATE;
		total_fps += ctx_interator->op_rate_adaptive;
	}
	mutex_unlock(&dev->ctx_mutex);

	if (ctx->dev->dec_cnt >= VCODEC_INSTANCE_THRESHOLD || total_fps >= VCODEC_FPS_THRESHOLD)
		check_value = TRUE;
	else
		check_value = FALSE;

	if (check_value)
		ctx->dev->mmdvfs_always_on = TRUE;
	else
		ctx->dev->mmdvfs_always_on = FALSE;
	mtk_v4l2_debug(4, "clk_always_on =%d total_fps=%d dec_cnt=%d\n", check_value, total_fps, ctx->dev->dec_cnt);
	return check_value;
}

void mtk_vdec_init_freq_table(struct mtk_vcodec_dev *dev)
{
	unsigned int i =0;
	unsigned int ret =0;
	const int freq_item_num = 2;

	if (dev->vdec_freq_cnt > 1) {
		dev->vdec_cfg = vzalloc(sizeof(struct vcodec_config) * (dev->vdec_freq_cnt - 1));
		if (dev->vdec_cfg) {
			for (i = 0; i < (dev->vdec_freq_cnt - 1); i++) {
				ret = of_property_read_u32_index(dev->plat_dev->dev.of_node, "dynamic-frequency-table",
						i * freq_item_num, &dev->vdec_cfg[i].mb_thresh);
				if (ret) {
					mtk_v4l2_debug(0, "[VDEC] Cannot get throughput");
					return;
				}

				ret = of_property_read_u32_index(dev->plat_dev->dev.of_node, "dynamic-frequency-table",
						i * freq_item_num + 1, &dev->vdec_cfg[i].config_2);
				if (ret) {
					mtk_v4l2_debug(0, "[VDEC] Cannot get freq");
					return;
				}
			}
		} else
			mtk_v4l2_debug(0, "[VDEC] vzalloc vdec_cfg table failed");
	} else
		mtk_v4l2_debug(0, "[VDEC] vdec no need mmdvfs freq_cnt=%u", dev->vdec_freq_cnt);
}

void mtk_vdec_deinit_freq_table(struct mtk_vcodec_dev *dev)
{
	if (dev->vdec_cfg) {
		vfree(dev->vdec_cfg);
		dev->vdec_cfg = 0;
	}
}

void  mtk_vdec_get_mmdvfs_mode(struct mtk_vcodec_dev *dev)
{
	int value = 0;
	int ret = 0;

	ret = of_property_read_s32(dev->plat_dev->dev.of_node, "vdec-mmdvfs-mode", &value);
	if (ret) {
		mtk_v4l2_debug(0, "[VDEC] no need vdec-mmdvfs-mode");
		dev->vdec_dvfs_params.mmdvfs_mode = 0;
	} else
		dev->vdec_dvfs_params.mmdvfs_mode = value;

	ret = of_property_read_s32(dev->plat_dev->dev.of_node, "vdec-clk-always-on", &value);
	if (ret) {
		mtk_v4l2_debug(0, "[VDEC] no need vdec-clk-always-on");
		dev->vdec_dvfs_params.clk_always_on = 0;
	} else
		dev->vdec_dvfs_params.clk_always_on = value;

	mtk_v4l2_debug(0, "[VDEC] mmdvfs_mode=%d clk_always_on=%d",
		dev->vdec_dvfs_params.mmdvfs_mode, dev->vdec_dvfs_params.clk_always_on);
}
