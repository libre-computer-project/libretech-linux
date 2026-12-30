// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/kernel.h>
#include <linux/dma-mapping.h>

#include "linux/remoteproc/mtk_apu.h"
#include "linux/remoteproc/mtk_apu_config.h"

#include "mvpu_plat.h"
#include "linux/soc/mediatek/apu_mvpu_config.h"

#define MVPU_PREEMPT_LEVELS \
	ARRAY_SIZE(((struct mvpu_preempt_buffer *)0)->itcm_kernel_addr_core_0)

/*
 * One preemption buffer: its kernel address and IOVA in the platform data,
 * and its IOVA in the APU config block (32 bits wide; apusys_rv has a
 * 32-bit coherent DMA mask).
 */
struct mvpu_preempt_slot {
	uint32_t **kva;
	dma_addr_t *da;
	uint32_t *conf;
	size_t size;
};

static int mvpu_preempt_slots(struct mvpu_preempt_buffer *pb,
			      struct mtk_apu_mvpu_preempt_data *info,
			      uint32_t core, uint32_t level,
			      struct mvpu_preempt_slot s[2])
{
	if (core == 0) {
		s[0] = (struct mvpu_preempt_slot){ &pb->itcm_kernel_addr_core_0[level],
			&pb->itcm_da_core_0[level], &info->itcm_buffer_core_0[level],
			PREEMPT_ITCM_BUFFER };
		s[1] = (struct mvpu_preempt_slot){ &pb->l1_kernel_addr_core_0[level],
			&pb->l1_da_core_0[level], &info->l1_buffer_core_0[level],
			PREEMPT_L1_BUFFER };
	} else if (core == 1) {
		s[0] = (struct mvpu_preempt_slot){ &pb->itcm_kernel_addr_core_1[level],
			&pb->itcm_da_core_1[level], &info->itcm_buffer_core_1[level],
			PREEMPT_ITCM_BUFFER };
		s[1] = (struct mvpu_preempt_slot){ &pb->l1_kernel_addr_core_1[level],
			&pb->l1_da_core_1[level], &info->l1_buffer_core_1[level],
			PREEMPT_L1_BUFFER };
	} else {
		return -EINVAL;
	}
	return 0;
}

int mvpu_config_remove(struct mtk_apu *apu)
{
	struct mtk_apu_mvpu_preempt_data *info;
	struct mvpu_preempt_slot s[2];
	uint32_t core, level;
	int k;

	if (!g_mvpu_platdata)
		return 0;

	info = get_mtk_apu_config_user_ptr(apu->conf_buf, eMVPU_PREEMPT_DATA);

	for (core = 0; core < MAX_CORE_NUM; core++) {
		for (level = 0; level < MVPU_PREEMPT_LEVELS; level++) {
			if (mvpu_preempt_slots(&g_mvpu_platdata->preempt_buffer,
					       info, core, level, s))
				continue;
			for (k = 0; k < 2; k++) {
				if (!*s[k].kva)
					continue;
				dma_free_coherent(apu->dev, s[k].size, *s[k].kva,
						  *s[k].da);
				*s[k].kva = NULL;
				*s[k].da = 0;
				*s[k].conf = 0;
			}
		}
	}
	return 0;
}
EXPORT_SYMBOL_NS(mvpu_config_remove, "MTK_APU_MVPU");

int mvpu_config_init(struct mtk_apu *apu)
{
	struct mtk_apu_mvpu_preempt_data *info;
	struct mvpu_preempt_slot s[2];
	uint32_t core, level, nr_core_ids, sw_preemption_level;
	int k;

	/*
	 * No MVPU device (node absent or disabled, or not probed yet): give the
	 * firmware no preemption buffers rather than wait for one.
	 */
	if (!g_mvpu_platdata) {
		dev_info(apu->dev, "%s: no MVPU device, no preemption buffers\n",
			 __func__);
		return 0;
	}

	nr_core_ids = g_mvpu_platdata->core_num;
	sw_preemption_level = g_mvpu_platdata->sw_preemption_level;
	if (nr_core_ids > MAX_CORE_NUM ||
	    sw_preemption_level > MVPU_PREEMPT_LEVELS)
		return -EINVAL;

	pr_info("%s core number = %d, sw_preemption_level = 0x%x\n", __func__,
			nr_core_ids, sw_preemption_level);

	info = get_mtk_apu_config_user_ptr(apu->conf_buf, eMVPU_PREEMPT_DATA);

	for (core = 0; core < nr_core_ids; core++) {
		for (level = 0; level < sw_preemption_level; level++) {
			if (mvpu_preempt_slots(&g_mvpu_platdata->preempt_buffer,
					       info, core, level, s))
				continue;
			for (k = 0; k < 2; k++) {
				*s[k].kva = dma_alloc_coherent(apu->dev, s[k].size,
							       s[k].da, GFP_KERNEL);
				if (*s[k].kva && *s[k].da &&
				    !upper_32_bits(*s[k].da)) {
					*s[k].conf = lower_32_bits(*s[k].da);
					continue;
				}

				dev_err(apu->dev,
					"%s: core %u level %u buffer %d alloc fail\n",
					__func__, core, level, k);
				if (*s[k].kva)
					dma_free_coherent(apu->dev, s[k].size,
							  *s[k].kva, *s[k].da);
				*s[k].kva = NULL;
				*s[k].da = 0;
				mvpu_config_remove(apu);
				return -ENOMEM;
			}
		}
	}
	return 0;
}
EXPORT_SYMBOL_NS(mvpu_config_init, "MTK_APU_MVPU");
