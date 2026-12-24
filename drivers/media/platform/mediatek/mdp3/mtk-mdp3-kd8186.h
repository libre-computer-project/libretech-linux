/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT8186 kernel-direct MDP config (mtk-mdp3-kd8186.c).
 */
#ifndef __MTK_MDP3_KD8186_H__
#define __MTK_MDP3_KD8186_H__

#include "mtk-img-ipi.h"

/*
 * Fill cfg with the img_config_8195 the MT8186 SCP would return for param.
 * Returns 0, or -EOPNOTSUPP for a frame outside the covered set (the caller
 * then takes the SCP path).
 */
int mdp_kd8186_compute(const struct img_ipi_frameparam *param,
		       struct img_config_8195 *cfg);

#endif /* __MTK_MDP3_KD8186_H__ */
