/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT8186 SCP MDP ABI conversion: the driver keeps its MT8195 in-memory
 * structures; these convert them to and from the layouts the MT8186
 * scp.img expects (mdp_sm_mt8186.h).
 */

#ifndef __MTK_MDP3_SCP8186_H__
#define __MTK_MDP3_SCP8186_H__

#include "mtk-img-ipi.h"
#include "mdp_sm_mt8186.h"

/* Returns the enum mdp_comp_type of a firmware component id, or < 0. */
typedef int (*mdp_scp8186_type_fn)(void *ctx, u16 fw_type);

void mdp_scp8186_pack_frame(const struct img_ipi_frameparam *p,
			    struct img_ipi_frameparam_8186 *w);
u8 mdp_scp8186_frame_state(const void *wire);
int mdp_scp8186_unpack_config(const struct img_config_8186 *w,
			      struct img_config_8195 *n,
			      mdp_scp8186_type_fn type_of, void *ctx);

#endif /* __MTK_MDP3_SCP8186_H__ */
