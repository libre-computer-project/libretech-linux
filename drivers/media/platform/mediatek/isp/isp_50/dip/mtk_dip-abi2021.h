/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Message layout of the MT8183 SCP image in linux-firmware (kukui_scp
 * v2.0.13324, 2022-04). It was built against the ChromeOS 5.10 MDP3 header of
 * 2021-12, which made room for MT8195 in the same structures. MDP3 later moved
 * each chip to a layout of its own, and that is what mtk-img-ipi.h describes.
 */

#ifndef __MTK_DIP_ABI2021_H__
#define __MTK_DIP_ABI2021_H__

#include "mtk-img-ipi.h"

#define DIP_ABI2021_FRAME_SZ	696
#define DIP_ABI2021_CONFIG_SZ	44704

void mtk_dip_abi2021_put_frame(void *dst, const struct img_ipi_frameparam *src);
void mtk_dip_abi2021_get_frame(struct img_ipi_frameparam *dst, const void *src);
int mtk_dip_abi2021_convert_config(void *buf);

#endif
