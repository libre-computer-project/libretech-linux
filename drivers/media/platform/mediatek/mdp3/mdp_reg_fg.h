/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Ping-Hsun Wu <ping-hsun.wu@mediatek.com>
 */

#ifndef __MDP_REG_FG_H__
#define __MDP_REG_FG_H__

#define MDP_FG_TRIGGER			(0x0)
#define MDP_FG_STATUS			(0x4)
#define MDP_FG_LUMA_TBL_BASE		(0x8)
#define MDP_FG_CB_TBL_BASE		(0xc)
#define MDP_FG_CR_TBL_BASE		(0x10)
#define MDP_FG_LUT_BASE			(0x14)
#define MDP_FG_FG_CTRL_0		(0x20)
#define MDP_FG_FG_CK_EN			(0x24)
#define MDP_FG_PIC_INFO_0		(0x400)
#define MDP_FG_PIC_INFO_1		(0x404)
#define MDP_FG_PPS_0			(0x408)
#define MDP_FG_PPS_1			(0x40c)
#define MDP_FG_PPS_2			(0x410)
#define MDP_FG_PPS_3			(0x414)
#define MDP_FG_TILE_INFO_0		(0x418)
#define MDP_FG_TILE_INFO_1		(0x41c)

/* TRIGGER / STATUS bits (MT8395 register map, MDP_FG) */
#define MDP_FG_LOAD_TABLE		BIT(1)
#define MDP_FG_LOAD_TABLE_BUSY		BIT(1)
/* FG_CTRL_0 */
#define MDP_FG_RELAY_MODE		BIT(0)

/* MASK */
#define MDP_FG_TRIGGER_MASK		(0x00000007)
#define MDP_FG_FG_CTRL_0_MASK		(0x00000033)
#define MDP_FG_FG_CK_EN_MASK		(0x0000000F)
#define MDP_FG_TILE_INFO_0_MASK		(0xFFFFFFFF)
#define MDP_FG_TILE_INFO_1_MASK		(0xFFFFFFFF)
#define MDP_FG_STATUS_MASK		(0x00000007)
#define MDP_FG_LUMA_TBL_BASE_MASK	(0xFFFFFFFF)
#define MDP_FG_CB_TBL_BASE_MASK		(0xFFFFFFFF)
#define MDP_FG_CR_TBL_BASE_MASK		(0xFFFFFFFF)
#define MDP_FG_LUT_BASE_MASK		(0xFFFFFFFF)
#define MDP_FG_PIC_INFO_0_MASK		(0xFFFFFFFF)
#define MDP_FG_PIC_INFO_1_MASK		(0xFFFFFFFF)
#define MDP_FG_PPS_0_MASK		(0xFFFFFFFF)
#define MDP_FG_PPS_1_MASK		(0xFFFFFFFF)
#define MDP_FG_PPS_2_MASK		(0xFFFFFFFF)
#define MDP_FG_PPS_3_MASK		(0xFFFFFFFF)

#endif  //__MDP_REG_FG_H__
