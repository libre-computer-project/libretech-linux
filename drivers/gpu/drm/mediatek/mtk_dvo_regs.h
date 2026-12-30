/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek DVO (display video output) registers.
 *
 * From the ChromeOS MT8189/MT8196 DVO driver (chromeos-6.6
 * drivers/gpu/drm/mediatek/mtk_dvo_regs.h).
 *
 * Copyright (c) 2014 MediaTek Inc.
 */
#ifndef __MTK_DVO_REGS_H
#define __MTK_DVO_REGS_H

#define DVO_EN				0x00
#define EN				BIT(0)
#define DVO_RET				0x04
#define SWRST				BIT(0)
#define DVO_INTEN			0x08
#define INT_VDE_END_EN			BIT(4)
#define UNDERFLOW_EN			BIT(17)

#define DVO_INTSTA			0x0c
#define EXT_VDE_END_STA			BIT(15)
#define INT_UNDERFLOW_STA		BIT(17)

#define DVO_CON				0x10
#define INTL_EN				BIT(0)

#define DVO_OUTPUT_SET			0x18
#define OUT_NP_SEL			(0x3 << 0)

#define DVO_SRC_SIZE			0x20
#define SRC_HSIZE			0
#define SRC_VSIZE			16

#define DVO_PIC_SIZE			0x24
#define PIC_HSIZE			0
#define PIC_HSIZE_MASK			(0xffff << 0)
#define PIC_VSIZE			16

#define DVO_TGEN_H0			0x50
#define HFP				0
#define HFP_MASK			(0xffff << 0)
#define HSYNC				16

#define DVO_TGEN_H1			0x54
#define HSYNC2ACT			0
#define HACT				16

#define DVO_TGEN_V0			0x58
#define VFP				0
#define VSYNC				16

#define DVO_TGEN_V1			0x5c
#define VSYNC2ACT			0
#define VACT				16

#define DVO_TGEN_V_LAST_TRAILING_BLANK	0x6c
#define V_LAST_TRAILING_BLANK_MASK	(0xffff << 0)

#define DVO_TGEN_OUTPUT_DELAY_LINE	0x7c
#define EXT_TG_DLY_LINE_MASK		(0xffff << 0)

#define DVO_TGEN_INFOQ_LATENCY		0x80
#define INFOQ_START_LATENCY_MASK	(0xffff << 0)
#define INFOQ_END_LATENCY_MASK		(0xffff << 16)

#define DVO_MUTEX_VSYNC_SET		0x84
#define INT_SOF_DLY_SHIFT		20
#define INT_SOF_DLY_MASK		(0x000f << 20)

#define DVO_MATRIX_SET			0x140
#define DVO_CSC_EN			BIT(0)
#define DVO_INT_MTX_SEL_MASK		GENMASK(8, 4)

#define DVO_YUV422_SET			0x170
#define DVO_YUV422_EN			BIT(0)
#define DVO_CRYCB_MAP			BIT(8)

#define DVO_SHADOW_CTRL			0x190
#define FORCE_COMMIT			BIT(0)
#define BYPASS_SHADOW			BIT(1)

#define DVO_BUF_CON0			0x220
#define DISP_BUF_EN			BIT(0)
#define FIFO_UNDERFLOW_DONE_BLOCK	BIT(4)

#define DVO_BUF_SODI_HIGHT		0x230
#define DVO_BUF_SODI_LOW		0x234
#define DVO_BUF_PREULTRA_HIGHT		0x240
#define DVO_BUF_PREULTRA_LOW		0x244
#define DVO_BUF_ULTRA_HIGHT		0x248
#define DVO_BUF_ULTRA_LOW		0x24c
#define DVO_BUF_URGENT_HIGHT		0x250
#define DVO_BUF_URGENT_LOW		0x254
#define DVO_DISP_BUF_MASK		GENMASK(31, 0)

#endif /* __MTK_DVO_REGS_H */
