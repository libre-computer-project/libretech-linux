/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Amlogic G12A/G12B/SM1 VPU Hardware Deinterlacer (DI) register definitions.
 * Word offsets within the VPU MMIO space (0xff900000 + (word << 2)).
 */

#ifndef __MESON_DI_REGS_H
#define __MESON_DI_REGS_H

#define DI_REG(w)			((w) << 2)

/* Core control & interrupts */
#define DI_PRE_CTRL			0x1700
#define DI_POST_CTRL			0x1701
#define  DI_POST_CTRL_EN		BIT(0)
#define  DI_POST_CTRL_BLEND_EN		BIT(1)
#define  DI_POST_CTRL_EI_EN		BIT(2)
#define  DI_POST_CTRL_MUX_EN		BIT(3)
#define  DI_POST_CTRL_WR_BK_EN		BIT(4)
#define  DI_POST_CTRL_VPP_OUT_EN	BIT(5)
#define  DI_POST_CTRL_FIELD_NUM		BIT(29)
#define DI_POST_SIZE			0x1702
#define DI_INTR_CTRL			0x1730
#define  DI_INTR_NRWR_DONE		BIT(0)
#define  DI_INTR_MTNWR_DONE		BIT(1)
#define  DI_INTR_POST_WR_DONE		BIT(2)
#define  DI_INTR_NRWR_MASK		BIT(16)
#define  DI_INTR_MTNWR_MASK		BIT(17)
#define  DI_INTR_POST_WR_MASK		BIT(18)

/* POST writeback MIF (DIWR) */
#define DI_DIWR_X			0x17c6
#define DI_DIWR_Y			0x17c7
#define DI_DIWR_CTRL			0x17c8
#define  DI_DIWR_CTRL_BURST_LIM(x)	(((x) & 0xf) << 26)
#define  DI_DIWR_CTRL_URGENT		BIT(16)
#define  DI_DIWR_CTRL_CHROMA_IDX(x)	(((x) & 0xff) << 8)
#define  DI_DIWR_CTRL_LUMA_IDX(x)	((x) & 0xff)

/* POST input MIF (IF1) */
#define DI_IF1_GEN_REG2			0x1790
#define DI_IF1_GEN_REG			0x17e8
#define  DI_MIF_ENABLE			BIT(0)
#define  DI_MIF_URGENT			BIT(16)
#define  DI_MIF_SEPARATE_EN		BIT(1)
#define  DI_MIF_CANVAS_SYNC_EN		BIT(2)
#define DI_IF1_CANVAS0			0x17e9
#define DI_IF1_LUMA_X0			0x17ea
#define DI_IF1_LUMA_Y0			0x17eb
#define DI_IF1_CHROMA_X0		0x17ec
#define DI_IF1_CHROMA_Y0		0x17ed
#define DI_IF1_RPT_LOOP			0x17ee
#define DI_IF1_LUMA0_RPT_PAT		0x17ef
#define DI_IF1_CHROMA0_RPT_PAT		0x17f0
#define DI_IF1_DUMMY_PIXEL		0x17f1
#define DI_IF1_LUMA_FIFO_SIZE		0x17f2
#define DI_IF1_FMT_CTRL			0x17f3
#define DI_IF1_FMT_W			0x17f4

/* G12A/G12B/SM1 free-running POST frame reset / trigger */
#define DI_PRE_GL_CTRL			0x20ab
#define DI_PRE_GL_THD			0x20ac
#define DI_POST_GL_CTRL			0x20ad
#define  DI_POST_GL_CTRL_EN		BIT(31)
#define  DI_POST_GL_CTRL_SOFT_RST	BIT(30)
#define  DI_POST_GL_CTRL_FREE_RUN	0x83200005U
#define  DI_POST_GL_CTRL_KICK_RST	0xc3200005U
#define DI_POST_GL_THD			0x20ae

#endif /* __MESON_DI_REGS_H */
