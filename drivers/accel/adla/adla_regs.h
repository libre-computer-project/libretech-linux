/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (C) 2026 Libre Computer */

#ifndef __ADLA_REGS_H__
#define __ADLA_REGS_H__

#include <linux/bits.h>
#include <linux/sizes.h>

/*
 * Two register blocks of 4 KiB each. The core block belongs to the compute
 * core, its MMU and its bus interface. The master block belongs to the
 * command parser that feeds the core.
 */
#define ADLA_CORE			0x0000
#define ADLA_MASTER			0x1000

/* At the same offset in both blocks */
#define ADLA_REV			0x000
#define  ADLA_REV_MINOR			GENMASK(7, 0)
#define  ADLA_REV_MAJOR			GENMASK(15, 8)
#define ADLA_WAIT_TIMER			0x004
#define ADLA_IRQ_MASKED			0x010	/* raw and enabled */
#define ADLA_IRQ_MASK			0x014	/* 1 = enabled */
#define ADLA_IRQ_RAW			0x018	/* write 1 to clear */
#define ADLA_STS_REPORT			0x01c
#define ADLA_EN				0x024
#define  ADLA_EN_ENABLE			BIT(0)
#define ADLA_CLK_AUTOCLK		0x028
#define ADLA_CLK_IDLE_CNT		0x02c
#define ADLA_PS_CTRL			0x050
#define  ADLA_PS_CTRL_START		BIT(2)
#define ADLA_PS_STS			0x054
#define ADLA_PS_ERR_DAT			0x058
#define ADLA_PS_TIME_STAMP		0x060
#define ADLA_PS_OST			0x080
#define ADLA_PS_M_IDLE_STS		0x08c

/* Master block only */
#define ADLA_MASTER_SWRST		0x020
#define  ADLA_MASTER_SWRST_RESET	BIT(0)
/* Command ring: base and size are multiples of 256, offsets in bytes */
#define ADLA_MASTER_PS_RBF_BASE		0x064
#define ADLA_MASTER_PS_RBF_SIZE		0x068
#define ADLA_MASTER_PS_RBF_WPT		0x06c	/* multiple of 16 */
#define ADLA_MASTER_PS_RBF_RPT		0x070
#define ADLA_MASTER_PS_RBF_PPT		0x074
#define ADLA_MASTER_PS_DBG_SW_GID	0x090
#define ADLA_MASTER_PS_FINISH_ID_2	0x09c
/* Core 0, parser, ISP link and hardware buffer. Other cores may be absent. */
#define ADLA_MASTER_IDLE		(BIT(0) | GENMASK(10, 8))

/* Core block only */
#define ADLA_CORE_AB_AXI_PADDR		0x09c
#define ADLA_CORE_AB_CTL		0x0a0
#define ADLA_CORE_AB_AXI_SADDR		0x0a4
#define ADLA_CORE_AB_AXI_EADDR		0x0a8
#define  ADLA_CORE_AB_FORCE_STOP_EN	BIT(0)
#define  ADLA_CORE_AB_FORCE_STOP_IDLE	BIT(1)
#define ADLA_CORE_AB_RESP_ERR		0x0bc
#define ADLA_CORE_SMMU_EN		0x0c0
#define  ADLA_CORE_SMMU_EN_ENABLE	BIT(0)
#define ADLA_CORE_SMMU_TTBR_L		0x0c4
#define ADLA_CORE_SMMU_TTBR_H		0x0c8
#define ADLA_CORE_SMMU_INV_CTL		0x0d4
#define  ADLA_CORE_SMMU_INV_BUSY	BIT(0)	/* write 1 to start */
#define  ADLA_CORE_SMMU_INV_ALL		GENMASK(7, 4)
#define ADLA_CORE_SMMU_INV_VA		0x0d8
/* Physical page number that all unmapped addresses lead to */
#define ADLA_CORE_SMMU_DFT		0x0dc
#define ADLA_CORE_SMMU_IVD_MDL		0x0e0
#define ADLA_CORE_SMMU_IVD_VA		0x0e4
#define ADLA_CORE_SMMU_IVD_VA_MSB	0x0e8
#define ADLA_CORE_SMMU_CTRL		0x0ec
#define ADLA_CORE_PM_EN			0x0f0
#define ADLA_CORE_PM_BWCNT0		0x110
#define ADLA_CORE_PM_BWCNT1		0x114
#define ADLA_CORE_MC_CTL		0x120
/* Bits 1 and 8 gate idle parts of the convolution unit, the rest is unknown */
#define  ADLA_CORE_MC_CTL_GATING	0xdf
#define ADLA_CORE_DBUF_CTL		0x1a0
#define  ADLA_CORE_DBUF_CLEAR		BIT(0)
#define  ADLA_CORE_DBUF_CLEAR_DONE	BIT(1)
#define ADLA_CORE_CBUF_CTL		0x1a4
#define  ADLA_CORE_CBUF_CLEAR		GENMASK(15, 0)
#define  ADLA_CORE_CBUF_CLEAR_DONE	GENMASK(31, 16)
/* All sixteen units of the core */
#define ADLA_CORE_IDLE			GENMASK(15, 0)

/* Interrupts of the master block */
#define ADLA_MASTER_IRQ_STOP_ERR	BIT(1)
#define ADLA_MASTER_IRQ_STOP_PREEMPT	BIT(2)
#define ADLA_MASTER_IRQ_PEND_TIMEOUT	BIT(3)
#define ADLA_MASTER_IRQ_TIME_STAMP	BIT(5)
#define ADLA_MASTER_IRQ_APB_TIMEOUT	BIT(6)
#define ADLA_MASTER_IRQ_LOOP		BIT(8)
#define ADLA_MASTER_IRQ_LINK_OVERFLOW	BIT(9)
/*
 * Bits 31:24, one per core, pass the interrupts of the cores to the line.
 * Without them an error of a core stays in its own ADLA_IRQ_RAW, unseen.
 */
#define ADLA_MASTER_IRQ_CORE0		BIT(24)
#define ADLA_MASTER_IRQ_ERRORS		(ADLA_MASTER_IRQ_STOP_ERR | \
					 ADLA_MASTER_IRQ_STOP_PREEMPT | \
					 ADLA_MASTER_IRQ_PEND_TIMEOUT | \
					 ADLA_MASTER_IRQ_APB_TIMEOUT | \
					 ADLA_MASTER_IRQ_LOOP | \
					 ADLA_MASTER_IRQ_LINK_OVERFLOW | \
					 ADLA_MASTER_IRQ_CORE0)
#define ADLA_MASTER_IRQS		(ADLA_MASTER_IRQ_ERRORS | \
					 ADLA_MASTER_IRQ_TIME_STAMP)

/* Interrupts of the core block, errors only */
#define ADLA_CORE_IRQ_STOP_ERR		BIT(1)
#define ADLA_CORE_IRQ_PEND_TIMEOUT	BIT(3)
#define ADLA_CORE_IRQ_APB_TIMEOUT	BIT(6)
#define ADLA_CORE_IRQ_INVALID_VA	BIT(10)
#define ADLA_CORE_IRQ_BUS_ERROR		BIT(11)
#define ADLA_CORE_IRQ_MODIFIED_CMD	BIT(13)
#define ADLA_CORE_IRQ_NORMAL_UNDERFLOW	BIT(14)
#define ADLA_CORE_IRQ_MODIFIED_UNDERFLOW BIT(15)
#define ADLA_CORE_IRQ_ERRORS		(ADLA_CORE_IRQ_STOP_ERR | \
					 ADLA_CORE_IRQ_PEND_TIMEOUT | \
					 ADLA_CORE_IRQ_APB_TIMEOUT | \
					 ADLA_CORE_IRQ_INVALID_VA | \
					 ADLA_CORE_IRQ_BUS_ERROR | \
					 ADLA_CORE_IRQ_MODIFIED_CMD | \
					 ADLA_CORE_IRQ_NORMAL_UNDERFLOW | \
					 ADLA_CORE_IRQ_MODIFIED_UNDERFLOW)

/* Command words of the parser */
#define ADLA_CMD_OPCODE			GENMASK(31, 24)
#define ADLA_CMD_NOP			0x70000000
#define ADLA_CMD_RESET_ID		0x71000000	/* forget finished layers */
#define ADLA_CMD_FENCE			0x72000000	/* wait for write units */
#define ADLA_CMD_TIME_STAMP		0x73000000	/* the value follows */
#define  ADLA_CMD_TIME_STAMP_IRQ	BIT(0)
/* The vendor sets it in every queue of the core. Its meaning is unknown. */
#define  ADLA_CMD_TIME_STAMP_CORE	BIT(1)
#define ADLA_CMD_DEPENDENCY		0x74000000	/* no bits: on no layer */
#define ADLA_CMD_EXECUTE		0x75000000
#define ADLA_CMD_CONFIG			0x76000000	/* unit bits, registers follow */
/* The core runs a queue of its own: address and size in bytes follow */
#define ADLA_CMD_RUN_QUEUE		0x79000000
#define ADLA_CMD_SET_SW_ID		0x7e000000	/* 24-bit value */
/* Write units, in FENCE and EXECUTE in a queue of the core */
#define ADLA_CMD_PW_X			BIT(20)
#define ADLA_CMD_PW_E			BIT(21)
#define ADLA_CMD_RS			BIT(22)
/* Cores, in RESET_ID, FENCE and RUN_QUEUE in the ring */
#define ADLA_CMD_CORE0			BIT(16)
#define ADLA_CMD_ALL_CORES		GENMASK(17, 16)

/*
 * Layout of an engine address space. The ring base register has 32 bits, so
 * the first 4 GiB are used: four entries of the level 1 table.
 */
#define ADLA_MMU_L1_USED		4
#define ADLA_RING_IOVA			SZ_64K
#define ADLA_RING_SIZE			SZ_16K
/* Core queues, directly behind the ring in memory as well */
#define ADLA_QUEUE_IOVA			(ADLA_RING_IOVA + ADLA_RING_SIZE)
#define ADLA_QUEUE_SIZE			SZ_4K
#define ADLA_QUEUE_SLOTS		16
#define ADLA_CMD_MEM_SIZE		(ADLA_RING_SIZE + ADLA_QUEUE_SLOTS * ADLA_QUEUE_SIZE)
/* Fixed IOVA window intercepted by the core AXI bridge into on-chip AXI SRAM */
#define ADLA_SRAM_IOVA			SZ_512K
#define ADLA_IOVA_START			SZ_1M
#define ADLA_IOVA_END			(SZ_4G - SZ_1M)
/* Never mapped */
#define ADLA_BAD_IOVA			ADLA_IOVA_END

/* BL31 SMC to grant ADLA non-secure access to on-chip AXI SRAM */
#define ADLA_SMC_SRAM_UNLOCK		0x820000B2

#endif
