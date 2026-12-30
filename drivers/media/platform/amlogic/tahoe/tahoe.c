// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Amlogic "Tahoe" H.264/H.265 encoder, as found in the A9 family
 *
 * An embedded processor, called VRISC by the vendor, runs a firmware image
 * that this driver places in memory. The host gives it commands through
 * scratch registers. The image is Libre Computer's own. It says in a debug
 * register what it can do; one that cannot encode gets no video device.
 *
 * A stream is a firmware "channel". The firmware keeps everything that belongs
 * to a channel in one memory pool, including the coded frames, so the driver
 * copies each coded frame from there to the CAPTURE buffer.
 *
 * Register names and the command sequence come from Amlogic's GPL driver:
 * Copyright (C) 2017 Amlogic, Inc. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/idr.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define VRISC_MISC		0x0004
#define  VRISC_MISC_MBASE_HI	GENMASK(17, 16)
#define VRISC_MPRELOAD		0x0008
#define  VRISC_MPRELOAD_SIZE_M1	GENMASK(11, 0)
#define  VRISC_MPRELOAD_EN	BIT(31)
#define VRISC_MBASE		0x000c
#define VRISC_CORECFG		0x0014
#define  VRISC_CORECFG_RUN	BIT(0)
#define VRISC_SCRATCH(n)	(0x0020 + 4 * (n))
#define VRISC_IRQ_MASK		0x00a4
#define VRISC_IRQ_STAT		0x00a8
#define  VRISC_IRQ_FRAME_DONE	BIT(0)
#define  VRISC_IRQ_FRAME_START	BIT(1)
#define  VRISC_IRQ_SCR_WRITE	BIT(2)
#define  VRISC_IRQ_RDMA_DONE	BIT(3)
#define  VRISC_IRQ_PRELOAD	BIT(4)
/* Mask of the processor's own interrupts: 0 lets it see a new command. */
#define VRISC_EIRQ_MASK		0x00ac
#define VRISC_EIRQ_STAT		0x00b0
#define VRISC_DEBUG(n)		(0x00c0 + 4 * (n))
#define TOPCLK_CTRL		0x0104
#define TCTRL_TOP		0x0400
#define  TCTRL_SOFT_RST		BIT(0)
#define  TCTRL_START		BIT(1)
#define  TCTRL_SLICE_TYPE	GENMASK(4, 3)
#define  TCTRL_SLICE_I		2
#define  TCTRL_WIDTH_D8M1	GENMASK(14, 5)
#define  TCTRL_HEIGHT_D8M1	GENMASK(24, 15)
#define VCE_SCRATCH(n)		(0x0410 + 4 * (n))
#define PRP_TOP_CTRL		0x0800
#define  PRP_TOP_START		BIT(4)
#define  PRP_TOP_SLICE_TYPE	GENMASK(6, 5)
#define  PRP_TOP_SLICE_I	2
#define  PRP_TOP_WIDTH_D8M1	GENMASK(16, 7)
#define  PRP_TOP_HEIGHT_D8M1	GENMASK(26, 17)
#define PRP_MFDI_CTRL		0x0804
#define  PRP_MFDI_FORMAT	GENMASK(15, 8)
#define PRP_MFDI_ADDRH		0x0808
#define PRP_MFDI_ADDRL(n)	(0x080c + 4 * (n))
#define PRP_MFDI_STRIDE(n)	(0x0818 + 4 * (n))
#define PRP_MFDI_CROP_START	0x0824
#define PRP_MFDI_CROP_SIZE	0x0828
#define PRP_MFDI_PICTURE	0x082c
#define PRP_ROI_CTRL		0x0848
#define PRP_ROI_MAP_ADDRL	0x084c
#define PRP_FRM_WH		0x0898
#define PRP_DS_COMMON		0x0988
#define PRP_DS_Y_ADDRL		0x09c0
#define PRP_DS_C_ADDRL		0x09c4
#define PRP_DS_TBUF_ADDRL	0x09cc
#define IMD_CTRL		0x0c00
#define  IMD_WIDTH_D8M1		GENMASK(9, 0)
#define  IMD_HEIGHT_D8M1	GENMASK(19, 10)
#define  IMD_LINE_ADDRH		GENMASK(22, 21)
#define  IMD_AXI_ID		GENMASK(26, 23)
#define IMD_LINE_ADDRL		0x0c04
#define ME_TOP_CTRL		0x1000
#define  ME_SLICE_TYPE		GENMASK(5, 4)
#define  ME_SLICE_I		2
#define  ME_WIDTH_M1		GENMASK(18, 6)
#define  ME_HEIGHT_M1		GENMASK(31, 19)
#define DQME_WDMA_CFG		0x1004
#define  DQME_WDMA_ID		GENMASK(3, 0)
#define  DQME_NOT_A_REFERENCE	BIT(29)
#define DQME_WDMA_ADDRL		0x100c
#define DQME_RDMA_ADDRL(n)	(0x1010 + 4 * (n))
#define DQME_SEARCH_CFG		0x1018
#define DQME_CACHE_CFG		0x101c
#define RDO_TOP			0x1400
#define  RDO_SLICE_TYPE		GENMASK(4, 3)
#define  RDO_SLICE_I		2
#define  RDO_WIDTH_D8M1		GENMASK(15, 6)
#define  RDO_HEIGHT_D8M1	GENMASK(25, 16)
#define RDO_COL_ADDRL		0x1404
#define RDO_COL_RD_ADDRL	0x1408
#define RDO_UPMV_ADDRL		0x140c
#define RDO_UPMODE_ADDRL	0x1410
#define RDO_DMA_COMMON0		0x1414
#define  RDO_DMA_IDS		GENMASK(31, 8)
#define RDO_DMA_COMMON1		0x1418
#define  RDO_UPREC_RID		GENMASK(3, 0)
#define RDO_SYN			0x1420
#define RDO_PREMD_PARA		0x1424
#define  RDO_PREMD_QP		GENMASK(29, 24)
#define RDO_PREMD_SIZE		0x14ec
#define  RDO_PREMD_WIDTH	GENMASK(9, 0)
#define  RDO_PREMD_HEIGHT	GENMASK(19, 10)
#define LPF_COMMON		0x1800
#define  LPF_BYPASS_ALL		BIT(30)
#define  LPF_FRAME_START	BIT(31)
#define LPF_FRM_SIZE		0x1804
#define LPF_SLC_CTRL		0x1808
#define  LPF_SLC_END		GENMASK(19, 10)
#define  LPF_SLC_START		BIT(31)
#define LPF_DBK_ADDRL		0x180c
#define LPF_DBK_MISC		0x1810
#define  LPF_BUF_AXI_ID		GENMASK(5, 2)
#define  LPF_BUF_STRIDE		GENMASK(13, 6)
#define LPF_DBK_CONF		0x1814
#define  LPF_DBK_DISABLED	GENMASK(15, 14)
#define LPF_MDSAO_CTRL0		0x1818
#define  LPF_MDSAO_DISABLE	BIT(0)
#define LPF_SAO_ADDRL		0x1830
#define LPF_SAO_MISC		0x1834
#define FBC_COMMON0		0x1858
#define  FBC_MODE_NV21		2
#define  FBC_OUTSTANDING	FIELD_PREP(GENMASK(9, 6), 8)
#define FBC_COMMON1		0x185c
#define FBC_ADDRL(n)		(0x1860 + 4 * (n))
#define FBC_RING_ADDRL(n)	(0x1878 + 4 * (n))
#define EC_TOP			0x1c00
#define  EC_SLICE_TYPE		GENMASK(3, 2)
#define  EC_SLICE_I		2
#define  EC_WIDTH_D8M1		GENMASK(14, 5)
#define  EC_HEIGHT_D8M1		GENMASK(24, 15)
#define  EC_QP			GENMASK(30, 25)
#define EC_SYN			0x1c04
#define  EC_SYN_CABAC		BIT(5)
#define  EC_SYN_MERGE_NUM_2	BIT(12)
#define EC_DMA0			0x1c08
#define  EC_DMA0_OFFSET		GENMASK(5, 0)
#define EC_DMA_ADDRL(n)		(0x1c08 + 4 * (n))
#define EC_DMA6			0x1c20
#define  EC_DMA6_ADDR_HI	GENMASK(1, 0)
#define  EC_NB_WID		GENMASK(19, 16)
#define  EC_NB_RID		GENMASK(23, 20)
#define EC_DMA7			0x1c24
#define EC_HDR_INF		0x1c28
#define  EC_HDR_END		BIT(0)
#define EC_LENGTH		0x1c78
#define FBD_TOP			0x2000
#define  FBD_TOP_START		BIT(15)
#define FBD_PREFIX		0x2010
#define FBD_ADDRL(n)		(0x2014 + 4 * (n))
#define TOP_SW_RST		0x3c00
#define  TOP_SW_RST_ALL		GENMASK(13, 0)

#define TAHOE_SIZE_WH(w, h)	((w) | ((h) << 16))
#define TAHOE_DIRECT_QP		26

/* Scratch layout inside ctx->pool_dma (36 MiB) for direct register encoding. */
#define DIRECT_OFF_IMD		0x0000000
#define DIRECT_OFF_DQME		0x0010000
#define DIRECT_OFF_RDO_COL	0x0050000
#define DIRECT_OFF_RDO_UPMV	0x0090000
#define DIRECT_OFF_RDO_UPMODE	0x00d0000
#define DIRECT_OFF_DBK		0x00e0000
#define DIRECT_OFF_SAO		0x0160000
#define DIRECT_OFF_FBC_HY	0x0200000
#define DIRECT_OFF_FBC_HCB	0x0280000
#define DIRECT_OFF_FBC_HCR	0x0300000
#define DIRECT_OFF_FBC_BY	0x0400000
#define DIRECT_SIZE_FBC_BY	0x0900000
#define DIRECT_OFF_FBC_BCB	0x0d00000
#define DIRECT_SIZE_FBC_BC	0x0280000
#define DIRECT_OFF_FBC_BCR	0x0f80000
#define DIRECT_OFF_EC_NB	0x1200000
#define DIRECT_SIZE_EC_NB	0x0080000
#define DIRECT_OFF_SCALER	0x1280000
#define DIRECT_OFF_READS	0x12c0000
#define DIRECT_OFF_STREAM	0x1400000
#define DIRECT_SIZE_STREAM	0x1000000	/* 16 MiB, ends at 36 MiB */

/* Scratch 0 is the command register; the firmware answers in it. */
#define TAHOE_CMD		VRISC_SCRATCH(0)
#define  TAHOE_CMD_CREATE	1
#define  TAHOE_CMD_DESTROY	2
#define  TAHOE_CMD_ENCODE	3
#define  TAHOE_CMD_SET_PARAMS	4
#define  TAHOE_CMD_GET_HEADERS	6
#define  TAHOE_CMD_PING		0x50
#define  TAHOE_CMD_DONE		BIT(16)
#define  TAHOE_CMD_ERROR	BIT(17)
#define TAHOE_CHANNEL		VRISC_SCRATCH(1)
#define TAHOE_PING		VRISC_SCRATCH(2)	/* inverted by the firmware */

/* What the firmware tells about itself. The hardware does not use these. */
#define TAHOE_FW_COUNTER	VRISC_DEBUG(0)
#define TAHOE_FW_IDENT		VRISC_DEBUG(1)
#define  TAHOE_FW_IDENT_MAGIC	GENMASK(31, 16)
#define  TAHOE_FW_MAGIC		0x4c43
#define  TAHOE_FW_IDENT_ENCODES	BIT(8)
#define  TAHOE_FW_IDENT_VERSION	GENMASK(7, 0)
#define TAHOE_FW_MISA		VRISC_DEBUG(2)
#define TAHOE_FW_ADDRESS	VRISC_DEBUG(3)
#define TAHOE_FW_TRAP		VRISC_DEBUG(4)
#define TAHOE_FW_TRAP_PC	VRISC_DEBUG(5)
#define TAHOE_FW_TRAP_VALUE	VRISC_DEBUG(6)
#define TAHOE_FW_NUM_DEBUG	8

/*
 * The meaning of the other scratch registers depends on the command.
 *
 * TAHOE_CMD_CREATE: the datasheet puts the pool address in scratch registers
 * 30 and 31. The vendor's V4L2 driver, which is shipped with this firmware,
 * moved it to the two registers used here, and gets the frame type and the
 * channel number back in 30 and 31.
 */
#define CREATE_CODEC		VRISC_SCRATCH(2)
#define  CREATE_CODEC_H264	0
#define  CREATE_CODEC_HEVC	1
#define CREATE_PROFILE		VRISC_SCRATCH(3)
#define  CREATE_PROFILE_AUTO	0
#define CREATE_LEVEL		VRISC_SCRATCH(4)
#define  CREATE_LEVEL_AUTO	0
#define CREATE_INPUT_FORMAT	VRISC_SCRATCH(5)
#define  INPUT_FORMAT_NV21	0
#define  INPUT_FORMAT_NV12	1
#define  INPUT_FORMAT_YUV420	2
#define CREATE_ROTATION		VRISC_SCRATCH(7)
#define CREATE_CROP_SIZE	VRISC_SCRATCH(9)
#define CREATE_CROP_START	VRISC_SCRATCH(10)
#define CREATE_WIDTH		VRISC_SCRATCH(15)
#define CREATE_HEIGHT		VRISC_SCRATCH(16)
#define CREATE_RC_MODE		VRISC_SCRATCH(17)
#define  RC_MODE_MODE		GENMASK(7, 0)
#define  RC_MODE_CBR		1
#define  RC_MODE_VBR		2
#define  RC_MODE_INIT_QP	GENMASK(15, 8)
#define CREATE_BITRATE		VRISC_SCRATCH(18)
#define CREATE_FPS		VRISC_SCRATCH(19)
#define CREATE_GOP		VRISC_SCRATCH(20)
#define CREATE_COLOR		VRISC_SCRATCH(23)
#define CREATE_GOLDEN_MATCH	VRISC_SCRATCH(28)
#define CREATE_POOL_HI		VCE_SCRATCH(12)
#define CREATE_POOL_LO		VCE_SCRATCH(13)

/* TAHOE_CMD_SET_PARAMS */
#define PARAMS_BITRATE		VRISC_SCRATCH(2)
#define PARAMS_GOP		VRISC_SCRATCH(3)
#define PARAMS_FPS		VRISC_SCRATCH(4)
#define PARAMS_RC_MODE		VRISC_SCRATCH(5)

/* TAHOE_CMD_GET_HEADERS: the firmware returns the addresses it wrote to. */
#define HEADERS_VPS		VCE_SCRATCH(9)
#define HEADERS_SPS		VCE_SCRATCH(10)
#define HEADERS_PPS		VCE_SCRATCH(11)
#define HEADERS_SIZES		VCE_SCRATCH(12)
#define  HEADERS_SIZES_PPS	GENMASK(7, 0)
#define  HEADERS_SIZES_SPS	GENMASK(15, 8)
#define  HEADERS_SIZES_VPS	GENMASK(23, 16)
#define HEADERS_ADDR_HI		VCE_SCRATCH(13)
#define  HEADERS_ADDR_HI_SPS	GENMASK(1, 0)
#define  HEADERS_ADDR_HI_PPS	GENMASK(3, 2)
#define  HEADERS_ADDR_HI_VPS	GENMASK(5, 4)

/* TAHOE_CMD_ENCODE */
#define ENCODE_ADDR_HI		VRISC_SCRATCH(3)
#define  ENCODE_ADDR_HI_Y	GENMASK(1, 0)
#define  ENCODE_ADDR_HI_U	GENMASK(3, 2)
#define  ENCODE_ADDR_HI_V	GENMASK(5, 4)
#define ENCODE_DOWNSCALE	VRISC_SCRATCH(14)
#define ENCODE_FRAME_TYPE	VRISC_SCRATCH(15)
#define  FRAME_TYPE_FORCE_IDR	2
#define ENCODE_STRIDE(n)	VRISC_SCRATCH(25 + (n))
#define ENCODE_ADDR(n)		VRISC_SCRATCH(29 + (n))
#define ENCODE_CFG		VCE_SCRATCH(15)
#define  ENCODE_CFG_PRP		BIT(0)
#define  ENCODE_CFG_IMD		BIT(1)
#define  ENCODE_CFG_TCTRL	BIT(5)
#define  ENCODE_CFG_FBCD	BIT(6)
/* Valid when the frame is done. 0 and 1 are key frames. */
#define RESULT_FRAME_TYPE	VRISC_SCRATCH(30)
#define  RESULT_LAST_KEY_TYPE	1

/* Values from the vendor driver, which does not explain them. */
#define DQME_SEARCH_START	0x840
#define DQME_SEARCH_H264	0x9a840
#define DQME_SEARCH_HEVC	0x66840

#define TAHOE_PRELOAD_SIZE_M1	64
/* The image is smaller; the vendor driver gives the firmware this much. */
#define TAHOE_FW_BUF_SIZE	SZ_4M
/* The vendor driver waits forever. These limits are ours, not specified ones. */
#define TAHOE_BOOT_TIMEOUT_MS	500
#define TAHOE_CMD_TIMEOUT_US	500000
#define TAHOE_FRAME_TIMEOUT_MS	1000

/* What the vendor driver gives each channel. */
#define TAHOE_MAX_CHANNELS	4
#define TAHOE_POOL_SIZE		(36 * SZ_1M)
#define TAHOE_HEADER_BUF_SIZE	SZ_1M
#define TAHOE_INIT_QP		30

#define TAHOE_NUM_HEADERS	3
#define TAHOE_HEADERS_MAX	(TAHOE_NUM_HEADERS * 255)

#define TAHOE_MIN_SIZE		128
#define TAHOE_MAX_WIDTH		3840
#define TAHOE_MAX_HEIGHT	2160
#define TAHOE_STRIDE_ALIGN	16
#define TAHOE_MAX_STRIDE	4096
#define TAHOE_MAX_CODED_SIZE	SZ_32M

#define TAHOE_DEFAULT_WIDTH	1280
#define TAHOE_DEFAULT_HEIGHT	720
#define TAHOE_DEFAULT_FPS	30
#define TAHOE_MAX_FPS		240

#define TAHOE_FW_NAME		"meson/venc/lc_a9_tahoe.bin"
#define TAHOE_PING_VALUE	0x5aa5c33c

static bool ping;
module_param(ping, bool, 0444);
MODULE_PARM_DESC(ping, "Test the firmware with a ping when the driver starts");

struct tahoe_ctx;

struct tahoe {
	struct device *dev;
	void __iomem *regs;
	struct clk *clk;
	int irq;

	/* The firmware may write to its memory, so each start gets a new copy. */
	void *fw_image;
	size_t fw_size;
	void *fw_cpu;
	dma_addr_t fw_dma;

	wait_queue_head_t wait;
	spinlock_t lock;	/* protects irq_seen */
	u32 irq_seen;

	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex dev_lock;	/* serializes ioctls and queue operations */
	struct ida channels;

	/* Protects the command registers and the members below. */
	struct mutex hw_lock;
	struct tahoe_ctx *running;	/* whose frame is in the encoder */
	unsigned long deadline;		/* of that frame */
	struct delayed_work watchdog;
	unsigned int boots;		/* number of firmware starts */
	bool hung;
	bool direct;			/* direct register H.264 encoder */
};

enum tahoe_ctx_flag {
	TAHOE_CTX_PARAMS_CHANGED,
	TAHOE_CTX_FORCE_IDR,
};

struct tahoe_ctx {
	struct v4l2_fh fh;
	struct tahoe *tahoe;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *bitrate;
	struct v4l2_ctrl *bitrate_mode;
	struct v4l2_ctrl *gop;
	struct v4l2_ctrl *h264_profile;

	struct v4l2_pix_format_mplane src_fmt;
	struct v4l2_pix_format_mplane dst_fmt;
	unsigned int fps;

	unsigned long flags;		/* enum tahoe_ctx_flag */
	spinlock_t drain_lock;		/* a drain request against a frame's end */
	u32 src_sequence;
	u32 dst_sequence;

	int channel;
	unsigned int boot;		/* the start that knows the channel, or 0 */
	unsigned int frames;		/* sent since the channel was created */

	void *pool_cpu;
	dma_addr_t pool_dma;
	void *header_cpu;
	dma_addr_t header_dma;
	u8 headers[TAHOE_HEADERS_MAX];
	unsigned int headers_len;
};

struct tahoe_format {
	u32 fourcc;
	u32 input_format;
};

static const struct tahoe_format tahoe_src_formats[] = {
	{ V4L2_PIX_FMT_NV12,	INPUT_FORMAT_NV12 },
	{ V4L2_PIX_FMT_NV12M,	INPUT_FORMAT_NV12 },
	{ V4L2_PIX_FMT_NV21,	INPUT_FORMAT_NV21 },
	{ V4L2_PIX_FMT_NV21M,	INPUT_FORMAT_NV21 },
	{ V4L2_PIX_FMT_YUV420,	INPUT_FORMAT_YUV420 },
	{ V4L2_PIX_FMT_YUV420M,	INPUT_FORMAT_YUV420 },
};

static const struct tahoe_format tahoe_dst_formats[] = {
	{ V4L2_PIX_FMT_HEVC },
	{ V4L2_PIX_FMT_H264 },
};

static const struct v4l2_event tahoe_eos_event = {
	.type = V4L2_EVENT_EOS,
};

static struct tahoe_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct tahoe_ctx, fh);
}

static const struct tahoe_format *
tahoe_find_format(const struct tahoe_format *formats, unsigned int num,
		  u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < num; i++)
		if (formats[i].fourcc == fourcc)
			return &formats[i];

	return NULL;
}

static const struct tahoe_format *tahoe_find_src(u32 fourcc)
{
	return tahoe_find_format(tahoe_src_formats,
				 ARRAY_SIZE(tahoe_src_formats), fourcc);
}

static const struct tahoe_format *tahoe_find_dst(u32 fourcc)
{
	return tahoe_find_format(tahoe_dst_formats,
				 ARRAY_SIZE(tahoe_dst_formats), fourcc);
}

/* Interrupts and firmware start */

static irqreturn_t tahoe_irq(int irq, void *data)
{
	struct tahoe *tahoe = data;
	u32 stat, seen = 0;
	int i;

	/*
	 * The interrupt is edge-triggered: a bit that is set between the read
	 * and the clear gives no new edge, so look again.
	 */
	for (i = 0; i < 4; i++) {
		stat = readl(tahoe->regs + VRISC_IRQ_STAT);
		if (!stat)
			break;

		/* Status bits are cleared by writing 0 to them. */
		writel(~stat, tahoe->regs + VRISC_IRQ_STAT);
		seen |= stat;
	}

	if (!seen)
		return IRQ_NONE;

	spin_lock(&tahoe->lock);
	tahoe->irq_seen |= seen;
	spin_unlock(&tahoe->lock);

	wake_up(&tahoe->wait);

	return seen & VRISC_IRQ_FRAME_DONE ? IRQ_WAKE_THREAD : IRQ_HANDLED;
}

static bool tahoe_irq_was_seen(struct tahoe *tahoe, u32 bit)
{
	guard(spinlock_irqsave)(&tahoe->lock);

	return tahoe->irq_seen & bit;
}

static void tahoe_irq_forget(struct tahoe *tahoe)
{
	guard(spinlock_irqsave)(&tahoe->lock);

	tahoe->irq_seen = 0;
}

static bool tahoe_is_ready(struct tahoe *tahoe)
{
	return tahoe_irq_was_seen(tahoe, VRISC_IRQ_SCR_WRITE) &&
	       readl(tahoe->regs + TAHOE_CMD) == TAHOE_CMD_DONE;
}

static void tahoe_print_state(struct tahoe *tahoe, const char *step)
{
	dev_err(tahoe->dev,
		"%s timed out: irq seen %#x, stat %#x, mask %#x, corecfg %#x, cmd %#x\n",
		step, tahoe->irq_seen,
		readl(tahoe->regs + VRISC_IRQ_STAT),
		readl(tahoe->regs + VRISC_IRQ_MASK),
		readl(tahoe->regs + VRISC_CORECFG),
		readl(tahoe->regs + TAHOE_CMD));
	dev_err(tahoe->dev,
		"firmware: ident %#x, counter %#x, address %#x, trap %#x at %#x value %#x\n",
		readl(tahoe->regs + TAHOE_FW_IDENT),
		readl(tahoe->regs + TAHOE_FW_COUNTER),
		readl(tahoe->regs + TAHOE_FW_ADDRESS),
		readl(tahoe->regs + TAHOE_FW_TRAP),
		readl(tahoe->regs + TAHOE_FW_TRAP_PC),
		readl(tahoe->regs + TAHOE_FW_TRAP_VALUE));
}

static void tahoe_top_reset(struct tahoe *tahoe)
{
	writel(TOP_SW_RST_ALL, tahoe->regs + TOP_SW_RST);
	writel(0, tahoe->regs + TOP_SW_RST);
}

/*
 * The processor looks at the run bit only when it leaves reset. Clearing the
 * bit does not stop it, the reset after that does.
 */
static void tahoe_stop(struct tahoe *tahoe)
{
	writel(0, tahoe->regs + VRISC_CORECFG);
	tahoe_top_reset(tahoe);
	/* Read back, so that the reset arrives before a clock goes off. */
	readl(tahoe->regs + TOP_SW_RST);
}

static int tahoe_boot(struct tahoe *tahoe)
{
	unsigned long timeout = msecs_to_jiffies(TAHOE_BOOT_TIMEOUT_MS);
	unsigned int i;

	memcpy(tahoe->fw_cpu, tahoe->fw_image, tahoe->fw_size);

	tahoe_irq_forget(tahoe);
	/* An earlier command may have masked the interrupts awaited here. */
	writel(0, tahoe->regs + VRISC_IRQ_MASK);

	writel(lower_32_bits(tahoe->fw_dma), tahoe->regs + VRISC_MBASE);
	writel(FIELD_PREP(VRISC_MISC_MBASE_HI, upper_32_bits(tahoe->fw_dma)),
	       tahoe->regs + VRISC_MISC);
	writel(VRISC_MPRELOAD_EN |
	       FIELD_PREP(VRISC_MPRELOAD_SIZE_M1, TAHOE_PRELOAD_SIZE_M1),
	       tahoe->regs + VRISC_MPRELOAD);

	if (!wait_event_timeout(tahoe->wait,
				tahoe_irq_was_seen(tahoe, VRISC_IRQ_PRELOAD),
				timeout)) {
		tahoe_print_state(tahoe, "firmware preload");
		return -ETIMEDOUT;
	}

	/* What the firmware reports must come from this start. */
	for (i = 0; i < TAHOE_FW_NUM_DEBUG; i++)
		writel(0, tahoe->regs + VRISC_DEBUG(i));

	/* Only a reply sent after the processor starts counts as ready. */
	tahoe_irq_forget(tahoe);
	writel(VRISC_CORECFG_RUN, tahoe->regs + VRISC_CORECFG);

	if (!wait_event_timeout(tahoe->wait, tahoe_is_ready(tahoe), timeout)) {
		tahoe_print_state(tahoe, "firmware start");
		return -ETIMEDOUT;
	}

	return 0;
}

/* Commands. The caller of each function holds hw_lock. */

/*
 * Stop the encoder, so that it cannot write to memory that a stream is about
 * to free. It works again after the next runtime resume.
 */
static void tahoe_set_hung(struct tahoe *tahoe)
{
	lockdep_assert_held(&tahoe->hw_lock);

	tahoe_stop(tahoe);
	tahoe->hung = true;
}

static void tahoe_cmd_begin(struct tahoe_ctx *ctx)
{
	struct tahoe *tahoe = ctx->tahoe;

	lockdep_assert_held(&tahoe->hw_lock);

	/* Replies are polled for; only the end of a frame interrupts. */
	writel(VRISC_IRQ_FRAME_START | VRISC_IRQ_SCR_WRITE |
	       VRISC_IRQ_RDMA_DONE | VRISC_IRQ_PRELOAD,
	       tahoe->regs + VRISC_IRQ_MASK);
	writel(ctx->channel, tahoe->regs + TAHOE_CHANNEL);
}

static int tahoe_cmd_run(struct tahoe *tahoe, u32 cmd, const char *name)
{
	u32 reply;
	int ret;

	lockdep_assert_held(&tahoe->hw_lock);

	writel(0, tahoe->regs + VRISC_EIRQ_MASK);
	writel(cmd, tahoe->regs + TAHOE_CMD);

	ret = readl_poll_timeout(tahoe->regs + TAHOE_CMD, reply,
				 reply == TAHOE_CMD_DONE ||
				 reply == TAHOE_CMD_ERROR,
				 10, TAHOE_CMD_TIMEOUT_US);
	if (ret) {
		tahoe_print_state(tahoe, name);
		tahoe_set_hung(tahoe);
		return ret;
	}

	if (reply == TAHOE_CMD_ERROR) {
		dev_err(tahoe->dev, "%s: the firmware reports an error\n", name);
		return -EIO;
	}

	return 0;
}

/*
 * Send one ping, then stop the processor. The counter is read twice before and
 * twice after the stop: it must move, and then stand still. The stop resets
 * the registers, so the counter may stand at 0, and the rest is read before.
 */
static void tahoe_ping(struct tahoe *tahoe)
{
	u32 answer, count[4], ident, misa, address, trap, trap_pc;

	guard(mutex)(&tahoe->hw_lock);

	count[0] = readl(tahoe->regs + TAHOE_FW_COUNTER);
	writel(TAHOE_PING_VALUE, tahoe->regs + TAHOE_PING);
	if (tahoe_cmd_run(tahoe, TAHOE_CMD_PING, "ping"))
		return;

	answer = readl(tahoe->regs + TAHOE_PING);
	usleep_range(1000, 2000);
	count[1] = readl(tahoe->regs + TAHOE_FW_COUNTER);
	ident = readl(tahoe->regs + TAHOE_FW_IDENT);
	misa = readl(tahoe->regs + TAHOE_FW_MISA);
	address = readl(tahoe->regs + TAHOE_FW_ADDRESS);
	trap = readl(tahoe->regs + TAHOE_FW_TRAP);
	trap_pc = readl(tahoe->regs + TAHOE_FW_TRAP_PC);

	tahoe_stop(tahoe);
	usleep_range(1000, 2000);
	count[2] = readl(tahoe->regs + TAHOE_FW_COUNTER);
	usleep_range(1000, 2000);
	count[3] = readl(tahoe->regs + TAHOE_FW_COUNTER);

	dev_info(tahoe->dev,
		 "ping %s: sent %#x, answer %#x, version %lu, counter %u to %u, after the stop %u to %u%s\n",
		 answer == (u32)~TAHOE_PING_VALUE ? "passed" : "FAILED",
		 TAHOE_PING_VALUE, answer,
		 FIELD_GET(TAHOE_FW_IDENT_VERSION, ident),
		 count[0], count[1], count[2], count[3],
		 count[2] == count[3] ? "" : ", STILL RUNS");
	dev_info(tahoe->dev, "processor: misa %#x, runs at %#x, trap %#x at %#x\n",
		 misa, address, trap, trap_pc);
}

static u32 tahoe_rc_mode(struct tahoe_ctx *ctx)
{
	if (v4l2_ctrl_g_ctrl(ctx->bitrate_mode) ==
	    V4L2_MPEG_VIDEO_BITRATE_MODE_VBR)
		return RC_MODE_VBR;

	return RC_MODE_CBR;
}

static u32 tahoe_profile(struct tahoe_ctx *ctx)
{
	if (ctx->dst_fmt.pixelformat != V4L2_PIX_FMT_H264)
		return CREATE_PROFILE_AUTO;

	/* The firmware takes profile_idc. */
	switch (v4l2_ctrl_g_ctrl(ctx->h264_profile)) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
		return 66;
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		return 77;
	default:
		return 100;
	}
}

static int tahoe_create_channel(struct tahoe_ctx *ctx)
{
	void __iomem *regs = ctx->tahoe->regs;
	bool hevc = ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HEVC;

	tahoe_cmd_begin(ctx);

	writel(hevc ? CREATE_CODEC_HEVC : CREATE_CODEC_H264,
	       regs + CREATE_CODEC);
	writel(tahoe_find_src(ctx->src_fmt.pixelformat)->input_format,
	       regs + CREATE_INPUT_FORMAT);
	writel(ctx->src_fmt.width, regs + CREATE_WIDTH);
	writel(ctx->src_fmt.height, regs + CREATE_HEIGHT);
	writel(upper_32_bits(ctx->pool_dma), regs + CREATE_POOL_HI);
	writel(lower_32_bits(ctx->pool_dma), regs + CREATE_POOL_LO);
	writel(v4l2_ctrl_g_ctrl(ctx->bitrate), regs + CREATE_BITRATE);
	writel(ctx->fps, regs + CREATE_FPS);
	writel(v4l2_ctrl_g_ctrl(ctx->gop), regs + CREATE_GOP);
	writel(tahoe_profile(ctx), regs + CREATE_PROFILE);
	writel(CREATE_LEVEL_AUTO, regs + CREATE_LEVEL);
	writel(FIELD_PREP(RC_MODE_MODE, tahoe_rc_mode(ctx)) |
	       FIELD_PREP(RC_MODE_INIT_QP, TAHOE_INIT_QP),
	       regs + CREATE_RC_MODE);
	writel(0, regs + CREATE_ROTATION);
	writel(0, regs + CREATE_CROP_START);
	writel(0, regs + CREATE_CROP_SIZE);
	writel(0, regs + CREATE_COLOR);
	writel(0, regs + CREATE_GOLDEN_MATCH);

	return tahoe_cmd_run(ctx->tahoe, TAHOE_CMD_CREATE, "create channel");
}

static int tahoe_add_header(struct tahoe_ctx *ctx, unsigned int index,
			    unsigned int reg, u32 addr_hi, u32 size)
{
	struct tahoe *tahoe = ctx->tahoe;
	u64 addr = (u64)addr_hi << 32 | readl(tahoe->regs + reg);
	u64 start = ctx->header_dma + index * TAHOE_HEADER_BUF_SIZE;

	if (!size || addr < start ||
	    addr + size > start + TAHOE_HEADER_BUF_SIZE) {
		dev_err(tahoe->dev, "bad header %u: %u bytes at %#llx\n",
			index, size, addr);
		return -EIO;
	}

	memcpy(ctx->headers + ctx->headers_len,
	       ctx->header_cpu + (addr - ctx->header_dma), size);
	ctx->headers_len += size;

	return 0;
}

static int tahoe_get_headers(struct tahoe_ctx *ctx)
{
	void __iomem *regs = ctx->tahoe->regs;
	dma_addr_t vps = ctx->header_dma;
	dma_addr_t sps = vps + TAHOE_HEADER_BUF_SIZE;
	dma_addr_t pps = sps + TAHOE_HEADER_BUF_SIZE;
	u32 hi, sizes;
	int ret;

	tahoe_cmd_begin(ctx);

	writel(lower_32_bits(vps), regs + HEADERS_VPS);
	writel(lower_32_bits(sps), regs + HEADERS_SPS);
	writel(lower_32_bits(pps), regs + HEADERS_PPS);
	writel(FIELD_PREP(HEADERS_ADDR_HI_VPS, upper_32_bits(vps)) |
	       FIELD_PREP(HEADERS_ADDR_HI_SPS, upper_32_bits(sps)) |
	       FIELD_PREP(HEADERS_ADDR_HI_PPS, upper_32_bits(pps)),
	       regs + HEADERS_ADDR_HI);

	ret = tahoe_cmd_run(ctx->tahoe, TAHOE_CMD_GET_HEADERS, "get headers");
	if (ret)
		return ret;

	hi = readl(regs + HEADERS_ADDR_HI);
	sizes = readl(regs + HEADERS_SIZES);
	ctx->headers_len = 0;

	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HEVC) {
		ret = tahoe_add_header(ctx, 0, HEADERS_VPS,
				       FIELD_GET(HEADERS_ADDR_HI_VPS, hi),
				       FIELD_GET(HEADERS_SIZES_VPS, sizes));
		if (ret)
			return ret;
	}

	ret = tahoe_add_header(ctx, 1, HEADERS_SPS,
			       FIELD_GET(HEADERS_ADDR_HI_SPS, hi),
			       FIELD_GET(HEADERS_SIZES_SPS, sizes));
	if (ret)
		return ret;

	return tahoe_add_header(ctx, 2, HEADERS_PPS,
				FIELD_GET(HEADERS_ADDR_HI_PPS, hi),
				FIELD_GET(HEADERS_SIZES_PPS, sizes));
}

static int tahoe_set_params(struct tahoe_ctx *ctx)
{
	void __iomem *regs = ctx->tahoe->regs;

	tahoe_cmd_begin(ctx);

	writel(ctx->fps, regs + PARAMS_FPS);
	writel(v4l2_ctrl_g_ctrl(ctx->gop), regs + PARAMS_GOP);
	writel(v4l2_ctrl_g_ctrl(ctx->bitrate), regs + PARAMS_BITRATE);
	writel(tahoe_rc_mode(ctx), regs + PARAMS_RC_MODE);

	return tahoe_cmd_run(ctx->tahoe, TAHOE_CMD_SET_PARAMS, "set parameters");
}

/* Bytes per line and lines of one colour plane, for a given luma stride. */
static u32 tahoe_plane_stride(const struct v4l2_format_info *info,
			      unsigned int plane, u32 stride)
{
	return plane ? stride * info->bpp[plane] / info->hdiv : stride;
}

static u32 tahoe_plane_lines(const struct v4l2_format_info *info,
			     unsigned int plane, u32 height)
{
	return plane ? height / info->vdiv : height;
}

static int tahoe_encode(struct tahoe_ctx *ctx, struct vb2_buffer *src)
{
	const struct v4l2_pix_format_mplane *fmt = &ctx->src_fmt;
	const struct v4l2_format_info *info = v4l2_format_info(fmt->pixelformat);
	void __iomem *regs = ctx->tahoe->regs;
	u32 luma_stride = fmt->plane_fmt[0].bytesperline;
	dma_addr_t addr[3] = {};
	unsigned int i;
	u32 search;

	for (i = 0; i < info->comp_planes; i++) {
		if (i < info->mem_planes)
			addr[i] = vb2_dma_contig_plane_dma_addr(src, i);
		else
			addr[i] = addr[i - 1] +
				  tahoe_plane_stride(info, i - 1, luma_stride) *
				  tahoe_plane_lines(info, i - 1, fmt->height);
	}

	tahoe_cmd_begin(ctx);

	writel(ENCODE_CFG_PRP | ENCODE_CFG_IMD | ENCODE_CFG_TCTRL |
	       ENCODE_CFG_FBCD, regs + ENCODE_CFG);
	writel(0, regs + ENCODE_DOWNSCALE);

	for (i = 0; i < info->comp_planes; i++)
		writel(tahoe_plane_stride(info, i, luma_stride),
		       regs + ENCODE_STRIDE(i));

	/* Like the vendor driver, write this only to ask for a key frame. */
	if (test_and_clear_bit(TAHOE_CTX_FORCE_IDR, &ctx->flags))
		writel(FRAME_TYPE_FORCE_IDR, regs + ENCODE_FRAME_TYPE);

	if (ctx->frames <= 1)
		search = DQME_SEARCH_START;
	else if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_H264)
		search = DQME_SEARCH_H264;
	else
		search = DQME_SEARCH_HEVC;
	writel(search, regs + DQME_SEARCH_CFG);

	for (i = 0; i < ARRAY_SIZE(addr); i++)
		writel(lower_32_bits(addr[i]), regs + ENCODE_ADDR(i));
	writel(FIELD_PREP(ENCODE_ADDR_HI_Y, upper_32_bits(addr[0])) |
	       FIELD_PREP(ENCODE_ADDR_HI_U, upper_32_bits(addr[1])) |
	       FIELD_PREP(ENCODE_ADDR_HI_V, upper_32_bits(addr[2])),
	       regs + ENCODE_ADDR_HI);

	return tahoe_cmd_run(ctx->tahoe, TAHOE_CMD_ENCODE, "encode frame");
}

/* Copy the finished frame out of the channel's pool. */
static int tahoe_read_frame(struct tahoe_ctx *ctx, struct vb2_buffer *dst,
			    bool *key)
{
	struct tahoe *tahoe = ctx->tahoe;
	u32 lo = readl(tahoe->regs + EC_DMA0);
	u32 hi = readl(tahoe->regs + EC_DMA6);
	u32 len = readl(tahoe->regs + EC_LENGTH);
	u32 type = readl(tahoe->regs + RESULT_FRAME_TYPE);
	u32 headers_len = 0;
	u64 addr;
	u8 *out;

	/* The low bits are an offset, and the frame starts before it. */
	addr = (u64)FIELD_GET(EC_DMA6_ADDR_HI, hi) << 32 |
	       (lo & ~EC_DMA0_OFFSET);

	if (!len || len > TAHOE_POOL_SIZE || addr < ctx->pool_dma ||
	    addr + len > ctx->pool_dma + TAHOE_POOL_SIZE) {
		dev_err(tahoe->dev,
			"coded frame outside the pool: %u bytes at %#llx, pool at %pad\n",
			len, addr, &ctx->pool_dma);
		return -EIO;
	}

	*key = type <= RESULT_LAST_KEY_TYPE;

	/* A channel starts with a key frame, whatever the register says. */
	if (ctx->frames == 1 && !*key) {
		dev_warn(tahoe->dev, "first frame has type %u\n", type);
		*key = true;
	}

	/* Repeat the headers, so that decoding can start at any key frame. */
	if (*key)
		headers_len = ctx->headers_len;

	if (headers_len + len > vb2_plane_size(dst, 0)) {
		dev_err(tahoe->dev, "coded frame of %u bytes does not fit\n",
			headers_len + len);
		return -ENOSPC;
	}

	out = vb2_plane_vaddr(dst, 0);
	if (!out)
		return -ENOMEM;

	memcpy(out, ctx->headers, headers_len);
	memcpy(out + headers_len, ctx->pool_cpu + (addr - ctx->pool_dma), len);
	vb2_set_plane_payload(dst, 0, headers_len + len);

	return 0;
}

/* Direct-register H.264 I-frame encoder (zero firmware) */

struct tahoe_bs {
	u8 buf[64];
	u32 bits;
};

static void tahoe_bs_u(struct tahoe_bs *bs, unsigned int n, u32 val)
{
	while (n--) {
		if (val & BIT(n))
			bs->buf[bs->bits >> 3] |= BIT(7 - (bs->bits & 7));
		bs->bits++;
	}
}

static void tahoe_bs_ue(struct tahoe_bs *bs, u32 val)
{
	u32 code = val + 1;
	unsigned int bits = fls(code);

	tahoe_bs_u(bs, bits - 1, 0);
	tahoe_bs_u(bs, bits, code);
}

static void tahoe_bs_se(struct tahoe_bs *bs, s32 val)
{
	tahoe_bs_ue(bs, val > 0 ? 2 * val - 1 : -2 * val);
}

static unsigned int tahoe_bs_emit_nal(u8 *dst, u8 nal_hdr, struct tahoe_bs *bs,
				      bool pad_one)
{
	unsigned int i, bytes, zeros = 0, out = 0;

	while (bs->bits & 7)
		tahoe_bs_u(bs, 1, pad_one ? 1 : 0);

	dst[out++] = 0;
	dst[out++] = 0;
	dst[out++] = 0;
	dst[out++] = 1;
	dst[out++] = nal_hdr;

	bytes = bs->bits >> 3;
	for (i = 0; i < bytes; i++) {
		u8 b = bs->buf[i];

		if (zeros >= 2 && b <= 3) {
			dst[out++] = 3;
			zeros = 0;
		}
		dst[out++] = b;
		zeros = b ? 0 : zeros + 1;
	}

	return out;
}

static unsigned int tahoe_h264_write_headers(u8 *dst, u32 width, u32 height,
					     u32 qp, u32 idr_pic_id)
{
	u32 coded_w = ALIGN(width, 16);
	u32 coded_h = ALIGN(height, 16);
	bool crop = coded_w > width || coded_h > height;
	struct tahoe_bs bs;
	unsigned int len = 0;

	/* SPS: Main profile, level 5.1, CABAC, 4:2:0, frames only */
	memset(&bs, 0, sizeof(bs));
	tahoe_bs_u(&bs, 8, 77);
	tahoe_bs_u(&bs, 8, 0x40);
	tahoe_bs_u(&bs, 8, 51);
	tahoe_bs_ue(&bs, 0);				/* sps_id */
	tahoe_bs_ue(&bs, 0);				/* log2_max_frame_num_m4 */
	tahoe_bs_ue(&bs, 2);				/* poc_type = 2 */
	tahoe_bs_ue(&bs, 1);				/* max_num_ref_frames */
	tahoe_bs_u(&bs, 1, 0);				/* gaps_in_frame_num */
	tahoe_bs_ue(&bs, coded_w / 16 - 1);
	tahoe_bs_ue(&bs, coded_h / 16 - 1);
	tahoe_bs_u(&bs, 1, 1);				/* frame_mbs_only */
	tahoe_bs_u(&bs, 1, 1);				/* direct_8x8_inference */
	tahoe_bs_u(&bs, 1, crop ? 1 : 0);
	if (crop) {
		tahoe_bs_ue(&bs, 0);
		tahoe_bs_ue(&bs, (coded_w - width) / 2);
		tahoe_bs_ue(&bs, 0);
		tahoe_bs_ue(&bs, (coded_h - height) / 2);
	}
	tahoe_bs_u(&bs, 1, 0);				/* vui_parameters */
	tahoe_bs_u(&bs, 1, 1);				/* rbsp_stop_one_bit */
	len += tahoe_bs_emit_nal(dst + len, 0x67, &bs, false);

	/* PPS: CABAC, deblocking control present */
	memset(&bs, 0, sizeof(bs));
	tahoe_bs_ue(&bs, 0);				/* pps_id */
	tahoe_bs_ue(&bs, 0);				/* sps_id */
	tahoe_bs_u(&bs, 1, 1);				/* entropy_coding = CABAC */
	tahoe_bs_u(&bs, 1, 0);				/* bottom_field_pic_order */
	tahoe_bs_ue(&bs, 0);				/* num_slice_groups_m1 */
	tahoe_bs_ue(&bs, 0);				/* num_ref_idx_l0_m1 */
	tahoe_bs_ue(&bs, 0);				/* num_ref_idx_l1_m1 */
	tahoe_bs_u(&bs, 1, 0);				/* weighted_pred */
	tahoe_bs_u(&bs, 2, 0);				/* weighted_bipred_idc */
	tahoe_bs_se(&bs, (s32)qp - 26);			/* pic_init_qp_minus26 */
	tahoe_bs_se(&bs, 0);				/* pic_init_qs_minus26 */
	tahoe_bs_se(&bs, 0);				/* chroma_qp_index_offset */
	tahoe_bs_u(&bs, 1, 1);				/* deblocking_filter_ctrl */
	tahoe_bs_u(&bs, 1, 0);				/* constrained_intra_pred */
	tahoe_bs_u(&bs, 1, 0);				/* redundant_pic_cnt */
	tahoe_bs_u(&bs, 1, 1);				/* rbsp_stop_one_bit */
	len += tahoe_bs_emit_nal(dst + len, 0x68, &bs, false);

	/* IDR slice header (all-I, deblocking disabled, CABAC 1-bit aligned) */
	memset(&bs, 0, sizeof(bs));
	tahoe_bs_ue(&bs, 0);				/* first_mb_in_slice */
	tahoe_bs_ue(&bs, 7);				/* slice_type = I (all) */
	tahoe_bs_ue(&bs, 0);				/* pps_id */
	tahoe_bs_u(&bs, 4, 0);				/* frame_num */
	tahoe_bs_ue(&bs, idr_pic_id);
	tahoe_bs_u(&bs, 1, 0);				/* no_output_of_prior */
	tahoe_bs_u(&bs, 1, 0);				/* long_term_reference */
	tahoe_bs_se(&bs, 0);				/* slice_qp_delta */
	tahoe_bs_ue(&bs, 1);				/* disable_deblocking = 1 */
	len += tahoe_bs_emit_nal(dst + len, 0x65, &bs, true);

	return len;
}

static void tahoe_direct_set_addr(void __iomem *regs, u32 lo_reg, u32 hi_reg,
				  u8 hi_shift, dma_addr_t addr)
{
	u32 hi = readl(regs + hi_reg);

	writel(lower_32_bits(addr), regs + lo_reg);
	writel((hi & ~(3u << hi_shift)) | (upper_32_bits(addr) << hi_shift),
	       regs + hi_reg);
}

static int tahoe_direct_encode(struct tahoe_ctx *ctx, struct vb2_buffer *src)
{
	const struct v4l2_pix_format_mplane *fmt = &ctx->src_fmt;
	const struct v4l2_format_info *info = v4l2_format_info(fmt->pixelformat);
	const struct tahoe_format *src_tf = tahoe_find_src(fmt->pixelformat);
	struct tahoe *tahoe = ctx->tahoe;
	void __iomem *regs = tahoe->regs;
	u32 luma_stride = fmt->plane_fmt[0].bytesperline;
	u32 coded_w = ALIGN(fmt->width, 16);
	u32 coded_h = ALIGN(fmt->height, 16);
	u32 w_d8m1 = coded_w / 8 - 1;
	u32 h_d8m1 = coded_h / 8 - 1;
	u32 qp = TAHOE_DIRECT_QP;
	dma_addr_t pool = ctx->pool_dma;
	dma_addr_t addr[3] = {};
	u32 stride[3] = {};
	u32 prp_top, tctrl, lpf, slc, dma6;
	unsigned int i;

	for (i = 0; i < info->comp_planes; i++) {
		stride[i] = tahoe_plane_stride(info, i, luma_stride);
		if (i < info->mem_planes)
			addr[i] = vb2_dma_contig_plane_dma_addr(src, i);
		else
			addr[i] = addr[i - 1] + stride[i - 1] *
				  tahoe_plane_lines(info, i - 1, fmt->height);
	}
	if (info->comp_planes == 2) {
		addr[2] = addr[1];
		stride[2] = stride[1];
	}

	tahoe_top_reset(tahoe);
	usleep_range(100, 200);
	writel(0, regs + TOPCLK_CTRL);

	/* Scratch buffers inside ctx->pool_dma (36 MiB) */
	tahoe_direct_set_addr(regs, DQME_WDMA_ADDRL, DQME_CACHE_CFG, 3,
			      pool + DIRECT_OFF_DQME);
	tahoe_direct_set_addr(regs, DQME_RDMA_ADDRL(0), DQME_CACHE_CFG, 5,
			      pool + DIRECT_OFF_READS);
	tahoe_direct_set_addr(regs, DQME_RDMA_ADDRL(1), DQME_CACHE_CFG, 7,
			      pool + DIRECT_OFF_READS);
	tahoe_direct_set_addr(regs, RDO_COL_ADDRL, RDO_DMA_COMMON0, 0,
			      pool + DIRECT_OFF_RDO_COL);
	tahoe_direct_set_addr(regs, RDO_COL_RD_ADDRL, RDO_DMA_COMMON0, 2,
			      pool + DIRECT_OFF_READS);
	tahoe_direct_set_addr(regs, RDO_UPMV_ADDRL, RDO_DMA_COMMON0, 4,
			      pool + DIRECT_OFF_RDO_UPMV);
	tahoe_direct_set_addr(regs, RDO_UPMODE_ADDRL, RDO_DMA_COMMON0, 6,
			      pool + DIRECT_OFF_RDO_UPMODE);
	tahoe_direct_set_addr(regs, LPF_DBK_ADDRL, LPF_DBK_MISC, 0,
			      pool + DIRECT_OFF_DBK);
	tahoe_direct_set_addr(regs, LPF_SAO_ADDRL, LPF_SAO_MISC, 0,
			      pool + DIRECT_OFF_SAO);
	tahoe_direct_set_addr(regs, FBC_ADDRL(0), FBC_COMMON1, 0,
			      pool + DIRECT_OFF_FBC_HY);
	tahoe_direct_set_addr(regs, FBC_ADDRL(1), FBC_COMMON1, 2,
			      pool + DIRECT_OFF_FBC_HCB);
	tahoe_direct_set_addr(regs, FBC_ADDRL(2), FBC_COMMON1, 4,
			      pool + DIRECT_OFF_FBC_HCR);
	tahoe_direct_set_addr(regs, FBC_ADDRL(3), FBC_COMMON1, 6,
			      pool + DIRECT_OFF_FBC_BY);
	tahoe_direct_set_addr(regs, FBC_ADDRL(4), FBC_COMMON1, 8,
			      pool + DIRECT_OFF_FBC_BCB);
	tahoe_direct_set_addr(regs, FBC_ADDRL(5), FBC_COMMON1, 10,
			      pool + DIRECT_OFF_FBC_BCR);
	tahoe_direct_set_addr(regs, FBC_RING_ADDRL(0), FBC_COMMON1, 12,
			      pool + DIRECT_OFF_FBC_BY);
	tahoe_direct_set_addr(regs, FBC_RING_ADDRL(1), FBC_COMMON1, 14,
			      pool + DIRECT_OFF_FBC_BY + DIRECT_SIZE_FBC_BY);
	tahoe_direct_set_addr(regs, FBC_RING_ADDRL(2), FBC_COMMON1, 16,
			      pool + DIRECT_OFF_FBC_BCB);
	tahoe_direct_set_addr(regs, FBC_RING_ADDRL(3), FBC_COMMON1, 18,
			      pool + DIRECT_OFF_FBC_BCB + DIRECT_SIZE_FBC_BC);
	tahoe_direct_set_addr(regs, FBC_RING_ADDRL(4), FBC_COMMON1, 20,
			      pool + DIRECT_OFF_FBC_BCR);
	tahoe_direct_set_addr(regs, FBC_RING_ADDRL(5), FBC_COMMON1, 22,
			      pool + DIRECT_OFF_FBC_BCR + DIRECT_SIZE_FBC_BC);
	tahoe_direct_set_addr(regs, PRP_DS_Y_ADDRL, PRP_DS_COMMON, 6,
			      pool + DIRECT_OFF_SCALER);
	tahoe_direct_set_addr(regs, PRP_DS_C_ADDRL, PRP_DS_COMMON, 8,
			      pool + DIRECT_OFF_SCALER);
	tahoe_direct_set_addr(regs, PRP_DS_TBUF_ADDRL, PRP_DS_COMMON, 10,
			      pool + DIRECT_OFF_SCALER);
	tahoe_direct_set_addr(regs, PRP_ROI_MAP_ADDRL, PRP_ROI_CTRL, 6,
			      pool + DIRECT_OFF_READS);
	for (i = 0; i < 6; i++) {
		tahoe_direct_set_addr(regs, FBD_ADDRL(2 * i), FBD_PREFIX,
				      2 * i, pool + DIRECT_OFF_READS);
		tahoe_direct_set_addr(regs, FBD_ADDRL(2 * i + 1), FBD_PREFIX,
				      12 + 2 * i, pool + DIRECT_OFF_READS);
	}

	/* EC bitstream + neighbour buffers */
	tahoe_direct_set_addr(regs, EC_DMA_ADDRL(0), EC_DMA6, 0,
			      pool + DIRECT_OFF_STREAM);
	tahoe_direct_set_addr(regs, EC_DMA_ADDRL(1), EC_DMA6, 2,
			      pool + DIRECT_OFF_STREAM + DIRECT_SIZE_STREAM - 64);
	tahoe_direct_set_addr(regs, EC_DMA_ADDRL(2), EC_DMA6, 4,
			      pool + DIRECT_OFF_STREAM);
	tahoe_direct_set_addr(regs, EC_DMA_ADDRL(3), EC_DMA6, 6,
			      pool + DIRECT_OFF_STREAM + DIRECT_SIZE_STREAM);
	tahoe_direct_set_addr(regs, EC_DMA_ADDRL(4), EC_DMA6, 8,
			      pool + DIRECT_OFF_EC_NB);
	tahoe_direct_set_addr(regs, EC_DMA_ADDRL(5), EC_DMA6, 10,
			      pool + DIRECT_OFF_EC_NB + DIRECT_SIZE_EC_NB);
	dma6 = (readl(regs + EC_DMA6) & GENMASK(11, 0)) |
	       FIELD_PREP(EC_NB_WID, 1) | FIELD_PREP(EC_NB_RID, 1);
	writel(dma6, regs + EC_DMA6);
	writel(0, regs + EC_DMA7);

	/* Input (PRP) */
	prp_top = FIELD_PREP(PRP_TOP_SLICE_TYPE, PRP_TOP_SLICE_I) |
		  FIELD_PREP(PRP_TOP_WIDTH_D8M1, w_d8m1) |
		  FIELD_PREP(PRP_TOP_HEIGHT_D8M1, h_d8m1);
	writel(prp_top, regs + PRP_TOP_CTRL);
	writel(TAHOE_SIZE_WH(coded_w, coded_h), regs + PRP_FRM_WH);
	writel(FIELD_PREP(PRP_MFDI_FORMAT, src_tf->input_format),
	       regs + PRP_MFDI_CTRL);
	writel(upper_32_bits(addr[0]) | (upper_32_bits(addr[1]) << 2) |
	       (upper_32_bits(addr[2]) << 4), regs + PRP_MFDI_ADDRH);
	for (i = 0; i < 3; i++) {
		writel(lower_32_bits(addr[i]), regs + PRP_MFDI_ADDRL(i));
		writel(stride[i], regs + PRP_MFDI_STRIDE(i));
	}
	writel(0, regs + PRP_MFDI_CROP_START);
	writel(TAHOE_SIZE_WH(fmt->width, fmt->height), regs + PRP_MFDI_CROP_SIZE);
	writel(TAHOE_SIZE_WH(fmt->width, fmt->height), regs + PRP_MFDI_PICTURE);

	/* Intra search (IMD) */
	writel(lower_32_bits(pool + DIRECT_OFF_IMD), regs + IMD_LINE_ADDRL);
	writel(FIELD_PREP(IMD_WIDTH_D8M1, w_d8m1) |
	       FIELD_PREP(IMD_HEIGHT_D8M1, h_d8m1) |
	       FIELD_PREP(IMD_LINE_ADDRH, upper_32_bits(pool + DIRECT_OFF_IMD)) |
	       FIELD_PREP(IMD_AXI_ID, 3), regs + IMD_CTRL);

	/* Motion search (ME) */
	writel(FIELD_PREP(ME_SLICE_TYPE, ME_SLICE_I) |
	       FIELD_PREP(ME_WIDTH_M1, coded_w - 1) |
	       FIELD_PREP(ME_HEIGHT_M1, coded_h - 1), regs + ME_TOP_CTRL);
	writel(readl(regs + DQME_WDMA_CFG) | DQME_NOT_A_REFERENCE |
	       FIELD_PREP(DQME_WDMA_ID, 9), regs + DQME_WDMA_CFG);

	/* Mode decision (RDO) */
	writel(FIELD_PREP(RDO_SLICE_TYPE, RDO_SLICE_I) |
	       FIELD_PREP(RDO_WIDTH_D8M1, w_d8m1) |
	       FIELD_PREP(RDO_HEIGHT_D8M1, h_d8m1), regs + RDO_TOP);
	writel(0, regs + RDO_SYN);
	writel(FIELD_PREP(RDO_PREMD_QP, qp), regs + RDO_PREMD_PARA);
	writel(FIELD_PREP(RDO_PREMD_WIDTH, w_d8m1) |
	       FIELD_PREP(RDO_PREMD_HEIGHT, h_d8m1), regs + RDO_PREMD_SIZE);
	writel(readl(regs + RDO_DMA_COMMON0) |
	       FIELD_PREP(RDO_DMA_IDS, 0x876876), regs + RDO_DMA_COMMON0);
	writel(FIELD_PREP(RDO_UPREC_RID, 9), regs + RDO_DMA_COMMON1);

	/* Loop filter (LPF in bypass) + FBC */
	lpf = LPF_BYPASS_ALL;
	slc = FIELD_PREP(LPF_SLC_END, coded_h / 16 - 1);
	writel(lpf, regs + LPF_COMMON);
	writel(TAHOE_SIZE_WH(coded_w, coded_h), regs + LPF_FRM_SIZE);
	writel(slc, regs + LPF_SLC_CTRL);
	writel(readl(regs + LPF_DBK_MISC) | FIELD_PREP(LPF_BUF_AXI_ID, 4) |
	       FIELD_PREP(LPF_BUF_STRIDE, coded_w / 16), regs + LPF_DBK_MISC);
	writel(readl(regs + LPF_SAO_MISC) | FIELD_PREP(LPF_BUF_AXI_ID, 5) |
	       FIELD_PREP(LPF_BUF_STRIDE, coded_w / 16), regs + LPF_SAO_MISC);
	writel(LPF_DBK_DISABLED, regs + LPF_DBK_CONF);
	writel(LPF_MDSAO_DISABLE, regs + LPF_MDSAO_CTRL0);
	writel(FBC_OUTSTANDING | FBC_MODE_NV21, regs + FBC_COMMON0);

	/* Entropy coder (EC) */
	writel(FIELD_PREP(EC_SLICE_TYPE, EC_SLICE_I) |
	       FIELD_PREP(EC_WIDTH_D8M1, w_d8m1) |
	       FIELD_PREP(EC_HEIGHT_D8M1, h_d8m1) |
	       FIELD_PREP(EC_QP, qp), regs + EC_TOP);
	writel(EC_SYN_CABAC | EC_SYN_MERGE_NUM_2, regs + EC_SYN);

	/* Top control (TCTRL) */
	tctrl = FIELD_PREP(TCTRL_SLICE_TYPE, TCTRL_SLICE_I) |
		FIELD_PREP(TCTRL_WIDTH_D8M1, w_d8m1) |
		FIELD_PREP(TCTRL_HEIGHT_D8M1, h_d8m1);
	writel(tctrl, regs + TCTRL_TOP);

	/* Unmask host frame-done interrupt only */
	tahoe_irq_forget(tahoe);
	writel(~VRISC_IRQ_FRAME_DONE, regs + VRISC_IRQ_MASK);
	writel(~0u, regs + VRISC_EIRQ_MASK);

	/* Pulse start sequence: PRP, FBD, TCTRL (rst->start), LPF, EC_HDR_INF */
	writel(prp_top | PRP_TOP_START, regs + PRP_TOP_CTRL);
	writel(prp_top, regs + PRP_TOP_CTRL);
	writel(FBD_TOP_START, regs + FBD_TOP);
	writel(0, regs + FBD_TOP);
	writel(tctrl | TCTRL_SOFT_RST, regs + TCTRL_TOP);
	writel(tctrl | TCTRL_START, regs + TCTRL_TOP);
	writel(lpf | LPF_FRAME_START, regs + LPF_COMMON);
	writel(lpf, regs + LPF_COMMON);
	writel(slc | LPF_SLC_START, regs + LPF_SLC_CTRL);
	writel(slc, regs + LPF_SLC_CTRL);
	writel(EC_HDR_END, regs + EC_HDR_INF);
	writel(0, regs + EC_HDR_INF);

	return 0;
}

static int tahoe_direct_read_frame(struct tahoe_ctx *ctx,
				   struct vb2_buffer *dst, bool *key)
{
	struct tahoe *tahoe = ctx->tahoe;
	u32 len = readl(tahoe->regs + EC_LENGTH);
	u8 hdr[128];
	unsigned int hdr_len;
	u8 *out;

	tahoe_top_reset(tahoe);

	if (!len || len > DIRECT_SIZE_STREAM) {
		dev_err(tahoe->dev, "direct encode bad stream length %u\n", len);
		return -EIO;
	}

	hdr_len = tahoe_h264_write_headers(hdr, ctx->src_fmt.width,
					   ctx->src_fmt.height,
					   TAHOE_DIRECT_QP,
					   (ctx->frames - 1) & 1);
	if (hdr_len + len > vb2_plane_size(dst, 0)) {
		dev_err(tahoe->dev, "coded frame of %u bytes does not fit\n",
			hdr_len + len);
		return -ENOSPC;
	}

	out = vb2_plane_vaddr(dst, 0);
	if (!out)
		return -ENOMEM;

	memcpy(out, hdr, hdr_len);
	memcpy(out + hdr_len, ctx->pool_cpu + DIRECT_OFF_STREAM, len);
	vb2_set_plane_payload(dst, 0, hdr_len + len);
	*key = true;

	return 0;
}

/* Frame jobs */

static void tahoe_job_done(struct tahoe_ctx *ctx, int error, bool key)
{
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	enum vb2_buffer_state state;
	struct vb2_v4l2_buffer *src, *dst;
	bool last;

	state = error ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE;

	scoped_guard(spinlock_irqsave, &ctx->drain_lock) {
		src = v4l2_m2m_src_buf_remove(m2m_ctx);
		dst = v4l2_m2m_dst_buf_remove(m2m_ctx);
		last = v4l2_m2m_is_last_draining_src_buf(m2m_ctx, src);
		if (last)
			v4l2_m2m_mark_stopped(m2m_ctx);
	}

	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->src_sequence++;
	dst->sequence = ctx->dst_sequence++;

	dst->flags &= ~(V4L2_BUF_FLAG_LAST | V4L2_BUF_FLAG_KEYFRAME |
			V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME);
	if (error)
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	else
		dst->flags |= key ? V4L2_BUF_FLAG_KEYFRAME :
				    V4L2_BUF_FLAG_PFRAME;
	if (last)
		dst->flags |= V4L2_BUF_FLAG_LAST;

	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);

	if (last)
		v4l2_event_queue_fh(&ctx->fh, &tahoe_eos_event);

	/* The following frames would refer to the lost one, so end the stream. */
	if (error) {
		vb2_queue_error(v4l2_m2m_get_src_vq(m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(m2m_ctx));
	}

	v4l2_m2m_job_finish(ctx->tahoe->m2m_dev, m2m_ctx);
}

static irqreturn_t tahoe_irq_thread(int irq, void *data)
{
	struct tahoe *tahoe = data;
	struct vb2_v4l2_buffer *dst;
	struct tahoe_ctx *ctx;
	bool key = false;
	int ret;

	scoped_guard(mutex, &tahoe->hw_lock) {
		ctx = tahoe->running;
		if (!ctx)
			return IRQ_HANDLED;

		dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
		if (tahoe->direct)
			ret = tahoe_direct_read_frame(ctx, &dst->vb2_buf, &key);
		else
			ret = tahoe_read_frame(ctx, &dst->vb2_buf, &key);
		tahoe->running = NULL;
	}

	cancel_delayed_work(&tahoe->watchdog);
	wake_up(&tahoe->wait);
	tahoe_job_done(ctx, ret, key);

	return IRQ_HANDLED;
}

static void tahoe_watchdog(struct work_struct *work)
{
	struct tahoe *tahoe = container_of(to_delayed_work(work),
					   struct tahoe, watchdog);
	struct tahoe_ctx *ctx;

	scoped_guard(mutex, &tahoe->hw_lock) {
		ctx = tahoe->running;
		/* The frame may have ended, and a new one may have started. */
		if (!ctx || time_before(jiffies, tahoe->deadline))
			return;

		tahoe_print_state(tahoe, "frame");
		tahoe_set_hung(tahoe);
		tahoe->running = NULL;
	}

	wake_up(&tahoe->wait);
	tahoe_job_done(ctx, -ETIMEDOUT, false);
}

static int tahoe_start_frame(struct tahoe_ctx *ctx)
{
	unsigned long timeout = msecs_to_jiffies(TAHOE_FRAME_TIMEOUT_MS);
	struct tahoe *tahoe = ctx->tahoe;
	struct vb2_v4l2_buffer *src;
	int ret;

	guard(mutex)(&tahoe->hw_lock);

	if (tahoe->hung)
		return -EIO;

	if (tahoe->direct) {
		src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
		ret = tahoe_direct_encode(ctx, &src->vb2_buf);
		if (ret)
			return ret;

		ctx->frames++;
		tahoe->running = ctx;
		tahoe->deadline = jiffies + timeout;
		mod_delayed_work(system_percpu_wq, &tahoe->watchdog, timeout);
		return 0;
	}

	/* Also true after a system sleep, which restarts the firmware. */
	if (ctx->boot != tahoe->boots) {
		clear_bit(TAHOE_CTX_PARAMS_CHANGED, &ctx->flags);
		clear_bit(TAHOE_CTX_FORCE_IDR, &ctx->flags);

		ret = tahoe_create_channel(ctx);
		if (ret)
			return ret;

		ctx->boot = tahoe->boots;
		ctx->frames = 0;

		ret = tahoe_get_headers(ctx);
		if (ret)
			return ret;
	}

	if (test_and_clear_bit(TAHOE_CTX_PARAMS_CHANGED, &ctx->flags)) {
		ret = tahoe_set_params(ctx);
		if (ret)
			return ret;
	}

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	ret = tahoe_encode(ctx, &src->vb2_buf);
	if (ret)
		return ret;

	ctx->frames++;
	tahoe->running = ctx;
	tahoe->deadline = jiffies + timeout;
	mod_delayed_work(system_percpu_wq, &tahoe->watchdog, timeout);

	return 0;
}

static void tahoe_device_run(void *priv)
{
	struct tahoe_ctx *ctx = priv;
	int ret;

	ret = tahoe_start_frame(ctx);
	if (ret)
		tahoe_job_done(ctx, ret, false);
}

static const struct v4l2_m2m_ops tahoe_m2m_ops = {
	.device_run = tahoe_device_run,
};

static void tahoe_destroy_channel(struct tahoe_ctx *ctx)
{
	struct tahoe *tahoe = ctx->tahoe;

	mutex_lock(&tahoe->hw_lock);

	/* Another stream's frame uses the same registers. The watchdog ends it. */
	while (tahoe->running) {
		mutex_unlock(&tahoe->hw_lock);
		wait_event(tahoe->wait, !READ_ONCE(tahoe->running));
		mutex_lock(&tahoe->hw_lock);
	}

	if (!tahoe->direct && ctx->boot && ctx->boot == tahoe->boots &&
	    !tahoe->hung) {
		tahoe_cmd_begin(ctx);
		tahoe_cmd_run(ctx->tahoe, TAHOE_CMD_DESTROY, "destroy channel");
	}
	ctx->boot = 0;

	mutex_unlock(&tahoe->hw_lock);
}

/* Queues */

static int tahoe_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			     unsigned int *num_planes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct tahoe_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format_mplane *fmt;
	unsigned int i;

	fmt = V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->src_fmt : &ctx->dst_fmt;

	if (*num_planes) {
		if (*num_planes != fmt->num_planes)
			return -EINVAL;

		for (i = 0; i < fmt->num_planes; i++)
			if (sizes[i] < fmt->plane_fmt[i].sizeimage)
				return -EINVAL;

		return 0;
	}

	*num_planes = fmt->num_planes;
	for (i = 0; i < fmt->num_planes; i++)
		sizes[i] = fmt->plane_fmt[i].sizeimage;

	return 0;
}

static int tahoe_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;

	return 0;
}

static int tahoe_buf_prepare(struct vb2_buffer *vb)
{
	struct tahoe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->type);
	const struct v4l2_pix_format_mplane *fmt;
	unsigned int i;

	fmt = output ? &ctx->src_fmt : &ctx->dst_fmt;

	for (i = 0; i < fmt->num_planes; i++) {
		u32 size = fmt->plane_fmt[i].sizeimage;

		if (vb2_plane_size(vb, i) < size)
			return -EINVAL;
		if (output)
			vb2_set_plane_payload(vb, i, size);
	}

	return 0;
}

static void tahoe_buf_queue(struct vb2_buffer *vb)
{
	struct tahoe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;

	/* A drain that found no frame left waits for a buffer to say so. */
	if (V4L2_TYPE_IS_CAPTURE(vb->type) && vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		vbuf->field = V4L2_FIELD_NONE;
		vbuf->sequence = ctx->dst_sequence++;
		v4l2_m2m_last_buffer_done(m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &tahoe_eos_event);
		return;
	}

	v4l2_m2m_buf_queue(m2m_ctx, vbuf);
}

static void tahoe_return_buffers(struct tahoe_ctx *ctx, struct vb2_queue *vq,
				 enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			return;

		v4l2_m2m_buf_done(vbuf, state);
	}
}

static void tahoe_free_stream(struct tahoe_ctx *ctx)
{
	struct device *dev = ctx->tahoe->dev;

	dma_free_coherent(dev, TAHOE_NUM_HEADERS * TAHOE_HEADER_BUF_SIZE,
			  ctx->header_cpu, ctx->header_dma);
	dma_free_coherent(dev, TAHOE_POOL_SIZE, ctx->pool_cpu, ctx->pool_dma);
	ida_free(&ctx->tahoe->channels, ctx->channel);
}

static int tahoe_alloc_stream(struct tahoe_ctx *ctx)
{
	struct device *dev = ctx->tahoe->dev;

	ctx->channel = ida_alloc_max(&ctx->tahoe->channels,
				     TAHOE_MAX_CHANNELS - 1, GFP_KERNEL);
	if (ctx->channel < 0)
		return ctx->channel == -ENOSPC ? -EBUSY : ctx->channel;

	ctx->pool_cpu = dma_alloc_coherent(dev, TAHOE_POOL_SIZE, &ctx->pool_dma,
					   GFP_KERNEL);
	if (!ctx->pool_cpu)
		goto err_channel;

	ctx->header_cpu = dma_alloc_coherent(dev, TAHOE_NUM_HEADERS *
					     TAHOE_HEADER_BUF_SIZE,
					     &ctx->header_dma, GFP_KERNEL);
	if (!ctx->header_cpu)
		goto err_pool;

	return 0;

err_pool:
	dma_free_coherent(dev, TAHOE_POOL_SIZE, ctx->pool_cpu, ctx->pool_dma);
err_channel:
	ida_free(&ctx->tahoe->channels, ctx->channel);
	return -ENOMEM;
}

/*
 * The channel itself is created with the first frame: only then is it certain
 * that no other stream's frame is using the command registers.
 */
static int tahoe_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct tahoe_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_CAPTURE(vq->type)) {
		ctx->dst_sequence = 0;
		return 0;
	}

	ctx->src_sequence = 0;

	ret = tahoe_alloc_stream(ctx);
	if (ret)
		goto err_buffers;

	ret = pm_runtime_resume_and_get(ctx->tahoe->dev);
	if (ret)
		goto err_free;

	return 0;

err_free:
	tahoe_free_stream(ctx);
err_buffers:
	tahoe_return_buffers(ctx, vq, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void tahoe_stop_streaming(struct vb2_queue *vq)
{
	struct tahoe_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	bool was_stopped = v4l2_m2m_has_stopped(m2m_ctx);

	/* Whichever queue stops, the next frame begins a new coded stream. */
	tahoe_destroy_channel(ctx);

	v4l2_m2m_update_stop_streaming_state(m2m_ctx, vq);
	tahoe_return_buffers(ctx, vq, VB2_BUF_STATE_ERROR);

	if (V4L2_TYPE_IS_CAPTURE(vq->type))
		return;

	if (!was_stopped && v4l2_m2m_has_stopped(m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &tahoe_eos_event);

	pm_runtime_put_sync(ctx->tahoe->dev);
	tahoe_free_stream(ctx);
}

static const struct vb2_ops tahoe_vb2_ops = {
	.queue_setup = tahoe_queue_setup,
	.buf_out_validate = tahoe_buf_out_validate,
	.buf_prepare = tahoe_buf_prepare,
	.buf_queue = tahoe_buf_queue,
	.start_streaming = tahoe_start_streaming,
	.stop_streaming = tahoe_stop_streaming,
};

static int tahoe_queue_init(void *priv, struct vb2_queue *src_vq,
			    struct vb2_queue *dst_vq)
{
	struct tahoe_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &tahoe_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->tahoe->dev_lock;
	src_vq->dev = ctx->tahoe->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &tahoe_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->tahoe->dev_lock;
	dst_vq->dev = ctx->tahoe->dev;

	return vb2_queue_init(dst_vq);
}

/* Formats */

static void tahoe_adjust_src(struct v4l2_pix_format_mplane *pix)
{
	const struct v4l2_format_info *info;
	u32 stride, total = 0;
	unsigned int i;

	if (!tahoe_find_src(pix->pixelformat))
		pix->pixelformat = tahoe_src_formats[0].fourcc;
	info = v4l2_format_info(pix->pixelformat);

	v4l_bound_align_image(&pix->width, TAHOE_MIN_SIZE, TAHOE_MAX_WIDTH, 1,
			      &pix->height, TAHOE_MIN_SIZE, TAHOE_MAX_HEIGHT, 1,
			      0);

	stride = clamp(pix->plane_fmt[0].bytesperline, pix->width,
		       TAHOE_MAX_STRIDE);
	stride = ALIGN(stride, TAHOE_STRIDE_ALIGN);

	for (i = 0; i < info->comp_planes; i++) {
		u32 bytes = tahoe_plane_stride(info, i, stride);
		u32 size = bytes * tahoe_plane_lines(info, i, pix->height);

		total += size;
		if (i < info->mem_planes) {
			pix->plane_fmt[i].bytesperline = bytes;
			pix->plane_fmt[i].sizeimage = size;
		}
	}
	if (info->mem_planes == 1)
		pix->plane_fmt[0].sizeimage = total;

	pix->num_planes = info->mem_planes;
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT)
		pix->colorspace = V4L2_COLORSPACE_REC709;
}

static void tahoe_adjust_dst(const struct tahoe *tahoe,
			     const struct v4l2_pix_format_mplane *src,
			     struct v4l2_pix_format_mplane *pix)
{
	u32 raw_size = src->width * src->height * 3 / 2;

	if (tahoe->direct)
		pix->pixelformat = V4L2_PIX_FMT_H264;
	else if (!tahoe_find_dst(pix->pixelformat))
		pix->pixelformat = tahoe_dst_formats[0].fourcc;

	pix->width = src->width;
	pix->height = src->height;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = 0;
	pix->plane_fmt[0].sizeimage =
		PAGE_ALIGN(clamp(pix->plane_fmt[0].sizeimage, raw_size,
				 TAHOE_MAX_CODED_SIZE));
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	pix->colorspace = src->colorspace;
	pix->ycbcr_enc = src->ycbcr_enc;
	pix->quantization = src->quantization;
	pix->xfer_func = src->xfer_func;
}

static int tahoe_querycap(struct file *file, void *priv,
			  struct v4l2_capability *cap)
{
	strscpy(cap->driver, "meson-tahoe", sizeof(cap->driver));
	strscpy(cap->card, "Amlogic Tahoe encoder", sizeof(cap->card));

	return 0;
}

static int tahoe_enum_fmt_out(struct file *file, void *priv,
			      struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(tahoe_src_formats))
		return -EINVAL;

	f->pixelformat = tahoe_src_formats[f->index].fourcc;

	return 0;
}

static int tahoe_enum_fmt_cap(struct file *file, void *priv,
			      struct v4l2_fmtdesc *f)
{
	struct tahoe *tahoe = file_to_ctx(file)->tahoe;

	if (tahoe->direct) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = V4L2_PIX_FMT_H264;
		return 0;
	}

	if (f->index >= ARRAY_SIZE(tahoe_dst_formats))
		return -EINVAL;

	f->pixelformat = tahoe_dst_formats[f->index].fourcc;

	return 0;
}

static int tahoe_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_ctx(file)->src_fmt;

	return 0;
}

static int tahoe_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_ctx(file)->dst_fmt;

	return 0;
}

static int tahoe_try_fmt_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	tahoe_adjust_src(&f->fmt.pix_mp);

	return 0;
}

static int tahoe_try_fmt_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct tahoe_ctx *ctx = file_to_ctx(file);

	tahoe_adjust_dst(ctx->tahoe, &ctx->src_fmt, &f->fmt.pix_mp);

	return 0;
}

static int tahoe_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct tahoe_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;

	/* The size of the coded buffers depends on this format, too. */
	if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(m2m_ctx)))
		return -EBUSY;

	tahoe_adjust_src(&f->fmt.pix_mp);
	ctx->src_fmt = f->fmt.pix_mp;

	ctx->dst_fmt.plane_fmt[0].sizeimage = 0;
	tahoe_adjust_dst(ctx->tahoe, &ctx->src_fmt, &ctx->dst_fmt);

	return 0;
}

static int tahoe_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct tahoe_ctx *ctx = file_to_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	tahoe_adjust_dst(ctx->tahoe, &ctx->src_fmt, &f->fmt.pix_mp);
	ctx->dst_fmt = f->fmt.pix_mp;

	return 0;
}

static int tahoe_enum_framesizes(struct file *file, void *priv,
				 struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || (!tahoe_find_src(fsize->pixel_format) &&
			     !tahoe_find_dst(fsize->pixel_format)))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = TAHOE_MIN_SIZE;
	fsize->stepwise.max_width = TAHOE_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = TAHOE_MIN_SIZE;
	fsize->stepwise.max_height = TAHOE_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;

	return 0;
}

static int tahoe_g_parm(struct file *file, void *priv,
			struct v4l2_streamparm *parm)
{
	struct v4l2_outputparm *out = &parm->parm.output;

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;

	out->capability = V4L2_CAP_TIMEPERFRAME;
	out->timeperframe.numerator = 1;
	out->timeperframe.denominator = file_to_ctx(file)->fps;

	return 0;
}

static int tahoe_s_parm(struct file *file, void *priv,
			struct v4l2_streamparm *parm)
{
	struct v4l2_fract *interval = &parm->parm.output.timeperframe;
	struct tahoe_ctx *ctx = file_to_ctx(file);
	unsigned int fps = TAHOE_DEFAULT_FPS;

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;

	/* The firmware takes a whole number of frames per second. */
	if (interval->numerator && interval->denominator)
		fps = clamp(DIV_ROUND_CLOSEST(interval->denominator,
					      interval->numerator),
			    1, TAHOE_MAX_FPS);

	ctx->fps = fps;
	set_bit(TAHOE_CTX_PARAMS_CHANGED, &ctx->flags);

	return tahoe_g_parm(file, priv, parm);
}

static int tahoe_encoder_cmd(struct file *file, void *priv,
			     struct v4l2_encoder_cmd *cmd)
{
	struct tahoe_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	bool was_stopped, stopped;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m_ctx)))
		return 0;

	scoped_guard(spinlock_irqsave, &ctx->drain_lock) {
		was_stopped = v4l2_m2m_has_stopped(m2m_ctx);
		ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, cmd);
		stopped = v4l2_m2m_has_stopped(m2m_ctx);
	}
	if (ret)
		return ret;

	if (stopped && !was_stopped)
		v4l2_event_queue_fh(&ctx->fh, &tahoe_eos_event);

	if (was_stopped && !stopped) {
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m_ctx));
		/* Frames may have been queued since the drain. */
		v4l2_m2m_try_schedule(m2m_ctx);
	}

	return 0;
}

static int tahoe_subscribe_event(struct v4l2_fh *fh,
				 const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);

	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops tahoe_ioctl_ops = {
	.vidioc_querycap = tahoe_querycap,

	.vidioc_enum_fmt_vid_out = tahoe_enum_fmt_out,
	.vidioc_g_fmt_vid_out_mplane = tahoe_g_fmt_out,
	.vidioc_try_fmt_vid_out_mplane = tahoe_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane = tahoe_s_fmt_out,

	.vidioc_enum_fmt_vid_cap = tahoe_enum_fmt_cap,
	.vidioc_g_fmt_vid_cap_mplane = tahoe_g_fmt_cap,
	.vidioc_try_fmt_vid_cap_mplane = tahoe_try_fmt_cap,
	.vidioc_s_fmt_vid_cap_mplane = tahoe_s_fmt_cap,

	.vidioc_enum_framesizes = tahoe_enum_framesizes,
	.vidioc_g_parm = tahoe_g_parm,
	.vidioc_s_parm = tahoe_s_parm,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_encoder_cmd = tahoe_encoder_cmd,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,

	.vidioc_subscribe_event = tahoe_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* Controls */

static int tahoe_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct tahoe_ctx *ctx = container_of(ctrl->handler, struct tahoe_ctx,
					     ctrls);

	/* The next frame reads the values. */
	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		set_bit(TAHOE_CTX_PARAMS_CHANGED, &ctx->flags);
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		set_bit(TAHOE_CTX_FORCE_IDR, &ctx->flags);
		break;
	}

	return 0;
}

static const struct v4l2_ctrl_ops tahoe_ctrl_ops = {
	.s_ctrl = tahoe_s_ctrl,
};

static int tahoe_init_ctrls(struct tahoe_ctx *ctx)
{
	const struct v4l2_ctrl_ops *ops = &tahoe_ctrl_ops;
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls;

	v4l2_ctrl_handler_init(hdl, 9);

	ctx->bitrate = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_BITRATE,
					 1000, 700000000, 1, 2000000);
	ctx->bitrate_mode =
		v4l2_ctrl_new_std_menu(hdl, ops,
				       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
				       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, 0,
				       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	ctx->gop = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_GOP_SIZE,
				     2, 2047, 1, 30);
	ctx->h264_profile =
		v4l2_ctrl_new_std_menu(hdl, ops,
				       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
				       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
				       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
				       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN, 0,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 0, 1, 0);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       BIT(V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE),
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
			  0, 0, 0, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT,
			  1, 1, 1, 1);

	return hdl->error;
}

/* Files */

static int tahoe_open(struct file *file)
{
	struct tahoe *tahoe = video_drvdata(file);
	struct tahoe_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->tahoe = tahoe;
	ctx->fps = TAHOE_DEFAULT_FPS;
	spin_lock_init(&ctx->drain_lock);

	ctx->src_fmt.width = TAHOE_DEFAULT_WIDTH;
	ctx->src_fmt.height = TAHOE_DEFAULT_HEIGHT;
	tahoe_adjust_src(&ctx->src_fmt);
	tahoe_adjust_dst(tahoe, &ctx->src_fmt, &ctx->dst_fmt);

	ret = tahoe_init_ctrls(ctx);
	if (ret)
		goto err_ctrls;

	v4l2_fh_init(&ctx->fh, &tahoe->vdev);
	ctx->fh.ctrl_handler = &ctx->ctrls;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(tahoe->m2m_dev, ctx,
					    tahoe_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}

	v4l2_fh_add(&ctx->fh, file);

	return 0;

err_fh:
	v4l2_fh_exit(&ctx->fh);
err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return ret;
}

static int tahoe_release(struct file *file)
{
	struct tahoe *tahoe = video_drvdata(file);
	struct tahoe_ctx *ctx = file_to_ctx(file);

	mutex_lock(&tahoe->dev_lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&tahoe->dev_lock);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations tahoe_fops = {
	.owner = THIS_MODULE,
	.open = tahoe_open,
	.release = tahoe_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int tahoe_register(struct tahoe *tahoe)
{
	struct video_device *vdev = &tahoe->vdev;
	int ret;

	ret = v4l2_device_register(tahoe->dev, &tahoe->v4l2_dev);
	if (ret)
		return ret;

	tahoe->m2m_dev = v4l2_m2m_init(&tahoe_m2m_ops);
	if (IS_ERR(tahoe->m2m_dev)) {
		ret = PTR_ERR(tahoe->m2m_dev);
		goto err_v4l2;
	}

	strscpy(vdev->name, "meson-tahoe-enc", sizeof(vdev->name));
	vdev->fops = &tahoe_fops;
	vdev->ioctl_ops = &tahoe_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &tahoe->dev_lock;
	vdev->v4l2_dev = &tahoe->v4l2_dev;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, tahoe);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	return 0;

err_m2m:
	v4l2_m2m_release(tahoe->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&tahoe->v4l2_dev);
	return ret;
}

/* Power and probe */

static int tahoe_runtime_resume(struct device *dev)
{
	struct tahoe *tahoe = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(tahoe->clk);
	if (ret)
		return ret;

	/* The vendor driver waits this long after switching power on. */
	usleep_range(5000, 6000);

	tahoe_top_reset(tahoe);

	enable_irq(tahoe->irq);

	if (!tahoe->direct) {
		ret = tahoe_boot(tahoe);
		if (ret) {
			tahoe_stop(tahoe);
			disable_irq(tahoe->irq);
			clk_disable_unprepare(tahoe->clk);
			return ret;
		}
	}

	guard(mutex)(&tahoe->hw_lock);
	tahoe->boots++;
	tahoe->hung = false;

	return 0;
}

static int tahoe_runtime_suspend(struct device *dev)
{
	struct tahoe *tahoe = dev_get_drvdata(dev);

	tahoe_stop(tahoe);
	/* The handler reads registers, so it must not run without a clock. */
	disable_irq(tahoe->irq);
	clk_disable_unprepare(tahoe->clk);

	return 0;
}

static int tahoe_load_firmware(struct tahoe *tahoe)
{
	const struct firmware *fw;
	int ret;

	ret = firmware_request_nowarn(&fw, TAHOE_FW_NAME, tahoe->dev);
	if (ret == -ENOENT) {
		dev_info(tahoe->dev,
			 "no firmware %s, falling back to direct H.264 encoder\n",
			 TAHOE_FW_NAME);
		return -ENODEV;
	}
	if (ret)
		return ret;

	if (!fw->size || fw->size > TAHOE_FW_BUF_SIZE) {
		dev_err(tahoe->dev, "firmware has a bad size: %zu\n", fw->size);
		ret = -EINVAL;
	} else {
		tahoe->fw_size = fw->size;
		tahoe->fw_image = devm_kmemdup(tahoe->dev, fw->data, fw->size,
					       GFP_KERNEL);
		if (!tahoe->fw_image)
			ret = -ENOMEM;
	}

	release_firmware(fw);

	return ret;
}

static int tahoe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tahoe *tahoe;
	u32 ident;
	int ret;

	tahoe = devm_kzalloc(dev, sizeof(*tahoe), GFP_KERNEL);
	if (!tahoe)
		return -ENOMEM;

	tahoe->dev = dev;
	spin_lock_init(&tahoe->lock);
	init_waitqueue_head(&tahoe->wait);
	mutex_init(&tahoe->dev_lock);
	mutex_init(&tahoe->hw_lock);
	ida_init(&tahoe->channels);
	INIT_DELAYED_WORK(&tahoe->watchdog, tahoe_watchdog);
	platform_set_drvdata(pdev, tahoe);

	tahoe->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tahoe->regs))
		return PTR_ERR(tahoe->regs);

	tahoe->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(tahoe->clk))
		return dev_err_probe(dev, PTR_ERR(tahoe->clk),
				     "failed to get the clock\n");

	tahoe->irq = platform_get_irq(pdev, 0);
	if (tahoe->irq < 0)
		return tahoe->irq;

	ret = devm_request_threaded_irq(dev, tahoe->irq, tahoe_irq,
					tahoe_irq_thread, IRQF_NO_AUTOEN,
					dev_name(dev), tahoe);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	/* All addresses that the encoder takes have 34 bits. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set the DMA mask\n");

	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	tahoe->fw_cpu = dmam_alloc_coherent(dev, TAHOE_FW_BUF_SIZE,
					    &tahoe->fw_dma, GFP_KERNEL);
	if (!tahoe->fw_cpu)
		return -ENOMEM;

	ret = tahoe_load_firmware(tahoe);
	if (ret == -ENODEV) {
		tahoe->direct = true;
	} else if (ret) {
		return dev_err_probe(dev, ret, "failed to load %s\n",
				     TAHOE_FW_NAME);
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	if (!tahoe->direct) {
		/* Start the firmware once, to report whether this encoder works. */
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to start the firmware\n");

		ident = readl(tahoe->regs + TAHOE_FW_IDENT);
		if (FIELD_GET(TAHOE_FW_IDENT_MAGIC, ident) == TAHOE_FW_MAGIC) {
			dev_info(dev, "firmware %lu is ready, clock at %lu Hz\n",
				 FIELD_GET(TAHOE_FW_IDENT_VERSION, ident),
				 clk_get_rate(tahoe->clk));

			if (ping)
				tahoe_ping(tahoe);

			pm_runtime_put_sync(dev);

			if (!(ident & TAHOE_FW_IDENT_ENCODES)) {
				dev_info(dev,
					 "firmware cannot encode, using direct H.264 encoder\n");
				tahoe->direct = true;
			}
		} else {
			dev_info(dev,
				 "firmware is ready, clock at %lu Hz\n",
				 clk_get_rate(tahoe->clk));
			pm_runtime_put_sync(dev);
		}
	} else {
		dev_info(dev,
			 "using direct register H.264 encoder (no firmware)\n");
	}

	ret = tahoe_register(tahoe);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register the video device\n");

	return 0;
}

static void tahoe_remove(struct platform_device *pdev)
{
	struct tahoe *tahoe = platform_get_drvdata(pdev);

	video_unregister_device(&tahoe->vdev);
	v4l2_m2m_release(tahoe->m2m_dev);
	v4l2_device_unregister(&tahoe->v4l2_dev);
	cancel_delayed_work_sync(&tahoe->watchdog);
	ida_destroy(&tahoe->channels);
}

static int tahoe_suspend(struct device *dev)
{
	struct tahoe *tahoe = dev_get_drvdata(dev);
	int ret;

	v4l2_m2m_suspend(tahoe->m2m_dev);

	ret = pm_runtime_force_suspend(dev);
	if (ret)
		v4l2_m2m_resume(tahoe->m2m_dev);

	return ret;
}

static int tahoe_resume(struct device *dev)
{
	struct tahoe *tahoe = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret) {
		/* Without a clock, a frame must fail before it reaches a register. */
		guard(mutex)(&tahoe->hw_lock);
		tahoe->hung = true;
	}

	v4l2_m2m_resume(tahoe->m2m_dev);

	return ret;
}

static const struct dev_pm_ops tahoe_pm_ops = {
	RUNTIME_PM_OPS(tahoe_runtime_suspend, tahoe_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(tahoe_suspend, tahoe_resume)
};

static const struct of_device_id tahoe_of_match[] = {
	{ .compatible = "amlogic,a9-tahoe" },
	{ }
};
MODULE_DEVICE_TABLE(of, tahoe_of_match);

static struct platform_driver tahoe_driver = {
	.probe = tahoe_probe,
	.remove = tahoe_remove,
	.driver = {
		.name = "meson-tahoe",
		.of_match_table = tahoe_of_match,
		.pm = pm_ptr(&tahoe_pm_ops),
	},
};
module_platform_driver(tahoe_driver);

MODULE_DESCRIPTION("Amlogic Tahoe H.264/H.265 encoder driver");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(TAHOE_FW_NAME);
