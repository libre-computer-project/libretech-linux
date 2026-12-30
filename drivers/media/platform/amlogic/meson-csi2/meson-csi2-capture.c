// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson CSI-2 Capture Bridge
 *
 * Provides V4L2 video capture device for the Meson MIPI CSI-2 pipeline.
 * Connects to meson-csi2 subdev via async notifier, creating the
 * v4l2_device that enables cascading subdev registration (CSI-2 -> sensor).
 *
 * Data path: PHY → DWC Host → Adapter (DIR_MODE) → VDIN → Canvas DMA → DDR
 *
 * The adapter routes CSI-2 data through the DIR_MODE (direct to ISP/VDIN)
 * path. VDIN0 performs the actual DMA to system memory using the Amlogic
 * canvas/MIF interface.
 *
 * On SM1, the adapter supports DIR_MODE windowing registers but not DDR_MODE
 * registers (DDR_START_PIX, VC_MODE etc. are not present). Frame data exits
 * through VDIN's own DMA engine, not the adapter's DDR path.
 *
 * On G12B ("amlogic,g12b-csi-capture") the adapter's DDR_MODE writes each
 * frame to the V4L2 buffer itself and raises FRONT0_WR_DONE: no VDIN, no
 * canvas.  Data path: PHY -> DWC Host -> Adapter (DDR_MODE) -> DDR.
 *
 * Copyright (C) 2024 Da Xue <da@libre.computer>
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#include <linux/soc/amlogic/meson-canvas.h>
#include <linux/soc/amlogic/meson-vdin.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/videobuf2-dma-contig.h>

/* -------------------------------------------------------------------
 * CSI Adapter registers
 *
 * The adapter has multiple sub-blocks:
 *   Frontend (FRONTEND_IO): base + 0x000
 *   Reader/Pixel/Align:     base + 0x800
 * ------------------------------------------------------------------- */

/* Frontend registers (byte offsets from adapter base) */
#define ADAP_CLK_RESET			0x00
#define ADAP_GEN_CTRL0			0x04
#define ADAP_GEN_CTRL1			0x08
/*
 * GEN_CTRL1: the payload byte order, 2 bits per byte of each 32-bit word
 * naming the source byte (BSP t7c aml_adapter_hw.c adap_fe_set_byte_order,
 * aml_adapter.c: 0b11100100 in order, the YUV orders swap bytes).  0x1b
 * reverses each word: the BSP's YUV-sensor adapter (aml_g12b_adapter_hw.c)
 * writes it, its raw ISP path (system_am_adap.c) leaves the register alone.
 */
#define ADAP_GEN_CTRL1_BYTES_IN_ORDER	0xe4
#define ADAP_X_START_END_ISP		0x0C
#define ADAP_Y_START_END_ISP		0x10
#define ADAP_INTERRUPT_CTRL_STAT	0x50
#define ADAP_VC_MODE			0x1C

#define ADAP_GEN_STAT0			0x80
#define ADAP_ERR_STAT0			0x84
#define ADAP_PIC_SIZE_STAT		0x88
#define ADAP_STAT_TYPE_RCVD_L		0xC0
#define ADAP_STAT_TYPE_RCVD_H		0xC4

/*
 * Reader/Pixel/Alignment sub-block registers
 * Offset 0x800 from frontend base (BSP: RD_BASE - FRONTEND_BASE)
 */
#define ADAP_RPA_OFF			0x800
#define ADAP_DDR_RD0_CNTL0		(ADAP_RPA_OFF + 0x00)
#define ADAP_DDR_RD0_CNTL1		(ADAP_RPA_OFF + 0x04)
#define ADAP_PIXEL0_CNTL0		(ADAP_RPA_OFF + 0x80)
#define ADAP_PIXEL0_CNTL1		(ADAP_RPA_OFF + 0x84)
#define ADAP_ALIG_CNTL0		(ADAP_RPA_OFF + 0xC0)
#define ADAP_ALIG_CNTL1		(ADAP_RPA_OFF + 0xC4)
#define ADAP_ALIG_CNTL2		(ADAP_RPA_OFF + 0xC8)
#define ADAP_ALIG_CNTL6		(ADAP_RPA_OFF + 0xD8)
#define ADAP_ALIG_CNTL7		(ADAP_RPA_OFF + 0xDC)
#define ADAP_ALIG_CNTL8		(ADAP_RPA_OFF + 0xE0)
#define ADAP_OTHER_CNTL0		(ADAP_RPA_OFF + 0x100)

/*
 * G12B's full adapter writes the frame to DRAM itself (DDR_MODE). The node's
 * register window is the frontend (BSP isp-adapter@ff650000 + 0x4800, so the
 * offsets above hold); the IRQ mask/pending pair sits in the align block
 * (BSP aml_g12b_adapter_hw.{c,h}: ALIGN_BASE 0x5000, MIPI_ADAPT_IRQ_*0
 * 0x180/0x184, FRONT0_WR_DONE bit 19).
 */
#define ADAP_X_START_END_MEM		0x14
#define ADAP_Y_START_END_MEM		0x18
#define ADAP_VC_MODE2_MATCH_MASK_L	0x20
#define ADAP_VC_MODE2_MATCH_MASK_H	0x24
#define ADAP_VC_MODE2_MATCH_TO_VC_L	0x28
#define ADAP_VC_MODE2_MATCH_TO_VC_H	0x2C
#define ADAP_VC_MODE2_MATCH_TO_IGNORE_L	0x30
#define ADAP_VC_MODE2_MATCH_TO_IGNORE_H	0x34
#define ADAP_DDR_START_PIX		0x38
#define ADAP_DDR_START_PIX_ALT		0x3C
#define ADAP_DDR_STRIDE_PIX		0x40	/* [31:4]: line stride, 16-byte units */
#define ADAP_IRQ_MASK0			(ADAP_RPA_OFF + 0x180)
#define ADAP_IRQ_PENDING0		(ADAP_RPA_OFF + 0x184)
#define ADAP_IRQ_FRONT0_WR_DONE		BIT(19)
#define ADAP_GEN_CTRL0_ALL_TO_MEM	BIT(4)
#define ADAP_GEN_CTRL0_DDR		(ADAP_GEN_CTRL0_ALL_TO_MEM | BIT(12) | (0x3 << 16))
#define ADAP_GEN_CTRL0_CH_EN		GENMASK(3, 0)
#define ADAP_VC_MODE_DDR		0x11110000
#define ADAP_INT_CTRL_DDR		0x5	/* BSP g12b fe_int_mask */
#define ADAP_ISP_CLK_RATE		666666667	/* BSP adap_clk */

/*
 * G12B DIR_MODE: the adapter hands each frame straight to the ISP instead of
 * DRAM, used when the node's port 1 links to an available ISP. The values are
 * the BSP's raw-sensor path (V2603 arm-isp-5.4 subdev/sensor/src/platform/
 * system_am_adap.c: am_adap_frontend_init/_reader_init/_pixel_init/
 * _alig_init, and the *_start functions for the size-dependent fields).
 */
#define ADAP_GEN_CTRL0_DIR		(0x1 << 16)
#define ADAP_VC_MODE_DIR		0x00110000
#define ADAP_RD0_CNTL0_DIR		0xb5000004
#define ADAP_RD0_ENABLE			BIT(0)
#define ADAP_PIXEL0_DIR			BIT(31)		/* CNTL0: to the ISP */
#define ADAP_PIXEL0_FMT_SHIFT		13		/* CNTL0 [15:13]: AM_RAW8 3, RAW10 4, RAW12 5 */
#define ADAP_PIXEL1_DIR			0x80000808	/* CNTL1: enable, as _pixel_init/_start */
#define ADAP_ALIG_CNTL6_DIR		0x00fff011
#define ADAP_ALIG_CNTL7_DIR		0xc350c000
#define ADAP_ALIG_CNTL8_DIR		0x05231020
#define ADAP_ALIG_CNTL8_VAL		GENMASK(28, 16)	/* width < val < width + hblank */
#define ADAP_ALIG_ENABLE		BIT(31)
#define ADAP_ALIG_HBLANK		40		/* > 32 cycles */
#define ADAP_ALIG_VBLANK		60		/* > 48 lines */

/* -------------------------------------------------------------------
 * VDIN registers (byte offsets from the VDIN bank base)
 *
 * VDIN is the DMA engine that writes CSI frame data to memory through
 * the Amlogic canvas/MIF (Memory Interface) system.  The capture runs on
 * VDIN1 (VPU word 0x1300, VDIN0 + 0x100 as the BSP's addr_offset): on
 * SM1 VDIN1's writes reach DRAM, while a VDIN0 write request with pixels
 * behind it stalls and blocks the shared VDIN write path until reset.
 * Both cores have the same MIPI input select (VDIN_MUX_MIPI).
 * ------------------------------------------------------------------- */
#define VPU_PHYS_BASE			0xFF900000
#define VDIN0_PHYS_BASE			(VPU_PHYS_BASE + 0x4800)
#define VDIN1_PHYS_BASE			(VPU_PHYS_BASE + 0x4C00)
#define VDIN_MAP_SIZE			0x400

/* VPU words the built-in pattern needs (BSP vdin_set_bist_pattern + viuin) */
#define VPU_VIU2VDIN_HDN_PHYS		(VPU_PHYS_BASE + (0x2780 << 2))
#define VPU_VIU_VDIN_IF_MUX_CTRL_PHYS	(VPU_PHYS_BASE + (0x2783 << 2))

/* Register offsets from the VDIN bank base */
#define VDIN_LCNT_STATUS		0x10	/* [12:0] active lines written */
#define VDIN_COM_CTRL0			0x08
#define VDIN_COM_STATUS0		0x14
#define VDIN_COM_STATUS1		0x18
#define VDIN_ASFIFO_CTRL0		0x20
#define VDIN_WIDTHM1I_WIDTHM1O		0x28
#define VDIN_LFIFO_CTRL			0x68
#define VDIN_INTF_WIDTHM1		0x70
#define VDIN_WR_CTRL2			0x7C
#define VDIN_WR_CTRL			0x80
#define VDIN_WR_H_START_END		0x84
#define VDIN_WR_V_START_END		0x88

/* ASFIFO_CTRL3 at VPU offset 0x49BC = VDIN0_BASE + 0x1BC */
#define VDIN_ASFIFO_CTRL3		0x1BC

/* WR_CTRL canvas ID field (bits [7:0]) */
#define WR_CANVAS_BIT			0
#define WR_CANVAS_WID			8

/* VDIN internal clock gating */
#define VDIN_COM_GCLK_CTRL		0x6C	/* word 0x121B */
#define VDIN_COM_GCLK_CTRL2		0x1C0	/* word 0x1270 */

/* VDIN_MISC_CTRL at VPU word 0x2782 */
#define VPU_VDIN_MISC_PHYS		(VPU_PHYS_BASE + (0x2782 << 2))
/* VDIN1 MIF bits (BSP vdin_regs.h): MIF_ENABLE 16, OUT_MIF 17, OUT_AFBCE 18, MIF_RST 4 */
#define VDIN1_MIF_ENABLE_BIT		16
#define VDIN1_OUT_MIF_BIT		17
#define VDIN1_OUT_AFBCE_BIT		18
#define VDIN1_MIF_RST_BIT		4
#define VDIN0_MIF_ENABLE_BIT		19
#define VDIN0_OUT_MIF_BIT		20
#define VDIN0_OUT_AFBCE_BIT		21
#define VDIN0_MIF_RST_BIT		3

/* VPU_MISC_CTRL at VPU word 0x2740 — CSI2 input routing */
#define VPU_MISC_CTRL_PHYS		(VPU_PHYS_BASE + (0x2740 << 2))
#define ISP_IN_SEL_BIT			1
#define ISP_IN_SEL_WID			2
#define ISP_IN_SEL_MIPI_CSI2		2

/* COM_CTRL0 bits */
#define VDIN_SEL_BIT			0
#define VDIN_SEL_WID			4
#define VDIN_MUX_VIU1			7	/* loopback from VIU (built-in pattern) */
#define VDIN_MUX_MIPI			8

/* ASFIFO_CTRL3 bits */
#define VDI6_ASFIFO_CTRL_BIT		0
#define VDI7_ASFIFO_CTRL_BIT		8
#define VDI_ASFIFO_CTRL_WID		8

/* WR_CTRL bits */
#define WR_REQ_EN_BIT			8
#define VDIN_WR_CTRL_REG_PAUSE_BIT	10	/* BSP vdin_regs.h; 1 while running */
#define WR_REQ_URGENT_BIT		9
#define WR_FMT_BIT			12
#define WR_CANVAS_DOUBLE_BUF_EN_BIT	11	/* canvas ID latched at go_field */
#define LFIFO_SOFT_RST_EN_BIT		22	/* reset the line FIFO on v-sync */
#define FRAME_SOFT_RST_EN_BIT		23
#define HCONV_MODE_BIT			30
#define VCONV_MODE_BIT			16
#define SWAP_CBCR_BIT			18

/* Write MIF formats */
#define MIF_FMT_YUV422			0
#define MIF_FMT_YUV444			1
#define MIF_FMT_NV12_21			2	/* Y plane + CbCr plane, two canvases */

/* VDIN_WR_CTRL2 [7:0]: the canvas the NV12 CbCr plane is written through */
#define WR_CHROMA_CANVAS_BIT		0
#define WR_CHROMA_CANVAS_WID		8

/* Adapter interrupt bits */
#define ADAP_INT_WR_DONE_EN		BIT(1)
#define ADAP_INT_WR_DONE		BIT(2)

/* VDIN frame completion (COM_STATUS0 bit 2, clear via WR_CTRL bit 21) */
#define DIRECT_DONE_STATUS_BIT		2
#define DIRECT_DONE_CLR_BIT		21

#define MESON_CSI_CAP_NAME		"meson-csi-capture"
#define MESON_CSI_CAP_BUF_MIN		3
#define MESON_CSI_CAP_BUF_MAX		8	/* one canvas each */

/* Frame completion polling interval */
#define FRAME_POLL_MS			5
/* VDIN_LCNT_STATUS active-line count can step back this far within a frame */
#define MESON_CSI_CAP_LCNT_JITTER	16
/* No picture through the adapter this long after a start: restart the source */
#define MESON_CSI_CAP_START_TIMEOUT_MS	1000
#define MESON_CSI_CAP_START_RETRIES	3

/*
 * bist=1: VDIN's built-in pattern (a horizontal gray ramp) replaces the
 * camera, so the VDIN -> DRAM -> V4L2 path can be tested without a
 * working sensor link.
 */
static bool bist;
module_param(bist, bool, 0644);
MODULE_PARM_DESC(bist, "Capture VDIN's built-in test pattern instead of the CSI input");

/*
 * Bring-up knobs, read at each stream start: bits to set / clear in the
 * VDIN_WR_CTRL and VDIN_COM_CTRL0 values vdin_start() computes (set first,
 * then clear).  WR_REQ_EN (bit 8) is never set here: start_streaming owns it.
 */
static uint wr_ctrl_set, wr_ctrl_clr, com_ctrl0_set, com_ctrl0_clr;
module_param(wr_ctrl_set, uint, 0644);
module_param(wr_ctrl_clr, uint, 0644);
module_param(com_ctrl0_set, uint, 0644);
module_param(com_ctrl0_clr, uint, 0644);
MODULE_PARM_DESC(wr_ctrl_set, "VDIN_WR_CTRL bits to set at stream start");
MODULE_PARM_DESC(wr_ctrl_clr, "VDIN_WR_CTRL bits to clear at stream start");
MODULE_PARM_DESC(com_ctrl0_set, "VDIN_COM_CTRL0 bits to set at stream start");
MODULE_PARM_DESC(com_ctrl0_clr, "VDIN_COM_CTRL0 bits to clear at stream start");

static bool diag;
module_param(diag, bool, 0644);
MODULE_PARM_DESC(diag, "Log VDIN/adapter state at stream start (adds a 500 ms check)");

/* Bring-up knobs: nonzero replaces the adapter's GEN_CTRL0 / GEN_CTRL1 at stream start */
static uint adap_ctrl0, adap_ctrl1;
module_param(adap_ctrl0, uint, 0644);
module_param(adap_ctrl1, uint, 0644);
MODULE_PARM_DESC(adap_ctrl0, "CSI adapter GEN_CTRL0 override (0: the BSP's 0x003f080f)");
MODULE_PARM_DESC(adap_ctrl1, "CSI adapter GEN_CTRL1 override (0: 0x1b to VDIN, 0xe4 to the ISP)");

/* Test hook: the next N stream starts leave the adapter in reset, as if it saw no picture */
static uint start_wd_test;
module_param(start_wd_test, uint, 0644);
MODULE_PARM_DESC(start_wd_test, "Hold the adapter in reset on the next N starts, to exercise the start watchdog (test)");

/*
 * VDIN's write to a linear canvas needs a line pitch that is a whole number
 * of 64 bytes.  At any other pitch every second line lands offset (by 48 or
 * 64 bytes on a 1920-line frame: a 2592-byte line at pitch 2592), while the
 * same widths at a padded pitch are clean (2000, 2080, 2464, 2528, 2592).
 */
#define VDIN_PITCH_ALIGN		64

struct meson_csi_cap_fmt {
	u32	fourcc;
	u32	mbus_code;
	u8	bpp;
};

static const struct meson_csi_cap_fmt cap_formats[] = {
	{
		.fourcc    = V4L2_PIX_FMT_SBGGR8,
		.mbus_code = MEDIA_BUS_FMT_SBGGR8_1X8,
		.bpp       = 8,
	},
	{
		.fourcc    = V4L2_PIX_FMT_SGBRG8,
		.mbus_code = MEDIA_BUS_FMT_SGBRG8_1X8,
		.bpp       = 8,
	},
	{
		.fourcc    = V4L2_PIX_FMT_SGRBG8,
		.mbus_code = MEDIA_BUS_FMT_SGRBG8_1X8,
		.bpp       = 8,
	},
	{
		.fourcc    = V4L2_PIX_FMT_SRGGB8,
		.mbus_code = MEDIA_BUS_FMT_SRGGB8_1X8,
		.bpp       = 8,
	},
	{
		.fourcc    = V4L2_PIX_FMT_SBGGR10P,
		.mbus_code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.bpp       = 10,
	},
	{
		.fourcc    = V4L2_PIX_FMT_SGBRG10P,
		.mbus_code = MEDIA_BUS_FMT_SGBRG10_1X10,
		.bpp       = 10,
	},
	{
		.fourcc    = V4L2_PIX_FMT_SGRBG10P,
		.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.bpp       = 10,
	},
	{
		.fourcc    = V4L2_PIX_FMT_SRGGB10P,
		.mbus_code = MEDIA_BUS_FMT_SRGGB10_1X10,
		.bpp       = 10,
	},
	{
		.fourcc    = V4L2_PIX_FMT_YUYV,
		.mbus_code = MEDIA_BUS_FMT_YUYV8_1X16,
		.bpp       = 16,
	},
	{
		.fourcc    = V4L2_PIX_FMT_UYVY,
		.mbus_code = MEDIA_BUS_FMT_UYVY8_1X16,
		.bpp       = 16,
	},
};

struct meson_csi_cap_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t paddr;
};

/* Per-SoC capture path */
struct meson_csi_cap_data {
	bool	ddr;	/* the adapter writes DRAM itself (G12B); else VDIN1 (SM1) */
};

struct meson_csi_cap {
	struct device			*dev;
	const struct meson_csi_cap_data	*data;
	int				adap_irq;	/* DDR path: FRONT0_WR_DONE */
	void __iomem			*adap_base;
	void __iomem			*vdin_base;
	void __iomem			*vdin_misc;
	void __iomem			*vpu_misc;
	void __iomem			*vpu_hdn;	/* VIU2VDIN_HDN, built-in pattern */
	void __iomem			*vpu_if_mux;	/* VIU_VDIN_IF_MUX_CTRL */
	u32				last_lines;	/* LCNT active lines at the last poll */
	u32				start_lines;	/* LCNT before the source starts */
	bool				cur_live;	/* VDIN is writing cur_buf: its canvas latched */
	unsigned long			start_jiffies;	/* stream (re)start, for the start watchdog */
	unsigned int			start_retries;
	bool				got_picture;	/* the adapter has counted a picture */
	bool				source_on;	/* our CSI-2 s_stream(1) succeeded */
	struct meson_canvas		*canvas;
	u8				canvas_id;	/* the canvas VDIN writes through now */
	u8				canvas_buf[MESON_CSI_CAP_BUF_MAX];	/* one per vb2 index */
	u8				canvas_chroma;	/* NV12 CbCr plane -> chroma_dma */
	void				*chroma_vaddr;	/* scratch CbCr plane, Bayer formats only */
	dma_addr_t			chroma_dma;
	size_t				chroma_size;
	struct clk			*clk_gate;
	struct clk			*clk_isp;
	struct clk			*clk_adapt;
	struct clk			*clk_viub;	/* VPU CLKB, on for the VDIN unlock */

	struct v4l2_device		v4l2_dev;
	/*
	 * The video node is the only user interface (no subdev nodes), so the
	 * sensor's controls (exposure, gain, white balance) are merged here
	 * as each subdev registers, and /dev/videoN exposes them.
	 */
	struct v4l2_ctrl_handler	ctrls;
	struct media_device		media_dev;
	struct video_device		vdev;
	struct vb2_queue		queue;
	struct v4l2_async_notifier	notifier;

	struct v4l2_subdev		*csi2_sd;
	struct media_pad		pad;

	/*
	 * Direct mode (G12B, port 1 linked to an available ISP): the bridge is
	 * a subdev in the ISP's media graph, between the CSI-2 receiver and the
	 * ISP, and none of the video node / media device above is registered.
	 */
	bool				direct;
	/* Direct mode: this device is the ISP's runtime-PM supplier (see link_isp) */
	struct device_link		*isp_link;
	struct device			*isp_consumer;
	struct v4l2_subdev		sd;
	struct media_pad		sd_pads[2];

	struct mutex			lock;
	spinlock_t			qlock;

	struct v4l2_pix_format		fmt;
	const struct meson_csi_cap_fmt	*cap_fmt;

	struct list_head		buf_list;
	struct meson_csi_cap_buffer	*cur_buf;	/* VDIN writes this frame into it */
	struct meson_csi_cap_buffer	*next_buf;	/* canvas named, latches at next v-sync */
	int				vsync_irq;	/* VDIN1 v-sync (vendor DT: GIC SPI 85), <= 0: poll */
	unsigned int			sequence;
	bool				streaming;

	struct delayed_work		frame_work;
};

static const struct meson_csi_cap_fmt *find_fmt_by_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cap_formats); i++)
		if (cap_formats[i].fourcc == fourcc)
			return &cap_formats[i];
	return NULL;
}

static const struct meson_csi_cap_fmt *find_fmt_by_mbus(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cap_formats); i++)
		if (cap_formats[i].mbus_code == code)
			return &cap_formats[i];
	return NULL;
}

/*
 * VDIN has no RAW write format, and the SM1 adapter has no RAW unpack: it
 * hands VDIN the CSI-2 payload one byte per "pixel", each byte landing in Y
 * (and, through the 4:2:2 -> 4:4:4 step, in Cb and Cr too).  For the Bayer
 * formats VDIN writes NV12: the Y plane is the V4L2 buffer and holds the
 * payload bytes in order; the CbCr plane goes to a driver-owned scratch
 * buffer nobody reads.  RAW8 is one byte per pixel; RAW10 arrives as the
 * CSI-2 packing (four pixels' high bytes, then one byte of their low bits),
 * which is exactly V4L2's Sxxxx10P layout, so both are written the same way
 * with the adapter and VDIN windows set to the line's byte count.
 */
static inline bool cap_fmt_is_raw(const struct meson_csi_cap_fmt *fmt)
{
	return fmt && (fmt->bpp == 8 || fmt->bpp == 10);
}

/* Payload bytes per line: the width the adapter and VDIN are programmed with */
static inline u32 cap_line_bytes(u32 width, const struct meson_csi_cap_fmt *fmt)
{
	if (fmt && fmt->bpp == 10)
		return DIV_ROUND_UP(width * 5, 4);
	return width;
}

/*
 * Canvas byte order.  SWAP128 puts VDIN's 16-bit YUV 4:2:2 pixels in order.
 * For the NV12 Y plane it leaves each 32-bit word byte-reversed against the
 * CSI-2 payload: a RAW10-as-RAW8 frame unpacks smoothly only after reversing
 * every 4 bytes, and a RAW8 frame matches the same scene's RAW10 high bytes
 * (correlation 0.991 against 0.861) only after the same reversal.  So the
 * byte formats drop the 16-in-32 and 8-in-16 swaps.
 */
#define VDIN_CANVAS_ENDIAN_BYTES	(MESON_CANVAS_ENDIAN_SWAP128 ^ \
					 MESON_CANVAS_ENDIAN_SWAP32)

static inline u8 cap_canvas_endian(const struct meson_csi_cap_fmt *fmt)
{
	return cap_fmt_is_raw(fmt) ? VDIN_CANVAS_ENDIAN_BYTES :
				     MESON_CANVAS_ENDIAN_SWAP128;
}

static inline u32 cap_bytesperline(const struct v4l2_pix_format *f,
				   const struct meson_csi_cap_fmt *fmt)
{
	if (cap_fmt_is_raw(fmt))	/* NV12 Y plane */
		return ALIGN(cap_line_bytes(f->width, fmt), VDIN_PITCH_ALIGN);
	/* YUV422: 2 bytes per pixel */
	return f->width * 2;
}

/* -------------------------------------------------------------------
 * VDIN0 register helpers
 * ------------------------------------------------------------------- */

static inline u32 vdin_read(struct meson_csi_cap *cap, u32 reg)
{
	return readl(cap->vdin_base + reg);
}

static inline void vdin_write(struct meson_csi_cap *cap, u32 reg, u32 val)
{
	writel(val, cap->vdin_base + reg);
}

static inline void vdin_write_bits(struct meson_csi_cap *cap, u32 reg,
				   u32 val, u32 start, u32 len)
{
	u32 tmp = vdin_read(cap, reg);
	u32 mask = ((1 << len) - 1) << start;

	tmp &= ~mask;
	tmp |= (val << start) & mask;
	vdin_write(cap, reg, tmp);
}

/* -------------------------------------------------------------------
 * CSI Adapter configuration (BSP-compatible, no DDR mode)
 * ------------------------------------------------------------------- */

static void adap_init(struct meson_csi_cap *cap)
{
	u32 width = cap_line_bytes(cap->fmt.width, cap->cap_fmt);
	u32 height = cap->fmt.height;

	if (!cap->adap_base)
		return;

	/*
	 * BSP init_am_mipi_csi2_adapter() sequence (mipi_hw.c:200-238):
	 * 1. Release reset (CLK_RESET=0)
	 * 2. Configure GEN_CTRL0, windows, interrupts
	 * 3. Enable clock LAST (CLK_RESET=0x2, bit[1]=clock enable)
	 *
	 * BSP uses CLK_RESET=0x2 (only bit[1]), NOT 0x6 (bits[2:1]).
	 * The ISP-path code uses 0x6 but the TVIN/amvdec_csi path uses 0x2.
	 */
	writel(0x0, cap->adap_base + ADAP_CLK_RESET);
	udelay(100);

	/*
	 * GEN_CTRL0: BSP amvdec_csi init_am_mipi_csi2_adapter() value.
	 *   bit[21]     = 1 (CSI2_CFG_422TO444_MODE)
	 *   bits[20:16] = 0x1F (color format mapping, all types)
	 *   bit[11]     = 1 (CSI2_CFG_BUFFER_PIC_SIZE)
	 *   bit[4]      = 0 (CSI2_CFG_ALL_TO_MEM=0, direct path)
	 *   bits[3:0]   = 0xF (enable)
	 *
	 * Full BSP value: 0x003F080F (vs our previous 0x001F080F)
	 */
	writel(adap_ctrl0 ? adap_ctrl0 : 0x003F080F, cap->adap_base + ADAP_GEN_CTRL0);

	/*
	 * GEN_CTRL1: BSP g12b adapter writes 0x1B.
	 * SM1 adapter only has bits[13:0] writable.
	 */
	writel(adap_ctrl1 ? adap_ctrl1 : 0x0000001B, cap->adap_base + ADAP_GEN_CTRL1);

	/* ISP window: actual frame dimensions */
	writel(((width - 1) << 16) | 0, cap->adap_base + ADAP_X_START_END_ISP);
	writel(((height - 1) << 16) | 0, cap->adap_base + ADAP_Y_START_END_ISP);

	/* Enable adapter interrupt (BSP writes (1 << 1)) */
	writel(0x2, cap->adap_base + ADAP_INTERRUPT_CTRL_STAT);

	/* Enable module clock LAST (BSP sequence) */
	writel(0x2, cap->adap_base + ADAP_CLK_RESET);

	dev_dbg(cap->dev, "adap_init: GEN_CTRL0=0x%08x GEN_CTRL1=0x%08x CLK_RST=0x%08x INT=0x%08x\n",
		readl(cap->adap_base + ADAP_GEN_CTRL0),
		readl(cap->adap_base + ADAP_GEN_CTRL1),
		readl(cap->adap_base + ADAP_CLK_RESET),
		readl(cap->adap_base + ADAP_INTERRUPT_CTRL_STAT));
}

static void adap_stop(struct meson_csi_cap *cap)
{
	if (!cap->adap_base)
		return;

	/* Assert reset */
	writel(0x1, cap->adap_base + ADAP_CLK_RESET);
}

/* -------------------------------------------------------------------
 * G12B: the adapter's DDR_MODE (BSP aml_g12b_adapter_hw.c
 * adap_frontend_init / adap_hw_start / adap_stream_cfg_buf)
 * ------------------------------------------------------------------- */

static void adap_ddr_set_buf(struct meson_csi_cap *cap, dma_addr_t paddr)
{
	writel(lower_32_bits(paddr), cap->adap_base + ADAP_DDR_START_PIX);
	writel(lower_32_bits(paddr), cap->adap_base + ADAP_DDR_START_PIX_ALT);
}

/* Everything but the channel enables, which start the write (adap_ddr_on) */
static void adap_ddr_init(struct meson_csi_cap *cap, dma_addr_t paddr)
{
	void __iomem *a = cap->adap_base;
	u32 w = cap->fmt.width;		/* pixels, as the BSP's param->width */
	u32 h = cap->fmt.height;
	u32 stride = cap->fmt.bytesperline / 16;
	u32 val;

	/* reset pulse, then the clock on with reset released (BSP 7, 6, 6) */
	writel(0x7, a + ADAP_CLK_RESET);
	udelay(10);
	writel(0x6, a + ADAP_CLK_RESET);
	writel(0x6, a + ADAP_CLK_RESET);

	writel((w - 1) << 16, a + ADAP_X_START_END_ISP);
	writel((h - 1) << 16, a + ADAP_Y_START_END_ISP);
	writel((w - 1) << 16, a + ADAP_X_START_END_MEM);
	writel((h - 1) << 16, a + ADAP_Y_START_END_MEM);

	val = readl(a + ADAP_DDR_STRIDE_PIX) & GENMASK(3, 0);
	writel(val | (stride << 4), a + ADAP_DDR_STRIDE_PIX);
	adap_ddr_set_buf(cap, paddr);

	writel(ADAP_INT_CTRL_DDR, a + ADAP_INTERRUPT_CTRL_STAT);
	writel(ADAP_VC_MODE_DDR, a + ADAP_VC_MODE);
	writel(ADAP_GEN_CTRL0_DDR, a + ADAP_GEN_CTRL0);
	writel(0x1B, a + ADAP_GEN_CTRL1);
	writel(0, a + ADAP_ERR_STAT0);

	/* clear a stale write-done, then unmask it */
	writel(readl(a + ADAP_IRQ_PENDING0), a + ADAP_IRQ_PENDING0);
	writel(readl(a + ADAP_IRQ_MASK0) | ADAP_IRQ_FRONT0_WR_DONE, a + ADAP_IRQ_MASK0);
}

static void adap_ddr_on(struct meson_csi_cap *cap)
{
	writel(readl(cap->adap_base + ADAP_GEN_CTRL0) | ADAP_GEN_CTRL0_CH_EN,
	       cap->adap_base + ADAP_GEN_CTRL0);
}

static void adap_ddr_stop(struct meson_csi_cap *cap)
{
	void __iomem *a = cap->adap_base;

	writel(readl(a + ADAP_GEN_CTRL0) & ~ADAP_GEN_CTRL0_CH_EN, a + ADAP_GEN_CTRL0);
	writel(readl(a + ADAP_IRQ_MASK0) & ~ADAP_IRQ_FRONT0_WR_DONE, a + ADAP_IRQ_MASK0);
	writel(readl(a + ADAP_IRQ_PENDING0), a + ADAP_IRQ_PENDING0);
	writel(0x7, a + ADAP_CLK_RESET);
}

/*
 * A frame is in DRAM: hand back the buffer it went to and aim the next frame
 * at the next queued buffer.  With none queued the adapter keeps writing the
 * same buffer, which is then dropped (counted, not returned), as the BSP's
 * adap_cap_irq_handler does.
 */
static irqreturn_t meson_csi_cap_adap_isr(int irq, void *data)
{
	struct meson_csi_cap *cap = data;
	struct meson_csi_cap_buffer *done = NULL, *next;
	u32 pending;

	pending = readl(cap->adap_base + ADAP_IRQ_PENDING0);
	writel(pending, cap->adap_base + ADAP_IRQ_PENDING0);
	if (!(pending & ADAP_IRQ_FRONT0_WR_DONE))
		return pending ? IRQ_HANDLED : IRQ_NONE;

	spin_lock(&cap->qlock);
	if (!cap->streaming || !cap->cur_buf) {
		spin_unlock(&cap->qlock);
		return IRQ_HANDLED;
	}
	next = list_first_entry_or_null(&cap->buf_list,
					struct meson_csi_cap_buffer, list);
	if (next) {
		list_del(&next->list);
		done = cap->cur_buf;
		cap->cur_buf = next;
		adap_ddr_set_buf(cap, next->paddr);
	} else {
		cap->sequence++;	/* dropped: no buffer queued */
	}
	if (done) {
		done->vb.vb2_buf.timestamp = ktime_get_ns();
		done->vb.sequence = cap->sequence++;
		done->vb.field = V4L2_FIELD_NONE;
		vb2_buffer_done(&done->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}
	spin_unlock(&cap->qlock);

	return IRQ_HANDLED;
}

/* -------------------------------------------------------------------
 * VDIN0 DMA engine configuration
 * ------------------------------------------------------------------- */

/*
 * VDIN's TrustZone registers are opened by BL31 on request, as the vendor
 * does on every VDIN enable (BSP vdin_ctl.c vdin_enable_module() ->
 * vdin_secure_reg0_cfg(), SMC VDIN_SECURE_CFG).  Our TF-A handles it on
 * G12A/SM1 and refuses unless the VPU domain is powered and VAPB is on;
 * BL31 without the handler answers SMCCC_RET_NOT_SUPPORTED.  The same call
 * opens VDIN0 for the DRM writeback (meson_writeback.c); both use
 * <linux/soc/amlogic/meson-vdin.h>.
 */
static void vdin_secure_cfg(struct meson_csi_cap *cap)
{
	u64 res = meson_vdin_secure_cfg();

	dev_dbg(cap->dev, "VDIN_SECURE_CFG: a0=0x%llx\n", res);
}

static void vdin_start(struct meson_csi_cap *cap)
{
	u32 width = cap_line_bytes(cap->fmt.width, cap->cap_fmt);
	u32 height = cap->fmt.height;
	u32 wr_ctrl;

	if (!cap->vdin_base)
		return;

	vdin_secure_cfg(cap);

	/*
	 * Route CSI2 adapter output through VPU fabric.
	 * VPU_MISC_CTRL bits [2:1] = 10b selects MIPI CSI2 as input.
	 */
	if (cap->vpu_misc) {
		u32 val = readl(cap->vpu_misc);

		val &= ~(3 << ISP_IN_SEL_BIT);
		val |= (ISP_IN_SEL_MIPI_CSI2 << ISP_IN_SEL_BIT);
		writel(val, cap->vpu_misc);
		dev_dbg(cap->dev, "VPU_MISC_CTRL=0x%08x (CSI2 routed)\n",
			readl(cap->vpu_misc));
	}

	/*
	 * Enable VDIN1 MIF (Memory Interface) via VDIN_MISC_CTRL, and keep
	 * VDIN0's MIF off: BSP MIF_ENABLE (bit 16) and OUT_MIF (bit 17),
	 * AFBCE (bit 18) cleared.
	 */
	if (cap->vdin_misc) {
		u32 misc = readl(cap->vdin_misc);

		misc &= ~(BIT(VDIN0_MIF_ENABLE_BIT) | BIT(VDIN0_OUT_MIF_BIT));

		/* Reset MIF first */
		misc |= BIT(VDIN1_MIF_RST_BIT);
		writel(misc, cap->vdin_misc);
		udelay(1);
		misc &= ~BIT(VDIN1_MIF_RST_BIT);
		writel(misc, cap->vdin_misc);

		/* Enable MIF and output to MIF (not AFBCE) */
		misc |= BIT(VDIN1_MIF_ENABLE_BIT);
		misc |= BIT(VDIN1_OUT_MIF_BIT);
		misc &= ~BIT(VDIN1_OUT_AFBCE_BIT);
		writel(misc, cap->vdin_misc);
	}

	/*
	 * Enable all VDIN internal clocks (0 = all auto/enabled).
	 * BSP vdin_clk_on_off() writes both GCLK_CTRL and GCLK_CTRL2.
	 * Default 0x5555... = all gated; must write 0 to un-gate.
	 */
	vdin_write(cap, VDIN_COM_GCLK_CTRL, 0x0);
	vdin_write(cap, VDIN_COM_GCLK_CTRL2, 0x0);

	/*
	 * COM_CTRL0: Enable data input, select MIPI, set component mapping.
	 * BSP vdin_set_top() + vdin_set_color_map():
	 *   bit[4]     = 1 (COMMON_DATA_IN_EN)
	 *   bits[26:20]= 0 (HOLD_LN: lines to hold read enable after a delayed
	 *                go_field; the BSP's 0x910 base leaves it 0.  At 8, as
	 *                this driver used to write it, the last 7 of 480 camera
	 *                lines never reached DRAM)
	 *   bits[3:0]  = 8 (VDIN_MUX_MIPI)
	 *   bits[8:6]  = 0 (COMP0=Y)
	 *   bits[10:8] = 1 (COMP1=Cb/B)
	 *   bits[12:10]= 2 (COMP2=Cr/R)
	 */
	{
		u32 ctrl0 = vdin_read(cap, VDIN_COM_CTRL0);

		ctrl0 &= ~0x1FFF;	/* clear mux + comp mapping */
		ctrl0 &= ~(0x7F << 20);	/* HOLD_LN = 0 */
		ctrl0 |= bist ? VDIN_MUX_VIU1 : VDIN_MUX_MIPI;	/* bits[3:0] */
		ctrl0 |= BIT(4);			/* enable data input */
		ctrl0 |= (0 << 6);			/* COMP0 = Y */
		ctrl0 |= (1 << 8);			/* COMP1 = Cb */
		ctrl0 |= (2 << 10);			/* COMP2 = Cr */
		ctrl0 = (ctrl0 | com_ctrl0_set) & ~com_ctrl0_clr;
		vdin_write(cap, VDIN_COM_CTRL0, ctrl0);
	}

	if (bist) {
		/*
		 * Built-in pattern (BSP vdin_set_bist_pattern): VIU loopback
		 * input with the VDI6 FIFO byte, a 720-pixel VIU2VDIN line, and
		 * the generator on with de_start 7, v-blank 0x3f, h-blank 0xff,
		 * horizontal gray.  The widths stay at their 720/default values.
		 */
		if (cap->vpu_hdn)
			writel((readl(cap->vpu_hdn) & ~0x3FFF) | 720, cap->vpu_hdn);
		if (cap->vpu_if_mux)
			writel(0x04040404, cap->vpu_if_mux);	/* ENCL, four fields */
		vdin_write_bits(cap, VDIN_ASFIFO_CTRL3,
				0xe4, VDI6_ASFIFO_CTRL_BIT, VDI_ASFIFO_CTRL_WID);
		vdin_write(cap, VDIN_ASFIFO_CTRL0, (7 << 28) | (0x3F << 20) |
			   (0xFF << 12) | BIT(8));
		vdin_write(cap, VDIN_WIDTHM1I_WIDTHM1O, (719 << 16) | 719);
	} else {
		vdin_write(cap, VDIN_ASFIFO_CTRL0, 0);
		/* Configure ASFIFO for MIPI input (VDI7) */
		vdin_write_bits(cap, VDIN_ASFIFO_CTRL3,
				0xe0, VDI7_ASFIFO_CTRL_BIT, VDI_ASFIFO_CTRL_WID);

		/*
		 * Input/output width (BSP: VDIN_WIDTHM1I_WIDTHM1O).
		 * bits[27:16] = input width - 1
		 * bits[11:0]  = output width - 1
		 */
		vdin_write(cap, VDIN_WIDTHM1I_WIDTHM1O,
			   ((width - 1) << 16) | (width - 1));

		/* Interface width */
		vdin_write(cap, VDIN_INTF_WIDTHM1, width - 1);
	}

	/*
	 * Line FIFO buffer size: left at the hardware default 0x780, as the BSP
	 * does.  (Writing width - 1 here, as this driver used to, starves the
	 * line FIFO.)
	 */
	vdin_write_bits(cap, VDIN_LFIFO_CTRL, 0x780, 0, 13);

	/* Write window */
	vdin_write(cap, VDIN_WR_H_START_END, width - 1);
	vdin_write(cap, VDIN_WR_V_START_END, height - 1);
	cap->last_lines = 0;

	/*
	 * Write control: YUV422 format, enable write request.
	 * VDIN processes CSI data and outputs in YUV422 format (2 bytes/pixel).
	 * For raw Bayer, sensor data appears in the Y component.
	 */
	wr_ctrl = 0;
	wr_ctrl |= (2 << HCONV_MODE_BIT);	/* hconv_mode = 2 (average) */
	if (cap_fmt_is_raw(cap->cap_fmt)) {
		/*
		 * NV12 (BSP vdin_set_wr_ctrl): VCONV_MODE 0 (even lines' CbCr),
		 * SWAP_CBCR 0, the CbCr plane through the chroma canvas.
		 */
		wr_ctrl |= (MIF_FMT_NV12_21 << WR_FMT_BIT);
		vdin_write_bits(cap, VDIN_WR_CTRL2, cap->canvas_chroma,
				WR_CHROMA_CANVAS_BIT, WR_CHROMA_CANVAS_WID);
	} else {
		wr_ctrl |= (MIF_FMT_YUV422 << WR_FMT_BIT);
	}
	/*
	 * REG_PAUSE set, as in the BSP's running state (vdin_set_wr_ctrl();
	 * cleared only around its MIF reset).  Without it the SoC locked up
	 * within about 1-22 s of camera streaming; with it, 90 s streams run
	 * clean.  The canvas ID this driver rewrites at every buffer swap lands
	 * mid-frame, and REG_PAUSE is the only change that stops the lockup.
	 *
	 * LFIFO and frame soft reset at every go_field stay on.  The BSP leaves
	 * both off (pulsing FRAME_SOFT_RST_EN only inside its MIF reset), but
	 * dropping them together with REG_PAUSE and HOLD_LN 0 locked the board
	 * at the first stream start (kernel 02057; HOLD_LN 0 alone with
	 * REG_PAUSE streams clean).  wr_ctrl_set / wr_ctrl_clr vary them.
	 */
	wr_ctrl |= BIT(VDIN_WR_CTRL_REG_PAUSE_BIT);
	wr_ctrl |= BIT(LFIFO_SOFT_RST_EN_BIT) | BIT(FRAME_SOFT_RST_EN_BIT);
	wr_ctrl |= (1 << WR_REQ_URGENT_BIT);
	wr_ctrl |= BIT(WR_CANVAS_DOUBLE_BUF_EN_BIT);
	wr_ctrl |= cap->canvas_id;
	wr_ctrl = (wr_ctrl | wr_ctrl_set) & ~wr_ctrl_clr & ~BIT(WR_REQ_EN_BIT);
	/*
	 * The write request stays off until start_streaming has pointed the
	 * canvas at a queued buffer: until then the canvas still holds the
	 * previous stream's (freed) buffer address.
	 */
	vdin_write(cap, VDIN_WR_CTRL, wr_ctrl);
}

/*
 * One canvas per V4L2 buffer, configured once at stream start, as the BSP
 * does with its own buffers: while streaming nothing writes the canvas LUT,
 * a buffer change only names another canvas in WR_CTRL (latched at the
 * next go_field with WR_CANVAS_DOUBLE_BUF_EN).  Rewriting a LUT entry during
 * capture risks hitting the entry VDIN is writing through, since frames
 * (about 6 ms for the built-in pattern) outrun the poller.
 */
static void vdin_canvas_setup(struct meson_csi_cap *cap, unsigned int i, dma_addr_t addr)
{
	meson_canvas_config(cap->canvas, cap->canvas_buf[i],
			    addr, cap->fmt.bytesperline,
			    cap->fmt.height,
			    MESON_CANVAS_WRAP_NONE,
			    MESON_CANVAS_BLKMODE_LINEAR,
			    cap_canvas_endian(cap->cap_fmt));
}

static void vdin_set_buf(struct meson_csi_cap *cap, struct meson_csi_cap_buffer *buf)
{
	if (!cap->vdin_base || !cap->canvas)
		return;

	if (WARN_ON_ONCE(buf->vb.vb2_buf.index >= MESON_CSI_CAP_BUF_MAX))
		return;
	/*
	 * Point the buffer's canvas at it each time it becomes the target, not
	 * only at the stream start: a buffer added with CREATE_BUFS while
	 * streaming had its canvas still on the first buffer, and a DMABUF
	 * queued at an index another one held keeps the old one's address.
	 * VDIN is writing cur_buf meanwhile, through a different canvas.
	 */
	vdin_canvas_setup(cap, buf->vb.vb2_buf.index, buf->paddr);
	cap->canvas_id = cap->canvas_buf[buf->vb.vb2_buf.index];
	vdin_write_bits(cap, VDIN_WR_CTRL, cap->canvas_id,
			WR_CANVAS_BIT, WR_CANVAS_WID);
}

static void vdin_stop(struct meson_csi_cap *cap)
{
	if (!cap->vdin_base)
		return;

	/*
	 * Stop the way the BSP's vdin_hw_disable() does: input off and mux
	 * null first, so no new lines enter; let the writer drain what it
	 * holds; only then drop the write request.  The MIF enable bits in
	 * VDIN_MISC_CTRL stay as they are (the BSP never clears them on
	 * disable): clearing them with writes in flight locked the board up
	 * at every stream stop that followed real VDIN writes.
	 */
	vdin_write_bits(cap, VDIN_COM_CTRL0, 0, 4, 1);		/* data input off */
	vdin_write_bits(cap, VDIN_COM_CTRL0, 0, VDIN_SEL_BIT, VDIN_SEL_WID);
	vdin_write(cap, VDIN_ASFIFO_CTRL0, 0);			/* built-in pattern off */
	msleep(50);						/* > one frame */
	vdin_write_bits(cap, VDIN_WR_CTRL, 0, WR_REQ_EN_BIT, 1);

	/* Disable CSI2 routing in VPU */
	if (cap->vpu_misc) {
		u32 val = readl(cap->vpu_misc);

		val &= ~(3 << ISP_IN_SEL_BIT);
		writel(val, cap->vpu_misc);
	}
}

/* -------------------------------------------------------------------
 * Frame completion polling
 *
 * VDIN0 write-done IRQ requires integration with the VDIN IRQ
 * infrastructure. For initial bring-up, poll the adapter status
 * to detect frame boundaries.
 * ------------------------------------------------------------------- */

/*
 * VDIN v-sync: a frame has ended and the next begins.  The canvas named in
 * WR_CTRL latches at this go_field, so the buffer queued at the previous
 * v-sync (next_buf) is now being written, and the one written until now
 * (cur_buf) is complete.  Without a queued buffer VDIN goes on writing into
 * cur_buf, which is therefore not handed back (the frame is dropped).
 */
/* Name the next queued buffer's canvas, to latch at the next go_field; qlock held */
static void meson_csi_cap_name_next(struct meson_csi_cap *cap)
{
	if (cap->next_buf || list_empty(&cap->buf_list))
		return;
	cap->next_buf = list_first_entry(&cap->buf_list,
					 struct meson_csi_cap_buffer, list);
	list_del(&cap->next_buf->list);
	vdin_set_buf(cap, cap->next_buf);
}

static void meson_csi_cap_frame_end(struct meson_csi_cap *cap)
{
	struct meson_csi_cap_buffer *done = NULL;
	unsigned long flags;

	spin_lock_irqsave(&cap->qlock, flags);
	if (!cap->streaming) {
		spin_unlock_irqrestore(&cap->qlock, flags);
		return;
	}
	if (cap->next_buf) {
		done = cap->cur_buf;
		cap->cur_buf = cap->next_buf;
		cap->next_buf = NULL;
	} else {
		cap->sequence++;	/* dropped: no buffer queued */
	}
	cap->cur_live = true;	/* past a go_field, VDIN writes cur_buf */
	meson_csi_cap_name_next(cap);
	if (done) {
		done->vb.vb2_buf.timestamp = ktime_get_ns();
		done->vb.sequence = cap->sequence++;
		done->vb.field = V4L2_FIELD_NONE;
		vb2_buffer_done(&done->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}
	spin_unlock_irqrestore(&cap->qlock, flags);
}

static irqreturn_t meson_csi_cap_vsync_isr(int irq, void *data)
{
	meson_csi_cap_frame_end(data);
	return IRQ_HANDLED;
}

/* Start the CSI-2 source (receiver, PHY, sensor); 0 or its error */
static int meson_csi_cap_source_on(struct meson_csi_cap *cap)
{
	int ret = v4l2_subdev_call(cap->csi2_sd, video, s_stream, 1);

	cap->source_on = !ret;
	return ret;
}

/*
 * Stop the CSI-2 source if it is on.  A start that failed undid itself, and
 * .s_stream() must not stop a stopped subdev (the subdev core warns).
 */
static void meson_csi_cap_source_off(struct meson_csi_cap *cap)
{
	if (cap->source_on)
		v4l2_subdev_call(cap->csi2_sd, video, s_stream, 0);
	cap->source_on = false;
}

static void meson_csi_cap_frame_work(struct work_struct *work)
{
	struct meson_csi_cap *cap =
		container_of(work, struct meson_csi_cap, frame_work.work);
	u32 stat, lines, last;

	if (!cap->streaming)
		return;

	if (!cap->vdin_base)
		goto reschedule;

	stat = vdin_read(cap, VDIN_COM_STATUS0);

	/* Periodic debug: print VDIN status every ~2 seconds */
	{
		static unsigned int poll_cnt;

		if ((poll_cnt++ % 400) == 0) {
			dev_dbg(cap->dev, "poll: status0=0x%08x status1=0x%08x\n",
				stat, vdin_read(cap, VDIN_COM_STATUS1));
			if (cap->adap_base)
				dev_dbg(cap->dev, "  adap: stat0=0x%08x err=0x%08x pic=0x%08x int=0x%08x\n",
					readl(cap->adap_base + ADAP_GEN_STAT0),
					readl(cap->adap_base + ADAP_ERR_STAT0),
					readl(cap->adap_base + ADAP_PIC_SIZE_STAT),
					readl(cap->adap_base + ADAP_INTERRUPT_CTRL_STAT));
		}
	}

	/*
	 * Start watchdog.  About one start in 640 the adapter, switched on
	 * before the CSI-2 start, counts no picture at all (PIC_SIZE_STAT 0,
	 * no error) though the link starts as usual.  Restart the source in
	 * the start order: sensor and PHY off, so nothing flows; the adapter
	 * reset and switched on again while idle; then CSI-2 on.  Nothing is
	 * cut mid-frame, because no data is passing.
	 */
	if (cap->adap_base && !cap->got_picture) {
		if (readl(cap->adap_base + ADAP_PIC_SIZE_STAT))
			cap->got_picture = true;
		else if (time_after(jiffies, cap->start_jiffies +
				    msecs_to_jiffies(MESON_CSI_CAP_START_TIMEOUT_MS)) &&
			 cap->start_retries < MESON_CSI_CAP_START_RETRIES) {
			cap->start_retries++;
			dev_warn(cap->dev, "no picture %u ms after the start: restarting the source (%u of %u)\n",
				 jiffies_to_msecs(jiffies - cap->start_jiffies),
				 cap->start_retries, MESON_CSI_CAP_START_RETRIES);
			/*
			 * Stop only a source that is on: a restart that failed
			 * left it off, and the subdev core warns on a second
			 * stop.  The stop path below makes the same check.
			 */
			meson_csi_cap_source_off(cap);
			adap_stop(cap);
			adap_init(cap);
			if (meson_csi_cap_source_on(cap))
				dev_err(cap->dev, "source restart failed\n");
			cap->start_jiffies = jiffies;
			goto reschedule;
		}
	}

	/*
	 * Frame boundary.  COM_STATUS0 direct-done (bit 2, the BSP's pre-TM2
	 * completion test) never sets on SM1 while VDIN writes whole frames,
	 * and no VDIN interrupt fires, so the boundary is the active-line
	 * count of VDIN_LCNT_STATUS, which wraps at each new frame.  On the
	 * camera (640x480 at about 60 frames/s) it climbs 0..473 in about
	 * 16 ms, never reaching height - 1, and moves about 300 lines between
	 * polls, so a wrap shows as any fall: the count advances less than a
	 * frame per poll, so a new frame always reads below the last poll.
	 * Within a frame it can step back a few lines (374 then 369), hence
	 * the margin.  A wrap is handled like the v-sync interrupt: the canvas
	 * queued at the previous boundary latched at this go_field, so the
	 * buffer before it is complete.
	 *
	 * The first frame: at the start only cur_buf's canvas is named, and it
	 * latches at the first frame's go_field.  Naming the next canvas only at
	 * the first wrap made it latch a frame late, so the second frame went
	 * into cur_buf over the first one and the stream began at sequence 1
	 * (review finding 71).  Once the count moves off its value from before
	 * the source started, the first frame is being written into cur_buf, so
	 * the next canvas is named then, to latch at the first frame's end.
	 */
	lines = vdin_read(cap, VDIN_LCNT_STATUS) & 0x1FFF;
	last = cap->last_lines;
	cap->last_lines = lines;
	if (cap->vsync_irq > 0)
		goto reschedule;	/* the v-sync interrupt hands frames back */
	if (lines + MESON_CSI_CAP_LCNT_JITTER < last) {
		meson_csi_cap_frame_end(cap);
	} else if (lines != cap->start_lines || cap->cur_live) {
		unsigned long flags;

		spin_lock_irqsave(&cap->qlock, flags);
		if (cap->streaming) {
			cap->cur_live = true;
			meson_csi_cap_name_next(cap);
		}
		spin_unlock_irqrestore(&cap->qlock, flags);
	}

reschedule:
	if (cap->streaming)
		schedule_delayed_work(&cap->frame_work,
				      msecs_to_jiffies(FRAME_POLL_MS));
}

/* -------------------------------------------------------------------
 * videobuf2 operations
 * ------------------------------------------------------------------- */

static int meson_csi_cap_queue_setup(struct vb2_queue *q,
				     unsigned int *nbuffers,
				     unsigned int *nplanes,
				     unsigned int sizes[],
				     struct device *alloc_devs[])
{
	struct meson_csi_cap *cap = vb2_get_drv_priv(q);
	unsigned int size = cap->fmt.sizeimage;
	unsigned int have = vb2_get_num_buffers(q);

	/* one canvas per buffer: at most MESON_CSI_CAP_BUF_MAX in all */
	if (have >= MESON_CSI_CAP_BUF_MAX)
		return -ENOBUFS;
	*nbuffers = min(*nbuffers, MESON_CSI_CAP_BUF_MAX - have);

	if (*nplanes) {
		if (sizes[0] < size)
			return -EINVAL;
		return 0;
	}

	*nplanes = 1;
	sizes[0] = size;

	return 0;
}

static int meson_csi_cap_buf_prepare(struct vb2_buffer *vb)
{
	struct meson_csi_cap *cap = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cap->fmt.sizeimage)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, cap->fmt.sizeimage);

	return 0;
}

static void meson_csi_cap_buf_queue(struct vb2_buffer *vb)
{
	struct meson_csi_cap *cap = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct meson_csi_cap_buffer *buf =
		container_of(vbuf, struct meson_csi_cap_buffer, vb);
	unsigned long flags;

	buf->paddr = vb2_dma_contig_plane_dma_addr(vb, 0);

	spin_lock_irqsave(&cap->qlock, flags);
	list_add_tail(&buf->list, &cap->buf_list);
	spin_unlock_irqrestore(&cap->qlock, flags);
}

static void meson_csi_cap_free_chroma(struct meson_csi_cap *cap)
{
	if (!cap->chroma_vaddr)
		return;
	dma_free_coherent(cap->dev, cap->chroma_size, cap->chroma_vaddr,
			  cap->chroma_dma);
	cap->chroma_vaddr = NULL;
}

/*
 * Bring-up diagnostics at stream start (diag=1): the VDIN and adapter state,
 * and whether the current buffer changes within 500 ms.  Off by default:
 * the 500 ms wait was most of every stream's start latency.
 */
static void meson_csi_cap_start_diag(struct meson_csi_cap *cap)
{
	dev_info(cap->dev, "stream on: WR_CTRL=0x%08x canvas=%u\n",
		 vdin_read(cap, VDIN_WR_CTRL), cap->canvas_id);
	dev_info(cap->dev, "  COM_CTRL0=0x%08x ASFIFO3=0x%08x MISC=0x%08x\n",
		 vdin_read(cap, VDIN_COM_CTRL0),
		 vdin_read(cap, VDIN_ASFIFO_CTRL3),
		 cap->vdin_misc ? readl(cap->vdin_misc) : 0);
	if (cap->adap_base) {
		dev_info(cap->dev, "  ADAP: GEN_CTRL0=0x%08x CTRL1=0x%08x STAT0=0x%08x ERR=0x%08x PIC_SIZE=0x%08x\n",
			 readl(cap->adap_base + ADAP_GEN_CTRL0),
			 readl(cap->adap_base + ADAP_GEN_CTRL1),
			 readl(cap->adap_base + ADAP_GEN_STAT0),
			 readl(cap->adap_base + ADAP_ERR_STAT0),
			 readl(cap->adap_base + ADAP_PIC_SIZE_STAT));
		dev_info(cap->dev, "  ADAP: TYPE_RCVD_L=0x%08x TYPE_RCVD_H=0x%08x VC_MODE=0x%08x\n",
			 readl(cap->adap_base + ADAP_STAT_TYPE_RCVD_L),
			 readl(cap->adap_base + ADAP_STAT_TYPE_RCVD_H),
			 readl(cap->adap_base + ADAP_VC_MODE));
		dev_info(cap->dev, "  ADAP SHORT: 0xa0=0x%08x 0xa4=0x%08x 0xa8=0x%08x 0xac=0x%08x\n",
			 readl(cap->adap_base + 0xa0),
			 readl(cap->adap_base + 0xa4),
			 readl(cap->adap_base + 0xa8),
			 readl(cap->adap_base + 0xac));
	}

	if (cap->cur_buf) {
		void *vaddr = vb2_plane_vaddr(&cap->cur_buf->vb.vb2_buf, 0);

		if (vaddr) {
			u32 pre[4];

			memcpy(pre, vaddr, sizeof(pre));
			msleep(500);
			dev_info(cap->dev,
				 "DMA buf check: pre=[%08x %08x %08x %08x] post=[%08x %08x %08x %08x]\n",
				 pre[0], pre[1], pre[2], pre[3],
				 ((u32 *)vaddr)[0], ((u32 *)vaddr)[1],
				 ((u32 *)vaddr)[2], ((u32 *)vaddr)[3]);
		}
	}
}

/* Hand every buffer the driver holds back to vb2 in @state */
static void meson_csi_cap_return_bufs(struct meson_csi_cap *cap,
				      enum vb2_buffer_state state)
{
	struct meson_csi_cap_buffer *buf;
	unsigned long flags;

	spin_lock_irqsave(&cap->qlock, flags);
	if (cap->cur_buf) {
		vb2_buffer_done(&cap->cur_buf->vb.vb2_buf, state);
		cap->cur_buf = NULL;
	}
	if (cap->next_buf) {
		vb2_buffer_done(&cap->next_buf->vb.vb2_buf, state);
		cap->next_buf = NULL;
	}
	while (!list_empty(&cap->buf_list)) {
		buf = list_first_entry(&cap->buf_list,
				       struct meson_csi_cap_buffer, list);
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&cap->qlock, flags);
}

/*
 * G12B: the first queued buffer is the adapter's target, the adapter is set
 * up and its write-done unmasked while the sensor is silent, the CSI-2 side
 * (PHY, host, sensor) starts, then the channel enables start the writes (the
 * BSP's order: frontend init, hw start, sensor, stream on).
 */
static int meson_csi_cap_start_ddr(struct meson_csi_cap *cap)
{
	struct meson_csi_cap_buffer *buf;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&cap->qlock, flags);
	buf = list_first_entry_or_null(&cap->buf_list,
				       struct meson_csi_cap_buffer, list);
	if (buf) {
		list_del(&buf->list);
		cap->cur_buf = buf;
		cap->next_buf = NULL;
	}
	spin_unlock_irqrestore(&cap->qlock, flags);
	if (!buf) {
		ret = -ENOBUFS;
		goto err_bufs;
	}

	adap_ddr_init(cap, buf->paddr);
	cap->streaming = true;
	enable_irq(cap->adap_irq);

	ret = meson_csi_cap_source_on(cap);
	if (ret) {
		dev_err(cap->dev, "Failed to start CSI-2 stream: %d\n", ret);
		goto err_stop;
	}
	adap_ddr_on(cap);
	dev_dbg(cap->dev, "adapter DDR write on: GEN_CTRL0=0x%08x stride=0x%08x\n",
		readl(cap->adap_base + ADAP_GEN_CTRL0),
		readl(cap->adap_base + ADAP_DDR_STRIDE_PIX));

	return 0;

err_stop:
	cap->streaming = false;
	disable_irq(cap->adap_irq);
	adap_ddr_stop(cap);
err_bufs:
	meson_csi_cap_return_bufs(cap, VB2_BUF_STATE_QUEUED);
	return ret;
}

static struct v4l2_subdev *meson_csi_cap_sensor(struct meson_csi_cap *cap);

/*
 * The sensor and receiver have device nodes, so their formats can change
 * after the video node's: refuse a stream whose source no longer sends what
 * the buffers were sized for (size and bus code), as link validation would.
 */
static int meson_csi_cap_check_source(struct meson_csi_cap *cap)
{
	struct v4l2_subdev_format sfmt = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	struct v4l2_subdev_format rfmt = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	struct v4l2_subdev *sensor = meson_csi_cap_sensor(cap);

	if (!sensor || !cap->cap_fmt ||
	    v4l2_subdev_call(sensor, pad, get_fmt, NULL, &sfmt))
		return 0;	/* nothing to compare against */

	if (sfmt.format.width != cap->fmt.width ||
	    sfmt.format.height != cap->fmt.height ||
	    sfmt.format.code != cap->cap_fmt->mbus_code) {
		dev_dbg(cap->dev, "sensor sends %ux%u code 0x%04x, the node expects %ux%u code 0x%04x\n",
			sfmt.format.width, sfmt.format.height, sfmt.format.code,
			cap->fmt.width, cap->fmt.height, cap->cap_fmt->mbus_code);
		return -EPIPE;
	}

	/* the receiver's sink code sets the PHY's link frequency */
	if (!v4l2_subdev_call(cap->csi2_sd, pad, get_fmt, NULL, &rfmt) &&
	    rfmt.format.code != sfmt.format.code) {
		dev_dbg(cap->dev, "receiver expects code 0x%04x, the sensor sends 0x%04x\n",
			rfmt.format.code, sfmt.format.code);
		return -EPIPE;
	}

	return 0;
}

static int meson_csi_cap_start_streaming(struct vb2_queue *q,
					 unsigned int count)
{
	struct meson_csi_cap *cap = vb2_get_drv_priv(q);
	struct meson_csi_cap_buffer *buf;
	unsigned long flags;
	unsigned int i;
	int ret;

	ret = meson_csi_cap_check_source(cap);
	if (ret) {
		meson_csi_cap_return_bufs(cap, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	cap->sequence = 0;
	if (cap->data->ddr)
		return meson_csi_cap_start_ddr(cap);

	if (cap_fmt_is_raw(cap->cap_fmt)) {
		/* NV12 CbCr plane: the Y plane's line pitch, half the lines */
		cap->chroma_size = cap->fmt.bytesperline * DIV_ROUND_UP(cap->fmt.height, 2);
		cap->chroma_vaddr = dma_alloc_coherent(cap->dev, cap->chroma_size,
						       &cap->chroma_dma, GFP_KERNEL);
		if (!cap->chroma_vaddr) {
			ret = -ENOMEM;
			goto err_bufs;
		}
		meson_canvas_config(cap->canvas, cap->canvas_chroma,
				    cap->chroma_dma, cap->fmt.bytesperline,
				    DIV_ROUND_UP(cap->fmt.height, 2),
				    MESON_CANVAS_WRAP_NONE,
				    MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP128);
	}

	/* Configure VDIN0 DMA engine */
	vdin_start(cap);

	/* Set up first buffer for VDIN DMA */
	spin_lock_irqsave(&cap->qlock, flags);
	cap->next_buf = NULL;
	if (!list_empty(&cap->buf_list)) {
		buf = list_first_entry(&cap->buf_list,
				       struct meson_csi_cap_buffer, list);
		list_del(&buf->list);
		cap->cur_buf = buf;
		/*
		 * Configure every canvas now, before VDIN writes: one per vb2
		 * buffer, the spares on this first buffer.  Until the first
		 * go_field VDIN still writes through whichever ID it latched last
		 * stream, and that one points at a buffer we own as well.
		 */
		for (i = 0; i < MESON_CSI_CAP_BUF_MAX; i++) {
			struct vb2_buffer *vb = vb2_get_buffer(q, i);

			vdin_canvas_setup(cap, i, vb ? vb2_dma_contig_plane_dma_addr(vb, 0) :
					  buf->paddr);
		}
		vdin_set_buf(cap, buf);
		/* the canvas now points at a buffer we own: let VDIN write */
		vdin_write_bits(cap, VDIN_WR_CTRL, 1, WR_REQ_EN_BIT, 1);
	}
	spin_unlock_irqrestore(&cap->qlock, flags);

	/*
	 * Switch the adapter (CSI data routing, no DDR) on while the sensor is
	 * still silent, so the first data it passes to the armed VDIN is the
	 * start of the sensor's first frame.  Switched on into a running
	 * stream, the adapter starts at an arbitrary point of a frame, and the
	 * whole board froze at that start about once in 50 to 370 starts
	 * (02204); VDIN armed into an adapter already passing data froze at
	 * every start.  This order passed 1500 of 1500 RAW10 1080p starts.
	 *
	 * With settle_scan on, the adapter now sees the scan's corrupt
	 * packets; an adapter running through the scan saw no picture
	 * afterwards in 4 of 12 starts (PIC_SIZE_STAT 0, ERR 0x2).  The scan is
	 * a measuring tool, off by default.
	 */
	/* the line count with no data flowing: the poll's first-frame mark */
	cap->start_lines = cap->vdin_base ?
			   vdin_read(cap, VDIN_LCNT_STATUS) & 0x1FFF : 0;
	cap->cur_live = false;
	adap_init(cap);
	if (start_wd_test) {
		start_wd_test--;
		dev_info(cap->dev, "start_wd_test: adapter held in reset\n");
		adap_stop(cap);
	}

	/* Start CSI-2 pipeline (PHY + sensor) */
	ret = meson_csi_cap_source_on(cap);
	if (ret) {
		dev_err(cap->dev, "Failed to start CSI-2 stream: %d\n", ret);
		goto err_stop;
	}

	cap->start_jiffies = jiffies;
	cap->start_retries = 0;
	cap->got_picture = false;
	cap->streaming = true;

	/*
	 * GEN_CTRL0 already has bits[3:0]=0xF from adap_init().
	 * BSP amvdec_csi sets them during init, not as a separate start step.
	 * Read back to confirm.
	 */
	if (cap->adap_base) {
		dev_dbg(cap->dev, "adapter active: GEN_CTRL0=0x%08x\n",
			readl(cap->adap_base + ADAP_GEN_CTRL0));
	}

	/* Bring-up diagnostics (diag=1): register dump and a 500 ms DMA-change check */
	if (diag)
		meson_csi_cap_start_diag(cap);

	/* Start frame completion: v-sync interrupt when described, polling always (debug prints) */
	if (cap->vsync_irq > 0)
		enable_irq(cap->vsync_irq);
	schedule_delayed_work(&cap->frame_work,
			      msecs_to_jiffies(FRAME_POLL_MS));

	return 0;

err_stop:
	vdin_stop(cap);
	adap_stop(cap);
	meson_csi_cap_free_chroma(cap);

err_bufs:
	spin_lock_irqsave(&cap->qlock, flags);
	if (cap->cur_buf) {
		vb2_buffer_done(&cap->cur_buf->vb.vb2_buf,
				VB2_BUF_STATE_QUEUED);
		cap->cur_buf = NULL;
	}
	list_for_each_entry(buf, &cap->buf_list, list)
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_QUEUED);
	INIT_LIST_HEAD(&cap->buf_list);
	spin_unlock_irqrestore(&cap->qlock, flags);

	return ret;
}

static void meson_csi_cap_stop_streaming(struct vb2_queue *q)
{
	struct meson_csi_cap *cap = vb2_get_drv_priv(q);
	struct meson_csi_cap_buffer *buf;
	unsigned long flags;

	if (cap->data->ddr) {
		/* writer first, then the CSI-2 side, as the VDIN path below */
		cap->streaming = false;
		disable_irq(cap->adap_irq);	/* waits for a running handler */
		adap_ddr_stop(cap);
		meson_csi_cap_source_off(cap);
		meson_csi_cap_return_bufs(cap, VB2_BUF_STATE_ERROR);
		return;
	}

	cap->streaming = false;
	if (cap->vsync_irq > 0)
		disable_irq(cap->vsync_irq);	/* waits for a running handler */

	/* Stop frame polling */
	cancel_delayed_work_sync(&cap->frame_work);

	/*
	 * Stop from the writer back to the sensor, as the BSP does: VDIN's
	 * input off and its writer drained first, then the adapter, then the
	 * CSI-2 pipeline.  Stopping the sensor and PHY first cut camera lines
	 * off mid-frame while VDIN was still writing, and the next stream start
	 * locked the board up.
	 */
	vdin_stop(cap);
	adap_stop(cap);
	meson_csi_cap_source_off(cap);
	/* the writer is drained and its request off: the CbCr plane is idle */
	meson_csi_cap_free_chroma(cap);

	/* Return all buffers */
	spin_lock_irqsave(&cap->qlock, flags);
	if (cap->cur_buf) {
		vb2_buffer_done(&cap->cur_buf->vb.vb2_buf,
				VB2_BUF_STATE_ERROR);
		cap->cur_buf = NULL;
	}
	if (cap->next_buf) {
		vb2_buffer_done(&cap->next_buf->vb.vb2_buf,
				VB2_BUF_STATE_ERROR);
		cap->next_buf = NULL;
	}
	while (!list_empty(&cap->buf_list)) {
		buf = list_first_entry(&cap->buf_list,
				       struct meson_csi_cap_buffer, list);
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irqrestore(&cap->qlock, flags);
}

static const struct vb2_ops meson_csi_cap_vb2_ops = {
	.queue_setup     = meson_csi_cap_queue_setup,
	.buf_prepare     = meson_csi_cap_buf_prepare,
	.buf_queue       = meson_csi_cap_buf_queue,
	.start_streaming = meson_csi_cap_start_streaming,
	.stop_streaming  = meson_csi_cap_stop_streaming,
};

/* -------------------------------------------------------------------
 * V4L2 ioctl operations
 * ------------------------------------------------------------------- */

static int meson_csi_cap_querycap(struct file *file, void *fh,
				  struct v4l2_capability *cap)
{
	strscpy(cap->driver, MESON_CSI_CAP_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Meson CSI Capture", sizeof(cap->card));

	return 0;
}

/*
 * The formats and sizes offered are the sensor's: the receiver converts
 * nothing, so a format the sensor has no mode for would stream its default
 * mode's bytes under another name.  The sensor is the subdev on the far side
 * of the receiver's sink pad (pad 0); without one, the whole table is offered.
 */
static struct v4l2_subdev *meson_csi_cap_sensor(struct meson_csi_cap *cap)
{
	struct media_pad *pad = NULL;

	if (!cap->csi2_sd)
		return NULL;
	mutex_lock(&cap->media_dev.graph_mutex);
	pad = media_pad_remote_pad_first(&cap->csi2_sd->entity.pads[0]);
	mutex_unlock(&cap->media_dev.graph_mutex);
	if (!pad || !is_media_entity_v4l2_subdev(pad->entity))
		return NULL;
	return media_entity_to_v4l2_subdev(pad->entity);
}

/* The sensor's index'th code that has a capture format, or NULL */
static const struct meson_csi_cap_fmt *
meson_csi_cap_sensor_fmt(struct v4l2_subdev *sensor, unsigned int index)
{
	struct v4l2_subdev_mbus_code_enum ce = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
	};
	const struct meson_csi_cap_fmt *f;
	unsigned int i;

	/* as meson_csi_cap_nearest_size(): index set each pass, walk bounded */
	for (i = 0; i < 64; i++) {
		ce.index = i;
		if (v4l2_subdev_call(sensor, pad, enum_mbus_code, NULL, &ce))
			break;
		f = find_fmt_by_mbus(ce.code);
		if (f && !index--)
			return f;
	}
	return NULL;
}

/*
 * The format the sensor would send for a request: the request itself when
 * the sensor has its code, else the sensor's format of the same depth (a
 * Bayer request in another CFA order), else the sensor's first.
 */
static const struct meson_csi_cap_fmt *
meson_csi_cap_match_fmt(struct v4l2_subdev *sensor,
			const struct meson_csi_cap_fmt *want)
{
	const struct meson_csi_cap_fmt *f, *depth = NULL, *first = NULL;
	unsigned int i;

	for (i = 0; (f = meson_csi_cap_sensor_fmt(sensor, i)); i++) {
		if (f == want)
			return f;
		if (!depth && f->bpp == want->bpp)
			depth = f;
		if (!first)
			first = f;
	}
	return depth ?: first ?: want;
}

/*
 * The sensor's nearest mode for a size, by the distance the OV5647 picks its
 * mode with (|dw| + |dh|, the first of equals), so TRY_FMT returns what
 * S_FMT will get.
 */
static void meson_csi_cap_nearest_size(struct v4l2_subdev *sensor, u32 code,
				       u32 *width, u32 *height)
{
	struct v4l2_subdev_frame_size_enum fse = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.code = code,
	};
	u32 best_w = 0, best_h = 0, best = U32_MAX, d;
	unsigned int i;

	/*
	 * The index is set on every pass and the walk is bounded: a sensor
	 * driver that hands fse->index back changed must not make this spin
	 * (the OV5647 once returned it as 0, and this loop never ended).
	 */
	for (i = 0; i < 64; i++) {
		fse.index = i;
		if (v4l2_subdev_call(sensor, pad, enum_frame_size, NULL, &fse))
			break;
		d = abs((int)fse.max_width - (int)*width) +
		    abs((int)fse.max_height - (int)*height);

		if (d < best) {
			best = d;
			best_w = fse.max_width;
			best_h = fse.max_height;
		}
	}
	if (best != U32_MAX) {
		*width = best_w;
		*height = best_h;
	}
}

static int meson_csi_cap_enum_fmt(struct file *file, void *fh,
				  struct v4l2_fmtdesc *f)
{
	struct meson_csi_cap *cap = video_drvdata(file);
	struct v4l2_subdev *sensor = meson_csi_cap_sensor(cap);
	const struct meson_csi_cap_fmt *fmt;

	/*
	 * V4L2_CAP_IO_MC: with a media bus code, the formats the node can
	 * write from that code (a media-controller client such as libcamera
	 * sets the source's format itself and asks this).
	 */
	if (f->mbus_code) {
		unsigned int i, n = 0;

		for (i = 0; i < ARRAY_SIZE(cap_formats); i++) {
			if (cap_formats[i].mbus_code != f->mbus_code)
				continue;
			if (n++ == f->index) {
				f->pixelformat = cap_formats[i].fourcc;
				return 0;
			}
		}
		return -EINVAL;
	}

	if (sensor) {
		fmt = meson_csi_cap_sensor_fmt(sensor, f->index);
		if (!fmt)
			return -EINVAL;
	} else {
		if (f->index >= ARRAY_SIZE(cap_formats))
			return -EINVAL;
		fmt = &cap_formats[f->index];
	}

	f->pixelformat = fmt->fourcc;

	return 0;
}

static int meson_csi_cap_enum_framesizes(struct file *file, void *fh,
					 struct v4l2_frmsizeenum *fsize)
{
	struct meson_csi_cap *cap = video_drvdata(file);
	struct v4l2_subdev *sensor = meson_csi_cap_sensor(cap);
	const struct meson_csi_cap_fmt *fmt = find_fmt_by_fourcc(fsize->pixel_format);
	struct v4l2_subdev_frame_size_enum fse = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.index = fsize->index,
	};
	int ret;

	if (!fmt || !sensor || meson_csi_cap_match_fmt(sensor, fmt) != fmt)
		return -EINVAL;

	fse.code = fmt->mbus_code;
	ret = v4l2_subdev_call(sensor, pad, enum_frame_size, NULL, &fse);
	if (ret)
		return ret == -ENOIOCTLCMD ? -EINVAL : ret;

	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = fse.max_width;
	fsize->discrete.height = fse.max_height;

	return 0;
}

static int meson_csi_cap_g_fmt(struct file *file, void *fh,
			       struct v4l2_format *f)
{
	struct meson_csi_cap *cap = video_drvdata(file);

	f->fmt.pix = cap->fmt;

	return 0;
}

/*
 * snap: move the size to the sensor's nearest mode.  Off for a size the
 * sensor itself reported back from set_fmt (ov5647's diag_width is not an
 * enumerated mode).
 */
static void meson_csi_cap_adjust_fmt(struct meson_csi_cap *cap,
				     struct v4l2_pix_format *pix, bool snap)
{
	struct v4l2_subdev *sensor = meson_csi_cap_sensor(cap);
	const struct meson_csi_cap_fmt *fmt;

	fmt = find_fmt_by_fourcc(pix->pixelformat);
	if (!fmt)
		fmt = &cap_formats[0];
	if (sensor) {
		fmt = meson_csi_cap_match_fmt(sensor, fmt);
		if (snap)
			meson_csi_cap_nearest_size(sensor, fmt->mbus_code,
						   &pix->width, &pix->height);
	}
	pix->pixelformat = fmt->fourcc;

	/*
	 * A canvas line is a whole number of 8-byte words, and VDIN's width
	 * fields hold at most 4096 payload bytes (3272 RAW10 pixels).
	 */
	pix->width = round_down(clamp(pix->width, 16U,
				      fmt->bpp == 10 ? 3272U : 4096U), 8);
	pix->height = clamp(pix->height, 16U, 4096U);
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = cap_bytesperline(pix, fmt);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_RAW;
}

static int meson_csi_cap_try_fmt(struct file *file, void *fh,
				 struct v4l2_format *f)
{
	meson_csi_cap_adjust_fmt(video_drvdata(file), &f->fmt.pix, true);
	return 0;
}

/* Set a format on the capture node and the source chain (receiver, sensor) */
static void meson_csi_cap_apply_fmt(struct meson_csi_cap *cap,
				    struct v4l2_format *f)
{
	const struct meson_csi_cap_fmt *cfmt;
	struct v4l2_subdev_format sd_fmt = {};
	int ret;

	meson_csi_cap_adjust_fmt(cap, &f->fmt.pix, true);
	cfmt = find_fmt_by_fourcc(f->fmt.pix.pixelformat);

	/*
	 * Propagate format to the sensor subdev so it switches
	 * output mode (e.g., RAW10 vs YUV422).
	 */
	if (cap->csi2_sd && cfmt) {
		sd_fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
		sd_fmt.pad = 0;
		sd_fmt.format.width = f->fmt.pix.width;
		sd_fmt.format.height = f->fmt.pix.height;
		sd_fmt.format.code = cfmt->mbus_code;
		sd_fmt.format.field = V4L2_FIELD_NONE;

		ret = v4l2_subdev_call(cap->csi2_sd, pad, set_fmt,
				       NULL, NULL, &sd_fmt);
		if (ret && ret != -ENOIOCTLCMD) {
			dev_warn(cap->dev,
				 "subdev set_fmt failed: %d\n", ret);
		} else if (!ret) {
			/*
			 * Report what the sensor really sends when it is the
			 * same depth: an 8-bit Bayer request comes back in the
			 * sensor's own CFA order (OV5647 RAW8: GBRG).
			 */
			const struct meson_csi_cap_fmt *got =
				find_fmt_by_mbus(sd_fmt.format.code);

			if (got && got != cfmt && got->bpp == cfmt->bpp) {
				cfmt = got;
				f->fmt.pix.pixelformat = got->fourcc;
			}

			/*
			 * And the size it really sends: the sensor picks its
			 * nearest mode, and buffers sized for the request
			 * instead (a 2592x1944 RAW8 ask when the nearest 8-bit
			 * mode is 2560x1920) never complete a frame.
			 */
			if (sd_fmt.format.width && sd_fmt.format.height &&
			    (sd_fmt.format.width != f->fmt.pix.width ||
			     sd_fmt.format.height != f->fmt.pix.height)) {
				f->fmt.pix.width = sd_fmt.format.width;
				f->fmt.pix.height = sd_fmt.format.height;
				meson_csi_cap_adjust_fmt(cap, &f->fmt.pix, false);
				cfmt = find_fmt_by_fourcc(f->fmt.pix.pixelformat);
			}
		}
	}

	cap->fmt = f->fmt.pix;
	cap->cap_fmt = cfmt;
}

static int meson_csi_cap_s_fmt(struct file *file, void *fh,
			       struct v4l2_format *f)
{
	struct meson_csi_cap *cap = video_drvdata(file);

	if (vb2_is_busy(&cap->queue))
		return -EBUSY;

	meson_csi_cap_apply_fmt(cap, f);

	return 0;
}

/*
 * Once the graph is complete (and again after a receiver rebind, which
 * resets its formats), put the source chain in the capture node's format:
 * until then the sensor sits in its default mode (OV5647: 640x480 RAW10) and
 * the receiver in its own default (UYVY), while the node reports 640x480
 * RAW8, and a stream started without S_FMT received neither.
 */
static void meson_csi_cap_sync_fmt(struct meson_csi_cap *cap)
{
	struct v4l2_format f = {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
	};

	mutex_lock(&cap->lock);
	if (!vb2_is_busy(&cap->queue)) {
		f.fmt.pix = cap->fmt;
		meson_csi_cap_apply_fmt(cap, &f);
	}
	mutex_unlock(&cap->lock);
}

static int meson_csi_cap_enum_input(struct file *file, void *fh,
				    struct v4l2_input *i)
{
	if (i->index > 0)
		return -EINVAL;

	strscpy(i->name, "CSI-2", sizeof(i->name));
	i->type = V4L2_INPUT_TYPE_CAMERA;

	return 0;
}

static int meson_csi_cap_g_input(struct file *file, void *fh,
				 unsigned int *i)
{
	*i = 0;
	return 0;
}

static int meson_csi_cap_s_input(struct file *file, void *fh,
				 unsigned int i)
{
	return i ? -EINVAL : 0;
}

static const struct v4l2_ioctl_ops meson_csi_cap_ioctl_ops = {
	.vidioc_querycap		= meson_csi_cap_querycap,
	.vidioc_enum_fmt_vid_cap	= meson_csi_cap_enum_fmt,
	.vidioc_enum_framesizes		= meson_csi_cap_enum_framesizes,
	.vidioc_g_fmt_vid_cap		= meson_csi_cap_g_fmt,
	.vidioc_try_fmt_vid_cap		= meson_csi_cap_try_fmt,
	.vidioc_s_fmt_vid_cap		= meson_csi_cap_s_fmt,
	.vidioc_enum_input		= meson_csi_cap_enum_input,
	.vidioc_g_input			= meson_csi_cap_g_input,
	.vidioc_s_input			= meson_csi_cap_s_input,
	.vidioc_reqbufs			= vb2_ioctl_reqbufs,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_create_bufs		= vb2_ioctl_create_bufs,
	.vidioc_prepare_buf		= vb2_ioctl_prepare_buf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
	/* the node carries the sensor's controls (v4l2_dev.ctrl_handler) */
	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations meson_csi_cap_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= vb2_fop_release,
	.read		= vb2_fop_read,
	.poll		= vb2_fop_poll,
	.mmap		= vb2_fop_mmap,
	.unlocked_ioctl	= video_ioctl2,
};

/* -------------------------------------------------------------------
 * Async notifier: connects to meson-csi2 subdev
 * ------------------------------------------------------------------- */

/* Media link: CSI-2 source pad -> capture sink pad */
static int meson_csi_cap_link(struct meson_csi_cap *cap)
{
	return media_create_pad_link(&cap->csi2_sd->entity, 1,
				     &cap->vdev.entity, 0,
				     MEDIA_LNK_FL_ENABLED |
				     MEDIA_LNK_FL_IMMUTABLE);
}

static int meson_csi_cap_bound(struct v4l2_async_notifier *notifier,
			       struct v4l2_subdev *sd,
			       struct v4l2_async_connection *asc)
{
	struct meson_csi_cap *cap =
		container_of(notifier, struct meson_csi_cap, notifier);

	cap->csi2_sd = sd;

	dev_info(cap->dev, "Bound subdev %s\n", sd->name);

	/*
	 * A rebind of the receiver: its unbind removed the link with its
	 * entity, and complete() does not run the registration again.
	 */
	if (video_is_registered(&cap->vdev)) {
		int ret = meson_csi_cap_link(cap);

		if (ret)
			return ret;
		meson_csi_cap_sync_fmt(cap);
	}

	return 0;
}

static void meson_csi_cap_unbind(struct v4l2_async_notifier *notifier,
				 struct v4l2_subdev *sd,
				 struct v4l2_async_connection *asc)
{
	struct meson_csi_cap *cap =
		container_of(notifier, struct meson_csi_cap, notifier);

	if (cap->isp_link) {
		device_link_remove(cap->isp_consumer, cap->dev);
		cap->isp_link = NULL;
		cap->isp_consumer = NULL;
	}
	cap->csi2_sd = NULL;
}

static int meson_csi_cap_complete(struct v4l2_async_notifier *notifier)
{
	struct meson_csi_cap *cap =
		container_of(notifier, struct meson_csi_cap, notifier);
	int ret;

	/*
	 * Device nodes for the sensor and receiver, as a media-controller
	 * client (libcamera) needs; again after a rebind, which skips the
	 * subdevs that still have one.  start_streaming checks their formats.
	 */
	ret = v4l2_device_register_subdev_nodes(&cap->v4l2_dev);
	if (ret)
		dev_warn(cap->dev, "subdev nodes not registered: %d\n", ret);

	/* Guard against double registration (e.g., subdev rebind) */
	if (video_is_registered(&cap->vdev)) {
		dev_info(cap->dev, "Video device already registered\n");
		return 0;
	}

	ret = video_register_device(&cap->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(cap->dev, "Failed to register video device: %d\n", ret);
		return ret;
	}

	ret = meson_csi_cap_link(cap);
	if (ret) {
		dev_err(cap->dev, "Failed to create media link: %d\n", ret);
		video_unregister_device(&cap->vdev);
		return ret;
	}

	meson_csi_cap_sync_fmt(cap);

	dev_info(cap->dev, "Registered %s as /dev/video%d\n",
		 cap->vdev.name, cap->vdev.num);

	return 0;
}

static const struct v4l2_async_notifier_operations meson_csi_cap_nf_ops = {
	.bound		= meson_csi_cap_bound,
	.unbind		= meson_csi_cap_unbind,
	.complete	= meson_csi_cap_complete,
};

/* -------------------------------------------------------------------
 * G12B direct mode: the adapter as a subdev feeding the ISP
 * ------------------------------------------------------------------- */

enum {
	MESON_CSI_CAP_PAD_SINK,
	MESON_CSI_CAP_PAD_SOURCE,
};

/*
 * The sensor's Bayer code, the same on both pads: the adapter hands the ISP
 * the samples at the sensor's depth, and the ISP's input formatter is set to
 * that depth (as the vendor's sensor_update_bayer_bits() does).
 */
static const struct meson_csi_cap_dir_fmt {
	u32 code;
	u8 depth;
	u8 adap_fmt;	/* BSP enum am_adap_fmt */
} meson_csi_cap_dir_fmts[] = {
	{ MEDIA_BUS_FMT_SBGGR8_1X8,    8, 3 },
	{ MEDIA_BUS_FMT_SGBRG8_1X8,    8, 3 },
	{ MEDIA_BUS_FMT_SGRBG8_1X8,    8, 3 },
	{ MEDIA_BUS_FMT_SRGGB8_1X8,    8, 3 },
	{ MEDIA_BUS_FMT_SBGGR10_1X10, 10, 4 },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, 10, 4 },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, 10, 4 },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, 10, 4 },
	{ MEDIA_BUS_FMT_SBGGR12_1X12, 12, 5 },
	{ MEDIA_BUS_FMT_SGBRG12_1X12, 12, 5 },
	{ MEDIA_BUS_FMT_SGRBG12_1X12, 12, 5 },
	{ MEDIA_BUS_FMT_SRGGB12_1X12, 12, 5 },
};

static const struct meson_csi_cap_dir_fmt *meson_csi_cap_dir_find(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(meson_csi_cap_dir_fmts); i++)
		if (meson_csi_cap_dir_fmts[i].code == code)
			return &meson_csi_cap_dir_fmts[i];
	return NULL;
}

/* Everything but the frontend's channel enables (adap_ddr_on starts it) */
static void adap_dir_init(struct meson_csi_cap *cap,
			  const struct v4l2_mbus_framefmt *fmt,
			  const struct meson_csi_cap_dir_fmt *info)
{
	void __iomem *a = cap->adap_base;
	u32 w = fmt->width, h = fmt->height;

	/* reset pulse, then the clock on with reset released (BSP 7, 6, 6) */
	writel(0x7, a + ADAP_CLK_RESET);
	udelay(10);
	writel(0x6, a + ADAP_CLK_RESET);
	writel(0x6, a + ADAP_CLK_RESET);

	/* frontend: the window handed to the ISP, VC0 to the ISP path */
	writel((w - 1) << 16, a + ADAP_X_START_END_ISP);
	writel((h - 1) << 16, a + ADAP_Y_START_END_ISP);
	writel(ADAP_INT_CTRL_DDR, a + ADAP_INTERRUPT_CTRL_STAT);
	writel(ADAP_VC_MODE_DIR, a + ADAP_VC_MODE);
	writel(ADAP_GEN_CTRL0_DIR, a + ADAP_GEN_CTRL0);
	writel(adap_ctrl1 ? adap_ctrl1 : ADAP_GEN_CTRL1_BYTES_IN_ORDER,
	       a + ADAP_GEN_CTRL1);
	writel(0, a + ADAP_ERR_STAT0);

	/* align, pixel, reader, in the BSP's am_adap_start() order */
	writel(((h + ADAP_ALIG_VBLANK) << 16) | (w + ADAP_ALIG_HBLANK),
	       a + ADAP_ALIG_CNTL0);
	writel(w << 16, a + ADAP_ALIG_CNTL1);
	writel(h << 16, a + ADAP_ALIG_CNTL2);
	writel(ADAP_ALIG_CNTL6_DIR, a + ADAP_ALIG_CNTL6);
	writel(ADAP_ALIG_CNTL7_DIR, a + ADAP_ALIG_CNTL7);
	writel((ADAP_ALIG_CNTL8_DIR & ~ADAP_ALIG_CNTL8_VAL) |
	       FIELD_PREP(ADAP_ALIG_CNTL8_VAL, w + 35) | ADAP_ALIG_ENABLE,
	       a + ADAP_ALIG_CNTL8);

	writel(ADAP_PIXEL0_DIR | (info->adap_fmt << ADAP_PIXEL0_FMT_SHIFT) | w,
	       a + ADAP_PIXEL0_CNTL0);
	writel(ADAP_PIXEL1_DIR, a + ADAP_PIXEL0_CNTL1);

	writel((h << 16) | DIV_ROUND_UP(w * info->depth, 128), a + ADAP_DDR_RD0_CNTL1);
	writel(ADAP_RD0_CNTL0_DIR | ADAP_RD0_ENABLE, a + ADAP_DDR_RD0_CNTL0);
}

static void adap_dir_stop(struct meson_csi_cap *cap)
{
	void __iomem *a = cap->adap_base;

	writel(readl(a + ADAP_GEN_CTRL0) & ~ADAP_GEN_CTRL0_CH_EN, a + ADAP_GEN_CTRL0);
	writel(0x7, a + ADAP_CLK_RESET);
}

static struct meson_csi_cap *sd_to_cap(struct v4l2_subdev *sd)
{
	return container_of(sd, struct meson_csi_cap, sd);
}

static void meson_csi_cap_dir_set_source(struct v4l2_subdev_state *state,
					 const struct v4l2_mbus_framefmt *sink,
					 const struct meson_csi_cap_dir_fmt *info)
{
	*v4l2_subdev_state_get_format(state, MESON_CSI_CAP_PAD_SOURCE) = *sink;
}

static int meson_csi_cap_dir_init_state(struct v4l2_subdev *sd,
					struct v4l2_subdev_state *state)
{
	const struct meson_csi_cap_dir_fmt *info = &meson_csi_cap_dir_fmts[0];
	struct v4l2_mbus_framefmt *sink;

	sink = v4l2_subdev_state_get_format(state, MESON_CSI_CAP_PAD_SINK);
	sink->code = info->code;
	sink->width = 640;
	sink->height = 480;
	sink->field = V4L2_FIELD_NONE;
	sink->colorspace = V4L2_COLORSPACE_RAW;
	sink->xfer_func = V4L2_XFER_FUNC_NONE;
	sink->ycbcr_enc = V4L2_YCBCR_ENC_601;
	sink->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	meson_csi_cap_dir_set_source(state, sink, info);

	return 0;
}

static int meson_csi_cap_dir_enum_mbus_code(struct v4l2_subdev *sd,
					    struct v4l2_subdev_state *state,
					    struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad == MESON_CSI_CAP_PAD_SOURCE) {
		if (code->index)
			return -EINVAL;
		code->code = v4l2_subdev_state_get_format(state,
				MESON_CSI_CAP_PAD_SOURCE)->code;
		return 0;
	}
	if (code->index >= ARRAY_SIZE(meson_csi_cap_dir_fmts))
		return -EINVAL;
	code->code = meson_csi_cap_dir_fmts[code->index].code;
	return 0;
}

static int meson_csi_cap_dir_set_fmt(struct v4l2_subdev *sd,
				     const struct v4l2_subdev_client_info *ci,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_format *format)
{
	const struct meson_csi_cap_dir_fmt *info;
	struct v4l2_mbus_framefmt *sink;

	/* The source follows the sink */
	if (format->pad == MESON_CSI_CAP_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, format);

	info = meson_csi_cap_dir_find(format->format.code);
	if (!info)
		info = &meson_csi_cap_dir_fmts[0];

	sink = v4l2_subdev_state_get_format(state, MESON_CSI_CAP_PAD_SINK);
	sink->code = info->code;
	sink->width = clamp_t(u32, ALIGN(format->format.width, 2), 64, 4096);
	sink->height = clamp_t(u32, ALIGN(format->format.height, 2), 64, 4096);
	sink->field = V4L2_FIELD_NONE;
	sink->colorspace = format->format.colorspace;
	sink->xfer_func = format->format.xfer_func;
	sink->ycbcr_enc = format->format.ycbcr_enc;
	sink->quantization = format->format.quantization;
	format->format = *sink;

	meson_csi_cap_dir_set_source(state, sink, info);

	return 0;
}

/*
 * The ISP's register window only answers while this front end is clocked. With
 * this device runtime-suspended -- clk_gate, clk_adapt and clk_isp off, the
 * three clocks its runtime_resume owns -- every ISP register, REVISION
 * included, reads back the same value and the power-on safe stop times out at
 * -110, so a stream started after the first teardown comes up dead.
 *  The DT graph
 * already states which way the data runs (this node's port 1 -> isp@ff140000
 * port 0); say the same thing about power. Making the ISP a runtime-PM consumer
 * of this device puts the supplier's clocks up before the ISP's
 * ->runtime_resume() runs, so __mali_c55_power_on() sees a clocked block, and
 * keeps this device from gating those clocks while the ISP is up -- and still
 * lets both fall to runtime-suspend when the pipeline goes idle, which is what
 * lets PWRC_G12A_ISP_ID drop between streams, the point of F54.
 *
 * The consumer is the ISP's own device, taken from the graph edge, because the
 * subdev this notifier binds is the CSI-2 receiver upstream (sd->dev would be
 * ff654000.csi, a device that needs nothing of ours at resume). Called from the
 * bound callback and again from the first enable_streams: the camera is a
 * plug-in LWT overlay, so whichever of the two runs after the overlay has
 * populated isp@ff140000 is the one that finds the device.
 */
static void meson_csi_cap_link_isp(struct meson_csi_cap *cap)
{
	struct device_node *ep, *remote;
	struct platform_device *isp_pdev;
	bool active;

	if (cap->isp_link)
		return;

	ep = of_graph_get_endpoint_by_regs(cap->dev->of_node, 1, -1);
	if (!ep)
		return;
	remote = of_graph_get_remote_port_parent(ep);
	of_node_put(ep);
	if (!remote)
		return;
	/* The link takes its own reference on both devices, so this one is ours to drop */
	isp_pdev = of_find_device_by_node(remote);
	of_node_put(remote);
	if (!isp_pdev)
		return;

	/*
	 * The ISP is still up for its autosuspend delay after its probe, which
	 * is when this usually runs. A new link counts only from the consumer's
	 * next resume, so tell it about this one: a stream begun within the
	 * delay would otherwise run, and so would every one that follows without
	 * a longer pause, with nothing holding this device up between streams.
	 */
	active = pm_runtime_get_if_active(&isp_pdev->dev) > 0;
	cap->isp_link = device_link_add(&isp_pdev->dev, cap->dev,
					DL_FLAG_PM_RUNTIME |
					DL_FLAG_STATELESS |
					(active ? DL_FLAG_RPM_ACTIVE : 0));
	if (active)
		pm_runtime_put_autosuspend(&isp_pdev->dev);
	cap->isp_consumer = cap->isp_link ? &isp_pdev->dev : NULL;
	put_device(&isp_pdev->dev);
	dev_info(cap->dev, "ISP runtime-PM supplier link: %s\n",
		 cap->isp_link ? "added" : "FAILED");
}

static int meson_csi_cap_dir_enable_streams(struct v4l2_subdev *sd,
					    struct v4l2_subdev_state *state,
					    u32 pad, u64 streams_mask)
{
	struct meson_csi_cap *cap = sd_to_cap(sd);
	const struct meson_csi_cap_dir_fmt *info;
	const struct v4l2_mbus_framefmt *fmt;
	int ret;

	if (!cap->csi2_sd)
		return -ENODEV;

	/*
	 * The bridge's only runtime-PM reference, held for the duration of the
	 * stream: see the note in the probe path. Everything below this line touches
	 * adapter registers, so the block has to be powered first.
	 */
	ret = pm_runtime_resume_and_get(cap->dev);
	if (ret) {
		dev_err(cap->dev, "Failed to resume the bridge: %d\n", ret);
		return ret;
	}

	/* The ISP may have bound only now, with the overlay's devices populated. */
	meson_csi_cap_link_isp(cap);

	fmt = v4l2_subdev_state_get_format(state, MESON_CSI_CAP_PAD_SINK);
	info = meson_csi_cap_dir_find(fmt->code);
	if (!info) {
		ret = -EINVAL;
		goto err_pm;
	}

	adap_dir_init(cap, fmt, info);

	ret = v4l2_subdev_call(cap->csi2_sd, video, s_stream, 1);
	if (ret) {
		dev_err(cap->dev, "Failed to start CSI-2 stream: %d\n", ret);
		adap_dir_stop(cap);
		goto err_pm;
	}
	adap_ddr_on(cap);

	dev_info(cap->dev, "adapter to ISP on: %ux%u code 0x%04x GEN_CTRL0=0x%08x\n",
		 fmt->width, fmt->height, fmt->code,
		 readl(cap->adap_base + ADAP_GEN_CTRL0));

	return 0;

err_pm:
	pm_runtime_put(cap->dev);

	return ret;
}

static int meson_csi_cap_dir_disable_streams(struct v4l2_subdev *sd,
					     struct v4l2_subdev_state *state,
					     u32 pad, u64 streams_mask)
{
	struct meson_csi_cap *cap = sd_to_cap(sd);

	if (cap->csi2_sd)
		v4l2_subdev_call(cap->csi2_sd, video, s_stream, 0);
	adap_dir_stop(cap);

	/* The stream is down: let the ISP's power domain fall with it. */
	pm_runtime_put(cap->dev);

	return 0;
}

static const struct v4l2_subdev_pad_ops meson_csi_cap_dir_pad_ops = {
	.enum_mbus_code		= meson_csi_cap_dir_enum_mbus_code,
	.get_fmt		= v4l2_subdev_get_fmt,
	.set_fmt		= meson_csi_cap_dir_set_fmt,
	.link_validate		= v4l2_subdev_link_validate_default,
	.enable_streams		= meson_csi_cap_dir_enable_streams,
	.disable_streams	= meson_csi_cap_dir_disable_streams,
};

static const struct v4l2_subdev_ops meson_csi_cap_dir_ops = {
	.pad	= &meson_csi_cap_dir_pad_ops,
};

static const struct v4l2_subdev_internal_ops meson_csi_cap_dir_internal_ops = {
	.init_state	= meson_csi_cap_dir_init_state,
};

static const struct media_entity_operations meson_csi_cap_dir_entity_ops = {
	.link_validate	= v4l2_subdev_link_validate,
};

static int meson_csi_cap_dir_bound(struct v4l2_async_notifier *notifier,
				   struct v4l2_subdev *sd,
				   struct v4l2_async_connection *asc)
{
	struct meson_csi_cap *cap =
		container_of(notifier, struct meson_csi_cap, notifier);

	cap->csi2_sd = sd;
	dev_info(cap->dev, "Bound subdev %s (direct to the ISP)\n", sd->name);

	meson_csi_cap_link_isp(cap);

	/* meson-csi2's source is pad 1 */
	return media_create_pad_link(&sd->entity, 1, &cap->sd.entity,
				     MESON_CSI_CAP_PAD_SINK,
				     MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
}

static const struct v4l2_async_notifier_operations meson_csi_cap_dir_nf_ops = {
	.bound		= meson_csi_cap_dir_bound,
	.unbind		= meson_csi_cap_unbind,
};

/* Port 1 linked to an ISP node that is enabled: feed it directly */
static bool meson_csi_cap_isp_linked(struct device *dev)
{
	struct device_node *ep, *remote;
	bool linked;

	ep = of_graph_get_endpoint_by_regs(dev->of_node, 1, -1);
	if (!ep)
		return false;
	remote = of_graph_get_remote_port_parent(ep);
	of_node_put(ep);
	linked = remote && of_device_is_available(remote);
	of_node_put(remote);

	return linked;
}

static int meson_csi_cap_dir_register(struct meson_csi_cap *cap)
{
	struct v4l2_subdev *sd = &cap->sd;
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	int ret;

	v4l2_subdev_init(sd, &meson_csi_cap_dir_ops);
	sd->internal_ops = &meson_csi_cap_dir_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->dev = cap->dev;
	sd->fwnode = dev_fwnode(cap->dev);
	sd->owner = THIS_MODULE;
	strscpy(sd->name, "meson-csi-adapter", sizeof(sd->name));
	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &meson_csi_cap_dir_entity_ops;

	cap->sd_pads[MESON_CSI_CAP_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	cap->sd_pads[MESON_CSI_CAP_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, 2, cap->sd_pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto err_entity;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(cap->dev), 0, 0, 0);
	if (!ep) {
		ret = -ENODEV;
		goto err_subdev;
	}
	v4l2_async_subdev_nf_init(&cap->notifier, sd);
	asc = v4l2_async_nf_add_fwnode_remote(&cap->notifier, ep,
					      struct v4l2_async_connection);
	fwnode_handle_put(ep);
	if (IS_ERR(asc)) {
		ret = PTR_ERR(asc);
		goto err_nf;
	}
	cap->notifier.ops = &meson_csi_cap_dir_nf_ops;

	ret = v4l2_async_nf_register(&cap->notifier);
	if (ret)
		goto err_nf;

	ret = v4l2_async_register_subdev(sd);
	if (ret)
		goto err_nf_unreg;

	dev_info(cap->dev, "Probed CSI capture bridge (adapter direct to the ISP)\n");
	return 0;

err_nf_unreg:
	v4l2_async_nf_unregister(&cap->notifier);
err_nf:
	v4l2_async_nf_cleanup(&cap->notifier);
err_subdev:
	v4l2_subdev_cleanup(sd);
err_entity:
	media_entity_cleanup(&sd->entity);
	return ret;
}

/* -------------------------------------------------------------------
 * Platform driver
 * ------------------------------------------------------------------- */

static int meson_csi_cap_parse_dt(struct meson_csi_cap *cap)
{
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(cap->dev), 0, 0, 0);
	if (!ep)
		return -ENODEV;

	v4l2_async_nf_init(&cap->notifier, &cap->v4l2_dev);

	asc = v4l2_async_nf_add_fwnode_remote(&cap->notifier, ep,
					      struct v4l2_async_connection);
	fwnode_handle_put(ep);
	if (IS_ERR(asc)) {
		v4l2_async_nf_cleanup(&cap->notifier);
		return PTR_ERR(asc);
	}

	cap->notifier.ops = &meson_csi_cap_nf_ops;

	return v4l2_async_nf_register(&cap->notifier);
}

/*
 * The last reference to the V4L2 device, dropped by remove() or by the last
 * close() after it: an fd still open across an unbind reaches cap's queue,
 * video device and controls when it is closed, so they live until here.
 */
static void meson_csi_cap_release(struct v4l2_device *v4l2_dev)
{
	struct meson_csi_cap *cap =
		container_of(v4l2_dev, struct meson_csi_cap, v4l2_dev);

	v4l2_ctrl_handler_free(&cap->ctrls);
	media_device_cleanup(&cap->media_dev);
	mutex_destroy(&cap->lock);
	kfree(cap);
}

static int meson_csi_cap_init(struct platform_device *pdev,
			      struct meson_csi_cap *cap)
{
	struct resource *res;
	unsigned int i;
	int ret;

	cap->dev = &pdev->dev;
	cap->data = device_get_match_data(&pdev->dev);
	platform_set_drvdata(pdev, cap);
	mutex_init(&cap->lock);
	spin_lock_init(&cap->qlock);
	INIT_LIST_HEAD(&cap->buf_list);
	INIT_DELAYED_WORK(&cap->frame_work, meson_csi_cap_frame_work);

	/* Adapter clocks (optional) */
	cap->clk_gate = devm_clk_get_optional(&pdev->dev, "gate");
	if (IS_ERR(cap->clk_gate))
		return dev_err_probe(&pdev->dev, PTR_ERR(cap->clk_gate),
				     "Failed to get gate clock\n");

	cap->clk_isp = devm_clk_get_optional(&pdev->dev, "isp");
	if (IS_ERR(cap->clk_isp))
		return dev_err_probe(&pdev->dev, PTR_ERR(cap->clk_isp),
				     "Failed to get isp clock\n");

	cap->clk_adapt = devm_clk_get_optional(&pdev->dev, "adapt");
	if (IS_ERR(cap->clk_adapt))
		return dev_err_probe(&pdev->dev, PTR_ERR(cap->clk_adapt),
				     "Failed to get adapt clock\n");

	/*
	 * VIU-B (VPU CLKB) must run before vdin_secure_cfg(): TF-A writes the
	 * unlock's VIU-B words only with both its gates on (answer bit 23), and
	 * without them VDIN writes zeros, its built-in pattern included.  The
	 * vendor's DI driver keeps it on at vpu / 1 / 1, the reset dividers.
	 */
	cap->clk_viub = devm_clk_get_optional_enabled(&pdev->dev, "viu-b");
	if (IS_ERR(cap->clk_viub))
		return dev_err_probe(&pdev->dev, PTR_ERR(cap->clk_viub),
				     "Failed to get VIU-B clock\n");

	/* G12B: the adapter runs on cts_mipi_isp_clk at the BSP's 666 MHz */
	if (cap->data->ddr && cap->clk_isp) {
		ret = clk_set_rate(cap->clk_isp, ADAP_ISP_CLK_RATE);
		if (ret)
			dev_warn(&pdev->dev, "isp clock rate: %d\n", ret);
	}

	/* Enable clocks before accessing registers */
	/*
	 * Is port 1 wired to an enabled ISP? Then this bridge is the ISP's input
	 * feeder and nothing else: it registers as a subdev with no video node (see
	 * below), so every register touch it makes is inside a stream.
	 */
	cap->direct = cap->data->ddr && meson_csi_cap_isp_linked(&pdev->dev);

	if (cap->direct) {
		/*
		 * The adapter front end and the ISP are two devices in ONE power
		 * domain: PWRC_G12A_ISP_ID is named by this node and by isp@ff140000
		 * (meson-g12b.dtsi), and both ask for the same cts_mipi_isp_clk. genpd
		 * drops a domain only when every device attached to it is
		 * runtime-suspended, so a bridge that is never suspended holds the ISP
		 * powered between camera streams -- and the ISP's input-port FSM then
		 * keeps whatever state a failed start left it in, which is the mali-c55
		 * F54 wedge surviving every stream-off until the board is rebooted
		 * (the
		 * domain reads "on" at boot with the ISP device suspended and nothing
		 * streaming, and an ISP-side runtime cycle returns 0/0 without ever
		 * dropping it). Put the bridge under runtime PM and take its one
		 * reference for the duration of a stream, so an idle pipeline lets the
		 * domain fall and the next stream-on brings the block up cold.
		 *
		 * Only the direct case. The VDIN/DDR capture path touches these
		 * registers outside any stream -- its vb2 callbacks, the frame
		 * workqueue, the BIST and diag module parameters -- so it keeps today's
		 * permanently-enabled clocks and today's permanently-up domain.
		 */
		ret = devm_pm_runtime_enable(&pdev->dev);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "Failed to enable runtime PM\n");
		pm_runtime_set_suspended(&pdev->dev);
	} else if (cap->clk_isp) {
		ret = clk_prepare_enable(cap->clk_isp);
		if (ret) {
			dev_err(&pdev->dev, "Failed to enable isp clock: %d\n", ret);
			return ret;
		}
	}

	if (!cap->direct && cap->clk_gate) {
		ret = clk_prepare_enable(cap->clk_gate);
		if (ret) {
			dev_err(&pdev->dev, "Failed to enable gate clock: %d\n", ret);
			goto err_clk_isp;
		}
	}

	if (!cap->direct && cap->clk_adapt) {
		/* The vendor runs the adapter at 666666667 Hz (fclk_div3) */
		ret = clk_set_rate(cap->clk_adapt, 666666667);
		if (ret) {
			dev_err(&pdev->dev, "Failed to set adapt clock rate: %d\n", ret);
			goto err_clk_gate;
		}
		ret = clk_prepare_enable(cap->clk_adapt);
		if (ret) {
			dev_err(&pdev->dev, "Failed to enable adapt clock: %d\n", ret);
			goto err_clk_gate;
		}
		dev_info(&pdev->dev, "adapter clock %lu Hz\n", clk_get_rate(cap->clk_adapt));
	}

	/*
	 * SM1's CSI power domain (PWRC_SM1_CSI_ID) comes from the power
	 * controller, powered on before probe, when the DT names it.  A DT
	 * from before that (a shipped U-Boot's) does not: power it here, as
	 * the vendor's SM1_EE_PD(6, 6) does.
	 *
	 * AO_RTI_GEN_PWR_SLEEP0 (0xFF8000E8): bit 6 = CSI power sleep
	 * AO_RTI_GEN_PWR_ISO0   (0xFF8000EC): bit 6 = CSI isolation
	 * HHI_MEM_PD_REG0       (0xFF63C100): bits [7:6] = CSI memory PD
	 *
	 * Sequence: clear sleep → clear mem PD → clear isolation
	 *
	 * SM1 only: G12B's adapter is in the ISP domain, which its node names
	 * (PWRC_G12A_ISP_ID, the BSP's isp_power_on() bits 18-19 and
	 * HHI_ISP_MEM_PD_REG0/1).
	 */
	if (!cap->data->ddr && pdev->dev.pm_domain) {
		dev_info(&pdev->dev, "CSI power domain from the power controller\n");
	} else if (!cap->data->ddr) {
		void __iomem *ao_base = ioremap(0xFF800000, 0x100);
		void __iomem *hhi_base = ioremap(0xFF63C000, 0x400);

		if (ao_base && hhi_base) {
			u32 val;

			/* Power on: clear sleep bit */
			val = readl(ao_base + 0xE8);
			val &= ~BIT(6);
			writel(val, ao_base + 0xE8);

			/* Clear memory power-down */
			val = readl(hhi_base + 0x100);
			val &= ~(BIT(7) | BIT(6));
			writel(val, hhi_base + 0x100);

			/* Remove isolation */
			val = readl(ao_base + 0xEC);
			val &= ~BIT(6);
			writel(val, ao_base + 0xEC);

			dev_info(&pdev->dev,
				 "CSI power domain enabled (SLEEP0=0x%08x MEM_PD0=0x%08x ISO0=0x%08x)\n",
				 readl(ao_base + 0xE8),
				 readl(hhi_base + 0x100),
				 readl(ao_base + 0xEC));
		}

		if (ao_base)
			iounmap(ao_base);
		if (hhi_base)
			iounmap(hhi_base);
	}

	/* CSI Adapter registers */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res) {
		cap->adap_base = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(cap->adap_base)) {
			dev_warn(&pdev->dev,
				 "Adapter registers not available\n");
			cap->adap_base = NULL;
		}
	}

	/* G12B: the adapter is the writer; its write-done is the frame boundary */
	if (cap->data->ddr) {
		if (!cap->adap_base) {
			ret = -ENODEV;
			goto err_clk_adapt;
		}
		cap->adap_irq = platform_get_irq(pdev, 0);
		if (cap->adap_irq < 0) {
			ret = cap->adap_irq;
			goto err_clk_adapt;
		}
		ret = devm_request_irq(&pdev->dev, cap->adap_irq,
				       meson_csi_cap_adap_isr, IRQF_NO_AUTOEN,
				       dev_name(&pdev->dev), cap);
		if (ret)
			goto err_clk_adapt;

		/* Port 1 to an enabled ISP: a subdev in its graph, no video node */
		if (meson_csi_cap_isp_linked(&pdev->dev)) {
			cap->direct = true;
			platform_set_drvdata(pdev, cap);
			ret = meson_csi_cap_dir_register(cap);
			if (ret)
				goto err_clk_adapt;
			return 0;
		}
		goto media;
	}

	/*
	 * VDIN0 registers (VPU register space).
	 * Map directly since VDIN is shared VPU infrastructure,
	 * not described in our device tree node.
	 */
	cap->vdin_base = ioremap(VDIN1_PHYS_BASE, VDIN_MAP_SIZE);
	if (!cap->vdin_base) {
		dev_err(&pdev->dev, "Failed to map VDIN1 registers\n");
		ret = -ENOMEM;
		goto err_clk_adapt;
	}

	/*
	 * VDIN1 v-sync (vendor mesonsm1.dtsi vdin1: GIC SPI 85, edge): the
	 * frame boundary.  Optional; without it the line count is polled.
	 */
	cap->vsync_irq = platform_get_irq_optional(pdev, 0);
	if (cap->vsync_irq > 0) {
		ret = devm_request_irq(&pdev->dev, cap->vsync_irq,
				       meson_csi_cap_vsync_isr, IRQF_NO_AUTOEN,
				       dev_name(&pdev->dev), cap);
		if (ret) {
			dev_warn(&pdev->dev, "v-sync irq %d: %d, polling instead\n",
				 cap->vsync_irq, ret);
			cap->vsync_irq = 0;
		}
	}
	dev_info(&pdev->dev, "frame boundary: %s (irq %d)\n",
		 cap->vsync_irq > 0 ? "VDIN1 v-sync" : "line-count poll", cap->vsync_irq);

	/* VDIN_MISC_CTRL — controls MIF enable for VDIN0 */
	cap->vdin_misc = ioremap(VPU_VDIN_MISC_PHYS, 4);
	if (!cap->vdin_misc) {
		dev_err(&pdev->dev, "Failed to map VDIN_MISC_CTRL\n");
		ret = -ENOMEM;
		goto err_vdin_base;
	}

	/* VPU_MISC_CTRL — CSI2 input routing through VPU fabric */
	cap->vpu_misc = ioremap(VPU_MISC_CTRL_PHYS, 4);
	if (!cap->vpu_misc) {
		dev_err(&pdev->dev, "Failed to map VPU_MISC_CTRL\n");
		ret = -ENOMEM;
		goto err_vdin_misc;
	}

	/* Only the built-in pattern (bist=1) uses these two; a failed map just disables it. */
	cap->vpu_hdn = ioremap(VPU_VIU2VDIN_HDN_PHYS, 4);
	cap->vpu_if_mux = ioremap(VPU_VIU_VDIN_IF_MUX_CTRL_PHYS, 4);

	dev_info(&pdev->dev, "VDIN1 mapped, VDIN_MISC_CTRL=0x%08x VPU_MISC_CTRL=0x%08x\n",
		 readl(cap->vdin_misc), readl(cap->vpu_misc));

	/* Canvas for VDIN buffer addressing */
	cap->canvas = meson_canvas_get(&pdev->dev);
	if (IS_ERR(cap->canvas)) {
		ret = dev_err_probe(&pdev->dev, PTR_ERR(cap->canvas),
				    "Failed to get canvas\n");
		goto err_vdin_misc;
	}

	for (i = 0; i < MESON_CSI_CAP_BUF_MAX; i++) {
		ret = meson_canvas_alloc(cap->canvas, &cap->canvas_buf[i]);
		if (ret) {
			dev_err(&pdev->dev, "Failed to alloc canvas %u: %d\n", i, ret);
			while (i--)
				meson_canvas_free(cap->canvas, cap->canvas_buf[i]);
			goto err_vdin_misc;
		}
	}
	cap->canvas_id = cap->canvas_buf[0];

	ret = meson_canvas_alloc(cap->canvas, &cap->canvas_chroma);
	if (ret) {
		dev_err(&pdev->dev, "Failed to alloc chroma canvas: %d\n", ret);
		for (i = 0; i < MESON_CSI_CAP_BUF_MAX; i++)
			meson_canvas_free(cap->canvas, cap->canvas_buf[i]);
		goto err_vdin_misc;
	}

	dev_info(&pdev->dev, "Allocated canvas IDs %u..%u, chroma %u\n", cap->canvas_buf[0],
		 cap->canvas_buf[MESON_CSI_CAP_BUF_MAX - 1], cap->canvas_chroma);

media:
	/* Media device */
	strscpy(cap->media_dev.model, "Meson CSI Capture",
		sizeof(cap->media_dev.model));
	cap->media_dev.dev = &pdev->dev;
	media_device_init(&cap->media_dev);

	/* V4L2 device; subdevs registering with it add their controls to ctrls */
	ret = v4l2_ctrl_handler_init(&cap->ctrls, 16);
	if (ret)
		goto err_vdin;
	cap->v4l2_dev.ctrl_handler = &cap->ctrls;
	cap->v4l2_dev.mdev = &cap->media_dev;
	cap->v4l2_dev.release = meson_csi_cap_release;
	ret = v4l2_device_register(&pdev->dev, &cap->v4l2_dev);
	if (ret)
		goto err_ctrls;

	/* VB2 queue */
	cap->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	cap->queue.io_modes = VB2_MMAP | VB2_DMABUF;
	cap->queue.drv_priv = cap;
	cap->queue.ops = &meson_csi_cap_vb2_ops;
	cap->queue.mem_ops = &vb2_dma_contig_memops;
	cap->queue.buf_struct_size = sizeof(struct meson_csi_cap_buffer);
	cap->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	cap->queue.min_queued_buffers = MESON_CSI_CAP_BUF_MIN;
	cap->queue.lock = &cap->lock;
	cap->queue.dev = &pdev->dev;

	ret = vb2_queue_init(&cap->queue);
	if (ret)
		goto err_v4l2;

	/* Default format: 640x480 Bayer through VDIN (YUV422 output) */
	cap->cap_fmt = &cap_formats[0];
	cap->fmt.width = 640;
	cap->fmt.height = 480;
	cap->fmt.pixelformat = cap->cap_fmt->fourcc;
	cap->fmt.field = V4L2_FIELD_NONE;
	cap->fmt.bytesperline = cap_bytesperline(&cap->fmt, cap->cap_fmt);
	cap->fmt.sizeimage = cap->fmt.bytesperline * cap->fmt.height;
	cap->fmt.colorspace = V4L2_COLORSPACE_RAW;

	/* Video device */
	cap->vdev.fops = &meson_csi_cap_fops;
	cap->vdev.ioctl_ops = &meson_csi_cap_ioctl_ops;
	cap->vdev.release = video_device_release_empty;
	cap->vdev.v4l2_dev = &cap->v4l2_dev;
	cap->vdev.queue = &cap->queue;
	cap->vdev.lock = &cap->lock;
	cap->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
				V4L2_CAP_IO_MC;
	strscpy(cap->vdev.name, MESON_CSI_CAP_NAME, sizeof(cap->vdev.name));
	video_set_drvdata(&cap->vdev, cap);

	/* Media entity for video device */
	cap->pad.flags = MEDIA_PAD_FL_SINK;
	cap->vdev.entity.function = MEDIA_ENT_F_IO_V4L;
	ret = media_entity_pads_init(&cap->vdev.entity, 1, &cap->pad);
	if (ret)
		goto err_v4l2;

	/* Parse DT and register async notifier */
	ret = meson_csi_cap_parse_dt(cap);
	if (ret) {
		dev_err(&pdev->dev, "Failed to parse DT: %d\n", ret);
		goto err_entity;
	}

	ret = media_device_register(&cap->media_dev);
	if (ret)
		goto err_nf;

	dev_info(&pdev->dev, "Probed CSI capture bridge (%s)\n",
		 cap->data->ddr ? "adapter DDR write" : "VDIN DMA");

	return 0;

err_nf:
	/* complete() may have run inside the notifier registration */
	video_unregister_device(&cap->vdev);
	v4l2_async_nf_unregister(&cap->notifier);
	v4l2_async_nf_cleanup(&cap->notifier);
err_entity:
	media_entity_cleanup(&cap->vdev.entity);
err_v4l2:
	v4l2_device_unregister(&cap->v4l2_dev);
err_ctrls:
	v4l2_ctrl_handler_free(&cap->ctrls);
err_vdin:
	media_device_cleanup(&cap->media_dev);
	if (cap->canvas) {	/* none on the DDR path */
		for (i = 0; i < MESON_CSI_CAP_BUF_MAX; i++)
			meson_canvas_free(cap->canvas, cap->canvas_buf[i]);
		meson_canvas_free(cap->canvas, cap->canvas_chroma);
	}
err_vdin_misc:
	if (cap->vpu_if_mux)
		iounmap(cap->vpu_if_mux);
	if (cap->vpu_hdn)
		iounmap(cap->vpu_hdn);
	if (cap->vpu_misc)
		iounmap(cap->vpu_misc);
	if (cap->vdin_misc)
		iounmap(cap->vdin_misc);
err_vdin_base:
	if (cap->vdin_base)
		iounmap(cap->vdin_base);
err_clk_adapt:
	/*
	 * Guarded like the enables above (and for the same reason): the direct mode
	 * took no reference on these three in probe, and its registration failure
	 * reaches here having enabled nothing, so dropping them here is a refcount
	 * underflow, not a teardown.
	 */
	if (!cap->direct)
		clk_disable_unprepare(cap->clk_adapt);
err_clk_gate:
	if (!cap->direct)
		clk_disable_unprepare(cap->clk_gate);
err_clk_isp:
	if (!cap->direct)
		clk_disable_unprepare(cap->clk_isp);
	return ret;
}

static int meson_csi_cap_probe(struct platform_device *pdev)
{
	struct meson_csi_cap *cap;
	int ret;

	/* not devm: it lives until meson_csi_cap_release(), see there */
	cap = kzalloc(sizeof(*cap), GFP_KERNEL);
	if (!cap)
		return -ENOMEM;

	ret = meson_csi_cap_init(pdev, cap);
	if (ret)
		kfree(cap);
	return ret;
}

static void meson_csi_cap_remove(struct platform_device *pdev)
{
	struct meson_csi_cap *cap = platform_get_drvdata(pdev);
	unsigned int i;

	if (cap->direct) {
		v4l2_async_unregister_subdev(&cap->sd);
		v4l2_async_nf_unregister(&cap->notifier);
		v4l2_async_nf_cleanup(&cap->notifier);
		v4l2_subdev_cleanup(&cap->sd);
		media_entity_cleanup(&cap->sd.entity);
		/*
		 * No clock teardown here, which is the whole of the fix. In this mode
		 * probe enabled none of the three (see the direct branch of
		 * meson_csi_cap_init), so meson_csi_cap_runtime_resume() is their only
		 * taker and meson_csi_cap_runtime_suspend() their only dropper. And the
		 * driver core has already run that dropper before calling us:
		 * __device_release_driver() resumes the device and then puts it back to
		 * suspended (its pm_runtime_get_sync() and pm_runtime_put_sync()) ahead
		 * of device_remove(), so all three references are already gone at this
		 * point. Dropping them again underflowed the counts and the clk core
		 * said so on every unload -- "g12b_mipi_isp_gate already disabled",
		 * "... already unprepared", "mipi_isp already disabled", "... already
		 * unprepared" (four lines,
		 * gate and isp only, because g12b's csi-capture node names no "adapt"
		 * clock and clk_disable_unprepare(NULL) is a no-op). Nothing else is
		 * needed for release: the clocks are devm_get, so their last clk_put is
		 * devres_release_all(), which runs after this function.
		 */
		return;
	}

	cancel_delayed_work_sync(&cap->frame_work);
	/*
	 * Stops a running stream and frees the buffers under the queue lock, so
	 * no fd still open can reach the hardware freed below.
	 */
	vb2_video_unregister_device(&cap->vdev);
	v4l2_async_nf_unregister(&cap->notifier);
	v4l2_async_nf_cleanup(&cap->notifier);
	media_entity_cleanup(&cap->vdev.entity);
	media_device_unregister(&cap->media_dev);
	v4l2_device_unregister(&cap->v4l2_dev);
	if (cap->canvas) {	/* none on the DDR path */
		for (i = 0; i < MESON_CSI_CAP_BUF_MAX; i++)
			meson_canvas_free(cap->canvas, cap->canvas_buf[i]);
		meson_canvas_free(cap->canvas, cap->canvas_chroma);
	}
	if (cap->vpu_if_mux)
		iounmap(cap->vpu_if_mux);
	if (cap->vpu_hdn)
		iounmap(cap->vpu_hdn);
	if (cap->vpu_misc)
		iounmap(cap->vpu_misc);
	if (cap->vdin_misc)
		iounmap(cap->vdin_misc);
	if (cap->vdin_base)
		iounmap(cap->vdin_base);
	clk_disable_unprepare(cap->clk_adapt);
	clk_disable_unprepare(cap->clk_gate);
	clk_disable_unprepare(cap->clk_isp);
	v4l2_device_put(&cap->v4l2_dev);	/* frees cap after the last close */
}

static const struct meson_csi_cap_data meson_csi_cap_g12a_data = {
	.ddr = false,
};

static const struct meson_csi_cap_data meson_csi_cap_g12b_data = {
	.ddr = true,
};

static const struct of_device_id meson_csi_cap_of_table[] = {
	{ .compatible = "amlogic,g12a-csi-capture", .data = &meson_csi_cap_g12a_data },
	{ .compatible = "amlogic,g12b-csi-capture", .data = &meson_csi_cap_g12b_data },
	{ },
};
MODULE_DEVICE_TABLE(of, meson_csi_cap_of_table);

static int meson_csi_cap_runtime_suspend(struct device *dev)
{
	struct meson_csi_cap *cap = dev_get_drvdata(dev);

	clk_disable_unprepare(cap->clk_adapt);
	clk_disable_unprepare(cap->clk_gate);
	clk_disable_unprepare(cap->clk_isp);

	return 0;
}

static int meson_csi_cap_runtime_resume(struct device *dev)
{
	struct meson_csi_cap *cap = dev_get_drvdata(dev);
	int ret;

	if (cap->clk_isp) {
		ret = clk_prepare_enable(cap->clk_isp);
		if (ret) {
			dev_err(dev, "Failed to enable isp clock: %d\n", ret);
			return ret;
		}
	}

	if (cap->clk_gate) {
		ret = clk_prepare_enable(cap->clk_gate);
		if (ret) {
			dev_err(dev, "Failed to enable gate clock: %d\n", ret);
			goto dis_isp;
		}
	}

	if (cap->clk_adapt) {
		ret = clk_prepare_enable(cap->clk_adapt);
		if (ret) {
			dev_err(dev, "Failed to enable adapt clock: %d\n", ret);
			goto dis_gate;
		}
	}

	/*
	 * The clocks are up; let them settle before anything touches the block.
	 *
	 * Under runtime PM the bridge starts from gated clocks, so the first thing
	 * the block ever sees after a power-down is meson_csi_cap_dir_enable_streams()
	 * -> adap_dir_init() writing ADAP_CLK_RESET 0x7 and, 10 us later, 0x6 -- a
	 * reset pulse issued into a block whose clocks came up in the call before it.
	 * Before this driver was runtime-PM'd its clocks were enabled at probe and
	 * never went down, so that pulse always followed a stable clock. The settle is
	 * the difference between the two, and the F54 rounds left it as the only cheap
	 * one still unmeasured (round 5
	 * had already ruled out the shared cts_mipi_isp_clk by holding it).
	 *
	 * What is deliberately NOT here: a rewrite of "registers probe used to set
	 * once". That set is empty for this block -- the probe path writes no
	 * adapter register at all (its only writes are the SM1 CSI syscfg workaround
	 * to AO_RTI_GEN_PWR_SLEEP0/ISO0 and HHI_MEM_PD_REG0, and it reads VDIN/VPU
	 * misc), and adap_dir_init() already rewrites the whole front end -- window,
	 * VC mode, GEN_CTRL0/1, ALIG_CNTL0/1/2/6/7/8, PIXEL0_CNTL0/1, DDR_RD0_* --
	 * after that reset pulse on every enable. So there is no probe-time state to
	 * restore; the settle is the whole of the remaining delta.
	 */
	dev_info(dev, "bridge clocks up, settling before first access\n");
	usleep_range(2000, 3000);

	return 0;

dis_gate:
	clk_disable_unprepare(cap->clk_gate);
dis_isp:
	clk_disable_unprepare(cap->clk_isp);

	return ret;
}

static const struct dev_pm_ops meson_csi_cap_pm_ops = {
	SET_RUNTIME_PM_OPS(meson_csi_cap_runtime_suspend,
			   meson_csi_cap_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
};

static struct platform_driver meson_csi_cap_driver = {
	.probe		= meson_csi_cap_probe,
	.remove		= meson_csi_cap_remove,
	.driver		= {
		.name		= MESON_CSI_CAP_NAME,
		.of_match_table	= meson_csi_cap_of_table,
		.pm		= pm_ptr(&meson_csi_cap_pm_ops),
	},
};
module_platform_driver(meson_csi_cap_driver);

MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_DESCRIPTION("Amlogic Meson CSI-2 Capture Bridge");
MODULE_LICENSE("GPL");
