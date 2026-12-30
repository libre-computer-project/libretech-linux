// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic A9 HDMI receiver: EDID, hot-plug, signal lock, timing detection and
 * the video node
 *
 * TMDS clocks up to 340 MHz are supported. Only 1920x1080 progressive with 8
 * bits per component, RGB or YCbCr 4:4:4, can be captured. The capture engine,
 * in a9-vdin.c, writes it to memory.
 *
 * The PHY and core set-up values come from Amlogic's driver, which is
 * Copyright (c) 2019 Amlogic, Inc.
 *
 * Copyright (C) 2026 Da Xue <da@libre.computer>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/hdmi.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/string_choices.h>
#include <linux/v4l2-dv-timings.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>

#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-dv-timings.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "a9-hdmirx-audio.h"
#include "a9-vdin.h"

/* Per-port wrapper registers */
#define TOP_PORT(n)			(0x8000 + ((n) << 2))
#define TOP_SW_RESET			TOP_PORT(0x00)
/* Bit 13 is not documented. The vendor driver resets it with the channels. */
#define  TOP_RESET_CHANNELS		(BIT(13) | BIT(7))
#define  TOP_RESET_CORE			BIT(0)
#define TOP_INTR_MASKN			TOP_PORT(0x09)
#define TOP_INTR_STAT			TOP_PORT(0x0a)
#define TOP_INTR_STAT_CLR		TOP_PORT(0x0b)
#define  TOP_INTR_5V_RISE		BIT(3)
#define  TOP_INTR_5V_FALL		BIT(4)
#define TOP_EDID_GEN_CNTL1		TOP_PORT(0x0f)
#define  TOP_EDID_CLR_SEGMENT		GENMASK(23, 20)
#define TOP_METER_TMDS_CNTL		TOP_PORT(0x11)
#define TOP_METER_TMDS_STAT		TOP_PORT(0x12)
#define TOP_CHAN_SWITCH_0		TOP_PORT(0x28)
#define  TOP_CHAN_SOURCE_2		GENMASK(29, 28)
#define  TOP_CHAN_SOURCE_1		GENMASK(27, 26)
#define  TOP_CHAN_SOURCE_0		GENMASK(25, 24)
#define  TOP_CHAN_ENABLE		BIT(0)
#define TOP_CHAN_SWITCH_1		TOP_PORT(0x29)
#define  TOP_CHAN_SOURCE_3		GENMASK(25, 24)
#define  TOP_CHAN_FIFO_THRESHOLD	GENMASK(3, 0)
#define TOP_TMDS_ALIGN_STAT		TOP_PORT(0x2b)
#define  TOP_TMDS_ALIGNED		BIT(0)
#define TOP_INFILTER_I2C		TOP_PORT(0x2d)
#define  TOP_INFILTER_SDA_DIV		GENMASK(31, 29)
#define  TOP_INFILTER_SDA_SAMPLE	GENMASK(28, 16)
#define  TOP_INFILTER_SCL_DIV		GENMASK(15, 13)
#define  TOP_INFILTER_SCL_SAMPLE	GENMASK(12, 0)
#define  TOP_INFILTER_BLOCK		GENMASK(31, 0)
#define TOP_METER_CABLE_CNTL		TOP_PORT(0x3c)
#define  TOP_METER_TOLERANCE		GENMASK(31, 28)
#define  TOP_METER_REF_CYCLES		GENMASK(23, 0)
#define TOP_METER_CABLE_STAT		TOP_PORT(0x3d)
#define  TOP_METER_STABLE		BIT(31)
#define  TOP_METER_CYCLES		GENMASK(23, 0)
#define TOP_PHYIF_CNTL0			TOP_PORT(0x80)

/* EDID memory, byte access only */
#define TOP_EDID_RAM			0x9000

/* Wrapper registers shared by all ports */
#define TOP_COM(n)			(0x9800 + ((n) << 2))
#define TOP_COM_SW_RESET		TOP_COM(0x00)
#define  TOP_COM_RESET_EDID_I2C		BIT(12)
#define  TOP_COM_RESET_HDCP2X		GENMASK(11, 10)
#define TOP_COM_HPD_PWR5V		TOP_COM(0x02)
#define  TOP_COM_5V_STATUS		BIT(20)
#define  TOP_COM_HPD_INVERT		BIT(5)
#define  TOP_COM_HPD_FORCE		BIT(4)
#define  TOP_COM_HPD_VALUE		BIT(0)
#define TOP_COM_PORT_SEL		TOP_COM(0x03)
#define  TOP_COM_EDID_ALL_PORTS		BIT(20)
#define TOP_COM_EDID_GEN_CNTL		TOP_COM(0x04)
#define  TOP_COM_EDID_I2C_FILTER	BIT(16)
#define  TOP_COM_EDID_BUS_CONFLICT	GENMASK(15, 12)
#define  TOP_COM_EDID_STRETCH		GENMASK(10, 8)
#define  TOP_COM_EDID_CLK_DIV_M1	GENMASK(7, 0)
#define TOP_COM_FSW_CNTL		TOP_COM(0x08)
#define TOP_COM_FSW_CLK_CNTL		TOP_COM(0x09)
#define TOP_COM_VID_CNTL		TOP_COM(0x0c)
#define  TOP_COM_VID_MAP_OUT		GENMASK(16, 14)
/* Components 1, 0, 2: the core sends Cb, Y, Cr, and memory wants Y first. */
#define  TOP_COM_VID_MAP_YCBCR		2
#define TOP_COM_VID_CNTL2		TOP_COM(0x13)
#define TOP_COM_INTR_MASKN		TOP_COM(0x32)
#define TOP_COM_OVID_OVERRIDE0		TOP_COM(0x90)
#define TOP_COM_SECURE_MODE_NR		0xa2
#define TOP_COM_SECURE_MODE		TOP_COM(TOP_COM_SECURE_MODE_NR)
#define  TOP_COM_SECURE_OPEN		GENMASK(4, 0)
#define  TOP_COM_SECURE_PORT_A		BIT(0)
#define TOP_COM_DSC_HDMI_CNTL		TOP_COM(0xb0)
#define  TOP_COM_HDMI_EN		BIT(0)

/* PHY */
#define PHY_PLL_CTRL0			0xc000
#define  PHY_PLL_LOCKED			BIT(31)
#define PHY_PLL_CTRL1			0xc004
#define PHY_DCHA_AFE			0xc008
#define PHY_DCHA_DFE			0xc00c
#define  PHY_DFE_TAPS			GENMASK(16, 12)
#define  PHY_DFE_OFFSET_CAL		BIT(9)
#define PHY_DCHD_CDR			0xc010
#define  PHY_CDR_OFFSET_CAL		BIT(27)
#define  PHY_CDR_LOCK_DETECT		BIT(14)
#define  PHY_CDR_RSTB			BIT(13)
#define  PHY_CDR_FR_EN			BIT(6)
#define PHY_DCHD_EQ			0xc014
#define  PHY_EQ_DFE_HOLD		BIT(18)
#define  PHY_EQ_DFE_RSTB		BIT(17)
#define  PHY_EQ_RSTB			BIT(13)
#define  PHY_EQ_ERR_MODE		GENMASK(11, 10)
#define  PHY_EQ_MODE			GENMASK(9, 8)
#define PHY_DCHA_MISC1			0xc018
#define  PHY_MISC1_SQ_RSTN		BIT(26)
#define  PHY_MISC1_CHAN_RSTN		GENMASK(6, 4)
#define  PHY_MISC1_RTERM_TRIMMED	BIT(2)
#define PHY_DCHA_MISC2			0xc01c
#define PHY_ARC_CNTL			0xc108
#define PHY_PROD_TEST0			0xc200
#define PHY_PROD_TEST1			0xc204

/* Receiver core, byte access only. TOP_COM_SECURE_MODE must be open. */
#define COR(n)				(0x10000 + (n))
#define COR_AON_SRST			COR(0x0005)
#define COR_PWD_SRST			COR(0x1005)
#define  COR_RESET_DEEP_COLOR_FIFO	BIT(4)
#define COR_VIDEO_IN_STS		COR(0x1027)
#define  COR_DEPTH_30			5
#define  COR_DEPTH_36			6
#define  COR_DEPTH_48			7
/* The AVI InfoFrame. All 0 if the source sends none. */
#define COR_AVI_BYTE1			COR(0x1144)
#define  COR_AVI_COLORSPACE		GENMASK(7, 5)
#define COR_AVI_BYTE2			COR(0x1145)
#define  COR_AVI_COLORIMETRY		GENMASK(7, 6)
#define COR_AVI_BYTE3			COR(0x1146)
#define  COR_AVI_EXT_COLORIMETRY	GENMASK(6, 4)
#define  COR_AVI_RGB_RANGE		GENMASK(3, 2)
#define COR_AVI_BYTE4			COR(0x1147)
#define COR_AVI_BYTE5			COR(0x1148)
#define  COR_AVI_PIXEL_REPEAT		GENMASK(3, 0)
#define COR_RXSB_CTRL2			COR(0x1545)
#define COR_FDET_STATUS			COR(0x1881)
#define  COR_FDET_INTERLACED		BIT(2)
#define  COR_FDET_VSYNC_HIGH		BIT(1)
#define  COR_FDET_HSYNC_HIGH		BIT(0)
/* 16-bit counts, low byte first */
#define COR_HACTIVE			COR(0x188c)
#define COR_VACTIVE			COR(0x188e)
#define COR_HSYNC_LOW			COR(0x1890)
#define COR_HSYNC_HIGH			COR(0x1892)
#define COR_HFRONT			COR(0x1894)
#define COR_VSYNC_LOW			COR(0x1898)
#define COR_VSYNC_HIGH			COR(0x189a)
#define COR_VFRONT			COR(0x189c)
#define COR_DPLL_VV_CTL			COR(0x1f44)

#define METER_REF_HZ			24000000
#define METER_REF_CYCLES		8192

#define TMDS_CLK_MIN			24000000
#define TMDS_CLK_MAX			340000000
/* A larger step of the cable clock means a new signal. */
#define CABLE_CLK_STEP			5000000
/* The PLL follows the cable clock if both read the same within this. */
#define TMDS_CLK_TOLERANCE		2000000
/* Tells 59.94 Hz from 60 Hz at 1080p, but ignores the noise of the meter. */
#define PIXEL_CLK_TOLERANCE		50000

#define SIGNAL_POLL_MS			50
/* In polls */
#define NO_CLOCK_POLLS			10
#define NO_ALIGN_POLLS			6
#define NO_TIMINGS_POLLS		20
#define STABLE_POLLS			4

#define EDID_BLOCK_SIZE			128
#define EDID_MAX_BLOCKS			4
#define EDID_MAX_SIZE			(EDID_MAX_BLOCKS * EDID_BLOCK_SIZE)

enum {
	CLK_APB,
	CLK_PCLK,
	CLK_CFG,
	CLK_2M,
	CLK_5M,
	CLK_METER,
	NUM_CLKS,
};

/* The core needs the audio and HDCP clocks, but the video does not. */
static const struct {
	const char *name;
	unsigned long rate;
} a9_hdmirx_clks[NUM_CLKS] = {
	[CLK_APB]	= { "apb" },
	[CLK_PCLK]	= { "pclk" },
	[CLK_CFG]	= { "cfg", 200000000 },
	[CLK_2M]	= { "2m", 2000000 },
	[CLK_5M]	= { "5m", 5000000 },
	[CLK_METER]	= { "meter", 24000000 },
};

enum {
	RST_APB,
	RST_CORE,
	NUM_RSTS,
};

/* Vendor set-up by cable clock. The PLL values are for its first step. */
struct a9_hdmirx_band {
	u32 below;
	u32 pll0;
	u32 pll1;
	u32 afe;
	u32 dfe;
	u32 cdr;
	u32 eq;
};

static const struct a9_hdmirx_band a9_hdmirx_bands[] = {
	{ 37000000, 0x0510a000, 0x01415ea5,
	  0x51827fff, 0x5f79f843, 0x04007dd3, 0x302b3060 },
	{ 74000000, 0x05105000, 0x01415c95,
	  0x51827fff, 0x5739f843, 0x04007cd3, 0x302b3060 },
	{ 115000000, 0x05102800, 0x01415af5,
	  0x51827333, 0x5629f843, 0x040078d3, 0x30233069 },
	{ 150000000, 0x05102800, 0x01415af5,
	  0x51827333, 0x5629f843, 0x040078d3, 0x30233069 },
	{ 300000000, 0x05101400, 0x014155f5,
	  0x51a27333, 0x5519f843, 0x040074d3, 0x30233050 },
	{ U32_MAX, 0x05101410, 0x01415af5,
	  0x51a22333, 0x5409f843, 0x040070d3, 0x30233050 },
};

struct a9_hdmirx_reg {
	u32 reg;
	u8 val;
};

/* The video part of the vendor's core set-up. HDCP is left alone. */
static const struct a9_hdmirx_reg a9_hdmirx_core_regs[] = {
	{ COR_AON_SRST, 0x01 },
	{ COR(0x105f), 0x00 },		/* interrupt polarity */
	{ COR(0x0079), 0x00 },
	{ COR(0x1007), 0x03 },		/* power on */
	{ COR(0x100e), 0x12 },		/* TMDS channel order */
	{ COR(0x100f), 0x52 },		/* TMDS channel polarity */
	{ COR(0x1013), 0x20 },		/* deep colour clock from the core */
	{ COR(0x103b), 0x80 },
	{ COR(0x120f), 0x10 },		/* wait for two AVI packets */
	{ COR(0x20a3), 0xff },		/* PHY-side clocks */
	{ COR(0x20a4), 0x3f },
	{ COR(0x20a5), 0x01 },
	{ COR(0x20a6), 0x04 },
	{ COR_AON_SRST, 0x00 },
	{ COR(0x1842), 0x00 },		/* sync polarity */
	{ COR(0x00f5), 0x01 },		/* hot-plug, as the core sees it */
	{ COR(0x03a5), 0x01 },		/* SCDC timer */
	{ COR(0x1f52), 0x00 },
	{ COR(0x1126), 0x08 },		/* automatic depth for YUV 4:2:2 */
	{ COR(0x0040), 0x11 },		/* HDMI 2.0 mode by register */
	{ COR(0x1001), 0x00 },
	{ COR(0x10c1), 0x01 },		/* video clock divider */
	{ COR(0x1814), 0x00 },		/* video input format and mapping */
	{ COR(0x1815), 0x00 },
	{ COR(0x1816), 0x40 },
	{ COR(0x1817), 0x04 },
	{ COR_PWD_SRST, 0x1a },
	{ COR_PWD_SRST, 0x02 },
	{ COR(0x1122), 0x20 },		/* ignore AV mute */
	{ COR(0x1f15), 0x10 },		/* TMDS, not FRL */
	{ COR(0x1028), 0x00 },
	{ COR(0x1128), 0xff },		/* forget packets when sync is lost */
	{ COR(0x1129), 0xff },
};

static const struct v4l2_dv_timings_cap a9_hdmirx_timings_cap = {
	.type = V4L2_DV_BT_656_1120,
	.reserved = { 0 },
	V4L2_INIT_BT_TIMINGS(640, 4096, 480, 2160, 13500000, TMDS_CLK_MAX,
			     V4L2_DV_BT_STD_CEA861 | V4L2_DV_BT_STD_DMT |
			     V4L2_DV_BT_STD_CVT | V4L2_DV_BT_STD_GTF,
			     V4L2_DV_BT_CAP_PROGRESSIVE |
			     V4L2_DV_BT_CAP_INTERLACED |
			     V4L2_DV_BT_CAP_REDUCED_BLANKING |
			     V4L2_DV_BT_CAP_CUSTOM)
};

struct a9_hdmirx {
	struct device *dev;
	void __iomem *regs;
	struct meson_sm_firmware *sm;
	struct clk_bulk_data clks[NUM_CLKS];
	struct reset_control_bulk_data resets[NUM_RSTS];
	int irq;

	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_ctrl_handler hdl;
	struct v4l2_ctrl *power_present;

	/*
	 * Serialises ioctls, the buffer queue and signal_work, and with them
	 * the EDID, hot-plug, PHY and core registers
	 */
	struct mutex lock;
	struct vb2_queue queue;
	/* NULL while the display is not running. No buffers exist then. */
	struct a9_vdin *vdin;
	/* NULL if the device tree does not use the sound, or if it failed */
	struct a9_hdmirx_audio *audio;
	bool streaming;
	/* What the capture engine is set up for */
	enum a9_vdin_input input;
	u8 edid[EDID_MAX_SIZE];
	unsigned int edid_blocks;

	struct delayed_work signal_work;
	bool core_open;
	/* The PHY's termination was trimmed in the factory */
	u32 rterm_trimmed;
	bool phy_on;
	/* Cable clock that the PHY is set up for, 0 if there is none */
	u32 phy_clk;
	bool aligned;
	unsigned int bad_polls;
	unsigned int stable_polls;
	struct v4l2_dv_timings candidate;

	bool locked;
	struct v4l2_dv_timings detected;
	/* Set by user space */
	struct v4l2_dv_timings timings;
};

static void a9_hdmirx_update_core(struct a9_hdmirx *rx, u32 reg, u8 mask,
				  u8 val)
{
	u8 tmp = readb(rx->regs + reg);

	writeb((tmp & ~mask) | val, rx->regs + reg);
}

static void a9_hdmirx_update_bits(struct a9_hdmirx *rx, u32 reg, u32 mask,
				  u32 val)
{
	u32 tmp = readl(rx->regs + reg);

	writel((tmp & ~mask) | val, rx->regs + reg);
}

static bool a9_hdmirx_5v_present(struct a9_hdmirx *rx)
{
	return readl(rx->regs + TOP_COM_HPD_PWR5V) & TOP_COM_5V_STATUS;
}

/*
 * Inverted, because the pad is open drain: it drives hot-plug low, and the
 * board pulls it up from the source's 5 V.
 */
static void a9_hdmirx_set_hpd(struct a9_hdmirx *rx, bool high)
{
	u32 val = TOP_COM_HPD_FORCE | TOP_COM_HPD_INVERT;

	/* Do not answer on the DDC bus while hot-plug is low. */
	if (!high)
		writel(TOP_INFILTER_BLOCK, rx->regs + TOP_INFILTER_I2C);

	writel(val | (high ? TOP_COM_HPD_VALUE : 0),
	       rx->regs + TOP_COM_HPD_PWR5V);

	if (high)
		writel(FIELD_PREP(TOP_INFILTER_SDA_DIV, 1) |
		       FIELD_PREP(TOP_INFILTER_SDA_SAMPLE, 1) |
		       FIELD_PREP(TOP_INFILTER_SCL_DIV, 1) |
		       FIELD_PREP(TOP_INFILTER_SCL_SAMPLE, 1),
		       rx->regs + TOP_INFILTER_I2C);
}

static void a9_hdmirx_reset_edid(struct a9_hdmirx *rx)
{
	a9_hdmirx_update_bits(rx, TOP_COM_EDID_GEN_CNTL, TOP_COM_EDID_STRETCH,
			      TOP_COM_EDID_STRETCH);
	a9_hdmirx_update_bits(rx, TOP_COM_SW_RESET, TOP_COM_RESET_EDID_I2C,
			      TOP_COM_RESET_EDID_I2C);
	udelay(1);
	a9_hdmirx_update_bits(rx, TOP_COM_SW_RESET, TOP_COM_RESET_EDID_I2C, 0);
	a9_hdmirx_update_bits(rx, TOP_COM_EDID_GEN_CNTL, TOP_COM_EDID_STRETCH,
			      0);
}

/*
 * Load the stored EDID and raise hot-plug, or leave hot-plug low if there is
 * no EDID.
 */
static int a9_hdmirx_load_edid(struct a9_hdmirx *rx)
{
	unsigned int i;

	a9_hdmirx_set_hpd(rx, false);
	a9_hdmirx_reset_edid(rx);

	for (i = 0; i < EDID_MAX_SIZE; i++)
		writeb(rx->edid[i], rx->regs + TOP_EDID_RAM + i);

	for (i = 0; i < EDID_MAX_SIZE; i++) {
		u8 val = readb(rx->regs + TOP_EDID_RAM + i);

		if (val != rx->edid[i]) {
			dev_err(rx->dev,
				"EDID byte %u reads 0x%02x, wrote 0x%02x\n",
				i, val, rx->edid[i]);
			return -EIO;
		}
	}

	if (!rx->edid_blocks)
		return 0;

	/* A source must see the low level to read the EDID again. */
	msleep(jiffies_to_msecs(V4L2_SET_EDID_HPD_LOW_JIFFIES));
	a9_hdmirx_set_hpd(rx, true);

	return 0;
}

/*
 * Only the secure world can open the core to us. The firmware takes the number
 * of the register, not its address. What it returns is not documented, and
 * touching a closed core may hang the bus, so read the register back.
 * Not all the documented bits can be set, and only port A is used.
 */
static bool a9_hdmirx_open_core(struct a9_hdmirx *rx)
{
	s32 fw_ret = 0;
	u32 val;
	int ret;

	ret = meson_sm_call(rx->sm, SM_HDMIRX_REG_WRITE, &fw_ret,
			    TOP_COM_SECURE_MODE_NR, TOP_COM_SECURE_OPEN,
			    0, 0, 0);
	val = readl(rx->regs + TOP_COM_SECURE_MODE);
	if (!ret && (val & TOP_COM_SECURE_PORT_A))
		return true;

	dev_err(rx->dev,
		"receiver core not open, signals are not detected: call %d, firmware %d, register 0x%x\n",
		ret, fw_ret, val);

	return false;
}

static void a9_hdmirx_core_init(struct a9_hdmirx *rx)
{
	u32 meter = FIELD_PREP(TOP_METER_TOLERANCE, 1) |
		    FIELD_PREP(TOP_METER_REF_CYCLES, METER_REF_CYCLES);
	u32 chan = FIELD_PREP(TOP_CHAN_SOURCE_2, 2) |
		   FIELD_PREP(TOP_CHAN_SOURCE_1, 1) |
		   FIELD_PREP(TOP_CHAN_SOURCE_0, 0);
	unsigned int i;

	writel(2, rx->regs + TOP_PHYIF_CNTL0);
	writel(FIELD_PREP(TOP_CHAN_SOURCE_3, 3) |
	       FIELD_PREP(TOP_CHAN_FIFO_THRESHOLD, 7),
	       rx->regs + TOP_CHAN_SWITCH_1);
	writel(meter, rx->regs + TOP_METER_CABLE_CNTL);
	writel(meter, rx->regs + TOP_METER_TMDS_CNTL);
	writel(chan, rx->regs + TOP_CHAN_SWITCH_0);
	writel(chan | TOP_CHAN_ENABLE, rx->regs + TOP_CHAN_SWITCH_0);

	for (i = 0; i < ARRAY_SIZE(a9_hdmirx_core_regs); i++)
		writeb(a9_hdmirx_core_regs[i].val,
		       rx->regs + a9_hdmirx_core_regs[i].reg);
	a9_hdmirx_update_core(rx, COR_DPLL_VV_CTL, 0, BIT(7));
	a9_hdmirx_update_core(rx, COR_RXSB_CTRL2, 0, BIT(2));
	a9_hdmirx_audio_init(rx->audio);

	/* Connect port A to the core. */
	writel(0x101, rx->regs + TOP_COM_FSW_CNTL);
	writel(1, rx->regs + TOP_COM_FSW_CLK_CNTL);
}

/* Returns 0 if the clock is missing or changing. */
static u32 a9_hdmirx_read_meter(struct a9_hdmirx *rx, u32 reg)
{
	u32 val = readl(rx->regs + reg);

	if (!(val & TOP_METER_STABLE))
		return 0;

	return div_u64(mul_u32_u32(FIELD_GET(TOP_METER_CYCLES, val),
				   METER_REF_HZ), METER_REF_CYCLES);
}

static bool a9_hdmirx_pll_locked(struct a9_hdmirx *rx)
{
	return readl(rx->regs + PHY_PLL_CTRL0) & PHY_PLL_LOCKED;
}

static bool a9_hdmirx_lanes_aligned(struct a9_hdmirx *rx)
{
	return readl(rx->regs + TOP_TMDS_ALIGN_STAT) & TOP_TMDS_ALIGNED;
}

/* The PLL starts in steps: bit 0, then bit 1, then bit 2. */
static void a9_hdmirx_phy_start_pll(struct a9_hdmirx *rx, u32 pll0, u32 pll1)
{
	writel(pll0, rx->regs + PHY_PLL_CTRL0);
	usleep_range(10, 20);
	writel(pll1, rx->regs + PHY_PLL_CTRL1);
	usleep_range(10, 20);
	writel(pll0 | 0x1, rx->regs + PHY_PLL_CTRL0);
	usleep_range(10, 20);
	writel(pll0 | 0x3, rx->regs + PHY_PLL_CTRL0);
	usleep_range(10, 20);
	writel(pll0 | 0x7, rx->regs + PHY_PLL_CTRL0);
}

static void a9_hdmirx_phy_off(struct a9_hdmirx *rx)
{
	writel(0, rx->regs + PHY_PLL_CTRL0);
	writel(0, rx->regs + PHY_PLL_CTRL1);
	writel(0x00800000, rx->regs + PHY_DCHA_AFE);
	writel(0, rx->regs + PHY_DCHA_DFE);
	writel(0, rx->regs + PHY_DCHD_CDR);
	writel(0, rx->regs + PHY_DCHD_EQ);
	writel(0, rx->regs + PHY_DCHA_MISC1);
	writel(0, rx->regs + PHY_DCHA_MISC2);
	writel(0, rx->regs + PHY_ARC_CNTL);
	writel(0, rx->regs + PHY_PROD_TEST0);
	writel(0, rx->regs + PHY_PROD_TEST1);
}

/* Runs once after a reset, on a clock of its own. No signal is needed. */
static void a9_hdmirx_phy_calibrate(struct a9_hdmirx *rx)
{
	writel(0xfb330000 | rx->rterm_trimmed, rx->regs + PHY_DCHA_MISC1);
	usleep_range(10, 20);
	writel(0x00873000, rx->regs + PHY_DCHA_MISC2);
	usleep_range(10, 20);
	writel(0x53c22333, rx->regs + PHY_DCHA_AFE);
	usleep_range(10, 20);
	writel(0x5409f843, rx->regs + PHY_DCHA_DFE);
	usleep_range(10, 20);
	writel(0x040050d3, rx->regs + PHY_DCHD_CDR);
	usleep_range(10, 20);
	writel(0x30211050, rx->regs + PHY_DCHD_EQ);
	usleep_range(10, 20);
	a9_hdmirx_update_bits(rx, PHY_DCHA_MISC1, 0, PHY_MISC1_CHAN_RSTN);
	a9_hdmirx_update_bits(rx, PHY_DCHA_MISC1, 0, PHY_MISC1_SQ_RSTN);

	a9_hdmirx_phy_start_pll(rx, 0x0500a700, 0x21415ea5);
	usleep_range(100, 200);

	a9_hdmirx_update_bits(rx, PHY_DCHA_DFE, PHY_DFE_TAPS,
			      FIELD_PREP(PHY_DFE_TAPS, 1));
	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR,
			      PHY_CDR_FR_EN | PHY_CDR_RSTB | PHY_CDR_LOCK_DETECT,
			      0);
	usleep_range(10, 20);
	a9_hdmirx_update_bits(rx, PHY_DCHD_EQ, PHY_EQ_RSTB | PHY_EQ_DFE_RSTB, 0);
	a9_hdmirx_update_bits(rx, PHY_DCHA_DFE, 0, PHY_DFE_OFFSET_CAL);
	usleep_range(100, 200);
	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR, 0, PHY_CDR_OFFSET_CAL);
	usleep_range(100, 200);
	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR, 0, PHY_CDR_RSTB);
	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR, PHY_CDR_OFFSET_CAL, 0);
	usleep_range(100, 200);
	a9_hdmirx_update_bits(rx, PHY_DCHA_DFE, PHY_DFE_OFFSET_CAL, 0);
	a9_hdmirx_update_bits(rx, PHY_DCHA_DFE, 0, PHY_DFE_TAPS);

	writel(0, rx->regs + PHY_PLL_CTRL0);
	writel(0, rx->regs + PHY_PLL_CTRL1);
}

static const struct a9_hdmirx_band *a9_hdmirx_find_band(u32 clk)
{
	const struct a9_hdmirx_band *band = a9_hdmirx_bands;

	while (clk >= band->below)
		band++;

	return band;
}

/*
 * Turn the termination and the clock input on. A source may not send a clock
 * before that, so this also runs with a clock of 0.
 */
static void a9_hdmirx_phy_config(struct a9_hdmirx *rx, u32 clk)
{
	const struct a9_hdmirx_band *band = a9_hdmirx_find_band(clk);

	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR, PHY_CDR_OFFSET_CAL, 0);
	usleep_range(100, 110);
	a9_hdmirx_update_bits(rx, PHY_DCHA_DFE, PHY_DFE_OFFSET_CAL, 0);
	a9_hdmirx_update_bits(rx, PHY_DCHA_DFE, 0, PHY_DFE_TAPS);

	writel(band->afe, rx->regs + PHY_DCHA_AFE);
	writel(band->dfe, rx->regs + PHY_DCHA_DFE);
	writel(band->cdr, rx->regs + PHY_DCHD_CDR);
	writel(band->eq, rx->regs + PHY_DCHD_EQ);
	writel(0xff330070 | rx->rterm_trimmed, rx->regs + PHY_DCHA_MISC1);
	writel(0xf1873000, rx->regs + PHY_DCHA_MISC2);

	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR,
			      PHY_CDR_FR_EN | PHY_CDR_RSTB | PHY_CDR_LOCK_DETECT,
			      0);
	a9_hdmirx_update_bits(rx, PHY_DCHD_EQ,
			      PHY_EQ_MODE | PHY_EQ_RSTB | PHY_EQ_DFE_RSTB |
			      PHY_EQ_DFE_HOLD, 0);
	usleep_range(10, 20);
}

static void a9_hdmirx_phy_start(struct a9_hdmirx *rx, u32 clk)
{
	const struct a9_hdmirx_band *band = a9_hdmirx_find_band(clk);
	unsigned int i;
	u32 val;

	a9_hdmirx_phy_config(rx, clk);

	for (i = 0; i < 10; i++) {
		a9_hdmirx_phy_start_pll(rx, band->pll0, band->pll1);
		if (!readl_poll_timeout(rx->regs + PHY_PLL_CTRL0, val,
					val & PHY_PLL_LOCKED, 20, 200))
			break;
	}
	usleep_range(10, 20);

	/* Equaliser and clock recovery */
	a9_hdmirx_update_bits(rx, PHY_DCHD_EQ, PHY_EQ_ERR_MODE, 0);
	usleep_range(10, 20);
	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR, 0, PHY_CDR_RSTB);
	a9_hdmirx_update_bits(rx, PHY_DCHD_EQ, 0, PHY_EQ_RSTB);
	usleep_range(500, 600);
	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR, 0, PHY_CDR_FR_EN);
	usleep_range(10000, 10100);
	a9_hdmirx_update_bits(rx, PHY_DCHD_EQ, 0, PHY_EQ_DFE_RSTB);
	usleep_range(100, 110);
	a9_hdmirx_update_bits(rx, PHY_DCHD_CDR, 0, PHY_CDR_LOCK_DETECT);

	writel(TOP_RESET_CHANNELS, rx->regs + TOP_SW_RESET);
	udelay(1);
	writel(0, rx->regs + TOP_SW_RESET);
}

static u32 a9_hdmirx_read_count(struct a9_hdmirx *rx, u32 reg)
{
	return readb(rx->regs + reg) | readb(rx->regs + reg + 1) << 8;
}

/* Bits per pixel on the cable */
static u32 a9_hdmirx_read_depth(struct a9_hdmirx *rx)
{
	switch (readb(rx->regs + COR_VIDEO_IN_STS)) {
	case COR_DEPTH_30:
		return 30;
	case COR_DEPTH_36:
		return 36;
	case COR_DEPTH_48:
		return 48;
	default:
		return 24;
	}
}

/* The part of the AVI InfoFrame that says what the colours mean */
static void a9_hdmirx_read_avi(struct a9_hdmirx *rx,
			       struct hdmi_avi_infoframe *avi)
{
	u8 byte1 = readb(rx->regs + COR_AVI_BYTE1);
	u8 byte2 = readb(rx->regs + COR_AVI_BYTE2);
	u8 byte3 = readb(rx->regs + COR_AVI_BYTE3);

	memset(avi, 0, sizeof(*avi));
	avi->colorspace = FIELD_GET(COR_AVI_COLORSPACE, byte1);
	avi->colorimetry = FIELD_GET(COR_AVI_COLORIMETRY, byte2);
	avi->extended_colorimetry = FIELD_GET(COR_AVI_EXT_COLORIMETRY, byte3);
	avi->quantization_range = FIELD_GET(COR_AVI_RGB_RANGE, byte3);
	avi->video_code = readb(rx->regs + COR_AVI_BYTE4);
}

/*
 * Returns -EINVAL if the source sends something that cannot be captured. The
 * vendor converts YCbCr 4:2:2 and 4:2:0 to 4:4:4 with more undocumented
 * settings, so they are not supported.
 */
static int a9_hdmirx_get_input(struct a9_hdmirx *rx, enum a9_vdin_input *input)
{
	struct v4l2_hdmi_colorimetry c;
	struct hdmi_avi_infoframe avi;

	if (a9_hdmirx_read_depth(rx) != 24)
		return -EINVAL;

	a9_hdmirx_read_avi(rx, &avi);
	switch (avi.colorspace) {
	case HDMI_COLORSPACE_RGB:
		c = v4l2_hdmi_rx_colorimetry(&avi, NULL, A9_VDIN_HEIGHT);
		*input = c.quantization == V4L2_QUANTIZATION_FULL_RANGE ?
			 A9_VDIN_RGB_FULL : A9_VDIN_RGB_LIMITED;
		return 0;
	case HDMI_COLORSPACE_YUV444:
		*input = A9_VDIN_YCBCR;
		return 0;
	default:
		return -EINVAL;
	}
}

static bool a9_hdmirx_size_ok(const struct v4l2_dv_timings *timings)
{
	return timings->bt.width == A9_VDIN_WIDTH &&
	       timings->bt.height == A9_VDIN_HEIGHT && !timings->bt.interlaced;
}

/* Send the video to the capture engine. */
static void a9_hdmirx_enable_output(struct a9_hdmirx *rx)
{
	writel(rx->input == A9_VDIN_YCBCR ?
	       FIELD_PREP(TOP_COM_VID_MAP_OUT, TOP_COM_VID_MAP_YCBCR) : 0,
	       rx->regs + TOP_COM_VID_CNTL);
	/* The vendor's value. The datasheet does not have these two bits. */
	writel(0x3, rx->regs + TOP_COM_VID_CNTL2);
	/* No test colour */
	writel(0, rx->regs + TOP_COM_OVID_OVERRIDE0);
	/* The path after reset is for compressed video. */
	writel(0, rx->regs + TOP_COM_DSC_HDMI_CNTL);
	writel(TOP_COM_HDMI_EN, rx->regs + TOP_COM_DSC_HDMI_CNTL);
}

/* Returns false if the counts do not make sense, as during a mode change. */
static bool a9_hdmirx_read_timings(struct a9_hdmirx *rx,
				   struct v4l2_dv_timings *timings)
{
	struct v4l2_bt_timings *bt = &timings->bt;
	u8 status = readb(rx->regs + COR_FDET_STATUS);
	u8 avi1 = readb(rx->regs + COR_AVI_BYTE1);
	u8 avi5 = readb(rx->regs + COR_AVI_BYTE5);
	u32 hlow = a9_hdmirx_read_count(rx, COR_HSYNC_LOW);
	u32 hhigh = a9_hdmirx_read_count(rx, COR_HSYNC_HIGH);
	u32 vlow = a9_hdmirx_read_count(rx, COR_VSYNC_LOW);
	u32 vhigh = a9_hdmirx_read_count(rx, COR_VSYNC_HIGH);
	u32 hfront = a9_hdmirx_read_count(rx, COR_HFRONT);
	u32 vfront = a9_hdmirx_read_count(rx, COR_VFRONT);
	u32 hactive = a9_hdmirx_read_count(rx, COR_HACTIVE);
	u32 vactive = a9_hdmirx_read_count(rx, COR_VACTIVE);
	u32 hsync = status & COR_FDET_HSYNC_HIGH ? hhigh : hlow;
	u32 vsync = status & COR_FDET_VSYNC_HIGH ? vhigh : vlow;
	u32 htotal = hlow + hhigh;
	u32 vtotal = vlow + vhigh;
	u32 depth = a9_hdmirx_read_depth(rx);
	u32 mul = 1, div;
	u64 clk;

	memset(timings, 0, sizeof(*timings));

	clk = a9_hdmirx_read_meter(rx, TOP_METER_TMDS_STAT);
	if (!clk || !hactive || !vactive || !hsync || !vsync ||
	    hactive + hfront + hsync >= htotal ||
	    vactive + vfront + vsync >= vtotal)
		return false;

	/* YUV 4:2:0 carries two pixels per clock. */
	if (FIELD_GET(COR_AVI_COLORSPACE, avi1) == HDMI_COLORSPACE_YUV420)
		mul = 2;
	div = FIELD_GET(COR_AVI_PIXEL_REPEAT, avi5) + 1;

	timings->type = V4L2_DV_BT_656_1120;
	bt->pixelclock = div_u64(clk * 24 * mul, depth * div);
	bt->width = hactive * mul / div;
	bt->hfrontporch = hfront * mul / div;
	bt->hsync = hsync * mul / div;
	bt->hbackporch = htotal * mul / div - bt->width - bt->hfrontporch -
			 bt->hsync;
	bt->height = vactive;
	bt->vfrontporch = vfront;
	bt->vsync = vsync;
	bt->vbackporch = vtotal - vactive - vfront - vsync;
	if (status & COR_FDET_HSYNC_HIGH)
		bt->polarities |= V4L2_DV_HSYNC_POS_POL;
	if (status & COR_FDET_VSYNC_HIGH)
		bt->polarities |= V4L2_DV_VSYNC_POS_POL;

	/* The counts are for one field. The second field has one more line. */
	if (status & COR_FDET_INTERLACED) {
		bt->interlaced = V4L2_DV_INTERLACED;
		bt->height *= 2;
		bt->il_vfrontporch = bt->vfrontporch;
		bt->il_vsync = bt->vsync;
		bt->il_vbackporch = bt->vbackporch + 1;
	}

	return true;
}

static void a9_hdmirx_source_change(struct a9_hdmirx *rx)
{
	static const struct v4l2_event event = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	/* Detection starts before the node is registered. */
	if (video_is_registered(&rx->vdev))
		v4l2_event_queue(&rx->vdev, &event);
}

/*
 * The signal ends or changes while it is captured. User space gets its buffers
 * back as errors, and must stop and start streaming to go on.
 */
static void a9_hdmirx_abort_stream(struct a9_hdmirx *rx)
{
	if (!rx->streaming)
		return;

	rx->streaming = false;
	a9_vdin_stop(rx->vdin);
	a9_vdin_return_buffers(rx->vdin, VB2_BUF_STATE_ERROR);
	vb2_queue_error(&rx->queue);
}

static void a9_hdmirx_lost(struct a9_hdmirx *rx)
{
	rx->aligned = false;
	rx->stable_polls = 0;
	a9_hdmirx_audio_stop(rx->audio);
	if (!rx->locked)
		return;

	rx->locked = false;
	/* Event first: stopping without a signal takes a while. */
	a9_hdmirx_source_change(rx);
	a9_hdmirx_abort_stream(rx);
}

/* True if the capture engine is set up for another signal than this one */
static bool a9_hdmirx_stream_outdated(struct a9_hdmirx *rx,
				      const struct v4l2_dv_timings *timings)
{
	enum a9_vdin_input input;

	return rx->streaming &&
	       (!a9_hdmirx_size_ok(timings) ||
		a9_hdmirx_get_input(rx, &input) || input != rx->input);
}

/* Set the PHY up again at the next poll if too many polls fail in a row. */
static void a9_hdmirx_bad_poll(struct a9_hdmirx *rx, unsigned int max)
{
	if (++rx->bad_polls < max)
		return;

	a9_hdmirx_lost(rx);
	rx->bad_polls = 0;
	rx->phy_clk = 0;
}

/* One step from no signal towards stable timings. Returns false without 5 V. */
static bool a9_hdmirx_poll_signal(struct a9_hdmirx *rx)
{
	struct v4l2_dv_timings timings;
	u32 clk;

	if (!a9_hdmirx_5v_present(rx)) {
		a9_hdmirx_lost(rx);
		rx->phy_clk = 0;
		if (rx->phy_on)
			a9_hdmirx_phy_off(rx);
		rx->phy_on = false;
		return false;
	}

	if (!rx->phy_on) {
		a9_hdmirx_phy_config(rx, 0);
		rx->phy_on = true;
		rx->bad_polls = 0;
		return true;
	}

	clk = a9_hdmirx_read_meter(rx, TOP_METER_CABLE_STAT);
	if (clk < TMDS_CLK_MIN || clk > TMDS_CLK_MAX) {
		a9_hdmirx_lost(rx);
		rx->phy_clk = 0;
		if (++rx->bad_polls >= NO_CLOCK_POLLS)
			rx->phy_on = false;
		return true;
	}

	if (!rx->phy_clk || abs_diff(clk, rx->phy_clk) > CABLE_CLK_STEP) {
		a9_hdmirx_lost(rx);
		a9_hdmirx_phy_start(rx, clk);
		rx->phy_clk = clk;
		rx->bad_polls = 0;
		return true;
	}

	if (!a9_hdmirx_lanes_aligned(rx) ||
	    abs_diff(clk, a9_hdmirx_read_meter(rx, TOP_METER_TMDS_STAT)) >
	    TMDS_CLK_TOLERANCE) {
		a9_hdmirx_lost(rx);
		a9_hdmirx_bad_poll(rx, NO_ALIGN_POLLS);
		return true;
	}

	if (!rx->aligned) {
		a9_hdmirx_update_core(rx, COR_PWD_SRST, 0,
				      COR_RESET_DEEP_COLOR_FIFO);
		udelay(1);
		a9_hdmirx_update_core(rx, COR_PWD_SRST,
				      COR_RESET_DEEP_COLOR_FIFO, 0);
		rx->aligned = true;
		rx->bad_polls = 0;
		return true;
	}

	if (!a9_hdmirx_read_timings(rx, &timings)) {
		rx->stable_polls = 0;
		a9_hdmirx_bad_poll(rx, NO_TIMINGS_POLLS);
		return true;
	}

	if (a9_hdmirx_stream_outdated(rx, &timings)) {
		a9_hdmirx_lost(rx);
		return true;
	}

	if (!rx->stable_polls ||
	    !v4l2_match_dv_timings(&timings, &rx->candidate,
				   PIXEL_CLK_TOLERANCE, false)) {
		rx->candidate = timings;
		rx->stable_polls = 1;
		a9_hdmirx_bad_poll(rx, NO_TIMINGS_POLLS);
		return true;
	}

	if (rx->stable_polls < STABLE_POLLS) {
		rx->stable_polls++;
		return true;
	}

	rx->bad_polls = 0;
	if (!rx->locked ||
	    !v4l2_match_dv_timings(&rx->candidate, &rx->detected,
				   PIXEL_CLK_TOLERANCE, false)) {
		rx->detected = rx->candidate;
		rx->locked = true;
		a9_hdmirx_source_change(rx);
	}
	a9_hdmirx_audio_poll(rx->audio,
			     a9_hdmirx_read_meter(rx, TOP_METER_TMDS_STAT));

	return true;
}

static void a9_hdmirx_signal_work(struct work_struct *work)
{
	struct a9_hdmirx *rx = container_of(to_delayed_work(work),
					    struct a9_hdmirx, signal_work);

	guard(mutex)(&rx->lock);

	/* Without 5 V, the 5 V interrupt starts it again. */
	if (a9_hdmirx_poll_signal(rx))
		queue_delayed_work(system_dfl_wq, &rx->signal_work,
				   msecs_to_jiffies(SIGNAL_POLL_MS));
}

static void a9_hdmirx_hw_init(struct a9_hdmirx *rx)
{
	writel(0, rx->regs + TOP_INTR_MASKN);
	writel(TOP_RESET_CORE, rx->regs + TOP_SW_RESET);
	udelay(1);
	writel(0, rx->regs + TOP_SW_RESET);

	writel(TOP_COM_RESET_HDCP2X, rx->regs + TOP_COM_SW_RESET);
	writel(0, rx->regs + TOP_COM_INTR_MASKN);
	a9_hdmirx_set_hpd(rx, false);
	writel(TOP_COM_EDID_ALL_PORTS, rx->regs + TOP_COM_PORT_SEL);
	writel(TOP_COM_EDID_I2C_FILTER | TOP_COM_EDID_BUS_CONFLICT |
	       FIELD_PREP(TOP_COM_EDID_CLK_DIV_M1, 9),
	       rx->regs + TOP_COM_EDID_GEN_CNTL);
	a9_hdmirx_update_bits(rx, TOP_EDID_GEN_CNTL1, TOP_EDID_CLR_SEGMENT,
			      TOP_EDID_CLR_SEGMENT);

	rx->core_open = a9_hdmirx_open_core(rx);
	if (rx->core_open) {
		a9_hdmirx_core_init(rx);
		/* a9_hdmirx_phy_off() clears it, so remember it once seen. */
		rx->rterm_trimmed |= readl(rx->regs + PHY_DCHA_MISC1) &
				     PHY_MISC1_RTERM_TRIMMED;
		a9_hdmirx_phy_calibrate(rx);
	}

	writel(~0, rx->regs + TOP_INTR_STAT_CLR);
	writel(TOP_INTR_5V_RISE | TOP_INTR_5V_FALL, rx->regs + TOP_INTR_MASKN);
}

static irqreturn_t a9_hdmirx_irq(int irq, void *data)
{
	struct a9_hdmirx *rx = data;
	u32 stat = readl(rx->regs + TOP_INTR_STAT);

	stat &= TOP_INTR_5V_RISE | TOP_INTR_5V_FALL;
	if (!stat)
		return IRQ_NONE;

	/* Clear first, so that a change after the read below is not lost. */
	writel(stat, rx->regs + TOP_INTR_STAT_CLR);
	v4l2_ctrl_s_ctrl(rx->power_present, a9_hdmirx_5v_present(rx));
	if (rx->core_open)
		mod_delayed_work(system_dfl_wq, &rx->signal_work, 0);

	return IRQ_HANDLED;
}

static int a9_hdmirx_runtime_suspend(struct device *dev)
{
	struct a9_hdmirx *rx = dev_get_drvdata(dev);

	disable_irq(rx->irq);
	cancel_delayed_work_sync(&rx->signal_work);
	/* While there is still a signal, so that capture ends with a frame */
	a9_hdmirx_lost(rx);
	a9_hdmirx_audio_exit(rx->audio);
	writel(0, rx->regs + TOP_INTR_MASKN);
	a9_hdmirx_set_hpd(rx, false);

	if (rx->core_open)
		a9_hdmirx_phy_off(rx);
	rx->phy_on = false;
	rx->phy_clk = 0;

	reset_control_bulk_assert(NUM_RSTS, rx->resets);
	clk_bulk_disable_unprepare(NUM_CLKS, rx->clks);

	return 0;
}

static int a9_hdmirx_runtime_resume(struct device *dev)
{
	struct a9_hdmirx *rx = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(NUM_CLKS, rx->clks);
	if (ret)
		return ret;

	ret = reset_control_bulk_assert(NUM_RSTS, rx->resets);
	if (ret)
		goto err_clk;
	udelay(1);
	ret = reset_control_bulk_deassert(NUM_RSTS, rx->resets);
	if (ret)
		goto err_clk;

	a9_hdmirx_hw_init(rx);
	ret = a9_hdmirx_load_edid(rx);
	if (ret)
		goto err_reset;

	v4l2_ctrl_s_ctrl(rx->power_present, a9_hdmirx_5v_present(rx));
	enable_irq(rx->irq);
	if (rx->core_open)
		mod_delayed_work(system_dfl_wq, &rx->signal_work, 0);

	return 0;

err_reset:
	a9_hdmirx_audio_exit(rx->audio);
	reset_control_bulk_assert(NUM_RSTS, rx->resets);
err_clk:
	clk_bulk_disable_unprepare(NUM_CLKS, rx->clks);
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(a9_hdmirx_pm_ops, a9_hdmirx_runtime_suspend,
				 a9_hdmirx_runtime_resume, NULL);

static int a9_hdmirx_querycap(struct file *file, void *priv,
			      struct v4l2_capability *cap)
{
	strscpy(cap->driver, "a9-hdmirx", sizeof(cap->driver));
	strscpy(cap->card, "Amlogic A9 HDMI receiver", sizeof(cap->card));

	return 0;
}

static int a9_hdmirx_enum_input(struct file *file, void *priv,
				struct v4l2_input *input)
{
	struct a9_hdmirx *rx = video_drvdata(file);

	if (input->index)
		return -EINVAL;

	input->type = V4L2_INPUT_TYPE_CAMERA;
	input->capabilities = V4L2_IN_CAP_DV_TIMINGS;
	strscpy(input->name, "HDMI", sizeof(input->name));

	if (!a9_hdmirx_5v_present(rx))
		input->status = V4L2_IN_ST_NO_SIGNAL | V4L2_IN_ST_NO_POWER;
	else if (!rx->phy_clk)
		input->status = V4L2_IN_ST_NO_SIGNAL;
	else if (!rx->locked)
		input->status = V4L2_IN_ST_NO_SYNC;

	return 0;
}

static int a9_hdmirx_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int a9_hdmirx_s_input(struct file *file, void *priv, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static int a9_hdmirx_g_edid(struct file *file, void *priv,
			    struct v4l2_edid *edid)
{
	struct a9_hdmirx *rx = video_drvdata(file);

	memset(edid->reserved, 0, sizeof(edid->reserved));

	if (edid->pad)
		return -EINVAL;

	if (!edid->start_block && !edid->blocks) {
		edid->blocks = rx->edid_blocks;
		return 0;
	}

	if (!rx->edid_blocks)
		return -ENODATA;

	if (edid->start_block >= rx->edid_blocks || !edid->blocks)
		return -EINVAL;

	edid->blocks = min(edid->blocks, rx->edid_blocks - edid->start_block);
	memcpy(edid->edid, rx->edid + edid->start_block * EDID_BLOCK_SIZE,
	       edid->blocks * EDID_BLOCK_SIZE);

	return 0;
}

static int a9_hdmirx_s_edid(struct file *file, void *priv,
			    struct v4l2_edid *edid)
{
	struct a9_hdmirx *rx = video_drvdata(file);
	unsigned int size = edid->blocks * EDID_BLOCK_SIZE;
	u16 phys_addr;
	int ret;

	memset(edid->reserved, 0, sizeof(edid->reserved));

	if (edid->pad || edid->start_block)
		return -EINVAL;

	if (edid->blocks > EDID_MAX_BLOCKS) {
		edid->blocks = EDID_MAX_BLOCKS;
		return -E2BIG;
	}

	if (edid->blocks) {
		phys_addr = v4l2_get_edid_phys_addr(edid->edid, size, NULL);
		ret = v4l2_phys_addr_validate(phys_addr, NULL, NULL);
		if (ret)
			return ret;
	}

	memset(rx->edid, 0, sizeof(rx->edid));
	if (edid->blocks)
		memcpy(rx->edid, edid->edid, size);
	rx->edid_blocks = edid->blocks;

	ret = a9_hdmirx_load_edid(rx);
	if (ret)
		rx->edid_blocks = 0;

	return ret;
}

static int a9_hdmirx_dv_timings_cap(struct file *file, void *priv,
				    struct v4l2_dv_timings_cap *cap)
{
	*cap = a9_hdmirx_timings_cap;
	return 0;
}

static int a9_hdmirx_enum_dv_timings(struct file *file, void *priv,
				     struct v4l2_enum_dv_timings *timings)
{
	return v4l2_enum_dv_timings_cap(timings, &a9_hdmirx_timings_cap, NULL,
					NULL);
}

static int a9_hdmirx_query_dv_timings(struct file *file, void *priv,
				      struct v4l2_dv_timings *timings)
{
	struct a9_hdmirx *rx = video_drvdata(file);

	if (!a9_hdmirx_5v_present(rx))
		return -ENOLINK;
	if (!rx->locked)
		return -ENOLCK;

	*timings = rx->detected;
	if (!v4l2_valid_dv_timings(timings, &a9_hdmirx_timings_cap, NULL, NULL))
		return -ERANGE;

	return 0;
}

static int a9_hdmirx_g_dv_timings(struct file *file, void *priv,
				  struct v4l2_dv_timings *timings)
{
	struct a9_hdmirx *rx = video_drvdata(file);

	*timings = rx->timings;
	return 0;
}

static int a9_hdmirx_s_dv_timings(struct file *file, void *priv,
				  struct v4l2_dv_timings *timings)
{
	struct a9_hdmirx *rx = video_drvdata(file);

	if (!v4l2_valid_dv_timings(timings, &a9_hdmirx_timings_cap, NULL, NULL))
		return -ERANGE;

	if (v4l2_match_dv_timings(timings, &rx->timings, 0, false))
		return 0;

	if (vb2_is_busy(&rx->queue))
		return -EBUSY;

	rx->timings = *timings;
	return 0;
}

static int a9_hdmirx_enum_fmt(struct file *file, void *priv,
			      struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = V4L2_PIX_FMT_NV12M;

	return 0;
}

/* There is one format. Only the meaning of the colours depends on the source. */
static int a9_hdmirx_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct a9_hdmirx *rx = video_drvdata(file);
	struct v4l2_hdmi_colorimetry c = {
		.colorspace = V4L2_COLORSPACE_REC709,
		.ycbcr_enc = V4L2_YCBCR_ENC_709,
		.xfer_func = V4L2_XFER_FUNC_709,
	};
	struct hdmi_avi_infoframe avi;

	if (rx->locked) {
		a9_hdmirx_read_avi(rx, &avi);
		c = v4l2_hdmi_rx_colorimetry(&avi, NULL, A9_VDIN_HEIGHT);
		/* The matrix in the capture engine is BT.709. */
		if (avi.colorspace == HDMI_COLORSPACE_RGB)
			c.ycbcr_enc = V4L2_YCBCR_ENC_709;
	}

	memset(pix, 0, sizeof(*pix));
	v4l2_fill_pixfmt_mp(pix, V4L2_PIX_FMT_NV12M, A9_VDIN_WIDTH,
			    A9_VDIN_HEIGHT);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = c.colorspace;
	pix->ycbcr_enc = c.ycbcr_enc;
	pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	pix->xfer_func = c.xfer_func;

	return 0;
}

static int a9_hdmirx_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct a9_hdmirx *rx = video_drvdata(file);

	if (vb2_is_busy(&rx->queue))
		return -EBUSY;

	return a9_hdmirx_get_fmt(file, priv, f);
}

static int a9_hdmirx_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
				 unsigned int *num_planes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	static const unsigned int min_sizes[] = {
		A9_VDIN_LUMA_SIZE, A9_VDIN_CHROMA_SIZE,
	};
	struct a9_hdmirx *rx = vb2_get_drv_priv(q);
	unsigned int i;

	if (!rx->vdin) {
		dev_err_ratelimited(rx->dev,
				    "no capture engine, is the display running?\n");
		return -ENODEV;
	}

	if (*num_planes && *num_planes != ARRAY_SIZE(min_sizes))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(min_sizes); i++) {
		if (!*num_planes)
			sizes[i] = min_sizes[i];
		else if (sizes[i] < min_sizes[i])
			return -EINVAL;
		alloc_devs[i] = a9_vdin_dma_dev(rx->vdin);
	}
	*num_planes = ARRAY_SIZE(min_sizes);

	return 0;
}

static int a9_hdmirx_buf_prepare(struct vb2_buffer *vb)
{
	struct a9_hdmirx *rx = vb2_get_drv_priv(vb->vb2_queue);
	int ret;

	ret = a9_vdin_check_buffer(rx->vdin, vb);
	if (ret)
		return ret;

	vb2_set_plane_payload(vb, 0, A9_VDIN_LUMA_SIZE);
	vb2_set_plane_payload(vb, 1, A9_VDIN_CHROMA_SIZE);

	return 0;
}

static void a9_hdmirx_buf_queue(struct vb2_buffer *vb)
{
	struct a9_hdmirx *rx = vb2_get_drv_priv(vb->vb2_queue);

	a9_vdin_queue_buffer(rx->vdin,
			     container_of(to_vb2_v4l2_buffer(vb),
					  struct a9_vdin_buffer, vb));
}

static int a9_hdmirx_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct a9_hdmirx *rx = vb2_get_drv_priv(q);
	int ret;

	if (!rx->locked) {
		ret = -ENOLCK;
		goto err_return;
	}

	ret = a9_hdmirx_get_input(rx, &rx->input);
	if (ret || !a9_hdmirx_size_ok(&rx->detected) ||
	    !a9_hdmirx_size_ok(&rx->timings)) {
		dev_dbg(rx->dev, "not 1920x1080 progressive, 8 bit, RGB or YCbCr 4:4:4\n");
		ret = -EINVAL;
		goto err_return;
	}

	a9_hdmirx_enable_output(rx);
	ret = a9_vdin_start(rx->vdin, rx->input);
	if (ret)
		goto err_return;

	rx->streaming = true;

	return 0;

err_return:
	a9_vdin_return_buffers(rx->vdin, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void a9_hdmirx_stop_streaming(struct vb2_queue *q)
{
	struct a9_hdmirx *rx = vb2_get_drv_priv(q);

	/* Both do nothing if the stream was aborted. */
	rx->streaming = false;
	a9_vdin_stop(rx->vdin);
	a9_vdin_return_buffers(rx->vdin, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops a9_hdmirx_vb2_ops = {
	.queue_setup = a9_hdmirx_queue_setup,
	.buf_prepare = a9_hdmirx_buf_prepare,
	.buf_queue = a9_hdmirx_buf_queue,
	.start_streaming = a9_hdmirx_start_streaming,
	.stop_streaming = a9_hdmirx_stop_streaming,
};

static int a9_hdmirx_init_queue(struct a9_hdmirx *rx)
{
	struct vb2_queue *q = &rx->queue;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = rx;
	q->ops = &a9_hdmirx_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct a9_vdin_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &rx->lock;
	/* Replaced by the capture engine's device in a9_hdmirx_queue_setup() */
	q->dev = rx->dev;
	/*
	 * The engine keeps two buffers. With one more waiting and one in user
	 * space, no frame is dropped.
	 */
	q->min_queued_buffers = 2;
	q->min_reqbufs_allocation = 4;

	return vb2_queue_init(q);
}

static int a9_hdmirx_log_status(struct file *file, void *priv)
{
	struct a9_hdmirx *rx = video_drvdata(file);

	v4l2_info(&rx->v4l2_dev, "5 V: %s\n",
		  str_yes_no(a9_hdmirx_5v_present(rx)));
	v4l2_info(&rx->v4l2_dev, "core open: %s\n", str_yes_no(rx->core_open));
	if (rx->core_open) {
		v4l2_info(&rx->v4l2_dev, "cable clock: %u Hz\n",
			  a9_hdmirx_read_meter(rx, TOP_METER_CABLE_STAT));
		v4l2_info(&rx->v4l2_dev, "PLL locked: %s\n",
			  str_yes_no(a9_hdmirx_pll_locked(rx)));
		v4l2_info(&rx->v4l2_dev, "TMDS clock: %u Hz\n",
			  a9_hdmirx_read_meter(rx, TOP_METER_TMDS_STAT));
		v4l2_info(&rx->v4l2_dev, "lanes aligned: %s\n",
			  str_yes_no(a9_hdmirx_lanes_aligned(rx)));
		a9_hdmirx_audio_log_status(rx->audio, &rx->v4l2_dev);
	}
	if (rx->locked)
		v4l2_print_dv_timings(rx->v4l2_dev.name, "detected: ",
				      &rx->detected, true);
	else
		v4l2_info(&rx->v4l2_dev, "detected: none\n");
	if (rx->vdin)
		a9_vdin_log_status(rx->vdin, &rx->v4l2_dev);

	return v4l2_ctrl_log_status(file, priv);
}

static int a9_hdmirx_subscribe_event(struct v4l2_fh *fh,
				     const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);

	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops a9_hdmirx_ioctl_ops = {
	.vidioc_querycap = a9_hdmirx_querycap,
	.vidioc_enum_input = a9_hdmirx_enum_input,
	.vidioc_g_input = a9_hdmirx_g_input,
	.vidioc_s_input = a9_hdmirx_s_input,
	.vidioc_g_edid = a9_hdmirx_g_edid,
	.vidioc_s_edid = a9_hdmirx_s_edid,
	.vidioc_dv_timings_cap = a9_hdmirx_dv_timings_cap,
	.vidioc_enum_dv_timings = a9_hdmirx_enum_dv_timings,
	.vidioc_query_dv_timings = a9_hdmirx_query_dv_timings,
	.vidioc_g_dv_timings = a9_hdmirx_g_dv_timings,
	.vidioc_s_dv_timings = a9_hdmirx_s_dv_timings,
	.vidioc_enum_fmt_vid_cap = a9_hdmirx_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = a9_hdmirx_get_fmt,
	.vidioc_try_fmt_vid_cap_mplane = a9_hdmirx_get_fmt,
	.vidioc_s_fmt_vid_cap_mplane = a9_hdmirx_set_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_log_status = a9_hdmirx_log_status,
	.vidioc_subscribe_event = a9_hdmirx_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations a9_hdmirx_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/* Runs after the last file handle is closed, which can be after remove. */
static void a9_hdmirx_release(struct v4l2_device *v4l2_dev)
{
	struct a9_hdmirx *rx = container_of(v4l2_dev, struct a9_hdmirx,
					    v4l2_dev);

	v4l2_ctrl_handler_free(&rx->hdl);
	v4l2_device_unregister(v4l2_dev);
	mutex_destroy(&rx->lock);
	kfree(rx);
}

static int a9_hdmirx_get_resources(struct platform_device *pdev,
				   struct a9_hdmirx *rx)
{
	struct device *dev = &pdev->dev;
	struct device_node *sm_np;
	unsigned int i;
	int ret;

	rx->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rx->regs))
		return PTR_ERR(rx->regs);

	sm_np = of_parse_phandle(dev->of_node, "secure-monitor", 0);
	if (!sm_np)
		return dev_err_probe(dev, -EINVAL, "no secure-monitor property\n");
	rx->sm = meson_sm_get(sm_np);
	of_node_put(sm_np);
	if (!rx->sm)
		return -EPROBE_DEFER;

	for (i = 0; i < NUM_CLKS; i++)
		rx->clks[i].id = a9_hdmirx_clks[i].name;
	ret = devm_clk_bulk_get(dev, NUM_CLKS, rx->clks);
	if (ret)
		return ret;

	for (i = 0; i < NUM_CLKS; i++) {
		if (!a9_hdmirx_clks[i].rate)
			continue;
		ret = clk_set_rate(rx->clks[i].clk, a9_hdmirx_clks[i].rate);
		if (ret)
			return dev_err_probe(dev, ret, "cannot set %s clock\n",
					     a9_hdmirx_clks[i].name);
	}

	rx->resets[RST_APB].id = "apb";
	rx->resets[RST_CORE].id = "core";
	ret = devm_reset_control_bulk_get_exclusive(dev, NUM_RSTS, rx->resets);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get resets\n");

	rx->irq = platform_get_irq(pdev, 0);
	if (rx->irq < 0)
		return rx->irq;

	return devm_request_threaded_irq(dev, rx->irq, NULL, a9_hdmirx_irq,
					 IRQF_ONESHOT | IRQF_NO_AUTOEN,
					 dev_name(dev), rx);
}

/*
 * The capture engine is a child of the display controller, so it comes and goes
 * with the display driver. The receiver, its EDID and its video node stay.
 */
static int a9_hdmirx_bind(struct device *dev)
{
	struct a9_hdmirx *rx = dev_get_drvdata(dev);

	guard(mutex)(&rx->lock);

	return component_bind_all(dev, &rx->vdin);
}

static void a9_hdmirx_unbind(struct device *dev)
{
	struct a9_hdmirx *rx = dev_get_drvdata(dev);

	guard(mutex)(&rx->lock);

	/* Stops the engine, and frees the buffers, which belong to its device */
	vb2_queue_release(&rx->queue);
	rx->queue.owner = NULL;

	component_unbind_all(dev, &rx->vdin);
}

static const struct component_master_ops a9_hdmirx_master_ops = {
	.bind = a9_hdmirx_bind,
	.unbind = a9_hdmirx_unbind,
};

/* Wait for the capture engine, if the device tree has one. */
static int a9_hdmirx_add_master(struct device *dev)
{
	struct component_match *match = NULL;
	struct device_node *np;

	np = of_graph_get_remote_node(dev->of_node, -1, -1);
	if (!np)
		return 0;

	component_match_add_release(dev, &match, component_release_of,
				    component_compare_of, np);

	return component_master_add_with_match(dev, &a9_hdmirx_master_ops, match);
}

static int a9_hdmirx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct video_device *vdev;
	struct a9_hdmirx *rx;
	int ret;

	rx = kzalloc_obj(*rx);
	if (!rx)
		return -ENOMEM;

	rx->dev = dev;
	rx->timings = (struct v4l2_dv_timings)V4L2_DV_BT_CEA_1920X1080P60;
	mutex_init(&rx->lock);
	INIT_DELAYED_WORK(&rx->signal_work, a9_hdmirx_signal_work);

	ret = v4l2_device_register(dev, &rx->v4l2_dev);
	if (ret) {
		mutex_destroy(&rx->lock);
		kfree(rx);
		return ret;
	}
	rx->v4l2_dev.release = a9_hdmirx_release;
	platform_set_drvdata(pdev, rx);

	v4l2_ctrl_handler_init(&rx->hdl, 1);
	rx->power_present = v4l2_ctrl_new_std(&rx->hdl, NULL,
					      V4L2_CID_DV_RX_POWER_PRESENT,
					      0, 1, 0, 0);
	if (rx->hdl.error) {
		ret = rx->hdl.error;
		goto err_put;
	}
	rx->v4l2_dev.ctrl_handler = &rx->hdl;

	ret = a9_hdmirx_init_queue(rx);
	if (ret)
		goto err_put;

	ret = a9_hdmirx_get_resources(pdev, rx);
	if (ret)
		goto err_put;

	if (of_property_present(dev->of_node, "#sound-dai-cells")) {
		rx->audio = a9_hdmirx_audio_create(dev, rx->regs);
		if (IS_ERR(rx->audio)) {
			dev_warn(dev, "no sound: %pe\n", rx->audio);
			rx->audio = NULL;
		}
	}

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err_probe(dev, ret, "cannot start the receiver\n");
		goto err_pm_disable;
	}

	vdev = &rx->vdev;
	strscpy(vdev->name, "a9-hdmirx", sizeof(vdev->name));
	vdev->fops = &a9_hdmirx_fops;
	vdev->ioctl_ops = &a9_hdmirx_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &rx->v4l2_dev;
	vdev->lock = &rx->lock;
	vdev->queue = &rx->queue;
	vdev->vfl_dir = VFL_DIR_RX;
	/* The DV timings ioctls need a capture device, even if it cannot stream. */
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_EDID;
	if (of_graph_is_present(dev->of_node))
		vdev->device_caps |= V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, rx);

	ret = a9_hdmirx_add_master(dev);
	if (ret) {
		dev_err_probe(dev, ret, "cannot wait for the capture engine\n");
		goto err_pm_put;
	}

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err_probe(dev, ret, "cannot register the video device\n");
		goto err_master_del;
	}

	/* The video works without it. */
	a9_hdmirx_audio_register(rx->audio);

	return 0;

err_master_del:
	component_master_del(dev, &a9_hdmirx_master_ops);
err_pm_put:
	pm_runtime_put_sync(dev);
err_pm_disable:
	pm_runtime_disable(dev);
err_put:
	v4l2_device_disconnect(&rx->v4l2_dev);
	v4l2_device_put(&rx->v4l2_dev);
	return ret;
}

static void a9_hdmirx_remove(struct platform_device *pdev)
{
	struct a9_hdmirx *rx = platform_get_drvdata(pdev);

	a9_hdmirx_audio_unregister(rx->audio);
	/* This stops streaming and frees the buffers. */
	component_master_del(&pdev->dev, &a9_hdmirx_master_ops);
	/*
	 * This takes the lock after the node is unregistered, so no ioctl
	 * touches the hardware any more.
	 */
	vb2_video_unregister_device(&rx->vdev);
	v4l2_device_disconnect(&rx->v4l2_dev);

	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);

	/* The handler uses rx, which the last put frees. */
	devm_free_irq(&pdev->dev, rx->irq, rx);
	v4l2_device_put(&rx->v4l2_dev);
}

static const struct of_device_id a9_hdmirx_of_match[] = {
	{ .compatible = "amlogic,a9-hdmirx" },
	{ }
};
MODULE_DEVICE_TABLE(of, a9_hdmirx_of_match);

static struct platform_driver a9_hdmirx_driver = {
	.probe = a9_hdmirx_probe,
	.remove = a9_hdmirx_remove,
	.driver = {
		.name = "a9-hdmirx",
		.of_match_table = a9_hdmirx_of_match,
		.pm = pm_ptr(&a9_hdmirx_pm_ops),
	},
};
module_platform_driver(a9_hdmirx_driver);

MODULE_DESCRIPTION("Amlogic A9 HDMI receiver driver");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
