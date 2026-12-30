// SPDX-License-Identifier: GPL-2.0
/*
 * A V4L2 driver for OmniVision OV5647 cameras.
 *
 * Based on Samsung S5K6AAFX SXGA 1/6" 1.3M CMOS Image Sensor driver
 * Copyright (C) 2011 Sylwester Nawrocki <s.nawrocki@samsung.com>
 *
 * Based on Omnivision OV7670 Camera Driver
 * Copyright (C) 2006-7 Jonathan Corbet <corbet@lwn.net>
 *
 * Copyright (C) 2016, Synopsys, Inc.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of_graph.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-image-sizes.h>
#include <media/v4l2-mediabus.h>

/*
 * From the datasheet, "20ms after PWDN goes low or 20ms after RESETB goes
 * high if reset is inserted after PWDN goes high, host can access sensor's
 * SCCB to initialize sensor."
 */
#define PWDN_ACTIVE_DELAY_MS	20

#define MIPI_CTRL00_CLOCK_LANE_GATE		BIT(5)
#define MIPI_CTRL00_LINE_SYNC_ENABLE		BIT(4)
#define MIPI_CTRL00_BUS_IDLE			BIT(2)
#define MIPI_CTRL00_CLOCK_LANE_DISABLE		BIT(0)

#define OV5647_SW_STANDBY		0x0100
#define OV5647_SW_RESET			0x0103
#define OV5647_REG_CHIPID_H		0x300a
#define OV5647_REG_CHIPID_L		0x300b
#define OV5640_REG_PAD_OUT		0x300d
#define OV5647_REG_EXP_HI		0x3500
#define OV5647_REG_EXP_MID		0x3501
#define OV5647_REG_EXP_LO		0x3502
#define OV5647_REG_AEC_AGC		0x3503
#define OV5647_REG_GAIN_HI		0x350a
#define OV5647_REG_GAIN_LO		0x350b
#define OV5647_REG_VTS_HI		0x380e
#define OV5647_REG_VTS_LO		0x380f
/* BLC CTRL02 (datasheet v1.0 table 7-10): b6 blc_auto_en, b5:0 reset_frame_num */
#define OV5647_REG_BLC_CTRL02		0x4002
#define OV5647_BLC_CTRL02_AUTO_EN	BIT(6)
#define OV5647_BLC_CTRL02_DEFAULT	0x45
/*
 * BLC CTRL05: b4 remove_none_imagedata, b3 blc_man_1_en. With b3 set (the
 * default 0x18) the manual level is MAN0 for every channel, whatever MAN1-3
 * hold; with it clear each channel takes its own (measured: +4/+8/+12/+0 on
 * MAN0-3 lowered B/Gb/Gr/R by 20/37/50/0 codes at 10 bits).
 */
#define OV5647_REG_BLC_CTRL05		0x4005
#define OV5647_BLC_CTRL05_PER_CHANNEL	0x10
/*
 * BLC MAN0-3 (0x400c-0x4013), 16 bits each, high byte first: the black level
 * of B, Gb, Gr and R, used while blc_auto_en is clear. Only bits [9:0] are
 * kept, and the sensor's own estimate in BLACK_LEVEL00-11 (0x402c-0x4033)
 * reads 8x this scale.
 */
#define OV5647_REG_BLC_MAN0		0x400c
/*
 * Group hold (datasheet v1.0 section 6.3, table 4-5): 0x00 starts recording
 * group 0, 0x10 ends it, 0xa0 launches it; up to 16 registers a group.
 */
#define OV5647_REG_GROUP_ACCESS		0x3208
#define OV5647_GROUP0_START		0x00
#define OV5647_GROUP0_END		0x10
#define OV5647_GROUP0_LAUNCH		0xa0
/*
 * BLACK LEVEL (0x4009, blc_blackleveltarget0, default 0x10): the pedestal the
 * sensor leaves under black. 0x58 puts it about 4.5 sigma above 0 for a
 * covered lens at gain 64 in the unbinned modes (sigma 15-17 codes at 10 bits;
 * the binned ones about 11), where 0x10 clips the noise and 0x50 still left
 * about 1.1e-3 of the samples at 0.
 */
#define OV5647_REG_BLC_TARGET		0x4009
#define OV5647_BLC_TARGET		0x58
#define OV5647_REG_FRAME_OFF_NUMBER	0x4202
#define OV5647_REG_PLL_CTRL0		0x3034	/* [3:0] MIPI bit mode: 0x8 8-bit, 0xa 10-bit */
#define OV5647_REG_PLL_MULT		0x3036	/* PLL multiplier: pixel clock and lanes scale with it */
#define OV5647_REG_MIPI_CTRL00		0x4800
/*
 * MIPI CTRL01 bit 7 (OV5647DS table 6-9, "long packet data type manual
 * enable"): 0 labels long packets with the mode's own data type, 1 with
 * MIPI CTRL14 [5:0].  The payload is unchanged.
 */
#define OV5647_REG_MIPI_CTRL01		0x4801
#define MIPI_CTRL01_LONG_DT_MANUAL	BIT(7)
#define OV5647_REG_MIPI_CTRL14		0x4814	/* [7:6] virtual channel, [5:0] manual data type */
#define MIPI_CTRL14_DT_MASK		0x3f
#define OV5647_REG_HS_ZERO_MIN_H	0x4818	/* bits [1:0]: hs_zero_min[9:8], ns */
#define OV5647_REG_HS_ZERO_MIN_L	0x4819	/* hs_zero_min[7:0], ns */
/*
 * Minimum HS-zero, ns.  The default (150 ns + 5 UI) meets the D-PHY minimum
 * but is too short for the Amlogic SM1 CSI-2 receiver, which fails
 * start-of-transmission sync on every lane at 150 and 300 ns and receives
 * cleanly at 500 ns.  A longer HS-zero stays within the specification.
 */
#define OV5647_HS_ZERO_MIN_NS		500
#define OV5647_REG_AWB			0x5001
#define OV5647_REG_ISPCTRL3D		0x503d

#define REG_TERM 0xfffe
#define VAL_TERM 0xfe
#define REG_DLY  0xffff

/* OV5647 native and active pixel array size */
#define OV5647_NATIVE_WIDTH		2624U
#define OV5647_NATIVE_HEIGHT		1956U

#define OV5647_PIXEL_ARRAY_LEFT		16U
#define OV5647_PIXEL_ARRAY_TOP		6U
#define OV5647_PIXEL_ARRAY_WIDTH	2592U
#define OV5647_PIXEL_ARRAY_HEIGHT	1944U

#define OV5647_VBLANK_MIN		24
#define OV5647_VTS_MAX			32767

#define OV5647_EXPOSURE_MIN		4
#define OV5647_EXPOSURE_STEP		1
#define OV5647_EXPOSURE_DEFAULT		1000
#define OV5647_EXPOSURE_MAX		65535

struct regval_list {
	u16 addr;
	u8 data;
};

struct ov5647_mode {
	struct v4l2_mbus_framefmt	format;
	struct v4l2_rect		crop;
	u64				pixel_rate;
	int				hts;
	int				vts;
	const struct regval_list	*reg_list;
	unsigned int			num_regs;
	/* nonzero: written to PLL_CTRL0 (0x3034) after reg_list -- MIPI bit mode */
	u8				pll_ctrl0;
	/* written after reg_list: a mode that is a table plus a few overrides */
	const struct regval_list	*extra_regs;
	unsigned int			num_extra;
};

/*
 * Diagnosis of receivers that mangle some line lengths: with diag_width set,
 * an 8-bit request of exactly that width gets a centred crop of the full
 * array at that width and 1920 lines, on the 2560x1920 mode's timing.
 */
static unsigned int diag_width;
module_param(diag_width, uint, 0644);
MODULE_PARM_DESC(diag_width,
		 "8-bit crop width offered for diagnosis (640-2592, a multiple of 8; 0 = off)");

/* Bring-up: read back and log the MIPI registers after set_mode and stream on */
static bool mipi_debug;
module_param(mipi_debug, bool, 0644);
MODULE_PARM_DESC(mipi_debug, "Log the MIPI registers at each stream start (default 0)");

#define OV5647_DIAG_HEIGHT		1920

struct ov5647 {
	struct v4l2_subdev		sd;
	struct media_pad		pad;
	struct mutex			lock;
	struct clk			*xclk;
	struct gpio_desc		*pwdn;
	bool				clock_ncont;
	/*
	 * DT "libretech,manual-black-level": the manual black level per mode,
	 * gain and channel, and the 0x58 pedestal. Without it the sensor keeps
	 * its own black-level calibration (auto, target 0x10) and the driver
	 * writes none of the BLC registers.
	 */
	bool				manual_blc;
	struct v4l2_ctrl_handler	ctrls;
	const struct ov5647_mode	*mode;
	struct v4l2_ctrl		*pixel_rate;
	struct v4l2_ctrl		*link_freq;
	struct v4l2_ctrl		*hblank;
	struct v4l2_ctrl		*vblank;
	struct v4l2_ctrl		*exposure;
	/* the diag_width crop, built under lock from the 2560x1920 mode */
	struct ov5647_mode		diag_mode;
	struct regval_list		diag_regs[8];
	/*
	 * Data type on the long packets, set by the receiver through
	 * set_frame_desc; 0 sends the mode's own.  A receiver with no RAW10
	 * unpack asks for RAW8 and takes the packed RAW10 payload as bytes.
	 */
	u8				long_pkt_dt;
	/*
	 * Manual black level only: the analogue gain lands a frame after its
	 * write, a launched register group at once. So each gain's MAN0-3
	 * level is held and launched at the next gain write (the one that
	 * comes with the frame the held gain lands on), or by blc_hold_work
	 * 2.5 frame periods on when no write follows. blc_last is the level
	 * the sensor holds. Under lock.
	 */
	struct delayed_work		blc_hold_work;
	int				blc_held[4];
	bool				blc_held_valid;
	int				blc_last[4];
	bool				streaming;
};

static inline struct ov5647 *to_sensor(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov5647, sd);
}

static const char * const ov5647_test_pattern_menu[] = {
	"Disabled",
	"Color Bars",
	"Color Squares",
	"Random Data",
};

static const u8 ov5647_test_pattern_val[] = {
	0x00,	/* Disabled */
	0x80,	/* Color Bars */
	0x82,	/* Color Squares */
	0x81,	/* Random Data */
};

static const struct regval_list sensor_oe_disable_regs[] = {
	{0x3000, 0x00},
	{0x3001, 0x00},
	{0x3002, 0x00},
};

static const struct regval_list sensor_oe_enable_regs[] = {
	{0x3000, 0x0f},
	{0x3001, 0xff},
	{0x3002, 0xe4},
};

static struct regval_list ov5647_2592x1944_10bpp[] = {
	{0x0100, 0x00},
	{0x0103, 0x01},
	{0x3034, 0x1a},
	{0x3035, 0x21},
	{0x3036, 0x69},
	{0x303c, 0x11},
	{0x3106, 0xf5},
	{0x3821, 0x06},
	{0x3820, 0x00},
	{0x3827, 0xec},
	{0x370c, 0x03},
	{0x3612, 0x5b},
	{0x3618, 0x04},
	{0x5000, 0x06},
	{0x5002, 0x41},
	{0x5003, 0x08},
	{0x5a00, 0x08},
	{0x3000, 0x00},
	{0x3001, 0x00},
	{0x3002, 0x00},
	{0x3016, 0x08},
	{0x3017, 0xe0},
	{0x3018, 0x44},
	{0x301c, 0xf8},
	{0x301d, 0xf0},
	{0x3a18, 0x00},
	{0x3a19, 0xf8},
	{0x3c01, 0x80},
	{0x3b07, 0x0c},
	{0x380c, 0x0b},
	{0x380d, 0x1c},
	{0x3814, 0x11},
	{0x3815, 0x11},
	{0x3708, 0x64},
	{0x3709, 0x12},
	{0x3808, 0x0a},
	{0x3809, 0x20},
	{0x380a, 0x07},
	{0x380b, 0x98},
	{0x3800, 0x00},
	{0x3801, 0x00},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x0a},
	{0x3805, 0x3f},
	{0x3806, 0x07},
	{0x3807, 0xa3},
	{0x3811, 0x10},
	{0x3813, 0x06},
	{0x3630, 0x2e},
	{0x3632, 0xe2},
	{0x3633, 0x23},
	{0x3634, 0x44},
	{0x3636, 0x06},
	{0x3620, 0x64},
	{0x3621, 0xe0},
	{0x3600, 0x37},
	{0x3704, 0xa0},
	{0x3703, 0x5a},
	{0x3715, 0x78},
	{0x3717, 0x01},
	{0x3731, 0x02},
	{0x370b, 0x60},
	{0x3705, 0x1a},
	{0x3f05, 0x02},
	{0x3f06, 0x10},
	{0x3f01, 0x0a},
	{0x3a08, 0x01},
	{0x3a09, 0x28},
	{0x3a0a, 0x00},
	{0x3a0b, 0xf6},
	{0x3a0d, 0x08},
	{0x3a0e, 0x06},
	{0x3a0f, 0x58},
	{0x3a10, 0x50},
	{0x3a1b, 0x58},
	{0x3a1e, 0x50},
	{0x3a11, 0x60},
	{0x3a1f, 0x28},
	{0x4001, 0x02},
	{0x4004, 0x04},
	{0x4000, 0x09},
	{0x4837, 0x19},
	{0x4800, 0x24},
	{0x3503, 0x03},
	{0x0100, 0x01},
};

static struct regval_list ov5647_1080p30_10bpp[] = {
	{0x0100, 0x00},
	{0x0103, 0x01},
	{0x3034, 0x1a},
	{0x3035, 0x21},
	{0x3036, 0x62},
	{0x303c, 0x11},
	{0x3106, 0xf5},
	{0x3821, 0x06},
	{0x3820, 0x00},
	{0x3827, 0xec},
	{0x370c, 0x03},
	{0x3612, 0x5b},
	{0x3618, 0x04},
	{0x5000, 0x06},
	{0x5002, 0x41},
	{0x5003, 0x08},
	{0x5a00, 0x08},
	{0x3000, 0x00},
	{0x3001, 0x00},
	{0x3002, 0x00},
	{0x3016, 0x08},
	{0x3017, 0xe0},
	{0x3018, 0x44},
	{0x301c, 0xf8},
	{0x301d, 0xf0},
	{0x3a18, 0x00},
	{0x3a19, 0xf8},
	{0x3c01, 0x80},
	{0x3b07, 0x0c},
	{0x380c, 0x09},
	{0x380d, 0x70},
	{0x3814, 0x11},
	{0x3815, 0x11},
	{0x3708, 0x64},
	{0x3709, 0x12},
	{0x3808, 0x07},
	{0x3809, 0x80},
	{0x380a, 0x04},
	{0x380b, 0x38},
	{0x3800, 0x01},
	{0x3801, 0x5c},
	{0x3802, 0x01},
	{0x3803, 0xb2},
	{0x3804, 0x08},
	{0x3805, 0xe3},
	{0x3806, 0x05},
	{0x3807, 0xf1},
	{0x3811, 0x04},
	{0x3813, 0x02},
	{0x3630, 0x2e},
	{0x3632, 0xe2},
	{0x3633, 0x23},
	{0x3634, 0x44},
	{0x3636, 0x06},
	{0x3620, 0x64},
	{0x3621, 0xe0},
	{0x3600, 0x37},
	{0x3704, 0xa0},
	{0x3703, 0x5a},
	{0x3715, 0x78},
	{0x3717, 0x01},
	{0x3731, 0x02},
	{0x370b, 0x60},
	{0x3705, 0x1a},
	{0x3f05, 0x02},
	{0x3f06, 0x10},
	{0x3f01, 0x0a},
	{0x3a08, 0x01},
	{0x3a09, 0x4b},
	{0x3a0a, 0x01},
	{0x3a0b, 0x13},
	{0x3a0d, 0x04},
	{0x3a0e, 0x03},
	{0x3a0f, 0x58},
	{0x3a10, 0x50},
	{0x3a1b, 0x58},
	{0x3a1e, 0x50},
	{0x3a11, 0x60},
	{0x3a1f, 0x28},
	{0x4001, 0x02},
	{0x4004, 0x04},
	{0x4000, 0x09},
	{0x4837, 0x19},
	{0x4800, 0x34},
	{0x3503, 0x03},
	{0x0100, 0x01},
};

static struct regval_list ov5647_2x2binned_10bpp[] = {
	{0x0100, 0x00},
	{0x0103, 0x01},
	{0x3034, 0x1a},
	{0x3035, 0x21},
	{0x3036, 0x62},
	{0x303c, 0x11},
	{0x3106, 0xf5},
	{0x3827, 0xec},
	{0x370c, 0x03},
	{0x3612, 0x59},
	{0x3618, 0x00},
	{0x5000, 0x06},
	{0x5002, 0x41},
	{0x5003, 0x08},
	{0x5a00, 0x08},
	{0x3000, 0x00},
	{0x3001, 0x00},
	{0x3002, 0x00},
	{0x3016, 0x08},
	{0x3017, 0xe0},
	{0x3018, 0x44},
	{0x301c, 0xf8},
	{0x301d, 0xf0},
	{0x3a18, 0x00},
	{0x3a19, 0xf8},
	{0x3c01, 0x80},
	{0x3b07, 0x0c},
	{0x3800, 0x00},
	{0x3801, 0x00},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x0a},
	{0x3805, 0x3f},
	{0x3806, 0x07},
	{0x3807, 0xa3},
	{0x3808, 0x05},
	{0x3809, 0x10},
	{0x380a, 0x03},
	{0x380b, 0xcc},
	{0x380c, 0x07},
	{0x380d, 0x68},
	{0x3811, 0x0c},
	{0x3813, 0x06},
	{0x3814, 0x31},
	{0x3815, 0x31},
	{0x3630, 0x2e},
	{0x3632, 0xe2},
	{0x3633, 0x23},
	{0x3634, 0x44},
	{0x3636, 0x06},
	{0x3620, 0x64},
	{0x3621, 0xe0},
	{0x3600, 0x37},
	{0x3704, 0xa0},
	{0x3703, 0x5a},
	{0x3715, 0x78},
	{0x3717, 0x01},
	{0x3731, 0x02},
	{0x370b, 0x60},
	{0x3705, 0x1a},
	{0x3f05, 0x02},
	{0x3f06, 0x10},
	{0x3f01, 0x0a},
	{0x3a08, 0x01},
	{0x3a09, 0x28},
	{0x3a0a, 0x00},
	{0x3a0b, 0xf6},
	{0x3a0d, 0x08},
	{0x3a0e, 0x06},
	{0x3a0f, 0x58},
	{0x3a10, 0x50},
	{0x3a1b, 0x58},
	{0x3a1e, 0x50},
	{0x3a11, 0x60},
	{0x3a1f, 0x28},
	{0x4001, 0x02},
	{0x4004, 0x04},
	{0x4000, 0x09},
	{0x4837, 0x16},
	{0x4800, 0x24},
	{0x3503, 0x03},
	{0x3820, 0x41},
	{0x3821, 0x07},
	{0x350a, 0x00},
	{0x350b, 0x10},
	{0x3500, 0x00},
	{0x3501, 0x1a},
	{0x3502, 0xf0},
	{0x3212, 0xa0},
	{0x0100, 0x01},
};

static struct regval_list ov5647_640x480_10bpp[] = {
	{0x0100, 0x00},
	{0x0103, 0x01},
	{0x3035, 0x11},
	{0x3036, 0x46},
	{0x303c, 0x11},
	{0x3821, 0x07},
	{0x3820, 0x41},
	{0x370c, 0x03},
	{0x3612, 0x59},
	{0x3618, 0x00},
	{0x5000, 0x06},
	{0x5003, 0x08},
	{0x5a00, 0x08},
	{0x3000, 0xff},
	{0x3001, 0xff},
	{0x3002, 0xff},
	{0x301d, 0xf0},
	/*
	 * AGC gain ceiling 0x3ff (63.9x), the analogue_gain control's own
	 * maximum; 0x0f8 (15.5x) pinned the AGC in a dim room.
	 */
	{0x3a18, 0x03},
	{0x3a19, 0xff},
	{0x3c01, 0x80},
	{0x3b07, 0x0c},
	{0x380c, 0x07},
	{0x380d, 0x3c},
	{0x3814, 0x35},
	{0x3815, 0x35},
	{0x3708, 0x64},
	{0x3709, 0x52},
	{0x3808, 0x02},
	{0x3809, 0x80},
	{0x380a, 0x01},
	{0x380b, 0xe0},
	{0x3800, 0x00},
	{0x3801, 0x10},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x0a},
	{0x3805, 0x2f},
	{0x3806, 0x07},
	{0x3807, 0x9f},
	{0x3630, 0x2e},
	{0x3632, 0xe2},
	{0x3633, 0x23},
	{0x3634, 0x44},
	{0x3620, 0x64},
	{0x3621, 0xe0},
	{0x3600, 0x37},
	{0x3704, 0xa0},
	{0x3703, 0x5a},
	{0x3715, 0x78},
	{0x3717, 0x01},
	{0x3731, 0x02},
	{0x370b, 0x60},
	{0x3705, 0x1a},
	{0x3f05, 0x02},
	{0x3f06, 0x10},
	{0x3f01, 0x0a},
	{0x3a08, 0x01},
	{0x3a09, 0x2e},
	{0x3a0a, 0x00},
	{0x3a0b, 0xfb},
	/*
	 * AEC band maxima: 8 bands of the 0x12e (60 Hz) and 0xfb (50 Hz)
	 * steps, about 2400 and 2000 lines, so AEC can expose a whole frame
	 * when vertical_blanking lengthens it. 2 and 1 bands held it at 502
	 * lines whatever the frame length.
	 */
	{0x3a0d, 0x08},
	{0x3a0e, 0x08},
	{0x3a0f, 0x58},
	{0x3a10, 0x50},
	{0x3a1b, 0x58},
	{0x3a1e, 0x50},
	{0x3a11, 0x60},
	{0x3a1f, 0x28},
	{0x4001, 0x02},
	{0x4004, 0x02},
	{0x4000, 0x09},
	{0x3000, 0x00},
	{0x3001, 0x00},
	{0x3002, 0x00},
	{0x3017, 0xe0},
	{0x301c, 0xfc},
	{0x3636, 0x06},
	{0x3016, 0x08},
	{0x3827, 0xec},
	{0x3018, 0x44},
	{0x3035, 0x21},
	{0x3106, 0xf5},
	{0x3034, 0x1a},
	{0x301c, 0xf8},
	{0x4800, 0x34},
	{0x3503, 0x03},
	{0x0100, 0x01},
};

/*
 * Centre crops of the full mode: its input window, a smaller ISP output
 * (0x3808-0x380b) moved by the output offset (0x3810-0x3813) so the crop
 * stays centred: X offset 16 + (2592 - w) / 2, Y offset 6 + (1944 - h) / 2.
 */
static const struct regval_list ov5647_2048x1536_crop[] = {
	{0x3808, 0x08}, {0x3809, 0x00},		/* output width 2048 */
	{0x380a, 0x06}, {0x380b, 0x00},		/* output height 1536 */
	{0x3810, 0x01}, {0x3811, 0x20},		/* X offset 288 */
	{0x3812, 0x00}, {0x3813, 0xd2},		/* Y offset 210 */
};

static const struct regval_list ov5647_2560x1920_crop[] = {
	{0x3808, 0x0a}, {0x3809, 0x00},		/* output width 2560 */
	{0x380a, 0x07}, {0x380b, 0x80},		/* output height 1920 */
	{0x3810, 0x00}, {0x3811, 0x20},		/* X offset 32 */
	{0x3812, 0x00}, {0x3813, 0x12},		/* Y offset 18 */
};

static const struct regval_list ov5647_2304x1728_crop[] = {
	{0x3808, 0x09}, {0x3809, 0x00},		/* output width 2304 */
	{0x380a, 0x06}, {0x380b, 0xc0},		/* output height 1728 */
	{0x3810, 0x00}, {0x3811, 0xa0},		/* X offset 160 */
	{0x3812, 0x00}, {0x3813, 0x72},		/* Y offset 114 */
};

/*
 * The 8-bit modes run their 10-bit table's PLL with only the MIPI bit mode
 * changed (PLL_CTRL0 0x3034 = 0x18): the lane rate stays, so 10/8 as many
 * pixels pass.  Measured on an SM1 Solitude: every 8-bit mode's frame rate
 * is 1.25x its 10-bit table's (75.00 against 59.81 fps at 640x480, 36.63
 * against 29.50 at 1920x1080).
 */
#define OV5647_RAW8_RATE(rate10)	((rate10) * 10 / 8)	/* exact for all three */

/*
 * The 8-bit 1080p mode's line.  The 10-bit table's 2416 clocks pass in 0.8 of
 * the time at the 8-bit rate, and a line that short reads out white in the dark:
 * white at 2416 and 2560 clocks, right at 2688 and above (A311D, 109.375 MHz).
 * 3020 clocks keep the 10-bit line's time.
 */
#define OV5647_RAW8_1080P_HTS		3020

static const struct regval_list ov5647_1080p_raw8_line[] = {
	{0x380c, OV5647_RAW8_1080P_HTS >> 8},
	{0x380d, OV5647_RAW8_1080P_HTS & 0xff},
};

/*
 * The link frequencies the tables run at: pixel rate x bits per pixel /
 * (2 lanes x 2, DDR), the same for a 10-bit table and its 8-bit variant.
 */
static const s64 ov5647_link_freqs[] = {
	145832500,	/* 58333000 x 10 / 4: the VGA tables */
	204166750,	/* 81666700 x 10 / 4: 1080p, 2x2 binned */
	218750000,	/* 87500000 x 10 / 4: full, and its crops */
};

static const struct ov5647_mode ov5647_modes[] = {
	/* 2592x1944 full resolution full FOV 10-bit mode. */
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR10_1X10,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 2592,
			.height		= 1944
		},
		.crop = {
			.left		= OV5647_PIXEL_ARRAY_LEFT,
			.top		= OV5647_PIXEL_ARRAY_TOP,
			.width		= 2592,
			.height		= 1944
		},
		.pixel_rate	= 87500000,
		.hts		= 2844,
		.vts		= 0x7b0,
		.reg_list	= ov5647_2592x1944_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2592x1944_10bpp),
	},
	/* 1080p30 10-bit mode. Full resolution centre-cropped down to 1080p. */
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR10_1X10,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 1920,
			.height		= 1080
		},
		.crop = {
			.left		= 348 + OV5647_PIXEL_ARRAY_LEFT,
			.top		= 434 + OV5647_PIXEL_ARRAY_TOP,
			.width		= 1928,
			.height		= 1080,
		},
		.pixel_rate	= 81666700,
		.hts		= 2416,
		.vts		= 0x450,
		.reg_list	= ov5647_1080p30_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_1080p30_10bpp),
	},
	/* 2x2 binned full FOV 10-bit mode. */
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR10_1X10,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 1296,
			.height		= 972
		},
		.crop = {
			.left		= OV5647_PIXEL_ARRAY_LEFT,
			.top		= OV5647_PIXEL_ARRAY_TOP,
			.width		= 2592,
			.height		= 1944,
		},
		.pixel_rate	= 81666700,
		.hts		= 1896,
		.vts		= 0x59b,
		.reg_list	= ov5647_2x2binned_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2x2binned_10bpp),
	},
	/* 10-bit VGA full FOV 60fps. 2x2 binned and subsampled down to VGA. */
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR10_1X10,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 640,
			.height		= 480
		},
		.crop = {
			.left		= 16 + OV5647_PIXEL_ARRAY_LEFT,
			.top		= OV5647_PIXEL_ARRAY_TOP,
			.width		= 2560,
			.height		= 1920,
		},
		.pixel_rate	= 58333000,
		.hts		= 1852,
		.vts		= 0x1f8,
		.reg_list	= ov5647_640x480_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_640x480_10bpp)
	},
	/*
	 * No YUV mode: the OV5647 outputs RAW only.  A "YUV422" table here
	 * (0x4300 = 0x30) streamed Bayer bytes under the YUYV label: its colour
	 * bars read Y = U = V per bar (255, 127.5, 0), with U = 255 on white.
	 */
	/*
	 * 8-bit VGA: the 10-bit VGA mode with PLL_CTRL0 (0x3034) bit mode
	 * 0x8 (8-bit MIPI) instead of 0xa, so each pixel is one RAW8 byte.
	 * BGGR, as the 10-bit modes: in the colour bars the yellow bar is dark
	 * only at (0,0) (blue) and the cyan bar only at (1,1) (red), in the
	 * 8-bit and 10-bit VGA and the 8-bit binned mode alike, on an SM1
	 * Solitude with its capture in stream byte order.
	 */
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR8_1X8,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 640,
			.height		= 480
		},
		.crop = {
			.left		= 16 + OV5647_PIXEL_ARRAY_LEFT,
			.top		= OV5647_PIXEL_ARRAY_TOP,
			.width		= 2560,
			.height		= 1920,
		},
		.pixel_rate	= OV5647_RAW8_RATE(58333000),
		.hts		= 1852,
		.vts		= 0x1f8,
		.reg_list	= ov5647_640x480_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_640x480_10bpp),
		.pll_ctrl0	= 0x18,
	},
	/*
	 * 8-bit variants of the full, 1080p and 2x2-binned modes, as the 8-bit
	 * VGA: the 10-bit tables with PLL_CTRL0 bit mode 0x8, at the tables'
	 * own rates.  All BGGR (see the 8-bit VGA).
	 */
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR8_1X8,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 2592,
			.height		= 1944
		},
		.crop = {
			.left		= OV5647_PIXEL_ARRAY_LEFT,
			.top		= OV5647_PIXEL_ARRAY_TOP,
			.width		= 2592,
			.height		= 1944
		},
		.pixel_rate	= OV5647_RAW8_RATE(87500000),
		.hts		= 2844,
		.vts		= 0x7b0,
		.reg_list	= ov5647_2592x1944_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2592x1944_10bpp),
		.pll_ctrl0	= 0x18,
	},
	/* Centre crops of the full mode, same timing (see the crop tables). */
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR8_1X8,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 2560,
			.height		= 1920
		},
		.crop = {
			.left		= 16 + OV5647_PIXEL_ARRAY_LEFT,
			.top		= 12 + OV5647_PIXEL_ARRAY_TOP,
			.width		= 2560,
			.height		= 1920
		},
		.pixel_rate	= OV5647_RAW8_RATE(87500000),
		.hts		= 2844,
		.vts		= 0x7b0,
		.reg_list	= ov5647_2592x1944_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2592x1944_10bpp),
		.pll_ctrl0	= 0x18,
		.extra_regs	= ov5647_2560x1920_crop,
		.num_extra	= ARRAY_SIZE(ov5647_2560x1920_crop),
	},
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR8_1X8,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 2304,
			.height		= 1728
		},
		.crop = {
			.left		= 144 + OV5647_PIXEL_ARRAY_LEFT,
			.top		= 108 + OV5647_PIXEL_ARRAY_TOP,
			.width		= 2304,
			.height		= 1728
		},
		.pixel_rate	= OV5647_RAW8_RATE(87500000),
		.hts		= 2844,
		.vts		= 0x7b0,
		.reg_list	= ov5647_2592x1944_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2592x1944_10bpp),
		.pll_ctrl0	= 0x18,
		.extra_regs	= ov5647_2304x1728_crop,
		.num_extra	= ARRAY_SIZE(ov5647_2304x1728_crop),
	},
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR8_1X8,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 2048,
			.height		= 1536
		},
		.crop = {
			.left		= 272 + OV5647_PIXEL_ARRAY_LEFT,
			.top		= 204 + OV5647_PIXEL_ARRAY_TOP,
			.width		= 2048,
			.height		= 1536
		},
		.pixel_rate	= OV5647_RAW8_RATE(87500000),
		.hts		= 2844,
		.vts		= 0x7b0,
		.reg_list	= ov5647_2592x1944_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2592x1944_10bpp),
		.pll_ctrl0	= 0x18,
		.extra_regs	= ov5647_2048x1536_crop,
		.num_extra	= ARRAY_SIZE(ov5647_2048x1536_crop),
	},
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR8_1X8,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 1920,
			.height		= 1080
		},
		.crop = {
			.left		= 348 + OV5647_PIXEL_ARRAY_LEFT,
			.top		= 434 + OV5647_PIXEL_ARRAY_TOP,
			.width		= 1928,
			.height		= 1080,
		},
		.pixel_rate	= OV5647_RAW8_RATE(81666700),
		.hts		= OV5647_RAW8_1080P_HTS,
		.vts		= 0x450,
		.reg_list	= ov5647_1080p30_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_1080p30_10bpp),
		.pll_ctrl0	= 0x18,
		.extra_regs	= ov5647_1080p_raw8_line,
		.num_extra	= ARRAY_SIZE(ov5647_1080p_raw8_line),
	},
	{
		.format = {
			.code		= MEDIA_BUS_FMT_SBGGR8_1X8,
			.colorspace	= V4L2_COLORSPACE_RAW,
			.field		= V4L2_FIELD_NONE,
			.width		= 1296,
			.height		= 972
		},
		.crop = {
			.left		= OV5647_PIXEL_ARRAY_LEFT,
			.top		= OV5647_PIXEL_ARRAY_TOP,
			.width		= 2592,
			.height		= 1944,
		},
		.pixel_rate	= OV5647_RAW8_RATE(81666700),
		.hts		= 1896,
		.vts		= 0x59b,
		.reg_list	= ov5647_2x2binned_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2x2binned_10bpp),
		.pll_ctrl0	= 0x18,
	},
};

/* Default sensor mode is 640x480 10bpp Bayer */
#define OV5647_DEFAULT_MODE	(&ov5647_modes[3])
#define OV5647_DEFAULT_FORMAT	(ov5647_modes[3].format)

static int ov5647_write16(struct v4l2_subdev *sd, u16 reg, u16 val)
{
	unsigned char data[4] = { reg >> 8, reg & 0xff, val >> 8, val & 0xff};
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret;

	ret = i2c_master_send(client, data, 4);
	if (ret < 0) {
		dev_dbg(&client->dev, "%s: i2c write error, reg: %x\n",
			__func__, reg);
		return ret;
	}

	return 0;
}

static int ov5647_write(struct v4l2_subdev *sd, u16 reg, u8 val)
{
	unsigned char data[3] = { reg >> 8, reg & 0xff, val};
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret;

	ret = i2c_master_send(client, data, 3);
	if (ret < 0) {
		dev_dbg(&client->dev, "%s: i2c write error, reg: %x\n",
				__func__, reg);
		return ret;
	}

	return 0;
}

static int ov5647_read(struct v4l2_subdev *sd, u16 reg, u8 *val)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	u8 buf[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msg[2];
	int ret;

	msg[0].addr = client->addr;
	msg[0].flags = client->flags;
	msg[0].buf = buf;
	msg[0].len = sizeof(buf);

	msg[1].addr = client->addr;
	msg[1].flags = client->flags | I2C_M_RD;
	msg[1].buf = buf;
	msg[1].len = 1;

	ret = i2c_transfer(client->adapter, msg, 2);
	if (ret != 2) {
		dev_err(&client->dev, "%s: i2c read error, reg: %x = %d\n",
			__func__, reg, ret);
		return ret >= 0 ? -EINVAL : ret;
	}

	*val = buf[0];

	return 0;
}

static int ov5647_write_array(struct v4l2_subdev *sd,
			      const struct regval_list *regs, int array_size)
{
	int i, ret;

	for (i = 0; i < array_size; i++) {
		ret = ov5647_write(sd, regs[i].addr, regs[i].data);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int ov5647_set_virtual_channel(struct v4l2_subdev *sd, int channel)
{
	u8 channel_id;
	int ret;

	ret = ov5647_read(sd, OV5647_REG_MIPI_CTRL14, &channel_id);
	if (ret < 0)
		return ret;

	channel_id &= ~(3 << 6);

	return ov5647_write(sd, OV5647_REG_MIPI_CTRL14,
			    channel_id | (channel << 6));
}

/* dt 0: the mode's own data type; otherwise label long packets with dt */
static int ov5647_set_long_pkt_dt(struct v4l2_subdev *sd, u8 dt)
{
	u8 ctrl01, ctrl14;
	int ret;

	ret = ov5647_read(sd, OV5647_REG_MIPI_CTRL01, &ctrl01);
	if (!ret)
		ret = ov5647_read(sd, OV5647_REG_MIPI_CTRL14, &ctrl14);
	if (ret < 0)
		return ret;

	if (dt) {
		ctrl14 = (ctrl14 & ~MIPI_CTRL14_DT_MASK) | (dt & MIPI_CTRL14_DT_MASK);
		ret = ov5647_write(sd, OV5647_REG_MIPI_CTRL14, ctrl14);
		if (ret < 0)
			return ret;
		ctrl01 |= MIPI_CTRL01_LONG_DT_MANUAL;
	} else {
		ctrl01 &= ~MIPI_CTRL01_LONG_DT_MANUAL;
	}

	return ov5647_write(sd, OV5647_REG_MIPI_CTRL01, ctrl01);
}

static int ov5647_set_mode(struct v4l2_subdev *sd)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct ov5647 *sensor = to_sensor(sd);
	u8 resetval, rdval;
	int ret;

	ret = ov5647_read(sd, OV5647_SW_STANDBY, &rdval);
	if (ret < 0)
		return ret;

	ret = ov5647_write_array(sd, sensor->mode->reg_list,
				 sensor->mode->num_regs);
	if (ret < 0) {
		dev_err(&client->dev, "write sensor default regs error\n");
		return ret;
	}

	if (sensor->mode->pll_ctrl0) {
		ret = ov5647_write(sd, OV5647_REG_PLL_CTRL0, sensor->mode->pll_ctrl0);
		if (ret < 0)
			return ret;
	}


	if (sensor->mode->extra_regs) {
		ret = ov5647_write_array(sd, sensor->mode->extra_regs,
					 sensor->mode->num_extra);
		if (ret < 0)
			return ret;
	}

	/*
	 * With the manual black level selected in DT: the black level from the
	 * gain (ov5647_blc_levels(), written with each gain), not the
	 * sensor's once-per-stream estimate. Otherwise the sensor's defaults.
	 */
	if (sensor->manual_blc) {
		ret = ov5647_write(sd, OV5647_REG_BLC_CTRL02,
				   OV5647_BLC_CTRL02_DEFAULT &
				   ~OV5647_BLC_CTRL02_AUTO_EN);
		if (!ret)
			ret = ov5647_write(sd, OV5647_REG_BLC_CTRL05,
					   OV5647_BLC_CTRL05_PER_CHANNEL);
		if (!ret)
			ret = ov5647_write(sd, OV5647_REG_BLC_TARGET,
					   OV5647_BLC_TARGET);
		if (ret < 0)
			return ret;
	}

	ret = ov5647_set_virtual_channel(sd, 0);
	if (ret < 0)
		return ret;

	ret = ov5647_read(sd, OV5647_SW_STANDBY, &resetval);
	if (ret < 0)
		return ret;

	if (!(resetval & 0x01)) {
		dev_err(&client->dev, "Device was in SW standby");
		ret = ov5647_write(sd, OV5647_SW_STANDBY, 0x01);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static void ov5647_dump_mipi_regs(struct v4l2_subdev *sd, const char *tag)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	u8 v;

	if (!mipi_debug)
		return;

	dev_info(&client->dev, "=== OV5647 MIPI debug [%s] ===\n", tag);

	/* Streaming / power state */
	ov5647_read(sd, 0x0100, &v);
	dev_info(&client->dev, "  0x0100 STREAM_ON = 0x%02x\n", v);
	ov5647_read(sd, 0x300d, &v);
	dev_info(&client->dev, "  0x300D PAD_OUT   = 0x%02x\n", v);

	/* Block enables */
	ov5647_read(sd, 0x3000, &v);
	dev_info(&client->dev, "  0x3000 BLK_EN0   = 0x%02x\n", v);
	ov5647_read(sd, 0x3001, &v);
	dev_info(&client->dev, "  0x3001 BLK_EN1   = 0x%02x\n", v);
	ov5647_read(sd, 0x3002, &v);
	dev_info(&client->dev, "  0x3002 BLK_EN2   = 0x%02x\n", v);

	/* MIPI PHY config */
	ov5647_read(sd, 0x3016, &v);
	dev_info(&client->dev, "  0x3016 MIPI_PHY  = 0x%02x (bit3=pad_en)\n", v);
	ov5647_read(sd, 0x3017, &v);
	dev_info(&client->dev, "  0x3017 MIPI_PHY  = 0x%02x (vcm|lptx|ihalf)\n", v);
	ov5647_read(sd, 0x3018, &v);
	dev_info(&client->dev, "  0x3018 MIPI_SC   = 0x%02x (0x44=2lane MIPI on)\n", v);

	/* PLL */
	ov5647_read(sd, 0x3034, &v);
	dev_info(&client->dev, "  0x3034 PLL_CTRL0 = 0x%02x (bit_mode)\n", v);
	ov5647_read(sd, 0x3036, &v);
	dev_info(&client->dev, "  0x3036 PLL_MULT  = 0x%02x\n", v);

	/* MIPI TX */
	ov5647_read(sd, 0x4800, &v);
	dev_info(&client->dev, "  0x4800 MIPI_CTRL = 0x%02x\n", v);
	ov5647_read(sd, 0x4805, &v);
	dev_info(&client->dev, "  0x4805 LANE_DIS  = 0x%02x\n", v);
	ov5647_read(sd, 0x4837, &v);
	dev_info(&client->dev, "  0x4837 PCLK_PER  = 0x%02x\n", v);

	/* Frame control */
	ov5647_read(sd, 0x4202, &v);
	dev_info(&client->dev, "  0x4202 FRM_OFF   = 0x%02x (0=output on)\n", v);

	/* MIPI status (LP TX only, NOT HS indicator) */
	ov5647_read(sd, 0x4865, &v);
	dev_info(&client->dev, "  0x4865 MIPI_ST   = 0x%02x (LP TX status)\n", v);
}

static int ov5647_stream_on(struct v4l2_subdev *sd)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct ov5647 *sensor = to_sensor(sd);
	u8 val = MIPI_CTRL00_BUS_IDLE;
	int ret;

	ret = ov5647_set_mode(sd);
	if (ret) {
		dev_err(&client->dev, "Failed to program sensor mode: %d\n", ret);
		return ret;
	}

	/*
	 * The mode table ends by leaving software standby, and the MIPI timing
	 * takes effect when streaming starts: stop, set HS-zero, restart.
	 */
	ret = ov5647_write(sd, OV5647_SW_STANDBY, 0x00);
	if (!ret)
		ret = ov5647_write(sd, OV5647_REG_HS_ZERO_MIN_H,
				   (OV5647_HS_ZERO_MIN_NS >> 8) & 0x03);
	if (!ret)
		ret = ov5647_write(sd, OV5647_REG_HS_ZERO_MIN_L,
				   OV5647_HS_ZERO_MIN_NS & 0xff);
	if (!ret)
		ret = ov5647_set_long_pkt_dt(sd, sensor->long_pkt_dt);
	if (!ret)
		ret = ov5647_write(sd, OV5647_SW_STANDBY, 0x01);
	if (ret < 0)
		return ret;

	ov5647_dump_mipi_regs(sd, "after set_mode");

	/* Apply customized values from user when stream starts. */
	ret =  __v4l2_ctrl_handler_setup(sd->ctrl_handler);
	if (ret)
		return ret;

	if (sensor->clock_ncont)
		val |= MIPI_CTRL00_CLOCK_LANE_GATE |
		       MIPI_CTRL00_LINE_SYNC_ENABLE;

	ret = ov5647_write(sd, OV5647_REG_MIPI_CTRL00, val);
	if (ret < 0)
		return ret;

	ret = ov5647_write(sd, OV5647_REG_FRAME_OFF_NUMBER, 0x00);
	if (ret < 0)
		return ret;

	ret = ov5647_write(sd, OV5640_REG_PAD_OUT, 0x00);
	if (ret < 0)
		return ret;

	ov5647_dump_mipi_regs(sd, "after stream_on");
	return 0;
}

static int ov5647_stream_off(struct v4l2_subdev *sd)
{
	int ret;

	ret = ov5647_write(sd, OV5647_REG_MIPI_CTRL00,
			   MIPI_CTRL00_CLOCK_LANE_GATE | MIPI_CTRL00_BUS_IDLE |
			   MIPI_CTRL00_CLOCK_LANE_DISABLE);
	if (ret < 0)
		return ret;

	ret = ov5647_write(sd, OV5647_REG_FRAME_OFF_NUMBER, 0x0f);
	if (ret < 0)
		return ret;

	return ov5647_write(sd, OV5640_REG_PAD_OUT, 0x01);
}

static int ov5647_power_on(struct device *dev)
{
	struct ov5647 *sensor = dev_get_drvdata(dev);
	int ret, i;

	dev_dbg(dev, "OV5647 power on\n");

	ret = clk_prepare_enable(sensor->xclk);
	if (ret < 0) {
		dev_err(dev, "clk prepare enable failed\n");
		return ret;
	}

	if (sensor->pwdn) {
		gpiod_set_value_cansleep(sensor->pwdn, 0);
		msleep(PWDN_ACTIVE_DELAY_MS);
	}

	/*
	 * After PWDN deassert, the sensor may need several attempts
	 * before its I2C slave is ready. Retry with increasing delays.
	 */
	for (i = 0; i < 5; i++) {
		ret = ov5647_write_array(&sensor->sd, sensor_oe_enable_regs,
					 ARRAY_SIZE(sensor_oe_enable_regs));
		if (ret >= 0)
			break;
		msleep(10);
	}
	if (ret < 0) {
		dev_err(dev, "write sensor_oe_enable_regs error\n");
		goto error_clk_disable;
	}

	/* Stream off to coax lanes into LP-11 state. */
	ret = ov5647_stream_off(&sensor->sd);
	if (ret < 0) {
		dev_err(dev, "camera not available, check power\n");
		goto error_clk_disable;
	}

	return 0;

error_clk_disable:
	clk_disable_unprepare(sensor->xclk);
	gpiod_set_value_cansleep(sensor->pwdn, 1);

	return ret;
}

static int ov5647_power_off(struct device *dev)
{
	struct ov5647 *sensor = dev_get_drvdata(dev);
	u8 rdval;
	int ret;

	dev_dbg(dev, "OV5647 power off\n");

	ret = ov5647_write_array(&sensor->sd, sensor_oe_disable_regs,
				 ARRAY_SIZE(sensor_oe_disable_regs));
	if (ret < 0)
		dev_dbg(dev, "disable oe failed\n");

	/* Enter software standby */
	ret = ov5647_read(&sensor->sd, OV5647_SW_STANDBY, &rdval);
	if (ret < 0)
		dev_dbg(dev, "software standby failed\n");

	rdval &= ~0x01;
	ret = ov5647_write(&sensor->sd, OV5647_SW_STANDBY, rdval);
	if (ret < 0)
		dev_dbg(dev, "software standby failed\n");

	clk_disable_unprepare(sensor->xclk);
	gpiod_set_value_cansleep(sensor->pwdn, 1);

	return 0;
}

#ifdef CONFIG_VIDEO_ADV_DEBUG
static int ov5647_sensor_get_register(struct v4l2_subdev *sd,
				      struct v4l2_dbg_register *reg)
{
	int ret;
	u8 val;

	ret = ov5647_read(sd, reg->reg & 0xff, &val);
	if (ret < 0)
		return ret;

	reg->val = val;
	reg->size = 1;

	return 0;
}

static int ov5647_sensor_set_register(struct v4l2_subdev *sd,
				      const struct v4l2_dbg_register *reg)
{
	return ov5647_write(sd, reg->reg & 0xff, reg->val & 0xff);
}
#endif

/* Subdev core operations registration */
static const struct v4l2_subdev_core_ops ov5647_subdev_core_ops = {
	.subscribe_event	= v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event	= v4l2_event_subdev_unsubscribe,
#ifdef CONFIG_VIDEO_ADV_DEBUG
	.g_register		= ov5647_sensor_get_register,
	.s_register		= ov5647_sensor_set_register,
#endif
};

static const struct v4l2_rect *
__ov5647_get_pad_crop(struct ov5647 *ov5647,
		      struct v4l2_subdev_state *sd_state,
		      unsigned int pad, enum v4l2_subdev_format_whence which)
{
	switch (which) {
	case V4L2_SUBDEV_FORMAT_TRY:
		return v4l2_subdev_state_get_crop(sd_state, pad);
	case V4L2_SUBDEV_FORMAT_ACTIVE:
		return &ov5647->mode->crop;
	}

	return NULL;
}

static int ov5647_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct ov5647 *sensor = to_sensor(sd);
	int ret;

	/* no held black level past the stream (the work takes the lock) */
	if (!enable && sensor->manual_blc)
		cancel_delayed_work_sync(&sensor->blc_hold_work);

	mutex_lock(&sensor->lock);

	if (enable) {
		sensor->blc_held_valid = false;
		ret = pm_runtime_resume_and_get(&client->dev);
		if (ret < 0)
			goto error_unlock;

		ret = ov5647_stream_on(sd);
		if (ret < 0) {
			dev_err(&client->dev, "stream start failed: %d\n", ret);
			goto error_pm;
		}
		sensor->streaming = true;
	} else {
		sensor->streaming = false;
		sensor->blc_held_valid = false;
		ret = ov5647_stream_off(sd);
		if (ret < 0) {
			dev_err(&client->dev, "stream stop failed: %d\n", ret);
			goto error_pm;
		}
		pm_runtime_put(&client->dev);
	}

	mutex_unlock(&sensor->lock);

	return 0;

error_pm:
	pm_runtime_put(&client->dev);
error_unlock:
	mutex_unlock(&sensor->lock);

	return ret;
}

static const struct v4l2_subdev_video_ops ov5647_subdev_video_ops = {
	.s_stream =		ov5647_s_stream,
};

/*
 * Mode lookup key: the four Bayer orders of one depth are one class (the
 * sensor has one CFA order, returned in fmt), others themselves.
 */
static u32 ov5647_code_class(u32 code)
{
	switch (code) {
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SRGGB8_1X8:
		return MEDIA_BUS_FMT_SBGGR8_1X8;
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		return MEDIA_BUS_FMT_SBGGR10_1X10;
	default:
		return code;
	}
}

static const u32 ov5647_mbus_codes[] = {
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SBGGR8_1X8,
};

static int ov5647_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(ov5647_mbus_codes))
		return -EINVAL;

	code->code = ov5647_mbus_codes[code->index];

	return 0;
}

static int ov5647_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	const struct v4l2_mbus_framefmt *fmt;
	unsigned int i, n = fse->index;

	/*
	 * Find modes matching the requested mbus code (any 8-bit order for
	 * 8-bit).  fse->index is the caller's and stays as passed: a caller
	 * stepping it (index++ until -EINVAL) looped forever when it came back
	 * as 0.
	 */
	for (i = 0; i < ARRAY_SIZE(ov5647_modes); i++) {
		if (ov5647_code_class(ov5647_modes[i].format.code) !=
		    ov5647_code_class(fse->code))
			continue;
		if (n-- == 0) {
			fmt = &ov5647_modes[i].format;
			fse->min_width = fmt->width;
			fse->max_width = fmt->width;
			fse->min_height = fmt->height;
			fse->max_height = fmt->height;
			return 0;
		}
	}

	return -EINVAL;
}

static int ov5647_get_pad_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *sd_state,
			      struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *fmt = &format->format;
	const struct v4l2_mbus_framefmt *sensor_format;
	struct ov5647 *sensor = to_sensor(sd);

	mutex_lock(&sensor->lock);
	switch (format->which) {
	case V4L2_SUBDEV_FORMAT_TRY:
		sensor_format = v4l2_subdev_state_get_format(sd_state,
							     format->pad);
		break;
	default:
		sensor_format = &sensor->mode->format;
		break;
	}

	*fmt = *sensor_format;
	mutex_unlock(&sensor->lock);

	return 0;
}

/* The mode's entry in ov5647_link_freqs[] */
static unsigned int ov5647_link_freq_index(const struct ov5647_mode *mode)
{
	unsigned int bpp = ov5647_code_class(mode->format.code) ==
			   MEDIA_BUS_FMT_SBGGR8_1X8 ? 8 : 10;
	s64 freq = div_u64(mode->pixel_rate * bpp, 4);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ov5647_link_freqs); i++)
		if (ov5647_link_freqs[i] == freq)
			return i;
	return 0;
}

static int ov5647_set_pad_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *sd_state,
			      struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *fmt = &format->format;
	struct ov5647 *sensor = to_sensor(sd);
	const struct ov5647_mode *mode;
	const struct ov5647_mode *best = NULL;
	int best_dist = INT_MAX;
	unsigned int i;

	/*
	 * Find the nearest mode matching the requested mbus code; any 8-bit
	 * Bayer code selects the 8-bit mode (the sensor has one CFA order,
	 * returned in fmt).  If no modes match the code, fall back to the
	 * default mode.
	 */
	for (i = 0; i < ARRAY_SIZE(ov5647_modes); i++) {
		int dist;

		if (ov5647_code_class(ov5647_modes[i].format.code) !=
		    ov5647_code_class(fmt->code))
			continue;

		dist = abs(ov5647_modes[i].format.width - fmt->width)
		     + abs(ov5647_modes[i].format.height - fmt->height);
		if (dist < best_dist) {
			best_dist = dist;
			best = &ov5647_modes[i];
		}
	}
	mode = best ? best : OV5647_DEFAULT_MODE;

	/* diag_width: the same timing as the 2560x1920 crop, another width */
	if (diag_width >= 640 && diag_width <= OV5647_PIXEL_ARRAY_WIDTH &&
	    !(diag_width % 8) && fmt->width == diag_width && best &&
	    best->pll_ctrl0) {
		const struct ov5647_mode *base = NULL;

		for (i = 0; i < ARRAY_SIZE(ov5647_modes); i++)
			if (ov5647_modes[i].pll_ctrl0 &&
			    ov5647_modes[i].format.width == 2560)
				base = &ov5647_modes[i];
		if (base) {
			unsigned int w = diag_width, h = OV5647_DIAG_HEIGHT;
			unsigned int xoff = 16 + (OV5647_PIXEL_ARRAY_WIDTH - w) / 2;
			unsigned int yoff = 6 + (1944 - h) / 2;
			struct regval_list *r = sensor->diag_regs;

			mutex_lock(&sensor->lock);
			sensor->diag_mode = *base;
			sensor->diag_mode.format.width = w;
			sensor->diag_mode.format.height = h;
			sensor->diag_mode.crop.left = xoff + OV5647_PIXEL_ARRAY_LEFT;
			sensor->diag_mode.crop.top = yoff + OV5647_PIXEL_ARRAY_TOP;
			sensor->diag_mode.crop.width = w;
			sensor->diag_mode.crop.height = h;
			r[0] = (struct regval_list){ 0x3808, w >> 8 };
			r[1] = (struct regval_list){ 0x3809, w & 0xff };
			r[2] = (struct regval_list){ 0x380a, h >> 8 };
			r[3] = (struct regval_list){ 0x380b, h & 0xff };
			r[4] = (struct regval_list){ 0x3810, xoff >> 8 };
			r[5] = (struct regval_list){ 0x3811, xoff & 0xff };
			r[6] = (struct regval_list){ 0x3812, yoff >> 8 };
			r[7] = (struct regval_list){ 0x3813, yoff & 0xff };
			sensor->diag_mode.extra_regs = sensor->diag_regs;
			sensor->diag_mode.num_extra = ARRAY_SIZE(sensor->diag_regs);
			mutex_unlock(&sensor->lock);
			mode = &sensor->diag_mode;
		}
	}

	{
		struct i2c_client *client = v4l2_get_subdevdata(sd);
		dev_dbg(&client->dev,
			"set_pad_fmt: req code=0x%x %ux%u -> mode code=0x%x %ux%u\n",
			fmt->code, fmt->width, fmt->height,
			mode->format.code, mode->format.width, mode->format.height);
	}

	/* Update the sensor mode and apply at it at streamon time. */
	mutex_lock(&sensor->lock);
	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		*v4l2_subdev_state_get_format(sd_state, format->pad) = mode->format;
	} else {
		int exposure_max, exposure_def;
		int hblank, vblank;

		sensor->mode = mode;
		__v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate,
					 mode->pixel_rate, 1, mode->pixel_rate);
		__v4l2_ctrl_s_ctrl(sensor->link_freq,
				   ov5647_link_freq_index(mode));

		hblank = mode->hts - mode->format.width;
		__v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1,
					 hblank);

		vblank = mode->vts - mode->format.height;
		__v4l2_ctrl_modify_range(sensor->vblank, OV5647_VBLANK_MIN,
					 OV5647_VTS_MAX - mode->format.height,
					 1, vblank);
		__v4l2_ctrl_s_ctrl(sensor->vblank, vblank);

		exposure_max = mode->vts - 4;
		exposure_def = min(exposure_max, OV5647_EXPOSURE_DEFAULT);
		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum,
					 exposure_max, sensor->exposure->step,
					 exposure_def);
	}
	*fmt = mode->format;
	mutex_unlock(&sensor->lock);

	return 0;
}

static int ov5647_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP: {
		struct ov5647 *sensor = to_sensor(sd);

		mutex_lock(&sensor->lock);
		sel->r = *__ov5647_get_pad_crop(sensor, sd_state, sel->pad,
						sel->which);
		mutex_unlock(&sensor->lock);

		return 0;
	}

	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = OV5647_NATIVE_WIDTH;
		sel->r.height = OV5647_NATIVE_HEIGHT;

		return 0;

	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.top = OV5647_PIXEL_ARRAY_TOP;
		sel->r.left = OV5647_PIXEL_ARRAY_LEFT;
		sel->r.width = OV5647_PIXEL_ARRAY_WIDTH;
		sel->r.height = OV5647_PIXEL_ARRAY_HEIGHT;

		return 0;
	}

	return -EINVAL;
}

/* The CSI-2 data type the active mode sends by its own label */
static u8 ov5647_native_dt(const struct ov5647_mode *mode)
{
	switch (mode->format.code) {
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		return MIPI_CSI2_DT_RAW10;
	default:
		return MIPI_CSI2_DT_RAW8;
	}
}

static void ov5647_fill_frame_desc(struct ov5647 *sensor,
				   struct v4l2_mbus_frame_desc *fd)
{
	memset(fd, 0, sizeof(*fd));
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0].stream = 0;
	fd->entry[0].pixelcode = sensor->mode->format.code;
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = sensor->long_pkt_dt ? :
				   ov5647_native_dt(sensor->mode);
}

static int ov5647_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct ov5647 *sensor = to_sensor(sd);

	mutex_lock(&sensor->lock);
	ov5647_fill_frame_desc(sensor, fd);
	mutex_unlock(&sensor->lock);

	return 0;
}

/*
 * The receiver may ask for the long packets to carry another data type.  The
 * one relabelling offered is RAW10 as RAW8, for a receiver that has no RAW10
 * unpack and takes the packed payload as bytes (Amlogic SM1).  Asking for the
 * mode's own type, or 0, restores it.  fd returns what will be sent.
 */
static int ov5647_set_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct ov5647 *sensor = to_sensor(sd);
	u8 want, native;

	if (fd->type != V4L2_MBUS_FRAME_DESC_TYPE_CSI2 || !fd->num_entries)
		return -EINVAL;

	mutex_lock(&sensor->lock);
	want = fd->entry[0].bus.csi2.dt;
	native = ov5647_native_dt(sensor->mode);
	if (!want || want == native)
		sensor->long_pkt_dt = 0;
	else if (want == MIPI_CSI2_DT_RAW8 && native == MIPI_CSI2_DT_RAW10)
		sensor->long_pkt_dt = MIPI_CSI2_DT_RAW8;
	ov5647_fill_frame_desc(sensor, fd);
	mutex_unlock(&sensor->lock);

	return 0;
}

static const struct v4l2_subdev_pad_ops ov5647_subdev_pad_ops = {
	.enum_mbus_code		= ov5647_enum_mbus_code,
	.enum_frame_size	= ov5647_enum_frame_size,
	.set_fmt		= ov5647_set_pad_fmt,
	.get_fmt		= ov5647_get_pad_fmt,
	.get_selection		= ov5647_get_selection,
	.get_frame_desc		= ov5647_get_frame_desc,
	.set_frame_desc		= ov5647_set_frame_desc,
};

static const struct v4l2_subdev_ops ov5647_subdev_ops = {
	.core		= &ov5647_subdev_core_ops,
	.video		= &ov5647_subdev_video_ops,
	.pad		= &ov5647_subdev_pad_ops,
};

static int ov5647_detect(struct v4l2_subdev *sd)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	u8 read;
	int ret;

	ret = ov5647_write(sd, OV5647_SW_RESET, 0x01);
	if (ret < 0)
		return ret;

	ret = ov5647_read(sd, OV5647_REG_CHIPID_H, &read);
	if (ret < 0)
		return ret;

	if (read != 0x56) {
		dev_err(&client->dev, "ID High expected 0x56 got %x", read);
		return -ENODEV;
	}

	ret = ov5647_read(sd, OV5647_REG_CHIPID_L, &read);
	if (ret < 0)
		return ret;

	if (read != 0x47) {
		dev_err(&client->dev, "ID Low expected 0x47 got %x", read);
		return -ENODEV;
	}

	return ov5647_write(sd, OV5647_SW_RESET, 0x00);
}

static int ov5647_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct v4l2_mbus_framefmt *format =
				v4l2_subdev_state_get_format(fh->state, 0);
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(fh->state, 0);

	crop->left = OV5647_PIXEL_ARRAY_LEFT;
	crop->top = OV5647_PIXEL_ARRAY_TOP;
	crop->width = OV5647_PIXEL_ARRAY_WIDTH;
	crop->height = OV5647_PIXEL_ARRAY_HEIGHT;

	*format = OV5647_DEFAULT_FORMAT;

	return 0;
}

static const struct v4l2_subdev_internal_ops ov5647_subdev_internal_ops = {
	.open = ov5647_open,
};

static int ov5647_s_auto_white_balance(struct v4l2_subdev *sd, u32 val)
{
	return ov5647_write(sd, OV5647_REG_AWB, val ? 1 : 0);
}

static int ov5647_s_autogain(struct v4l2_subdev *sd, u32 val)
{
	int ret;
	u8 reg;

	/* Non-zero turns on AGC by clearing bit 1.*/
	ret = ov5647_read(sd, OV5647_REG_AEC_AGC, &reg);
	if (ret)
		return ret;

	return ov5647_write(sd, OV5647_REG_AEC_AGC, val ? reg & ~BIT(1)
							: reg | BIT(1));
}

static int ov5647_s_exposure_auto(struct v4l2_subdev *sd, u32 val)
{
	int ret;
	u8 reg;

	/*
	 * Everything except V4L2_EXPOSURE_MANUAL turns on AEC by
	 * clearing bit 0.
	 */
	ret = ov5647_read(sd, OV5647_REG_AEC_AGC, &reg);
	if (ret)
		return ret;

	return ov5647_write(sd, OV5647_REG_AEC_AGC,
			    val == V4L2_EXPOSURE_MANUAL ? reg | BIT(0)
							: reg & ~BIT(0));
}

/*
 * The manual black level per mode, analogue gain (16 = 1x) and channel (B, Gb,
 * Gr, R, which are MAN0-3 when the readout is BGGR), in quarter levels, set so
 * that a covered lens reads the same pedestal, about 76 at 10 bits under target
 * 0x58, at every gain. The base depends on the readout (the unbinned full-array
 * and 1080p modes about 25 levels below the binned ones). A higher level takes
 * more off, and one level is worth more codes as the gain rises: about 1.1 to
 * 8x, 2.2 from 16x and 4.4 from 32x.
 *
 * The gain moves in sixteenths of an octave: from 2x up several codes make one
 * step, and the level a code needs jumps from step to step and rises only a
 * little inside one. So the table has a row for every step and is not
 * interpolated: a line between rows had left the black between 53 and 96. The
 * 1x rows are from capped sweeps of every code. The others are from two capped
 * sweeps of 288 gains in each mode, under two sets of levels: the level written
 * plus the measured black's distance from 76 over the codes a level is worth,
 * which is the two sweeps' difference at one gain. At 64x the level that reads
 * 76 moves by up to two over an hour's running.
 */
static const u16 ov5647_blc_levels_vga[6][16][4] = {
	{	/* 1x */
		{ 548, 548, 548, 548 }, { 564, 564, 564, 564 }, { 584, 584, 584, 584 },
		{ 604, 604, 604, 604 }, { 620, 624, 620, 624 }, { 636, 636, 636, 636 },
		{ 656, 656, 656, 656 }, { 672, 676, 672, 676 }, { 692, 696, 692, 696 },
		{ 712, 712, 708, 712 }, { 732, 732, 732, 732 }, { 752, 756, 752, 756 },
		{ 760, 764, 760, 760 }, { 788, 788, 788, 788 }, { 796, 796, 796, 796 },
		{ 820, 824, 820, 820 },
	},
	{	/* 2x */
		{ 548, 549, 548, 549 }, { 566, 567, 566, 567 }, { 585, 586, 584, 585 },
		{ 605, 606, 605, 606 }, { 623, 624, 622, 623 }, { 638, 640, 638, 639 },
		{ 658, 659, 657, 658 }, { 676, 677, 675, 676 }, { 694, 695, 693, 694 },
		{ 713, 714, 712, 713 }, { 733, 734, 732, 733 }, { 753, 755, 752, 754 },
		{ 764, 765, 762, 764 }, { 787, 788, 786, 787 }, { 797, 798, 796, 797 },
		{ 822, 823, 821, 822 },
	},
	{	/* 4x */
		{ 553, 553, 552, 552 }, { 571, 571, 570, 570 }, { 589, 590, 588, 589 },
		{ 609, 610, 608, 609 }, { 627, 628, 626, 627 }, { 643, 644, 642, 643 },
		{ 662, 663, 660, 661 }, { 680, 681, 678, 680 }, { 699, 700, 697, 699 },
		{ 718, 719, 716, 717 }, { 737, 739, 735, 737 }, { 758, 759, 756, 758 },
		{ 768, 770, 766, 768 }, { 793, 794, 791, 792 }, { 802, 804, 800, 802 },
		{ 826, 828, 824, 826 },
	},
	{	/* 8x */
		{ 559, 559, 557, 558 }, { 576, 577, 575, 575 }, { 595, 596, 594, 595 },
		{ 616, 617, 614, 615 }, { 635, 636, 632, 633 }, { 651, 652, 649, 650 },
		{ 670, 671, 667, 669 }, { 688, 689, 686, 687 }, { 708, 709, 705, 706 },
		{ 726, 728, 724, 725 }, { 746, 748, 743, 745 }, { 767, 769, 764, 766 },
		{ 779, 780, 776, 777 }, { 803, 804, 800, 801 }, { 813, 814, 809, 811 },
		{ 837, 839, 834, 836 },
	},
	{	/* 16x */
		{ 534, 535, 532, 533 }, { 548, 549, 546, 547 }, { 569, 570, 567, 568 },
		{ 592, 593, 590, 590 }, { 608, 609, 606, 607 }, { 625, 626, 622, 623 },
		{ 642, 643, 640, 641 }, { 660, 661, 657, 658 }, { 680, 681, 677, 678 },
		{ 700, 701, 697, 698 }, { 722, 723, 719, 720 }, { 745, 746, 742, 743 },
		{ 750, 752, 747, 749 }, { 777, 779, 774, 776 }, { 783, 784, 779, 781 },
		{ 810, 812, 807, 808 },
	},
	{	/* 32x */
		{ 522, 522, 520, 521 }, { 534, 534, 532, 533 }, { 556, 557, 554, 555 },
		{ 579, 580, 577, 578 }, { 595, 596, 593, 594 }, { 611, 612, 609, 610 },
		{ 628, 629, 626, 627 }, { 646, 647, 643, 644 }, { 666, 667, 663, 664 },
		{ 687, 688, 684, 685 }, { 709, 710, 706, 707 }, { 733, 734, 730, 731 },
		{ 736, 737, 733, 734 }, { 764, 766, 761, 762 }, { 767, 769, 764, 766 },
		{ 797, 798, 793, 795 },
	},
};

static const u16 ov5647_blc_levels_binned[6][16][4] = {
	{	/* 1x */
		{ 548, 548, 548, 548 }, { 568, 568, 564, 568 }, { 584, 584, 584, 584 },
		{ 604, 604, 604, 604 }, { 624, 624, 624, 624 }, { 636, 640, 636, 640 },
		{ 656, 660, 656, 660 }, { 676, 676, 676, 676 }, { 696, 696, 696, 696 },
		{ 712, 712, 712, 712 }, { 732, 736, 732, 736 }, { 756, 756, 756, 756 },
		{ 764, 764, 764, 764 }, { 788, 788, 788, 788 }, { 796, 796, 796, 796 },
		{ 824, 824, 824, 824 },
	},
	{	/* 2x */
		{ 550, 551, 550, 551 }, { 568, 568, 567, 568 }, { 586, 587, 586, 586 },
		{ 606, 607, 606, 607 }, { 623, 624, 623, 624 }, { 639, 640, 639, 640 },
		{ 658, 659, 657, 659 }, { 677, 678, 676, 678 }, { 694, 696, 694, 695 },
		{ 713, 714, 713, 714 }, { 733, 735, 733, 734 }, { 754, 756, 754, 755 },
		{ 764, 766, 764, 765 }, { 788, 789, 787, 788 }, { 798, 799, 797, 798 },
		{ 822, 824, 822, 823 },
	},
	{	/* 4x */
		{ 552, 552, 551, 552 }, { 569, 570, 568, 569 }, { 587, 588, 587, 588 },
		{ 608, 608, 607, 608 }, { 625, 626, 624, 625 }, { 641, 642, 640, 641 },
		{ 660, 661, 659, 660 }, { 678, 679, 677, 678 }, { 696, 698, 696, 697 },
		{ 715, 716, 714, 715 }, { 734, 736, 733, 735 }, { 755, 757, 754, 756 },
		{ 765, 767, 764, 766 }, { 790, 791, 789, 790 }, { 799, 800, 798, 799 },
		{ 823, 824, 822, 823 },
	},
	{	/* 8x */
		{ 554, 554, 552, 553 }, { 571, 572, 570, 570 }, { 589, 590, 588, 589 },
		{ 610, 611, 609, 610 }, { 628, 629, 626, 627 }, { 644, 645, 642, 643 },
		{ 663, 664, 661, 662 }, { 681, 682, 679, 680 }, { 699, 700, 697, 698 },
		{ 718, 719, 716, 717 }, { 737, 738, 735, 736 }, { 758, 760, 756, 757 },
		{ 769, 770, 767, 768 }, { 793, 794, 790, 792 }, { 802, 804, 800, 802 },
		{ 827, 828, 824, 826 },
	},
	{	/* 16x */
		{ 529, 530, 528, 529 }, { 543, 543, 541, 542 }, { 563, 564, 562, 563 },
		{ 585, 586, 584, 585 }, { 602, 603, 600, 601 }, { 618, 619, 616, 617 },
		{ 635, 636, 633, 634 }, { 652, 654, 651, 652 }, { 672, 673, 670, 671 },
		{ 691, 692, 689, 691 }, { 713, 714, 711, 712 }, { 735, 737, 733, 735 },
		{ 741, 742, 738, 740 }, { 767, 769, 765, 766 }, { 772, 773, 770, 771 },
		{ 799, 801, 797, 799 },
	},
	{	/* 32x */
		{ 517, 518, 515, 516 }, { 528, 529, 527, 528 }, { 550, 551, 548, 549 },
		{ 573, 574, 572, 573 }, { 588, 590, 587, 588 }, { 604, 605, 602, 603 },
		{ 621, 622, 619, 620 }, { 638, 639, 636, 637 }, { 658, 659, 656, 657 },
		{ 678, 679, 676, 677 }, { 700, 701, 698, 699 }, { 723, 725, 721, 723 },
		{ 726, 727, 724, 725 }, { 754, 756, 752, 754 }, { 757, 758, 755, 756 },
		{ 786, 787, 784, 785 },
	},
};

static const u16 ov5647_blc_levels_full[6][16][4] = {
	{	/* 1x */
		{ 460, 460, 460, 460 }, { 476, 476, 476, 476 }, { 496, 496, 496, 496 },
		{ 516, 516, 516, 516 }, { 536, 536, 536, 536 }, { 552, 548, 548, 548 },
		{ 568, 568, 568, 568 }, { 588, 584, 588, 588 }, { 608, 608, 608, 608 },
		{ 624, 624, 624, 624 }, { 644, 644, 644, 644 }, { 668, 668, 668, 668 },
		{ 676, 676, 676, 676 }, { 700, 700, 700, 700 }, { 708, 708, 708, 708 },
		{ 736, 736, 736, 736 },
	},
	{	/* 2x */
		{ 462, 462, 462, 462 }, { 480, 480, 480, 480 }, { 499, 498, 498, 498 },
		{ 519, 519, 519, 519 }, { 537, 537, 537, 537 }, { 553, 552, 553, 552 },
		{ 571, 570, 571, 570 }, { 590, 589, 590, 589 }, { 609, 607, 608, 607 },
		{ 627, 626, 627, 626 }, { 648, 646, 647, 646 }, { 669, 667, 668, 667 },
		{ 679, 677, 679, 677 }, { 702, 701, 702, 701 }, { 713, 711, 712, 711 },
		{ 739, 736, 738, 736 },
	},
	{	/* 4x */
		{ 464, 463, 464, 463 }, { 483, 481, 482, 481 }, { 501, 500, 501, 500 },
		{ 522, 519, 521, 520 }, { 540, 538, 539, 538 }, { 557, 554, 556, 554 },
		{ 574, 571, 573, 571 }, { 592, 589, 591, 589 }, { 612, 609, 611, 609 },
		{ 631, 627, 630, 627 }, { 650, 647, 649, 647 }, { 671, 668, 670, 668 },
		{ 682, 678, 681, 678 }, { 706, 702, 705, 702 }, { 716, 712, 715, 712 },
		{ 741, 736, 740, 737 },
	},
	{	/* 8x */
		{ 469, 465, 467, 465 }, { 487, 483, 485, 483 }, { 506, 502, 504, 502 },
		{ 526, 522, 524, 522 }, { 545, 540, 543, 540 }, { 561, 556, 559, 556 },
		{ 580, 574, 577, 574 }, { 598, 592, 596, 592 }, { 618, 611, 615, 611 },
		{ 637, 630, 634, 630 }, { 656, 649, 654, 650 }, { 678, 671, 675, 670 },
		{ 689, 682, 686, 682 }, { 713, 706, 711, 706 }, { 724, 715, 721, 716 },
		{ 749, 740, 746, 740 },
	},
	{	/* 16x */
		{ 445, 440, 443, 440 }, { 459, 454, 458, 454 }, { 481, 475, 479, 475 },
		{ 503, 497, 501, 497 }, { 520, 514, 518, 514 }, { 536, 530, 534, 530 },
		{ 554, 546, 552, 546 }, { 571, 563, 569, 563 }, { 592, 584, 590, 584 },
		{ 613, 603, 610, 603 }, { 634, 624, 632, 625 }, { 657, 648, 655, 648 },
		{ 663, 653, 661, 653 }, { 691, 680, 689, 680 }, { 697, 685, 694, 685 },
		{ 725, 713, 722, 713 },
	},
	{	/* 32x */
		{ 434, 428, 432, 428 }, { 446, 440, 445, 440 }, { 469, 462, 467, 462 },
		{ 492, 485, 490, 485 }, { 509, 501, 506, 501 }, { 524, 516, 522, 516 },
		{ 541, 532, 539, 532 }, { 559, 549, 557, 549 }, { 579, 570, 577, 570 },
		{ 600, 590, 598, 590 }, { 622, 611, 620, 612 }, { 647, 635, 644, 635 },
		{ 650, 639, 648, 639 }, { 679, 667, 676, 667 }, { 682, 670, 679, 670 },
		{ 712, 699, 709, 699 },
	},
};

static const u16 ov5647_blc_levels_1080p[6][16][4] = {
	{	/* 1x */
		{ 460, 460, 460, 460 }, { 480, 480, 480, 480 }, { 496, 496, 496, 496 },
		{ 516, 516, 516, 516 }, { 536, 536, 536, 536 }, { 552, 552, 552, 552 },
		{ 572, 572, 572, 572 }, { 588, 588, 588, 588 }, { 608, 608, 608, 608 },
		{ 624, 624, 624, 624 }, { 648, 648, 648, 648 }, { 668, 668, 668, 668 },
		{ 676, 676, 676, 676 }, { 704, 704, 700, 704 }, { 712, 712, 712, 712 },
		{ 736, 736, 736, 736 },
	},
	{	/* 2x */
		{ 462, 463, 462, 462 }, { 480, 480, 480, 480 }, { 499, 499, 498, 499 },
		{ 519, 519, 519, 519 }, { 536, 537, 536, 536 }, { 553, 553, 552, 553 },
		{ 570, 570, 570, 570 }, { 589, 589, 588, 589 }, { 607, 608, 607, 608 },
		{ 626, 627, 626, 627 }, { 646, 647, 646, 647 }, { 668, 668, 667, 668 },
		{ 677, 678, 676, 678 }, { 701, 702, 700, 701 }, { 711, 712, 710, 712 },
		{ 736, 737, 735, 737 },
	},
	{	/* 4x */
		{ 464, 464, 463, 464 }, { 481, 482, 480, 482 }, { 500, 500, 499, 500 },
		{ 520, 520, 519, 520 }, { 538, 538, 536, 538 }, { 554, 555, 553, 554 },
		{ 571, 572, 570, 572 }, { 589, 590, 588, 590 }, { 608, 610, 607, 609 },
		{ 627, 628, 625, 628 }, { 646, 648, 645, 648 }, { 667, 669, 666, 669 },
		{ 678, 679, 676, 679 }, { 702, 704, 700, 704 }, { 711, 713, 709, 713 },
		{ 735, 738, 734, 737 },
	},
	{	/* 8x */
		{ 465, 467, 463, 466 }, { 483, 484, 481, 484 }, { 501, 503, 499, 503 },
		{ 522, 524, 519, 523 }, { 540, 542, 538, 541 }, { 555, 558, 554, 558 },
		{ 573, 576, 571, 575 }, { 591, 594, 589, 593 }, { 610, 613, 608, 613 },
		{ 629, 632, 626, 632 }, { 649, 652, 646, 651 }, { 670, 673, 667, 672 },
		{ 680, 684, 677, 683 }, { 704, 708, 701, 707 }, { 713, 718, 710, 717 },
		{ 738, 742, 735, 741 },
	},
	{	/* 16x */
		{ 440, 442, 438, 442 }, { 453, 456, 452, 455 }, { 474, 477, 472, 476 },
		{ 496, 499, 494, 499 }, { 513, 516, 510, 515 }, { 528, 532, 526, 532 },
		{ 544, 548, 542, 548 }, { 562, 566, 559, 565 }, { 581, 586, 579, 585 },
		{ 601, 606, 598, 605 }, { 622, 627, 619, 626 }, { 644, 650, 642, 649 },
		{ 649, 655, 647, 654 }, { 676, 683, 673, 682 }, { 681, 687, 678, 687 },
		{ 708, 715, 705, 715 },
	},
	{	/* 32x */
		{ 426, 430, 425, 430 }, { 438, 442, 436, 441 }, { 459, 464, 457, 463 },
		{ 482, 487, 480, 486 }, { 498, 503, 496, 502 }, { 513, 519, 511, 518 },
		{ 529, 534, 526, 534 }, { 546, 551, 544, 551 }, { 566, 572, 564, 571 },
		{ 586, 592, 584, 592 }, { 608, 614, 605, 614 }, { 632, 639, 629, 638 },
		{ 634, 641, 632, 641 }, { 662, 670, 659, 669 }, { 665, 672, 662, 671 },
		{ 694, 702, 691, 701 },
	},
};

/* Quarter levels gained from a gain step's first code to the next step's */
static const u8 ov5647_blc_creep[6] = { 0, 12, 12, 12, 6, 3 };

/*
 * The black level for an analogue gain in the current mode, for each channel:
 * the row of the gain's step, and what the level gains inside the step.
 * The sensor's own estimate, taken once per stream, lands a few codes either
 * side of it at high gain and the image's black level moves with it from
 * stream to stream; a fixed level per gain does not.
 */
static void ov5647_blc_levels(struct ov5647 *sensor, u32 gain, int cl[4])
{
	const struct regval_list *rl;
	const u16 (*lv)[16][4];
	u32 g = clamp(gain, 16U, 1023U);
	unsigned int oct = fls(g) - 5;
	unsigned int step = (g >> oct) - 16;
	unsigned int creep, ch;

	rl = sensor->mode->reg_list;
	lv = rl == ov5647_2x2binned_10bpp ? ov5647_blc_levels_binned :
	     rl == ov5647_2592x1944_10bpp ? ov5647_blc_levels_full :
	     rl == ov5647_1080p30_10bpp ? ov5647_blc_levels_1080p :
	     ov5647_blc_levels_vga;
	creep = (ov5647_blc_creep[oct] * (g & (BIT(oct) - 1))) >> oct;

	for (ch = 0; ch < 4; ch++)
		cl[ch] = DIV_ROUND_CLOSEST(lv[oct][step][ch] + creep, 4);
}

/* MAN0-3 (0x400c-0x4013), two registers a channel, high byte first */
static int ov5647_write_blc_man(struct v4l2_subdev *sd, const int cl[4])
{
	unsigned int ch;
	int ret;

	for (ch = 0; ch < 4; ch++) {
		ret = ov5647_write(sd, OV5647_REG_BLC_MAN0 + 2 * ch, cl[ch] >> 8);
		if (!ret)
			ret = ov5647_write(sd, OV5647_REG_BLC_MAN0 + 2 * ch + 1,
					   cl[ch] & 0xff);
		if (ret)
			return ret;
	}

	return 0;
}

/* MAN0-3 in register group 0, launched: the sensor takes them at once */
static int ov5647_launch_blc_man(struct v4l2_subdev *sd, const int cl[4])
{
	int ret;

	ret = ov5647_write(sd, OV5647_REG_GROUP_ACCESS, OV5647_GROUP0_START);
	if (!ret)
		ret = ov5647_write_blc_man(sd, cl);
	if (!ret)
		ret = ov5647_write(sd, OV5647_REG_GROUP_ACCESS, OV5647_GROUP0_END);
	if (!ret)
		ret = ov5647_write(sd, OV5647_REG_GROUP_ACCESS,
				   OV5647_GROUP0_LAUNCH);
	return ret;
}

static int ov5647_write_gain_regs(struct v4l2_subdev *sd, u32 val)
{
	int ret;

	/* 10 bits of gain, 2 in the high register. */
	ret = ov5647_write(sd, OV5647_REG_GAIN_HI, (val >> 8) & 3);
	if (ret)
		return ret;

	return ov5647_write(sd, OV5647_REG_GAIN_LO, val & 0xff);
}

/* one frame at the current mode and vertical blanking, in microseconds */
static unsigned long ov5647_frame_us(struct ov5647 *sensor)
{
	u64 vts = sensor->mode->format.height + sensor->vblank->val;

	return div_u64((u64)sensor->mode->hts * vts * USEC_PER_SEC,
		       sensor->mode->pixel_rate);
}

/* under lock: launch the held level if the sensor does not have it yet */
static int ov5647_blc_hold_launch(struct ov5647 *sensor)
{
	int ret;

	if (!sensor->blc_held_valid)
		return 0;
	sensor->blc_held_valid = false;
	if (!memcmp(sensor->blc_held, sensor->blc_last, sizeof(sensor->blc_last)))
		return 0;

	ret = ov5647_launch_blc_man(&sensor->sd, sensor->blc_held);
	if (!ret)
		memcpy(sensor->blc_last, sensor->blc_held, sizeof(sensor->blc_last));
	return ret;
}

/* a level still held 2.5 frame periods after its gain: no gain write followed */
static void ov5647_blc_hold_work(struct work_struct *work)
{
	struct ov5647 *sensor = container_of(to_delayed_work(work),
					     struct ov5647, blc_hold_work);
	struct i2c_client *client = v4l2_get_subdevdata(&sensor->sd);

	mutex_lock(&sensor->lock);
	if (sensor->streaming && pm_runtime_get_if_in_use(&client->dev) > 0) {
		if (ov5647_blc_hold_launch(sensor))
			dev_err(&client->dev, "black level not written\n");
		pm_runtime_put(&client->dev);
	}
	mutex_unlock(&sensor->lock);
}

static int ov5647_s_analogue_gain(struct v4l2_subdev *sd, u32 val)
{
	struct ov5647 *sensor = to_sensor(sd);
	int cl[4];
	int ret;

	/* The sensor's own calibration unless DT selects the manual level */
	if (!sensor->manual_blc)
		return ov5647_write_gain_regs(sd, val);

	ov5647_blc_levels(sensor, val, cl);

	/*
	 * Outside a stream, the gain and its level together, so a stream
	 * starts on the right level.
	 */
	if (!sensor->streaming) {
		ret = ov5647_write_gain_regs(sd, val);
		if (!ret)
			ret = ov5647_write_blc_man(sd, cl);
		if (!ret)
			memcpy(sensor->blc_last, cl, sizeof(sensor->blc_last));
		return ret;
	}

	/*
	 * The gain lags the black level by a frame: written together, the
	 * frame between reads off by the level difference (37 codes for
	 * 1.25x -> 1.75x at 640x480). So the previous write's level goes out
	 * now, with the frame its gain lands on, and this gain's level waits
	 * for the next write (the control executes on every write, a repeated
	 * value too) or for blc_hold_work.
	 */
	ret = ov5647_blc_hold_launch(sensor);
	if (!ret)
		ret = ov5647_write_gain_regs(sd, val);
	if (ret)
		return ret;
	if (memcmp(cl, sensor->blc_last, sizeof(sensor->blc_last))) {
		memcpy(sensor->blc_held, cl, sizeof(sensor->blc_held));
		sensor->blc_held_valid = true;
		mod_delayed_work(system_wq, &sensor->blc_hold_work,
				 usecs_to_jiffies(ov5647_frame_us(sensor) * 5 / 2));
	}

	return 0;
}

static int ov5647_s_exposure(struct v4l2_subdev *sd, u32 val)
{
	int ret;

	/*
	 * Sensor has 20 bits, but the bottom 4 bits are fractions of a line
	 * which we leave as zero (and don't receive in "val").
	 */
	ret = ov5647_write(sd, OV5647_REG_EXP_HI, (val >> 12) & 0xf);
	if (ret)
		return ret;

	ret = ov5647_write(sd, OV5647_REG_EXP_MID, (val >> 4) & 0xff);
	if (ret)
		return ret;

	return ov5647_write(sd, OV5647_REG_EXP_LO, (val & 0xf) << 4);
}

static int ov5647_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov5647 *sensor = container_of(ctrl->handler,
					    struct ov5647, ctrls);
	struct v4l2_subdev *sd = &sensor->sd;
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret = 0;


	/* v4l2_ctrl_lock() locks our own mutex */

	if (ctrl->id == V4L2_CID_VBLANK) {
		int exposure_max, exposure_def;

		/* Update max exposure while meeting expected vblanking */
		exposure_max = sensor->mode->format.height + ctrl->val - 4;
		exposure_def = min(exposure_max, OV5647_EXPOSURE_DEFAULT);
		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum,
					 exposure_max, sensor->exposure->step,
					 exposure_def);
	}

	/*
	 * If the device is not powered up do not apply any controls
	 * to H/W at this time. Instead the controls will be restored
	 * at s_stream(1) time.
	 */
	if (pm_runtime_get_if_in_use(&client->dev) == 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_AUTO_WHITE_BALANCE:
		ret = ov5647_s_auto_white_balance(sd, ctrl->val);
		break;
	case V4L2_CID_AUTOGAIN:
		ret = ov5647_s_autogain(sd, ctrl->val);
		break;
	case V4L2_CID_EXPOSURE_AUTO:
		ret = ov5647_s_exposure_auto(sd, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret =  ov5647_s_analogue_gain(sd, ctrl->val);
		break;
	case V4L2_CID_EXPOSURE:
		ret = ov5647_s_exposure(sd, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = ov5647_write16(sd, OV5647_REG_VTS_HI,
				     sensor->mode->format.height + ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = ov5647_write(sd, OV5647_REG_ISPCTRL3D,
				   ov5647_test_pattern_val[ctrl->val]);
		break;

	/* Read-only, but we adjust it based on mode. */
	case V4L2_CID_PIXEL_RATE:
	case V4L2_CID_LINK_FREQ:
	case V4L2_CID_HBLANK:
		/* Read-only, but we adjust it based on mode. */
		break;

	default:
		dev_info(&client->dev,
			 "Control (id:0x%x, val:0x%x) not supported\n",
			 ctrl->id, ctrl->val);
		return -EINVAL;
	}

	pm_runtime_put(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov5647_ctrl_ops = {
	.s_ctrl = ov5647_s_ctrl,
};

static int ov5647_init_controls(struct ov5647 *sensor)
{
	struct i2c_client *client = v4l2_get_subdevdata(&sensor->sd);
	int hblank, exposure_max, exposure_def;
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(&sensor->ctrls, 10);

	sensor->ctrls.lock = &sensor->lock;

	v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
			  V4L2_CID_AUTOGAIN, 0, 1, 1, 0);

	v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
			  V4L2_CID_AUTO_WHITE_BALANCE, 0, 1, 1, 0);

	v4l2_ctrl_new_std_menu(&sensor->ctrls, &ov5647_ctrl_ops,
			       V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL,
			       0, V4L2_EXPOSURE_MANUAL);

	exposure_max = sensor->mode->vts - 4;
	exposure_def = min(exposure_max, OV5647_EXPOSURE_DEFAULT);
	sensor->exposure = v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     OV5647_EXPOSURE_MIN,
					     exposure_max, OV5647_EXPOSURE_STEP,
					     exposure_def);

	/* min: 16 = 1.0x; max (10 bits); default: 32 = 2.0x. */
	ctrl = v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
				 V4L2_CID_ANALOGUE_GAIN, 16, 1023, 1, 32);
	/*
	 * Manual black level: every gain write launches the previous gain's
	 * level (ov5647_s_analogue_gain()), so a repeated value runs it too.
	 */
	if (ctrl && sensor->manual_blc)
		ctrl->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;

	/* By default, PIXEL_RATE is read only, but it does change per mode */
	sensor->pixel_rate = v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       sensor->mode->pixel_rate,
					       sensor->mode->pixel_rate, 1,
					       sensor->mode->pixel_rate);

	/*
	 * Read only, set per mode: the receiver takes its D-PHY timing from it
	 * (without it v4l2_get_link_freq() estimates from PIXEL_RATE).
	 */
	sensor->link_freq = v4l2_ctrl_new_int_menu(&sensor->ctrls, &ov5647_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(ov5647_link_freqs) - 1,
						   ov5647_link_freq_index(sensor->mode),
						   ov5647_link_freqs);

	/* By default, HBLANK is read only, but it does change per mode. */
	hblank = sensor->mode->hts - sensor->mode->format.width;
	sensor->hblank = v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);

	sensor->vblank = v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
					   V4L2_CID_VBLANK, OV5647_VBLANK_MIN,
					   OV5647_VTS_MAX -
					   sensor->mode->format.height, 1,
					   sensor->mode->vts -
					   sensor->mode->format.height);

	v4l2_ctrl_new_std_menu_items(&sensor->ctrls, &ov5647_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ov5647_test_pattern_menu) - 1,
				     0, 0, ov5647_test_pattern_menu);

	if (sensor->ctrls.error)
		goto handler_free;

	sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->sd.ctrl_handler = &sensor->ctrls;

	return 0;

handler_free:
	dev_err(&client->dev, "%s Controls initialization failed (%d)\n",
		__func__, sensor->ctrls.error);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	return sensor->ctrls.error;
}

static int ov5647_parse_dt(struct ov5647 *sensor, struct device_node *np)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct device_node *ep __free(device_node) =
		of_graph_get_endpoint_by_regs(np, 0, -1);
	int ret;

	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_parse(of_fwnode_handle(ep), &bus_cfg);
	if (ret)
		return ret;

	sensor->clock_ncont = bus_cfg.bus.mipi_csi2.flags &
			      V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK;

	sensor->manual_blc = of_property_read_bool(np,
						   "libretech,manual-black-level");

	return 0;
}

/*
 * Sysfs register access for debugging.
 *   Read:  echo 0x3034 > /sys/.../reg && cat /sys/.../reg
 *   Write: echo 0x3034 0x18 > /sys/.../reg
 */
static u16 ov5647_sysfs_reg_addr;

static ssize_t reg_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	u8 val;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = ov5647_read(sd, ov5647_sysfs_reg_addr, &val);
	pm_runtime_put(dev);
	if (ret)
		return ret;

	return sysfs_emit(buf, "0x%04x = 0x%02x\n", ov5647_sysfs_reg_addr, val);
}

static ssize_t reg_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	unsigned int reg, val;
	int ret, n;

	n = sscanf(buf, "%x %x", &reg, &val);
	if (n < 1 || reg > 0xffff)
		return -EINVAL;

	ov5647_sysfs_reg_addr = reg;

	if (n == 2) {
		if (val > 0xff)
			return -EINVAL;
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			return ret;
		ret = ov5647_write(sd, reg, val);
		pm_runtime_put(dev);
		if (ret)
			return ret;
		dev_info(dev, "reg write: 0x%04x = 0x%02x\n", reg, val);
	}

	return count;
}
static DEVICE_ATTR_RW(reg);

static struct attribute *ov5647_attrs[] = {
	&dev_attr_reg.attr,
	NULL,
};

static const struct attribute_group ov5647_attr_group = {
	.attrs = ov5647_attrs,
};

static int ov5647_probe(struct i2c_client *client)
{
	struct device_node *np = client->dev.of_node;
	struct device *dev = &client->dev;
	struct ov5647 *sensor;
	struct v4l2_subdev *sd;
	u32 xclk_freq;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	if (IS_ENABLED(CONFIG_OF) && np) {
		ret = ov5647_parse_dt(sensor, np);
		if (ret) {
			dev_err(dev, "DT parsing error: %d\n", ret);
			return ret;
		}
	}

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "could not get xclk\n");

	xclk_freq = clk_get_rate(sensor->xclk);
	if (xclk_freq < 6000000 || xclk_freq > 27000000) {
		dev_err(dev, "Unsupported clock frequency: %u\n", xclk_freq);
		return -EINVAL;
	}

	/* Request the power down GPIO asserted. */
	sensor->pwdn = devm_gpiod_get_optional(dev, "pwdn", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->pwdn)) {
		dev_err(dev, "Failed to get 'pwdn' gpio\n");
		return -EINVAL;
	}

	mutex_init(&sensor->lock);
	if (sensor->manual_blc)
		INIT_DELAYED_WORK(&sensor->blc_hold_work, ov5647_blc_hold_work);

	sensor->mode = OV5647_DEFAULT_MODE;

	sd = &sensor->sd;
	v4l2_i2c_subdev_init(sd, client, &ov5647_subdev_ops);
	sd->internal_ops = &ov5647_subdev_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;

	ret = ov5647_init_controls(sensor);
	if (ret)
		goto mutex_destroy;

	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &sensor->pad);
	if (ret < 0)
		goto ctrl_handler_free;

	ret = ov5647_power_on(dev);
	if (ret)
		goto entity_cleanup;

	ret = ov5647_detect(sd);
	if (ret < 0)
		goto power_off;

	ret = v4l2_async_register_subdev(sd);
	if (ret < 0)
		goto power_off;

	/* Enable runtime PM and turn off the device */
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);

	dev_dbg(dev, "OmniVision OV5647 camera driver probed\n");

	ret = devm_device_add_group(dev, &ov5647_attr_group);
	if (ret)
		dev_warn(dev, "failed to create sysfs attrs: %d\n", ret);

	return 0;

power_off:
	ov5647_power_off(dev);
entity_cleanup:
	media_entity_cleanup(&sd->entity);
ctrl_handler_free:
	v4l2_ctrl_handler_free(&sensor->ctrls);
mutex_destroy:
	mutex_destroy(&sensor->lock);

	return ret;
}

static void ov5647_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov5647 *sensor = to_sensor(sd);

	v4l2_async_unregister_subdev(&sensor->sd);
	media_entity_cleanup(&sensor->sd.entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	/* no control write can queue the held black level any more */
	if (sensor->manual_blc)
		cancel_delayed_work_sync(&sensor->blc_hold_work);
	v4l2_device_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		ov5647_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
	mutex_destroy(&sensor->lock);
}

static const struct dev_pm_ops ov5647_pm_ops = {
	SET_RUNTIME_PM_OPS(ov5647_power_off, ov5647_power_on, NULL)
};

static const struct i2c_device_id ov5647_id[] = {
	{ "ov5647" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, ov5647_id);

#if IS_ENABLED(CONFIG_OF)
static const struct of_device_id ov5647_of_match[] = {
	{ .compatible = "ovti,ov5647" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, ov5647_of_match);
#endif

static struct i2c_driver ov5647_driver = {
	.driver = {
		.of_match_table = of_match_ptr(ov5647_of_match),
		.name	= "ov5647",
		.pm	= &ov5647_pm_ops,
	},
	.probe		= ov5647_probe,
	.remove		= ov5647_remove,
	.id_table	= ov5647_id,
};

module_i2c_driver(ov5647_driver);

MODULE_AUTHOR("Ramiro Oliveira <roliveir@synopsys.com>");
MODULE_DESCRIPTION("A low-level driver for OmniVision ov5647 sensors");
MODULE_LICENSE("GPL v2");
