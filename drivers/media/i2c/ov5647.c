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
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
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

#define OV5647_SW_STANDBY		CCI_REG8(0x0100)
#define OV5647_SW_RESET			CCI_REG8(0x0103)
#define OV5647_REG_CHIPID		CCI_REG16(0x300a)
#define OV5640_REG_PAD_OUT		CCI_REG8(0x300d)
#define OV5647_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV5647_REG_AEC_AGC		CCI_REG8(0x3503)
#define OV5647_REG_GAIN			CCI_REG16(0x350a)
#define OV5647_REG_HTS			CCI_REG16(0x380c)
#define OV5647_REG_VTS			CCI_REG16(0x380e)
#define OV5647_REG_TIMING_TC_V		CCI_REG8(0x3820)
#define OV5647_REG_TIMING_TC_H		CCI_REG8(0x3821)
/* BLC CTRL02 (datasheet v1.0 table 7-10): b6 blc_auto_en, b5:0 reset_frame_num */
#define OV5647_REG_BLC_CTRL02		CCI_REG8(0x4002)
#define OV5647_BLC_CTRL02_AUTO_EN	BIT(6)
#define OV5647_BLC_CTRL02_DEFAULT	0x45
/*
 * BLC CTRL05: b4 remove_none_imagedata, b3 blc_man_1_en. With b3 set (the
 * default 0x18) the manual level is MAN0 for every channel, whatever MAN1-3
 * hold; with it clear each channel takes its own (measured: +4/+8/+12/+0 on
 * MAN0-3 lowered B/Gb/Gr/R by 20/37/50/0 codes at 10 bits).
 */
#define OV5647_REG_BLC_CTRL05		CCI_REG8(0x4005)
#define OV5647_BLC_CTRL05_PER_CHANNEL	0x10
/*
 * BLC MAN0-3 (0x400c-0x4013), 16 bits each, high byte first: the black level
 * of B, Gb, Gr and R, used while blc_auto_en is clear. Only bits [9:0] are
 * kept, and the sensor's own estimate in BLACK_LEVEL00-11 (0x402c-0x4033)
 * reads 8x this scale.
 */
#define OV5647_REG_BLC_MAN(ch)		CCI_REG16(0x400c + 2 * (ch))
/*
 * Group hold (datasheet v1.0 section 6.3, table 4-5): 0x00 starts recording
 * group 0, 0x10 ends it, 0xa0 launches it; up to 16 registers a group.
 */
#define OV5647_REG_GROUP_ACCESS		CCI_REG8(0x3208)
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
#define OV5647_REG_BLC_TARGET		CCI_REG8(0x4009)
#define OV5647_BLC_TARGET		0x58
#define OV5647_REG_FRAME_OFF_NUMBER	CCI_REG8(0x4202)
#define OV5647_REG_PLL_CTRL0		CCI_REG8(0x3034)	/* [3:0] MIPI bit mode: 0x8 8-bit, 0xa 10-bit */
#define OV5647_REG_PLL_MULT		CCI_REG8(0x3036)	/* PLL multiplier: pixel clock and lanes scale with it */
#define OV5647_REG_MIPI_CTRL00		CCI_REG8(0x4800)
/*
 * MIPI CTRL01 bit 7 (OV5647DS table 6-9, "long packet data type manual
 * enable"): 0 labels long packets with the mode's own data type, 1 with
 * MIPI CTRL14 [5:0].  The payload is unchanged.
 */
#define OV5647_REG_MIPI_CTRL01		CCI_REG8(0x4801)
#define MIPI_CTRL01_LONG_DT_MANUAL	BIT(7)
#define OV5647_REG_MIPI_CTRL14		CCI_REG8(0x4814)	/* [7:6] virtual channel, [5:0] manual data type */
#define OV5647_REG_MIPI_CTRL14_CHANNEL_MASK	GENMASK(7, 6)
#define OV5647_REG_MIPI_CTRL14_CHANNEL_SHIFT	6
#define MIPI_CTRL14_DT_MASK		0x3f
/* 0x4818 bits [1:0] = hs_zero_min[9:8], 0x4819 = hs_zero_min[7:0], ns */
#define OV5647_REG_HS_ZERO_MIN		CCI_REG16(0x4818)
/*
 * Minimum HS-zero, ns.  The default (150 ns + 5 UI) meets the D-PHY minimum
 * but is too short for the Amlogic SM1 CSI-2 receiver, which fails
 * start-of-transmission sync on every lane at 150 and 300 ns and receives
 * cleanly at 500 ns.  A longer HS-zero stays within the specification.
 */
#define OV5647_HS_ZERO_MIN_NS		500
#define OV5647_REG_AWB			CCI_REG8(0x5001)
#define OV5647_REG_ISPCTRL3D		CCI_REG8(0x503d)

#define OV5647_CHIP_ID 0x5647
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

#define OV5647_HTS_MAX			0x1fff

#define OV5647_EXPOSURE_MIN		4
#define OV5647_EXPOSURE_STEP		1
#define OV5647_EXPOSURE_DEFAULT		1000
#define OV5647_EXPOSURE_MAX		65535

/* regulator supplies */
static const char * const ov5647_supply_names[] = {
	"avdd",		/* Analog power */
	"dovdd",	/* Digital I/O power */
	"dvdd",		/* Digital core power */
};

#define OV5647_NUM_SUPPLIES ARRAY_SIZE(ov5647_supply_names)

/*
 * The link frequencies the tables run at: pixel rate x bits per pixel /
 * (2 lanes x 2, DDR), the same for a 10-bit table and its 8-bit variant.
 */
#define FREQ_INDEX_FULL		0
#define FREQ_INDEX_VGA		1
static const s64 ov5647_link_freqs[] = {
	[FREQ_INDEX_FULL]	= 218750000,
	[FREQ_INDEX_VGA]	= 145833300,
};

/*
 * The 8-bit modes run their 10-bit table's PLL with only the MIPI bit mode
 * changed (PLL_CTRL0 0x3034 = 0x18): the lane rate stays, so 10/8 as many
 * pixels pass.  Measured on an SM1 Solitude: every 8-bit mode's frame rate
 * is 1.25x its 10-bit table's (75.00 against 59.81 fps at 640x480, 36.63
 * against 29.50 at 1920x1080).
 */
#define OV5647_RAW8_RATE(rate10)	((rate10) * 10 / 8)	/* exact for both */

/*
 * The 8-bit 1080p mode's line.  The 10-bit table's 2416 clocks pass in 0.8 of
 * the time at the 8-bit rate, and a line that short reads out white in the dark:
 * white at 2416 and 2560 clocks, right at 2688 and above (A311D, 109.375 MHz).
 * 3020 clocks keep the 10-bit line's time.
 */
#define OV5647_RAW8_1080P_HTS		3020

struct ov5647_mode {
	struct v4l2_mbus_framefmt	format;
	struct v4l2_rect		crop;
	u64				pixel_rate;
	unsigned int			link_freq_index;
	int				hts;
	int				vts;
	const struct reg_sequence	*reg_list;
	unsigned int			num_regs;
	/* nonzero: written to PLL_CTRL0 (0x3034) after reg_list -- MIPI bit mode */
	u8				pll_ctrl0;
	/* written after reg_list: a mode that is a table plus a few overrides */
	const struct reg_sequence	*extra_regs;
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

#define OV5647_DIAG_HEIGHT		1920

struct ov5647 {
	struct v4l2_subdev		sd;
	struct regmap			*regmap;
	struct media_pad		pad;
	struct clk			*xclk;
	struct gpio_desc		*pwdn;
	struct regulator_bulk_data	supplies[OV5647_NUM_SUPPLIES];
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
	struct v4l2_ctrl		*hblank;
	struct v4l2_ctrl		*vblank;
	struct v4l2_ctrl		*exposure;
	struct v4l2_ctrl		*hflip;
	struct v4l2_ctrl		*vflip;
	struct v4l2_ctrl		*link_freq;
	/*
	 * the diag_width crop, built under diag_lock from the 2560x1920 mode;
	 * its own lock, since set_fmt runs with or without the subdev state
	 * lock held depending on the caller
	 */
	struct mutex			diag_lock;
	struct ov5647_mode		diag_mode;
	struct reg_sequence		diag_regs[8];
	/*
	 * Data type on the long packets, set by the receiver through
	 * set_frame_desc; 0 sends the mode's own.  A receiver with no RAW10
	 * unpack asks for RAW8 and takes the packed RAW10 payload as bytes.
	 * Under dt_lock: the receiver calls set_frame_desc without the subdev
	 * state lock.
	 */
	struct mutex			dt_lock;
	u8				long_pkt_dt;
	/*
	 * Manual black level only: the analogue gain lands a frame after its
	 * write, a launched register group at once. So each gain's MAN0-3
	 * level is held and launched at the next gain write (the one that
	 * comes with the frame the held gain lands on), or by blc_hold_work
	 * 2.5 frame periods on when no write follows. blc_last is the level
	 * the sensor holds. Under the control handler's lock, which is also
	 * the subdev state lock the stream operations run under.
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

static const struct reg_sequence sensor_oe_disable_regs[] = {
	{0x3000, 0x00},
	{0x3001, 0x00},
	{0x3002, 0x00},
};

static const struct reg_sequence sensor_oe_enable_regs[] = {
	{0x3000, 0x0f},
	{0x3001, 0xff},
	{0x3002, 0xe4},
};

static const struct reg_sequence ov5647_common_regs[] = {
	{0x0100, 0x00},
	{0x0103, 0x01},
	{0x3034, 0x1a},
	{0x3035, 0x21},
	{0x303c, 0x11},
	{0x3106, 0xf5},
	{0x3827, 0xec},
	{0x370c, 0x03},
	{0x5000, 0x06},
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
	{0x3a0f, 0x58},
	{0x3a10, 0x50},
	{0x3a1b, 0x58},
	{0x3a1e, 0x50},
	{0x3a11, 0x60},
	{0x3a1f, 0x28},
	{0x4001, 0x02},
	{0x4000, 0x09},
	{0x3503, 0x03},
};

static const struct reg_sequence ov5647_2592x1944_10bpp[] = {
	{0x3036, 0x69},
	{0x3821, 0x02},
	{0x3820, 0x00},
	{0x3612, 0x5b},
	{0x3618, 0x04},
	{0x5002, 0x41},
	{0x3814, 0x11},
	{0x3815, 0x11},
	{0x3708, 0x64},
	{0x3709, 0x12},
	{0x3800, 0x00},
	{0x3801, 0x00},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x0a},
	{0x3805, 0x3f},
	{0x3806, 0x07},
	{0x3807, 0xa3},
	{0x3808, 0x0a},
	{0x3809, 0x20},
	{0x380a, 0x07},
	{0x380b, 0x98},
	{0x3811, 0x10},
	{0x3813, 0x06},
	{0x3a09, 0x28},
	{0x3a0a, 0x00},
	{0x3a0b, 0xf6},
	{0x3a0d, 0x08},
	{0x3a0e, 0x06},
	{0x4004, 0x04},
	{0x4837, 0x19},
	{0x4800, 0x24},
	{0x0100, 0x01},
};

static const struct reg_sequence ov5647_1080p30_10bpp[] = {
	{0x3036, 0x69},
	{0x3821, 0x02},
	{0x3820, 0x00},
	{0x3612, 0x5b},
	{0x3618, 0x04},
	{0x5002, 0x41},
	{0x3814, 0x11},
	{0x3815, 0x11},
	{0x3708, 0x64},
	{0x3709, 0x12},
	{0x3800, 0x01},
	{0x3801, 0x5c},
	{0x3802, 0x01},
	{0x3803, 0xb2},
	{0x3804, 0x08},
	{0x3805, 0xe3},
	{0x3806, 0x05},
	{0x3807, 0xf1},
	{0x3808, 0x07},
	{0x3809, 0x80},
	{0x380a, 0x04},
	{0x380b, 0x38},
	{0x3811, 0x04},
	{0x3813, 0x02},
	{0x3a09, 0x4b},
	{0x3a0a, 0x01},
	{0x3a0b, 0x13},
	{0x3a0d, 0x04},
	{0x3a0e, 0x03},
	{0x4004, 0x04},
	{0x4837, 0x19},
	{0x4800, 0x34},
	{0x0100, 0x01},
};

static const struct reg_sequence ov5647_2x2binned_10bpp[] = {
	{0x3036, 0x69},
	{0x3821, 0x03},
	{0x3820, 0x41},
	{0x3612, 0x59},
	{0x3618, 0x00},
	{0x5002, 0x41},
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
	{0x3811, 0x0c},
	{0x3813, 0x06},
	{0x3814, 0x31},
	{0x3815, 0x31},
	{0x3a09, 0x28},
	{0x3a0a, 0x00},
	{0x3a0b, 0xf6},
	{0x3a0d, 0x08},
	{0x3a0e, 0x06},
	{0x4004, 0x04},
	{0x4837, 0x16},
	{0x4800, 0x24},
	{0x350a, 0x00},
	{0x350b, 0x10},
	{0x3500, 0x00},
	{0x3501, 0x1a},
	{0x3502, 0xf0},
	{0x3212, 0xa0},
	{0x0100, 0x01},
};

static const struct reg_sequence ov5647_640x480_10bpp[] = {
	{0x3036, 0x46},
	{0x3821, 0x03},
	{0x3820, 0x41},
	{0x3612, 0x59},
	{0x3618, 0x00},
	/*
	 * AGC gain ceiling 0x3ff (63.9x), the analogue_gain control's own
	 * maximum; 0x0f8 (15.5x, ov5647_common_regs) pinned the AGC in a dim
	 * room.  Written here so it overrides the common value for VGA only.
	 */
	{0x3a18, 0x03},
	{0x3a19, 0xff},
	{0x3814, 0x35},
	{0x3815, 0x35},
	{0x3708, 0x64},
	{0x3709, 0x52},
	{0x3800, 0x00},
	{0x3801, 0x10},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x0a},
	{0x3805, 0x2f},
	{0x3806, 0x07},
	{0x3807, 0x9f},
	{0x3808, 0x02},
	{0x3809, 0x80},
	{0x380a, 0x01},
	{0x380b, 0xe0},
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
	{0x4004, 0x02},
	{0x4800, 0x34},
	{0x0100, 0x01},
};

/*
 * Centre crops of the full mode: its input window, a smaller ISP output
 * (0x3808-0x380b) moved by the output offset (0x3810-0x3813) so the crop
 * stays centred: X offset 16 + (2592 - w) / 2, Y offset 6 + (1944 - h) / 2.
 */
static const struct reg_sequence ov5647_2048x1536_crop[] = {
	{0x3808, 0x08}, {0x3809, 0x00},		/* output width 2048 */
	{0x380a, 0x06}, {0x380b, 0x00},		/* output height 1536 */
	{0x3810, 0x01}, {0x3811, 0x20},		/* X offset 288 */
	{0x3812, 0x00}, {0x3813, 0xd2},		/* Y offset 210 */
};

static const struct reg_sequence ov5647_2560x1920_crop[] = {
	{0x3808, 0x0a}, {0x3809, 0x00},		/* output width 2560 */
	{0x380a, 0x07}, {0x380b, 0x80},		/* output height 1920 */
	{0x3810, 0x00}, {0x3811, 0x20},		/* X offset 32 */
	{0x3812, 0x00}, {0x3813, 0x12},		/* Y offset 18 */
};

static const struct reg_sequence ov5647_2304x1728_crop[] = {
	{0x3808, 0x09}, {0x3809, 0x00},		/* output width 2304 */
	{0x380a, 0x06}, {0x380b, 0xc0},		/* output height 1728 */
	{0x3810, 0x00}, {0x3811, 0xa0},		/* X offset 160 */
	{0x3812, 0x00}, {0x3813, 0x72},		/* Y offset 114 */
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
		.link_freq_index = FREQ_INDEX_FULL,
		.hts		= 2844,
		.vts		= 0x7b0,
		.reg_list	= ov5647_2592x1944_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2592x1944_10bpp)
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
		.pixel_rate	= 87500000,
		.link_freq_index = FREQ_INDEX_FULL,
		.hts		= 2416,
		.vts		= 0x450,
		.reg_list	= ov5647_1080p30_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_1080p30_10bpp)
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
		.pixel_rate	= 87500000,
		.link_freq_index = FREQ_INDEX_FULL,
		.hts		= 1896,
		.vts		= 0x59b,
		.reg_list	= ov5647_2x2binned_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2x2binned_10bpp)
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
		.link_freq_index = FREQ_INDEX_VGA,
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
	 * The same CFA order as the 10-bit modes: on 6.18, whose tables leave
	 * the mirror bits at BGGR, the colour bars put the yellow bar dark only
	 * at (0,0) (blue) and the cyan bar only at (1,1) (red), in the 8-bit
	 * and 10-bit VGA and the 8-bit binned mode alike, on an SM1 Solitude
	 * with its capture in stream byte order.  Here the order follows the
	 * flips (ov5647_get_mbus_code8()); the table's code is the class only.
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
		.link_freq_index = FREQ_INDEX_VGA,
		.hts		= 1852,
		.vts		= 0x1f8,
		.reg_list	= ov5647_640x480_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_640x480_10bpp),
		.pll_ctrl0	= 0x18,
	},
	/*
	 * 8-bit variants of the full, 1080p and 2x2-binned modes, as the 8-bit
	 * VGA: the 10-bit tables with PLL_CTRL0 bit mode 0x8, at the tables'
	 * own rates.  Bayer order as the 10-bit modes (see the 8-bit VGA).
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
		.link_freq_index = FREQ_INDEX_FULL,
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
		.link_freq_index = FREQ_INDEX_FULL,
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
		.link_freq_index = FREQ_INDEX_FULL,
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
		.link_freq_index = FREQ_INDEX_FULL,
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
		.pixel_rate	= OV5647_RAW8_RATE(87500000),
		.link_freq_index = FREQ_INDEX_FULL,
		.hts		= OV5647_RAW8_1080P_HTS,
		.vts		= 0x450,
		.reg_list	= ov5647_1080p30_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_1080p30_10bpp),
		.pll_ctrl0	= 0x18,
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
		.pixel_rate	= OV5647_RAW8_RATE(87500000),
		.link_freq_index = FREQ_INDEX_FULL,
		.hts		= 1896,
		.vts		= 0x59b,
		.reg_list	= ov5647_2x2binned_10bpp,
		.num_regs	= ARRAY_SIZE(ov5647_2x2binned_10bpp),
		.pll_ctrl0	= 0x18,
	},
};

/* Default sensor mode is 2x2 binned 640x480 SBGGR10_1X10. */
#define OV5647_DEFAULT_MODE	(&ov5647_modes[3])
#define OV5647_DEFAULT_FORMAT	(ov5647_modes[3].format)

static int ov5647_set_virtual_channel(struct v4l2_subdev *sd, int channel)
{
	struct ov5647 *sensor = to_sensor(sd);

	return cci_update_bits(sensor->regmap, OV5647_REG_MIPI_CTRL14,
			       OV5647_REG_MIPI_CTRL14_CHANNEL_MASK,
			       channel << OV5647_REG_MIPI_CTRL14_CHANNEL_SHIFT,
			       NULL);
}

/* dt 0: the mode's own data type; otherwise label long packets with dt */
static int ov5647_set_long_pkt_dt(struct v4l2_subdev *sd, u8 dt)
{
	struct ov5647 *sensor = to_sensor(sd);
	int ret = 0;

	if (dt)
		cci_update_bits(sensor->regmap, OV5647_REG_MIPI_CTRL14,
				MIPI_CTRL14_DT_MASK, dt & MIPI_CTRL14_DT_MASK,
				&ret);
	cci_update_bits(sensor->regmap, OV5647_REG_MIPI_CTRL01,
			MIPI_CTRL01_LONG_DT_MANUAL,
			dt ? MIPI_CTRL01_LONG_DT_MANUAL : 0, &ret);

	return ret;
}

static int ov5647_set_mode(struct v4l2_subdev *sd)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct ov5647 *sensor = to_sensor(sd);
	u64 resetval, rdval;
	int ret;

	ret = cci_read(sensor->regmap, OV5647_SW_STANDBY, &rdval, NULL);
	if (ret < 0)
		return ret;

	ret = regmap_multi_reg_write(sensor->regmap, ov5647_common_regs,
				     ARRAY_SIZE(ov5647_common_regs));
	if (ret < 0) {
		dev_err(&client->dev, "write sensor common regs error\n");
		return ret;
	}

	ret = regmap_multi_reg_write(sensor->regmap, sensor->mode->reg_list,
				     sensor->mode->num_regs);
	if (ret < 0) {
		dev_err(&client->dev, "write sensor default regs error\n");
		return ret;
	}

	if (sensor->mode->pll_ctrl0) {
		ret = cci_write(sensor->regmap, OV5647_REG_PLL_CTRL0,
				sensor->mode->pll_ctrl0, NULL);
		if (ret < 0)
			return ret;
	}

	if (sensor->mode->extra_regs) {
		ret = regmap_multi_reg_write(sensor->regmap,
					     sensor->mode->extra_regs,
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
		ret = cci_write(sensor->regmap, OV5647_REG_BLC_CTRL02,
				OV5647_BLC_CTRL02_DEFAULT &
				~OV5647_BLC_CTRL02_AUTO_EN, NULL);
		cci_write(sensor->regmap, OV5647_REG_BLC_CTRL05,
			  OV5647_BLC_CTRL05_PER_CHANNEL, &ret);
		cci_write(sensor->regmap, OV5647_REG_BLC_TARGET,
			  OV5647_BLC_TARGET, &ret);
		if (ret < 0)
			return ret;
	}

	ret = ov5647_set_virtual_channel(sd, 0);
	if (ret < 0)
		return ret;

	ret = cci_read(sensor->regmap, OV5647_SW_STANDBY, &resetval, NULL);
	if (ret < 0)
		return ret;

	if (!(resetval & 0x01)) {
		dev_err(&client->dev, "Device was in SW standby");
		ret = cci_write(sensor->regmap, OV5647_SW_STANDBY, 0x01, NULL);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int ov5647_stream_stop(struct ov5647 *sensor)
{
	int ret = 0;

	cci_write(sensor->regmap, OV5647_REG_MIPI_CTRL00,
		  MIPI_CTRL00_CLOCK_LANE_GATE | MIPI_CTRL00_BUS_IDLE |
		  MIPI_CTRL00_CLOCK_LANE_DISABLE, &ret);
	cci_write(sensor->regmap, OV5647_REG_FRAME_OFF_NUMBER, 0x0f, &ret);
	cci_write(sensor->regmap, OV5640_REG_PAD_OUT, 0x01, &ret);

	return ret;
}

static int ov5647_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct ov5647 *sensor = to_sensor(sd);
	u8 val = MIPI_CTRL00_BUS_IDLE;
	int ret;

	sensor->blc_held_valid = false;
	ret = pm_runtime_resume_and_get(&client->dev);
	if (ret < 0)
		return ret;

	ret = ov5647_set_mode(sd);
	if (ret) {
		dev_err(&client->dev, "Failed to program sensor mode: %d\n", ret);
		goto done;
	}

	/*
	 * The mode table ends by leaving software standby, and the MIPI timing
	 * takes effect when streaming starts: stop, set HS-zero, restart.
	 */
	cci_write(sensor->regmap, OV5647_SW_STANDBY, 0x00, &ret);
	cci_write(sensor->regmap, OV5647_REG_HS_ZERO_MIN, OV5647_HS_ZERO_MIN_NS,
		  &ret);
	if (!ret) {
		mutex_lock(&sensor->dt_lock);
		ret = ov5647_set_long_pkt_dt(sd, sensor->long_pkt_dt);
		mutex_unlock(&sensor->dt_lock);
	}
	cci_write(sensor->regmap, OV5647_SW_STANDBY, 0x01, &ret);
	if (ret)
		goto done;

	/* Apply customized values from user when stream starts. */
	ret =  __v4l2_ctrl_handler_setup(sd->ctrl_handler);
	if (ret)
		goto done;

	if (sensor->clock_ncont)
		val |= MIPI_CTRL00_CLOCK_LANE_GATE |
		       MIPI_CTRL00_LINE_SYNC_ENABLE;

	cci_write(sensor->regmap, OV5647_REG_MIPI_CTRL00, val, &ret);
	cci_write(sensor->regmap, OV5647_REG_FRAME_OFF_NUMBER, 0x00, &ret);
	cci_write(sensor->regmap, OV5640_REG_PAD_OUT, 0x00, &ret);

done:
	if (ret)
		pm_runtime_put(&client->dev);
	else
		sensor->streaming = true;

	return ret;
}

static int ov5647_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct ov5647 *sensor = to_sensor(sd);
	int ret;

	/*
	 * No held black level past the stream. This runs under the state lock,
	 * which blc_hold_work takes, so the work is not waited for here: one
	 * already running finds streaming false and writes nothing.
	 */
	sensor->streaming = false;
	sensor->blc_held_valid = false;
	if (sensor->manual_blc)
		cancel_delayed_work(&sensor->blc_hold_work);

	ret = ov5647_stream_stop(sensor);

	pm_runtime_put(&client->dev);

	return ret;
}

static int ov5647_power_on(struct device *dev)
{
	struct ov5647 *sensor = dev_get_drvdata(dev);
	int ret, i;

	dev_dbg(dev, "OV5647 power on\n");

	ret = regulator_bulk_enable(OV5647_NUM_SUPPLIES, sensor->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}

	/* XVCLK must run before PWDN is released (datasheet power-up order). */
	ret = clk_prepare_enable(sensor->xclk);
	if (ret < 0) {
		dev_err(dev, "clk prepare enable failed\n");
		goto error_reg_disable;
	}

	ret = gpiod_set_value_cansleep(sensor->pwdn, 0);
	if (ret < 0) {
		dev_err(dev, "pwdn gpio set value failed: %d\n", ret);
		goto error_clk_disable;
	}

	msleep(PWDN_ACTIVE_DELAY_MS);

	/*
	 * After PWDN deassert the sensor's I2C slave may need several
	 * attempts before it answers.
	 */
	for (i = 0; i < 5; i++) {
		ret = regmap_multi_reg_write(sensor->regmap, sensor_oe_enable_regs,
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
	ret = ov5647_stream_stop(sensor);
	if (ret < 0) {
		dev_err(dev, "camera not available, check power\n");
		goto error_clk_disable;
	}

	return 0;

error_clk_disable:
	gpiod_set_value_cansleep(sensor->pwdn, 1);
	clk_disable_unprepare(sensor->xclk);
error_reg_disable:
	regulator_bulk_disable(OV5647_NUM_SUPPLIES, sensor->supplies);

	return ret;
}

static int ov5647_power_off(struct device *dev)
{
	struct ov5647 *sensor = dev_get_drvdata(dev);
	int ret;

	dev_dbg(dev, "OV5647 power off\n");

	ret = regmap_multi_reg_write(sensor->regmap, sensor_oe_disable_regs,
				     ARRAY_SIZE(sensor_oe_disable_regs));
	if (ret < 0)
		dev_dbg(dev, "disable oe failed\n");

	/* Enter software standby */
	ret = cci_update_bits(sensor->regmap, OV5647_SW_STANDBY, 0x01, 0x00, NULL);
	if (ret < 0)
		dev_dbg(dev, "software standby failed\n");

	clk_disable_unprepare(sensor->xclk);
	gpiod_set_value_cansleep(sensor->pwdn, 1);
	regulator_bulk_disable(OV5647_NUM_SUPPLIES, sensor->supplies);

	return 0;
}

#ifdef CONFIG_VIDEO_ADV_DEBUG
static int ov5647_sensor_get_register(struct v4l2_subdev *sd,
				      struct v4l2_dbg_register *reg)
{
	struct ov5647 *sensor = to_sensor(sd);
	int ret;
	u64 val;

	ret = cci_read(sensor->regmap, reg->reg & 0xff, &val, NULL);
	if (ret < 0)
		return ret;

	reg->val = val;
	reg->size = 1;

	return 0;
}

static int ov5647_sensor_set_register(struct v4l2_subdev *sd,
				      const struct v4l2_dbg_register *reg)
{
	struct ov5647 *sensor = to_sensor(sd);

	return cci_write(sensor->regmap, reg->reg & 0xff, reg->val & 0xff, NULL);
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

static const struct v4l2_subdev_video_ops ov5647_subdev_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

/*
 * This function returns the mbus code for the current settings of the HFLIP
 * and VFLIP controls.
 */
static u32 ov5647_get_mbus_code(struct v4l2_subdev *sd)
{
	struct ov5647 *sensor = to_sensor(sd);
	/* The control values are only 0 or 1. */
	int index =  sensor->hflip->val | (sensor->vflip->val << 1);

	static const u32 codes[4] = {
		MEDIA_BUS_FMT_SGBRG10_1X10,
		MEDIA_BUS_FMT_SBGGR10_1X10,
		MEDIA_BUS_FMT_SRGGB10_1X10,
		MEDIA_BUS_FMT_SGRBG10_1X10
	};

	return codes[index];
}

/*
 * The 8-bit Bayer order for the current flips.  The 8-bit modes are the
 * 10-bit tables in 8-bit MIPI mode, with the same mirror and flip registers,
 * so their CFA order is the 10-bit modes' order.
 */
static u32 ov5647_get_mbus_code8(struct v4l2_subdev *sd)
{
	switch (ov5647_get_mbus_code(sd)) {
	case MEDIA_BUS_FMT_SGBRG10_1X10:
		return MEDIA_BUS_FMT_SGBRG8_1X8;
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		return MEDIA_BUS_FMT_SRGGB8_1X8;
	case MEDIA_BUS_FMT_SGRBG10_1X10:
		return MEDIA_BUS_FMT_SGRBG8_1X8;
	default:
		return MEDIA_BUS_FMT_SBGGR8_1X8;
	}
}

/*
 * Mode classes: the 10-bit Bayer modes and the 8-bit Bayer modes.  Both Bayer classes report the order for the current flips.
 */
enum ov5647_code_class {
	OV5647_CLASS_RAW10,
	OV5647_CLASS_RAW8,
};

/*
 * Mode lookup key: the four Bayer orders of one depth are one class (the
 * sensor has one CFA order, returned in fmt).
 */
static enum ov5647_code_class ov5647_code_class(u32 code)
{
	switch (code) {
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SRGGB8_1X8:
		return OV5647_CLASS_RAW8;
	default:
		return OV5647_CLASS_RAW10;
	}
}

/*
 * The mbus code a mode produces: the Bayer order of its depth for the
 * current flips.
 */
static u32 ov5647_mode_code(struct v4l2_subdev *sd, u32 mode_code)
{
	switch (ov5647_code_class(mode_code)) {
	case OV5647_CLASS_RAW10:
		return ov5647_get_mbus_code(sd);
	default:
		return ov5647_get_mbus_code8(sd);
	}
}

static int ov5647_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	switch (code->index) {
	case 0:
		code->code = ov5647_get_mbus_code(sd);
		return 0;
	case 1:
		code->code = ov5647_get_mbus_code8(sd);
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov5647_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	enum ov5647_code_class class = ov5647_code_class(fse->code);
	const struct v4l2_mbus_framefmt *fmt;
	unsigned int i, n = 0;

	if (fse->code != ov5647_mode_code(sd, fse->code))
		return -EINVAL;

	/* Modes of the requested class, in table order. */
	for (i = 0; i < ARRAY_SIZE(ov5647_modes); i++) {
		fmt = &ov5647_modes[i].format;
		if (ov5647_code_class(fmt->code) != class)
			continue;
		if (n++ != fse->index)
			continue;
		fse->min_width = fmt->width;
		fse->max_width = fmt->width;
		fse->min_height = fmt->height;
		fse->max_height = fmt->height;
		return 0;
	}

	return -EINVAL;
}

/* Nearest-size mode of the class (10-bit Bayer, 8-bit Bayer) of @code. */
static const struct ov5647_mode *ov5647_find_mode(u32 code, u32 width,
						  u32 height)
{
	const struct ov5647_mode *best = NULL;
	u32 best_dist = U32_MAX;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ov5647_modes); i++) {
		const struct v4l2_mbus_framefmt *f = &ov5647_modes[i].format;
		u32 dist;

		if (ov5647_code_class(f->code) != ov5647_code_class(code))
			continue;
		dist = abs((int)f->width - (int)width) +
		       abs((int)f->height - (int)height);
		if (dist < best_dist) {
			best_dist = dist;
			best = &ov5647_modes[i];
		}
	}

	return best ? best : OV5647_DEFAULT_MODE;
}

static int ov5647_get_pad_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *sd_state,
			      struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *fmt = &format->format;
	const struct v4l2_mbus_framefmt *sensor_format;
	struct ov5647 *sensor = to_sensor(sd);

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
	/* A Bayer code we pass back must reflect the current h/vflips. */
	fmt->code = ov5647_mode_code(sd, sensor_format->code);

	return 0;
}

static int ov5647_set_pad_fmt(struct v4l2_subdev *sd,
			      const struct v4l2_subdev_client_info *ci,
			      struct v4l2_subdev_state *sd_state,
			      struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *fmt = &format->format;
	struct ov5647 *sensor = to_sensor(sd);
	const struct ov5647_mode *mode;

	mode = ov5647_find_mode(fmt->code, fmt->width, fmt->height);

	/* diag_width: the same timing as the 2560x1920 crop, another width */
	if (diag_width >= 640 && diag_width <= OV5647_PIXEL_ARRAY_WIDTH &&
	    !(diag_width % 8) && fmt->width == diag_width && mode->pll_ctrl0) {
		const struct ov5647_mode *base = NULL;
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(ov5647_modes); i++)
			if (ov5647_modes[i].pll_ctrl0 &&
			    ov5647_modes[i].format.width == 2560)
				base = &ov5647_modes[i];
		if (base) {
			unsigned int w = diag_width, h = OV5647_DIAG_HEIGHT;
			unsigned int xoff = 16 + (OV5647_PIXEL_ARRAY_WIDTH - w) / 2;
			unsigned int yoff = 6 + (1944 - h) / 2;
			struct reg_sequence *r = sensor->diag_regs;

			mutex_lock(&sensor->diag_lock);
			sensor->diag_mode = *base;
			sensor->diag_mode.format.width = w;
			sensor->diag_mode.format.height = h;
			sensor->diag_mode.crop.left = xoff + OV5647_PIXEL_ARRAY_LEFT;
			sensor->diag_mode.crop.top = yoff + OV5647_PIXEL_ARRAY_TOP;
			sensor->diag_mode.crop.width = w;
			sensor->diag_mode.crop.height = h;
			r[0] = (struct reg_sequence){ 0x3808, w >> 8 };
			r[1] = (struct reg_sequence){ 0x3809, w & 0xff };
			r[2] = (struct reg_sequence){ 0x380a, h >> 8 };
			r[3] = (struct reg_sequence){ 0x380b, h & 0xff };
			r[4] = (struct reg_sequence){ 0x3810, xoff >> 8 };
			r[5] = (struct reg_sequence){ 0x3811, xoff & 0xff };
			r[6] = (struct reg_sequence){ 0x3812, yoff >> 8 };
			r[7] = (struct reg_sequence){ 0x3813, yoff & 0xff };
			sensor->diag_mode.extra_regs = sensor->diag_regs;
			sensor->diag_mode.num_extra = ARRAY_SIZE(sensor->diag_regs);
			mutex_unlock(&sensor->diag_lock);
			mode = &sensor->diag_mode;
		}
	}

	/* Update the sensor mode and apply at it at streamon time. */
	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		*v4l2_subdev_state_get_format(sd_state, format->pad) = mode->format;
	} else {
		int exposure_max, exposure_def;
		int hblank, vblank;

		sensor->mode = mode;
		__v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate,
					 mode->pixel_rate, 1, mode->pixel_rate);

		hblank = mode->hts - mode->format.width;
		__v4l2_ctrl_modify_range(sensor->hblank, hblank,
					 OV5647_HTS_MAX - mode->format.width, 1,
					 hblank);
		__v4l2_ctrl_s_ctrl(sensor->hblank, hblank);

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

		__v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	}
	*fmt = mode->format;
	/* A Bayer code we pass back must reflect the current h/vflips. */
	fmt->code = ov5647_mode_code(sd, mode->format.code);

	return 0;
}

static int ov5647_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP: {
		struct ov5647 *sensor = to_sensor(sd);

		sel->r = *__ov5647_get_pad_crop(sensor, sd_state, sel->pad,
						sel->which);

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
	/* the code as sent: a 10-bit Bayer order follows the flips */
	fd->entry[0].pixelcode = ov5647_mode_code(&sensor->sd,
						  sensor->mode->format.code);
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = sensor->long_pkt_dt ? :
				   ov5647_native_dt(sensor->mode);
}

static int ov5647_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct ov5647 *sensor = to_sensor(sd);

	mutex_lock(&sensor->dt_lock);
	ov5647_fill_frame_desc(sensor, fd);
	mutex_unlock(&sensor->dt_lock);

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

	mutex_lock(&sensor->dt_lock);
	want = fd->entry[0].bus.csi2.dt;
	native = ov5647_native_dt(sensor->mode);
	if (!want || want == native)
		sensor->long_pkt_dt = 0;
	else if (want == MIPI_CSI2_DT_RAW8 && native == MIPI_CSI2_DT_RAW10)
		sensor->long_pkt_dt = MIPI_CSI2_DT_RAW8;
	ov5647_fill_frame_desc(sensor, fd);
	mutex_unlock(&sensor->dt_lock);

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
	.enable_streams		= ov5647_enable_streams,
	.disable_streams	= ov5647_disable_streams,
};

static const struct v4l2_subdev_ops ov5647_subdev_ops = {
	.core		= &ov5647_subdev_core_ops,
	.video		= &ov5647_subdev_video_ops,
	.pad		= &ov5647_subdev_pad_ops,
};

static int ov5647_detect(struct v4l2_subdev *sd)
{
	struct ov5647 *sensor = to_sensor(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	u64 read;
	int ret;

	ret = cci_write(sensor->regmap, OV5647_SW_RESET, 0x01, NULL);
	if (ret < 0)
		return ret;

	ret = cci_read(sensor->regmap, OV5647_REG_CHIPID, &read, NULL);
	if (ret < 0)
		return dev_err_probe(&client->dev, ret,
				     "failed to read chip id %x\n",
				     OV5647_REG_CHIPID);

	if (read != OV5647_CHIP_ID) {
		dev_err(&client->dev, "Chip ID expected 0x5647 got 0x%llx", read);
		return -ENODEV;
	}

	return cci_write(sensor->regmap, OV5647_SW_RESET, 0x00, NULL);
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
		{ 550, 551, 550, 551 }, { 568, 569, 567, 568 }, { 586, 587, 586, 587 },
		{ 607, 608, 606, 607 }, { 624, 625, 624, 625 }, { 639, 641, 639, 640 },
		{ 659, 660, 658, 659 }, { 677, 678, 677, 678 }, { 695, 696, 695, 696 },
		{ 714, 715, 713, 714 }, { 734, 735, 733, 735 }, { 754, 756, 754, 755 },
		{ 765, 766, 764, 766 }, { 788, 789, 787, 789 }, { 798, 800, 798, 799 },
		{ 823, 824, 822, 824 },
	},
	{	/* 4x */
		{ 552, 553, 551, 552 }, { 569, 570, 569, 570 }, { 588, 589, 587, 588 },
		{ 608, 609, 607, 608 }, { 626, 627, 625, 626 }, { 642, 643, 641, 642 },
		{ 660, 661, 660, 661 }, { 678, 679, 677, 679 }, { 697, 698, 696, 697 },
		{ 715, 717, 715, 716 }, { 735, 736, 734, 735 }, { 755, 757, 755, 756 },
		{ 766, 767, 765, 766 }, { 790, 791, 789, 790 }, { 800, 801, 799, 800 },
		{ 824, 825, 823, 824 },
	},
	{	/* 8x */
		{ 554, 555, 553, 553 }, { 572, 572, 570, 571 }, { 590, 591, 589, 590 },
		{ 610, 611, 609, 610 }, { 629, 630, 627, 628 }, { 645, 646, 643, 644 },
		{ 664, 664, 662, 663 }, { 682, 683, 680, 681 }, { 700, 701, 698, 700 },
		{ 718, 720, 717, 718 }, { 738, 739, 736, 737 }, { 759, 760, 757, 758 },
		{ 770, 771, 768, 769 }, { 793, 795, 791, 793 }, { 804, 805, 802, 803 },
		{ 828, 829, 825, 827 },
	},
	{	/* 16x */
		{ 529, 530, 528, 529 }, { 543, 543, 542, 542 }, { 564, 564, 562, 563 },
		{ 586, 587, 584, 586 }, { 602, 603, 601, 602 }, { 618, 619, 616, 617 },
		{ 635, 636, 634, 635 }, { 653, 654, 651, 652 }, { 672, 674, 671, 672 },
		{ 692, 693, 690, 691 }, { 713, 715, 711, 713 }, { 736, 737, 734, 735 },
		{ 741, 742, 739, 741 }, { 768, 769, 766, 767 }, { 773, 774, 771, 772 },
		{ 800, 802, 798, 799 },
	},
	{	/* 32x */
		{ 517, 518, 516, 516 }, { 529, 529, 527, 528 }, { 550, 551, 549, 549 },
		{ 574, 574, 572, 573 }, { 589, 590, 587, 588 }, { 604, 605, 603, 604 },
		{ 621, 622, 619, 620 }, { 638, 639, 637, 638 }, { 658, 659, 656, 658 },
		{ 678, 679, 676, 678 }, { 700, 701, 698, 699 }, { 724, 725, 721, 723 },
		{ 727, 728, 725, 726 }, { 754, 756, 752, 754 }, { 757, 759, 755, 757 },
		{ 786, 788, 784, 785 },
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
		{ 463, 462, 462, 462 }, { 481, 480, 480, 480 }, { 499, 499, 498, 499 },
		{ 520, 519, 519, 519 }, { 537, 537, 537, 537 }, { 553, 553, 553, 553 },
		{ 571, 571, 570, 571 }, { 589, 589, 589, 589 }, { 608, 608, 607, 608 },
		{ 627, 627, 626, 626 }, { 647, 647, 646, 647 }, { 668, 668, 667, 668 },
		{ 678, 678, 677, 678 }, { 701, 702, 701, 702 }, { 712, 712, 711, 712 },
		{ 737, 737, 736, 737 },
	},
	{	/* 4x */
		{ 464, 464, 463, 464 }, { 482, 482, 481, 482 }, { 501, 501, 500, 501 },
		{ 521, 521, 520, 521 }, { 539, 539, 538, 539 }, { 555, 555, 554, 555 },
		{ 572, 573, 571, 572 }, { 590, 591, 589, 590 }, { 610, 610, 608, 610 },
		{ 629, 629, 627, 629 }, { 648, 648, 646, 648 }, { 669, 669, 667, 669 },
		{ 679, 680, 677, 679 }, { 703, 704, 702, 704 }, { 713, 714, 711, 713 },
		{ 737, 738, 735, 738 },
	},
	{	/* 8x */
		{ 467, 467, 465, 467 }, { 485, 485, 483, 485 }, { 504, 504, 501, 504 },
		{ 524, 524, 522, 524 }, { 542, 543, 540, 542 }, { 558, 559, 556, 559 },
		{ 576, 577, 573, 576 }, { 594, 595, 592, 594 }, { 614, 614, 611, 614 },
		{ 632, 633, 629, 632 }, { 652, 653, 649, 652 }, { 672, 673, 669, 673 },
		{ 683, 685, 680, 684 }, { 707, 709, 704, 708 }, { 717, 719, 714, 718 },
		{ 742, 743, 738, 743 },
	},
	{	/* 16x */
		{ 441, 442, 440, 442 }, { 455, 456, 453, 456 }, { 476, 477, 474, 477 },
		{ 498, 500, 496, 499 }, { 515, 516, 512, 516 }, { 530, 532, 528, 532 },
		{ 546, 549, 544, 548 }, { 564, 566, 561, 566 }, { 584, 587, 581, 586 },
		{ 604, 606, 601, 606 }, { 625, 628, 622, 627 }, { 648, 651, 645, 650 },
		{ 653, 656, 650, 656 }, { 680, 683, 677, 683 }, { 684, 688, 681, 688 },
		{ 712, 716, 709, 716 },
	},
	{	/* 32x */
		{ 428, 430, 426, 430 }, { 440, 442, 437, 441 }, { 461, 464, 459, 463 },
		{ 485, 487, 482, 487 }, { 500, 503, 498, 503 }, { 515, 519, 513, 519 },
		{ 531, 535, 528, 534 }, { 548, 552, 546, 552 }, { 568, 573, 566, 572 },
		{ 589, 593, 586, 592 }, { 610, 615, 607, 614 }, { 635, 639, 631, 638 },
		{ 638, 642, 634, 641 }, { 666, 670, 662, 669 }, { 668, 673, 665, 672 },
		{ 697, 702, 693, 702 },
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
	const struct reg_sequence *rl;
	const u16 (*lv)[16][4];
	u32 g = clamp(gain, 16U, 1023U);
	unsigned int oct = fls(g) - 5;
	unsigned int step = (g >> oct) - 16;
	unsigned int creep, ch, swap;

	rl = sensor->mode->reg_list;
	lv = rl == ov5647_2x2binned_10bpp ? ov5647_blc_levels_binned :
	     rl == ov5647_2592x1944_10bpp ? ov5647_blc_levels_full :
	     rl == ov5647_1080p30_10bpp ? ov5647_blc_levels_1080p :
	     ov5647_blc_levels_vga;
	creep = (ov5647_blc_creep[oct] * (g & (BIT(oct) - 1))) >> oct;

	/* 1 swaps the columns of the cell */
	swap = sensor->hflip->val == sensor->vflip->val;

	for (ch = 0; ch < 4; ch++)
		cl[ch] = DIV_ROUND_CLOSEST(lv[oct][step][ch ^ swap] + creep, 4);
}

/* MAN0-3 (0x400c-0x4013), one 16-bit register a channel */
static int ov5647_write_blc_man(struct ov5647 *sensor, const int cl[4])
{
	unsigned int ch;
	int ret = 0;

	for (ch = 0; ch < 4; ch++)
		cci_write(sensor->regmap, OV5647_REG_BLC_MAN(ch), cl[ch], &ret);

	return ret;
}

/* MAN0-3 in register group 0, launched: the sensor takes them at once */
static int ov5647_launch_blc_man(struct ov5647 *sensor, const int cl[4])
{
	int ret = 0;

	cci_write(sensor->regmap, OV5647_REG_GROUP_ACCESS, OV5647_GROUP0_START,
		  &ret);
	if (!ret)
		ret = ov5647_write_blc_man(sensor, cl);
	cci_write(sensor->regmap, OV5647_REG_GROUP_ACCESS, OV5647_GROUP0_END,
		  &ret);
	cci_write(sensor->regmap, OV5647_REG_GROUP_ACCESS, OV5647_GROUP0_LAUNCH,
		  &ret);
	return ret;
}

/* 10 bits of gain, 2 in the high register */
static int ov5647_write_gain_regs(struct ov5647 *sensor, u32 val)
{
	return cci_write(sensor->regmap, OV5647_REG_GAIN, val & 0x3ff, NULL);
}

/* one frame at the current mode and vertical blanking, in microseconds */
static unsigned long ov5647_frame_us(struct ov5647 *sensor)
{
	u64 vts = sensor->mode->format.height + sensor->vblank->val;

	return div_u64((u64)sensor->mode->hts * vts * USEC_PER_SEC,
		       sensor->mode->pixel_rate);
}

/* under the handler lock: launch the held level if the sensor lacks it */
static int ov5647_blc_hold_launch(struct ov5647 *sensor)
{
	int ret;

	if (!sensor->blc_held_valid)
		return 0;
	sensor->blc_held_valid = false;
	if (!memcmp(sensor->blc_held, sensor->blc_last, sizeof(sensor->blc_last)))
		return 0;

	ret = ov5647_launch_blc_man(sensor, sensor->blc_held);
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

	mutex_lock(sensor->ctrls.lock);
	if (sensor->streaming && pm_runtime_get_if_in_use(&client->dev) > 0) {
		if (ov5647_blc_hold_launch(sensor))
			dev_err(&client->dev, "black level not written\n");
		pm_runtime_put(&client->dev);
	}
	mutex_unlock(sensor->ctrls.lock);
}

static int ov5647_s_analogue_gain(struct ov5647 *sensor, u32 val)
{
	int cl[4];
	int ret;

	/* The sensor's own calibration unless DT selects the manual level */
	if (!sensor->manual_blc)
		return ov5647_write_gain_regs(sensor, val);

	ov5647_blc_levels(sensor, val, cl);

	/*
	 * Outside a stream, the gain and its level together, so a stream
	 * starts on the right level.
	 */
	if (!sensor->streaming) {
		ret = ov5647_write_gain_regs(sensor, val);
		if (!ret)
			ret = ov5647_write_blc_man(sensor, cl);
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
		ret = ov5647_write_gain_regs(sensor, val);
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

static int ov5647_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov5647 *sensor = container_of(ctrl->handler,
					    struct ov5647, ctrls);
	struct v4l2_subdev *sd = &sensor->sd;
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret = 0;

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
		ret = cci_write(sensor->regmap, OV5647_REG_AWB,
				ctrl->val ? 1 : 0, NULL);
		break;
	case V4L2_CID_AUTOGAIN:
		/* Non-zero turns on AGC by clearing bit 1.*/
		ret = cci_update_bits(sensor->regmap, OV5647_REG_AEC_AGC, BIT(1),
				      ctrl->val ? 0 : BIT(1), NULL);
		break;
	case V4L2_CID_EXPOSURE_AUTO:
		/*
		 * Everything except V4L2_EXPOSURE_MANUAL turns on AEC by
		 * clearing bit 0.
		 */
		ret = cci_update_bits(sensor->regmap, OV5647_REG_AEC_AGC, BIT(0),
				      ctrl->val == V4L2_EXPOSURE_MANUAL ? BIT(0) : 0, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = ov5647_s_analogue_gain(sensor, ctrl->val);
		break;
	case V4L2_CID_EXPOSURE:
		/*
		 * Sensor has 20 bits, but the bottom 4 bits are fractions of a line
		 * which we leave as zero (and don't receive in "val").
		 */
		ret = cci_write(sensor->regmap, OV5647_REG_EXPOSURE,
				ctrl->val << 4, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(sensor->regmap, OV5647_REG_VTS,
				sensor->mode->format.height + ctrl->val, NULL);
		break;
	case V4L2_CID_HBLANK:
		ret = cci_write(sensor->regmap, OV5647_REG_HTS,
				sensor->mode->format.width + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->regmap, OV5647_REG_ISPCTRL3D,
				ov5647_test_pattern_val[ctrl->val], NULL);
		break;
	case V4L2_CID_HFLIP:
		/* There's an in-built hflip in the sensor, so account for that here. */
		ret = cci_update_bits(sensor->regmap, OV5647_REG_TIMING_TC_H, BIT(1),
				      ctrl->val ? 0 : BIT(1), NULL);
		break;
	case V4L2_CID_VFLIP:
		ret = cci_update_bits(sensor->regmap, OV5647_REG_TIMING_TC_V, BIT(1),
				      ctrl->val ? BIT(1) : 0, NULL);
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

static int ov5647_configure_regulators(struct device *dev,
				       struct ov5647 *sensor)
{
	for (unsigned int i = 0; i < OV5647_NUM_SUPPLIES; i++)
		sensor->supplies[i].supply = ov5647_supply_names[i];

	return devm_regulator_bulk_get(dev, OV5647_NUM_SUPPLIES,
				       sensor->supplies);
}

static int ov5647_init_controls(struct ov5647 *sensor)
{
	struct i2c_client *client = v4l2_get_subdevdata(&sensor->sd);
	struct v4l2_fwnode_device_properties props;
	int hblank, exposure_max, exposure_def;
	struct device *dev = &client->dev;
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(&sensor->ctrls, 14);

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
	sensor->pixel_rate = v4l2_ctrl_new_std(&sensor->ctrls, NULL,
					       V4L2_CID_PIXEL_RATE,
					       sensor->mode->pixel_rate,
					       sensor->mode->pixel_rate, 1,
					       sensor->mode->pixel_rate);

	hblank = sensor->mode->hts - sensor->mode->format.width;
	sensor->hblank = v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   OV5647_HTS_MAX -
					   sensor->mode->format.width, 1,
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

	sensor->hflip = v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);

	sensor->vflip = v4l2_ctrl_new_std(&sensor->ctrls, &ov5647_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);

	sensor->link_freq =
		v4l2_ctrl_new_int_menu(&sensor->ctrls, NULL, V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(ov5647_link_freqs) - 1,
				       sensor->mode->link_freq_index,
				       ov5647_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_fwnode_device_parse(dev, &props);

	v4l2_ctrl_new_fwnode_properties(&sensor->ctrls, &ov5647_ctrl_ops,
					&props);

	if (sensor->ctrls.error)
		goto handler_free;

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

static int ov5647_probe(struct i2c_client *client)
{
	struct device_node *np = client->dev.of_node;
	struct device *dev = &client->dev;
	struct ov5647 *sensor;
	struct v4l2_subdev *sd;
	u32 xclk_freq;
	int ret;

	sensor = devm_kzalloc_obj(dev, *sensor);
	if (!sensor)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &sensor->diag_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &sensor->dt_lock);
	if (ret)
		return ret;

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
	/* The mode tables assume 25 MHz; boards with 6-27 MHz XVCLK still probe. */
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

	ret = ov5647_configure_regulators(dev, sensor);
	if (ret)
		dev_err_probe(dev, ret, "Failed to get power regulators\n");

	if (sensor->manual_blc)
		INIT_DELAYED_WORK(&sensor->blc_hold_work, ov5647_blc_hold_work);

	sensor->mode = OV5647_DEFAULT_MODE;

	sd = &sensor->sd;
	v4l2_i2c_subdev_init(sd, client, &ov5647_subdev_ops);
	sd->internal_ops = &ov5647_subdev_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;

	ret = ov5647_init_controls(sensor);
	if (ret)
		return ret;

	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &sensor->pad);
	if (ret < 0)
		goto ctrl_handler_free;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap)) {
		ret = dev_err_probe(dev, PTR_ERR(sensor->regmap),
				    "Failed to init CCI\n");
		goto entity_cleanup;
	}

	ret = ov5647_power_on(dev);
	if (ret)
		goto entity_cleanup;

	ret = ov5647_detect(sd);
	if (ret < 0)
		goto power_off;

	sd->state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(sd);
	if (ret < 0) {
		ret = dev_err_probe(dev, ret, "failed to init subdev\n");
		goto power_off;
	}

	/* Enable runtime PM and turn off the device */
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(sd);
	if (ret < 0)
		goto v4l2_subdev_cleanup;

	pm_runtime_idle(dev);

	dev_dbg(dev, "OmniVision OV5647 camera driver probed\n");

	return 0;

v4l2_subdev_cleanup:
	v4l2_subdev_cleanup(sd);
power_off:
	ov5647_power_off(dev);
entity_cleanup:
	media_entity_cleanup(&sd->entity);
ctrl_handler_free:
	v4l2_ctrl_handler_free(&sensor->ctrls);

	return ret;
}

static void ov5647_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov5647 *sensor = to_sensor(sd);

	v4l2_async_unregister_subdev(&sensor->sd);
	/*
	 * No stream or control write can queue the held black level any more;
	 * the work takes the handler's lock, so it goes before the handler.
	 */
	if (sensor->manual_blc)
		cancel_delayed_work_sync(&sensor->blc_hold_work);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sensor->sd.entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	v4l2_device_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		ov5647_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static const struct dev_pm_ops ov5647_pm_ops = {
	SET_RUNTIME_PM_OPS(ov5647_power_off, ov5647_power_on, NULL)
};

static const struct i2c_device_id ov5647_id[] = {
	{ .name = "ov5647" },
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
