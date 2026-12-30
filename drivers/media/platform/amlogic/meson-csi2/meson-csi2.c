// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson MIPI CSI-2 Receiver
 *
 * Copyright (C) 2018 Amlogic, Inc. All rights reserved
 */

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>

#include <media/mipi-csi2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/*
 * Runtime-tunable CSI-2 host parameters.
 * Set via /sys/module/meson_csi2/parameters/
 */
static unsigned int settle_ms = 120;
module_param(settle_ms, uint, 0644);
MODULE_PARM_DESC(settle_ms, "Post-stream settle delay in ms (default 120)");

static unsigned int debug_regs;
module_param(debug_regs, uint, 0644);
MODULE_PARM_DESC(debug_regs, "Dump extra host registers on stream start");

static bool diag;
module_param(diag, bool, 0644);
MODULE_PARM_DESC(diag, "Log link state and sample errors for 500 ms at stream start");

/* A test tool: fail one stream start where the sensor would fail it */
static unsigned int fail_start;
module_param(fail_start, uint, 0644);
MODULE_PARM_DESC(fail_start, "Test: fail the Nth stream start from now as a sensor error would (default 0, off)");

/*
 * CSI-2 Host registers (Synopsys DWC MIPI CSI-2 v1.02)
 *
 * Register map for v1.02 (VERSION = 0x3130322a):
 *   0x020: ERR1 (interrupt status 1)
 *   0x024: ERR2 (interrupt status 2)
 *   0x028: MASK1 (interrupt mask 1)
 *   0x02c: MASK2 (interrupt mask 2)
 *   0x030: PHY_TST_CTRL0
 *   0x034: PHY_TST_CTRL1
 *
 * Note: v1.30+ has a different interrupt register layout at 0x020+
 * with separate PHY_FATAL, PKT_FATAL, FRAME_FATAL etc. registers.
 * Those do NOT exist on v1.02 and overlap with PHY_TST_CTRL0/1.
 */
#define CSI2_HOST_N_LANES		0x004
#define CSI2_HOST_PHY_SHUTDOWNZ		0x008
#define CSI2_HOST_DPHY_RSTZ		0x00c
#define CSI2_HOST_CSI2_RESETN		0x010
#define CSI2_HOST_PHY_STATE		0x014
#define CSI2_HOST_DATA_IDS_1		0x018
#define CSI2_HOST_DATA_IDS_2		0x01c
#define CSI2_HOST_ERR1			0x020
#define CSI2_HOST_ERR2			0x024
#define CSI2_HOST_MASK1			0x028
#define CSI2_HOST_MASK2			0x02c
#define CSI2_HOST_PHY_TST_CTRL0		0x030
#define CSI2_HOST_PHY_TST_CTRL1		0x034
#define CSI2_HOST_VERSION		0x000

#define MESON_CSI2_LANES_MAX	4

enum meson_csi2_pads {
	MESON_CSI2_PAD_SINK,
	MESON_CSI2_PAD_SOURCE,
	MESON_CSI2_PAD_MAX,
};

struct meson_csi2_fmt {
	u32	code;
	u8	bpp;
};

struct meson_csi2_priv {
	struct device			*dev;
	void __iomem			*base;
	struct phy			*dphy;

	struct mutex			lock;

	u8				num_lanes;

	struct v4l2_subdev		subdev;
	struct v4l2_ctrl_handler	ctrls;		/* empty: see probe */
	struct v4l2_async_notifier	notifier;
	struct media_pad		pads[MESON_CSI2_PAD_MAX];

	struct v4l2_subdev		*source_subdev;
	int				source_pad;

	unsigned long			hs_settle;	/* ps, from the link frequency */
};

/*
 * Settle-time scan with the sensor streaming, a measurement tool for a new
 * link rate (off by default; the PHY takes the D-PHY hs_settle from the
 * link frequency).  Once the sensor streams, try each hs_settle in
 * SETTLE_SCAN_STEP_PS steps up to SETTLE_SCAN_MAX steps for one frame
 * time, mark it clean when the host saw no start-of-transmission, CRC or
 * ECC error, keep the middle of the longest clean run (logged), and
 * restart the sensor.  Without a decision it goes back to the link
 * frequency's hs_settle.  It finds the right window, but changing the value
 * mid-stream costs frames: about one start in five then delivers nothing
 * (02069-02071: 8/12, 9/12, 13/16), while a fixed value gives 16/16.
 * The PHY's ths_settle parameter or DT override wins (the PHY then
 * ignores these writes).
 */
static bool settle_scan;
module_param(settle_scan, bool, 0644);
MODULE_PARM_DESC(settle_scan, "Measure D-PHY THS_SETTLE against host errors at stream on (default 0)");

#define SETTLE_SCAN_MAX		32	/* steps: 5..160 ns */
#define SETTLE_SCAN_STEP_PS	5000	/* one 200 MHz PHY clock */
#define SETTLE_SCAN_DWELL_MS	20	/* > one 60 fps frame */
/* ERR1: SoT sync [3:0], CRC [27:24], ECC double [28]; ERR2: SoT [7:4], ECC corrected [11:8] */
#define SETTLE_ERR1_MASK	(GENMASK(3, 0) | GENMASK(27, 24) | BIT(28))
#define SETTLE_ERR2_MASK	GENMASK(11, 4)

static const struct meson_csi2_fmt formats[] = {
	{ .code = MEDIA_BUS_FMT_YUYV8_1X16,   .bpp = 16, },
	{ .code = MEDIA_BUS_FMT_UYVY8_1X16,   .bpp = 16, },
	{ .code = MEDIA_BUS_FMT_YVYU8_1X16,   .bpp = 16, },
	{ .code = MEDIA_BUS_FMT_VYUY8_1X16,   .bpp = 16, },
	{ .code = MEDIA_BUS_FMT_SBGGR8_1X8,   .bpp = 8, },
	{ .code = MEDIA_BUS_FMT_SGBRG8_1X8,   .bpp = 8, },
	{ .code = MEDIA_BUS_FMT_SGRBG8_1X8,   .bpp = 8, },
	{ .code = MEDIA_BUS_FMT_SRGGB8_1X8,   .bpp = 8, },
	{ .code = MEDIA_BUS_FMT_Y8_1X8,       .bpp = 8, },
	{ .code = MEDIA_BUS_FMT_SBGGR10_1X10, .bpp = 10, },
	{ .code = MEDIA_BUS_FMT_SGBRG10_1X10, .bpp = 10, },
	{ .code = MEDIA_BUS_FMT_SGRBG10_1X10, .bpp = 10, },
	{ .code = MEDIA_BUS_FMT_SRGGB10_1X10, .bpp = 10, },
	{ .code = MEDIA_BUS_FMT_RGB565_1X16,  .bpp = 16, },
	{ .code = MEDIA_BUS_FMT_RGB888_1X24,  .bpp = 24, },
	{ .code = MEDIA_BUS_FMT_BGR888_1X24,  .bpp = 24, },
};

static const struct meson_csi2_fmt *meson_csi2_get_fmt_by_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(formats); i++)
		if (formats[i].code == code)
			return &formats[i];

	return NULL;
}

static inline
struct meson_csi2_priv *v4l2_subdev_to_meson_csi2(struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct meson_csi2_priv, subdev);
}

/*
 * The SM1 adapter has no RAW10 unpack.  Given RAW10-labelled packets it
 * passes 640 bytes of each 800-byte 640-pixel line to VDIN, every low-bits
 * byte and three high bytes in four; given RAW8-labelled packets it passes
 * the payload byte for byte.  So for a 10-bit format ask the sensor to label
 * its long packets RAW8 (the packed RAW10 payload unchanged), and for any
 * other format to send its own type.  A sensor without set_frame_desc keeps
 * its own labels.
 *
 * The G12B adapter feeding the ISP (a subdev downstream of this one, the
 * capture bridge's direct mode) unpacks RAW10 itself: given RAW8 labels it
 * hands the ISP each packed byte as a sample, so it gets the sensor's own.
 */
static bool meson_csi2_sink_unpacks_raw10(struct meson_csi2_priv *csi2)
{
	struct media_pad *remote =
		media_pad_remote_pad_first(&csi2->pads[MESON_CSI2_PAD_SOURCE]);

	return remote && is_media_entity_v4l2_subdev(remote->entity);
}

static void meson_csi2_set_source_dt(struct meson_csi2_priv *csi2, u8 bpp)
{
	struct v4l2_mbus_frame_desc fd = {
		.type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2,
		.num_entries = 1,
	};
	int ret;

	if (bpp == 10 && !meson_csi2_sink_unpacks_raw10(csi2))
		fd.entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW8;
	ret = v4l2_subdev_call(csi2->source_subdev, pad, set_frame_desc,
			       csi2->source_pad, &fd);
	if (ret && ret != -ENOIOCTLCMD)
		dev_warn(csi2->dev, "sensor set_frame_desc: %d\n", ret);
	else if (!ret)
		dev_dbg(csi2->dev, "sensor long packets: data type 0x%02x\n",
			fd.entry[0].bus.csi2.dt);
}

static int meson_csi2_configure_dphy(struct meson_csi2_priv *csi2)
{
	struct media_pad *src_pad =
		&csi2->source_subdev->entity.pads[csi2->source_pad];
	union phy_configure_opts opts = { };
	struct phy_configure_opts_mipi_dphy *cfg = &opts.mipi_dphy;
	struct v4l2_subdev_format sd_fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = MESON_CSI2_PAD_SINK,
	};
	const struct meson_csi2_fmt *fmt;
	s64 link_freq;
	int ret;

	ret = v4l2_subdev_call_state_active(&csi2->subdev, pad, get_fmt,
					    &sd_fmt);
	if (ret < 0)
		return ret;

	fmt = meson_csi2_get_fmt_by_code(sd_fmt.format.code);

	link_freq = v4l2_get_link_freq(src_pad,
				       fmt->bpp, 2 * csi2->num_lanes);
	if (link_freq < 0)
		return link_freq;

	dev_dbg(csi2->dev, "PHY config: link_freq=%lld bpp=%u lanes=%u fmt=0x%x\n",
		link_freq, fmt->bpp, csi2->num_lanes, sd_fmt.format.code);

	meson_csi2_set_source_dt(csi2, fmt->bpp);

	ret = phy_mipi_dphy_get_default_config_for_hsclk(link_freq,
							 csi2->num_lanes, cfg);
	if (ret)
		return ret;

	ret = phy_configure(csi2->dphy, &opts);
	if (ret)
		return ret;

	csi2->hs_settle = cfg->hs_settle;

	return 0;
}

static void meson_csi2_set_settle(struct meson_csi2_priv *csi2,
				  unsigned long hs_settle)
{
	union phy_configure_opts opts = { };

	/* the powered PHY converts hs_settle (ps) to THS_SETTLE in its clock cycles */
	opts.mipi_dphy.hs_settle = hs_settle;
	opts.mipi_dphy.lanes = csi2->num_lanes;
	phy_configure(csi2->dphy, &opts);
}

static bool meson_csi2_scan_settle(struct meson_csi2_priv *csi2)
{
	char map[SETTLE_SCAN_MAX + 1];
	unsigned int v, run = 0, clean = 0, best_len = 0, best_start = 0;

	for (v = 1; v <= SETTLE_SCAN_MAX; v++) {
		u32 err1, err2;

		meson_csi2_set_settle(csi2, v * SETTLE_SCAN_STEP_PS);
		readl(csi2->base + CSI2_HOST_ERR1);	/* read clears */
		readl(csi2->base + CSI2_HOST_ERR2);
		msleep(SETTLE_SCAN_DWELL_MS);
		err1 = readl(csi2->base + CSI2_HOST_ERR1) & SETTLE_ERR1_MASK;
		err2 = readl(csi2->base + CSI2_HOST_ERR2) & SETTLE_ERR2_MASK;

		if (!err1 && !err2) {
			map[v - 1] = '+';
			clean++;
			if (++run > best_len) {
				best_len = run;
				best_start = v + 1 - run;
			}
		} else {
			map[v - 1] = '.';
			run = 0;
		}
	}
	map[SETTLE_SCAN_MAX] = '\0';

	/* nothing clean, or nothing failing (no traffic): back to the link's value */
	if (!clean || clean == SETTLE_SCAN_MAX) {
		meson_csi2_set_settle(csi2, csi2->hs_settle);
		dev_warn(csi2->dev, "settle scan %u..%u ns: %s -> no decision, hs_settle %lu ps\n",
			 SETTLE_SCAN_STEP_PS / 1000,
			 SETTLE_SCAN_MAX * SETTLE_SCAN_STEP_PS / 1000, map,
			 csi2->hs_settle);
		return false;
	}

	v = best_start + (best_len - 1) / 2;
	meson_csi2_set_settle(csi2, v * SETTLE_SCAN_STEP_PS);
	dev_info(csi2->dev, "settle scan %u..%u ns: %s -> hs_settle %u ps\n",
		 SETTLE_SCAN_STEP_PS / 1000,
		 SETTLE_SCAN_MAX * SETTLE_SCAN_STEP_PS / 1000, map,
		 v * SETTLE_SCAN_STEP_PS);
	return true;
}

static irqreturn_t meson_csi2_irq(int irq, void *data)
{
	struct meson_csi2_priv *csi2 = data;
	u32 err1, err2;

	/* v1.02: read ERR1/ERR2 to clear interrupt status */
	err1 = readl(csi2->base + CSI2_HOST_ERR1);
	err2 = readl(csi2->base + CSI2_HOST_ERR2);

	if (!err1 && !err2)
		return IRQ_NONE;

	return IRQ_HANDLED;
}

static int meson_csi2_start(struct meson_csi2_priv *csi2)
{
	int ret;

	ret = phy_init(csi2->dphy);
	if (ret)
		return ret;

	ret = meson_csi2_configure_dphy(csi2);
	if (ret)
		goto err_phy_exit;

	/*
	 * Init sequence matching BSP (aphy_cfg + dphy_cfg + host_cfg):
	 * 1. Power on D-PHY (analog bias + digital timing/mux)
	 * 2. Configure DWC host: RESETN toggle, DPHY_RSTZ, N_LANES, PHY_SHUTDOWNZ
	 * 3. Start sensor
	 */

	/* Power on D-PHY: analog bias + CNTL3, then digital timing + lane mux */
	ret = phy_power_on(csi2->dphy);
	if (ret)
		goto err_phy_exit;

	/*
	 * DWC Host register dump BEFORE any writes — understand defaults.
	 * Critical for debugging: do DPHY_RSTZ/PHY_SHUTDOWNZ default to
	 * active (1) or shutdown (0) after power-on?
	 */
	dev_dbg(csi2->dev,
		"host VERSION=0x%08x pre-init: RESETN=0x%x DPHY_RSTZ=0x%x PHY_SHUTDOWNZ=0x%x N_LANES=0x%x PHY_STATE=0x%x\n",
		readl(csi2->base + CSI2_HOST_VERSION),
		readl(csi2->base + CSI2_HOST_CSI2_RESETN),
		readl(csi2->base + CSI2_HOST_DPHY_RSTZ),
		readl(csi2->base + CSI2_HOST_PHY_SHUTDOWNZ),
		readl(csi2->base + CSI2_HOST_N_LANES),
		readl(csi2->base + CSI2_HOST_PHY_STATE));

	/*
	 * BSP init_am_mipi_csi2_host() (mipi_hw.c:190-198):
	 *   1. RESETN = 1 (just write 1, no toggle)
	 *   2. N_LANES = (lanes - 1) & 3
	 *   3. MASK1 = 0
	 *   4. MASK2 = 0
	 *   udelay(1)
	 *
	 * BSP does NOT write PHY_SHUTDOWNZ or DPHY_RSTZ.
	 * BSP does NOT toggle RESETN (0→1), just writes 1.
	 *
	 * However, we also write PHY_SHUTDOWNZ=1 and DPHY_RSTZ=1
	 * in case they defaulted to 0 after power domain enable.
	 */
	writel(1, csi2->base + CSI2_HOST_CSI2_RESETN);
	writel(1, csi2->base + CSI2_HOST_DPHY_RSTZ);
	writel((csi2->num_lanes - 1) & 3, csi2->base + CSI2_HOST_N_LANES);
	writel(1, csi2->base + CSI2_HOST_PHY_SHUTDOWNZ);
	writel(0, csi2->base + CSI2_HOST_MASK1);
	writel(0, csi2->base + CSI2_HOST_MASK2);
	udelay(1);

	dev_dbg(csi2->dev,
		"host post-init: RESETN=0x%x DPHY_RSTZ=0x%x PHY_SHUTDOWNZ=0x%x N_LANES=0x%x PHY_STATE=0x%x\n",
		readl(csi2->base + CSI2_HOST_CSI2_RESETN),
		readl(csi2->base + CSI2_HOST_DPHY_RSTZ),
		readl(csi2->base + CSI2_HOST_PHY_SHUTDOWNZ),
		readl(csi2->base + CSI2_HOST_N_LANES),
		readl(csi2->base + CSI2_HOST_PHY_STATE));

	/* Start sensor streaming */
	if (fail_start && !--fail_start) {
		dev_warn(csi2->dev, "fail_start: failing this stream start\n");
		ret = -EIO;
		goto err_host_reset;
	}
	ret = v4l2_subdev_call(csi2->source_subdev, video, s_stream, true);
	if (ret)
		goto err_host_reset;

	msleep(settle_ms);

	/*
	 * A scan that sees no error at any value saw no traffic: the data
	 * lanes sat out of stop state (PHY_STATE 0x500) though the sensor
	 * reported streaming.  Restart the sensor, so the lanes get a fresh
	 * LP-11 -> HS entry, and scan again (up to two more times).  After
	 * the scan, restart the sensor once more so the stream begins clean
	 * under the chosen value: the scan's bad values leave something
	 * disturbed (02070: 9 of 12 starts deliver frames after a scan, 12 of
	 * 12 with THS_SETTLE fixed and no scan).
	 */
	if (settle_scan) {
		int tries;

		for (tries = 0; tries < 4; tries++) {
			bool decided = tries < 3 && meson_csi2_scan_settle(csi2);

			v4l2_subdev_call(csi2->source_subdev, video, s_stream, false);
			msleep(20);
			ret = v4l2_subdev_call(csi2->source_subdev, video, s_stream, true);
			if (ret)
				goto err_host_reset;
			msleep(settle_ms);
			if (decided || tries == 3)
				break;
		}
	}

	/* Bring-up diagnostics (diag=1): link state and 500 ms of error samples */
	if (diag) {
		u32 phy1, phy2, err1, err2, ids1, ids2;
		int i;

		err1 = readl(csi2->base + CSI2_HOST_ERR1);
		err2 = readl(csi2->base + CSI2_HOST_ERR2);
		phy1 = readl(csi2->base + CSI2_HOST_PHY_STATE);
		ids1 = readl(csi2->base + CSI2_HOST_DATA_IDS_1);
		ids2 = readl(csi2->base + CSI2_HOST_DATA_IDS_2);

		dev_info(csi2->dev,
			 "post-stream: PHY_STATE=0x%x ERR1=0x%08x ERR2=0x%08x\n",
			 phy1, err1, err2);

		/* Decode ERR1 bits */
		if (err1 & 0xf)
			dev_info(csi2->dev, "  ERR1: SoT_sync_err lanes=0x%x\n",
				 err1 & 0xf);
		if (err1 & 0xf0)
			dev_info(csi2->dev, "  ERR1: frame_bndry_match VC=0x%x\n",
				 (err1 >> 4) & 0xf);
		if (err1 & 0xf00)
			dev_info(csi2->dev, "  ERR1: frame_seq VC=0x%x\n",
				 (err1 >> 8) & 0xf);
		if (err1 & 0xf000)
			dev_info(csi2->dev, "  ERR1: frame_data VC=0x%x\n",
				 (err1 >> 12) & 0xf);
		if (err1 & 0xf0000)
			dev_info(csi2->dev, "  ERR1: line_bndry_match DI=0x%x\n",
				 (err1 >> 16) & 0xf);
		if (err1 & 0xf00000)
			dev_info(csi2->dev, "  ERR1: line_seq DI=0x%x\n",
				 (err1 >> 20) & 0xf);
		if (err1 & 0xf000000)
			dev_info(csi2->dev, "  ERR1: CRC VC=0x%x\n",
				 (err1 >> 24) & 0xf);
		if (err1 & BIT(28))
			dev_info(csi2->dev, "  ERR1: ECC_DOUBLE (uncorrectable)\n");

		/* Decode ERR2 bits */
		if (err2 & 0xf)
			dev_info(csi2->dev, "  ERR2: esc_err lanes=0x%x\n",
				 err2 & 0xf);
		if (err2 & 0xf0)
			dev_info(csi2->dev, "  ERR2: SoT_err lanes=0x%x\n",
				 (err2 >> 4) & 0xf);
		if (err2 & 0xf00)
			dev_info(csi2->dev, "  ERR2: ECC_corrected VC=0x%x\n",
				 (err2 >> 8) & 0xf);
		if (err2 & 0xf000)
			dev_info(csi2->dev, "  ERR2: data_id VC=0x%x\n",
				 (err2 >> 12) & 0xf);

		dev_info(csi2->dev,
			 "  DATA_IDS_1=0x%x DATA_IDS_2=0x%x\n", ids1, ids2);

		/*
		 * Rapid PHY_STATE sampling: capture all unique values over
		 * 1000 reads to build histogram of PHY states.
		 * This tells us if data lanes EVER leave stop state.
		 */
		{
			u32 seen[16];
			int seen_cnt = 0;
			int j;

			for (i = 0; i < 1000; i++) {
				phy2 = readl(csi2->base + CSI2_HOST_PHY_STATE);
				for (j = 0; j < seen_cnt; j++)
					if (seen[j] == phy2)
						break;
				if (j == seen_cnt && seen_cnt < 16)
					seen[seen_cnt++] = phy2;
			}
			dev_info(csi2->dev, "  PHY_STATE histogram (%d unique):\n",
				 seen_cnt);
			for (j = 0; j < seen_cnt; j++)
				dev_info(csi2->dev,
					 "    0x%03x: clk_stop=%d clk_hs=%d d0_stop=%d d1_stop=%d d0_ulps=%d d1_ulps=%d\n",
					 seen[j],
					 !!(seen[j] & BIT(10)),
					 !!(seen[j] & BIT(8)),
					 !!(seen[j] & BIT(4)),
					 !!(seen[j] & BIT(5)),
					 !!(seen[j] & BIT(0)),
					 !!(seen[j] & BIT(1)));
		}

		/* Clear errors and sample new ones over 500ms */
		err1 = readl(csi2->base + CSI2_HOST_ERR1);
		err2 = readl(csi2->base + CSI2_HOST_ERR2);
		for (i = 0; i < 5; i++) {
			msleep(100);
			err1 = readl(csi2->base + CSI2_HOST_ERR1);
			err2 = readl(csi2->base + CSI2_HOST_ERR2);
			if (err1 || err2)
				dev_info(csi2->dev,
					 "  sample[%d]: ERR1=0x%08x ERR2=0x%08x\n",
					 i, err1, err2);
		}
	}

	return 0;

err_host_reset:
	writel(0, csi2->base + CSI2_HOST_CSI2_RESETN);
	phy_power_off(csi2->dphy);
err_phy_exit:
	phy_exit(csi2->dphy);
	return ret;
}

static void meson_csi2_stop(struct meson_csi2_priv *csi2)
{
	v4l2_subdev_call(csi2->source_subdev, video, s_stream, false);

	/* Mask interrupts */
	writel(0xffffffff, csi2->base + CSI2_HOST_MASK1);
	writel(0xffffffff, csi2->base + CSI2_HOST_MASK2);

	/* BSP csiphy_reset() order: PHY_SHUTDOWNZ=0, DPHY_RSTZ=0, CSI2_RESETN=0 */
	writel(0, csi2->base + CSI2_HOST_PHY_SHUTDOWNZ);
	writel(0, csi2->base + CSI2_HOST_DPHY_RSTZ);
	writel(0, csi2->base + CSI2_HOST_CSI2_RESETN);

	phy_power_off(csi2->dphy);
	phy_exit(csi2->dphy);
}

static int meson_csi2_s_stream(struct v4l2_subdev *subdev, int enable)
{
	struct meson_csi2_priv *csi2 = v4l2_subdev_to_meson_csi2(subdev);
	int ret = 0;

	mutex_lock(&csi2->lock);

	if (enable)
		ret = meson_csi2_start(csi2);
	else
		meson_csi2_stop(csi2);

	mutex_unlock(&csi2->lock);
	return ret;
}

static int meson_csi2_enum_mbus_code(struct v4l2_subdev *subdev,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_mbus_code_enum *code_enum)
{
	if (code_enum->index >= ARRAY_SIZE(formats))
		return -EINVAL;

	code_enum->code = formats[code_enum->index].code;

	return 0;
}

static int meson_csi2_set_fmt(struct v4l2_subdev *subdev,
			      const struct v4l2_subdev_client_info *ci,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *format)
{
	struct meson_csi2_priv *csi2 = container_of(subdev, struct meson_csi2_priv, subdev);
	struct v4l2_mbus_framefmt *fmt;

	/* No transcoding, source and sink formats must match. */
	if (format->pad != MESON_CSI2_PAD_SINK)
		return v4l2_subdev_get_fmt(subdev, state, format);

	if (!meson_csi2_get_fmt_by_code(format->format.code))
		format->format.code = formats[0].code;

	format->format.field = V4L2_FIELD_NONE;

	/*
	 * Propagate the format to the sensor first and keep what it chose: the
	 * sink format sets the PHY's link frequency (bits per pixel), so it
	 * must be the code the sensor really sends.  An OV5647 asked for 8-bit
	 * Bayer falls back to its RAW10 mode; keeping the requested RAW8 code
	 * here put link_freq at 8/10 of the real rate and the D-PHY saw SoT
	 * errors on both lanes and no frame.
	 */
	if (csi2->source_subdev) {
		struct v4l2_subdev_format sd_fmt = *format;
		int ret;

		sd_fmt.pad = 0;
		ret = v4l2_subdev_call(csi2->source_subdev, pad, set_fmt,
				       NULL, NULL, &sd_fmt);
		if (!ret && meson_csi2_get_fmt_by_code(sd_fmt.format.code)) {
			format->format.code = sd_fmt.format.code;
			format->format.width = sd_fmt.format.width;
			format->format.height = sd_fmt.format.height;
		}
	}

	/* Set sink format */
	fmt = v4l2_subdev_state_get_format(state, format->pad);
	*fmt = format->format;

	/* Propagate to source */
	fmt = v4l2_subdev_state_get_format(state, MESON_CSI2_PAD_SOURCE);
	*fmt = format->format;

	return 0;
}

static int meson_csi2_init_state(struct v4l2_subdev *subdev,
				 struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format format = {
		.pad = MESON_CSI2_PAD_SINK,
		.format = {
			.width = 640,
			.height = 480,
			.code = MEDIA_BUS_FMT_UYVY8_1X16,
			.field = V4L2_FIELD_NONE,
			.colorspace = V4L2_COLORSPACE_SRGB,
			.ycbcr_enc = V4L2_YCBCR_ENC_601,
			.quantization = V4L2_QUANTIZATION_LIM_RANGE,
			.xfer_func = V4L2_XFER_FUNC_SRGB,
		},
	};

	return meson_csi2_set_fmt(subdev, NULL, state, &format);
}

static const struct v4l2_subdev_pad_ops meson_csi2_pad_ops = {
	.enum_mbus_code	= meson_csi2_enum_mbus_code,
	.get_fmt	= v4l2_subdev_get_fmt,
	.set_fmt	= meson_csi2_set_fmt,
};

static const struct v4l2_subdev_video_ops meson_csi2_video_ops = {
	.s_stream	= meson_csi2_s_stream,
};

static const struct v4l2_subdev_ops meson_csi2_subdev_ops = {
	.video		= &meson_csi2_video_ops,
	.pad		= &meson_csi2_pad_ops,
};

static const struct v4l2_subdev_internal_ops meson_csi2_internal_ops = {
	.init_state	= meson_csi2_init_state,
};

static const struct media_entity_operations meson_csi2_media_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int meson_csi2_async_bound(struct v4l2_async_notifier *notifier,
				  struct v4l2_subdev *s_subdev,
				  struct v4l2_async_connection *asd)
{
	struct v4l2_subdev *subdev = notifier->sd;
	struct meson_csi2_priv *csi2 = v4l2_subdev_to_meson_csi2(subdev);

	csi2->source_pad = media_entity_get_fwnode_pad(&s_subdev->entity,
						       asd->match.fwnode,
						       MEDIA_PAD_FL_SOURCE);
	if (csi2->source_pad < 0) {
		dev_err(csi2->dev, "Couldn't find output pad for subdev %s\n",
			s_subdev->name);
		return csi2->source_pad;
	}

	csi2->source_subdev = s_subdev;

	dev_dbg(csi2->dev, "Bound %s pad: %d\n", s_subdev->name,
		csi2->source_pad);

	return media_create_pad_link(&csi2->source_subdev->entity,
				     csi2->source_pad,
				     &csi2->subdev.entity, 0,
				     MEDIA_LNK_FL_ENABLED |
				     MEDIA_LNK_FL_IMMUTABLE);
}

static const struct v4l2_async_notifier_operations meson_csi2_notifier_ops = {
	.bound		= meson_csi2_async_bound,
};

static int meson_csi2_parse_dt(struct meson_csi2_priv *csi2)
{
	struct v4l2_fwnode_endpoint v4l2_ep = { .bus_type = 0 };
	struct v4l2_async_connection *asd;
	struct fwnode_handle *fwh;
	struct device_node *ep;
	int ret;

	/*
	 * No sensor yet: a camera is a plug-in module, whose DT overlay adds
	 * this endpoint, possibly after this probe (a runtime overlay). Defer
	 * rather than fail, so the probe is retried once the overlay's devices
	 * bind; the sensor, a consumer of this device through its endpoint,
	 * waits on that.
	 */
	ep = of_graph_get_endpoint_by_regs(csi2->dev->of_node, 0, 0);
	if (!ep)
		return dev_err_probe(csi2->dev, -EPROBE_DEFER,
				     "no sensor endpoint on port 0\n");

	fwh = of_fwnode_handle(ep);
	ret = v4l2_fwnode_endpoint_parse(fwh, &v4l2_ep);
	if (ret) {
		dev_err(csi2->dev, "Could not parse v4l2 endpoint\n");
		of_node_put(ep);
		return ret;
	}

	if (v4l2_ep.bus_type != V4L2_MBUS_CSI2_DPHY) {
		dev_err(csi2->dev, "Unsupported media bus type: 0x%x\n",
			v4l2_ep.bus_type);
		of_node_put(ep);
		return -EINVAL;
	}

	csi2->num_lanes = v4l2_ep.bus.mipi_csi2.num_data_lanes;
	if (csi2->num_lanes > MESON_CSI2_LANES_MAX) {
		dev_err(csi2->dev, "Unsupported number of data-lanes: %d\n",
			csi2->num_lanes);
		of_node_put(ep);
		return -EINVAL;
	}

	v4l2_async_subdev_nf_init(&csi2->notifier, &csi2->subdev);

	asd = v4l2_async_nf_add_fwnode_remote(&csi2->notifier, fwh,
					      struct v4l2_async_connection);
	of_node_put(ep);
	if (IS_ERR(asd)) {
		v4l2_async_nf_cleanup(&csi2->notifier);
		return PTR_ERR(asd);
	}

	csi2->notifier.ops = &meson_csi2_notifier_ops;

	ret = v4l2_async_nf_register(&csi2->notifier);
	if (ret)
		v4l2_async_nf_cleanup(&csi2->notifier);

	return ret;
}

static int meson_csi2_probe(struct platform_device *pdev)
{
	struct meson_csi2_priv *csi2;
	int ret, irq;

	/*
	 * devm, so it outlives the devm IRQ below: the shared handler reads
	 * csi2->base, and devm frees the IRQ only after remove() or a failed
	 * probe returns (CONFIG_DEBUG_SHIRQ even calls the handler then).
	 */
	csi2 = devm_kzalloc(&pdev->dev, sizeof(*csi2), GFP_KERNEL);
	if (!csi2)
		return -ENOMEM;

	platform_set_drvdata(pdev, csi2);
	csi2->dev = &pdev->dev;
	mutex_init(&csi2->lock);

	csi2->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(csi2->base)) {
		ret = PTR_ERR(csi2->base);
		goto err_free_priv;
	}

	/* Register IRQ handler to prevent spurious interrupt lockups */
	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		ret = devm_request_irq(&pdev->dev, irq, meson_csi2_irq,
				       IRQF_SHARED, "meson-csi2", csi2);
		if (ret)
			dev_warn(&pdev->dev, "Failed to request IRQ: %d\n", ret);
	}

	csi2->dphy = devm_phy_get(&pdev->dev, "dphy");
	if (IS_ERR(csi2->dphy)) {
		ret = PTR_ERR(csi2->dphy);
		if (ret != -EPROBE_DEFER)
			dev_err(&pdev->dev, "Couldn't get D-PHY\n");
		goto err_free_priv;
	}

	ret = meson_csi2_parse_dt(csi2);
	if (ret)
		goto err_free_priv;

	csi2->subdev.owner = THIS_MODULE;
	csi2->subdev.dev = &pdev->dev;
	v4l2_subdev_init(&csi2->subdev, &meson_csi2_subdev_ops);
	csi2->subdev.internal_ops = &meson_csi2_internal_ops;
	v4l2_set_subdevdata(&csi2->subdev, &pdev->dev);
	snprintf(csi2->subdev.name, sizeof(csi2->subdev.name),
		 "%s.%s", KBUILD_MODNAME, dev_name(&pdev->dev));

	csi2->subdev.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	csi2->pads[MESON_CSI2_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	csi2->pads[MESON_CSI2_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	csi2->subdev.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	csi2->subdev.entity.ops = &meson_csi2_media_ops;

	ret = media_entity_pads_init(&csi2->subdev.entity, MESON_CSI2_PAD_MAX,
				     csi2->pads);
	if (ret)
		goto err_cleanup;

	ret = v4l2_subdev_init_finalize(&csi2->subdev);
	if (ret)
		goto err_cleanup;

	/*
	 * An empty control handler of our own.  A subdev node without one
	 * takes the V4L2 device's, the capture node's, which carries the
	 * sensor's controls: the receiver's node then listed them and failed
	 * to subscribe their events.  They belong to the sensor's node.
	 */
	v4l2_ctrl_handler_init(&csi2->ctrls, 0);
	csi2->subdev.ctrl_handler = &csi2->ctrls;

	ret = v4l2_async_register_subdev(&csi2->subdev);
	if (ret < 0)
		goto err_free_ctrls;

	dev_info(&pdev->dev, "Probed CSI-2 receiver with %u lanes\n",
		 csi2->num_lanes);

	return 0;

err_free_ctrls:
	v4l2_ctrl_handler_free(&csi2->ctrls);
	v4l2_subdev_cleanup(&csi2->subdev);
err_cleanup:
	v4l2_async_nf_unregister(&csi2->notifier);
	v4l2_async_nf_cleanup(&csi2->notifier);
	media_entity_cleanup(&csi2->subdev.entity);
err_free_priv:
	return ret;
}

static void meson_csi2_remove(struct platform_device *pdev)
{
	struct meson_csi2_priv *csi2 = platform_get_drvdata(pdev);

	v4l2_async_nf_unregister(&csi2->notifier);
	v4l2_async_nf_cleanup(&csi2->notifier);
	v4l2_async_unregister_subdev(&csi2->subdev);
	v4l2_ctrl_handler_free(&csi2->ctrls);
	v4l2_subdev_cleanup(&csi2->subdev);
	media_entity_cleanup(&csi2->subdev.entity);
}

static const struct of_device_id meson_csi2_of_table[] = {
	{ .compatible = "amlogic,g12a-csi2" },
	{ },
};
MODULE_DEVICE_TABLE(of, meson_csi2_of_table);

static struct platform_driver meson_csi2_driver = {
	.probe	= meson_csi2_probe,
	.remove = meson_csi2_remove,
	.driver	= {
		.name		= "meson-csi2",
		.of_match_table	= meson_csi2_of_table,
	},
};
module_platform_driver(meson_csi2_driver);

MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_DESCRIPTION("Amlogic Meson MIPI CSI-2 Receiver");
MODULE_LICENSE("GPL");
