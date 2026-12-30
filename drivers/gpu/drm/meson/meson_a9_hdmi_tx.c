// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * HDMI transmitter of the Amlogic A9 SoC
 *
 * Copyright (C) 2026 Da Xue <da@libre.computer>
 *
 * The transmitter has two register blocks. "top" is Amlogic's wrapper with
 * 32-bit registers: clock gates, resets, interrupts and hot plug. "core" is the
 * transmitter itself, with byte registers. The datasheet describes only the
 * wrapper. Names, addresses and values of the core registers are from the vendor
 * driver, which is:
 * Copyright (c) 2019 Amlogic, Inc. All rights reserved.
 *
 * Supported: RGB with 8 bits per component at up to 340 MHz, that is, without
 * scrambling, and PCM audio with 2 to 8 channels over I2S. HDCP, deep colour,
 * YCbCr and compressed audio are not supported yet.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/hdmi.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/workqueue.h>

#include <drm/display/drm_hdmi_helper.h>
#include <drm/display/drm_hdmi_state_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_lock.h>

#include <sound/asoundef.h>
#include <sound/hdmi-codec.h>

/* Wrapper */
#define TOP_SW_RESET			0x000
#define TOP_CLK_CNTL			0x004
#define  TOP_CLK_PIXEL_EN		BIT(0)
#define  TOP_CLK_TMDS_EN		BIT(1)
/* Not in the datasheet. The vendor sets it and calls it a TMDS clock enable */
#define  TOP_CLK_TMDS_EN2		BIT(2)
#define  TOP_CLK_I2S_EN			BIT(3)
/* The clock that CTS is measured with: S/PDIF, or else the I2S master clock */
#define  TOP_CLK_ACR_SPDIF		BIT(13)
#define TOP_HPD_FILTER			0x008
#define  TOP_RXSENSE_GLITCH_WIDTH	GENMASK(31, 28)
#define  TOP_HPD_GLITCH_WIDTH		GENMASK(15, 12)
#define TOP_INTR_MASKN			0x00c
#define TOP_INTR_STAT			0x010
#define TOP_INTR_STAT_CLR		0x014
#define  TOP_INTR_HPD_RISE		BIT(1)
#define  TOP_INTR_HPD_FALL		BIT(2)
#define  TOP_INTR_ALL			GENMASK(8, 0)
#define TOP_BIST_CNTL			0x018
#define  TOP_BIST_TMDS_SEL		GENMASK(14, 12)
#define  TOP_BIST_TMDS_SEL_NORMAL	1
#define TOP_TMDS_CLK_PTTN_01		0x028
#define TOP_TMDS_CLK_PTTN_23		0x02c
/* Five ones, then five zeros: a clock at a tenth of the bit rate */
#define  TOP_TMDS_CLK_PTTN_DIV10	0x001f001f
#define TOP_TMDS_CLK_PTTN_CNTL		0x030
#define  TOP_TMDS_CLK_PTTN_LOAD		BIT(0)
#define TOP_STAT0			0x038
#define  TOP_STAT0_HPD			BIT(0)
#define TOP_INFILTER			0x074
#define  TOP_INFILTER_DDC_CLK_DIV	GENMASK(26, 24)
#define TOP_SEC_SCRATCH			0x07c
#define  TOP_CORE_ACCESS_EN		BIT(0)
#define TOP_HV_ACTIVE			0x08c
#define  TOP_VACTIVE			GENMASK(30, 16)
#define  TOP_HACTIVE			GENMASK(14, 0)
#define TOP_HDCP14_MIN_SIZE		0x0d0
#define TOP_HDCP22_MIN_SIZE		0x0d4

/* Core: DDC controller */
#define DDC_TARGET			0x0003
#define DDC_SEGM			0x0004
#define DDC_OFFSET			0x0005
#define DDC_DIN_CNT1			0x0006
#define DDC_DIN_CNT2			0x0007
#define DDC_STATUS			0x0008
#define  DDC_STATUS_BUS_LOW		BIT(6)
#define  DDC_STATUS_NACK		BIT(5)
#define  DDC_STATUS_IN_PROGRESS		BIT(4)
#define DDC_CMD				0x0009
#define  DDC_CMD_SEGMENT_READ		0x04
#define  DDC_CMD_CLEAR_FIFO		0x09
#define  DDC_CMD_CLOCK_RESET		0x0a
#define  DDC_CMD_ABORT			0x0f
#define DDC_DATA			0x000a
#define DDC_DOUT_CNT			0x000b
#define  DDC_DOUT_CNT_MASK		GENMASK(4, 0)
#define DDC_FIFO_SIZE			16

/* Core: link and video */
#define AON_CYP_CTL			0x0018
#define  AON_CYP_CTL_TPI_RST		BIT(3)
#define  AON_CYP_CTL_MODE		GENMASK(1, 0)
#define SOC_FUNC_SEL			0x010b
#define CLKPWD				0x010d
#define PWD_SRST			0x0110
#define  PWD_SRST_LOGIC			BIT(0)
#define  PWD_SRST_VIDEO_FIFO		BIT(1)
#define  PWD_SRST_TMDS_FIFO		BIT(2)
#define PCLK2TMDS_MISC0			0x012a
#define  PCLK2TMDS_MISC0_DE_GEN		GENMASK(1, 0)
#define PCLK2TMDS_MISC1			0x012b
#define  PCLK2TMDS_MISC1_BYPASS		BIT(4)
#define CLK_DIV_CNTRL			0x012f
#define SYS_STAT			0x0201
#define  SYS_STAT_STABLE		BIT(0)
#define CLKRATIO			0x0235
#define P2T_CTRL			0x0236
#define  P2T_CTRL_NULL_PKT_EN		BIT(6)
#define HDPLL_FIX0			0x023d
#define  HDPLL_FIX0_SYNC_DETECT		BIT(0)
#define PKT_FILTER_0			0x0245
#define TMDS_CTRL4			0x0278
#define  TMDS_CTRL4_FIXED_SLOT		BIT(1)
#define FRL_LINK_RATE_CONFIG		0x029d
#define  FRL_LINK_RATE			GENMASK(3, 0)
#define TEST_TXCTRL			0x02ca
#define  TEST_TXCTRL_HDMI		BIT(1)
#define SW_RST				0x0319
#define SCRCTL				0x0900
#define  SCRCTL_HDMI2_ON		BIT(5)
#define VP_INPUT_SYNC_ADJUST_CONFIG	0x0b1c
#define VP_OUTPUT_MAPPING_L		0x0b44
#define VP_OUTPUT_MAPPING_H		0x0b45
/* Each output component from the same input component */
#define  VP_OUTPUT_MAPPING_STRAIGHT	0x0440
#define VP_OUTPUT_MASK			0x0b46

/* Core: packets */
#define TPI_SC				0x061a
#define  TPI_SC_HDMI			BIT(0)
#define  TPI_SC_AVMUTE_SET		BIT(3)
#define  TPI_SC_AVMUTE_CLEAR		BIT(7)
#define TPI_INFO_FSEL			0x06bf
#define  TPI_INFO_FSEL_AVI		0
#define  TPI_INFO_FSEL_AUDIO		2
#define  TPI_INFO_FSEL_VENDOR		5
#define TPI_INFO_B0			0x06c0
#define TPI_INFO_SIZE			31
#define TPI_INFO_EN			0x06df
/* Enable, repeat and ready, always used together */
#define  TPI_INFO_EN_REPEAT		0xe0
#define GCP_CNTL			0x06e1
#define  GCP_CNTL_MERGE			BIT(0)
#define GCP_CUR_STAT			0x06e5
#define  GCP_CUR_STAT_PHASE		GENMASK(6, 5)
#define VTEM_CTRL			0x06ed
#define GEN5_CTRL			0x06f7
#define TPI_DDC_MASTER_EN		0x06f8
#define  TPI_DDC_MASTER_HW_EN		BIT(7)

/* Core: audio. Only used while the audio clock is on */
#define FREQ_SVAL			0x0a02
#define  FREQ_SVAL_MCLK_128FS		0
/* 20 bits, low byte first */
#define N_SVAL1				0x0a03
#define N_SVAL2				0x0a04
#define N_SVAL3				0x0a05
#define ACR_CTS_CLK_DIV			0x0a0e
#define  ACR_CTS_CLK_DIV_FRL		BIT(4)
#define AUD_EN				0x0a13
#define  AUD_EN_IN			BIT(1)
#define  AUD_EN_PACKETS			BIT(0)
#define AUD_MODE			0x0a14
#define  AUD_MODE_I2S_LANES		GENMASK(7, 4)
#define SPDIF_SSMPL2			0x0a19
#define SPDIF_ERTH			0x0a1b
#define I2S_IN_MAP			0x0a1c
/* Data line n carries channels 2n and 2n + 1 */
#define  I2S_IN_MAP_STRAIGHT		0xe4
#define I2S_IN_CTRL			0x0a1d
#define I2S_CHST(n)			(0x0a1e + (n))
#define I2S_CHST_COUNT			5
#define ASRC				0x0a25
#define I2S_IN_SIZE			0x0a26
#define  I2S_IN_SIZE_24			0x0b
#define AIP_RST				0x0a2c
#define  AIP_RST_AUDIO			BIT(0)
#define AIP_HDMI2MHL			0x0a2d
#define AUDP_TXCTRL			0x0a2f
#define  AUDP_TXCTRL_MUTE		BIT(7)
/* Sample packets for up to 8 channels, not 2 */
#define  AUDP_TXCTRL_LAYOUT1		BIT(1)
#define TPI_AUD_CONFIG			0x0a62
#define  TPI_AUD_CONFIG_SIZE		GENMASK(7, 6)
#define  TPI_AUD_CONFIG_SIZE_24		3
#define  TPI_AUD_CONFIG_MUTE		BIT(4)

#define MESON_A9_HDMI_MAX_TMDS_RATE	340000000

/*
 * The sound card and the display start and stop on their own. The audio
 * registers are programmed when a stream is prepared and the link is on,
 * whichever comes last, and again after every mode set.
 */
struct meson_a9_hdmi_audio {
	/* Protects all below, the audio registers and TOP_CLK_CNTL */
	struct mutex lock;
	struct clk *clk;
	/* 0 while there is no link that can carry audio */
	unsigned long long tmds_char_rate;
	struct hdmi_audio_infoframe infoframe;
	unsigned int sample_rate;
	unsigned int channels;
	u8 status[I2S_CHST_COUNT];
	bool prepared;
	bool muted;
	/* The clock is on and the registers are programmed */
	bool on;
};

struct meson_a9_hdmi {
	struct drm_bridge bridge;
	struct device *dev;
	void __iomem *top;
	phys_addr_t top_phys;
	void __iomem *core;
	struct clk *pixel_clk;
	struct clk *fe_clk;
	struct phy *phy;
	struct reset_control_bulk_data resets[2];
	struct meson_sm_firmware *sm;
	/* Only one DDC transfer at a time */
	struct mutex ddc_lock;
	struct meson_a9_hdmi_audio audio;
	struct work_struct link_type_work;
	bool phy_configured;
	bool clocks_on;
	bool phy_on;
	/* The running link is HDMI, not DVI */
	bool link_is_hdmi;
};

#define bridge_to_meson_a9_hdmi(x) \
	container_of(x, struct meson_a9_hdmi, bridge)

static void core_write(struct meson_a9_hdmi *hdmi, unsigned int reg, u8 val)
{
	writeb(val, hdmi->core + reg);
}

static u8 core_read(struct meson_a9_hdmi *hdmi, unsigned int reg)
{
	return readb(hdmi->core + reg);
}

static void core_update(struct meson_a9_hdmi *hdmi, unsigned int reg, u8 mask,
			u8 val)
{
	core_write(hdmi, reg, (core_read(hdmi, reg) & ~mask) | val);
}

static void core_pulse(struct meson_a9_hdmi *hdmi, unsigned int reg, u8 bit)
{
	core_update(hdmi, reg, bit, bit);
	core_update(hdmi, reg, bit, 0);
}

/* DDC */

static void meson_a9_hdmi_ddc_reset(struct meson_a9_hdmi *hdmi)
{
	core_write(hdmi, DDC_CMD, DDC_CMD_ABORT);
	udelay(2);
	core_write(hdmi, DDC_CMD, DDC_CMD_CLOCK_RESET);
}

static int meson_a9_hdmi_ddc_wait_idle(struct meson_a9_hdmi *hdmi)
{
	u8 status;
	int ret;

	ret = readb_poll_timeout(hdmi->core + DDC_STATUS, status,
				 !(status & DDC_STATUS_IN_PROGRESS),
				 500, 10 * USEC_PER_MSEC);
	if (!ret)
		return 0;

	meson_a9_hdmi_ddc_reset(hdmi);

	return readb_poll_timeout(hdmi->core + DDC_STATUS, status,
				  !(status & DDC_STATUS_IN_PROGRESS),
				  500, 10 * USEC_PER_MSEC);
}

static int meson_a9_hdmi_ddc_fifo_read(struct meson_a9_hdmi *hdmi, u8 *buf,
				       size_t len)
{
	ktime_t timeout = ktime_add_ms(ktime_get(), 200);
	unsigned int count;
	u8 status;

	while (len) {
		count = core_read(hdmi, DDC_DOUT_CNT) & DDC_DOUT_CNT_MASK;
		if (count > min_t(size_t, len, DDC_FIFO_SIZE))
			return -EIO;

		if (count) {
			len -= count;
			while (count--)
				*buf++ = core_read(hdmi, DDC_DATA);
			continue;
		}

		status = core_read(hdmi, DDC_STATUS);
		if (status & (DDC_STATUS_BUS_LOW | DDC_STATUS_NACK)) {
			core_write(hdmi, DDC_STATUS, 0);
			return -ENXIO;
		}

		if (ktime_after(ktime_get(), timeout))
			return -ETIMEDOUT;

		usleep_range(500, 1000);
	}

	return 0;
}

static int meson_a9_hdmi_read_edid_block(void *context, u8 *buf,
					 unsigned int block, size_t len)
{
	struct meson_a9_hdmi *hdmi = context;
	int ret;

	guard(mutex)(&hdmi->ddc_lock);

	core_update(hdmi, TPI_DDC_MASTER_EN, TPI_DDC_MASTER_HW_EN,
		    TPI_DDC_MASTER_HW_EN);

	ret = meson_a9_hdmi_ddc_wait_idle(hdmi);
	if (ret)
		goto out;

	core_write(hdmi, DDC_TARGET, DDC_ADDR << 1);
	core_write(hdmi, DDC_SEGM, block / 2);
	core_write(hdmi, DDC_OFFSET, (block % 2) * EDID_LENGTH);
	core_write(hdmi, DDC_CMD, DDC_CMD_CLEAR_FIFO);
	core_write(hdmi, DDC_DIN_CNT2, len >> 8);
	core_write(hdmi, DDC_DIN_CNT1, len & 0xff);
	core_write(hdmi, DDC_CMD, DDC_CMD_SEGMENT_READ);

	/* The byte count is not valid immediately after the FIFO was cleared */
	usleep_range(2000, 3000);

	ret = meson_a9_hdmi_ddc_fifo_read(hdmi, buf, len);
	if (ret)
		meson_a9_hdmi_ddc_reset(hdmi);
out:
	core_update(hdmi, TPI_DDC_MASTER_EN, TPI_DDC_MASTER_HW_EN, 0);
	if (ret)
		dev_dbg(hdmi->dev, "EDID block %u: error %d\n", block, ret);

	return ret;
}

/* Packets */

static void meson_a9_hdmi_clear_infoframe(struct meson_a9_hdmi *hdmi, u8 sel)
{
	core_write(hdmi, TPI_INFO_FSEL, sel);
	core_write(hdmi, TPI_INFO_EN, 0);
}

static int meson_a9_hdmi_write_infoframe(struct meson_a9_hdmi *hdmi, u8 sel,
					 const u8 *buffer, size_t len)
{
	unsigned int i;

	if (len > TPI_INFO_SIZE)
		return -EINVAL;

	meson_a9_hdmi_clear_infoframe(hdmi, sel);

	for (i = 0; i < TPI_INFO_SIZE; i++)
		core_write(hdmi, TPI_INFO_B0 + i, i < len ? buffer[i] : 0);

	core_write(hdmi, TPI_INFO_EN, TPI_INFO_EN_REPEAT);

	return 0;
}

static int meson_a9_hdmi_bridge_clear_avi_infoframe(struct drm_bridge *bridge)
{
	meson_a9_hdmi_clear_infoframe(bridge_to_meson_a9_hdmi(bridge),
				      TPI_INFO_FSEL_AVI);

	return 0;
}

static int meson_a9_hdmi_bridge_write_avi_infoframe(struct drm_bridge *bridge,
						    const u8 *buffer, size_t len)
{
	return meson_a9_hdmi_write_infoframe(bridge_to_meson_a9_hdmi(bridge),
					     TPI_INFO_FSEL_AVI, buffer, len);
}

static int meson_a9_hdmi_bridge_clear_hdmi_infoframe(struct drm_bridge *bridge)
{
	meson_a9_hdmi_clear_infoframe(bridge_to_meson_a9_hdmi(bridge),
				      TPI_INFO_FSEL_VENDOR);

	return 0;
}

static int meson_a9_hdmi_bridge_write_hdmi_infoframe(struct drm_bridge *bridge,
						     const u8 *buffer, size_t len)
{
	return meson_a9_hdmi_write_infoframe(bridge_to_meson_a9_hdmi(bridge),
					     TPI_INFO_FSEL_VENDOR, buffer, len);
}

static int meson_a9_hdmi_bridge_clear_audio_infoframe(struct drm_bridge *bridge)
{
	meson_a9_hdmi_clear_infoframe(bridge_to_meson_a9_hdmi(bridge),
				      TPI_INFO_FSEL_AUDIO);

	return 0;
}

static int meson_a9_hdmi_bridge_write_audio_infoframe(struct drm_bridge *bridge,
						      const u8 *buffer, size_t len)
{
	return meson_a9_hdmi_write_infoframe(bridge_to_meson_a9_hdmi(bridge),
					     TPI_INFO_FSEL_AUDIO, buffer, len);
}

static void meson_a9_hdmi_set_avmute(struct meson_a9_hdmi *hdmi, bool mute)
{
	/* The packet is sent when one of the two bits goes from 0 to 1 */
	core_update(hdmi, TPI_SC, TPI_SC_AVMUTE_SET | TPI_SC_AVMUTE_CLEAR, 0);
	core_update(hdmi, TPI_SC, 0,
		    mute ? TPI_SC_AVMUTE_SET : TPI_SC_AVMUTE_CLEAR);
}

/* Audio */

static void meson_a9_hdmi_audio_set_mute(struct meson_a9_hdmi *hdmi, bool mute)
{
	core_update(hdmi, AUD_EN, AUD_EN_PACKETS, mute ? 0 : AUD_EN_PACKETS);
	core_update(hdmi, AUDP_TXCTRL, AUDP_TXCTRL_MUTE,
		    mute ? AUDP_TXCTRL_MUTE : 0);
	core_update(hdmi, TPI_AUD_CONFIG, TPI_AUD_CONFIG_MUTE,
		    mute ? TPI_AUD_CONFIG_MUTE : 0);
}

/* In the order of the vendor driver */
static void meson_a9_hdmi_audio_setup(struct meson_a9_hdmi *hdmi)
{
	const struct meson_a9_hdmi_audio *audio = &hdmi->audio;
	unsigned int lanes = DIV_ROUND_UP(audio->channels, 2);
	unsigned int i, n, cts;
	u32 val;

	core_update(hdmi, AIP_RST, AIP_RST_AUDIO, AIP_RST_AUDIO);
	core_update(hdmi, SPDIF_SSMPL2, BIT(5), 0);

	val = readl(hdmi->top + TOP_CLK_CNTL);
	val &= ~TOP_CLK_ACR_SPDIF;
	val |= TOP_CLK_I2S_EN;
	writel(val, hdmi->top + TOP_CLK_CNTL);

	core_write(hdmi, AIP_HDMI2MHL, 0);
	core_write(hdmi, PKT_FILTER_0, 0x02);
	core_write(hdmi, ASRC, 0);
	core_write(hdmi, VP_INPUT_SYNC_ADJUST_CONFIG, 0x01);
	core_write(hdmi, AUDP_TXCTRL, AUDP_TXCTRL_MUTE |
		   (audio->channels > 2 ? AUDP_TXCTRL_LAYOUT1 : 0));

	/* The hardware measures CTS */
	drm_hdmi_acr_get_n_cts(audio->tmds_char_rate, audio->sample_rate, &n, &cts);
	core_update(hdmi, ACR_CTS_CLK_DIV, ACR_CTS_CLK_DIV_FRL, 0);
	core_write(hdmi, N_SVAL1, n & 0xff);
	core_write(hdmi, N_SVAL2, (n >> 8) & 0xff);
	core_write(hdmi, N_SVAL3, n >> 16);
	core_write(hdmi, FREQ_SVAL, FREQ_SVAL_MCLK_128FS);

	core_write(hdmi, TPI_AUD_CONFIG, TPI_AUD_CONFIG_MUTE |
		   FIELD_PREP(TPI_AUD_CONFIG_SIZE, TPI_AUD_CONFIG_SIZE_24));
	core_write(hdmi, I2S_IN_MAP, I2S_IN_MAP_STRAIGHT);
	core_write(hdmi, I2S_IN_CTRL, 0x20);
	core_write(hdmi, I2S_IN_SIZE, I2S_IN_SIZE_24);
	for (i = 0; i < I2S_CHST_COUNT; i++)
		core_write(hdmi, I2S_CHST(i), audio->status[i]);
	core_write(hdmi, SPDIF_ERTH, 0);
	core_write(hdmi, AUD_MODE,
		   FIELD_PREP(AUD_MODE_I2S_LANES, GENMASK(lanes - 1, 0)));
	core_write(hdmi, AUD_EN, AUD_EN_IN);

	core_update(hdmi, AIP_RST, AIP_RST_AUDIO, 0);

	meson_a9_hdmi_audio_set_mute(hdmi, audio->muted);
}

static void meson_a9_hdmi_audio_stop(struct meson_a9_hdmi *hdmi)
{
	struct meson_a9_hdmi_audio *audio = &hdmi->audio;
	u32 val;

	lockdep_assert_held(&audio->lock);

	if (!audio->on)
		return;

	meson_a9_hdmi_audio_set_mute(hdmi, true);
	core_write(hdmi, AUD_EN, 0);

	val = readl(hdmi->top + TOP_CLK_CNTL);
	writel(val & ~TOP_CLK_I2S_EN, hdmi->top + TOP_CLK_CNTL);

	clk_disable_unprepare(audio->clk);
	audio->on = false;
}

/* Does nothing until there is both a stream and a link */
static int meson_a9_hdmi_audio_start(struct meson_a9_hdmi *hdmi,
				     struct drm_connector *connector)
{
	struct meson_a9_hdmi_audio *audio = &hdmi->audio;
	int ret;

	lockdep_assert_held(&audio->lock);

	meson_a9_hdmi_audio_stop(hdmi);

	if (!audio->prepared || !audio->tmds_char_rate)
		return 0;

	ret = clk_prepare_enable(audio->clk);
	if (ret)
		return ret;
	audio->on = true;

	meson_a9_hdmi_audio_setup(hdmi);

	/*
	 * Not left to the mode set: the helper drops the infoframe of a stream
	 * that was prepared before a monitor was connected.
	 */
	return drm_atomic_helper_connector_hdmi_update_audio_infoframe(connector,
								       &audio->infoframe);
}

static void meson_a9_hdmi_audio_link_on(struct meson_a9_hdmi *hdmi,
					struct drm_connector *connector,
					unsigned long long tmds_char_rate)
{
	int ret;

	guard(mutex)(&hdmi->audio.lock);

	hdmi->audio.tmds_char_rate = tmds_char_rate;
	ret = meson_a9_hdmi_audio_start(hdmi, connector);
	if (ret)
		dev_err(hdmi->dev, "failed to start audio: %d\n", ret);
}

static void meson_a9_hdmi_audio_link_off(struct meson_a9_hdmi *hdmi)
{
	guard(mutex)(&hdmi->audio.lock);

	meson_a9_hdmi_audio_stop(hdmi);
	hdmi->audio.tmds_char_rate = 0;
}

static int meson_a9_hdmi_bridge_audio_prepare(struct drm_bridge *bridge,
					      struct drm_connector *connector,
					      struct hdmi_codec_daifmt *fmt,
					      struct hdmi_codec_params *hparms)
{
	struct meson_a9_hdmi *hdmi = bridge_to_meson_a9_hdmi(bridge);
	struct meson_a9_hdmi_audio *audio = &hdmi->audio;

	if (fmt->fmt != HDMI_I2S || fmt->bit_clk_inv || fmt->frame_clk_inv ||
	    fmt->bit_clk_provider || fmt->frame_clk_provider) {
		dev_err(hdmi->dev, "unsupported audio interface format\n");
		return -EINVAL;
	}

	if (hparms->iec.status[0] & IEC958_AES0_NONAUDIO) {
		dev_err(hdmi->dev, "compressed audio is not supported\n");
		return -EINVAL;
	}

	if (hparms->channels < 2 || hparms->channels > 8)
		return -EINVAL;

	guard(mutex)(&audio->lock);

	audio->infoframe = hparms->cea;
	audio->sample_rate = hparms->sample_rate;
	audio->channels = hparms->channels;
	memcpy(audio->status, hparms->iec.status, sizeof(audio->status));
	audio->prepared = true;

	return meson_a9_hdmi_audio_start(hdmi, connector);
}

static void meson_a9_hdmi_bridge_audio_shutdown(struct drm_bridge *bridge,
						struct drm_connector *connector)
{
	struct meson_a9_hdmi *hdmi = bridge_to_meson_a9_hdmi(bridge);

	guard(mutex)(&hdmi->audio.lock);

	meson_a9_hdmi_audio_stop(hdmi);
	hdmi->audio.prepared = false;
	hdmi->audio.muted = true;
	drm_atomic_helper_connector_hdmi_clear_audio_infoframe(connector);
}

static int meson_a9_hdmi_bridge_audio_mute_stream(struct drm_bridge *bridge,
						  struct drm_connector *connector,
						  bool enable, int direction)
{
	struct meson_a9_hdmi *hdmi = bridge_to_meson_a9_hdmi(bridge);

	guard(mutex)(&hdmi->audio.lock);

	hdmi->audio.muted = enable;
	if (hdmi->audio.on)
		meson_a9_hdmi_audio_set_mute(hdmi, enable);

	return 0;
}

/* Video */

static void meson_a9_hdmi_setup_video(struct meson_a9_hdmi *hdmi,
				      const struct drm_display_mode *mode,
				      bool is_hdmi)
{
	/* 8 bits per component: GCP packets carry only AVMUTE */
	core_update(hdmi, GCP_CNTL, GCP_CNTL_MERGE, 0);

	core_pulse(hdmi, PWD_SRST, PWD_SRST_LOGIC);
	core_pulse(hdmi, AON_CYP_CTL, AON_CYP_CTL_TPI_RST);
	core_update(hdmi, PCLK2TMDS_MISC1, PCLK2TMDS_MISC1_BYPASS, 0);

	/* The TMDS clock is a tenth of the bit rate, without scrambling */
	writel(TOP_TMDS_CLK_PTTN_DIV10, hdmi->top + TOP_TMDS_CLK_PTTN_01);
	writel(TOP_TMDS_CLK_PTTN_DIV10, hdmi->top + TOP_TMDS_CLK_PTTN_23);
	writel(TOP_TMDS_CLK_PTTN_LOAD, hdmi->top + TOP_TMDS_CLK_PTTN_CNTL);
	writel(FIELD_PREP(TOP_BIST_TMDS_SEL, TOP_BIST_TMDS_SEL_NORMAL),
	       hdmi->top + TOP_BIST_CNTL);
	core_write(hdmi, SCRCTL, SCRCTL_HDMI2_ON);
	core_update(hdmi, FRL_LINK_RATE_CONFIG, FRL_LINK_RATE, 0);

	/* The depth field stays 0 for 8 bits per component */
	core_write(hdmi, P2T_CTRL, P2T_CTRL_NULL_PKT_EN);
	core_write(hdmi, SW_RST, 0);
	core_write(hdmi, CLK_DIV_CNTRL, 1);
	core_write(hdmi, CLKPWD, 0xf4);
	core_write(hdmi, SOC_FUNC_SEL, 1);
	core_write(hdmi, TEST_TXCTRL, is_hdmi ? TEST_TXCTRL_HDMI : 0);
	core_write(hdmi, CLKRATIO, 0x8a);
	core_update(hdmi, TMDS_CTRL4, 0, TMDS_CTRL4_FIXED_SLOT);

	core_write(hdmi, VP_OUTPUT_MAPPING_L, VP_OUTPUT_MAPPING_STRAIGHT & 0xff);
	core_write(hdmi, VP_OUTPUT_MAPPING_H, VP_OUTPUT_MAPPING_STRAIGHT >> 8);
	core_write(hdmi, VP_OUTPUT_MASK, 0);

	core_write(hdmi, VTEM_CTRL, 0x04);
	core_write(hdmi, GEN5_CTRL, 0x04);

	/* Never replace the picture because the link has no HDCP */
	writel(0, hdmi->top + TOP_HDCP14_MIN_SIZE);
	writel(0, hdmi->top + TOP_HDCP22_MIN_SIZE);
	writel(FIELD_PREP(TOP_VACTIVE, mode->vdisplay) |
	       FIELD_PREP(TOP_HACTIVE, mode->hdisplay), hdmi->top + TOP_HV_ACTIVE);

	core_pulse(hdmi, PWD_SRST, PWD_SRST_TMDS_FIFO);
	core_pulse(hdmi, PWD_SRST, PWD_SRST_VIDEO_FIFO);

	core_update(hdmi, TPI_SC, TPI_SC_HDMI, is_hdmi ? TPI_SC_HDMI : 0);
}

/*
 * The FIFO between the pixel clock and the TMDS clock can start in a wrong
 * phase, which the sink shows as flashes or no picture. Reset it until the
 * phase is 0, the only right one with 8 bits per component.
 */
static int meson_a9_hdmi_align_fifo(struct meson_a9_hdmi *hdmi)
{
	unsigned int tries = 20;
	u8 stat;
	int ret;

	do {
		ret = readb_poll_timeout(hdmi->core + SYS_STAT, stat,
					 stat & SYS_STAT_STABLE, 20,
					 10 * USEC_PER_MSEC);
		if (!ret &&
		    !(core_read(hdmi, GCP_CUR_STAT) & GCP_CUR_STAT_PHASE))
			return 0;

		core_pulse(hdmi, PWD_SRST, PWD_SRST_VIDEO_FIFO);
	} while (--tries);

	return ret ?: -EIO;
}

static int meson_a9_hdmi_clocks_enable(struct meson_a9_hdmi *hdmi,
				       unsigned long rate)
{
	unsigned long got = clk_get_rate(hdmi->pixel_clk);
	int ret;

	/* The encoder has set the rate, this only checks the clock tree */
	if (abs_diff(got, rate) > rate / 200) {
		dev_err(hdmi->dev, "pixel clock is %lu Hz instead of %lu Hz\n",
			got, rate);
		return -ERANGE;
	}

	ret = clk_prepare_enable(hdmi->pixel_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(hdmi->fe_clk);
	if (ret)
		clk_disable_unprepare(hdmi->pixel_clk);

	return ret;
}

static void meson_a9_hdmi_bridge_atomic_pre_enable(struct drm_bridge *bridge,
						   struct drm_atomic_commit *state)
{
	struct meson_a9_hdmi *hdmi = bridge_to_meson_a9_hdmi(bridge);
	union phy_configure_opts opts = { .hdmi = { .bpc = 8 } };
	struct drm_connector_state *conn_state;
	struct drm_connector *connector;
	int ret;

	hdmi->phy_configured = false;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (WARN_ON(!connector))
		return;

	conn_state = drm_atomic_get_new_connector_state(state, connector);
	if (WARN_ON(!conn_state))
		return;

	/*
	 * This starts the PLL that the encoder's clock comes from, so it must be
	 * done before the encoder is enabled.
	 */
	opts.hdmi.tmds_char_rate = conn_state->hdmi.tmds_char_rate;
	ret = phy_configure(hdmi->phy, &opts);
	if (ret) {
		dev_err(hdmi->dev, "failed to configure the PHY: %d\n", ret);
		return;
	}

	hdmi->phy_configured = true;
}

static void meson_a9_hdmi_bridge_atomic_enable(struct drm_bridge *bridge,
					       struct drm_atomic_commit *state)
{
	struct meson_a9_hdmi *hdmi = bridge_to_meson_a9_hdmi(bridge);
	const struct drm_display_mode *mode;
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	struct drm_connector *connector;
	bool is_hdmi;
	int ret;

	if (!hdmi->phy_configured)
		return;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (WARN_ON(!connector))
		return;

	conn_state = drm_atomic_get_new_connector_state(state, connector);
	if (WARN_ON(!conn_state))
		return;

	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (WARN_ON(!crtc_state))
		return;

	mode = &crtc_state->adjusted_mode;

	/*
	 * Not in .atomic_pre_enable: the PLL cannot change its rate while these
	 * clocks are on, and the encoder sets that rate.
	 */
	ret = meson_a9_hdmi_clocks_enable(hdmi, mode->clock * 1000UL);
	if (ret) {
		dev_err(hdmi->dev, "failed to start the pixel clocks: %d\n", ret);
		return;
	}
	hdmi->clocks_on = true;

	is_hdmi = connector->display_info.is_hdmi;
	WRITE_ONCE(hdmi->link_is_hdmi, is_hdmi);
	meson_a9_hdmi_setup_video(hdmi, mode, is_hdmi);
	drm_atomic_helper_connector_hdmi_update_infoframes(connector, state);

	ret = phy_power_on(hdmi->phy);
	if (ret) {
		dev_err(hdmi->dev, "failed to power on the PHY: %d\n", ret);
		return;
	}
	hdmi->phy_on = true;

	ret = meson_a9_hdmi_align_fifo(hdmi);
	if (ret)
		dev_warn(hdmi->dev,
			 "video FIFO not stable (%d): SYS_STAT %#x, GCP_CUR_STAT %#x\n",
			 ret, core_read(hdmi, SYS_STAT),
			 core_read(hdmi, GCP_CUR_STAT));

	if (is_hdmi)
		meson_a9_hdmi_audio_link_on(hdmi, connector,
					    conn_state->hdmi.tmds_char_rate);

	meson_a9_hdmi_set_avmute(hdmi, false);
}

static void meson_a9_hdmi_bridge_atomic_disable(struct drm_bridge *bridge,
						struct drm_atomic_commit *state)
{
	struct meson_a9_hdmi *hdmi = bridge_to_meson_a9_hdmi(bridge);

	meson_a9_hdmi_audio_link_off(hdmi);

	if (hdmi->phy_on) {
		meson_a9_hdmi_set_avmute(hdmi, true);
		/* Let at least one frame carry the packet, down to 24 Hz */
		msleep(50);
		phy_power_off(hdmi->phy);
		hdmi->phy_on = false;
	}

	if (hdmi->clocks_on) {
		clk_disable_unprepare(hdmi->fe_clk);
		clk_disable_unprepare(hdmi->pixel_clk);
		hdmi->clocks_on = false;
	}
}

static enum drm_mode_status
meson_a9_hdmi_bridge_tmds_char_rate_valid(const struct drm_bridge *bridge,
					  const struct drm_display_mode *mode,
					  unsigned long long tmds_rate)
{
	const struct meson_a9_hdmi *hdmi =
		container_of_const(bridge, struct meson_a9_hdmi, bridge);
	union phy_configure_opts opts = {
		.hdmi = {
			.bpc = 8,
			.tmds_char_rate = tmds_rate,
		},
	};

	if (phy_validate(hdmi->phy, PHY_MODE_HDMI, PHY_HDMI_MODE_TMDS, &opts))
		return MODE_CLOCK_RANGE;

	return MODE_OK;
}

/* Hot plug */

static enum drm_connector_status meson_a9_hdmi_status(struct meson_a9_hdmi *hdmi)
{
	return readl(hdmi->top + TOP_STAT0) & TOP_STAT0_HPD ?
		connector_status_connected : connector_status_disconnected;
}

static enum drm_connector_status
meson_a9_hdmi_bridge_detect(struct drm_bridge *bridge,
			    struct drm_connector *connector)
{
	return meson_a9_hdmi_status(bridge_to_meson_a9_hdmi(bridge));
}

static const struct drm_edid *
meson_a9_hdmi_bridge_edid_read(struct drm_bridge *bridge,
			       struct drm_connector *connector)
{
	return drm_edid_read_custom(connector, meson_a9_hdmi_read_edid_block,
				    bridge_to_meson_a9_hdmi(bridge));
}

/*
 * A monitor without an EDID, or none at all, says nothing about the type, so the
 * link stays as it is.
 */
static bool meson_a9_hdmi_link_type_wrong(struct meson_a9_hdmi *hdmi,
					  const struct drm_connector *connector)
{
	return connector->edid_blob_ptr &&
	       connector->display_info.is_hdmi != READ_ONCE(hdmi->link_is_hdmi);
}

static int meson_a9_hdmi_fix_link_type(struct meson_a9_hdmi *hdmi,
				       struct drm_modeset_acquire_ctx *ctx)
{
	struct drm_connector *connector;
	struct drm_crtc *crtc;

	connector = drm_atomic_get_connector_for_encoder(hdmi->bridge.encoder,
							 ctx);
	if (IS_ERR(connector))
		return PTR_ERR(connector) == -EDEADLK ? -EDEADLK : 0;

	crtc = connector->state->crtc;
	if (!crtc || !crtc->state->active ||
	    !meson_a9_hdmi_link_type_wrong(hdmi, connector))
		return 0;

	return drm_atomic_helper_reset_crtc(crtc, ctx);
}

static void meson_a9_hdmi_link_type_work(struct work_struct *work)
{
	struct meson_a9_hdmi *hdmi =
		container_of(work, struct meson_a9_hdmi, link_type_work);
	struct drm_device *drm = hdmi->bridge.encoder->dev;
	struct drm_modeset_acquire_ctx ctx;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	ret = meson_a9_hdmi_fix_link_type(hdmi, &ctx);
	DRM_MODESET_LOCK_ALL_END(drm, ctx, ret);
	if (ret)
		dev_err(hdmi->dev, "failed to restart the link: %d\n", ret);
}

/*
 * User space may keep the picture on through a hot plug and set no mode again,
 * even if the new monitor is DVI and the old one was HDMI, or the reverse. The
 * caller holds locks that a commit takes, so restart the link from a work item.
 */
static void meson_a9_hdmi_bridge_hpd_notify(struct drm_bridge *bridge,
					    struct drm_connector *connector,
					    enum drm_connector_status status)
{
	struct meson_a9_hdmi *hdmi = bridge_to_meson_a9_hdmi(bridge);

	if (status == connector_status_connected &&
	    meson_a9_hdmi_link_type_wrong(hdmi, connector))
		schedule_work(&hdmi->link_type_work);
}

static irqreturn_t meson_a9_hdmi_irq_thread(int irq, void *data)
{
	struct meson_a9_hdmi *hdmi = data;
	u32 stat = readl(hdmi->top + TOP_INTR_STAT) & TOP_INTR_ALL;

	if (!stat)
		return IRQ_NONE;

	writel(stat, hdmi->top + TOP_INTR_STAT_CLR);

	if (stat & (TOP_INTR_HPD_RISE | TOP_INTR_HPD_FALL))
		drm_bridge_hpd_notify(&hdmi->bridge, meson_a9_hdmi_status(hdmi));

	return IRQ_HANDLED;
}

static int meson_a9_hdmi_bridge_attach(struct drm_bridge *bridge,
				       struct drm_encoder *encoder,
				       enum drm_bridge_attach_flags flags)
{
	struct meson_a9_hdmi *hdmi = bridge_to_meson_a9_hdmi(bridge);

	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;

	/*
	 * The display calls this driver until it is unbound. Nothing else keeps
	 * this driver loaded, so have the display unbound first.
	 */
	if (!device_link_add(encoder->dev->dev, hdmi->dev,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		dev_warn(hdmi->dev,
			 "no device link: unbind the display before this driver\n");

	return drm_bridge_attach(encoder, bridge->next_bridge, bridge, flags);
}

static void meson_a9_hdmi_bridge_detach(struct drm_bridge *bridge)
{
	cancel_work_sync(&bridge_to_meson_a9_hdmi(bridge)->link_type_work);
}

static const struct drm_bridge_funcs meson_a9_hdmi_bridge_funcs = {
	.attach = meson_a9_hdmi_bridge_attach,
	.detach = meson_a9_hdmi_bridge_detach,
	.hpd_notify = meson_a9_hdmi_bridge_hpd_notify,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_pre_enable = meson_a9_hdmi_bridge_atomic_pre_enable,
	.atomic_enable = meson_a9_hdmi_bridge_atomic_enable,
	.atomic_disable = meson_a9_hdmi_bridge_atomic_disable,
	.detect = meson_a9_hdmi_bridge_detect,
	.edid_read = meson_a9_hdmi_bridge_edid_read,
	.hdmi_tmds_char_rate_valid = meson_a9_hdmi_bridge_tmds_char_rate_valid,
	.hdmi_clear_avi_infoframe = meson_a9_hdmi_bridge_clear_avi_infoframe,
	.hdmi_write_avi_infoframe = meson_a9_hdmi_bridge_write_avi_infoframe,
	.hdmi_clear_hdmi_infoframe = meson_a9_hdmi_bridge_clear_hdmi_infoframe,
	.hdmi_write_hdmi_infoframe = meson_a9_hdmi_bridge_write_hdmi_infoframe,
	.hdmi_clear_audio_infoframe = meson_a9_hdmi_bridge_clear_audio_infoframe,
	.hdmi_write_audio_infoframe = meson_a9_hdmi_bridge_write_audio_infoframe,
	.hdmi_audio_prepare = meson_a9_hdmi_bridge_audio_prepare,
	.hdmi_audio_shutdown = meson_a9_hdmi_bridge_audio_shutdown,
	.hdmi_audio_mute_stream = meson_a9_hdmi_bridge_audio_mute_stream,
};

/*
 * The core ignores all writes until this bit is set, and the bit takes only
 * secure writes. Read it back the same way: a firmware without these calls
 * answers -1.
 */
static int meson_a9_hdmi_open_core(struct meson_a9_hdmi *hdmi)
{
	u32 addr = hdmi->top_phys + TOP_SEC_SCRATCH;
	s32 wr = 0, rd = 0;
	int ret;

	ret = meson_sm_call(hdmi->sm, SM_SEC_REG_WRITE, &wr, addr,
			    TOP_CORE_ACCESS_EN, 32, 0, 0);
	if (!ret)
		ret = meson_sm_call(hdmi->sm, SM_SEC_REG_READ, &rd, addr, 32,
				    0, 0, 0);
	if (ret)
		return dev_err_probe(hdmi->dev, ret,
				     "no secure call to open the core\n");

	if (rd != TOP_CORE_ACCESS_EN)
		return dev_err_probe(hdmi->dev, -EACCES,
				     "core not open: firmware %d, register %#x\n",
				     wr, rd);

	return 0;
}

static int meson_a9_hdmi_init_hw(struct meson_a9_hdmi *hdmi)
{
	int ret;
	u8 val;

	/* All parts of the wrapper and the core start in reset */
	writel(0, hdmi->top + TOP_SW_RESET);

	ret = meson_a9_hdmi_open_core(hdmi);
	if (ret)
		return ret;

	writel(TOP_CLK_PIXEL_EN | TOP_CLK_TMDS_EN | TOP_CLK_TMDS_EN2,
	       hdmi->top + TOP_CLK_CNTL);

	writel(FIELD_PREP(TOP_RXSENSE_GLITCH_WIDTH, 8) |
	       FIELD_PREP(TOP_HPD_GLITCH_WIDTH, 7), hdmi->top + TOP_HPD_FILTER);
	writel(FIELD_PREP(TOP_INFILTER_DDC_CLK_DIV, 1), hdmi->top + TOP_INFILTER);

	core_update(hdmi, AON_CYP_CTL, AON_CYP_CTL_MODE,
		    FIELD_PREP(AON_CYP_CTL_MODE, 2));
	/* The vendor uses secure calls for the core too. Check plain access */
	val = core_read(hdmi, AON_CYP_CTL);
	if (FIELD_GET(AON_CYP_CTL_MODE, val) != 2)
		return dev_err_probe(hdmi->dev, -EACCES,
				     "core open, but it ignores writes: %#x\n",
				     val);

	core_update(hdmi, PCLK2TMDS_MISC0, PCLK2TMDS_MISC0_DE_GEN, 0);
	core_update(hdmi, HDPLL_FIX0, HDPLL_FIX0_SYNC_DETECT, 0);

	writel(0, hdmi->top + TOP_INTR_MASKN);
	writel(TOP_INTR_ALL, hdmi->top + TOP_INTR_STAT_CLR);

	return 0;
}

static void meson_a9_hdmi_phy_exit(void *data)
{
	phy_exit(data);
}

static int meson_a9_hdmi_probe(struct platform_device *pdev)
{
	static const char * const bus_clks[] = { "apb", "sys", "prif", "200m" };
	struct device *dev = &pdev->dev;
	struct device_node *remote, *sm_np;
	struct meson_a9_hdmi *hdmi;
	struct resource *res;
	struct clk *clk;
	unsigned int i;
	int irq, ret;

	hdmi = devm_drm_bridge_alloc(dev, struct meson_a9_hdmi, bridge,
				     &meson_a9_hdmi_bridge_funcs);
	if (IS_ERR(hdmi))
		return PTR_ERR(hdmi);

	hdmi->dev = dev;
	INIT_WORK(&hdmi->link_type_work, meson_a9_hdmi_link_type_work);
	platform_set_drvdata(pdev, hdmi);

	ret = devm_mutex_init(dev, &hdmi->ddc_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &hdmi->audio.lock);
	if (ret)
		return ret;
	hdmi->audio.muted = true;

	sm_np = of_parse_phandle(dev->of_node, "secure-monitor", 0);
	if (!sm_np)
		return dev_err_probe(dev, -EINVAL, "no secure-monitor property\n");
	hdmi->sm = meson_sm_get(sm_np);
	of_node_put(sm_np);
	if (!hdmi->sm)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "the secure monitor is not ready\n");

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "top");
	hdmi->top = devm_ioremap_resource(dev, res);
	if (IS_ERR(hdmi->top))
		return PTR_ERR(hdmi->top);
	hdmi->top_phys = res->start;

	hdmi->core = devm_platform_ioremap_resource_byname(pdev, "core");
	if (IS_ERR(hdmi->core))
		return PTR_ERR(hdmi->core);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	hdmi->pixel_clk = devm_clk_get(dev, "pixel");
	if (IS_ERR(hdmi->pixel_clk))
		return dev_err_probe(dev, PTR_ERR(hdmi->pixel_clk),
				     "failed to get the pixel clock\n");

	hdmi->fe_clk = devm_clk_get(dev, "fe");
	if (IS_ERR(hdmi->fe_clk))
		return dev_err_probe(dev, PTR_ERR(hdmi->fe_clk),
				     "failed to get the front end clock\n");

	hdmi->audio.clk = devm_clk_get(dev, "aud");
	if (IS_ERR(hdmi->audio.clk))
		return dev_err_probe(dev, PTR_ERR(hdmi->audio.clk),
				     "failed to get the audio clock\n");

	hdmi->phy = devm_phy_get(dev, NULL);
	if (IS_ERR(hdmi->phy))
		return dev_err_probe(dev, PTR_ERR(hdmi->phy),
				     "failed to get the PHY\n");

	remote = of_graph_get_remote_node(dev->of_node, 1, 0);
	if (!remote)
		return dev_err_probe(dev, -ENODEV, "no connector in port 1\n");

	hdmi->bridge.next_bridge = of_drm_find_and_get_bridge(remote);
	of_node_put(remote);
	if (!hdmi->bridge.next_bridge)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "the connector is not ready\n");

	/* The release at unbind reads this array, so it cannot be on the stack */
	hdmi->resets[0].id = "apb";
	hdmi->resets[1].id = "core";
	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(hdmi->resets),
						    hdmi->resets);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the resets\n");

	/* Hot plug and DDC need these clocks and the power domain all the time */
	ret = devm_pm_runtime_set_active_enabled(dev);
	if (ret)
		return ret;

	ret = devm_pm_runtime_get_noresume(dev);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(bus_clks); i++) {
		clk = devm_clk_get_enabled(dev, bus_clks[i]);
		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk),
					     "failed to enable clock %s\n",
					     bus_clks[i]);
	}

	ret = reset_control_bulk_reset(ARRAY_SIZE(hdmi->resets), hdmi->resets);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	ret = phy_init(hdmi->phy);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize the PHY\n");

	ret = devm_add_action_or_reset(dev, meson_a9_hdmi_phy_exit, hdmi->phy);
	if (ret)
		return ret;

	ret = phy_set_mode_ext(hdmi->phy, PHY_MODE_HDMI, PHY_HDMI_MODE_TMDS);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set the PHY mode\n");

	ret = meson_a9_hdmi_init_hw(hdmi);
	if (ret)
		return ret;

	hdmi->bridge.of_node = dev->of_node;
	hdmi->bridge.type = DRM_MODE_CONNECTOR_HDMIA;
	hdmi->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID |
			   DRM_BRIDGE_OP_HPD | DRM_BRIDGE_OP_HDMI |
			   DRM_BRIDGE_OP_HDMI_AUDIO;
	hdmi->bridge.vendor = "Amlogic";
	hdmi->bridge.product = "A9 HDMI";
	hdmi->bridge.supported_hdmi_ver = HDMI_VERSION_1_4;
	hdmi->bridge.supported_formats = BIT(DRM_OUTPUT_COLOR_FORMAT_RGB444);
	hdmi->bridge.max_bpc = 8;
	hdmi->bridge.max_tmds_char_rate = MESON_A9_HDMI_MAX_TMDS_RATE;
	hdmi->bridge.hdmi_audio_dev = dev;
	hdmi->bridge.hdmi_audio_max_i2s_playback_channels = 8;
	hdmi->bridge.hdmi_audio_dai_port = -1;

	ret = devm_drm_bridge_add(dev, &hdmi->bridge);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, meson_a9_hdmi_irq_thread,
					IRQF_ONESHOT, dev_name(dev), hdmi);
	if (ret)
		return ret;

	writel(TOP_INTR_HPD_RISE | TOP_INTR_HPD_FALL, hdmi->top + TOP_INTR_MASKN);

	return 0;
}

static void meson_a9_hdmi_remove(struct platform_device *pdev)
{
	struct meson_a9_hdmi *hdmi = platform_get_drvdata(pdev);

	writel(0, hdmi->top + TOP_INTR_MASKN);
}

static const struct of_device_id meson_a9_hdmi_of_match[] = {
	{ .compatible = "amlogic,a9-hdmi-tx" },
	{ }
};
MODULE_DEVICE_TABLE(of, meson_a9_hdmi_of_match);

static struct platform_driver meson_a9_hdmi_driver = {
	.probe = meson_a9_hdmi_probe,
	.remove = meson_a9_hdmi_remove,
	.driver = {
		.name = "meson-a9-hdmi-tx",
		.of_match_table = meson_a9_hdmi_of_match,
	},
};
module_platform_driver(meson_a9_hdmi_driver);

MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_DESCRIPTION("Amlogic A9 HDMI transmitter driver");
MODULE_LICENSE("GPL");
