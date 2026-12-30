// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic A9 HDMI receiver: sound
 *
 * The receiver core recovers the audio clock from the N and CTS values of the
 * source, and sends the samples as I2S to a TDM input of the audio block, on up
 * to four data lanes. It provides the bit and the sample clock. This is the
 * codec at the far end of that link, and the provider of these two clocks.
 *
 * The core's audio set-up comes from Amlogic's driver, which is
 * Copyright (c) 2019 Amlogic, Inc.
 *
 * Copyright (C) 2026 Da Xue <da@libre.computer>
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/compiler.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>

#include <media/v4l2-device.h>

#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "a9-hdmirx-audio.h"

/* Wrapper registers shared by all ports */
#define TOP_COM(n)			(0x9800 + ((n) << 2))
#define TOP_COM_ACR_CNTL_STAT		TOP_COM(0x0e)
#define TOP_COM_ACR_CNTL2		TOP_COM(0x0f)

/* Receiver core, byte access only. On A9, 0x14xx and 0x17xx sit at TOP + n. */
#define COR(n)				(0x10000 + (n))
#define TOP_AUD(n)			(n)
/* Audio clock regeneration packet: 20-bit values, high byte first */
#define COR_ACR_CTS			COR(0x111a)
#define COR_ACR_N			COR(0x111d)
#define COR_AUDP_STAT			COR(0x1127)
#define  COR_AUDP_HBR			BIT(6)
#define  COR_AUDP_LAYOUT		GENMASK(4, 3)
/* The audio InfoFrame. All 0 if the source sends none. */
#define COR_AUDIO_BYTE1			COR(0x1184)
#define  COR_AUDIO_CHANNELS_M1		GENMASK(2, 0)
#define COR_AUDIO_BYTE4			COR(0x1187)
/* The first four bytes of the channel status */
#define COR_CHANNEL_STATUS0		TOP_AUD(0x1419)
#define COR_CHANNEL_STATUS3		TOP_AUD(0x141c)
#define COR_FSW_SRST			TOP_AUD(0x1704)
/* The audio clock recovery. The vendor always sets both bits together. */
#define  COR_RESET_ACR			(BIT(4) | BIT(2))
#define  COR_RESET_AUDIO_FIFO		BIT(1)

/* The vendor's delay from the clock recovery to the reset of the FIFO */
#define ACR_START_US			2000

#define ACR_REF_RATE			500000000

/* I2S with two slots of 32 bits */
#define SCLK_PER_FRAME			64

enum {
	CLK_SCLK,
	CLK_LRCLK,
	NUM_AUDIO_CLKS,
};

struct a9_hdmirx_audio_clk {
	struct clk_hw hw;
	struct a9_hdmirx_audio *audio;
	unsigned int ratio;
};

struct a9_hdmirx_audio {
	struct device *dev;
	void __iomem *regs;
	/* Reference of the clock recovery */
	struct clk *acr_ref;
	/* The clock runs and the core is set up */
	bool ready;
	bool registered;
	/* Sample rate that the last poll saw, 0 for none */
	unsigned int candidate;
	/*
	 * What the core sends to the audio block, 0 if nothing. Written by the
	 * receiver under its lock, read by ALSA and the clocks without it.
	 */
	unsigned int rate;
	unsigned int channels;
	struct a9_hdmirx_audio_clk clks[NUM_AUDIO_CLKS];
};

struct a9_hdmirx_audio_reg {
	u32 reg;
	u8 val;
};

/* In the vendor's order */
static const struct a9_hdmirx_audio_reg a9_hdmirx_audio_regs[] = {
	{ COR(0x1022), 0x04 },		/* HDMI mode by register */
	{ TOP_AUD(0x1701), 0x00 },	/* clock from the core, not a PLL */
	{ TOP_AUD(0x1468), 0x50 },
	{ TOP_AUD(0x1411), 0x0c },
	{ TOP_AUD(0x1402), 0x43 },
	{ TOP_AUD(0x140f), 0x00 },
	{ TOP_AUD(0x14a0), 0xff },	/* averaging window */
	{ TOP_AUD(0x1400), 0x43 },	/* N and CTS from the packets */
	{ TOP_AUD(0x1417), 0x00 },
	{ TOP_AUD(0x1418), 0x0c },
	{ TOP_AUD(0x1427), 0xf4 },	/* four data lanes on */
	{ TOP_AUD(0x1428), 0xe4 },	/* channel pair n on lane n */
	{ TOP_AUD(0x1426), 0x40 },
	{ TOP_AUD(0x142b), 0x00 },
	{ TOP_AUD(0x142d), 0x00 },	/* no mute */
	{ TOP_AUD(0x142c), 0x00 },
	{ TOP_AUD(0x1429), 0x1f },	/* I2S and SPDIF on, errors passed */
	{ TOP_AUD(0x14b1), 0x02 },
	{ TOP_AUD(0x14b5), 0xc0 },	/* no automatic mute */
	{ TOP_AUD(0x14b7), 0x00 },
	{ TOP_AUD(0x144e), 0x10 },
	{ TOP_AUD(0x1401), 0x80 },
	{ TOP_AUD(0x1440), 0x00 },	/* I2S, not TDM */
	{ TOP_AUD(0x1441), 0x10 },
};

static const unsigned int a9_hdmirx_audio_rates[] = {
	32000, 44100, 48000, 88200, 96000, 176400, 192000,
};

static u32 a9_hdmirx_audio_read_acr(struct a9_hdmirx_audio *audio, u32 reg)
{
	return (readb(audio->regs + reg) & 0xf) << 16 |
	       readb(audio->regs + reg + 1) << 8 |
	       readb(audio->regs + reg + 2);
}

/*
 * 128 * rate = TMDS clock * N / CTS. The nearest standard rate is taken, as the
 * TMDS clock is measured. Returns 0 if there is none within 4 %.
 */
static unsigned int a9_hdmirx_audio_read_rate(struct a9_hdmirx_audio *audio,
					      u32 tmds_clk)
{
	u32 cts = a9_hdmirx_audio_read_acr(audio, COR_ACR_CTS);
	u32 n = a9_hdmirx_audio_read_acr(audio, COR_ACR_N);
	unsigned int i, std;
	u64 rate;

	if (!cts || !n)
		return 0;

	rate = div_u64((u64)tmds_clk * n, cts * 128);
	for (i = 0; i < ARRAY_SIZE(a9_hdmirx_audio_rates); i++) {
		std = a9_hdmirx_audio_rates[i];
		if (abs_diff(rate, (u64)std) <= std / 25)
			return std;
	}

	return 0;
}

/* The InfoFrame gives 0 if the count is only in the samples: take stereo. */
static unsigned int a9_hdmirx_audio_read_channels(struct a9_hdmirx_audio *audio)
{
	u8 val = readb(audio->regs + COR_AUDIO_BYTE1);

	return max(FIELD_GET(COR_AUDIO_CHANNELS_M1, val) + 1, 2);
}

static void a9_hdmirx_audio_start(struct a9_hdmirx_audio *audio)
{
	writeb(COR_RESET_ACR, audio->regs + COR_FSW_SRST);
	udelay(1);
	writeb(0, audio->regs + COR_FSW_SRST);
	usleep_range(ACR_START_US, ACR_START_US + 100);

	writeb(COR_RESET_AUDIO_FIFO, audio->regs + COR_FSW_SRST);
	udelay(1);
	writeb(0, audio->regs + COR_FSW_SRST);
}

/* No signal, or no sound in it. The clocks to the audio block stop. */
void a9_hdmirx_audio_stop(struct a9_hdmirx_audio *audio)
{
	if (!audio)
		return;

	audio->candidate = 0;
	if (!audio->rate)
		return;

	WRITE_ONCE(audio->rate, 0);
	writeb(COR_RESET_ACR | COR_RESET_AUDIO_FIFO,
	       audio->regs + COR_FSW_SRST);
}
EXPORT_SYMBOL_GPL(a9_hdmirx_audio_stop);

/* Follow the source. To be called regularly while there is a stable signal. */
void a9_hdmirx_audio_poll(struct a9_hdmirx_audio *audio, u32 tmds_clk)
{
	unsigned int rate;

	if (!audio || !audio->ready)
		return;

	rate = a9_hdmirx_audio_read_rate(audio, tmds_clk);
	/* The bytes of N and CTS are not read at once, so ask for two in a row */
	if (rate != audio->candidate) {
		audio->candidate = rate;
		return;
	}

	if (!rate) {
		a9_hdmirx_audio_stop(audio);
		return;
	}

	WRITE_ONCE(audio->channels, a9_hdmirx_audio_read_channels(audio));
	if (rate == audio->rate)
		return;

	a9_hdmirx_audio_start(audio);
	WRITE_ONCE(audio->rate, rate);
}
EXPORT_SYMBOL_GPL(a9_hdmirx_audio_poll);

/* Set the core up after its reset. The core must be open. */
void a9_hdmirx_audio_init(struct a9_hdmirx_audio *audio)
{
	unsigned int i;
	int ret;

	if (!audio)
		return;

	audio->candidate = 0;
	WRITE_ONCE(audio->rate, 0);

	ret = clk_prepare_enable(audio->acr_ref);
	if (ret) {
		dev_warn(audio->dev, "no sound, acr-ref clock: %d\n", ret);
		return;
	}
	audio->ready = true;

	/* The vendor's values. The datasheet does not have all of these bits. */
	writel(0xe170, audio->regs + TOP_COM_ACR_CNTL_STAT);
	writel(0x37, audio->regs + TOP_COM_ACR_CNTL2);

	writeb(COR_RESET_ACR | COR_RESET_AUDIO_FIFO,
	       audio->regs + COR_FSW_SRST);
	for (i = 0; i < ARRAY_SIZE(a9_hdmirx_audio_regs); i++)
		writeb(a9_hdmirx_audio_regs[i].val,
		       audio->regs + a9_hdmirx_audio_regs[i].reg);
}
EXPORT_SYMBOL_GPL(a9_hdmirx_audio_init);

/* Before the core loses its clocks */
void a9_hdmirx_audio_exit(struct a9_hdmirx_audio *audio)
{
	if (!audio || !audio->ready)
		return;

	a9_hdmirx_audio_stop(audio);
	audio->ready = false;
	clk_disable_unprepare(audio->acr_ref);
}
EXPORT_SYMBOL_GPL(a9_hdmirx_audio_exit);

void a9_hdmirx_audio_log_status(struct a9_hdmirx_audio *audio,
				struct v4l2_device *v4l2_dev)
{
	u8 stat;

	if (!audio || !audio->ready)
		return;

	stat = readb(audio->regs + COR_AUDP_STAT);
	v4l2_info(v4l2_dev, "audio: N %u, CTS %u, packet status 0x%02x\n",
		  a9_hdmirx_audio_read_acr(audio, COR_ACR_N),
		  a9_hdmirx_audio_read_acr(audio, COR_ACR_CTS), stat);
	v4l2_info(v4l2_dev, "audio: InfoFrame bytes 1 and 4: 0x%02x 0x%02x\n",
		  readb(audio->regs + COR_AUDIO_BYTE1),
		  readb(audio->regs + COR_AUDIO_BYTE4));
	if (!audio->rate) {
		v4l2_info(v4l2_dev, "audio: none\n");
		return;
	}

	v4l2_info(v4l2_dev, "audio: %u Hz, %u channels, layout %lu%s\n",
		  audio->rate, audio->channels,
		  FIELD_GET(COR_AUDP_LAYOUT, stat),
		  stat & COR_AUDP_HBR ? ", high bit rate" : "");
	v4l2_info(v4l2_dev, "audio: channel status bytes 0 and 3: 0x%02x 0x%02x\n",
		  readb(audio->regs + COR_CHANNEL_STATUS0),
		  readb(audio->regs + COR_CHANNEL_STATUS3));
}
EXPORT_SYMBOL_GPL(a9_hdmirx_audio_log_status);

static unsigned long a9_hdmirx_audio_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	struct a9_hdmirx_audio_clk *clk =
		container_of(hw, struct a9_hdmirx_audio_clk, hw);

	return READ_ONCE(clk->audio->rate) * clk->ratio;
}

static const struct clk_ops a9_hdmirx_audio_clk_ops = {
	.recalc_rate = a9_hdmirx_audio_recalc_rate,
};

static int a9_hdmirx_audio_add_clks(struct a9_hdmirx_audio *audio)
{
	static const struct {
		const char *name;
		unsigned int ratio;
	} clks[NUM_AUDIO_CLKS] = {
		[CLK_SCLK]	= { "hdmirx_sclk", SCLK_PER_FRAME },
		[CLK_LRCLK]	= { "hdmirx_lrclk", 1 },
	};
	struct device *dev = audio->dev;
	struct clk_hw_onecell_data *data;
	unsigned int i;
	int ret;

	data = devm_kzalloc(dev, struct_size(data, hws, NUM_AUDIO_CLKS),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = NUM_AUDIO_CLKS;

	for (i = 0; i < NUM_AUDIO_CLKS; i++) {
		struct a9_hdmirx_audio_clk *clk = &audio->clks[i];
		struct clk_init_data init = {
			.name = clks[i].name,
			.ops = &a9_hdmirx_audio_clk_ops,
			/* The source decides */
			.flags = CLK_GET_RATE_NOCACHE,
		};

		clk->audio = audio;
		clk->ratio = clks[i].ratio;
		clk->hw.init = &init;
		ret = devm_clk_hw_register(dev, &clk->hw);
		if (ret)
			return ret;
		data->hws[i] = &clk->hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

/* Only to find the data again: the driver data belongs to the receiver. */
static void a9_hdmirx_audio_release(struct device *dev, void *res)
{
}

static struct a9_hdmirx_audio *a9_hdmirx_audio_from_dai(struct snd_soc_dai *dai)
{
	return devres_find(dai->dev, a9_hdmirx_audio_release, NULL, NULL);
}

static int a9_hdmirx_audio_dai_startup(struct snd_pcm_substream *substream,
				       struct snd_soc_dai *dai)
{
	struct a9_hdmirx_audio *audio = a9_hdmirx_audio_from_dai(dai);
	unsigned int rate = READ_ONCE(audio->rate);
	int ret;

	if (!rate)
		return -ENOLINK;

	ret = snd_pcm_hw_constraint_single(substream->runtime,
					   SNDRV_PCM_HW_PARAM_RATE, rate);
	if (ret < 0)
		return ret;

	ret = snd_pcm_hw_constraint_minmax(substream->runtime,
					   SNDRV_PCM_HW_PARAM_CHANNELS, 2,
					   READ_ONCE(audio->channels));

	return ret < 0 ? ret : 0;
}

/* The source can change between opening the device and this. */
static int a9_hdmirx_audio_dai_hw_params(struct snd_pcm_substream *substream,
					 struct snd_pcm_hw_params *params,
					 struct snd_soc_dai *dai)
{
	struct a9_hdmirx_audio *audio = a9_hdmirx_audio_from_dai(dai);

	return params_rate(params) == READ_ONCE(audio->rate) ? 0 : -EINVAL;
}

static int a9_hdmirx_audio_dai_set_fmt(struct snd_soc_dai *dai,
				       unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S ||
	    (fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF ||
	    (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops a9_hdmirx_audio_dai_ops = {
	.startup = a9_hdmirx_audio_dai_startup,
	.hw_params = a9_hdmirx_audio_dai_hw_params,
	.set_fmt = a9_hdmirx_audio_dai_set_fmt,
};

static struct snd_soc_dai_driver a9_hdmirx_audio_dai = {
	.name = "a9-hdmirx",
	.capture = {
		.stream_name = "HDMIRX Capture",
		.channels_min = 2,
		.channels_max = 8,
		.rates = SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
			 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 |
			 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 |
			 SNDRV_PCM_RATE_192000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
		.sig_bits = 24,
	},
	.ops = &a9_hdmirx_audio_dai_ops,
};

static const struct snd_soc_dapm_widget a9_hdmirx_audio_widgets[] = {
	SND_SOC_DAPM_INPUT("HDMIRX"),
};

static const struct snd_soc_dapm_route a9_hdmirx_audio_routes[] = {
	{ "HDMIRX Capture", NULL, "HDMIRX" },
};

static const struct snd_soc_component_driver a9_hdmirx_audio_component = {
	.dapm_widgets = a9_hdmirx_audio_widgets,
	.num_dapm_widgets = ARRAY_SIZE(a9_hdmirx_audio_widgets),
	.dapm_routes = a9_hdmirx_audio_routes,
	.num_dapm_routes = ARRAY_SIZE(a9_hdmirx_audio_routes),
	.endianness = 1,
};

/* The data lives as long as the device is bound. */
struct a9_hdmirx_audio *a9_hdmirx_audio_create(struct device *dev,
					       void __iomem *regs)
{
	struct a9_hdmirx_audio *audio;
	int ret;

	audio = devres_alloc(a9_hdmirx_audio_release, sizeof(*audio),
			     GFP_KERNEL);
	if (!audio)
		return ERR_PTR(-ENOMEM);

	audio->dev = dev;
	audio->regs = regs;
	audio->channels = 2;
	devres_add(dev, audio);

	audio->acr_ref = devm_clk_get(dev, "acr-ref");
	if (IS_ERR(audio->acr_ref))
		return ERR_CAST(audio->acr_ref);

	ret = clk_set_rate(audio->acr_ref, ACR_REF_RATE);
	if (ret)
		return ERR_PTR(ret);

	ret = a9_hdmirx_audio_add_clks(audio);
	if (ret)
		return ERR_PTR(ret);

	return audio;
}
EXPORT_SYMBOL_GPL(a9_hdmirx_audio_create);

void a9_hdmirx_audio_register(struct a9_hdmirx_audio *audio)
{
	int ret;

	if (!audio)
		return;

	ret = snd_soc_register_component(audio->dev,
					 &a9_hdmirx_audio_component,
					 &a9_hdmirx_audio_dai, 1);
	if (ret)
		dev_warn(audio->dev, "no sound, codec: %d\n", ret);
	audio->registered = !ret;
}
EXPORT_SYMBOL_GPL(a9_hdmirx_audio_register);

void a9_hdmirx_audio_unregister(struct a9_hdmirx_audio *audio)
{
	if (audio && audio->registered)
		snd_soc_unregister_component(audio->dev);
}
EXPORT_SYMBOL_GPL(a9_hdmirx_audio_unregister);

MODULE_DESCRIPTION("Amlogic A9 HDMI receiver sound");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
