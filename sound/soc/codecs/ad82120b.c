// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESMT AD82120B stereo class-D speaker amplifier
 *
 * Copyright 1998 Elite Semiconductor Memory Technology
 * Copyright (c) 2026 Da Xue <da@libre.computer>
 *
 * The register values and the start sequence come from ESMT's own GPL driver,
 * author: ESMT Audio/Power Product BU Team.
 *
 * The amplifier is in power-down, and muted, unless a stream plays. The
 * coefficient memory (equalizer, mixer, prescale, dynamic range control) is
 * not written: it keeps what the chip loads at reset.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define AD82120B_STATE1			0x00
#define  AD82120B_STATE1_FMT		GENMASK(7, 5)
#define  AD82120B_STATE1_FMT_I2S	0
#define  AD82120B_STATE1_FMT_LEFT_J	BIT(5)
#define AD82120B_STATE2			0x01
#define  AD82120B_STATE2_DOUBLE_RATE	BIT(5)
#define AD82120B_STATE3			0x02
#define  AD82120B_STATE3_MUTE		BIT(6)
#define AD82120B_MASTER_VOL		0x03
#define AD82120B_CH1_VOL		0x04
#define AD82120B_CH2_VOL		0x05
#define AD82120B_STATE4			0x0c
#define AD82120B_STATE5			0x1a
#define  AD82120B_STATE5_NO_RESET	BIT(5)
#define  AD82120B_STATE5_INIT		0x28
#define AD82120B_DEVICE_ID		0x37
#define  AD82120B_DEVICE_ID_MASK	GENMASK(7, 4)
#define  AD82120B_DEVICE_ID_VAL		0xa0
#define AD82120B_DC_CTRL		0x4b
#define AD82120B_DC_THRESHOLD		0x4c
#define AD82120B_CLK_DET		0x56
#define AD82120B_PWM_FREQ		0x5a
#define AD82120B_ANALOG_GAIN		0x5e
#define AD82120B_AGC			0x5f
#define AD82120B_OC_SEL			0x6d
#define AD82120B_MAX_REG		0xa5

/*
 * Volume in steps of 0.5 dB, 0x18 is 0 dB and lower values are louder.
 *
 * The register goes up to +12 dB, the control ends at -20 dB. Whatever its
 * gain, the bridge cannot put more than its supply across the speaker: with
 * 12 V that is 9 W of sine into 8 ohm and 18 W into 4 ohm. If 0 dB reaches
 * the supply, -20 dB is 1 % of that power. If 0 dB would go beyond the
 * supply, there are still 20 dB in hand before the limit gets there, too.
 */
#define AD82120B_VOL_0DB		0x18
#define AD82120B_VOL_LIMIT		0x40	/* -20 dB */
#define AD82120B_VOL_DEFAULT		0x68	/* -40 dB */
#define AD82120B_VOL_MIN		0xe6	/* -103 dB */

static const char * const ad82120b_supply_names[] = { "dvdd", "pvdd" };

struct ad82120b {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *powerdown;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ad82120b_supply_names)];
	/* Protects the three states below and the power sequence */
	struct mutex lock;
	bool dapm_on;
	bool streaming;
	bool powered;
};

/* Written to the chip after each reset, in the order of the addresses */
static const struct reg_sequence ad82120b_init[] = {
	{ AD82120B_STATE1,		AD82120B_STATE1_FMT_I2S },
	{ AD82120B_STATE2,		0x82 },
	{ AD82120B_STATE3,		AD82120B_STATE3_MUTE },
	{ AD82120B_MASTER_VOL,		AD82120B_VOL_DEFAULT },
	{ AD82120B_CH1_VOL,		AD82120B_VOL_0DB },
	{ AD82120B_CH2_VOL,		AD82120B_VOL_0DB },
	{ AD82120B_STATE4,		0x90 },
	{ AD82120B_STATE5,		AD82120B_STATE5_INIT },
	{ AD82120B_DC_CTRL,		0x10 },
	{ AD82120B_DC_THRESHOLD,	0x20 },
	{ AD82120B_CLK_DET,		0x10 },
	{ AD82120B_PWM_FREQ,		0x08 },
	{ AD82120B_ANALOG_GAIN,		0x00 },
	{ AD82120B_AGC,			0x00 },
	{ AD82120B_OC_SEL,		0x03 },
};

/* Only what the driver sets is cached. All else is read from the chip. */
static bool ad82120b_volatile_reg(struct device *dev, unsigned int reg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ad82120b_init); i++)
		if (ad82120b_init[i].reg == reg)
			return false;

	return true;
}

static const struct regmap_config ad82120b_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= AD82120B_MAX_REG,
	.volatile_reg	= ad82120b_volatile_reg,
	.cache_type	= REGCACHE_MAPLE,
};

static void ad82120b_power_off(struct ad82120b *amp)
{
	/* Mute first. Power-down follows even if the chip does not answer. */
	if (regmap_update_bits(amp->regmap, AD82120B_STATE3, AD82120B_STATE3_MUTE,
			       AD82120B_STATE3_MUTE))
		dev_err(amp->dev, "failed to mute\n");

	regcache_cache_only(amp->regmap, true);
	/* A failed mute must not leave "unmuted" for the next start */
	regmap_update_bits(amp->regmap, AD82120B_STATE3, AD82120B_STATE3_MUTE,
			   AD82120B_STATE3_MUTE);

	gpiod_set_value_cansleep(amp->powerdown, 1);
	regulator_bulk_disable(ARRAY_SIZE(amp->supplies), amp->supplies);
	amp->powered = false;
}

static int ad82120b_power_on(struct ad82120b *amp)
{
	unsigned int id;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(amp->supplies), amp->supplies);
	if (ret) {
		dev_err(amp->dev, "failed to enable the supplies: %d\n", ret);
		return ret;
	}

	/* The delays are those of ESMT's driver */
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(amp->powerdown, 0);
	amp->powered = true;
	msleep(45);

	regcache_cache_only(amp->regmap, false);

	ret = regmap_read(amp->regmap, AD82120B_DEVICE_ID, &id);
	if (ret)
		goto err;

	if ((id & AD82120B_DEVICE_ID_MASK) != AD82120B_DEVICE_ID_VAL) {
		dev_err(amp->dev, "unexpected device ID 0x%02x\n", id);
		ret = -ENODEV;
		goto err;
	}

	ret = regmap_write(amp->regmap, AD82120B_STATE5,
			   AD82120B_STATE5_INIT & ~AD82120B_STATE5_NO_RESET);
	if (ret)
		goto err;
	usleep_range(5000, 6000);

	ret = regmap_write(amp->regmap, AD82120B_STATE5, AD82120B_STATE5_INIT);
	if (ret)
		goto err;
	msleep(20);

	/* Mute before the other registers. The reset may have cleared it. */
	ret = regmap_write(amp->regmap, AD82120B_STATE3, AD82120B_STATE3_MUTE);
	if (ret)
		goto err;

	regcache_mark_dirty(amp->regmap);
	ret = regcache_sync(amp->regmap);
	if (ret)
		goto err;
	usleep_range(2000, 3000);

	/* Unmute last */
	ret = regmap_update_bits(amp->regmap, AD82120B_STATE3,
				 AD82120B_STATE3_MUTE, 0);
	if (ret)
		goto err;

	return 0;

err:
	dev_err(amp->dev, "failed to start: %d\n", ret);
	ad82120b_power_off(amp);

	return ret;
}

/*
 * DAPM alone is not enough: it may keep the path up for seconds after a
 * stream has stopped, if another codec on the link asks for that.
 */
static int ad82120b_update(struct ad82120b *amp)
{
	bool on = amp->dapm_on && amp->streaming;

	lockdep_assert_held(&amp->lock);

	if (on == amp->powered)
		return 0;

	if (on)
		return ad82120b_power_on(amp);

	ad82120b_power_off(amp);

	return 0;
}

static int ad82120b_dac_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct ad82120b *amp = snd_soc_component_get_drvdata(component);

	guard(mutex)(&amp->lock);
	amp->dapm_on = SND_SOC_DAPM_EVENT_ON(event);

	return ad82120b_update(amp);
}

static int ad82120b_mute_stream(struct snd_soc_dai *dai, int mute, int direction)
{
	struct ad82120b *amp = snd_soc_dai_get_drvdata(dai);

	guard(mutex)(&amp->lock);
	amp->streaming = !mute;

	return ad82120b_update(amp);
}

static int ad82120b_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params,
			      struct snd_soc_dai *dai)
{
	struct ad82120b *amp = snd_soc_dai_get_drvdata(dai);

	return regmap_update_bits(amp->regmap, AD82120B_STATE2,
				  AD82120B_STATE2_DOUBLE_RATE,
				  params_rate(params) > 48000 ?
				  AD82120B_STATE2_DOUBLE_RATE : 0);
}

static int ad82120b_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct ad82120b *amp = snd_soc_dai_get_drvdata(dai);
	unsigned int val;

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC ||
	    (fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		val = AD82120B_STATE1_FMT_I2S;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		val = AD82120B_STATE1_FMT_LEFT_J;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(amp->regmap, AD82120B_STATE1,
				  AD82120B_STATE1_FMT, val);
}

static const struct snd_soc_dai_ops ad82120b_dai_ops = {
	.hw_params		= ad82120b_hw_params,
	.set_fmt		= ad82120b_set_fmt,
	.mute_stream		= ad82120b_mute_stream,
	.no_capture_mute	= 1,
};

static struct snd_soc_dai_driver ad82120b_dai = {
	.name = "ad82120b",
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
				  SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE |
				  SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &ad82120b_dai_ops,
};

static const DECLARE_TLV_DB_SCALE(ad82120b_vol_tlv, -10300, 50, 0);

static const struct snd_kcontrol_new ad82120b_controls[] = {
	SOC_SINGLE_RANGE_TLV("Master Playback Volume", AD82120B_MASTER_VOL, 0,
			     AD82120B_VOL_LIMIT, AD82120B_VOL_MIN, 1,
			     ad82120b_vol_tlv),
};

static const struct snd_soc_dapm_widget ad82120b_dapm_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   ad82120b_dac_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route ad82120b_dapm_routes[] = {
	{ "OUT", NULL, "DAC" },
};

static void ad82120b_stop(struct ad82120b *amp)
{
	guard(mutex)(&amp->lock);
	amp->dapm_on = false;
	amp->streaming = false;
	ad82120b_update(amp);
}

static void ad82120b_component_remove(struct snd_soc_component *component)
{
	ad82120b_stop(snd_soc_component_get_drvdata(component));
}

static const struct snd_soc_component_driver ad82120b_component = {
	.remove			= ad82120b_component_remove,
	.controls		= ad82120b_controls,
	.num_controls		= ARRAY_SIZE(ad82120b_controls),
	.dapm_widgets		= ad82120b_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(ad82120b_dapm_widgets),
	.dapm_routes		= ad82120b_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(ad82120b_dapm_routes),
	.endianness		= 1,
};

static int ad82120b_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ad82120b *amp;
	unsigned int i;
	int ret;

	amp = devm_kzalloc(dev, sizeof(*amp), GFP_KERNEL);
	if (!amp)
		return -ENOMEM;

	amp->dev = dev;
	i2c_set_clientdata(client, amp);

	ret = devm_mutex_init(dev, &amp->lock);
	if (ret)
		return ret;

	/* Into power-down before anything else, and it stays there */
	amp->powerdown = devm_gpiod_get(dev, "powerdown", GPIOD_OUT_HIGH);
	if (IS_ERR(amp->powerdown))
		return dev_err_probe(dev, PTR_ERR(amp->powerdown),
				     "failed to get the power-down GPIO\n");

	for (i = 0; i < ARRAY_SIZE(amp->supplies); i++)
		amp->supplies[i].supply = ad82120b_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(amp->supplies), amp->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	amp->regmap = devm_regmap_init_i2c(client, &ad82120b_regmap_config);
	if (IS_ERR(amp->regmap))
		return dev_err_probe(dev, PTR_ERR(amp->regmap),
				     "failed to set up the registers\n");

	/* Only fill the cache. The chip gets the values when it starts. */
	regcache_cache_only(amp->regmap, true);
	for (i = 0; i < ARRAY_SIZE(ad82120b_init); i++) {
		ret = regmap_write(amp->regmap, ad82120b_init[i].reg,
				   ad82120b_init[i].def);
		if (ret)
			return ret;
	}

	return devm_snd_soc_register_component(dev, &ad82120b_component,
					       &ad82120b_dai, 1);
}

static void ad82120b_shutdown(struct i2c_client *client)
{
	ad82120b_stop(i2c_get_clientdata(client));
}

static const struct of_device_id ad82120b_of_match[] = {
	{ .compatible = "esmt,ad82120b" },
	{ }
};
MODULE_DEVICE_TABLE(of, ad82120b_of_match);

static const struct i2c_device_id ad82120b_id[] = {
	{ .name = "ad82120b" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ad82120b_id);

static struct i2c_driver ad82120b_driver = {
	.driver = {
		.name		= "ad82120b",
		.of_match_table	= ad82120b_of_match,
	},
	.probe		= ad82120b_probe,
	.shutdown	= ad82120b_shutdown,
	.id_table	= ad82120b_id,
};
module_i2c_driver(ad82120b_driver);

MODULE_DESCRIPTION("ESMT AD82120B speaker amplifier driver");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
