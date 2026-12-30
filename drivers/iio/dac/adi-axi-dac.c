// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices Generic AXI DAC IP core
 * Link: https://wiki.analog.com/resources/fpga/docs/axi_dac_ip
 *
 * Copyright 2016-2024 Analog Devices Inc.
 */
#include <linux/adi-axi-common.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/limits.h>
#include <linux/kstrtox.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/units.h>

#include <linux/iio/backend.h>
#include <linux/iio/buffer-dma.h>
#include <linux/iio/buffer-dmaengine.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>

#include "ad3552r-hs.h"
#include "../adc/adi-axi-ad9361.h"
#include "../../misc/adi-axi-data-offload.h"

/*
 * Register definitions:
 *   https://wiki.analog.com/resources/fpga/docs/axi_dac_ip#register_map
 */

/* Base controls */
#define AXI_DAC_CONFIG_REG			0x0c
#define   AXI_DAC_CONFIG_DDS_DISABLE		BIT(6)

 /* DAC controls */
#define AXI_DAC_RSTN_REG			0x0040
#define   AXI_DAC_RSTN_CE_N			BIT(2)
#define   AXI_DAC_RSTN_MMCM_RSTN		BIT(1)
#define   AXI_DAC_RSTN_RSTN			BIT(0)
#define AXI_DAC_CNTRL_1_REG			0x0044
#define   AXI_DAC_CNTRL_1_SYNC			BIT(0)
#define AXI_DAC_CNTRL_2_REG			0x0048
#define   AXI_DAC_CNTRL_2_SDR_DDR_N		BIT(16)
#define   AXI_DAC_CNTRL_2_SYMB_8B		BIT(14)
#define   ADI_DAC_CNTRL_2_R1_MODE		BIT(5)
#define   AXI_DAC_CNTRL_2_UNSIGNED_DATA		BIT(4)
#define AXI_DAC_STATUS_1_REG			0x0054
#define AXI_DAC_STATUS_2_REG			0x0058
#define AXI_DAC_DRP_STATUS_REG			0x0074
#define   AXI_DAC_DRP_STATUS_DRP_LOCKED		BIT(17)
#define AXI_DAC_CUSTOM_RD_REG			0x0080
#define AXI_DAC_CUSTOM_WR_REG			0x0084
#define   AXI_DAC_CUSTOM_WR_DATA_8		GENMASK(23, 16)
#define   AXI_DAC_CUSTOM_WR_DATA_16		GENMASK(23, 8)
#define AXI_DAC_UI_STATUS_REG			0x0088
#define   AXI_DAC_UI_STATUS_IF_BUSY		BIT(4)
#define AXI_DAC_CUSTOM_CTRL_REG			0x008C
#define   AXI_DAC_CUSTOM_CTRL_ADDRESS		GENMASK(31, 24)
#define   AXI_DAC_CUSTOM_CTRL_MULTI_IO_MODE	GENMASK(3, 2)
#define   AXI_DAC_CUSTOM_CTRL_STREAM		BIT(1)
#define   AXI_DAC_CUSTOM_CTRL_TRANSFER_DATA	BIT(0)

#define AXI_DAC_CUSTOM_CTRL_STREAM_ENABLE	(AXI_DAC_CUSTOM_CTRL_TRANSFER_DATA | \
						 AXI_DAC_CUSTOM_CTRL_STREAM)

/* DAC Channel controls */
#define AXI_DAC_CHAN_CNTRL_1_REG(c)		(0x0400 + (c) * 0x40)
#define AXI_DAC_CHAN_CNTRL_3_REG(c)		(0x0408 + (c) * 0x40)
#define   AXI_DAC_CHAN_CNTRL_3_SCALE_SIGN	BIT(15)
#define   AXI_DAC_CHAN_CNTRL_3_SCALE_INT	BIT(14)
#define   AXI_DAC_CHAN_CNTRL_3_SCALE		GENMASK(14, 0)
#define AXI_DAC_CHAN_CNTRL_2_REG(c)		(0x0404 + (c) * 0x40)
#define   AXI_DAC_CHAN_CNTRL_2_PHASE		GENMASK(31, 16)
#define   AXI_DAC_CHAN_CNTRL_2_FREQUENCY	GENMASK(15, 0)
#define AXI_DAC_CHAN_CNTRL_4_REG(c)		(0x040c + (c) * 0x40)
#define AXI_DAC_CHAN_CNTRL_7_REG(c)		(0x0418 + (c) * 0x40)
#define   AXI_DAC_CHAN_CNTRL_7_DATA_SEL		GENMASK(3, 0)

#define AXI_DAC_CHAN_CNTRL_MAX			15
#define AXI_DAC_RD_ADDR(x)			(BIT(7) | (x))

/* 360 degrees in rad */
#define AXI_DAC_2_PI_MEGA			6283190

enum {
	AXI_DAC_DATA_INTERNAL_TONE,
	AXI_DAC_DATA_DMA = 2,
	AXI_DAC_DATA_INTERNAL_RAMP_16BIT = 11,
};

/* AXI AD9361: 4 DAC channels (2 I/Q pairs), two DDS tones each */
#define AXI_AD9361_NUM_CHAN			4
#define AXI_AD9361_NUM_TONES			(2 * AXI_AD9361_NUM_CHAN)

struct axi_dac_state;

struct axi_dac_info {
	unsigned int version;
	const struct iio_backend_info *backend_info;
	bool has_dac_clk;
	bool has_child_nodes;
	/* no bus clock is described (the AXI AD9361 overlays give none) */
	bool clk_optional;
	/*
	 * The register window lies inside another core node's window (the AXI
	 * AD9361 RX node spans the TX half too), so it is mapped, not requested.
	 */
	bool shared_window;
	/* the frontend sets the interface framing; leave CNTRL_2 as it is */
	bool frontend_framing;
	const struct regmap_config *regmap_config;
	int (*setup)(struct axi_dac_state *st);
};

struct axi_dac_state {
	struct regmap *regmap;
	struct device *dev;
	/*
	 * lock to protect multiple accesses to the device registers and global
	 * data/variables.
	 */
	struct mutex lock;
	const struct axi_dac_info *info;
	u64 dac_clk;
	u32 reg_config;
	int dac_clk_rate;
	/* AXI AD9361 only */
	struct gpio_desc *interp_gpio;
	struct gpio_desc *plddrbypass_gpio;
	struct axi_data_offload_state *data_offload;
	bool interp_avail;
	bool ext_sync;
	bool pl_fifo_en;
	bool fifo_oneshot;
	/* AXI_AD9361_FIFO_*: what the PL DDR FIFO was last set to */
	unsigned int fifo_mode;
	/* the DDS channels' raw attribute: tones (true) or zeros out */
	bool tones_on;
	u32 cached_freq[AXI_AD9361_NUM_TONES];
	/* what the TX tune's custom PN replaced, per channel */
	bool pn_saved[AXI_AD9361_NUM_CHAN];
	u32 pn_save_sel[AXI_AD9361_NUM_CHAN];
	u32 pn_save_iqcor[AXI_AD9361_NUM_CHAN];
};

static int axi_dac_enable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	unsigned int __val;
	int ret;

	guard(mutex)(&st->lock);
	ret = regmap_set_bits(st->regmap, AXI_DAC_RSTN_REG,
			      AXI_DAC_RSTN_MMCM_RSTN);
	if (ret)
		return ret;
	/*
	 * Make sure the DRP (Dynamic Reconfiguration Port) is locked. Not all
	 * designs really use it but if they don't we still get the lock bit
	 * set. So let's do it all the time so the code is generic.
	 */
	ret = regmap_read_poll_timeout(st->regmap, AXI_DAC_DRP_STATUS_REG,
				       __val,
				       __val & AXI_DAC_DRP_STATUS_DRP_LOCKED,
				       100, 1000);
	if (ret)
		return ret;

	return regmap_set_bits(st->regmap, AXI_DAC_RSTN_REG,
			       AXI_DAC_RSTN_RSTN | AXI_DAC_RSTN_MMCM_RSTN);
}

static void axi_dac_disable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	guard(mutex)(&st->lock);
	regmap_write(st->regmap, AXI_DAC_RSTN_REG, 0);
}

static struct iio_buffer *axi_dac_request_buffer(struct iio_backend *back,
						 struct iio_dev *indio_dev)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	const char *dma_name;

	if (device_property_read_string(st->dev, "dma-names", &dma_name))
		dma_name = "tx";

	return iio_dmaengine_buffer_setup_ext(st->dev, indio_dev, dma_name,
					      IIO_BUFFER_DIRECTION_OUT);
}

static void axi_dac_free_buffer(struct iio_backend *back,
				struct iio_buffer *buffer)
{
	iio_dmaengine_buffer_teardown(buffer);
}

enum {
	AXI_DAC_FREQ_TONE_1,
	AXI_DAC_FREQ_TONE_2,
	AXI_DAC_SCALE_TONE_1,
	AXI_DAC_SCALE_TONE_2,
	AXI_DAC_PHASE_TONE_1,
	AXI_DAC_PHASE_TONE_2,
};

static int __axi_dac_frequency_get(struct axi_dac_state *st, unsigned int chan,
				   unsigned int tone_2, unsigned int *freq)
{
	u32 reg, raw;
	int ret;

	if (chan > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;

	if (!st->dac_clk) {
		dev_err(st->dev, "Sampling rate is 0...\n");
		return -EINVAL;
	}

	if (tone_2)
		reg = AXI_DAC_CHAN_CNTRL_4_REG(chan);
	else
		reg = AXI_DAC_CHAN_CNTRL_2_REG(chan);

	ret = regmap_read(st->regmap, reg, &raw);
	if (ret)
		return ret;

	raw = FIELD_GET(AXI_DAC_CHAN_CNTRL_2_FREQUENCY, raw);
	*freq = DIV_ROUND_CLOSEST_ULL(raw * st->dac_clk, BIT(16));

	return 0;
}

static int axi_dac_frequency_get(struct axi_dac_state *st,
				 const struct iio_chan_spec *chan, char *buf,
				 unsigned int tone_2)
{
	unsigned int freq;
	int ret;

	scoped_guard(mutex, &st->lock) {
		ret = __axi_dac_frequency_get(st, chan->channel, tone_2, &freq);
		if (ret)
			return ret;
	}

	return sysfs_emit(buf, "%u\n", freq);
}

static int axi_dac_scale_get(struct axi_dac_state *st,
			     const struct iio_chan_spec *chan, char *buf,
			     unsigned int tone_2)
{
	unsigned int scale, sign;
	int ret, vals[2];
	u32 reg, raw;

	if (chan->channel > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;

	if (tone_2)
		reg = AXI_DAC_CHAN_CNTRL_3_REG(chan->channel);
	else
		reg = AXI_DAC_CHAN_CNTRL_1_REG(chan->channel);

	ret = regmap_read(st->regmap, reg, &raw);
	if (ret)
		return ret;

	sign = FIELD_GET(AXI_DAC_CHAN_CNTRL_3_SCALE_SIGN, raw);
	raw = FIELD_GET(AXI_DAC_CHAN_CNTRL_3_SCALE, raw);
	scale = DIV_ROUND_CLOSEST_ULL((u64)raw * MEGA,
				      AXI_DAC_CHAN_CNTRL_3_SCALE_INT);

	vals[0] = scale / MEGA;
	vals[1] = scale % MEGA;

	if (sign) {
		vals[0] *= -1;
		if (!vals[0])
			vals[1] *= -1;
	}

	return iio_format_value(buf, IIO_VAL_INT_PLUS_MICRO, ARRAY_SIZE(vals),
				vals);
}

static int axi_dac_phase_get(struct axi_dac_state *st,
			     const struct iio_chan_spec *chan, char *buf,
			     unsigned int tone_2)
{
	u32 reg, raw, phase;
	int ret, vals[2];

	if (chan->channel > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;

	if (tone_2)
		reg = AXI_DAC_CHAN_CNTRL_4_REG(chan->channel);
	else
		reg = AXI_DAC_CHAN_CNTRL_2_REG(chan->channel);

	ret = regmap_read(st->regmap, reg, &raw);
	if (ret)
		return ret;

	raw = FIELD_GET(AXI_DAC_CHAN_CNTRL_2_PHASE, raw);
	phase = DIV_ROUND_CLOSEST_ULL((u64)raw * AXI_DAC_2_PI_MEGA, U16_MAX);

	vals[0] = phase / MEGA;
	vals[1] = phase % MEGA;

	return iio_format_value(buf, IIO_VAL_INT_PLUS_MICRO, ARRAY_SIZE(vals),
				vals);
}

static int __axi_dac_frequency_set(struct axi_dac_state *st, unsigned int chan,
				   u64 sample_rate, unsigned int freq,
				   unsigned int tone_2)
{
	u32 reg;
	u16 raw;
	int ret;

	if (chan > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;

	if (!sample_rate || freq > sample_rate / 2) {
		dev_err(st->dev, "Invalid frequency(%u) dac_clk(%llu)\n",
			freq, sample_rate);
		return -EINVAL;
	}

	if (tone_2)
		reg = AXI_DAC_CHAN_CNTRL_4_REG(chan);
	else
		reg = AXI_DAC_CHAN_CNTRL_2_REG(chan);

	raw = DIV64_U64_ROUND_CLOSEST((u64)freq * BIT(16), sample_rate);

	ret = regmap_update_bits(st->regmap, reg,
				 AXI_DAC_CHAN_CNTRL_2_FREQUENCY, raw);
	if (ret)
		return ret;

	/* synchronize channels */
	return regmap_set_bits(st->regmap, AXI_DAC_CNTRL_1_REG,
			       AXI_DAC_CNTRL_1_SYNC);
}

static int axi_dac_frequency_set(struct axi_dac_state *st,
				 const struct iio_chan_spec *chan,
				 const char *buf, size_t len, unsigned int tone_2)
{
	unsigned int freq;
	int ret;

	ret = kstrtou32(buf, 10, &freq);
	if (ret)
		return ret;

	guard(mutex)(&st->lock);
	ret = __axi_dac_frequency_set(st, chan->channel, st->dac_clk, freq,
				      tone_2);
	if (ret)
		return ret;

	return len;
}

static int axi_dac_scale_set(struct axi_dac_state *st,
			     const struct iio_chan_spec *chan,
			     const char *buf, size_t len, unsigned int tone_2)
{
	int integer, frac, scale;
	u32 raw = 0, reg;
	int ret;

	if (chan->channel > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;

	ret = iio_str_to_fixpoint(buf, 100000, &integer, &frac);
	if (ret)
		return ret;

	scale = integer * MEGA + frac;
	if (scale <= -2 * (int)MEGA || scale >= 2 * (int)MEGA)
		return -EINVAL;

	/*  format is 1.1.14 (sign, integer and fractional bits) */
	if (scale < 0) {
		raw = FIELD_PREP(AXI_DAC_CHAN_CNTRL_3_SCALE_SIGN, 1);
		scale *= -1;
	}

	raw |= div_u64((u64)scale * AXI_DAC_CHAN_CNTRL_3_SCALE_INT, MEGA);

	if (tone_2)
		reg = AXI_DAC_CHAN_CNTRL_3_REG(chan->channel);
	else
		reg = AXI_DAC_CHAN_CNTRL_1_REG(chan->channel);

	guard(mutex)(&st->lock);
	ret = regmap_write(st->regmap, reg, raw);
	if (ret)
		return ret;

	/* synchronize channels */
	ret = regmap_set_bits(st->regmap, AXI_DAC_CNTRL_1_REG,
			      AXI_DAC_CNTRL_1_SYNC);
	if (ret)
		return ret;

	return len;
}

static int axi_dac_phase_set(struct axi_dac_state *st,
			     const struct iio_chan_spec *chan,
			     const char *buf, size_t len, unsigned int tone_2)
{
	int integer, frac, phase;
	u32 raw, reg;
	int ret;

	if (chan->channel > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;

	ret = iio_str_to_fixpoint(buf, 100000, &integer, &frac);
	if (ret)
		return ret;

	phase = integer * MEGA + frac;
	if (phase < 0 || phase > AXI_DAC_2_PI_MEGA)
		return -EINVAL;

	raw = DIV_ROUND_CLOSEST_ULL((u64)phase * U16_MAX, AXI_DAC_2_PI_MEGA);

	if (tone_2)
		reg = AXI_DAC_CHAN_CNTRL_4_REG(chan->channel);
	else
		reg = AXI_DAC_CHAN_CNTRL_2_REG(chan->channel);

	guard(mutex)(&st->lock);
	ret = regmap_update_bits(st->regmap, reg, AXI_DAC_CHAN_CNTRL_2_PHASE,
				 FIELD_PREP(AXI_DAC_CHAN_CNTRL_2_PHASE, raw));
	if (ret)
		return ret;

	/* synchronize channels */
	ret = regmap_set_bits(st->regmap, AXI_DAC_CNTRL_1_REG,
			      AXI_DAC_CNTRL_1_SYNC);
	if (ret)
		return ret;

	return len;
}

static int axi_dac_ext_info_set(struct iio_backend *back, uintptr_t private,
				const struct iio_chan_spec *chan,
				const char *buf, size_t len)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	switch (private) {
	case AXI_DAC_FREQ_TONE_1:
	case AXI_DAC_FREQ_TONE_2:
		return axi_dac_frequency_set(st, chan, buf, len,
					     private == AXI_DAC_FREQ_TONE_2);
	case AXI_DAC_SCALE_TONE_1:
	case AXI_DAC_SCALE_TONE_2:
		return axi_dac_scale_set(st, chan, buf, len,
					 private == AXI_DAC_SCALE_TONE_2);
	case AXI_DAC_PHASE_TONE_1:
	case AXI_DAC_PHASE_TONE_2:
		return axi_dac_phase_set(st, chan, buf, len,
					 private == AXI_DAC_PHASE_TONE_2);
	default:
		return -EOPNOTSUPP;
	}
}

static int axi_dac_ext_info_get(struct iio_backend *back, uintptr_t private,
				const struct iio_chan_spec *chan, char *buf)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	switch (private) {
	case AXI_DAC_FREQ_TONE_1:
	case AXI_DAC_FREQ_TONE_2:
		return axi_dac_frequency_get(st, chan, buf,
					     private - AXI_DAC_FREQ_TONE_1);
	case AXI_DAC_SCALE_TONE_1:
	case AXI_DAC_SCALE_TONE_2:
		return axi_dac_scale_get(st, chan, buf,
					 private - AXI_DAC_SCALE_TONE_1);
	case AXI_DAC_PHASE_TONE_1:
	case AXI_DAC_PHASE_TONE_2:
		return axi_dac_phase_get(st, chan, buf,
					 private - AXI_DAC_PHASE_TONE_1);
	default:
		return -EOPNOTSUPP;
	}
}

static const struct iio_chan_spec_ext_info axi_dac_ext_info[] = {
	IIO_BACKEND_EX_INFO("frequency0", IIO_SEPARATE, AXI_DAC_FREQ_TONE_1),
	IIO_BACKEND_EX_INFO("frequency1", IIO_SEPARATE, AXI_DAC_FREQ_TONE_2),
	IIO_BACKEND_EX_INFO("scale0", IIO_SEPARATE, AXI_DAC_SCALE_TONE_1),
	IIO_BACKEND_EX_INFO("scale1", IIO_SEPARATE, AXI_DAC_SCALE_TONE_2),
	IIO_BACKEND_EX_INFO("phase0", IIO_SEPARATE, AXI_DAC_PHASE_TONE_1),
	IIO_BACKEND_EX_INFO("phase1", IIO_SEPARATE, AXI_DAC_PHASE_TONE_2),
	{ }
};

static int axi_dac_extend_chan(struct iio_backend *back,
			       struct iio_chan_spec *chan)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	if (chan->type != IIO_ALTVOLTAGE)
		return -EINVAL;
	if (st->reg_config & AXI_DAC_CONFIG_DDS_DISABLE)
		/* nothing to extend */
		return 0;

	chan->ext_info = axi_dac_ext_info;

	return 0;
}

static int axi_dac_data_source_set(struct iio_backend *back, unsigned int chan,
				   enum iio_backend_data_source data)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	if (chan > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;

	switch (data) {
	case IIO_BACKEND_INTERNAL_CONTINUOUS_WAVE:
		return regmap_update_bits(st->regmap,
					  AXI_DAC_CHAN_CNTRL_7_REG(chan),
					  AXI_DAC_CHAN_CNTRL_7_DATA_SEL,
					  AXI_DAC_DATA_INTERNAL_TONE);
	case IIO_BACKEND_EXTERNAL:
		return regmap_update_bits(st->regmap,
					  AXI_DAC_CHAN_CNTRL_7_REG(chan),
					  AXI_DAC_CHAN_CNTRL_7_DATA_SEL,
					  AXI_DAC_DATA_DMA);
	case IIO_BACKEND_INTERNAL_RAMP_16BIT:
		return regmap_update_bits(st->regmap,
					  AXI_DAC_CHAN_CNTRL_7_REG(chan),
					  AXI_DAC_CHAN_CNTRL_7_DATA_SEL,
					  AXI_DAC_DATA_INTERNAL_RAMP_16BIT);
	default:
		return -EINVAL;
	}
}

static int axi_dac_data_source_get(struct iio_backend *back, unsigned int chan,
				   enum iio_backend_data_source *data)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	int ret;
	u32 val;

	if (chan > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;

	ret = regmap_read(st->regmap, AXI_DAC_CHAN_CNTRL_7_REG(chan), &val);
	if (ret)
		return ret;

	switch (val) {
	case AXI_DAC_DATA_INTERNAL_TONE:
		*data = IIO_BACKEND_INTERNAL_CONTINUOUS_WAVE;
		return 0;
	case AXI_DAC_DATA_DMA:
		*data = IIO_BACKEND_EXTERNAL;
		return 0;
	case AXI_DAC_DATA_INTERNAL_RAMP_16BIT:
		*data = IIO_BACKEND_INTERNAL_RAMP_16BIT;
		return 0;
	default:
		return -EIO;
	}
}

static int axi_dac_set_sample_rate(struct iio_backend *back, unsigned int chan,
				   u64 sample_rate)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	unsigned int freq;
	int ret, tone;

	if (chan > AXI_DAC_CHAN_CNTRL_MAX)
		return -EINVAL;
	if (!sample_rate)
		return -EINVAL;
	if (st->reg_config & AXI_DAC_CONFIG_DDS_DISABLE)
		/* sample_rate has no meaning if DDS is disabled */
		return 0;

	guard(mutex)(&st->lock);
	/*
	 * If dac_clk is 0 then this must be the first time we're being notified
	 * about the interface sample rate. Hence, just update our internal
	 * variable and bail... If it's not 0, then we get the current DDS
	 * frequency (for the old rate) and update the registers for the new
	 * sample rate.
	 */
	if (!st->dac_clk) {
		st->dac_clk = sample_rate;
		return 0;
	}

	for (tone = 0; tone <= AXI_DAC_FREQ_TONE_2; tone++) {
		ret = __axi_dac_frequency_get(st, chan, tone, &freq);
		if (ret)
			return ret;

		ret = __axi_dac_frequency_set(st, chan, sample_rate, tone, freq);
		if (ret)
			return ret;
	}

	st->dac_clk = sample_rate;

	return 0;
}

static int axi_dac_reg_access(struct iio_backend *back, unsigned int reg,
			      unsigned int writeval, unsigned int *readval)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	if (readval)
		return regmap_read(st->regmap, reg, readval);

	return regmap_write(st->regmap, reg, writeval);
}

static int axi_dac_ddr_enable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	return regmap_clear_bits(st->regmap, AXI_DAC_CNTRL_2_REG,
				 AXI_DAC_CNTRL_2_SDR_DDR_N);
}

static int axi_dac_ddr_disable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	return regmap_set_bits(st->regmap, AXI_DAC_CNTRL_2_REG,
			       AXI_DAC_CNTRL_2_SDR_DDR_N);
}

static int axi_dac_wait_bus_free(struct axi_dac_state *st)
{
	u32 val;
	int ret;

	ret = regmap_read_poll_timeout(st->regmap, AXI_DAC_UI_STATUS_REG, val,
		FIELD_GET(AXI_DAC_UI_STATUS_IF_BUSY, val) == 0, 10,
		100 * KILO);
	if (ret == -ETIMEDOUT)
		dev_err(st->dev, "AXI bus timeout\n");

	return ret;
}

static int axi_dac_data_stream_enable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	int ret;

	ret = axi_dac_wait_bus_free(st);
	if (ret)
		return ret;

	return regmap_set_bits(st->regmap, AXI_DAC_CUSTOM_CTRL_REG,
			       AXI_DAC_CUSTOM_CTRL_STREAM_ENABLE);
}

static int axi_dac_data_stream_disable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	return regmap_clear_bits(st->regmap, AXI_DAC_CUSTOM_CTRL_REG,
				 AXI_DAC_CUSTOM_CTRL_STREAM_ENABLE);
}

static int axi_dac_data_transfer_addr(struct iio_backend *back, u32 address)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	if (address > FIELD_MAX(AXI_DAC_CUSTOM_CTRL_ADDRESS))
		return -EINVAL;

	/*
	 * Sample register address, when the DAC is configured, or stream
	 * start address when the FSM is in stream state.
	 */
	return regmap_update_bits(st->regmap, AXI_DAC_CUSTOM_CTRL_REG,
				  AXI_DAC_CUSTOM_CTRL_ADDRESS,
				  FIELD_PREP(AXI_DAC_CUSTOM_CTRL_ADDRESS,
				  address));
}

static int axi_dac_data_format_set(struct iio_backend *back, unsigned int ch,
				   const struct iio_backend_data_fmt *data)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	switch (data->type) {
	case IIO_BACKEND_DATA_UNSIGNED:
		return regmap_clear_bits(st->regmap, AXI_DAC_CNTRL_2_REG,
					 AXI_DAC_CNTRL_2_UNSIGNED_DATA);
	default:
		return -EINVAL;
	}
}

static int __axi_dac_bus_reg_write(struct iio_backend *back, u32 reg,
				 u32 val, size_t data_size)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	int ret;
	u32 ival;

	/*
	 * Both AXI_DAC_CNTRL_2_REG and AXI_DAC_CUSTOM_WR_REG need to know
	 * the data size. So keeping data size control here only,
	 * since data size is mandatory for the current transfer.
	 * DDR state handled separately by specific backend calls,
	 * generally all raw register writes are SDR.
	 */
	if (data_size == sizeof(u16))
		ival = FIELD_PREP(AXI_DAC_CUSTOM_WR_DATA_16, val);
	else
		ival = FIELD_PREP(AXI_DAC_CUSTOM_WR_DATA_8, val);

	ret = regmap_write(st->regmap, AXI_DAC_CUSTOM_WR_REG, ival);
	if (ret)
		return ret;

	if (data_size == sizeof(u8))
		ret = regmap_set_bits(st->regmap, AXI_DAC_CNTRL_2_REG,
				      AXI_DAC_CNTRL_2_SYMB_8B);
	else
		ret = regmap_clear_bits(st->regmap, AXI_DAC_CNTRL_2_REG,
					AXI_DAC_CNTRL_2_SYMB_8B);
	if (ret)
		return ret;

	ret = regmap_update_bits(st->regmap, AXI_DAC_CUSTOM_CTRL_REG,
				 AXI_DAC_CUSTOM_CTRL_ADDRESS,
				 FIELD_PREP(AXI_DAC_CUSTOM_CTRL_ADDRESS, reg));
	if (ret)
		return ret;

	ret = regmap_update_bits(st->regmap, AXI_DAC_CUSTOM_CTRL_REG,
				 AXI_DAC_CUSTOM_CTRL_TRANSFER_DATA,
				 AXI_DAC_CUSTOM_CTRL_TRANSFER_DATA);
	if (ret)
		return ret;

	ret = axi_dac_wait_bus_free(st);
	if (ret)
		return ret;

	/* Cleaning always AXI_DAC_CUSTOM_CTRL_TRANSFER_DATA */
	return regmap_clear_bits(st->regmap, AXI_DAC_CUSTOM_CTRL_REG,
				 AXI_DAC_CUSTOM_CTRL_TRANSFER_DATA);
}

static int axi_dac_bus_reg_write(struct iio_backend *back, u32 reg,
					u32 val, size_t data_size)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	guard(mutex)(&st->lock);
	return __axi_dac_bus_reg_write(back, reg, val, data_size);
}

static int axi_dac_bus_reg_read(struct iio_backend *back, u32 reg, u32 *val,
				size_t data_size)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	int ret;

	guard(mutex)(&st->lock);

	/*
	 * SPI, we write with read flag, then we read just at the AXI
	 * io address space to get data read.
	 */
	ret = __axi_dac_bus_reg_write(back, AXI_DAC_RD_ADDR(reg), 0,
				      data_size);
	if (ret)
		return ret;

	ret = axi_dac_wait_bus_free(st);
	if (ret)
		return ret;

	return regmap_read(st->regmap, AXI_DAC_CUSTOM_RD_REG, val);
}

static int axi_dac_bus_set_io_mode(struct iio_backend *back,
				   enum ad3552r_io_mode mode)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	int ret;

	if (mode > AD3552R_IO_MODE_QSPI)
		return -EINVAL;

	guard(mutex)(&st->lock);

	ret = regmap_update_bits(st->regmap, AXI_DAC_CUSTOM_CTRL_REG,
			AXI_DAC_CUSTOM_CTRL_MULTI_IO_MODE,
			FIELD_PREP(AXI_DAC_CUSTOM_CTRL_MULTI_IO_MODE, mode));
	if (ret)
		return ret;

	return axi_dac_wait_bus_free(st);
}

static void axi_dac_child_remove(void *data)
{
	platform_device_unregister(data);
}

static int axi_dac_create_platform_device(struct axi_dac_state *st,
					  struct fwnode_handle *child)
{
	struct ad3552r_hs_platform_data pdata = {
		.bus_reg_read = axi_dac_bus_reg_read,
		.bus_reg_write = axi_dac_bus_reg_write,
		.bus_set_io_mode = axi_dac_bus_set_io_mode,
		.bus_sample_data_clock_hz = st->dac_clk_rate,
	};
	struct platform_device_info pi = {
		.parent = st->dev,
		.name = fwnode_get_name(child),
		.id = PLATFORM_DEVID_AUTO,
		.fwnode = child,
		.data = &pdata,
		.size_data = sizeof(pdata),
	};
	struct platform_device *pdev;

	pdev = platform_device_register_full(&pi);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);

	return devm_add_action_or_reset(st->dev, axi_dac_child_remove, pdev);
}

/*
 * AXI AD9361 DDS ("adi,axi-ad9361-dds-6.00.a", and "adi,axi-ad9364-dds-6.00.a"
 * for the same core in an AD9364 / 1R1T design, which uses channels 0 and 1
 * only): the TX half of the ADI AD9361/AD9364 interface core,
 * https://wiki.analog.com/resources/fpga/docs/axi_ad9361,
 * at ADI_AXI_AD9361_TX_OFFSET of the core's register window. Its frontend is
 * the ad9361 driver, which registers the TX IIO device ("cf-ad9361-dds-core-lpc")
 * with the attribute set cf_axi_dds gave it. Over the generic AXI DAC this
 * half has two DDS tones per channel addressed as IIO channels 0..7 (channel
 * x is DAC channel x / 2, tone x % 2), a 1.1.14 scale per tone, per-channel
 * IQ correction, the rate control, the R1 framing bit, the TX delay taps, the
 * external-sync controls, an interpolation stage on images built with one
 * (GP_CONTROL[0] or a GPIO), and the PL DDR FIFO in front of the TX DMA. The
 * value formats below are cf_axi_dds's, so userspace reads and writes the
 * same numbers (phase in millidegrees, frequency in Hz, the scale and IQ
 * coefficients as signed 1.1.14).
 */
#define AXI_AD9361_DAC_REG_FRAME		0x0050
#define   AXI_AD9361_DAC_FRAME			BIT(0)
#define AXI_AD9361_DAC_REG_RATECNTRL		0x004c
#define   AXI_AD9361_DAC_RATE			GENMASK(7, 0)
#define AXI_AD9361_DAC_REG_SYNC_STATUS		0x0068
#define   AXI_AD9361_DAC_SYNC_STATUS		BIT(0)
#define AXI_AD9361_DAC_REG_VDMA_STATUS		0x0088
#define   AXI_AD9361_DAC_VDMA_OVF		BIT(1)
#define   AXI_AD9361_DAC_VDMA_UNF		BIT(0)
#define AXI_AD9361_DAC_REG_GP_CONTROL		0x00bc
#define   AXI_AD9361_DAC_GP_CONTROL_INT8	BIT(0)
#define AXI_AD9361_DAC_CONFIG_EXT_SYNC		BIT(12)
#define   AXI_AD9361_DAC_EXT_SYNC_ARM		BIT(1)
#define   AXI_AD9361_DAC_EXT_SYNC_DISARM	BIT(2)
#define   AXI_AD9361_DAC_MANUAL_SYNC_REQ	BIT(8)
/* per tone x: scale at CNTRL_1/CNTRL_3, phase and increment at CNTRL_2/CNTRL_4 */
#define AXI_AD9361_DDS_SCALE_REG(x)		(0x0400 + ((x) >> 1) * 0x40 + ((x) & 1) * 0x8)
#define AXI_AD9361_DDS_TONE_REG(x)		(0x0404 + ((x) >> 1) * 0x40 + ((x) & 1) * 0x8)
#define   AXI_AD9361_DDS_SCALE			GENMASK(15, 0)
#define   AXI_AD9361_DDS_INIT			GENMASK(31, 16)
#define   AXI_AD9361_DDS_INCR			GENMASK(15, 0)
#define AXI_AD9361_DAC_CHAN_CNTRL_6(c)		(0x0414 + (c) * 0x40)
#define   AXI_AD9361_DAC_IQCOR_ENB		BIT(2)
#define AXI_AD9361_DAC_CHAN_CNTRL_8(c)		(0x041c + (c) * 0x40)
#define   AXI_AD9361_DAC_IQCOR_COEFF_1		GENMASK(31, 16)
#define   AXI_AD9361_DAC_IQCOR_COEFF_2		GENMASK(15, 0)
#define AXI_AD9361_DAC_REG_DELAY(l)		(0x0800 + (l) * 0x4)
#define AXI_AD9361_DAC_MAX_REG			0x0ffc
/* CHAN_CNTRL_7 data selects */
#define AXI_AD9361_DAC_SEL_DDS			0
#define AXI_AD9361_DAC_SEL_DMA			2
#define AXI_AD9361_DAC_SEL_ZERO			3
#define AXI_AD9361_DAC_SEL_LOOPBACK		8
#define AXI_AD9361_DAC_SEL_PN_CUSTOM		9
#define AXI_AD9361_DAC_SEL_RAMP_16		11
/* 1.1.14 (sign, integer, fraction) */
#define AXI_AD9361_ONE				0x4000
#define AXI_AD9361_SIGN				0x8000
/* the PL DDR FIFO's last setting */
#define AXI_AD9361_FIFO_UNSET			0
#define AXI_AD9361_FIFO_DISABLE			1
#define AXI_AD9361_FIFO_ENABLE			2
/* the defaults cf_axi_dds programmed, before the DT overrides */
#define AXI_AD9361_DEFAULT_SCALE		0x1000	/* 0.25 */
#define AXI_AD9361_DEFAULT_FREQ			40000000

static const char * const axi_ad9361_dac_sync_ctrls[] = {
	"arm", "disarm", "trigger_manual",
};

static int axi_ad9361_to_1_1_14(int val, int val2, u32 *res)
{
	u32 i;
	u64 val64;

	switch (val) {
	case 1:
		i = AXI_AD9361_ONE;
		break;
	case -1:
		i = AXI_AD9361_SIGN | AXI_AD9361_ONE;
		break;
	case 0:
		i = 0;
		if (val2 < 0) {
			i = AXI_AD9361_SIGN;
			val2 *= -1;
		}
		break;
	default:
		return -EINVAL;
	}

	val64 = (u64)val2 * AXI_AD9361_ONE + (MICRO / 2);
	do_div(val64, MICRO);

	*res = i | val64;

	return 0;
}

static int axi_ad9361_format_1_1_14(u32 val, char *buf)
{
	int vals[2], sign;
	u64 val64;

	sign = (val & AXI_AD9361_SIGN) ? -1 : 1;
	vals[0] = (val & AXI_AD9361_ONE) ? sign : 0;

	val &= ~(AXI_AD9361_SIGN | AXI_AD9361_ONE);
	val64 = val * 1000000ULL + (AXI_AD9361_ONE / 2);
	do_div(val64, AXI_AD9361_ONE);

	vals[1] = vals[0] ? (int)val64 : (int)val64 * sign;

	return iio_format_value(buf, IIO_VAL_INT_PLUS_MICRO, ARRAY_SIZE(vals),
				vals);
}

/* the parse the IIO core applies to an info_mask attribute */
static int axi_ad9361_parse(const char *buf, int *val, int *val2)
{
	return iio_str_to_fixpoint(buf, 100000, val, val2);
}

/* the DAC-wide sync that makes tone and select changes take effect */
static int axi_ad9361_dac_sync(struct axi_dac_state *st)
{
	return regmap_write(st->regmap, AXI_DAC_CNTRL_1_REG,
			    AXI_DAC_CNTRL_1_SYNC);
}

static int axi_ad9361_dac_sync_frame(struct axi_dac_state *st)
{
	int ret;

	msleep(10); /* until the clocks are stable */

	ret = regmap_write(st->regmap, AXI_AD9361_DAC_REG_FRAME, 0);
	if (ret)
		return ret;

	return regmap_write(st->regmap, AXI_AD9361_DAC_REG_FRAME,
			    AXI_AD9361_DAC_FRAME);
}

static int axi_ad9361_dac_datasel(struct axi_dac_state *st, unsigned int chan,
				  unsigned int sel)
{
	return regmap_update_bits(st->regmap, AXI_DAC_CHAN_CNTRL_7_REG(chan),
				  AXI_DAC_CHAN_CNTRL_7_DATA_SEL,
				  FIELD_PREP(AXI_DAC_CHAN_CNTRL_7_DATA_SEL, sel));
}

static int axi_ad9361_dac_datasel_all(struct axi_dac_state *st,
				      unsigned int sel)
{
	unsigned int chan;
	int ret;

	for (chan = 0; chan < AXI_AD9361_NUM_CHAN; chan++) {
		ret = axi_ad9361_dac_datasel(st, chan, sel);
		if (ret)
			return ret;
	}

	return 0;
}

/* the 16-bit phase increment of @freq at the current DAC clock */
static u32 axi_ad9361_dds_incr(struct axi_dac_state *st, u64 freq)
{
	return div64_u64(freq * 0xFFFFULL, st->dac_clk);
}

static int axi_ad9361_dds_default(struct axi_dac_state *st, unsigned int tone,
				  u32 phase, u32 freq, u32 scale)
{
	u64 val64;
	u32 val;
	int ret;

	st->cached_freq[tone] = freq;

	val = FIELD_PREP(AXI_AD9361_DDS_INCR, axi_ad9361_dds_incr(st, freq)) | 1;
	val64 = (u64)phase * 0x10000ULL + (360000 / 2);
	do_div(val64, 360000);
	val |= FIELD_PREP(AXI_AD9361_DDS_INIT, val64);

	ret = regmap_write(st->regmap, AXI_AD9361_DDS_SCALE_REG(tone),
			   FIELD_PREP(AXI_AD9361_DDS_SCALE, scale));
	if (ret)
		return ret;

	return regmap_write(st->regmap, AXI_AD9361_DDS_TONE_REG(tone), val);
}

/*
 * The power-up state cf_axi_dds gave the DDS: every channel on its tones, the
 * tone pairs of the I channels at 90 degrees and of the Q channels at 0, at
 * adi,axi-dds-default-frequency / -scale, tones on.
 */
static int axi_ad9361_dds_defaults(struct axi_dac_state *st)
{
	u32 scale = AXI_AD9361_DEFAULT_SCALE, freq = AXI_AD9361_DEFAULT_FREQ;
	unsigned int tone;
	u32 phase;
	int ret;

	device_property_read_u32(st->dev, "adi,axi-dds-default-scale", &scale);
	device_property_read_u32(st->dev, "adi,axi-dds-default-frequency",
				 &freq);

	ret = axi_ad9361_dac_datasel_all(st, AXI_AD9361_DAC_SEL_DDS);
	if (ret)
		return ret;

	for (tone = 0; tone < AXI_AD9361_NUM_TONES; tone += 2) {
		phase = ((tone / 2) % 2) ? 0 : 90000;

		ret = axi_ad9361_dds_default(st, tone, phase, freq, scale);
		if (ret)
			return ret;

		ret = axi_ad9361_dds_default(st, tone + 1, phase, freq, scale);
		if (ret)
			return ret;
	}

	st->tones_on = true;

	ret = axi_ad9361_dac_sync(st);
	if (ret)
		return ret;

	return axi_ad9361_dac_sync_frame(st);
}

/* out of reset as cf_axi_dds did: MMCM first, the DRP locked, then the datapath */
static int axi_ad9361_dac_enable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	unsigned int val;
	int ret;

	guard(mutex)(&st->lock);
	ret = regmap_read(st->regmap, AXI_DAC_RSTN_REG, &val);
	if (ret)
		return ret;

	if (!(val & AXI_DAC_RSTN_MMCM_RSTN)) {
		ret = regmap_write(st->regmap, AXI_DAC_RSTN_REG,
				   AXI_DAC_RSTN_MMCM_RSTN);
		if (ret)
			return ret;

		ret = regmap_read_poll_timeout(st->regmap,
					       AXI_DAC_DRP_STATUS_REG, val,
					       val & AXI_DAC_DRP_STATUS_DRP_LOCKED,
					       1000, 100000);
		if (ret) {
			dev_err(st->dev, "DRP unlocked.\n");
			return ret;
		}
	}

	return regmap_write(st->regmap, AXI_DAC_RSTN_REG,
			    AXI_DAC_RSTN_RSTN | AXI_DAC_RSTN_MMCM_RSTN);
}

/*
 * The core in reset. A reset core starts over: the next sample rate the
 * frontend reports programs the default tones again.
 */
static void axi_ad9361_dac_disable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	guard(mutex)(&st->lock);
	regmap_write(st->regmap, AXI_DAC_RSTN_REG, 0);
	st->dac_clk = 0;
}

/*
 * The DAC clock, core-wide (@chan is ignored). The first rate after a reset
 * programs the default tones; a later one keeps every tone's frequency by
 * recomputing its increment, as cf_axi_dds's clock notifier did.
 */
static int axi_ad9361_dac_set_sample_rate(struct iio_backend *back,
					  unsigned int chan, u64 sample_rate)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	unsigned int tone;
	int ret;

	if (!sample_rate)
		return -EINVAL;

	guard(mutex)(&st->lock);
	if (!st->dac_clk) {
		st->dac_clk = sample_rate;
		return axi_ad9361_dds_defaults(st);
	}

	st->dac_clk = sample_rate;

	for (tone = 0; tone < AXI_AD9361_NUM_TONES; tone++) {
		ret = regmap_update_bits(st->regmap,
					 AXI_AD9361_DDS_TONE_REG(tone),
					 AXI_AD9361_DDS_INCR,
					 FIELD_PREP(AXI_AD9361_DDS_INCR,
						    axi_ad9361_dds_incr(st, st->cached_freq[tone])) | 1);
		if (ret)
			return ret;
	}

	ret = axi_ad9361_dac_sync(st);
	if (ret)
		return ret;

	return axi_ad9361_dac_sync_frame(st);
}

static int axi_ad9361_dac_data_source_set(struct iio_backend *back,
					  unsigned int chan,
					  enum iio_backend_data_source data)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	unsigned int sel;

	if (chan >= AXI_AD9361_NUM_CHAN)
		return -EINVAL;

	switch (data) {
	case IIO_BACKEND_INTERNAL_CONTINUOUS_WAVE:
		sel = AXI_AD9361_DAC_SEL_DDS;
		break;
	case IIO_BACKEND_EXTERNAL:
		sel = AXI_AD9361_DAC_SEL_DMA;
		break;
	case IIO_BACKEND_INTERNAL_RAMP_16BIT:
		sel = AXI_AD9361_DAC_SEL_RAMP_16;
		break;
	case IIO_BACKEND_INTERNAL_ZERO:
		sel = AXI_AD9361_DAC_SEL_ZERO;
		break;
	case IIO_BACKEND_INTERNAL_LOOPBACK:
		sel = AXI_AD9361_DAC_SEL_LOOPBACK;
		break;
	default:
		return -EINVAL;
	}

	guard(mutex)(&st->lock);
	return axi_ad9361_dac_datasel(st, chan, sel);
}

static int axi_ad9361_dac_data_source_get(struct iio_backend *back,
					  unsigned int chan,
					  enum iio_backend_data_source *data)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	u32 val;
	int ret;

	if (chan >= AXI_AD9361_NUM_CHAN)
		return -EINVAL;

	ret = regmap_read(st->regmap, AXI_DAC_CHAN_CNTRL_7_REG(chan), &val);
	if (ret)
		return ret;

	switch (FIELD_GET(AXI_DAC_CHAN_CNTRL_7_DATA_SEL, val)) {
	case AXI_AD9361_DAC_SEL_DDS:
		*data = IIO_BACKEND_INTERNAL_CONTINUOUS_WAVE;
		return 0;
	case AXI_AD9361_DAC_SEL_DMA:
		*data = IIO_BACKEND_EXTERNAL;
		return 0;
	case AXI_AD9361_DAC_SEL_RAMP_16:
		*data = IIO_BACKEND_INTERNAL_RAMP_16BIT;
		return 0;
	case AXI_AD9361_DAC_SEL_ZERO:
		*data = IIO_BACKEND_INTERNAL_ZERO;
		return 0;
	case AXI_AD9361_DAC_SEL_LOOPBACK:
		*data = IIO_BACKEND_INTERNAL_LOOPBACK;
		return 0;
	default:
		/* a select with no data source (the tune's PN, SED, ...) */
		return -EIO;
	}
}

/*
 * The TX side of the AD9361 digital-interface tune: the channel sends the
 * custom PN with its IQ correction off; NO_TEST_PATTERN puts back what was
 * there. The register sequence is the one the tune always wrote.
 */
static int axi_ad9361_dac_test_pattern_set(struct iio_backend *back,
					   unsigned int chan,
					   enum iio_backend_test_pattern pattern)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	int ret;

	if (chan >= AXI_AD9361_NUM_CHAN)
		return -EINVAL;

	guard(mutex)(&st->lock);
	switch (pattern) {
	case IIO_BACKEND_NO_TEST_PATTERN:
		if (!st->pn_saved[chan])
			return 0;

		ret = regmap_write(st->regmap, AXI_DAC_CHAN_CNTRL_7_REG(chan),
				   st->pn_save_sel[chan]);
		if (ret)
			return ret;

		ret = axi_ad9361_dac_sync(st);
		if (ret)
			return ret;

		st->pn_saved[chan] = false;

		return regmap_write(st->regmap, AXI_AD9361_DAC_CHAN_CNTRL_6(chan),
				    st->pn_save_iqcor[chan]);
	case IIO_BACKEND_ADI_PN_CUSTOM:
		if (!st->pn_saved[chan]) {
			ret = regmap_read(st->regmap,
					  AXI_AD9361_DAC_CHAN_CNTRL_6(chan),
					  &st->pn_save_iqcor[chan]);
			if (ret)
				return ret;

			ret = regmap_read(st->regmap,
					  AXI_DAC_CHAN_CNTRL_7_REG(chan),
					  &st->pn_save_sel[chan]);
			if (ret)
				return ret;

			st->pn_saved[chan] = true;
		}

		ret = regmap_write(st->regmap, AXI_DAC_CHAN_CNTRL_7_REG(chan),
				   AXI_AD9361_DAC_SEL_PN_CUSTOM);
		if (ret)
			return ret;

		/* IQ correction off */
		ret = regmap_write(st->regmap, AXI_AD9361_DAC_CHAN_CNTRL_6(chan), 0);
		if (ret)
			return ret;

		return axi_ad9361_dac_sync(st);
	default:
		return -EINVAL;
	}
}

static int axi_ad9361_dac_iodelay_set(struct iio_backend *back,
				      unsigned int lane, unsigned int taps)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	return regmap_write(st->regmap, AXI_AD9361_DAC_REG_DELAY(lane), taps);
}

static int axi_ad9361_dac_r1_mode_set(struct iio_backend *back, bool enable)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	return regmap_assign_bits(st->regmap, AXI_DAC_CNTRL_2_REG,
				  ADI_DAC_CNTRL_2_R1_MODE, enable);
}

/* RATECNTRL holds the cycles per sample minus one */
static int axi_ad9361_dac_interface_rate_set(struct iio_backend *back,
					     unsigned int cycles)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	if (cycles - 1 > FIELD_MAX(AXI_AD9361_DAC_RATE))
		return -EINVAL;

	return regmap_write(st->regmap, AXI_AD9361_DAC_REG_RATECNTRL,
			    FIELD_PREP(AXI_AD9361_DAC_RATE, cycles - 1));
}

/* the interpolation stage: a ratio of 1 or 8, DAC-wide (@chan is ignored) */
static int axi_ad9361_dac_interpolation_set(struct iio_backend *back,
					    unsigned int chan,
					    unsigned int ratio)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	u32 reg;
	int ret;

	if (!st->interp_avail)
		return -EOPNOTSUPP;
	if (ratio != 1 && ratio != 8)
		return -EINVAL;

	guard(mutex)(&st->lock);
	ret = regmap_read(st->regmap, AXI_AD9361_DAC_REG_GP_CONTROL, &reg);
	if (ret)
		return ret;

	if (ratio == 8)
		reg |= AXI_AD9361_DAC_GP_CONTROL_INT8;
	else
		reg &= ~AXI_AD9361_DAC_GP_CONTROL_INT8;

	if (st->interp_gpio) {
		gpiod_set_value_cansleep(st->interp_gpio,
					 reg & AXI_AD9361_DAC_GP_CONTROL_INT8);
		return 0;
	}

	return regmap_write(st->regmap, AXI_AD9361_DAC_REG_GP_CONTROL, reg);
}

/* a TX DMA stream starts: clear the stale underflow/overflow latches */
static int axi_ad9361_dac_data_stream_enable(struct iio_backend *back)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	return regmap_write(st->regmap, AXI_AD9361_DAC_REG_VDMA_STATUS,
			    AXI_AD9361_DAC_VDMA_OVF | AXI_AD9361_DAC_VDMA_UNF);
}

static int axi_ad9361_fifo_oneshot(struct axi_dac_state *st, bool enable)
{
	int ret;

	if (!st->data_offload)
		return -ENODEV;

	if (st->fifo_oneshot == enable)
		return 0;

	ret = axi_data_offload_ctrl_oneshot(st->data_offload, enable);
	if (!ret)
		st->fifo_oneshot = enable;

	return ret;
}

static int axi_ad9361_fifo_ctrl(struct axi_dac_state *st, bool enable)
{
	unsigned int mode = enable ? AXI_AD9361_FIFO_ENABLE :
				     AXI_AD9361_FIFO_DISABLE;
	int ret;

	if (st->data_offload) {
		if (st->fifo_mode == mode)
			return 0;

		ret = axi_data_offload_ctrl_bypass(st->data_offload, !enable);
		if (!ret)
			st->fifo_mode = mode;

		return ret;
	}

	if (!st->plddrbypass_gpio)
		return -ENODEV;

	if (st->fifo_mode == mode)
		return 0;

	ret = gpiod_direction_output(st->plddrbypass_gpio, !enable);
	if (!ret)
		st->fifo_mode = mode;

	return ret;
}

/*
 * cf_axi_dds's submit hook (I3): with the PL DDR FIFO in use, a cyclic block
 * is handed to the DMA once and repeated by the FIFO, and a non-cyclic one
 * runs the FIFO in oneshot; without it, the FIFO is bypassed. A board with
 * neither a data offload engine nor the bypass GPIO just submits.
 */
static int axi_ad9361_dac_buffer_submit(struct iio_dma_buffer_queue *queue,
					struct iio_dma_buffer_block *block)
{
	struct axi_dac_state *st = queue->driver_data;
	bool enable_fifo = false;
	bool oneshot = true;

	if (block->bytes_used) {
		if (st->pl_fifo_en) {
			enable_fifo = true;
			if (block->cyclic) {
				block->cyclic = false;
				oneshot = false;
			}

			axi_ad9361_fifo_oneshot(st, oneshot);
		}

		axi_ad9361_fifo_ctrl(st, enable_fifo);
	}

	return iio_dmaengine_buffer_submit_block(queue, block);
}

static const struct iio_dma_buffer_ops axi_ad9361_dac_dma_ops = {
	.submit = axi_ad9361_dac_buffer_submit,
	.abort = iio_dmaengine_buffer_abort,
};

static struct iio_buffer *axi_ad9361_dac_request_buffer(struct iio_backend *back,
							struct iio_dev *indio_dev)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	const char *dma_name;
	u32 id;
	int ret;

	/* as with cf_axi_dds, only the master core of an MCS pair streams */
	ret = regmap_read(st->regmap, ADI_AXI_REG_ID, &id);
	if (ret)
		return ERR_PTR(ret);
	if (id)
		return ERR_PTR(-ENODEV);

	if (device_property_read_string(st->dev, "dma-names", &dma_name))
		dma_name = "tx";

	return iio_dmaengine_buffer_setup_with_ops(st->dev, indio_dev, dma_name,
						   IIO_BUFFER_DIRECTION_OUT,
						   &axi_ad9361_dac_dma_ops, st);
}

static const struct iio_chan_spec_ext_info axi_ad9361_dac_tone_ext_info[] = {
	IIO_BACKEND_EX_INFO("raw", IIO_SEPARATE, ADI_AXI_AD9361_TX_RAW),
	IIO_BACKEND_EX_INFO("scale", IIO_SEPARATE, ADI_AXI_AD9361_TX_SCALE),
	IIO_BACKEND_EX_INFO("phase", IIO_SEPARATE, ADI_AXI_AD9361_TX_PHASE),
	IIO_BACKEND_EX_INFO("frequency", IIO_SEPARATE,
			    ADI_AXI_AD9361_TX_FREQUENCY),
	{ }
};

static const struct iio_chan_spec_ext_info axi_ad9361_dac_chan_ext_info[] = {
	IIO_BACKEND_EX_INFO("calibscale", IIO_SEPARATE,
			    ADI_AXI_AD9361_CALIBSCALE),
	IIO_BACKEND_EX_INFO("calibphase", IIO_SEPARATE,
			    ADI_AXI_AD9361_CALIBPHASE),
	{ }
};

/*
 * The DDS tone channels (IIO_ALTVOLTAGE 0..7) get raw / scale / phase /
 * frequency; the buffer channels (IIO_VOLTAGE 0..3) get calibscale /
 * calibphase and start at identity IQ coefficients, as cf_axi_dds set them.
 */
static int axi_ad9361_dac_extend_chan(struct iio_backend *back,
				      struct iio_chan_spec *chan)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);
	unsigned int c = chan->channel;
	u32 coeff;
	int ret;

	switch (chan->type) {
	case IIO_ALTVOLTAGE:
		if (c >= AXI_AD9361_NUM_TONES)
			return -EINVAL;

		chan->ext_info = axi_ad9361_dac_tone_ext_info;
		return 0;
	case IIO_VOLTAGE:
		if (c >= AXI_AD9361_NUM_CHAN)
			return -EINVAL;

		if (c % 2)
			coeff = FIELD_PREP(AXI_AD9361_DAC_IQCOR_COEFF_2, AXI_AD9361_ONE);
		else
			coeff = FIELD_PREP(AXI_AD9361_DAC_IQCOR_COEFF_1, AXI_AD9361_ONE);

		ret = regmap_write(st->regmap, AXI_AD9361_DAC_CHAN_CNTRL_8(c),
				   coeff);
		if (ret)
			return ret;

		chan->ext_info = axi_ad9361_dac_chan_ext_info;
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * The IQ-correction coefficient behind calibscale (@phase false) or
 * calibphase (@phase true) of buffer channel @c: cf_axi_dds kept calibscale
 * in COEFF_1 of even channels and COEFF_2 of odd ones, calibphase the other.
 */
static bool axi_ad9361_dac_coeff_is_1(unsigned int c, bool phase)
{
	return !((c + phase) % 2);
}

static int axi_ad9361_dac_coeff_get(struct axi_dac_state *st, unsigned int c,
				    bool phase, char *buf)
{
	u32 reg;
	int ret;

	if (c >= AXI_AD9361_NUM_CHAN)
		return -EINVAL;

	scoped_guard(mutex, &st->lock) {
		ret = regmap_read(st->regmap, AXI_AD9361_DAC_CHAN_CNTRL_8(c), &reg);
		if (ret)
			return ret;
	}

	if (axi_ad9361_dac_coeff_is_1(c, phase))
		reg = FIELD_GET(AXI_AD9361_DAC_IQCOR_COEFF_1, reg);
	else
		reg = FIELD_GET(AXI_AD9361_DAC_IQCOR_COEFF_2, reg);

	return axi_ad9361_format_1_1_14(reg, buf);
}

static int axi_ad9361_dac_coeff_set(struct axi_dac_state *st, unsigned int c,
				    bool phase, const char *buf, size_t len)
{
	int val, val2, ret;
	u32 coeff;

	if (c >= AXI_AD9361_NUM_CHAN)
		return -EINVAL;

	ret = axi_ad9361_parse(buf, &val, &val2);
	if (ret)
		return ret;

	ret = axi_ad9361_to_1_1_14(val, val2, &coeff);
	if (ret)
		return ret;

	guard(mutex)(&st->lock);
	if (axi_ad9361_dac_coeff_is_1(c, phase))
		ret = regmap_update_bits(st->regmap, AXI_AD9361_DAC_CHAN_CNTRL_8(c),
					 AXI_AD9361_DAC_IQCOR_COEFF_1,
					 FIELD_PREP(AXI_AD9361_DAC_IQCOR_COEFF_1, coeff));
	else
		ret = regmap_update_bits(st->regmap, AXI_AD9361_DAC_CHAN_CNTRL_8(c),
					 AXI_AD9361_DAC_IQCOR_COEFF_2,
					 FIELD_PREP(AXI_AD9361_DAC_IQCOR_COEFF_2, coeff));
	if (ret)
		return ret;

	ret = regmap_write(st->regmap, AXI_AD9361_DAC_CHAN_CNTRL_6(c),
			   AXI_AD9361_DAC_IQCOR_ENB);
	if (ret)
		return ret;

	return len;
}

static int axi_ad9361_dac_tone_get(struct axi_dac_state *st, uintptr_t private,
				   unsigned int tone, char *buf)
{
	u64 val64;
	u32 reg;
	int ret;

	if (tone >= AXI_AD9361_NUM_TONES)
		return -EINVAL;

	guard(mutex)(&st->lock);
	switch (private) {
	case ADI_AXI_AD9361_TX_RAW:
		return sysfs_emit(buf, "%d\n", st->tones_on);
	case ADI_AXI_AD9361_TX_SCALE:
		ret = regmap_read(st->regmap, AXI_AD9361_DDS_SCALE_REG(tone), &reg);
		if (ret)
			return ret;

		return axi_ad9361_format_1_1_14(FIELD_GET(AXI_AD9361_DDS_SCALE, reg),
						buf);
	case ADI_AXI_AD9361_TX_FREQUENCY:
		ret = regmap_read(st->regmap, AXI_AD9361_DDS_TONE_REG(tone), &reg);
		if (ret)
			return ret;

		val64 = (u64)FIELD_GET(AXI_AD9361_DDS_INCR, reg) * st->dac_clk;
		do_div(val64, 0xFFFF);

		return sysfs_emit(buf, "%d\n", (int)val64);
	case ADI_AXI_AD9361_TX_PHASE:
		ret = regmap_read(st->regmap, AXI_AD9361_DDS_TONE_REG(tone), &reg);
		if (ret)
			return ret;

		val64 = (u64)FIELD_GET(AXI_AD9361_DDS_INIT, reg) * 360000ULL +
			(0x10000 / 2);
		do_div(val64, 0x10000);

		return sysfs_emit(buf, "%d\n", (int)val64);
	default:
		return -EOPNOTSUPP;
	}
}

static int axi_ad9361_dac_tone_set(struct axi_dac_state *st, uintptr_t private,
				   unsigned int tone, const char *buf,
				   size_t len)
{
	int val, val2, ret;
	u64 val64;
	u32 reg;

	if (tone >= AXI_AD9361_NUM_TONES)
		return -EINVAL;

	ret = axi_ad9361_parse(buf, &val, &val2);
	if (ret)
		return ret;

	guard(mutex)(&st->lock);
	switch (private) {
	case ADI_AXI_AD9361_TX_RAW:
		/* every channel between its tones and zeros, as cf_axi_dds did */
		st->tones_on = !!val;

		ret = axi_ad9361_dac_sync(st);
		if (ret)
			return ret;

		ret = axi_ad9361_dac_datasel_all(st, st->tones_on ?
						 AXI_AD9361_DAC_SEL_DDS :
						 AXI_AD9361_DAC_SEL_ZERO);
		break;
	case ADI_AXI_AD9361_TX_SCALE:
		ret = axi_ad9361_to_1_1_14(val, val2, &reg);
		if (ret)
			return ret;

		ret = regmap_write(st->regmap, AXI_AD9361_DDS_SCALE_REG(tone),
				   FIELD_PREP(AXI_AD9361_DDS_SCALE, reg));
		if (ret)
			return ret;

		ret = axi_ad9361_dac_sync(st);
		break;
	case ADI_AXI_AD9361_TX_FREQUENCY:
		if (!st->dac_clk || val > st->dac_clk / 2)
			return -EINVAL;

		ret = regmap_read(st->regmap, AXI_AD9361_DDS_TONE_REG(tone), &reg);
		if (ret)
			return ret;

		reg &= ~AXI_AD9361_DDS_INCR;
		reg |= FIELD_PREP(AXI_AD9361_DDS_INCR,
				  axi_ad9361_dds_incr(st, val)) | 1;

		ret = regmap_write(st->regmap, AXI_AD9361_DDS_TONE_REG(tone), reg);
		if (ret)
			return ret;

		val64 = (u64)FIELD_GET(AXI_AD9361_DDS_INCR, reg) * st->dac_clk;
		do_div(val64, 0xFFFF);
		st->cached_freq[tone] = val64;

		ret = axi_ad9361_dac_sync(st);
		break;
	case ADI_AXI_AD9361_TX_PHASE:
		if (val < 0 || val > 360000)
			return -EINVAL;

		if (val == 360000)
			val = 0;

		val64 = (u64)val * 0x10000ULL + (360000 / 2);
		do_div(val64, 360000);

		ret = regmap_update_bits(st->regmap, AXI_AD9361_DDS_TONE_REG(tone),
					 AXI_AD9361_DDS_INIT,
					 FIELD_PREP(AXI_AD9361_DDS_INIT, val64));
		if (ret)
			return ret;

		ret = axi_ad9361_dac_sync(st);
		break;
	default:
		return -EOPNOTSUPP;
	}

	return ret ? ret : len;
}

static int axi_ad9361_dac_sync_start_get(struct axi_dac_state *st,
					 uintptr_t private, char *buf)
{
	u32 reg;
	int ret;

	if (private == ADI_AXI_AD9361_SYNC_START_AVAIL)
		return sysfs_emit(buf, "%s\n", st->ext_sync ?
				  "arm disarm trigger_manual" : "arm");

	ret = regmap_read(st->regmap, AXI_AD9361_DAC_REG_SYNC_STATUS, &reg);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%s\n", reg & AXI_AD9361_DAC_SYNC_STATUS ?
			  axi_ad9361_dac_sync_ctrls[0] :
			  axi_ad9361_dac_sync_ctrls[1]);
}

static int axi_ad9361_dac_sync_start_set(struct axi_dac_state *st,
					 const char *buf, size_t len)
{
	static const u32 ctrl[] = {
		AXI_AD9361_DAC_EXT_SYNC_ARM,
		AXI_AD9361_DAC_EXT_SYNC_DISARM,
		AXI_AD9361_DAC_MANUAL_SYNC_REQ,
	};
	int ret;

	ret = sysfs_match_string(axi_ad9361_dac_sync_ctrls, buf);
	if (ret < 0)
		return ret;

	guard(mutex)(&st->lock);
	if (st->ext_sync)
		ret = regmap_write(st->regmap, AXI_DAC_CNTRL_1_REG, ctrl[ret]);
	else if (ret == 0)
		ret = axi_ad9361_dac_sync(st);
	else
		/* without external sync only "arm" does anything */
		ret = 0;

	return ret ? ret : len;
}

static int axi_ad9361_dac_ext_info_get(struct iio_backend *back,
				       uintptr_t private,
				       const struct iio_chan_spec *chan,
				       char *buf)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	switch (private) {
	case ADI_AXI_AD9361_CALIBSCALE:
		return axi_ad9361_dac_coeff_get(st, chan->channel, false, buf);
	case ADI_AXI_AD9361_CALIBPHASE:
		return axi_ad9361_dac_coeff_get(st, chan->channel, true, buf);
	case ADI_AXI_AD9361_TX_RAW:
	case ADI_AXI_AD9361_TX_SCALE:
	case ADI_AXI_AD9361_TX_FREQUENCY:
	case ADI_AXI_AD9361_TX_PHASE:
		return axi_ad9361_dac_tone_get(st, private, chan->channel, buf);
	case ADI_AXI_AD9361_SYNC_START:
	case ADI_AXI_AD9361_SYNC_START_AVAIL:
		return axi_ad9361_dac_sync_start_get(st, private, buf);
	default:
		return -EOPNOTSUPP;
	}
}

static int axi_ad9361_dac_ext_info_set(struct iio_backend *back,
				       uintptr_t private,
				       const struct iio_chan_spec *chan,
				       const char *buf, size_t len)
{
	struct axi_dac_state *st = iio_backend_get_priv(back);

	switch (private) {
	case ADI_AXI_AD9361_CALIBSCALE:
		return axi_ad9361_dac_coeff_set(st, chan->channel, false, buf, len);
	case ADI_AXI_AD9361_CALIBPHASE:
		return axi_ad9361_dac_coeff_set(st, chan->channel, true, buf, len);
	case ADI_AXI_AD9361_TX_RAW:
	case ADI_AXI_AD9361_TX_SCALE:
	case ADI_AXI_AD9361_TX_FREQUENCY:
	case ADI_AXI_AD9361_TX_PHASE:
		return axi_ad9361_dac_tone_set(st, private, chan->channel, buf,
					       len);
	case ADI_AXI_AD9361_SYNC_START:
		return axi_ad9361_dac_sync_start_set(st, buf, len);
	default:
		return -EOPNOTSUPP;
	}
}

static int axi_ad9361_dac_setup(struct axi_dac_state *st)
{
	st->ext_sync = !!(st->reg_config & AXI_AD9361_DAC_CONFIG_EXT_SYNC);
	st->pl_fifo_en = device_property_read_bool(st->dev,
						   "adi,axi-pl-fifo-enable");

	st->data_offload = devm_axi_data_offload_get_optional(st->dev);
	if (IS_ERR(st->data_offload))
		return PTR_ERR(st->data_offload);

	st->plddrbypass_gpio = devm_gpiod_get_optional(st->dev, "plddrbypass",
						       GPIOD_ASIS);
	if (IS_ERR(st->plddrbypass_gpio))
		return dev_err_probe(st->dev, PTR_ERR(st->plddrbypass_gpio),
				     "plddrbypass gpio error\n");

	st->interp_avail = device_property_read_bool(st->dev,
						     "adi,axi-interpolation-core-available");
	if (!st->interp_avail)
		return 0;

	st->interp_gpio = devm_gpiod_get_optional(st->dev, "interpolation",
						  GPIOD_OUT_LOW);
	if (IS_ERR(st->interp_gpio))
		return dev_err_probe(st->dev, PTR_ERR(st->interp_gpio),
				     "interpolation gpio error\n");

	return 0;
}

static const struct iio_backend_ops axi_ad9361_dac_ops = {
	.enable = axi_ad9361_dac_enable,
	.disable = axi_ad9361_dac_disable,
	.request_buffer = axi_ad9361_dac_request_buffer,
	.free_buffer = axi_dac_free_buffer,
	.extend_chan_spec = axi_ad9361_dac_extend_chan,
	.ext_info_set = axi_ad9361_dac_ext_info_set,
	.ext_info_get = axi_ad9361_dac_ext_info_get,
	.data_source_set = axi_ad9361_dac_data_source_set,
	.data_source_get = axi_ad9361_dac_data_source_get,
	.set_sample_rate = axi_ad9361_dac_set_sample_rate,
	.test_pattern_set = axi_ad9361_dac_test_pattern_set,
	.iodelay_set = axi_ad9361_dac_iodelay_set,
	.oversampling_ratio_set = axi_ad9361_dac_interpolation_set,
	.data_stream_enable = axi_ad9361_dac_data_stream_enable,
	.r1_mode_set = axi_ad9361_dac_r1_mode_set,
	.interface_rate_set = axi_ad9361_dac_interface_rate_set,
	.debugfs_reg_access = iio_backend_debugfs_ptr(axi_dac_reg_access),
};

static const struct iio_backend_ops axi_dac_generic_ops = {
	.enable = axi_dac_enable,
	.disable = axi_dac_disable,
	.request_buffer = axi_dac_request_buffer,
	.free_buffer = axi_dac_free_buffer,
	.extend_chan_spec = axi_dac_extend_chan,
	.ext_info_set = axi_dac_ext_info_set,
	.ext_info_get = axi_dac_ext_info_get,
	.data_source_set = axi_dac_data_source_set,
	.set_sample_rate = axi_dac_set_sample_rate,
	.debugfs_reg_access = iio_backend_debugfs_ptr(axi_dac_reg_access),
};

static const struct iio_backend_ops axi_ad3552r_ops = {
	.enable = axi_dac_enable,
	.disable = axi_dac_disable,
	.request_buffer = axi_dac_request_buffer,
	.free_buffer = axi_dac_free_buffer,
	.data_source_set = axi_dac_data_source_set,
	.data_source_get = axi_dac_data_source_get,
	.ddr_enable = axi_dac_ddr_enable,
	.ddr_disable = axi_dac_ddr_disable,
	.data_stream_enable = axi_dac_data_stream_enable,
	.data_stream_disable = axi_dac_data_stream_disable,
	.data_format_set = axi_dac_data_format_set,
	.data_transfer_addr = axi_dac_data_transfer_addr,
};

static const struct iio_backend_info axi_dac_generic = {
	.name = "axi-dac",
	.ops = &axi_dac_generic_ops,
	.caps = IIO_BACKEND_CAP_BUFFER | IIO_BACKEND_CAP_ENABLE,
};

static const struct iio_backend_info axi_ad3552r = {
	.name = "axi-ad3552r",
	.ops = &axi_ad3552r_ops,
	.caps = IIO_BACKEND_CAP_BUFFER | IIO_BACKEND_CAP_ENABLE,
};

static const struct iio_backend_info axi_ad9361_dac = {
	.name = "axi-ad9361-dds",
	.ops = &axi_ad9361_dac_ops,
	.caps = IIO_BACKEND_CAP_BUFFER | IIO_BACKEND_CAP_ENABLE |
		IIO_BACKEND_CAP_CALIBRATION,
};

static const struct regmap_config axi_dac_regmap_config = {
	.val_bits = 32,
	.reg_bits = 32,
	.reg_stride = 4,
	.max_register = 0x0800,
};

/* the AXI AD9361 TX half reaches past 0x800: the TX delay taps */
static const struct regmap_config axi_ad9361_dac_regmap_config = {
	.val_bits = 32,
	.reg_bits = 32,
	.reg_stride = 4,
	.max_register = AXI_AD9361_DAC_MAX_REG,
};

static void __iomem *axi_dac_map(struct platform_device *pdev,
				 const struct axi_dac_info *info)
{
	struct resource *res;
	void __iomem *base;

	if (!info->shared_window)
		return devm_platform_ioremap_resource(pdev, 0);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);

	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base)
		return IOMEM_ERR_PTR(-ENOMEM);

	return base;
}

static int axi_dac_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct axi_dac_state *st;
	void __iomem *base;
	unsigned int ver;
	struct clk *clk;
	int ret;

	st = devm_kzalloc_obj(dev, *st);
	if (!st)
		return -ENOMEM;

	st->info = device_get_match_data(dev);
	if (!st->info)
		return -ENODEV;

	if (st->info->clk_optional) {
		/*
		 * Named only: the node's unnamed clock, if any, is the
		 * frontend's sample clock, which the frontend provides.
		 */
		clk = devm_clk_get_optional_enabled(dev, "s_axi_aclk");
	} else {
		clk = devm_clk_get_enabled(dev, "s_axi_aclk");
		if (IS_ERR(clk))
			/* Backward compat., old fdt versions without clock-names. */
			clk = devm_clk_get_enabled(dev, NULL);
	}
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	if (st->info->has_dac_clk) {
		struct clk *dac_clk;

		dac_clk = devm_clk_get_enabled(dev, "dac_clk");
		if (IS_ERR(dac_clk))
			return dev_err_probe(dev, PTR_ERR(dac_clk),
					     "failed to get dac_clk clock\n");

		/* We only care about the streaming mode rate */
		st->dac_clk_rate = clk_get_rate(dac_clk) / 2;
	}

	base = axi_dac_map(pdev, st->info);
	if (IS_ERR(base))
		return PTR_ERR(base);

	st->dev = dev;
	st->regmap = devm_regmap_init_mmio(dev, base,
					   st->info->regmap_config ?:
					   &axi_dac_regmap_config);
	if (IS_ERR(st->regmap))
		return dev_err_probe(dev, PTR_ERR(st->regmap),
				     "failed to init register map\n");

	/*
	 * Force disable the core. Up to the frontend to enable us. And we can
	 * still read/write registers...
	 */
	ret = regmap_write(st->regmap, AXI_DAC_RSTN_REG, 0);
	if (ret)
		return ret;

	ret = regmap_read(st->regmap, ADI_AXI_REG_VERSION, &ver);
	if (ret)
		return ret;

	if (ADI_AXI_PCORE_VER_MAJOR(ver) != ADI_AXI_PCORE_VER_MAJOR(st->info->version))
		return dev_err_probe(dev, -ENODEV,
				     "Major version mismatch. Expected %d.%.2d.%c, Reported %d.%.2d.%c\n",
				     ADI_AXI_PCORE_VER_MAJOR(st->info->version),
				     ADI_AXI_PCORE_VER_MINOR(st->info->version),
				     ADI_AXI_PCORE_VER_PATCH(st->info->version),
				     ADI_AXI_PCORE_VER_MAJOR(ver),
				     ADI_AXI_PCORE_VER_MINOR(ver),
				     ADI_AXI_PCORE_VER_PATCH(ver));

	/* Let's get the core read only configuration */
	ret = regmap_read(st->regmap, AXI_DAC_CONFIG_REG, &st->reg_config);
	if (ret)
		return ret;

	/*
	 * In some designs, setting the R1_MODE bit to 0 (which is the default
	 * value) causes all channels of the frontend to be routed to the same
	 * DMA (so they are sampled together). This is for things like
	 * Multiple-Input and Multiple-Output (MIMO). As most of the times we
	 * want independent channels let's override the core's default value and
	 * set the R1_MODE bit.
	 */
	if (!st->info->frontend_framing) {
		ret = regmap_set_bits(st->regmap, AXI_DAC_CNTRL_2_REG,
				      ADI_DAC_CNTRL_2_R1_MODE);
		if (ret)
			return ret;
	}

	mutex_init(&st->lock);

	if (st->info->setup) {
		ret = st->info->setup(st);
		if (ret)
			return ret;
	}

	ret = devm_iio_backend_register(dev, st->info->backend_info, st);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register iio backend\n");

	device_for_each_child_node_scoped(dev, child) {
		int val;

		if (!st->info->has_child_nodes)
			return dev_err_probe(dev, -EINVAL,
					     "invalid fdt axi-dac compatible.");

		/* Processing only reg 0 node */
		ret = fwnode_property_read_u32(child, "reg", &val);
		if (ret)
			return dev_err_probe(dev, ret, "invalid reg property.");
		if (val != 0)
			return dev_err_probe(dev, -EINVAL,
					     "invalid node address.");

		ret = axi_dac_create_platform_device(st, child);
		if (ret)
			return dev_err_probe(dev, -EINVAL,
					     "cannot create device.");
	}

	dev_info(dev, "AXI DAC IP core (%d.%.2d.%c) probed\n",
		 ADI_AXI_PCORE_VER_MAJOR(ver),
		 ADI_AXI_PCORE_VER_MINOR(ver),
		 ADI_AXI_PCORE_VER_PATCH(ver));

	return 0;
}

static const struct axi_dac_info dac_generic = {
	.version = ADI_AXI_PCORE_VER(9, 1, 'b'),
	.backend_info = &axi_dac_generic,
};

static const struct axi_dac_info dac_ad3552r = {
	.version = ADI_AXI_PCORE_VER(9, 1, 'b'),
	.backend_info = &axi_ad3552r,
	.has_dac_clk = true,
	.has_child_nodes = true,
};

/*
 * One vendor image reads DAC 9.01.b (0x00090162), another
 * 0x00090262: major 9, as cf_axi_dds expected (ADI_AXI_PCORE_VER(9, 0, 'a')).
 */
static const struct axi_dac_info dac_ad9361 = {
	.version = ADI_AXI_PCORE_VER(9, 0, 'a'),
	.backend_info = &axi_ad9361_dac,
	.clk_optional = true,
	.shared_window = true,
	.frontend_framing = true,
	.regmap_config = &axi_ad9361_dac_regmap_config,
	.setup = axi_ad9361_dac_setup,
};

static const struct of_device_id axi_dac_of_match[] = {
	{ .compatible = "adi,axi-dac-9.1.b", .data = &dac_generic },
	{ .compatible = "adi,axi-ad3552r", .data = &dac_ad3552r },
	{ .compatible = "adi,axi-ad9361-dds-6.00.a", .data = &dac_ad9361 },
	{ .compatible = "adi,axi-ad9364-dds-6.00.a", .data = &dac_ad9361 },
	{ }
};
MODULE_DEVICE_TABLE(of, axi_dac_of_match);

static struct platform_driver axi_dac_driver = {
	.driver = {
		.name = "adi-axi-dac",
		.of_match_table = axi_dac_of_match,
	},
	.probe = axi_dac_probe,
};
module_platform_driver(axi_dac_driver);

MODULE_AUTHOR("Nuno Sa <nuno.sa@analog.com>");
MODULE_DESCRIPTION("Analog Devices Generic AXI DAC IP core driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_DMAENGINE_BUFFER");
MODULE_IMPORT_NS("IIO_BACKEND");
