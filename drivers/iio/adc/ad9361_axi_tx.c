// SPDX-License-Identifier: GPL-2.0
/*
 * AD9361 Agile RF Transceiver: the TX data path on the AXI AD9361 interface
 * core, as an iio backend front-end of the core's TX (DDS) half -- an
 * "adi,axi-ad9361-dds-6.00.a" (or, in an AD9364 design,
 * "adi,axi-ad9364-dds-6.00.a") backend of adi-axi-dac.c.
 *
 * This registers the TX IIO device userspace knows as "cf-ad9361-dds-core-lpc"
 * (named after the DDS core's DT node, as cf_axi_dds named it) with the
 * channels, attributes and TX DMA buffer cf_axi_dds gave it: TX1 and TX2 on
 * the AD9361 DDS compatible, TX1 only on the AD9364 one.
 *
 * It runs on a child device of the AD9361 SPI device (ad9361_axi_tx_spawn()),
 * not on the SPI device itself: the DDS core's node names the transceiver's
 * TX sample clock, so the DDS backend binds only after the ad9361 driver has
 * bound. The child's probe defers until then, hands the backend to the
 * interface setup and the tune (ad9361_axi_tx_attach()), and registers the
 * TX IIO device. The child is the backend's front-end and the TX IIO device's
 * parent, so the backend ext_info helpers find the TX backend through it.
 *
 * Copyright 2012-2016 Analog Devices Inc.
 */

#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/clk/clkscale.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <linux/iio/backend.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>

#include "ad9361.h"
#include "adi-axi-ad9361.h"

#define AD9361_AXI_TX_NUM_BUF		4
#define AD9361_AXI_TX_NUM_DDS		8
#define AD9361_AXI_TX_NUM_CHAN		(AD9361_AXI_TX_NUM_BUF + AD9361_AXI_TX_NUM_DDS)
#define AD9364_AXI_DDS_COMPATIBLE	"adi,axi-ad9364-dds-6.00.a"

/* the TX device's channel set, by the DDS core's compatible */
struct ad9361_axi_tx_chans {
	const struct iio_chan_spec	*channels;
	unsigned int			num_chan;
	unsigned int			num_buf;
	const unsigned long		*scan_masks;
};

struct ad9361_axi_tx {
	struct ad9361_axi_rx	*rx;
	struct iio_backend	*back;
	struct device_node	*np;
	const struct ad9361_axi_tx_chans *chans;
	/* the DDS core's sample clock ("sampl_clk"), with its DT clock scale */
	struct clk		*clk;
	struct clock_scale	clkscale;
	struct notifier_block	clk_nb;
	/* protects interpolation */
	struct mutex		lock;
	/* the interpolation ratio in force; 0 when the image has no such stage */
	unsigned int		interpolation;
	struct iio_chan_spec	channels[AD9361_AXI_TX_NUM_CHAN];
};

static const unsigned int ad9361_axi_tx_interpolation[] = { 1, 8 };

static u64 ad9361_axi_tx_dac_clk(struct ad9361_axi_tx *tx)
{
	return clk_get_rate_scaled(tx->clk, &tx->clkscale);
}

static int ad9361_axi_tx_read_raw(struct iio_dev *indio_dev,
				  struct iio_chan_spec const *chan,
				  int *val, int *val2, long mask)
{
	struct ad9361_axi_tx *tx = iio_priv(indio_dev);
	u64 freq;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ: {
		freq = ad9361_axi_tx_dac_clk(tx);

		/* the buffer channels run at the interpolated rate */
		guard(mutex)(&tx->lock);
		if (chan->type == IIO_VOLTAGE && tx->interpolation)
			do_div(freq, tx->interpolation);

		*val = lower_32_bits(freq);
		*val2 = upper_32_bits(freq);

		return IIO_VAL_INT_64;
	}
	default:
		return -EINVAL;
	}
}

static int ad9361_axi_tx_interpolation_store(struct ad9361_axi_tx *tx,
					     unsigned long frequency)
{
	unsigned long ratio;
	unsigned int i;

	if (!frequency)
		return -EINVAL;

	ratio = DIV_ROUND_CLOSEST_ULL(ad9361_axi_tx_dac_clk(tx), frequency);

	for (i = 0; i < ARRAY_SIZE(ad9361_axi_tx_interpolation); i++) {
		if (ratio != ad9361_axi_tx_interpolation[i])
			continue;

		tx->interpolation = ratio;
		return iio_backend_oversampling_ratio_set(tx->back, 0, ratio);
	}

	return -EINVAL;
}

/*
 * As with cf_axi_dds on the AD9361: only the buffer channels' rate is
 * writable, and only on an image with the interpolation stage, which it
 * selects; the DAC clock is the transceiver's.
 */
static int ad9361_axi_tx_write_raw(struct iio_dev *indio_dev,
				   struct iio_chan_spec const *chan,
				   int val, int val2, long mask)
{
	struct ad9361_axi_tx *tx = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ: {
		guard(mutex)(&tx->lock);
		if (chan->type != IIO_VOLTAGE || !tx->interpolation)
			return -EINVAL;

		return ad9361_axi_tx_interpolation_store(tx, val) ? -EINVAL : 0;
	}
	default:
		return -EINVAL;
	}
}

static int ad9361_axi_tx_update_scan_mode(struct iio_dev *indio_dev,
					  const unsigned long *scan_mask)
{
	struct ad9361_axi_tx *tx = iio_priv(indio_dev);
	unsigned int i;
	int ret;

	for (i = 0; i < iio_get_masklength(indio_dev); i++) {
		ret = iio_backend_data_source_set(tx->back, i,
						  test_bit(i, scan_mask) ?
						  IIO_BACKEND_EXTERNAL :
						  IIO_BACKEND_INTERNAL_CONTINUOUS_WAVE);
		if (ret)
			return ret;
	}

	return 0;
}

static int ad9361_axi_tx_buffer_preenable(struct iio_dev *indio_dev)
{
	struct ad9361_axi_tx *tx = iio_priv(indio_dev);

	return iio_backend_data_stream_enable(tx->back);
}

/* a stopped TX buffer leaves every channel on its tones, as cf_axi_dds did */
static int ad9361_axi_tx_buffer_postdisable(struct iio_dev *indio_dev)
{
	struct ad9361_axi_tx *tx = iio_priv(indio_dev);
	unsigned int i;
	int ret;

	for (i = 0; i < tx->chans->num_buf; i++) {
		ret = iio_backend_data_source_set(tx->back, i,
						  IIO_BACKEND_INTERNAL_CONTINUOUS_WAVE);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct iio_buffer_setup_ops ad9361_axi_tx_buffer_ops = {
	.preenable = ad9361_axi_tx_buffer_preenable,
	.postdisable = ad9361_axi_tx_buffer_postdisable,
};

static ssize_t ad9361_axi_tx_samp_freq_avail(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	struct ad9361_axi_tx *tx = iio_priv(dev_to_iio_dev(dev));
	u64 freq = ad9361_axi_tx_dac_clk(tx);
	unsigned int i;
	int len = 0;

	for (i = 0; i < ARRAY_SIZE(ad9361_axi_tx_interpolation); i++)
		len += sysfs_emit_at(buf, len, "%llu ",
				     div_u64(freq, ad9361_axi_tx_interpolation[i]));
	len += sysfs_emit_at(buf, len, "\n");

	return len;
}

/* device-level core controls, served by the backend's ext_info ops */
static ssize_t ad9361_axi_tx_core_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ad9361_axi_tx *tx = iio_priv(indio_dev);

	return iio_backend_ext_info_get(indio_dev, to_iio_dev_attr(attr)->address,
					&tx->channels[0], buf);
}

static ssize_t ad9361_axi_tx_core_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ad9361_axi_tx *tx = iio_priv(indio_dev);

	return iio_backend_ext_info_set(indio_dev, to_iio_dev_attr(attr)->address,
					&tx->channels[0], buf, len);
}

static IIO_DEVICE_ATTR(sync_start_enable, 0644, ad9361_axi_tx_core_show,
		       ad9361_axi_tx_core_store, ADI_AXI_AD9361_SYNC_START);
static IIO_DEVICE_ATTR(sync_start_enable_available, 0444,
		       ad9361_axi_tx_core_show, NULL,
		       ADI_AXI_AD9361_SYNC_START_AVAIL);
static IIO_DEVICE_ATTR(out_voltage_sampling_frequency_available, 0444,
		       ad9361_axi_tx_samp_freq_avail, NULL, 0);

static struct attribute *ad9361_axi_tx_attrs[] = {
	&iio_dev_attr_sync_start_enable.dev_attr.attr,
	&iio_dev_attr_sync_start_enable_available.dev_attr.attr,
	NULL,
};

static struct attribute *ad9361_axi_tx_int_attrs[] = {
	&iio_dev_attr_sync_start_enable.dev_attr.attr,
	&iio_dev_attr_sync_start_enable_available.dev_attr.attr,
	&iio_dev_attr_out_voltage_sampling_frequency_available.dev_attr.attr,
	NULL,
};

static const struct attribute_group ad9361_axi_tx_group = {
	.attrs = ad9361_axi_tx_attrs,
};

static const struct attribute_group ad9361_axi_tx_int_group = {
	.attrs = ad9361_axi_tx_int_attrs,
};

/*
 * The transceiver's SPI registers, as cf_axi_dds's direct_reg_access gave
 * them for an address without its core bit (and as ad9467 does on its
 * front-end). Having it makes the IIO core create this device's debugfs
 * directory, which iio_backend_debugfs_add() needs for the DDS core's
 * backend0/direct_reg_access. The core registers cf_axi_dds reached with
 * bit 31 set are there now; such an address, or any above the SPI's 10-bit
 * range, is refused rather than masked onto a transceiver register.
 */
static int ad9361_axi_tx_reg_access(struct iio_dev *indio_dev,
				    unsigned int reg, unsigned int writeval,
				    unsigned int *readval)
{
	struct ad9361_axi_tx *tx = iio_priv(indio_dev);
	struct ad9361_rf_phy *phy = ad9361_axi_tx_phy(tx->rx);
	int ret;

	if (reg != AD_ADDR(reg))
		return -EINVAL;

	guard(mutex)(&phy->lock);

	if (!readval)
		return ad9361_spi_write(phy->spi, reg, writeval);

	ret = ad9361_spi_read(phy->spi, reg);
	if (ret < 0)
		return ret;
	*readval = ret;

	return 0;
}

static const struct iio_info ad9361_axi_tx_info = {
	.read_raw = ad9361_axi_tx_read_raw,
	.write_raw = ad9361_axi_tx_write_raw,
	.update_scan_mode = ad9361_axi_tx_update_scan_mode,
	.debugfs_reg_access = ad9361_axi_tx_reg_access,
	.attrs = &ad9361_axi_tx_group,
};

static const struct iio_info ad9361_axi_tx_int_info = {
	.read_raw = ad9361_axi_tx_read_raw,
	.write_raw = ad9361_axi_tx_write_raw,
	.update_scan_mode = ad9361_axi_tx_update_scan_mode,
	.debugfs_reg_access = ad9361_axi_tx_reg_access,
	.attrs = &ad9361_axi_tx_int_group,
};

/* one channel, one I/Q pair, or both pairs */
static const unsigned long ad9361_axi_tx_scan_masks[] = {
	0x01, 0x02, 0x04, 0x08, 0x03, 0x0C, 0x0F,
	0x00,
};

/*
 * calibscale / calibphase on the buffer channels and raw / scale / phase /
 * frequency on the DDS tone channels are added by the backend
 * (iio_backend_extend_chan_spec()), with the sysfs names cf_axi_dds's
 * info_mask bits and ext_info gave them.
 */
#define AD9361_AXI_TX_BUF_CHAN(_chan)					\
	{ .type = IIO_VOLTAGE,						\
	  .indexed = 1,							\
	  .output = 1,							\
	  .channel = _chan,						\
	  .info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	  .scan_index = _chan,						\
	  .scan_type = {						\
		.sign = 's',						\
		.realbits = 16,						\
		.storagebits = 16,					\
		.shift = 0,						\
	  },								\
	}

#define AD9361_AXI_TX_DDS_CHAN(_chan, _name)				\
	{ .type = IIO_ALTVOLTAGE,					\
	  .indexed = 1,							\
	  .output = 1,							\
	  .channel = _chan,						\
	  .extend_name = _name,						\
	  .info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	  .scan_index = -1,						\
	}

static const struct iio_chan_spec ad9361_axi_tx_channels[] = {
	AD9361_AXI_TX_BUF_CHAN(0),
	AD9361_AXI_TX_BUF_CHAN(1),
	AD9361_AXI_TX_BUF_CHAN(2),
	AD9361_AXI_TX_BUF_CHAN(3),
	AD9361_AXI_TX_DDS_CHAN(0, "TX1_I_F1"),
	AD9361_AXI_TX_DDS_CHAN(1, "TX1_I_F2"),
	AD9361_AXI_TX_DDS_CHAN(2, "TX1_Q_F1"),
	AD9361_AXI_TX_DDS_CHAN(3, "TX1_Q_F2"),
	AD9361_AXI_TX_DDS_CHAN(4, "TX2_I_F1"),
	AD9361_AXI_TX_DDS_CHAN(5, "TX2_I_F2"),
	AD9361_AXI_TX_DDS_CHAN(6, "TX2_Q_F1"),
	AD9361_AXI_TX_DDS_CHAN(7, "TX2_Q_F2"),
};

static_assert(ARRAY_SIZE(ad9361_axi_tx_channels) == AD9361_AXI_TX_NUM_CHAN);

/* the AD9364 DDS core: TX1 only, as cf_axi_dds's AD9364 chip info */
static const struct iio_chan_spec ad9364_axi_tx_channels[] = {
	AD9361_AXI_TX_BUF_CHAN(0),
	AD9361_AXI_TX_BUF_CHAN(1),
	AD9361_AXI_TX_DDS_CHAN(0, "TX1_I_F1"),
	AD9361_AXI_TX_DDS_CHAN(1, "TX1_I_F2"),
	AD9361_AXI_TX_DDS_CHAN(2, "TX1_Q_F1"),
	AD9361_AXI_TX_DDS_CHAN(3, "TX1_Q_F2"),
};

static const struct ad9361_axi_tx_chans ad9361_axi_tx_chans = {
	.channels = ad9361_axi_tx_channels,
	.num_chan = ARRAY_SIZE(ad9361_axi_tx_channels),
	.num_buf = AD9361_AXI_TX_NUM_BUF,
	.scan_masks = ad9361_axi_tx_scan_masks,
};

/* cf_axi_dds gave the AD9364 core no scan-mask list either */
static const struct ad9361_axi_tx_chans ad9364_axi_tx_chans = {
	.channels = ad9364_axi_tx_channels,
	.num_chan = ARRAY_SIZE(ad9364_axi_tx_channels),
	.num_buf = 2,
};

/* the DAC clock follows the transceiver's TX sample clock */
static int ad9361_axi_tx_rate_change(struct notifier_block *nb,
				     unsigned long flags, void *data)
{
	struct ad9361_axi_tx *tx = container_of(nb, struct ad9361_axi_tx, clk_nb);
	struct clk_notifier_data *cnd = data;

	if (flags == POST_RATE_CHANGE)
		iio_backend_set_sampling_freq(tx->back, 0,
					      from_ccf_scaled(cnd->new_rate,
							      &tx->clkscale));

	return NOTIFY_OK;
}

static void ad9361_axi_tx_clk_notifier_unreg(void *data)
{
	struct ad9361_axi_tx *tx = data;

	clk_notifier_unregister(tx->clk, &tx->clk_nb);
}

static void ad9361_axi_tx_clk_disable(void *clk)
{
	clk_disable_unprepare(clk);
}

static void ad9361_axi_tx_detach_action(void *rx)
{
	ad9361_axi_tx_detach(rx);
}

static int ad9361_axi_tx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ad9361_axi_rx **pdata = dev_get_platdata(dev);
	struct ad9361_axi_tx *tx;
	struct iio_dev *indio_dev;
	struct ad9361_rf_phy *phy;
	unsigned int i;
	u64 dac_clk;
	int ret;

	if (!pdata || !*pdata)
		return -EINVAL;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*tx));
	if (!indio_dev)
		return -ENOMEM;

	tx = iio_priv(indio_dev);
	tx->rx = *pdata;
	tx->np = ad9361_axi_tx_node(tx->rx);
	phy = ad9361_axi_tx_phy(tx->rx);
	tx->chans = of_device_is_compatible(tx->np, AD9364_AXI_DDS_COMPATIBLE) ?
		    &ad9364_axi_tx_chans : &ad9361_axi_tx_chans;

	/* -EPROBE_DEFER until the DDS core's backend has bound */
	tx->back = __devm_iio_backend_get_from_fwnode_lookup(dev,
							     of_fwnode_handle(tx->np));
	if (IS_ERR(tx->back))
		return dev_err_probe(dev, PTR_ERR(tx->back),
				     "AXI AD9361 DDS core %pOF not bound yet\n",
				     tx->np);

	ret = devm_mutex_init(dev, &tx->lock);
	if (ret)
		return ret;

	tx->clk = devm_get_clk_from_child(dev, tx->np, "sampl_clk");
	if (IS_ERR(tx->clk))
		return dev_err_probe(dev, PTR_ERR(tx->clk),
				     "%pOF: no sampl_clk\n", tx->np);

	of_clk_get_scale(tx->np, "sampl_clk", &tx->clkscale);

	ret = clk_prepare_enable(tx->clk);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, ad9361_axi_tx_clk_disable, tx->clk);
	if (ret)
		return ret;

	dac_clk = ad9361_axi_tx_dac_clk(tx);
	if (!dac_clk)
		return dev_err_probe(dev, -EPROBE_DEFER, "DAC clock is 0\n");

	/* the reset release cf_axi_dds did at probe */
	ret = devm_iio_backend_enable(dev, tx->back);
	if (ret)
		return ret;

	for (i = 0; i < tx->chans->num_chan; i++) {
		tx->channels[i] = tx->chans->channels[i];

		ret = iio_backend_extend_chan_spec(tx->back, &tx->channels[i]);
		if (ret)
			return ret;
	}

	/* the first rate after the reset programs the power-up tones */
	ret = iio_backend_set_sampling_freq(tx->back, 0, dac_clk);
	if (ret)
		return ret;

	ret = iio_backend_oversampling_ratio_set(tx->back, 0, 1);
	if (!ret)
		tx->interpolation = 1;
	else if (ret != -EOPNOTSUPP)
		return ret;

	/* the DAC framing and the TX side of the first tune */
	ret = ad9361_axi_tx_attach(tx->rx, tx->back);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, ad9361_axi_tx_detach_action, tx->rx);
	if (ret)
		return ret;

	/* from here on the DAC clock follows the transceiver's rate changes */
	tx->clk_nb.notifier_call = ad9361_axi_tx_rate_change;
	ret = clk_notifier_register(tx->clk, &tx->clk_nb);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, ad9361_axi_tx_clk_notifier_unreg, tx);
	if (ret)
		return ret;

	/* the tune ran the clock chain through other rates and back */
	ret = iio_backend_set_sampling_freq(tx->back, 0,
					    ad9361_axi_tx_dac_clk(tx));
	if (ret)
		return ret;

	indio_dev->name = tx->np->name;
	indio_dev->info = tx->interpolation ? &ad9361_axi_tx_int_info :
					      &ad9361_axi_tx_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = tx->channels;
	indio_dev->num_channels = tx->chans->num_chan;

	/* the TX DMA buffer, on the DDS core's "tx" DMA channel, as cf_axi_dds had */
	if (of_property_present(tx->np, "dmas")) {
		indio_dev->setup_ops = &ad9361_axi_tx_buffer_ops;

		ret = devm_iio_backend_request_buffer(dev, tx->back, indio_dev);
		if (ret == -ENODEV) {
			/* an MCS slave core: no buffer, as before */
			indio_dev->setup_ops = NULL;
		} else if (ret) {
			return ret;
		} else {
			indio_dev->available_scan_masks = tx->chans->scan_masks;
		}
	}

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return ret;

	iio_backend_debugfs_add(tx->back, indio_dev);

	dev_info(&phy->spi->dev, "TX data path %s on %pOF\n", indio_dev->name,
		 tx->np);

	return 0;
}

struct platform_driver ad9361_axi_tx_driver = {
	.driver = {
		.name = "ad9361-axi-tx",
	},
	.probe = ad9361_axi_tx_probe,
};
