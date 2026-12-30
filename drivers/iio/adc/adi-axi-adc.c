// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices Generic AXI ADC IP core
 * Link: https://wiki.analog.com/resources/fpga/docs/axi_adc_ip
 *
 * Copyright 2012-2020 Analog Devices Inc.
 */

#include <linux/adi-axi-common.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include <linux/iio/backend.h>
#include <linux/iio/buffer-dmaengine.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>

#include "ad7606_bus_iface.h"
#include "adi-axi-ad9361.h"
/*
 * Register definitions:
 *   https://wiki.analog.com/resources/fpga/docs/axi_adc_ip#register_map
 */

/* ADC controls */

#define ADI_AXI_REG_RSTN			0x0040
#define   ADI_AXI_REG_RSTN_CE_N			BIT(2)
#define   ADI_AXI_REG_RSTN_MMCM_RSTN		BIT(1)
#define   ADI_AXI_REG_RSTN_RSTN			BIT(0)

#define ADI_AXI_ADC_REG_CONFIG			0x000c
#define   ADI_AXI_ADC_REG_CONFIG_CMOS_OR_LVDS_N	BIT(7)

#define ADI_AXI_ADC_REG_CTRL			0x0044
#define    ADI_AXI_ADC_CTRL_NUM_LANES_MSK	GENMASK(12, 8)
#define    ADI_AXI_ADC_CTRL_SYNC_MSK		BIT(3)
#define    ADI_AXI_ADC_CTRL_DDR_EDGESEL_MASK	BIT(1)

#define ADI_AXI_ADC_REG_CNTRL_3			0x004c
/* Bit 8 is common to all AXI ADC cores; bits 7-0 are per-HDL-project. */
#define    ADI_AXI_ADC_CNTRL_3_CRC_EN_MASK	BIT(8)

#define   AXI_AD485X_CNTRL_3_OS_EN_MSK		BIT(2)
#define   AXI_AD485X_CNTRL_3_PACKET_FORMAT_MSK	GENMASK(1, 0)
#define   AXI_AD485X_PACKET_FORMAT_20BIT	0x0
#define   AXI_AD485X_PACKET_FORMAT_24BIT	0x1
#define   AXI_AD485X_PACKET_FORMAT_32BIT	0x2
#define   AXI_AD408X_CNTRL_3_FILTER_EN_MSK	BIT(0)
#define   AXI_AD408X_CNTRL_3_PACKET_FORMAT_MSK	GENMASK(3, 2)
#define   AXI_AD408X_PACKET_FORMAT_20BIT	0x0
#define   AXI_AD408X_PACKET_FORMAT_16BIT	0x1
#define   AXI_AD408X_PACKET_FORMAT_14BIT	0x2

#define ADI_AXI_ADC_REG_SYNC_STATUS		0x0068
#define   ADI_AXI_ADC_SYNC_STATUS_ADC_SYNC_MSK	BIT(0)

#define ADI_AXI_ADC_REG_DRP_STATUS		0x0074
#define   ADI_AXI_ADC_DRP_LOCKED		BIT(17)

/* ADC Channel controls */

#define ADI_AXI_REG_CHAN_CTRL(c)		(0x0400 + (c) * 0x40)
#define   ADI_AXI_REG_CHAN_CTRL_LB_OWR		BIT(11)
#define   ADI_AXI_REG_CHAN_CTRL_PN_SEL_OWR	BIT(10)
#define   ADI_AXI_REG_CHAN_CTRL_IQCOR_EN	BIT(9)
#define   ADI_AXI_REG_CHAN_CTRL_DCFILT_EN	BIT(8)
#define   ADI_AXI_REG_CHAN_CTRL_FMT_MASK	GENMASK(6, 4)
#define   ADI_AXI_REG_CHAN_CTRL_FMT_SIGNEXT	BIT(6)
#define   ADI_AXI_REG_CHAN_CTRL_FMT_TYPE	BIT(5)
#define   ADI_AXI_REG_CHAN_CTRL_FMT_EN		BIT(4)
#define   ADI_AXI_REG_CHAN_CTRL_PN_TYPE_OWR	BIT(1)
#define   ADI_AXI_REG_CHAN_CTRL_ENABLE		BIT(0)

#define ADI_AXI_ADC_REG_CHAN_STATUS(c)		(0x0404 + (c) * 0x40)
#define   ADI_AXI_ADC_CHAN_STAT_PN_MASK		GENMASK(2, 1)
/* out of sync */
#define   ADI_AXI_ADC_CHAN_STAT_PN_OOS		BIT(1)
/* spurious out of sync */
#define   ADI_AXI_ADC_CHAN_STAT_PN_ERR		BIT(2)

#define ADI_AXI_ADC_REG_CHAN_CTRL_3(c)		(0x0418 + (c) * 0x40)
#define   ADI_AXI_ADC_CHAN_PN_SEL_MASK		GENMASK(19, 16)

#define ADI_AXI_ADC_REG_CHAN_USR_CTRL_2(c)	(0x0424 + (c) * 0x40)
#define   ADI_AXI_ADC_CHAN_USR_CTRL_2_DEC_RATE_N_MASK		GENMASK(15, 0)

/* IO Delays */
#define ADI_AXI_ADC_REG_DELAY(l)		(0x0800 + (l) * 0x4)
#define   AXI_ADC_DELAY_CTRL_MASK		GENMASK(4, 0)

#define ADI_AXI_REG_CONFIG_WR			0x0080
#define ADI_AXI_REG_CONFIG_RD			0x0084
#define ADI_AXI_REG_CONFIG_CTRL			0x008c
#define   ADI_AXI_REG_CONFIG_CTRL_READ		0x03
#define   ADI_AXI_REG_CONFIG_CTRL_WRITE		0x01

#define ADI_AXI_ADC_MAX_IO_NUM_LANES		15

#define ADI_AXI_REG_CHAN_CTRL_DEFAULTS		\
	(ADI_AXI_REG_CHAN_CTRL_FMT_SIGNEXT |	\
	 ADI_AXI_REG_CHAN_CTRL_FMT_EN |		\
	 ADI_AXI_REG_CHAN_CTRL_ENABLE)

#define ADI_AXI_REG_READ_BIT			0x8000
#define ADI_AXI_REG_ADDRESS_MASK		0xff00
#define ADI_AXI_REG_VALUE_MASK			0x00ff

struct adi_axi_adc_state;

struct axi_adc_info {
	unsigned int version;
	const struct iio_backend_info *backend_info;
	bool has_child_nodes;
	/* cores the old cf_axi_adc bound without a bus clock in the DT */
	bool clk_optional;
	/* per-core probe step, run before the backend is registered */
	int (*setup)(struct adi_axi_adc_state *st);
	const void *pdata;
	unsigned int pdata_sz;
};

struct adi_axi_adc_state {
	const struct axi_adc_info *info;
	struct regmap *regmap;
	struct device *dev;
	/* lock to protect multiple accesses to the device registers */
	struct mutex lock;
	/* AXI AD9361: the decimation stage behind GP_CONTROL bit 0 */
	struct gpio_desc *dec_gpio;
	bool dec_avail;
	/* AXI AD9361: the core has the external-sync arm/disarm controls */
	bool ext_sync;
};

static int axi_adc_enable(struct iio_backend *back)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int __val;
	int ret;

	guard(mutex)(&st->lock);
	ret = regmap_set_bits(st->regmap, ADI_AXI_REG_RSTN,
			      ADI_AXI_REG_RSTN_MMCM_RSTN);
	if (ret)
		return ret;

	/*
	 * Make sure the DRP (Dynamic Reconfiguration Port) is locked. Not all
	 * designs really use it but if they don't we still get the lock bit
	 * set. So let's do it all the time so the code is generic.
	 */
	ret = regmap_read_poll_timeout(st->regmap, ADI_AXI_ADC_REG_DRP_STATUS,
				       __val, __val & ADI_AXI_ADC_DRP_LOCKED,
				       100, 1000);
	if (ret)
		return ret;

	return regmap_set_bits(st->regmap, ADI_AXI_REG_RSTN,
			       ADI_AXI_REG_RSTN_RSTN | ADI_AXI_REG_RSTN_MMCM_RSTN);
}

static void axi_adc_disable(struct iio_backend *back)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	guard(mutex)(&st->lock);
	regmap_write(st->regmap, ADI_AXI_REG_RSTN, 0);
}

static int axi_adc_data_format_set(struct iio_backend *back, unsigned int chan,
				   const struct iio_backend_data_fmt *data)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	u32 val;

	if (!data->enable)
		return regmap_clear_bits(st->regmap,
					 ADI_AXI_REG_CHAN_CTRL(chan),
					 ADI_AXI_REG_CHAN_CTRL_FMT_EN);

	val = FIELD_PREP(ADI_AXI_REG_CHAN_CTRL_FMT_EN, true);
	if (data->sign_extend)
		val |= FIELD_PREP(ADI_AXI_REG_CHAN_CTRL_FMT_SIGNEXT, true);
	if (data->type == IIO_BACKEND_OFFSET_BINARY)
		val |= FIELD_PREP(ADI_AXI_REG_CHAN_CTRL_FMT_TYPE, true);

	return regmap_update_bits(st->regmap, ADI_AXI_REG_CHAN_CTRL(chan),
				  ADI_AXI_REG_CHAN_CTRL_FMT_MASK, val);
}

static int axi_adc_data_sample_trigger(struct iio_backend *back,
				       enum iio_backend_sample_trigger trigger)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	switch (trigger) {
	case IIO_BACKEND_SAMPLE_TRIGGER_EDGE_RISING:
		return regmap_clear_bits(st->regmap, ADI_AXI_ADC_REG_CTRL,
					 ADI_AXI_ADC_CTRL_DDR_EDGESEL_MASK);
	case IIO_BACKEND_SAMPLE_TRIGGER_EDGE_FALLING:
		return regmap_set_bits(st->regmap, ADI_AXI_ADC_REG_CTRL,
				       ADI_AXI_ADC_CTRL_DDR_EDGESEL_MASK);
	default:
		return -EINVAL;
	}
}

static int axi_adc_iodelays_set(struct iio_backend *back, unsigned int lane,
				unsigned int tap)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	int ret;
	u32 val;

	if (tap > FIELD_MAX(AXI_ADC_DELAY_CTRL_MASK))
		return -EINVAL;
	if (lane > ADI_AXI_ADC_MAX_IO_NUM_LANES)
		return -EINVAL;

	guard(mutex)(&st->lock);
	ret = regmap_write(st->regmap, ADI_AXI_ADC_REG_DELAY(lane), tap);
	if (ret)
		return ret;
	/*
	 * If readback is ~0, that means there are issues with the
	 * delay_clk.
	 */
	ret = regmap_read(st->regmap, ADI_AXI_ADC_REG_DELAY(lane), &val);
	if (ret)
		return ret;
	if (val == U32_MAX)
		return -EIO;

	return 0;
}

static int axi_adc_test_pattern_set(struct iio_backend *back,
				    unsigned int chan,
				    enum iio_backend_test_pattern pattern)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	switch (pattern) {
	case IIO_BACKEND_NO_TEST_PATTERN:
		/* nothing to do */
		return 0;
	case IIO_BACKEND_ADI_PRBS_9A:
		return regmap_update_bits(st->regmap, ADI_AXI_ADC_REG_CHAN_CTRL_3(chan),
					  ADI_AXI_ADC_CHAN_PN_SEL_MASK,
					  FIELD_PREP(ADI_AXI_ADC_CHAN_PN_SEL_MASK, 0));
	case IIO_BACKEND_ADI_PRBS_23A:
		return regmap_update_bits(st->regmap, ADI_AXI_ADC_REG_CHAN_CTRL_3(chan),
					  ADI_AXI_ADC_CHAN_PN_SEL_MASK,
					  FIELD_PREP(ADI_AXI_ADC_CHAN_PN_SEL_MASK, 1));
	default:
		return -EINVAL;
	}
}

static int axi_adc_oversampling_ratio_set(struct iio_backend *back,
					  unsigned int chan,
					  unsigned int rate)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	return regmap_update_bits(st->regmap,
				  ADI_AXI_ADC_REG_CHAN_USR_CTRL_2(chan),
				  ADI_AXI_ADC_CHAN_USR_CTRL_2_DEC_RATE_N_MASK,
				  FIELD_PREP(ADI_AXI_ADC_CHAN_USR_CTRL_2_DEC_RATE_N_MASK,
					     rate));
}

static int axi_adc_read_chan_status(struct adi_axi_adc_state *st, unsigned int chan,
				    unsigned int *status)
{
	int ret;

	guard(mutex)(&st->lock);
	/* reset test bits by setting them */
	ret = regmap_write(st->regmap, ADI_AXI_ADC_REG_CHAN_STATUS(chan),
			   ADI_AXI_ADC_CHAN_STAT_PN_MASK);
	if (ret)
		return ret;

	/* let's give enough time to validate or erroring the incoming pattern */
	fsleep(1000);

	return regmap_read(st->regmap, ADI_AXI_ADC_REG_CHAN_STATUS(chan),
			   status);
}

static int axi_adc_chan_status(struct iio_backend *back, unsigned int chan,
			       bool *error)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	u32 val;
	int ret;

	ret = axi_adc_read_chan_status(st, chan, &val);
	if (ret)
		return ret;

	if (ADI_AXI_ADC_CHAN_STAT_PN_MASK & val)
		*error = true;
	else
		*error = false;

	return 0;
}

static int axi_adc_debugfs_print_chan_status(struct iio_backend *back,
					     unsigned int chan, char *buf,
					     size_t len)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	u32 val;
	int ret;

	ret = axi_adc_read_chan_status(st, chan, &val);
	if (ret)
		return ret;

	/*
	 * PN_ERR is cleared in case out of sync is set. Hence, no point in
	 * checking both bits.
	 */
	if (val & ADI_AXI_ADC_CHAN_STAT_PN_OOS)
		return scnprintf(buf, len, "CH%u: Out of Sync.\n", chan);
	if (val & ADI_AXI_ADC_CHAN_STAT_PN_ERR)
		return scnprintf(buf, len, "CH%u: Spurious Out of Sync.\n", chan);

	return scnprintf(buf, len, "CH%u: OK.\n", chan);
}

static int axi_adc_chan_enable(struct iio_backend *back, unsigned int chan)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	return regmap_set_bits(st->regmap, ADI_AXI_REG_CHAN_CTRL(chan),
			       ADI_AXI_REG_CHAN_CTRL_ENABLE);
}

static int axi_adc_chan_disable(struct iio_backend *back, unsigned int chan)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	return regmap_clear_bits(st->regmap, ADI_AXI_REG_CHAN_CTRL(chan),
				 ADI_AXI_REG_CHAN_CTRL_ENABLE);
}

static int axi_adc_interface_type_get(struct iio_backend *back,
				      enum iio_backend_interface_type *type)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int val;
	int ret;

	ret = regmap_read(st->regmap, ADI_AXI_ADC_REG_CONFIG, &val);
	if (ret)
		return ret;

	if (val & ADI_AXI_ADC_REG_CONFIG_CMOS_OR_LVDS_N)
		*type = IIO_BACKEND_INTERFACE_SERIAL_CMOS;
	else
		*type = IIO_BACKEND_INTERFACE_SERIAL_LVDS;

	return 0;
}

static int axi_adc_ad485x_data_size_set(struct iio_backend *back,
					unsigned int size)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int val;

	switch (size) {
	/*
	 * There are two different variants of the AXI AXI_AD485X IP block, a
	 * 16-bit and a 20-bit variant.
	 * The 0x0 value (AXI_AD485X_PACKET_FORMAT_20BIT) is corresponding also
	 * to the 16-bit variant of the IP block.
	 */
	case 16:
	case 20:
		val = AXI_AD485X_PACKET_FORMAT_20BIT;
		break;
	case 24:
		val = AXI_AD485X_PACKET_FORMAT_24BIT;
		break;
	/*
	 * The 0x2 (AXI_AD485X_PACKET_FORMAT_32BIT) corresponds only to the
	 * 20-bit variant of the IP block. Setting this value properly is
	 * ensured by the upper layers of the drivers calling the axi-adc
	 * functions.
	 * Also, for 16-bit IP block, the 0x2 (AXI_AD485X_PACKET_FORMAT_32BIT)
	 * value is handled as maximum size available which is 24-bit for this
	 * configuration.
	 */
	case 32:
		val = AXI_AD485X_PACKET_FORMAT_32BIT;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(st->regmap, ADI_AXI_ADC_REG_CNTRL_3,
				  AXI_AD485X_CNTRL_3_PACKET_FORMAT_MSK,
				  FIELD_PREP(AXI_AD485X_CNTRL_3_PACKET_FORMAT_MSK, val));
}

static int axi_adc_ad485x_oversampling_ratio_set(struct iio_backend *back,
						 unsigned int chan,
						 unsigned int ratio)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	/* The current state of the function enables or disables the
	 * oversampling in REG_CNTRL_3 register. A ratio equal to 1 implies no
	 * oversampling, while a value greater than 1 implies oversampling being
	 * enabled.
	 */
	switch (ratio) {
	case 0:
		return -EINVAL;
	case 1:
		return regmap_clear_bits(st->regmap, ADI_AXI_ADC_REG_CNTRL_3,
					 AXI_AD485X_CNTRL_3_OS_EN_MSK);
	default:
		return regmap_set_bits(st->regmap, ADI_AXI_ADC_REG_CNTRL_3,
				       AXI_AD485X_CNTRL_3_OS_EN_MSK);
	}
}

static int axi_adc_ad408x_filter_type_set(struct iio_backend *back,
					  enum iio_backend_filter_type type)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	if (type)
		return regmap_set_bits(st->regmap, ADI_AXI_ADC_REG_CNTRL_3,
				       AXI_AD408X_CNTRL_3_FILTER_EN_MSK);

	return regmap_clear_bits(st->regmap, ADI_AXI_ADC_REG_CNTRL_3,
				 AXI_AD408X_CNTRL_3_FILTER_EN_MSK);
}

static int axi_adc_ad408x_data_size_set(struct iio_backend *back,
					unsigned int size)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int val;

	switch (size) {
	case 20:
		val = AXI_AD408X_PACKET_FORMAT_20BIT;
		break;
	case 16:
		val = AXI_AD408X_PACKET_FORMAT_16BIT;
		break;
	case 14:
		val = AXI_AD408X_PACKET_FORMAT_14BIT;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(st->regmap, ADI_AXI_ADC_REG_CNTRL_3,
				  AXI_AD408X_CNTRL_3_PACKET_FORMAT_MSK,
				  FIELD_PREP(AXI_AD408X_CNTRL_3_PACKET_FORMAT_MSK, val));
}

static int axi_adc_ad408x_interface_data_align(struct iio_backend *back,
					       u32 timeout_us)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	u32 val;
	int ret;

	ret = regmap_set_bits(st->regmap, ADI_AXI_ADC_REG_CTRL,
			      ADI_AXI_ADC_CTRL_SYNC_MSK);
	if (ret)
		return ret;

	return regmap_read_poll_timeout(st->regmap, ADI_AXI_ADC_REG_SYNC_STATUS,
					val,
					FIELD_GET(ADI_AXI_ADC_SYNC_STATUS_ADC_SYNC_MSK, val),
					1, timeout_us);
}

static int axi_adc_num_lanes_set(struct iio_backend *back,
				 unsigned int num_lanes)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	if (!num_lanes)
		return -EINVAL;

	return regmap_update_bits(st->regmap, ADI_AXI_ADC_REG_CTRL,
				  ADI_AXI_ADC_CTRL_NUM_LANES_MSK,
				  FIELD_PREP(ADI_AXI_ADC_CTRL_NUM_LANES_MSK, num_lanes));
}

static struct iio_buffer *axi_adc_request_buffer(struct iio_backend *back,
						 struct iio_dev *indio_dev)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	const char *dma_name;

	if (device_property_read_string(st->dev, "dma-names", &dma_name))
		dma_name = "rx";

	return iio_dmaengine_buffer_setup(st->dev, indio_dev, dma_name);
}

static int axi_adc_raw_write(struct iio_backend *back, u32 val)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	regmap_write(st->regmap, ADI_AXI_REG_CONFIG_WR, val);
	regmap_write(st->regmap, ADI_AXI_REG_CONFIG_CTRL,
		     ADI_AXI_REG_CONFIG_CTRL_WRITE);
	fsleep(100);
	regmap_write(st->regmap, ADI_AXI_REG_CONFIG_CTRL, 0x00);
	fsleep(100);

	return 0;
}

static int axi_adc_raw_read(struct iio_backend *back, u32 *val)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	regmap_write(st->regmap, ADI_AXI_REG_CONFIG_CTRL,
		     ADI_AXI_REG_CONFIG_CTRL_READ);
	fsleep(100);
	regmap_read(st->regmap, ADI_AXI_REG_CONFIG_RD, val);
	regmap_write(st->regmap, ADI_AXI_REG_CONFIG_CTRL, 0x00);
	fsleep(100);

	return 0;
}

static int ad7606_bus_reg_read(struct iio_backend *back, u32 reg, u32 *val)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	u32 addr, reg_val;

	guard(mutex)(&st->lock);

	/*
	 * The address is written on the highest weight byte, and the MSB set
	 * at 1 indicates a read operation.
	 */
	addr = FIELD_PREP(ADI_AXI_REG_ADDRESS_MASK, reg) | ADI_AXI_REG_READ_BIT;
	axi_adc_raw_write(back, addr);
	axi_adc_raw_read(back, &reg_val);

	*val = FIELD_GET(ADI_AXI_REG_VALUE_MASK, reg_val);

	/* Write 0x0 on the bus to get back to ADC mode */
	axi_adc_raw_write(back, 0);

	return 0;
}

static int ad7606_bus_reg_write(struct iio_backend *back, u32 reg, u32 val)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	u32 buf;

	guard(mutex)(&st->lock);

	/* Write any register to switch to register mode */
	axi_adc_raw_write(back, 0xaf00);

	buf = FIELD_PREP(ADI_AXI_REG_ADDRESS_MASK, reg) |
	      FIELD_PREP(ADI_AXI_REG_VALUE_MASK, val);
	axi_adc_raw_write(back, buf);

	/* Write 0x0 on the bus to get back to ADC mode */
	axi_adc_raw_write(back, 0);

	return 0;
}

static void axi_adc_free_buffer(struct iio_backend *back,
				struct iio_buffer *buffer)
{
	iio_dmaengine_buffer_teardown(buffer);
}

static int axi_adc_reg_access(struct iio_backend *back, unsigned int reg,
			      unsigned int writeval, unsigned int *readval)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	if (readval)
		return regmap_read(st->regmap, reg, readval);

	return regmap_write(st->regmap, reg, writeval);
}

static int axi_adc_crc_enable(struct iio_backend *back)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	return regmap_set_bits(st->regmap, ADI_AXI_ADC_REG_CNTRL_3,
			       ADI_AXI_ADC_CNTRL_3_CRC_EN_MASK);
}

static int axi_adc_crc_disable(struct iio_backend *back)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	return regmap_clear_bits(st->regmap, ADI_AXI_ADC_REG_CNTRL_3,
				 ADI_AXI_ADC_CNTRL_3_CRC_EN_MASK);
}

/*
 * AXI AD9361 ("adi,axi-ad9361-6.00.a"): the RX half of the ADI AD9361/AD9364
 * interface core, https://wiki.analog.com/resources/fpga/docs/axi_ad9361.
 * Over the generic AXI ADC registers it carries, per channel, an IQ-correction
 * and DC-offset stage; ADC-wide, a 1PPS sample counter, the external-sync
 * controls, the R1 (single channel pair) framing bit and an interface status
 * bit; and, on images built with a decimation stage, its decimate-by-8 select
 * on GP_CONTROL[0]. The TX half (ADI_AXI_AD9361_TX_OFFSET) is not ours.
 */
#define AXI_AD9361_CONFIG_PPS_RX_EN		BIT(8)
#define AXI_AD9361_CONFIG_EXT_SYNC		BIT(12)
#define AXI_AD9361_CTRL_R1_MODE			BIT(2)
#define AXI_AD9361_REG_CTRL_2			0x0048
#define   AXI_AD9361_CTRL_2_EXT_SYNC_ARM	BIT(1)
#define   AXI_AD9361_CTRL_2_EXT_SYNC_DISARM	BIT(2)
#define   AXI_AD9361_CTRL_2_MANUAL_SYNC_REQ	BIT(8)
#define AXI_AD9361_REG_CLK_FREQ			0x0054
#define AXI_AD9361_REG_CLK_RATIO		0x0058
#define AXI_AD9361_REG_STATUS			0x005c
#define   AXI_AD9361_STATUS_OK			BIT(0)
#define AXI_AD9361_REG_GP_CONTROL		0x00bc
#define   AXI_AD9361_GP_CONTROL_DEC8		BIT(0)
#define AXI_AD9361_REG_CLOCKS_PER_PPS		0x00c0
#define AXI_AD9361_REG_CLOCKS_PER_PPS_STATUS	0x00c4
#define   AXI_AD9361_CLOCKS_PER_PPS_INVAL	BIT(0)
#define AXI_AD9361_REG_CHAN_CTRL_1(c)		(0x0410 + (c) * 0x40)
#define   AXI_AD9361_DCFILT_OFFSET_MSK		GENMASK(31, 16)
#define AXI_AD9361_REG_CHAN_CTRL_2(c)		(0x0414 + (c) * 0x40)
#define   AXI_AD9361_IQCOR_COEFF_1_MSK		GENMASK(31, 16)
#define   AXI_AD9361_IQCOR_COEFF_2_MSK		GENMASK(15, 0)
#define AXI_AD9361_PN_SEL_CUSTOM		9
/* IQ-correction coefficients are 1.1.14 (sign, integer, fraction) */
#define AXI_AD9361_COEFF_ONE			0x4000
#define AXI_AD9361_COEFF_SIGN			0x8000

static const char * const axi_ad9361_sync_ctrls[] = {
	"arm", "disarm", "trigger_manual",
};

static int axi_ad9361_enable(struct iio_backend *back)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int val;
	int ret;

	guard(mutex)(&st->lock);
	ret = regmap_read(st->regmap, ADI_AXI_REG_RSTN, &val);
	if (ret)
		return ret;

	/* bring the MMCM out of reset first, unless only the datapath was held */
	if (!(val & ADI_AXI_REG_RSTN_MMCM_RSTN)) {
		ret = regmap_write(st->regmap, ADI_AXI_REG_RSTN,
				   ADI_AXI_REG_RSTN_MMCM_RSTN);
		if (ret)
			return ret;
		fsleep(10000);
	}

	return regmap_write(st->regmap, ADI_AXI_REG_RSTN,
			    ADI_AXI_REG_RSTN_RSTN | ADI_AXI_REG_RSTN_MMCM_RSTN);
}

/*
 * Hold the datapath in reset and keep the MMCM running, so a disable followed
 * by an enable is the datapath re-sync the AD9361 digital-interface tune ends
 * with.
 */
static void axi_ad9361_disable(struct iio_backend *back)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	guard(mutex)(&st->lock);
	regmap_write(st->regmap, ADI_AXI_REG_RSTN, ADI_AXI_REG_RSTN_MMCM_RSTN);
}

static int axi_ad9361_test_pattern_set(struct iio_backend *back,
				       unsigned int chan,
				       enum iio_backend_test_pattern pattern)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int sel;

	switch (pattern) {
	case IIO_BACKEND_NO_TEST_PATTERN:
		return 0;
	case IIO_BACKEND_ADI_PRBS_9A:
		sel = 0;
		break;
	case IIO_BACKEND_ADI_PRBS_23A:
		sel = 1;
		break;
	case IIO_BACKEND_ADI_PN_CUSTOM:
		sel = AXI_AD9361_PN_SEL_CUSTOM;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(st->regmap, ADI_AXI_ADC_REG_CHAN_CTRL_3(chan),
				  ADI_AXI_ADC_CHAN_PN_SEL_MASK,
				  FIELD_PREP(ADI_AXI_ADC_CHAN_PN_SEL_MASK, sel));
}

/*
 * Unlike the generic op this one does not wait. It reports what the channel's
 * status latched since the previous call -- any status bit, or the ADC-wide
 * interface status low -- and re-arms the PN latches. A caller arms every
 * channel with one call each, dwells, and reads with a second call: one dwell
 * per sweep point for all channels, as the AD9361 tune has always done.
 */
static int axi_ad9361_chan_status(struct iio_backend *back, unsigned int chan,
				  bool *error)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int stat, val;
	int ret;

	guard(mutex)(&st->lock);
	ret = regmap_read(st->regmap, AXI_AD9361_REG_STATUS, &stat);
	if (ret)
		return ret;

	ret = regmap_read(st->regmap, ADI_AXI_ADC_REG_CHAN_STATUS(chan), &val);
	if (ret)
		return ret;

	ret = regmap_write(st->regmap, ADI_AXI_ADC_REG_CHAN_STATUS(chan),
			   ADI_AXI_ADC_CHAN_STAT_PN_MASK);
	if (ret)
		return ret;

	*error = !(stat & AXI_AD9361_STATUS_OK) || val;

	return 0;
}

/* the decimation stage: a ratio of 1 or 8, ADC-wide (@chan is ignored) */
static int axi_ad9361_decimation_set(struct iio_backend *back,
				     unsigned int chan, unsigned int ratio)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	if (!st->dec_avail)
		return -EOPNOTSUPP;
	if (ratio != 1 && ratio != 8)
		return -EINVAL;

	guard(mutex)(&st->lock);
	if (st->dec_gpio) {
		gpiod_set_value_cansleep(st->dec_gpio, ratio == 8);
		return 0;
	}

	return regmap_assign_bits(st->regmap, AXI_AD9361_REG_GP_CONTROL,
				  AXI_AD9361_GP_CONTROL_DEC8, ratio == 8);
}

static int axi_ad9361_r1_mode_set(struct iio_backend *back, bool enable)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);

	return regmap_assign_bits(st->regmap, ADI_AXI_ADC_REG_CTRL,
				  AXI_AD9361_CTRL_R1_MODE, enable);
}

/* the interface clock as the core measures it, for a front-end with no clock */
static int axi_ad9361_read_raw(struct iio_backend *back,
			       struct iio_chan_spec const *chan, int *val,
			       int *val2, long mask)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int freq, ratio;
	u64 rate;
	int ret;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EOPNOTSUPP;

	ret = regmap_read(st->regmap, AXI_AD9361_REG_CLK_FREQ, &freq);
	if (ret)
		return ret;

	ret = regmap_read(st->regmap, AXI_AD9361_REG_CLK_RATIO, &ratio);
	if (ret)
		return ret;

	/* CLK_FREQ is in units of 100 MHz / 2^16 */
	rate = ((u64)freq * 100000000ULL * ratio) >> 16;
	*val = lower_32_bits(rate);
	*val2 = upper_32_bits(rate);

	return IIO_VAL_INT_64;
}

/*
 * @phase selects which of the channel's two coefficients: the I channel's
 * scale and the Q channel's phase sit in COEFF_1, the other two in COEFF_2.
 */
static int axi_ad9361_coeff_get(struct adi_axi_adc_state *st,
				const struct iio_chan_spec *chan,
				unsigned int phase, char *buf)
{
	unsigned int c = chan->channel, tmp;
	int vals[2], sign, ret;
	u64 llval;

	ret = regmap_read(st->regmap, AXI_AD9361_REG_CHAN_CTRL_2(c), &tmp);
	if (ret)
		return ret;

	if (!((phase + c) % 2))
		tmp = FIELD_GET(AXI_AD9361_IQCOR_COEFF_1_MSK, tmp);
	else
		tmp = FIELD_GET(AXI_AD9361_IQCOR_COEFF_2_MSK, tmp);

	sign = (tmp & AXI_AD9361_COEFF_SIGN) ? -1 : 1;
	vals[0] = (tmp & AXI_AD9361_COEFF_ONE) ? sign : 0;
	tmp &= ~(AXI_AD9361_COEFF_SIGN | AXI_AD9361_COEFF_ONE);
	llval = tmp * 1000000ULL + (AXI_AD9361_COEFF_ONE / 2);
	do_div(llval, AXI_AD9361_COEFF_ONE);
	vals[1] = vals[0] ? (int)llval : (int)llval * sign;

	return iio_format_value(buf, IIO_VAL_INT_PLUS_MICRO, 2, vals);
}

static int axi_ad9361_coeff_set(struct adi_axi_adc_state *st,
				const struct iio_chan_spec *chan,
				unsigned int phase, const char *buf, size_t len)
{
	unsigned int c = chan->channel, fract;
	int val, val2, ret;
	u64 llval;

	ret = iio_str_to_fixpoint(buf, 100000, &val, &val2);
	if (ret)
		return ret;

	switch (val) {
	case 1:
		fract = AXI_AD9361_COEFF_ONE;
		break;
	case -1:
		fract = AXI_AD9361_COEFF_SIGN | AXI_AD9361_COEFF_ONE;
		break;
	case 0:
		fract = 0;
		if (val2 < 0) {
			fract = AXI_AD9361_COEFF_SIGN;
			val2 *= -1;
		}
		break;
	default:
		return -EINVAL;
	}

	llval = (u64)val2 * AXI_AD9361_COEFF_ONE + (1000000UL / 2);
	do_div(llval, 1000000UL);
	fract |= llval;

	guard(mutex)(&st->lock);
	if (!((phase + c) % 2))
		ret = regmap_update_bits(st->regmap, AXI_AD9361_REG_CHAN_CTRL_2(c),
					 AXI_AD9361_IQCOR_COEFF_1_MSK,
					 FIELD_PREP(AXI_AD9361_IQCOR_COEFF_1_MSK, fract));
	else
		ret = regmap_update_bits(st->regmap, AXI_AD9361_REG_CHAN_CTRL_2(c),
					 AXI_AD9361_IQCOR_COEFF_2_MSK,
					 FIELD_PREP(AXI_AD9361_IQCOR_COEFF_2_MSK, fract));

	return ret ? ret : len;
}

static int axi_ad9361_samples_pps_get(struct adi_axi_adc_state *st, char *buf)
{
	unsigned int config, val, mode;
	int ret;

	ret = regmap_read(st->regmap, ADI_AXI_ADC_REG_CONFIG, &config);
	if (ret)
		return ret;

	if (!(config & AXI_AD9361_CONFIG_PPS_RX_EN))
		return -ENODEV;

	ret = regmap_read(st->regmap, AXI_AD9361_REG_CLOCKS_PER_PPS_STATUS, &val);
	if (ret)
		return ret;

	if (val & AXI_AD9361_CLOCKS_PER_PPS_INVAL)
		return -ETIMEDOUT;

	ret = regmap_read(st->regmap, ADI_AXI_ADC_REG_CTRL, &mode);
	if (ret)
		return ret;

	ret = regmap_read(st->regmap, AXI_AD9361_REG_CLOCKS_PER_PPS, &val);
	if (ret)
		return ret;

	/* the counter runs on DATA_CLK: correct for 2R2T and for LVDS */
	if (!(mode & AXI_AD9361_CTRL_R1_MODE))
		val /= 2;
	if (!(config & ADI_AXI_ADC_REG_CONFIG_CMOS_OR_LVDS_N))
		val /= 2;

	return sysfs_emit(buf, "%u\n", val);
}

static int axi_ad9361_ext_info_get(struct iio_backend *back, uintptr_t private,
				   const struct iio_chan_spec *chan, char *buf)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int val;
	int ret;

	switch (private) {
	case ADI_AXI_AD9361_CALIBSCALE:
		return axi_ad9361_coeff_get(st, chan, 0, buf);
	case ADI_AXI_AD9361_CALIBPHASE:
		return axi_ad9361_coeff_get(st, chan, 1, buf);
	case ADI_AXI_AD9361_CALIBBIAS:
		ret = regmap_read(st->regmap,
				  AXI_AD9361_REG_CHAN_CTRL_1(chan->channel), &val);
		if (ret)
			return ret;
		return sysfs_emit(buf, "%d\n",
				  (short)FIELD_GET(AXI_AD9361_DCFILT_OFFSET_MSK, val));
	case ADI_AXI_AD9361_SAMPLES_PPS:
		return axi_ad9361_samples_pps_get(st, buf);
	case ADI_AXI_AD9361_SYNC_START:
		ret = regmap_read(st->regmap, ADI_AXI_ADC_REG_SYNC_STATUS, &val);
		if (ret)
			return ret;
		return sysfs_emit(buf, "%s\n",
				  axi_ad9361_sync_ctrls[(val & ADI_AXI_ADC_SYNC_STATUS_ADC_SYNC_MSK) ? 0 : 1]);
	case ADI_AXI_AD9361_SYNC_START_AVAIL:
		return sysfs_emit(buf, "%s\n", st->ext_sync ?
				  "arm disarm trigger_manual" : "arm");
	default:
		return -EOPNOTSUPP;
	}
}

static int axi_ad9361_sync_start_set(struct adi_axi_adc_state *st,
				     const char *buf, size_t len)
{
	static const unsigned int ext_sync_ctrl[] = {
		AXI_AD9361_CTRL_2_EXT_SYNC_ARM,
		AXI_AD9361_CTRL_2_EXT_SYNC_DISARM,
		AXI_AD9361_CTRL_2_MANUAL_SYNC_REQ,
	};
	int ret, sel;

	sel = sysfs_match_string(axi_ad9361_sync_ctrls, buf);
	if (sel < 0)
		return sel;

	guard(mutex)(&st->lock);
	if (st->ext_sync)
		ret = regmap_write(st->regmap, AXI_AD9361_REG_CTRL_2,
				   ext_sync_ctrl[sel]);
	else if (sel == 0)
		ret = regmap_set_bits(st->regmap, ADI_AXI_ADC_REG_CTRL,
				      ADI_AXI_ADC_CTRL_SYNC_MSK);
	else
		ret = 0;

	return ret ? ret : len;
}

static int axi_ad9361_ext_info_set(struct iio_backend *back, uintptr_t private,
				   const struct iio_chan_spec *chan,
				   const char *buf, size_t len)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	int val, val2, ret;

	switch (private) {
	case ADI_AXI_AD9361_CALIBSCALE:
		return axi_ad9361_coeff_set(st, chan, 0, buf, len);
	case ADI_AXI_AD9361_CALIBPHASE:
		return axi_ad9361_coeff_set(st, chan, 1, buf, len);
	case ADI_AXI_AD9361_CALIBBIAS: {
		ret = iio_str_to_fixpoint(buf, 100000, &val, &val2);
		if (ret)
			return ret;
		guard(mutex)(&st->lock);
		ret = regmap_update_bits(st->regmap,
					 AXI_AD9361_REG_CHAN_CTRL_1(chan->channel),
					 AXI_AD9361_DCFILT_OFFSET_MSK,
					 FIELD_PREP(AXI_AD9361_DCFILT_OFFSET_MSK,
						    (u16)(short)val));
		return ret ? ret : len;
	}
	case ADI_AXI_AD9361_SYNC_START:
		return axi_ad9361_sync_start_set(st, buf, len);
	default:
		return -EOPNOTSUPP;
	}
}

static const struct iio_chan_spec_ext_info axi_ad9361_ext_info[] = {
	IIO_BACKEND_EX_INFO("calibscale", IIO_SEPARATE, ADI_AXI_AD9361_CALIBSCALE),
	IIO_BACKEND_EX_INFO("calibbias", IIO_SEPARATE, ADI_AXI_AD9361_CALIBBIAS),
	IIO_BACKEND_EX_INFO("calibphase", IIO_SEPARATE, ADI_AXI_AD9361_CALIBPHASE),
	{ }
};

/*
 * Adds the channel's correction controls and starts them where the AD9361
 * driver always has: unity I/Q coefficients, zero DC offset, the DC filter
 * off and the IQ-correction stage on. The front-end's data_format_set and
 * chan_enable then complete CHAN_CTRL.
 */
static int axi_ad9361_extend_chan_spec(struct iio_backend *back,
				       struct iio_chan_spec *chan)
{
	struct adi_axi_adc_state *st = iio_backend_get_priv(back);
	unsigned int c = chan->channel;
	int ret;

	if (chan->type != IIO_VOLTAGE || chan->output)
		return -EINVAL;

	guard(mutex)(&st->lock);
	ret = regmap_write(st->regmap, AXI_AD9361_REG_CHAN_CTRL_1(c), 0);
	if (ret)
		return ret;

	ret = regmap_write(st->regmap, AXI_AD9361_REG_CHAN_CTRL_2(c),
			   (c & 1) ?
			   FIELD_PREP(AXI_AD9361_IQCOR_COEFF_2_MSK, AXI_AD9361_COEFF_ONE) :
			   FIELD_PREP(AXI_AD9361_IQCOR_COEFF_1_MSK, AXI_AD9361_COEFF_ONE));
	if (ret)
		return ret;

	ret = regmap_write(st->regmap, ADI_AXI_REG_CHAN_CTRL(c),
			   ADI_AXI_REG_CHAN_CTRL_IQCOR_EN);
	if (ret)
		return ret;

	chan->ext_info = axi_ad9361_ext_info;

	return 0;
}

static int axi_ad9361_setup(struct adi_axi_adc_state *st)
{
	unsigned int config;
	int ret;

	ret = regmap_read(st->regmap, ADI_AXI_ADC_REG_CONFIG, &config);
	if (ret)
		return ret;

	st->ext_sync = !!(config & AXI_AD9361_CONFIG_EXT_SYNC);
	st->dec_avail = device_property_read_bool(st->dev,
						  "adi,axi-decimation-core-available");
	if (!st->dec_avail)
		return 0;

	st->dec_gpio = devm_gpiod_get_optional(st->dev, "decimation",
					       GPIOD_OUT_LOW);
	if (IS_ERR(st->dec_gpio))
		return dev_err_probe(st->dev, PTR_ERR(st->dec_gpio),
				     "decimation gpio error\n");

	return 0;
}

static const struct regmap_config axi_adc_regmap_config = {
	.val_bits = 32,
	.reg_bits = 32,
	.reg_stride = 4,
};

static void axi_adc_child_remove(void *data)
{
	platform_device_unregister(data);
}

static int axi_adc_create_platform_device(struct adi_axi_adc_state *st,
					  struct fwnode_handle *child)
{
	struct platform_device_info pi = {
	    .parent = st->dev,
	    .name = fwnode_get_name(child),
	    .id = PLATFORM_DEVID_AUTO,
	    .fwnode = child,
	    .data = st->info->pdata,
	    .size_data = st->info->pdata_sz,
	};
	struct platform_device *pdev;

	pdev = platform_device_register_full(&pi);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);

	return devm_add_action_or_reset(st->dev, axi_adc_child_remove, pdev);
}

static const struct iio_backend_ops adi_axi_adc_ops = {
	.enable = axi_adc_enable,
	.disable = axi_adc_disable,
	.data_format_set = axi_adc_data_format_set,
	.chan_enable = axi_adc_chan_enable,
	.chan_disable = axi_adc_chan_disable,
	.request_buffer = axi_adc_request_buffer,
	.free_buffer = axi_adc_free_buffer,
	.data_sample_trigger = axi_adc_data_sample_trigger,
	.iodelay_set = axi_adc_iodelays_set,
	.test_pattern_set = axi_adc_test_pattern_set,
	.chan_status = axi_adc_chan_status,
	.interface_type_get = axi_adc_interface_type_get,
	.oversampling_ratio_set = axi_adc_oversampling_ratio_set,
	.num_lanes_set = axi_adc_num_lanes_set,
	.debugfs_reg_access = iio_backend_debugfs_ptr(axi_adc_reg_access),
	.debugfs_print_chan_status = iio_backend_debugfs_ptr(axi_adc_debugfs_print_chan_status),
	.crc_enable = axi_adc_crc_enable,
	.crc_disable = axi_adc_crc_disable,
};

static const struct iio_backend_info adi_axi_adc_generic = {
	.name = "axi-adc",
	.ops = &adi_axi_adc_ops,
	.caps = IIO_BACKEND_CAP_CALIBRATION | IIO_BACKEND_CAP_BUFFER |
		IIO_BACKEND_CAP_ENABLE,
};

static const struct iio_backend_ops adi_ad485x_ops = {
	.enable = axi_adc_enable,
	.disable = axi_adc_disable,
	.data_format_set = axi_adc_data_format_set,
	.chan_enable = axi_adc_chan_enable,
	.chan_disable = axi_adc_chan_disable,
	.request_buffer = axi_adc_request_buffer,
	.free_buffer = axi_adc_free_buffer,
	.data_sample_trigger = axi_adc_data_sample_trigger,
	.iodelay_set = axi_adc_iodelays_set,
	.chan_status = axi_adc_chan_status,
	.interface_type_get = axi_adc_interface_type_get,
	.data_size_set = axi_adc_ad485x_data_size_set,
	.oversampling_ratio_set = axi_adc_ad485x_oversampling_ratio_set,
	.debugfs_reg_access = iio_backend_debugfs_ptr(axi_adc_reg_access),
	.debugfs_print_chan_status =
		iio_backend_debugfs_ptr(axi_adc_debugfs_print_chan_status),
};

static const struct iio_backend_info axi_ad485x = {
	.name = "axi-ad485x",
	.ops = &adi_ad485x_ops,
	.caps = IIO_BACKEND_CAP_CALIBRATION | IIO_BACKEND_CAP_BUFFER |
		IIO_BACKEND_CAP_ENABLE,
};

static const struct iio_backend_ops adi_ad408x_ops = {
	.enable = axi_adc_enable,
	.disable = axi_adc_disable,
	.chan_enable = axi_adc_chan_enable,
	.chan_disable = axi_adc_chan_disable,
	.request_buffer = axi_adc_request_buffer,
	.free_buffer = axi_adc_free_buffer,
	.data_sample_trigger = axi_adc_data_sample_trigger,
	.filter_type_set = axi_adc_ad408x_filter_type_set,
	.data_size_set = axi_adc_ad408x_data_size_set,
	.interface_data_align = axi_adc_ad408x_interface_data_align,
	.num_lanes_set = axi_adc_num_lanes_set,
	.debugfs_reg_access = iio_backend_debugfs_ptr(axi_adc_reg_access),
	.debugfs_print_chan_status = iio_backend_debugfs_ptr(axi_adc_debugfs_print_chan_status),
};

static const struct iio_backend_info axi_ad408x = {
	.name = "axi-ad408x",
	.ops = &adi_ad408x_ops,
	.caps = IIO_BACKEND_CAP_BUFFER | IIO_BACKEND_CAP_ENABLE,
};

static const struct iio_backend_ops adi_axi_ad9361_ops = {
	.enable = axi_ad9361_enable,
	.disable = axi_ad9361_disable,
	.data_format_set = axi_adc_data_format_set,
	.chan_enable = axi_adc_chan_enable,
	.chan_disable = axi_adc_chan_disable,
	.request_buffer = axi_adc_request_buffer,
	.free_buffer = axi_adc_free_buffer,
	.iodelay_set = axi_adc_iodelays_set,
	.test_pattern_set = axi_ad9361_test_pattern_set,
	.chan_status = axi_ad9361_chan_status,
	.interface_type_get = axi_adc_interface_type_get,
	.oversampling_ratio_set = axi_ad9361_decimation_set,
	.read_raw = axi_ad9361_read_raw,
	.extend_chan_spec = axi_ad9361_extend_chan_spec,
	.ext_info_get = axi_ad9361_ext_info_get,
	.ext_info_set = axi_ad9361_ext_info_set,
	.r1_mode_set = axi_ad9361_r1_mode_set,
	.debugfs_reg_access = iio_backend_debugfs_ptr(axi_adc_reg_access),
	.debugfs_print_chan_status = iio_backend_debugfs_ptr(axi_adc_debugfs_print_chan_status),
};

static const struct iio_backend_info axi_ad9361 = {
	.name = "axi-ad9361",
	.ops = &adi_axi_ad9361_ops,
	.caps = IIO_BACKEND_CAP_CALIBRATION | IIO_BACKEND_CAP_BUFFER |
		IIO_BACKEND_CAP_ENABLE,
};

static int adi_axi_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct adi_axi_adc_state *st;
	void __iomem *base;
	unsigned int ver;
	struct clk *clk;
	int ret;

	st = devm_kzalloc_obj(dev, *st);
	if (!st)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &st->lock);
	if (ret)
		return ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	st->dev = dev;
	st->regmap = devm_regmap_init_mmio(dev, base, &axi_adc_regmap_config);
	if (IS_ERR(st->regmap))
		return dev_err_probe(dev, PTR_ERR(st->regmap),
				     "failed to init register map\n");

	st->info = device_get_match_data(dev);
	if (!st->info)
		return -ENODEV;

	if (st->info->clk_optional)
		clk = devm_clk_get_optional_enabled(dev, NULL);
	else
		clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get clock\n");

	/*
	 * Force disable the core. Up to the frontend to enable us. And we can
	 * still read/write registers...
	 */
	ret = regmap_write(st->regmap, ADI_AXI_REG_RSTN, 0);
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

	if (st->info->setup) {
		ret = st->info->setup(st);
		if (ret)
			return ret;
	}

	ret = devm_iio_backend_register(dev, st->info->backend_info, st);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register iio backend\n");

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

		ret = axi_adc_create_platform_device(st, child);
		if (ret)
			return dev_err_probe(dev, -EINVAL,
					     "cannot create device.");
	}

	dev_info(dev, "AXI ADC IP core (%d.%.2d.%c) probed\n",
		 ADI_AXI_PCORE_VER_MAJOR(ver),
		 ADI_AXI_PCORE_VER_MINOR(ver),
		 ADI_AXI_PCORE_VER_PATCH(ver));

	return 0;
}

static const struct axi_adc_info adc_generic = {
	.version = ADI_AXI_PCORE_VER(10, 0, 'a'),
	.backend_info = &adi_axi_adc_generic,
};

static const struct axi_adc_info adi_axi_ad485x = {
	.version = ADI_AXI_PCORE_VER(10, 0, 'a'),
	.backend_info = &axi_ad485x,
};

static const struct ad7606_platform_data ad7606_pdata = {
	.bus_reg_read = ad7606_bus_reg_read,
	.bus_reg_write = ad7606_bus_reg_write,
};

static const struct axi_adc_info adc_ad7606 = {
	.version = ADI_AXI_PCORE_VER(10, 0, 'a'),
	.backend_info = &adi_axi_adc_generic,
	.pdata = &ad7606_pdata,
	.pdata_sz = sizeof(ad7606_pdata),
	.has_child_nodes = true,
};

static const struct axi_adc_info adi_axi_ad408x = {
	.version = ADI_AXI_PCORE_VER(10, 0, 'a'),
	.backend_info = &axi_ad408x,
};

static const struct axi_adc_info adi_axi_ad9361 = {
	.version = ADI_AXI_PCORE_VER(10, 0, 'a'),
	.backend_info = &axi_ad9361,
	.clk_optional = true,
	.setup = axi_ad9361_setup,
};

/* Match table for of_platform binding */
static const struct of_device_id adi_axi_adc_of_match[] = {
	{ .compatible = "adi,axi-adc-10.0.a", .data = &adc_generic },
	{ .compatible = "adi,axi-ad408x", .data = &adi_axi_ad408x },
	{ .compatible = "adi,axi-ad9361-6.00.a", .data = &adi_axi_ad9361 },
	{ .compatible = "adi,axi-ad485x", .data = &adi_axi_ad485x },
	{ .compatible = "adi,axi-ad7606x", .data = &adc_ad7606 },
	{ }
};
MODULE_DEVICE_TABLE(of, adi_axi_adc_of_match);

static struct platform_driver adi_axi_adc_driver = {
	.driver = {
		.name = KBUILD_MODNAME,
		.of_match_table = adi_axi_adc_of_match,
	},
	.probe = adi_axi_adc_probe,
};
module_platform_driver(adi_axi_adc_driver);

MODULE_AUTHOR("Michael Hennerich <michael.hennerich@analog.com>");
MODULE_DESCRIPTION("Analog Devices Generic AXI ADC IP core driver");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("IIO_DMAENGINE_BUFFER");
MODULE_IMPORT_NS("IIO_BACKEND");
