// SPDX-License-Identifier: GPL-2.0-only
/*
 * SAR ADC driver for Amlogic A9 SoCs
 *
 * One converter behind an eight input switch, followed by a decimation
 * filter and a FIFO. Input 7 is wired to internal test voltages, and the
 * driver measures ground and full scale there to calibrate the others. The
 * registers do not match those of meson_saradc.c.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/iio/iio.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define A9_SARADC_REG0			0x00
/* Undocumented. Set at reset, and no conversion ever ends without it. */
#define  REG0_KEEP_SET			BIT(22)
#define  REG0_SAMPLING_STOP		BIT(14)
#define  REG0_ADC_EN			BIT(9)
#define  REG0_SAMPLE_START		BIT(2)
#define  REG0_SAMPLING_ENABLE		BIT(0)
#define A9_SARADC_REG1			0x04
#define  REG1_LIST_LENGTH		GENMASK(26, 24)
#define  REG1_FIRST_CHANNEL		GENMASK(2, 0)
#define A9_SARADC_REG2			0x08
#define A9_SARADC_REG3			0x0c
#define A9_SARADC_REG4			0x10
#define  REG4_ANALOG_RUN		BIT(25)
#define A9_SARADC_REG6			0x18
#define  REG6_DIGITAL_RESET		BIT(8)
#define A9_SARADC_REG7			0x1c
#define A9_SARADC_REG8			0x20
#define A9_SARADC_REG9			0x24
#define A9_SARADC_REG10			0x28
#define A9_SARADC_REG11			0x2c
#define  REG11_TEST_INPUT		GENMASK(27, 25)
#define   TEST_INPUT_GND		0
#define   TEST_INPUT_FULL_SCALE		4
#define A9_SARADC_STATUS0		0x3c
#define  STATUS0_FIFO_COUNT		GENMASK(7, 3)
#define A9_SARADC_STATUS3		0x48
#define  STATUS3_SAMPLE			GENMASK(15, 0)

#define A9_SARADC_CLK_HZ		3000000
#define A9_SARADC_FIFO_DEPTH		16
#define A9_SARADC_TEST_CHANNEL		7
#define A9_SARADC_AVERAGE		4

/* Ground reads about -1000 and 1.8 V about 12200. */
#define A9_SARADC_MIN_SPAN		8192

struct a9_saradc {
	struct regmap *regmap;
	/* Held for a whole conversion, which uses the shared input switch. */
	struct mutex lock;
	int vref_mv;
	int gnd;
	int span;
};

/*
 * Values of the vendor device tree: delays between the steps of a sample,
 * filter setup for 16 bits, and for each channel its own input, single
 * ended, with half of the 1.8 V supply as the reference.
 */
static const struct reg_sequence a9_saradc_init_regs[] = {
	{ A9_SARADC_REG2, 0x00000000 },
	{ A9_SARADC_REG3, 0x10a02403 },
	{ A9_SARADC_REG4, 0x021e1080 },
	{ A9_SARADC_REG7, 0x00000c11 },
	{ A9_SARADC_REG8, 0x0280614d },
	{ A9_SARADC_REG9, 0x0000f0f0 },
	{ A9_SARADC_REG10, 0x70503010 },
	{ A9_SARADC_REG11, 0xf0d0b090 },
};

static int a9_saradc_drain(struct a9_saradc *adc)
{
	unsigned int i;
	int ret;
	u32 val;

	for (i = 0; i <= A9_SARADC_FIFO_DEPTH; i++) {
		ret = regmap_read(adc->regmap, A9_SARADC_STATUS0, &val);
		if (ret)
			return ret;
		if (!FIELD_GET(STATUS0_FIFO_COUNT, val))
			return 0;
		ret = regmap_read(adc->regmap, A9_SARADC_STATUS3, &val);
		if (ret)
			return ret;
	}

	return -EIO;
}

/*
 * The converter needs a reset after every power up. The order and the delays
 * are those of the vendor driver.
 */
static void a9_saradc_power_up(struct a9_saradc *adc)
{
	fsleep(50);
	regmap_set_bits(adc->regmap, A9_SARADC_REG0, REG0_ADC_EN);
	fsleep(100);
	regmap_clear_bits(adc->regmap, A9_SARADC_REG4, REG4_ANALOG_RUN);
	regmap_set_bits(adc->regmap, A9_SARADC_REG6, REG6_DIGITAL_RESET);
	fsleep(10);
	regmap_set_bits(adc->regmap, A9_SARADC_REG4, REG4_ANALOG_RUN);
	regmap_clear_bits(adc->regmap, A9_SARADC_REG6, REG6_DIGITAL_RESET);
	fsleep(20);
}

static int a9_saradc_sample(struct a9_saradc *adc, unsigned int channel, int *raw)
{
	int ret;
	u32 val;

	ret = regmap_write(adc->regmap, A9_SARADC_REG1,
			   FIELD_PREP(REG1_LIST_LENGTH, 0) |
			   FIELD_PREP(REG1_FIRST_CHANNEL, channel));
	if (ret)
		return ret;

	ret = a9_saradc_drain(adc);
	if (ret)
		return ret;

	a9_saradc_power_up(adc);
	regmap_write_bits(adc->regmap, A9_SARADC_REG0, REG0_SAMPLE_START,
			  REG0_SAMPLE_START);

	ret = regmap_read_poll_timeout(adc->regmap, A9_SARADC_STATUS0, val,
				       FIELD_GET(STATUS0_FIFO_COUNT, val),
				       20, 100 * USEC_PER_MSEC);
	if (!ret)
		ret = regmap_read(adc->regmap, A9_SARADC_STATUS3, &val);

	regmap_clear_bits(adc->regmap, A9_SARADC_REG0, REG0_ADC_EN);
	if (ret)
		return ret;

	/* Two's complement: a grounded input can read slightly below zero. */
	*raw = (s16)FIELD_GET(STATUS3_SAMPLE, val);

	return 0;
}

static int a9_saradc_average(struct a9_saradc *adc, unsigned int channel, int *raw)
{
	int i, ret, val, sum = 0;

	for (i = 0; i < A9_SARADC_AVERAGE; i++) {
		ret = a9_saradc_sample(adc, channel, &val);
		if (ret)
			return ret;
		sum += val;
	}

	*raw = DIV_ROUND_CLOSEST(sum, A9_SARADC_AVERAGE);

	return 0;
}

static int a9_saradc_test_input(struct a9_saradc *adc, unsigned int input, int *raw)
{
	int ret;

	ret = regmap_update_bits(adc->regmap, A9_SARADC_REG11, REG11_TEST_INPUT,
				 FIELD_PREP(REG11_TEST_INPUT, input));
	if (ret)
		return ret;

	fsleep(10);

	return a9_saradc_average(adc, A9_SARADC_TEST_CHANNEL, raw);
}

static int a9_saradc_calibrate(struct device *dev, struct a9_saradc *adc)
{
	int full, ret;

	ret = a9_saradc_test_input(adc, TEST_INPUT_GND, &adc->gnd);
	if (ret)
		return dev_err_probe(dev, ret, "failed to measure ground\n");

	ret = a9_saradc_test_input(adc, TEST_INPUT_FULL_SCALE, &full);
	if (ret)
		return dev_err_probe(dev, ret, "failed to measure full scale\n");

	adc->span = full - adc->gnd;
	dev_dbg(dev, "ground %d, full scale %d\n", adc->gnd, full);

	if (adc->span < A9_SARADC_MIN_SPAN)
		return dev_err_probe(dev, -EIO, "bad calibration: ground %d, full scale %d\n",
				     adc->gnd, full);

	return 0;
}

static int a9_saradc_read_raw(struct iio_dev *indio_dev,
			      const struct iio_chan_spec *chan,
			      int *val, int *val2, long mask)
{
	struct a9_saradc *adc = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW: {
		guard(mutex)(&adc->lock);

		ret = a9_saradc_sample(adc, chan->channel, val);
		return ret ?: IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_AVERAGE_RAW: {
		guard(mutex)(&adc->lock);

		ret = a9_saradc_average(adc, chan->channel, val);
		return ret ?: IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_OFFSET:
		*val = -adc->gnd;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = adc->vref_mv;
		*val2 = adc->span;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static const struct iio_info a9_saradc_info = {
	.read_raw = a9_saradc_read_raw,
};

#define A9_SARADC_CHANNEL(_chan) {					\
	.type = IIO_VOLTAGE,						\
	.indexed = 1,							\
	.channel = (_chan),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |			\
			      BIT(IIO_CHAN_INFO_AVERAGE_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_OFFSET) |		\
				    BIT(IIO_CHAN_INFO_SCALE),		\
}

static const struct iio_chan_spec a9_saradc_channels[] = {
	A9_SARADC_CHANNEL(0),
	A9_SARADC_CHANNEL(1),
	A9_SARADC_CHANNEL(2),
	A9_SARADC_CHANNEL(3),
	A9_SARADC_CHANNEL(4),
	A9_SARADC_CHANNEL(5),
	A9_SARADC_CHANNEL(6),
};

static const struct regmap_config a9_saradc_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x80,
};

static void a9_saradc_stop(void *data)
{
	struct a9_saradc *adc = data;

	regmap_set_bits(adc->regmap, A9_SARADC_REG0, REG0_SAMPLING_STOP);
	regmap_clear_bits(adc->regmap, A9_SARADC_REG0,
			  REG0_ADC_EN | REG0_SAMPLING_ENABLE);
}

static int a9_saradc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct a9_saradc *adc;
	void __iomem *base;
	struct clk *clk;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);

	ret = devm_mutex_init(dev, &adc->lock);
	if (ret)
		return ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	adc->regmap = devm_regmap_init_mmio(dev, base, &a9_saradc_regmap_config);
	if (IS_ERR(adc->regmap))
		return PTR_ERR(adc->regmap);

	ret = devm_regulator_get_enable_read_voltage(dev, "vref");
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get the reference voltage\n");
	adc->vref_mv = ret / 1000;

	clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get the core clock\n");

	clk = devm_clk_get(dev, "adc");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get the ADC clock\n");

	ret = clk_set_rate(clk, A9_SARADC_CLK_HZ);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set the ADC clock rate\n");

	clk = devm_clk_get_enabled(dev, "adc");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to enable the ADC clock\n");

	/* Also clears the interrupt enable, the driver polls instead. */
	ret = regmap_write(adc->regmap, A9_SARADC_REG0,
			   REG0_KEEP_SET | REG0_SAMPLING_STOP);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(adc->regmap, a9_saradc_init_regs,
				     ARRAY_SIZE(a9_saradc_init_regs));
	if (ret)
		return ret;

	ret = regmap_write(adc->regmap, A9_SARADC_REG0,
			   REG0_KEEP_SET | REG0_SAMPLING_ENABLE);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, a9_saradc_stop, adc);
	if (ret)
		return ret;

	ret = a9_saradc_calibrate(dev, adc);
	if (ret)
		return ret;

	indio_dev->name = "amlogic-a9-saradc";
	indio_dev->info = &a9_saradc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = a9_saradc_channels;
	indio_dev->num_channels = ARRAY_SIZE(a9_saradc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id a9_saradc_of_match[] = {
	{ .compatible = "amlogic,a9-saradc" },
	{ }
};
MODULE_DEVICE_TABLE(of, a9_saradc_of_match);

static struct platform_driver a9_saradc_driver = {
	.probe = a9_saradc_probe,
	.driver = {
		.name = "amlogic-a9-saradc",
		.of_match_table = a9_saradc_of_match,
	},
};
module_platform_driver(a9_saradc_driver);

MODULE_DESCRIPTION("Amlogic A9 SAR ADC driver");
MODULE_LICENSE("GPL");
