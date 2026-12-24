/*
 * AD9361 Agile RF Transceiver
 *
 * Copyright 2013-2017 Analog Devices Inc.
 *
 * Licensed under the GPL-2.
 *
 * The data paths of the AD9361 on the AXI AD9361 interface core, as an iio
 * backend front-end. The core's RX half is an "adi,axi-ad9361-6.00.a" backend
 * of adi-axi-adc.c; this file owns the RX IIO device userspace knows as
 * "cf-ad9361-lpc" (named after the core's DT node, as cf_axi_adc named it),
 * the digital-interface tune, and the RX DMA buffer it gets from the backend.
 *
 * The core's TX (DAC) half is an "adi,axi-ad9361-dds-6.00.a" (AD9364 design:
 * "adi,axi-ad9364-dds-6.00.a") backend of adi-axi-dac.c. Its DT node names the
 * transceiver's TX sample clock, so the
 * device link the firmware layer infers from it keeps the DAC backend from
 * binding before this driver has: the TX half cannot be waited for at probe.
 * It attaches later through a child device (ad9361_axi_tx.c), which owns the
 * TX IIO device ("cf-ad9361-dds-core-lpc") and hands the TX backend to the
 * interface setup and the tune here (R1 framing and rate, the DAC data
 * select, the TX delay taps).
 */

#include <linux/module.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/err.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include <linux/iio/backend.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>

#include <linux/clk.h>
#include <linux/clkdev.h>
#include <linux/clk-provider.h>

#include "ad9361.h"
#include "adi-axi-ad9361.h"

#define AD9361_AXI_MAX_CHAN		4
#define AD9361_AXI_NUM_LANES		7
#define AD9361_AXI_MAX_RATE		61440000UL
#define AD9361_AXI_CORE_COMPATIBLE	"adi,axi-ad9361-6.00.a"
#define AD9361_AXI_DDS_COMPATIBLE	"adi,axi-ad9361-dds-6.00.a"
#define AD9364_AXI_DDS_COMPATIBLE	"adi,axi-ad9364-dds-6.00.a"
#define AD9361_AXI_TX_DRV_NAME		"ad9361-axi-tx"

struct ad9361_axi_rx {
	struct ad9361_rf_phy	*phy;
	struct iio_backend	*back;
	struct device_node	*core_np;
	struct iio_dev		*indio_dev;
	/* the core's TX half: its DT node, and its backend once attached */
	struct device_node	*tx_np;
	struct iio_backend	*tx_back;
	struct clk		*clk;
	unsigned int		num_chan;
	/* protects decimation */
	struct mutex		lock;
	/* the decimation ratio in force; 0 when the image has no such stage */
	unsigned int		decimation;
	/* the channels enabled in the core, to restore after the TX tune */
	unsigned long		enabled;
	/* what the HDL loopback replaced, per DAC channel */
	enum iio_backend_data_source loopback_save[AD9361_AXI_MAX_CHAN];
	struct iio_chan_spec	channels[AD9361_AXI_MAX_CHAN];
};

static const unsigned int ad9361_axi_rx_decimation[] = { 1, 8 };

static void ad9361_set_intf_delay(struct ad9361_rf_phy *phy, bool tx,
				  unsigned int clock_delay,
				  unsigned int data_delay, bool clock_changed)
{
	if (clock_changed)
		ad9361_ensm_force_state(phy, ENSM_STATE_ALERT);
	ad9361_spi_write(phy->spi,
			REG_RX_CLOCK_DATA_DELAY + (tx ? 1 : 0),
			RX_DATA_DELAY(data_delay) |
			DATA_CLK_DELAY(clock_delay));
	if (clock_changed)
		ad9361_ensm_force_state(phy, ENSM_STATE_FDD);
}

/* datapath re-sync: hold the datapath in reset, MMCM running, and release */
static void ad9361_axi_rx_resync(struct ad9361_axi_rx *rx)
{
	iio_backend_disable(rx->back);
	if (iio_backend_enable(rx->back))
		dev_warn(&rx->phy->spi->dev, "AXI AD9361 core did not re-enable\n");
}

/*
 * 1 when any channel's PN monitor saw an error during a @delay ms dwell. The
 * backend's chan_status reports what latched since its previous call, so one
 * call per channel arms and a second reads.
 */
static int ad9361_check_pn(struct ad9361_axi_rx *rx, unsigned int delay)
{
	unsigned int chan;
	bool error;

	for (chan = 0; chan < rx->num_chan; chan++)
		if (iio_backend_chan_status(rx->back, chan, &error))
			return 1;

	mdelay(delay);

	for (chan = 0; chan < rx->num_chan; chan++)
		if (iio_backend_chan_status(rx->back, chan, &error) || error)
			return 1;

	return 0;
}

ssize_t ad9361_dig_interface_timing_analysis(struct ad9361_rf_phy *phy,
						   char *buf, unsigned buflen)
{
	struct ad9361_axi_rx *rx = phy->axi_rx;
	struct ad9361_dig_tune_data data;
	int i, j, len = 0;
	int ret;
	u8 field[16][16];
	u8 rxd;

	if (!rx)
		return -ENODEV;

	ret = ad9361_get_dig_tune_data(phy, &data);
	if (ret < 0)
		return ret;

	dev_dbg(&phy->spi->dev, "%s:\n", __func__);

	rxd = ad9361_spi_read(phy->spi, REG_RX_CLOCK_DATA_DELAY);

	/* Mute TX, we don't want to transmit the PRBS */
	ad9361_tx_mute(phy, 1);

	ad9361_ensm_mode_disable_pinctrl(phy);

	ad9361_bist_loopback(phy, 0);
	ad9361_bist_prbs(phy, BIST_INJ_RX);

	for (i = 0; i < 16; i++) {
		for (j = 0; j < 16; j++) {
			ad9361_set_intf_delay(phy, false, i, j, j == 0);
			field[j][i] = ad9361_check_pn(rx, 1);
		}
	}

	ad9361_ensm_force_state(phy, ENSM_STATE_ALERT);
	ad9361_spi_write(phy->spi, REG_RX_CLOCK_DATA_DELAY, rxd);
	ad9361_bist_loopback(phy, data.bist_loopback_mode);
	ad9361_write_bist_reg(phy, data.bist_config);

	ad9361_ensm_mode_restore_pinctrl(phy);
	ad9361_ensm_restore_state(phy, data.ensm_state);

	ad9361_tx_mute(phy, 0);

	len += snprintf(buf + len, buflen, "CLK: %lu Hz 'o' = PASS\n",
		       clk_get_rate(phy->clks[RX_SAMPL_CLK]));
	len += snprintf(buf + len, buflen, "DC");
	for (i = 0; i < 16; i++)
		len += snprintf(buf + len, buflen, "%x:", i);
	len += snprintf(buf + len, buflen, "\n");

	for (i = 0; i < 16; i++) {
		len += snprintf(buf + len, buflen, "%x:", i);
		for (j = 0; j < 16; j++) {
			len += snprintf(buf + len, buflen, "%c ",
					(field[i][j] ? '.' : 'o'));
		}
		len += snprintf(buf + len, buflen, "\n");
	}
	len += snprintf(buf + len, buflen, "\n");

	return len;
}
EXPORT_SYMBOL(ad9361_dig_interface_timing_analysis);

/*
 * The FPGA loopback (bist loopback mode 2): every DAC channel sends what the
 * ADC half receives; leaving it puts back the data source it replaced.
 */
int ad9361_hdl_loopback(struct ad9361_rf_phy *phy, bool enable)
{
	struct ad9361_axi_rx *rx = phy->axi_rx;
	enum iio_backend_data_source src;
	unsigned int chan;
	int ret;

	if (!rx || !rx->tx_back)
		return -ENODEV;

	for (chan = 0; chan < rx->num_chan; chan++) {
		ret = iio_backend_data_source_get(rx->tx_back, chan, &src);
		if (enable) {
			/* a select with no data source (the tune's PN) cannot be put back */
			if (ret)
				return ret;
			if (src == IIO_BACKEND_INTERNAL_LOOPBACK)
				continue;

			rx->loopback_save[chan] = src;
			src = IIO_BACKEND_INTERNAL_LOOPBACK;
		} else {
			if (ret || src != IIO_BACKEND_INTERNAL_LOOPBACK)
				continue;

			src = rx->loopback_save[chan];
		}

		ret = iio_backend_data_source_set(rx->tx_back, chan, src);
		if (ret)
			return ret;
	}

	return 0;
}
EXPORT_SYMBOL(ad9361_hdl_loopback);

static int ad9361_iodelay_set(struct ad9361_axi_rx *rx, unsigned int lane,
			      unsigned int val, bool tx)
{
	if (tx)
		return rx->tx_back ?
		       iio_backend_iodelay_set(rx->tx_back, lane, val) : -ENODEV;

	return iio_backend_iodelay_set(rx->back, lane, val);
}

static int ad9361_midscale_iodelay(struct ad9361_rf_phy *phy, bool tx)
{
	int i;

	for (i = 0; i < AD9361_AXI_NUM_LANES; i++)
		ad9361_iodelay_set(phy->axi_rx, i, 15, tx);

	return 0;
}

static int ad9361_dig_tune_iodelay(struct ad9361_rf_phy *phy, bool tx)
{
	struct ad9361_axi_rx *rx = phy->axi_rx;
	int i, j;
	u32 s0, c0;
	u8 field[32];

	for (i = 0; i < AD9361_AXI_NUM_LANES; i++) {
		for (j = 0; j < 32; j++) {
			ad9361_iodelay_set(rx, i, j, tx);
			mdelay(1);
			field[j] = ad9361_check_pn(rx, 10);
		}

		c0 = ad9361_find_opt(&field[0], 32, &s0);
		ad9361_iodelay_set(rx, i, s0 + c0 / 2, tx);

		dev_info(&phy->spi->dev,
			 "%s Lane %d, window cnt %d , start %d, IODELAY set to %d\n",
			 tx ? "TX" :"RX",  i , c0, s0, s0 + c0 / 2);

	}

	return 0;
}

static void ad9361_dig_tune_verbose_print(struct ad9361_rf_phy *phy,
					  u8 field[][16], bool tx,
					  int sel_clk, int sel_data)
{
	int i, j;
	char c;

	pr_info("SAMPL CLK: %lu tuning: %s\n",
	        clk_get_rate(phy->clks[RX_SAMPL_CLK]), tx ? "TX" : "RX");
	pr_info("  ");
	for (i = 0; i < 16; i++)
		pr_cont("%x:", i);
	pr_cont("\n");

	for (i = 0; i < 2; i++) {
		pr_info("%x:", i);
		for (j = 0; j < 16; j++) {
			if (field[i][j])
			    c = '#';
			else if ((i == 0 && j == sel_data) ||
				 (i == 1 && j == sel_clk))
			    c = 'O';
			else
			    c = 'o';
			pr_cont("%c ", c);
		}
		pr_cont("\n");
	}
}

static int ad9361_dig_tune_delay(struct ad9361_rf_phy *phy,
				 unsigned long max_freq,
				 enum dig_tune_flags flags, bool tx)
{
	static const unsigned int rates[3] = {25000000U, 40000000U, 61440000U};
	struct ad9361_axi_rx *rx = phy->axi_rx;
	unsigned int s0, s1, c0, c1;
	unsigned int i, j, r;
	bool half_data_rate;
	u8 field[2][16];

	if (ad9361_uses_lvds_mode(phy) || !ad9361_uses_rx2tx2(phy))
		half_data_rate = false;
	else
		half_data_rate = true;

	memset(field, 0, 32);
	for (r = 0; r < (max_freq ? ARRAY_SIZE(rates) : 1); r++) {
		if (max_freq)
			ad9361_set_trx_clock_chain_freq(phy,
				half_data_rate ? rates[r] / 2 : rates[r]);

		for (i = 0; i < 2; i++) {
			for (j = 0; j < 16; j++) {
				/*
				 * i == 0: clock delay = 0, data delay from 0 to 15
				 * i == 1: clock delay = 15, data delay from 15 to 0
				 */
				ad9361_set_intf_delay(phy, tx, i ? 15 : 0,
						      i ? 15 - j : j, j == 0);
				field[i][j] |= ad9361_check_pn(rx, 4);
			}
		}

		if ((flags & BE_MOREVERBOSE) && max_freq) {
			ad9361_dig_tune_verbose_print(phy, field, tx, -1, -1);
		}
	}

	c0 = ad9361_find_opt(&field[0][0], 16, &s0);
	c1 = ad9361_find_opt(&field[1][0], 16, &s1);

	if (!c0 && !c1) {
		ad9361_dig_tune_verbose_print(phy, field, tx, -1, -1);
		dev_err(&phy->spi->dev, "%s: Tuning %s FAILED!", __func__,
			tx ? "TX" : "RX");
		return -EIO;
	} else if (flags & BE_VERBOSE) {
		ad9361_dig_tune_verbose_print(phy, field, tx,
					      c1 > c0 ? (s1 + c1 / 2) : -1,
					      c1 > c0 ? -1 : (s0 + c0 / 2));
	}

	if (c1 > c0)
		ad9361_set_intf_delay(phy, tx, s1 + c1 / 2, 0, true);
	else
		ad9361_set_intf_delay(phy, tx, 0, s0 + c0 / 2, true);

	return 0;
}

static int ad9361_dig_tune_rx(struct ad9361_rf_phy *phy, unsigned long max_freq,
			      enum dig_tune_flags flags)
{
	int ret;

	ad9361_bist_loopback(phy, 0);
	ad9361_bist_prbs(phy, BIST_INJ_RX);

	ret = ad9361_dig_tune_delay(phy, max_freq, flags, false);
	if (flags & DO_IDELAY)
		ad9361_dig_tune_iodelay(phy, false);

	ad9361_axi_rx_resync(phy->axi_rx);

	return ret;
}

/*
 * The TX side: the DAC half sends its custom PN, the AD9361 loops it back in
 * BIST, and the ADC half's custom PN monitor checks it.
 */
static int ad9361_dig_tune_tx(struct ad9361_rf_phy *phy, unsigned long max_freq,
			      enum dig_tune_flags flags)
{
	static const struct iio_backend_data_fmt fmt = {
		.type = IIO_BACKEND_TWOS_COMPLEMENT,
		.sign_extend = true,
		.enable = true,
	};
	struct ad9361_axi_rx *rx = phy->axi_rx;
	unsigned int chan;
	int ret;

	ad9361_bist_prbs(phy, BIST_DISABLE);
	ad9361_bist_loopback(phy, 1);
	/* the DAC datapath out of reset, as the tune always made sure */
	if (iio_backend_enable(rx->tx_back))
		dev_warn(&phy->spi->dev, "AXI AD9361 DDS core did not enable\n");

	for (chan = 0; chan < rx->num_chan; chan++) {
		iio_backend_data_format_set(rx->back, chan, &fmt);
		iio_backend_chan_enable(rx->back, chan);
		iio_backend_test_pattern_set(rx->back, chan,
					     IIO_BACKEND_ADI_PN_CUSTOM);
		/* the DAC's custom PN, IQ correction off, synced */
		iio_backend_test_pattern_set(rx->tx_back, chan,
					     IIO_BACKEND_ADI_PN_CUSTOM);
	}

	ret = ad9361_dig_tune_delay(phy, max_freq, flags, true);
	if (flags & DO_ODELAY)
		ad9361_dig_tune_iodelay(phy, true);

	for (chan = 0; chan < rx->num_chan; chan++) {
		if (!test_bit(chan, &rx->enabled))
			iio_backend_chan_disable(rx->back, chan);
		iio_backend_test_pattern_set(rx->back, chan,
					     IIO_BACKEND_ADI_PRBS_9A);
		/* the DAC data select and IQ correction it replaced */
		iio_backend_test_pattern_set(rx->tx_back, chan,
					     IIO_BACKEND_NO_TEST_PATTERN);
	}

	return ret;
}

/*
 * The tune of either side or both: the RX side needs the RX data path, the TX
 * side also the TX half (which attaches later than the RX data path).
 */
static int __ad9361_dig_tune(struct ad9361_rf_phy *phy, unsigned long max_freq,
			     enum dig_tune_flags flags, bool do_rx, bool do_tx)
{
	struct ad9361_dig_tune_data data;
	bool restore = false;
	int ret = 0, ret_mute = -1;

	ret = ad9361_get_dig_tune_data(phy, &data);
	if (ret < 0)
		return ret;

	dev_dbg(&phy->spi->dev, "%s: freq %lu flags 0x%X\n", __func__,
		max_freq, flags);

	if ((data.skip_mode == SKIP_ALL) ||
	    (flags & RESTORE_DEFAULT)) {
		/* skip completely and use defaults */
		restore = true;
	} else {
		/* Mute TX, we don't want to transmit the PRBS */
		ret_mute = ad9361_tx_mute(phy, 1);

		ad9361_ensm_mode_disable_pinctrl(phy);

		if (do_rx && (flags & DO_IDELAY))
			ad9361_midscale_iodelay(phy, false);

		if (do_tx && (flags & DO_ODELAY))
			ad9361_midscale_iodelay(phy, true);

		ret = 0;
		if (do_rx)
			ret = ad9361_dig_tune_rx(phy, max_freq, flags);
		if (ret == 0 && do_tx && (data.skip_mode == TUNE_RX_TX))
			ret = ad9361_dig_tune_tx(phy, max_freq, flags);

		ad9361_bist_loopback(phy, data.bist_loopback_mode);
		ad9361_write_bist_reg(phy, data.bist_config);

		if (ret == -EIO)
			restore = true;
		if (!max_freq)
			ret = 0;
	}

	if (restore) {
		ad9361_ensm_force_state(phy, ENSM_STATE_ALERT);
		ad9361_write_clock_data_delays(phy);
	} else if (!(flags & SKIP_STORE_RESULT)) {
		ad9361_read_clock_data_delays(phy);
	}

	ad9361_ensm_mode_restore_pinctrl(phy);
	ad9361_ensm_restore_state(phy, data.ensm_state);

	if (do_rx)
		ad9361_axi_rx_resync(phy->axi_rx);

	if (ret_mute == 0)
		ad9361_tx_mute(phy, 0);

	return ret;
}

int ad9361_dig_tune(struct ad9361_rf_phy *phy, unsigned long max_freq,
		    enum dig_tune_flags flags)
{
	if (!phy->axi_rx)
		return -ENODEV;

	return __ad9361_dig_tune(phy, max_freq, flags, true,
				 !!phy->axi_rx->tx_back);
}
EXPORT_SYMBOL(ad9361_dig_tune);

/*
 * The DAC half's framing, which cf_axi_dds left to this driver: R1 (one
 * channel pair) on 1R1T, and the interface cycles per sample -- RATECNTRL 0
 * (CMOS 1R1T, or any half-rate 1R1T), 1 (CMOS 2R2T, half-rate 2R2T, LVDS
 * 1R1T) or 3 (LVDS 2R2T), plus one.
 */
static int ad9361_axi_tx_framing(struct ad9361_axi_rx *rx)
{
	struct ad9361_rf_phy *phy = rx->phy;
	bool rx2tx2 = ad9361_uses_rx2tx2(phy);
	unsigned int cycles = rx2tx2 ? 2 : 1;
	int ret;

	if (!ad9361_axi_half_dac_rate(phy) && ad9361_uses_lvds_mode(phy))
		cycles *= 2;

	ret = iio_backend_r1_mode_set(rx->tx_back, !rx2tx2);
	if (ret)
		return ret;

	return iio_backend_interface_rate_set(rx->tx_back, cycles);
}

/* the interface setup and first tune, as ad9361_post_setup() did */
static int ad9361_axi_rx_tune(struct ad9361_axi_rx *rx)
{
	struct ad9361_rf_phy *phy = rx->phy;
	bool rx2tx2 = ad9361_uses_rx2tx2(phy);
	unsigned int skipmode, flags;
	int ret;

	skipmode = ad9361_get_dig_interface_tune_skipmode(phy);
	if (ad9361_bb_clk_change_dig_tune_en(phy))
		ad9361_set_dig_interface_tune_skipmode(phy, SKIP_ALL);

	ret = iio_backend_r1_mode_set(rx->back, !rx2tx2);
	if (ret)
		goto out;

	/* at probe the TX half is not attached yet; it frames itself on attach */
	if (rx->tx_back) {
		ret = ad9361_axi_tx_framing(rx);
		if (ret)
			goto out;
	}

	flags = 0;

	ret = ad9361_dig_tune(phy, 61440000, flags);
	if (ret < 0)
		goto out;

	if (flags & (DO_IDELAY | DO_ODELAY)) {
		ret = ad9361_dig_tune(phy, 61440000, flags | BE_VERBOSE);
		if (ret < 0)
			goto out;
	}

	if (ad9361_bb_clk_change_dig_tune_en(phy))
		ad9361_set_dig_interface_tune_skipmode(phy, skipmode);

	ad9361_set_trx_clock_chain_default(phy);

	ad9361_ensm_force_state(phy, ENSM_STATE_ALERT);
	ad9361_ensm_restore_prev_state(phy);

	return 0;

out:
	if (ad9361_bb_clk_change_dig_tune_en(phy))
		ad9361_set_dig_interface_tune_skipmode(phy, skipmode);

	return ret;
}

/*
 * The TX side of the first tune, for a TX half that attaches after the RX
 * data path came up: what the probe-time tune would have done for TX, then
 * the default clock chain back, as after that tune.
 */
static int ad9361_axi_tx_tune(struct ad9361_axi_rx *rx)
{
	struct ad9361_rf_phy *phy = rx->phy;
	int ret;

	/* the probe-time tune was skipped too (SKIP_ALL) */
	if (ad9361_bb_clk_change_dig_tune_en(phy))
		return 0;

	ret = __ad9361_dig_tune(phy, 61440000, 0, false, true);
	if (ret < 0)
		return ret;

	ad9361_set_trx_clock_chain_default(phy);

	ad9361_ensm_force_state(phy, ENSM_STATE_ALERT);
	ad9361_ensm_restore_prev_state(phy);

	return 0;
}

/* the core's TX half, for ad9361_axi_tx.c */
struct device_node *ad9361_axi_tx_node(struct ad9361_axi_rx *rx)
{
	return rx->tx_np;
}
EXPORT_SYMBOL(ad9361_axi_tx_node);

struct ad9361_rf_phy *ad9361_axi_tx_phy(struct ad9361_axi_rx *rx)
{
	return rx->phy;
}
EXPORT_SYMBOL(ad9361_axi_tx_phy);

/*
 * The TX half's backend is bound: frame the DAC half and, with the RX data
 * path up, run the TX side of the first tune. A failed TX tune has already put
 * the default interface delays back; the TX half stays attached.
 */
int ad9361_axi_tx_attach(struct ad9361_axi_rx *rx, struct iio_backend *back)
{
	struct ad9361_rf_phy *phy = rx->phy;
	int ret;

	guard(mutex)(&phy->lock);

	rx->tx_back = back;

	ret = ad9361_axi_tx_framing(rx);
	if (ret) {
		rx->tx_back = NULL;
		return ret;
	}

	if (phy->axi_rx != rx)
		return 0;

	ret = ad9361_axi_tx_tune(rx);
	if (ret)
		dev_warn(&phy->spi->dev, "TX interface tune failed (%d), default delays kept\n",
			 ret);

	return 0;
}
EXPORT_SYMBOL(ad9361_axi_tx_attach);

void ad9361_axi_tx_detach(struct ad9361_axi_rx *rx)
{
	guard(mutex)(&rx->phy->lock);
	rx->tx_back = NULL;
}
EXPORT_SYMBOL(ad9361_axi_tx_detach);

static int ad9361_axi_rx_read_raw(struct iio_dev *indio_dev,
				  struct iio_chan_spec const *chan,
				  int *val, int *val2, long mask)
{
	struct ad9361_axi_rx *rx = iio_priv(indio_dev);
	u64 rate;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ: {
		rate = clk_get_rate(rx->clk);
		if (!rate) {
			/* no clock rate: what the core measures */
			ret = iio_backend_read_raw(rx->back, chan, val, val2, mask);
			if (ret < 0)
				return ret;
			rate = ((u64)*val2 << 32) | (u32)*val;
		}

		guard(mutex)(&rx->lock);
		if (rx->decimation)
			do_div(rate, rx->decimation);

		*val = lower_32_bits(rate);
		*val2 = upper_32_bits(rate);

		return IIO_VAL_INT_64;
	}
	default:
		return -EINVAL;
	}
}

static int ad9361_axi_rx_decimation_store(struct ad9361_axi_rx *rx,
					  unsigned long frequency)
{
	unsigned long parent, ratio;
	unsigned int i;
	int ret;

	if (!frequency)
		return -EINVAL;

	parent = clk_get_rate(rx->clk);
	ratio = DIV_ROUND_CLOSEST(parent, frequency);

	for (i = 0; i < ARRAY_SIZE(ad9361_axi_rx_decimation); i++) {
		if (ratio != ad9361_axi_rx_decimation[i])
			continue;

		ret = iio_backend_oversampling_ratio_set(rx->back, 0, ratio);
		if (ret)
			return ret;

		rx->decimation = ratio;
		return 0;
	}

	return -EINVAL;
}

static int ad9361_axi_rx_write_raw(struct iio_dev *indio_dev,
				   struct iio_chan_spec const *chan,
				   int val, int val2, long mask)
{
	struct ad9361_axi_rx *rx = iio_priv(indio_dev);
	long r_clk;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ: {
		guard(mutex)(&rx->lock);
		/* an image with a decimation stage keeps the clock and decimates */
		if (rx->decimation)
			return ad9361_axi_rx_decimation_store(rx, val);

		r_clk = clk_round_rate(rx->clk, val);
		if (r_clk < 0 || r_clk > AD9361_AXI_MAX_RATE) {
			dev_warn(&rx->phy->spi->dev,
				 "Error setting ADC sample rate %ld", r_clk);
			return -EINVAL;
		}

		return clk_set_rate(rx->clk, r_clk);
	}
	default:
		return -EINVAL;
	}
}

static ssize_t ad9361_axi_rx_samp_freq_avail(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	struct ad9361_axi_rx *rx = iio_priv(dev_to_iio_dev(dev));
	unsigned long freq = clk_get_rate(rx->clk);
	unsigned int i;
	int len = 0;

	for (i = 0; i < ARRAY_SIZE(ad9361_axi_rx_decimation); i++)
		len += sysfs_emit_at(buf, len, "%lu ",
				     freq / ad9361_axi_rx_decimation[i]);
	len += sysfs_emit_at(buf, len, "\n");

	return len;
}

/* device-level core controls, served by the backend's ext_info ops */
static ssize_t ad9361_axi_rx_core_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ad9361_axi_rx *rx = iio_priv(indio_dev);

	return iio_backend_ext_info_get(indio_dev, to_iio_dev_attr(attr)->address,
					&rx->channels[0], buf);
}

static ssize_t ad9361_axi_rx_core_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ad9361_axi_rx *rx = iio_priv(indio_dev);

	return iio_backend_ext_info_set(indio_dev, to_iio_dev_attr(attr)->address,
					&rx->channels[0], buf, len);
}

static IIO_DEVICE_ATTR(sync_start_enable, 0644, ad9361_axi_rx_core_show,
		       ad9361_axi_rx_core_store, ADI_AXI_AD9361_SYNC_START);
static IIO_DEVICE_ATTR(sync_start_enable_available, 0444,
		       ad9361_axi_rx_core_show, NULL,
		       ADI_AXI_AD9361_SYNC_START_AVAIL);
/* shared by the four channels, as the ext_info it was on cf_axi_adc */
static IIO_DEVICE_ATTR(in_voltage_samples_pps, 0444, ad9361_axi_rx_core_show,
		       NULL, ADI_AXI_AD9361_SAMPLES_PPS);
static IIO_DEVICE_ATTR(in_voltage_sampling_frequency_available, 0444,
		       ad9361_axi_rx_samp_freq_avail, NULL, 0);

static struct attribute *ad9361_axi_rx_attrs[] = {
	&iio_dev_attr_sync_start_enable.dev_attr.attr,
	&iio_dev_attr_sync_start_enable_available.dev_attr.attr,
	&iio_dev_attr_in_voltage_samples_pps.dev_attr.attr,
	NULL,
};

static struct attribute *ad9361_axi_rx_dec_attrs[] = {
	&iio_dev_attr_sync_start_enable.dev_attr.attr,
	&iio_dev_attr_sync_start_enable_available.dev_attr.attr,
	&iio_dev_attr_in_voltage_samples_pps.dev_attr.attr,
	&iio_dev_attr_in_voltage_sampling_frequency_available.dev_attr.attr,
	NULL,
};

static const struct attribute_group ad9361_axi_rx_group = {
	.attrs = ad9361_axi_rx_attrs,
};

static const struct attribute_group ad9361_axi_rx_dec_group = {
	.attrs = ad9361_axi_rx_dec_attrs,
};

static int ad9361_axi_rx_update_scan_mode(struct iio_dev *indio_dev,
					  const unsigned long *scan_mask)
{
	struct ad9361_axi_rx *rx = iio_priv(indio_dev);
	unsigned int i;
	int ret;

	for (i = 0; i < rx->num_chan; i++) {
		if (test_bit(i, scan_mask))
			ret = iio_backend_chan_enable(rx->back, i);
		else
			ret = iio_backend_chan_disable(rx->back, i);
		if (ret)
			return ret;

		assign_bit(i, &rx->enabled, test_bit(i, scan_mask));
	}

	return 0;
}

/*
 * The transceiver's SPI registers, as cf_axi_adc's direct_reg_access gave
 * them for an address without its core bit (and as ad9467 does on its
 * front-end). Having it makes the IIO core create this device's debugfs
 * directory, which iio_backend_debugfs_add() needs for the core's
 * backend0/direct_reg_access. The core registers cf_axi_adc reached with
 * bit 31 set are there now; such an address, or any above the SPI's 10-bit
 * range, is refused rather than masked onto a transceiver register.
 */
static int ad9361_axi_rx_reg_access(struct iio_dev *indio_dev,
				    unsigned int reg, unsigned int writeval,
				    unsigned int *readval)
{
	struct ad9361_axi_rx *rx = iio_priv(indio_dev);
	struct ad9361_rf_phy *phy = rx->phy;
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

static const struct iio_info ad9361_axi_rx_info = {
	.read_raw = ad9361_axi_rx_read_raw,
	.write_raw = ad9361_axi_rx_write_raw,
	.update_scan_mode = ad9361_axi_rx_update_scan_mode,
	.debugfs_reg_access = ad9361_axi_rx_reg_access,
	.attrs = &ad9361_axi_rx_group,
};

static const struct iio_info ad9361_axi_rx_dec_info = {
	.read_raw = ad9361_axi_rx_read_raw,
	.write_raw = ad9361_axi_rx_write_raw,
	.update_scan_mode = ad9361_axi_rx_update_scan_mode,
	.debugfs_reg_access = ad9361_axi_rx_reg_access,
	.attrs = &ad9361_axi_rx_dec_group,
};

/* 2R2T: one channel, one I/Q pair, or both pairs; 1R1T has only the one pair */
static const unsigned long ad9361_axi_rx_scan_masks[] = {
	0x01, 0x02, 0x04, 0x08, 0x03, 0x0C, 0x0F,
	0x00,
};

/*
 * calibscale / calibbias / calibphase are added by the backend
 * (iio_backend_extend_chan_spec()), with the same sysfs names they had as
 * cf_axi_adc's info_mask bits and ext_info.
 */
#define AD9361_AXI_RX_CHAN(_chan)					\
	{ .type = IIO_VOLTAGE,						\
	  .indexed = 1,							\
	  .channel = _chan,						\
	  .info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	  .scan_index = _chan,						\
	  .scan_type = {						\
		.sign = 'S',						\
		.realbits = 12,						\
		.storagebits = 16,					\
		.shift = 0,						\
	  },								\
	}

static const struct iio_chan_spec ad9361_axi_rx_channels[] = {
	AD9361_AXI_RX_CHAN(0),
	AD9361_AXI_RX_CHAN(1),
	AD9361_AXI_RX_CHAN(2),
	AD9361_AXI_RX_CHAN(3),
};

static int ad9361_axi_rx_setup_channels(struct ad9361_axi_rx *rx)
{
	static const struct iio_backend_data_fmt fmt = {
		.type = IIO_BACKEND_TWOS_COMPLEMENT,
		.sign_extend = true,
		.enable = true,
	};
	unsigned int i;
	int ret;

	for (i = 0; i < rx->num_chan; i++) {
		rx->channels[i] = ad9361_axi_rx_channels[i];

		ret = iio_backend_extend_chan_spec(rx->back, &rx->channels[i]);
		if (ret)
			return ret;

		ret = iio_backend_data_format_set(rx->back, i, &fmt);
		if (ret)
			return ret;

		ret = iio_backend_chan_enable(rx->back, i);
		if (ret)
			return ret;

		__set_bit(i, &rx->enabled);
	}

	return 0;
}

/*
 * The AXI AD9361 core this transceiver feeds: the "io-backends" reference
 * when the DT has one, otherwise the core node whose "spibus-connected" names
 * this SPI device -- the link the carried overlays describe.
 */
static struct device_node *ad9361_axi_rx_find_core(struct device *dev)
{
	struct device_node *np, *conv;

	if (device_property_present(dev, "io-backends"))
		return of_parse_phandle(dev->of_node, "io-backends", 0);

	for_each_node_with_property(np, "spibus-connected") {
		if (!of_device_is_compatible(np, AD9361_AXI_CORE_COMPATIBLE) ||
		    !of_device_is_available(np))
			continue;

		conv = of_parse_phandle(np, "spibus-connected", 0);
		of_node_put(conv);
		if (conv == dev->of_node)
			return np;
	}

	return NULL;
}

/*
 * The core's TX half: the second "io-backends" reference when the DT uses
 * them, otherwise the "adi,axi-ad9361-dds-6.00.a" node (or, in an AD9364
 * design, the "adi,axi-ad9364-dds-6.00.a" one) at the TX offset of the RX
 * core's window -- how the carried overlays and ADI's AD9364 DTs
 * describe it.
 */
static struct device_node *ad9361_axi_tx_find_core(struct device *dev,
						   const struct resource *rx_res)
{
	static const char * const compat[] = {
		AD9361_AXI_DDS_COMPATIBLE,
		AD9364_AXI_DDS_COMPATIBLE,
	};
	struct device_node *np;
	struct resource res;
	unsigned int i;

	if (device_property_present(dev, "io-backends"))
		return of_parse_phandle(dev->of_node, "io-backends", 1);

	for (i = 0; i < ARRAY_SIZE(compat); i++) {
		for_each_compatible_node(np, NULL, compat[i]) {
			if (!of_device_is_available(np) ||
			    of_address_to_resource(np, 0, &res))
				continue;

			if (res.start == rx_res->start + ADI_AXI_AD9361_TX_OFFSET)
				return np;
		}
	}

	return NULL;
}

static void ad9361_axi_rx_put_node(void *np)
{
	of_node_put(np);
}

/*
 * Attach to the AXI AD9361 core. Run early in probe so that a core not bound
 * yet defers the probe before the transceiver is set up.
 */
int ad9361_axi_rx_get(struct ad9361_rf_phy *phy, struct ad9361_axi_rx **out)
{
	struct device *dev = &phy->spi->dev;
	struct ad9361_axi_rx *rx;
	struct iio_dev *indio_dev;
	struct iio_backend *back;
	struct device_node *np;
	struct resource res;
	int ret;

	*out = NULL;

	if (spi_get_device_id(phy->spi)->driver_data == ID_AD9361_2) {
		dev_warn(dev, "dual-AD9361 (MCS) RX is not carried on the iio backend; no RX data path\n");
		return 0;
	}

	np = ad9361_axi_rx_find_core(dev);
	if (!np)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "no AXI AD9361 core node yet (io-backends, or a %s node with spibus-connected = this device)\n",
				     AD9361_AXI_CORE_COMPATIBLE);

	ret = devm_add_action_or_reset(dev, ad9361_axi_rx_put_node, np);
	if (ret)
		return ret;

	if (device_property_present(dev, "io-backends"))
		back = devm_iio_backend_get(dev, NULL);
	else
		back = __devm_iio_backend_get_from_fwnode_lookup(dev,
								 of_fwnode_handle(np));
	if (IS_ERR(back))
		return PTR_ERR(back);

	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		return ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*rx));
	if (!indio_dev)
		return -ENOMEM;

	rx = iio_priv(indio_dev);
	rx->phy = phy;
	rx->back = back;
	rx->core_np = np;
	rx->indio_dev = indio_dev;

	ret = devm_mutex_init(dev, &rx->lock);
	if (ret)
		return ret;

	/* found now, attached once its backend binds (ad9361_axi_tx_spawn()) */
	rx->tx_np = ad9361_axi_tx_find_core(dev, &res);
	if (rx->tx_np) {
		ret = devm_add_action_or_reset(dev, ad9361_axi_rx_put_node,
					       rx->tx_np);
		if (ret)
			return ret;
	} else {
		dev_warn(dev, "no AXI AD9361 DDS core node: no TX data path\n");
	}

	*out = rx;

	return 0;
}
EXPORT_SYMBOL(ad9361_axi_rx_get);

/*
 * Bring the RX data path up on a transceiver that is set up: enable the core,
 * set the channels up, run the first digital-interface tune and register the
 * RX IIO device. On failure the transceiver stays usable without it.
 */
int ad9361_axi_rx_register(struct ad9361_rf_phy *phy, struct ad9361_axi_rx *rx)
{
	struct device *dev = &phy->spi->dev;
	struct iio_dev *indio_dev;
	int ret;

	if (!rx)
		return 0;

	indio_dev = rx->indio_dev;
	rx->clk = phy->clks[RX_SAMPL_CLK];
	rx->num_chan = ad9361_uses_rx2tx2(phy) ? 4 : 2;

	ret = devm_iio_backend_enable(dev, rx->back);
	if (ret)
		return ret;

	ret = ad9361_axi_rx_setup_channels(rx);
	if (ret)
		return ret;

	ret = iio_backend_oversampling_ratio_set(rx->back, 0, 1);
	if (!ret)
		rx->decimation = 1;
	else if (ret != -EOPNOTSUPP)
		return ret;

	phy->axi_rx = rx;

	ret = ad9361_axi_rx_tune(rx);
	if (ret)
		goto err;

	indio_dev->name = rx->core_np->name;
	indio_dev->info = rx->decimation ? &ad9361_axi_rx_dec_info :
					   &ad9361_axi_rx_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = rx->channels;
	indio_dev->num_channels = rx->num_chan;
	if (rx->num_chan == AD9361_AXI_MAX_CHAN)
		indio_dev->available_scan_masks = ad9361_axi_rx_scan_masks;

	/*
	 * The RX DMA buffer, on the core's "rx" DMA channel, as cf_axi_adc had.
	 * cf_axi_adc also left it out on an MCS slave core (ID != 0), which only
	 * a dual-AD9361 design has; that is not carried here.
	 */
	if (of_property_present(rx->core_np, "dmas")) {
		ret = devm_iio_backend_request_buffer(dev, rx->back, indio_dev);
		if (ret)
			goto err;
	}

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		goto err;

	iio_backend_debugfs_add(rx->back, indio_dev);

	dev_info(dev, "RX data path %s on %pOF (%u channels)\n",
		 indio_dev->name, rx->core_np, rx->num_chan);

	return 0;

err:
	phy->axi_rx = NULL;
	return ret;
}
EXPORT_SYMBOL(ad9361_axi_rx_register);

static void ad9361_axi_tx_unregister(void *pdev)
{
	platform_device_unregister(pdev);
}

/*
 * Create the child device the TX half attaches through (ad9361_axi_tx.c). Its
 * probe defers until the DDS core's backend has bound, which the device link
 * from that core's sample clock lets happen only after this driver has bound;
 * the deferred probe then picks it up. Called at the end of probe.
 */
int ad9361_axi_tx_spawn(struct ad9361_rf_phy *phy, struct ad9361_axi_rx *rx)
{
	struct device *dev = &phy->spi->dev;
	struct platform_device *pdev;

	if (!rx || !rx->tx_np)
		return 0;

	pdev = platform_device_register_data(dev, AD9361_AXI_TX_DRV_NAME,
					     PLATFORM_DEVID_AUTO, &rx, sizeof(rx));
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);

	return devm_add_action_or_reset(dev, ad9361_axi_tx_unregister, pdev);
}
EXPORT_SYMBOL(ad9361_axi_tx_spawn);

struct ad9361_rf_phy* ad9361_spi_to_phy(struct spi_device *spi)
{
	return spi_get_drvdata(spi);
}
EXPORT_SYMBOL(ad9361_spi_to_phy);

MODULE_IMPORT_NS("IIO_BACKEND");
