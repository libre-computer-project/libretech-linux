/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The contract between the AXI AD9361 backends -- the RX half in
 * adi-axi-adc.c ("adi,axi-ad9361-6.00.a"), the TX (DDS) half in
 * ../dac/adi-axi-dac.c ("adi,axi-ad9361-dds-6.00.a") -- and the AD9361
 * front-end (ad9361_conv.c).
 */
#ifndef __ADI_AXI_AD9361_H__
#define __ADI_AXI_AD9361_H__

/*
 * The @private codes the backends' ext_info_get/ext_info_set serve. The
 * per-channel codes reach userspace as channel attributes the backends add
 * through iio_backend_extend_chan_spec() (calibration on the RX channels and
 * the TX buffer channels, the TX_* codes on the TX DDS tone channels); the
 * device-level codes are read and written by the front-end's own device
 * attributes, on both IIO devices.
 */
enum adi_axi_ad9361_ext_info {
	ADI_AXI_AD9361_CALIBSCALE,
	ADI_AXI_AD9361_CALIBBIAS,
	ADI_AXI_AD9361_CALIBPHASE,
	ADI_AXI_AD9361_SAMPLES_PPS,
	ADI_AXI_AD9361_SYNC_START,
	ADI_AXI_AD9361_SYNC_START_AVAIL,
	ADI_AXI_AD9361_TX_RAW,
	ADI_AXI_AD9361_TX_SCALE,
	ADI_AXI_AD9361_TX_PHASE,
	ADI_AXI_AD9361_TX_FREQUENCY,
};

/*
 * The core's TX (DAC) half sits at this offset of the core's register window;
 * the DT describes it as its own "adi,axi-ad9361-dds-6.00.a" node there.
 */
#define ADI_AXI_AD9361_TX_OFFSET	0x4000

#endif /* __ADI_AXI_AD9361_H__ */
