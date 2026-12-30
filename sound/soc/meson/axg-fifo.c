// SPDX-License-Identifier: (GPL-2.0 OR MIT)
//
// Copyright (c) 2018 BayLibre, SAS.
// Author: Jerome Brunet <jbrunet@baylibre.com>

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/sched.h>
#include <linux/sched/prio.h>
#include <linux/scmi_lc_dram_hold.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dai.h>
#include <uapi/linux/sched/types.h>

#include "axg-fifo.h"

/*
 * This file implements the platform operations common to the playback and
 * capture frontend DAI. The logic behind this two types of fifo is very
 * similar but some difference exist.
 * These differences are handled in the respective DAI drivers
 */

static const struct snd_pcm_hardware axg_fifo_hw = {
	.info = (SNDRV_PCM_INFO_INTERLEAVED |
		 SNDRV_PCM_INFO_MMAP |
		 SNDRV_PCM_INFO_MMAP_VALID |
		 SNDRV_PCM_INFO_BLOCK_TRANSFER |
		 SNDRV_PCM_INFO_PAUSE |
		 SNDRV_PCM_INFO_NO_PERIOD_WAKEUP),
	.formats = AXG_FIFO_FORMATS,
	.rate_min = 5512,
	.rate_max = 768000,
	.channels_min = 1,
	.channels_max = AXG_FIFO_CH_MAX,
	.period_bytes_min = AXG_FIFO_BURST,
	.period_bytes_max = UINT_MAX,
	.periods_min = 2,
	.periods_max = UINT_MAX,

	/* No real justification for this */
	.buffer_bytes_max = 1 * 1024 * 1024,
};

static struct snd_soc_dai *axg_fifo_dai(struct snd_pcm_substream *ss)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(ss);

	return snd_soc_rtd_to_cpu(rtd, 0);
}

static struct axg_fifo *axg_fifo_data(struct snd_pcm_substream *ss)
{
	struct snd_soc_dai *dai = axg_fifo_dai(ss);

	return snd_soc_dai_get_drvdata(dai);
}

static struct device *axg_fifo_dev(struct snd_pcm_substream *ss)
{
	struct snd_soc_dai *dai = axg_fifo_dai(ss);

	return dai->dev;
}

static void __dma_enable(struct axg_fifo *fifo,  bool enable)
{
	regmap_update_bits(fifo->map, FIFO_CTRL0, CTRL0_DMA_EN,
			   enable ? CTRL0_DMA_EN : 0);
}

/* The playback hold taken at prepare, dropped once (axg_fifo_pcm_playback_prepare). */
static void axg_fifo_dram_release(struct axg_fifo *fifo)
{
	if (fifo->dram_held) {
		fifo->dram_held = false;
		lc_dram_hold_put();
	}
}

int axg_fifo_pcm_trigger(struct snd_soc_component *component,
			 struct snd_pcm_substream *ss, int cmd)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		__dma_enable(fifo, true);
		break;
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
	case SNDRV_PCM_TRIGGER_STOP:
		__dma_enable(fifo, false);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_trigger);

/*
 * The capture buffer is cached and the DMA does not snoop. ALSA's explicit sync
 * is left off: it covers the whole buffer each time, and a program that gets
 * the position with a plain SYNC_PTR never asks for it and would read old
 * samples. The driver makes what was written since the last call visible to
 * the CPU before it reports the new position instead.
 */
static void axg_fifo_sync_capture(struct axg_fifo *fifo,
				  struct snd_pcm_substream *ss,
				  unsigned int pos)
{
	struct device *dev = snd_pcm_get_dma_buf(ss)->dev.dev;
	dma_addr_t addr = ss->runtime->dma_addr;
	size_t size = ss->runtime->dma_bytes;
	unsigned int last = fifo->sync_pos;

	if (pos >= size)
		pos = 0;

	if (ss->runtime->no_period_wakeup) {
		/* with no interrupt a whole lap can go by unseen */
		dma_sync_single_range_for_cpu(dev, addr, 0, size,
					      DMA_FROM_DEVICE);
	} else if (pos > last) {
		dma_sync_single_range_for_cpu(dev, addr, last, pos - last,
					      DMA_FROM_DEVICE);
	} else if (pos < last) {
		dma_sync_single_range_for_cpu(dev, addr, last, size - last,
					      DMA_FROM_DEVICE);
		if (pos)
			dma_sync_single_range_for_cpu(dev, addr, 0, pos,
						      DMA_FROM_DEVICE);
	}

	fifo->sync_pos = pos;
}

int axg_fifo_pcm_capture_prepare(struct snd_soc_component *component,
				 struct snd_pcm_substream *ss)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);

	/*
	 * Hand the buffer to the device, so that lines the CPU left dirty,
	 * such as the zeroes ALSA fills it with, cannot be evicted on top of
	 * new samples later.
	 */
	dma_sync_single_for_device(snd_pcm_get_dma_buf(ss)->dev.dev,
				   ss->runtime->dma_addr,
				   ss->runtime->dma_bytes, DMA_FROM_DEVICE);
	fifo->sync_pos = 0;

	return 0;
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_capture_prepare);

snd_pcm_uframes_t axg_fifo_pcm_pointer(struct snd_soc_component *component,
				       struct snd_pcm_substream *ss)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);
	struct snd_pcm_runtime *runtime = ss->runtime;
	unsigned int addr;

	regmap_read(fifo->map, FIFO_STATUS2, &addr);

	if (ss->stream == SNDRV_PCM_STREAM_CAPTURE)
		axg_fifo_sync_capture(fifo, ss,
				      addr - (unsigned int)runtime->dma_addr);

	return bytes_to_frames(runtime, addr - (unsigned int)runtime->dma_addr);
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_pointer);

int axg_fifo_pcm_hw_params(struct snd_soc_component *component,
			   struct snd_pcm_substream *ss,
			   struct snd_pcm_hw_params *params)
{
	struct snd_pcm_runtime *runtime = ss->runtime;
	struct axg_fifo *fifo = axg_fifo_data(ss);
	unsigned int burst_num, period, threshold, irq_en;
	dma_addr_t end_ptr;

	period = params_period_bytes(params);

	/* Setup dma memory pointers */
	end_ptr = runtime->dma_addr + runtime->dma_bytes - AXG_FIFO_BURST;
	regmap_write(fifo->map, FIFO_START_ADDR, runtime->dma_addr);
	regmap_write(fifo->map, FIFO_FINISH_ADDR, end_ptr);

	/* Setup interrupt periodicity */
	burst_num = period / AXG_FIFO_BURST;
	regmap_write(fifo->map, FIFO_INT_ADDR, burst_num);

	/*
	 * Start the fifo request on the smallest of the following:
	 * - Half the fifo size
	 * - Half the period size
	 *
	 * A playback fifo which is refilled too late runs dry and replays its
	 * old content, without any error reported. Use an eighth of the fifo
	 * size for playback, to ride out longer memory stalls at high rates.
	 */
	threshold = ss->stream == SNDRV_PCM_STREAM_PLAYBACK ? 8 : 2;
	threshold = min(period / 2, fifo->depth / threshold);

	/*
	 * With the threshold in bytes, register value is:
	 * V = (threshold / burst) - 1
	 */
	threshold /= AXG_FIFO_BURST;
	regmap_field_write(fifo->field_threshold,
			   threshold ? threshold - 1 : 0);

	/* Enable irq if necessary  */
	irq_en = runtime->no_period_wakeup ? 0 : FIFO_INT_COUNT_REPEAT;
	regmap_update_bits(fifo->map, FIFO_CTRL0,
			   CTRL0_INT_EN,
			   FIELD_PREP(CTRL0_INT_EN, irq_en));

	return 0;
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_hw_params);

int g12a_fifo_pcm_hw_params(struct snd_soc_component *component,
			    struct snd_pcm_substream *ss,
			    struct snd_pcm_hw_params *params)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);
	struct snd_pcm_runtime *runtime = ss->runtime;
	int ret;

	ret = axg_fifo_pcm_hw_params(component, ss, params);
	if (ret)
		return ret;

	/* Set the initial memory address of the DMA */
	regmap_write(fifo->map, FIFO_INIT_ADDR, runtime->dma_addr);

	return 0;
}
EXPORT_SYMBOL_GPL(g12a_fifo_pcm_hw_params);

int axg_fifo_pcm_hw_free(struct snd_soc_component *component,
			 struct snd_pcm_substream *ss)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);

	/* Disable irqs */
	regmap_update_bits(fifo->map, FIFO_CTRL0,
			   CTRL0_INT_EN, 0);

	axg_fifo_dram_release(fifo);

	return 0;
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_hw_free);

/*
 * A playback FIFO at full rate (256 bytes on FRDDR_B..D, about 9 us at 32
 * channels x 192 kHz) replays old samples through any DRAM stop, and the
 * Amlogic open SC's refresh governor makes them: a once-a-second MR4 read and
 * a park at each interval change. Hold the SC off them from prepare, the
 * last sleepable step before the trigger enables the DMA, until hw_free or
 * close (SCMI 0x86 lc-dram-hold). The get returns once the SC's own park to
 * 2x is done; it waits for a display blanking window, so a stream from 1x
 * may start up to about 250 ms later. Device probes that open and close
 * without preparing take no hold. A no-op where the SC does not list it.
 */
int axg_fifo_pcm_playback_prepare(struct snd_soc_component *component,
				  struct snd_pcm_substream *ss)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);

	if (!fifo->dram_held) {
		lc_dram_hold_get();
		fifo->dram_held = true;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_playback_prepare);

static void axg_fifo_ack_irq(struct axg_fifo *fifo, u8 mask)
{
	regmap_update_bits(fifo->map, FIFO_CTRL1,
			   CTRL1_INT_CLR,
			   FIELD_PREP(CTRL1_INT_CLR, mask));

	/* Clear must also be cleared */
	regmap_update_bits(fifo->map, FIFO_CTRL1,
			   CTRL1_INT_CLR,
			   FIELD_PREP(CTRL1_INT_CLR, 0));
}

/*
 * On PREEMPT_RT nearly all irqs are handled in threads of one priority,
 * MAX_RT_PRIO / 2. The fifo's then waits for those already running on its CPU,
 * e.g. of an SD card and of a USB controller, and with periods well below 1 ms
 * that can outlast the buffer. Put it above them. Without PREEMPT_RT most
 * handlers run in hard irq context, which no priority gets ahead of.
 *
 * The thread lives only as long as the stream is open, so it raises itself,
 * once per open. A priority that userspace sets after that is kept.
 */
#define AXG_FIFO_IRQ_PRIO	(MAX_RT_PRIO / 2 + 10)

static void axg_fifo_raise_irq_thread(struct snd_pcm_substream *ss)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);
	struct sched_attr attr = {
		.size		= sizeof(attr),
		.sched_policy	= SCHED_FIFO,
		.sched_priority	= AXG_FIFO_IRQ_PRIO,
	};
	int ret;

	if (!fifo->raise_irq_thread)
		return;

	fifo->raise_irq_thread = false;

	/* The stream works at the default priority too */
	ret = sched_setattr_nocheck(current, &attr);
	if (ret)
		dev_warn(axg_fifo_dev(ss), "failed to raise irq thread: %d\n",
			 ret);
}

static irqreturn_t axg_fifo_pcm_irq_block(int irq, void *dev_id)
{
	struct snd_pcm_substream *ss = dev_id;
	struct axg_fifo *fifo = axg_fifo_data(ss);
	unsigned int status;

	axg_fifo_raise_irq_thread(ss);

	regmap_read(fifo->map, FIFO_STATUS1, &status);
	status = FIELD_GET(STATUS1_INT_STS, status);
	axg_fifo_ack_irq(fifo, status);

	if (status & ~FIFO_INT_COUNT_REPEAT)
		dev_dbg(axg_fifo_dev(ss), "unexpected irq - STS 0x%02x\n",
			status);

	if (status & FIFO_INT_COUNT_REPEAT) {
		snd_pcm_period_elapsed(ss);
		return IRQ_HANDLED;
	}

	return IRQ_NONE;
}

int axg_fifo_pcm_open(struct snd_soc_component *component,
		      struct snd_pcm_substream *ss)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);
	struct device *dev = axg_fifo_dev(ss);
	int ret;

	snd_soc_set_runtime_hwparams(ss, &axg_fifo_hw);

	/*
	 * Make sure the buffer and period size are multiple of the FIFO
	 * burst
	 */
	ret = snd_pcm_hw_constraint_step(ss->runtime, 0,
					 SNDRV_PCM_HW_PARAM_BUFFER_BYTES,
					 AXG_FIFO_BURST);
	if (ret)
		return ret;

	ret = snd_pcm_hw_constraint_step(ss->runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
					 AXG_FIFO_BURST);
	if (ret)
		return ret;

	/* Enable pclk to access registers and clock the fifo ip */
	ret = clk_prepare_enable(fifo->pclk);
	if (ret)
		return ret;

	/* Setup status2 so it reports the memory pointer */
	regmap_update_bits(fifo->map, FIFO_CTRL1,
			   CTRL1_STATUS2_SEL,
			   FIELD_PREP(CTRL1_STATUS2_SEL, STATUS2_SEL_DDR_READ));

	/* Make sure the dma is initially disabled */
	__dma_enable(fifo, false);

	/* Disable irqs until params are ready */
	regmap_update_bits(fifo->map, FIFO_CTRL0,
			   CTRL0_INT_EN, 0);

	/* Clear any pending interrupt */
	axg_fifo_ack_irq(fifo, FIFO_INT_MASK);

	fifo->raise_irq_thread = IS_ENABLED(CONFIG_PREEMPT_RT);

	/* Use the threaded irq handler only with non-atomic links */
	ret = request_threaded_irq(fifo->irq, NULL,
				   axg_fifo_pcm_irq_block,
				   IRQF_ONESHOT, dev_name(dev), ss);
	if (ret)
		goto free_clk;

	/* Take memory arbitror out of reset */
	ret = reset_control_deassert(fifo->arb);
	if (ret)
		goto free_irq;

	/* Run the thread once, to raise its priority before the stream starts */
	if (fifo->raise_irq_thread)
		irq_wake_thread(fifo->irq, ss);

	return 0;

free_irq:
	free_irq(fifo->irq, ss);
free_clk:
	clk_disable_unprepare(fifo->pclk);
	return ret;
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_open);

int axg_fifo_pcm_close(struct snd_soc_component *component,
		       struct snd_pcm_substream *ss)
{
	struct axg_fifo *fifo = axg_fifo_data(ss);
	int ret;

	/* Put the memory arbitror back in reset */
	ret = reset_control_assert(fifo->arb);

	axg_fifo_dram_release(fifo);

	/* remove IRQ */
	free_irq(fifo->irq, ss);

	/* Disable fifo ip and register access */
	clk_disable_unprepare(fifo->pclk);

	return ret;
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_close);

int axg_fifo_pcm_new(struct snd_soc_pcm_runtime *rtd, unsigned int type)
{
	struct snd_card *card = rtd->card->snd_card;
	size_t size = axg_fifo_hw.buffer_bytes_max;
	struct snd_pcm_substream *ss = rtd->pcm->streams[type].substream;

	if (type == SNDRV_PCM_STREAM_CAPTURE) {
		snd_pcm_set_managed_buffer(ss, SNDRV_DMA_TYPE_NONCOHERENT,
					   card->dev, size, size);
		/* axg_fifo_sync_capture() does it */
		ss->dma_buffer.dev.need_sync = false;
		return 0;
	}

	snd_pcm_set_managed_buffer(ss, SNDRV_DMA_TYPE_DEV, card->dev,
				   size, size);
	return 0;
}
EXPORT_SYMBOL_GPL(axg_fifo_pcm_new);

static const struct regmap_config axg_fifo_regmap_cfg = {
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= FIFO_CTRL2,
};

int axg_fifo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct axg_fifo_match_data *data;
	struct axg_fifo *fifo;
	void __iomem *regs;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data) {
		dev_err(dev, "failed to match device\n");
		return -ENODEV;
	}

	fifo = devm_kzalloc_obj(dev, *fifo);
	if (!fifo)
		return -ENOMEM;
	platform_set_drvdata(pdev, fifo);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	fifo->map = devm_regmap_init_mmio(dev, regs, &axg_fifo_regmap_cfg);
	if (IS_ERR(fifo->map)) {
		dev_err(dev, "failed to init regmap: %ld\n",
			PTR_ERR(fifo->map));
		return PTR_ERR(fifo->map);
	}

	fifo->pclk = devm_clk_get(dev, NULL);
	if (IS_ERR(fifo->pclk))
		return dev_err_probe(dev, PTR_ERR(fifo->pclk), "failed to get pclk\n");

	fifo->arb = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(fifo->arb))
		return dev_err_probe(dev, PTR_ERR(fifo->arb), "failed to get arb reset\n");

	fifo->irq = of_irq_get(dev->of_node, 0);
	if (fifo->irq <= 0) {
		dev_err(dev, "failed to get irq: %d\n", fifo->irq);
		return fifo->irq;
	}

	fifo->field_threshold =
		devm_regmap_field_alloc(dev, fifo->map, data->field_threshold);
	if (IS_ERR(fifo->field_threshold))
		return PTR_ERR(fifo->field_threshold);

	ret = of_property_read_u32(dev->of_node, "amlogic,fifo-depth",
				   &fifo->depth);
	if (ret) {
		/* Error out for anything but a missing property */
		if (ret != -EINVAL)
			return ret;
		/*
		 * If the property is missing, it might be because of an old
		 * DT. In such case, assume the smallest known fifo depth
		 */
		fifo->depth = 256;
		dev_warn(dev, "fifo depth not found, assume %u bytes\n",
			 fifo->depth);
	}

	if (data->init) {
		ret = data->init(dev, fifo);
		if (ret)
			return ret;
	}

	return devm_snd_soc_register_component(dev, data->component_drv,
					       data->dai_drv, 1);
}
EXPORT_SYMBOL_GPL(axg_fifo_probe);

MODULE_DESCRIPTION("Amlogic AXG/G12A fifo driver");
MODULE_AUTHOR("Jerome Brunet <jbrunet@baylibre.com>");
MODULE_LICENSE("GPL v2");
