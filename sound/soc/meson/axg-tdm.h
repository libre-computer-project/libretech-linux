/* SPDX-License-Identifier: (GPL-2.0 OR MIT)
 *
 * Copyright (c) 2018 Baylibre SAS.
 * Author: Jerome Brunet <jbrunet@baylibre.com>
 */

#ifndef _MESON_AXG_TDM_H
#define _MESON_AXG_TDM_H

#include <linux/clk.h>
#include <linux/regmap.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/soc-dai.h>

#define AXG_TDM_BASE_LANES	4
#define AXG_TDM_NUM_LANES	8
#define AXG_TDM_CHANNEL_MAX	128
#define AXG_TDM_FORMATS		(SNDRV_PCM_FMTBIT_S8 |		\
				 SNDRV_PCM_FMTBIT_S16_LE |	\
				 SNDRV_PCM_FMTBIT_S20_LE |	\
				 SNDRV_PCM_FMTBIT_S24_LE |	\
				 SNDRV_PCM_FMTBIT_S32_LE)

struct axg_tdm_iface {
	struct clk *sclk;
	struct clk *lrclk;
	struct clk *mclk;
	unsigned long mclk_rate;

	/* format is common to all the DAIs of the iface */
	unsigned int fmt;
	unsigned int slots;
	unsigned int slot_width;

	/* For component wide symmetry */
	int rate;

	/*
	 * Frame clock sharing in a linked group: the interface whose bit and
	 * sample clocks this one's formatters run on (NULL: its own), how
	 * many interfaces run on this one's, and how many of its streams
	 * have their clocks set up; the probe order, which ranks leaders.
	 * Only an interface with no pads may follow another: its pads would
	 * carry its own clocks.
	 */
	struct axg_tdm_iface *clk_src;
	unsigned int clk_followers;
	unsigned int clk_users;
	unsigned int clk_rank;
	bool clk_shareable;
};

/* The interface whose bit and sample clocks the formatters of @iface use */
static inline struct axg_tdm_iface *
axg_tdm_iface_clk_src(struct axg_tdm_iface *iface)
{
	return iface->clk_src ?: iface;
}

static inline bool axg_tdm_lrclk_invert(unsigned int fmt)
{
	return ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) == SND_SOC_DAIFMT_I2S) ^
		!!(fmt & (SND_SOC_DAIFMT_IB_IF | SND_SOC_DAIFMT_NB_IF));
}

static inline bool axg_tdm_sclk_invert(unsigned int fmt)
{
	return fmt & (SND_SOC_DAIFMT_IB_IF | SND_SOC_DAIFMT_IB_NF);
}

struct axg_tdm_stream {
	struct axg_tdm_iface *iface;
	struct list_head formatter_list;
	struct mutex lock;
	unsigned int channels;
	unsigned int width;
	unsigned int physical_width;
	u32 *mask;
	bool prepared;
	bool ready;

	/* For continuous clock tracking */
	bool clk_enabled;
	/* Counted in the interface's clk_users */
	bool clk_counted;

	/* Linked group whose last stream to trigger starts this one */
	struct list_head group_node;
	void *group;
	unsigned int group_size;
};

/*
 * The rate that another stream of @ts's interface has set up and still holds,
 * 0 if there is none. For DAI and link callbacks, which the card serialises.
 */
static inline int axg_tdm_stream_peer_rate(struct axg_tdm_stream *ts)
{
	return ts->iface->clk_users > ts->clk_counted ? ts->iface->rate : 0;
}

/* Most streams one group start takes: lockdep nesting subclasses */
#define AXG_TDM_GROUP_MAX	8

struct axg_tdm_stream *axg_tdm_stream_alloc(struct axg_tdm_iface *iface);
void axg_tdm_stream_free(struct axg_tdm_stream *ts);
int axg_tdm_stream_prepare(struct axg_tdm_stream *ts);
int axg_tdm_stream_start(struct axg_tdm_stream *ts);
int axg_tdm_streams_start(struct axg_tdm_stream **ts, unsigned int n);
void axg_tdm_stream_stop(struct axg_tdm_stream *ts);
int axg_tdm_stream_set_cont_clocks(struct axg_tdm_stream *ts,
				   unsigned int fmt);

static inline int axg_tdm_stream_reset(struct axg_tdm_stream *ts)
{
	axg_tdm_stream_stop(ts);
	return axg_tdm_stream_start(ts);
}

int axg_tdm_set_tdm_slots(struct snd_soc_dai *dai, u32 *tx_mask,
			  u32 *rx_mask, unsigned int slots,
			  unsigned int slot_width);

#endif /* _MESON_AXG_TDM_H */
