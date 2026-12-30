// SPDX-License-Identifier: (GPL-2.0 OR MIT)
//
// Copyright (c) 2018 BayLibre, SAS.
// Author: Jerome Brunet <jbrunet@baylibre.com>

#include <linux/clk.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dai.h>

#include "axg-tdm.h"

/* Maximum bit clock frequency according the datasheets */
#define MAX_SCLK 100000000 /* Hz */

enum {
	TDM_IFACE_PAD,
	TDM_IFACE_LOOPBACK,
};

static unsigned int axg_tdm_slots_total(u32 *mask)
{
	unsigned int slots = 0;
	int i;

	if (!mask)
		return 0;

	/* Count the total number of slots provided by all 4 lanes */
	for (i = 0; i < AXG_TDM_NUM_LANES; i++)
		slots += hweight32(mask[i]);

	return slots;
}

int axg_tdm_set_tdm_slots(struct snd_soc_dai *dai, u32 *tx_mask,
			  u32 *rx_mask, unsigned int slots,
			  unsigned int slot_width)
{
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);
	struct axg_tdm_stream *tx = snd_soc_dai_dma_data_get_playback(dai);
	struct axg_tdm_stream *rx = snd_soc_dai_dma_data_get_capture(dai);
	unsigned int tx_slots, rx_slots;
	unsigned int fmt = 0;

	tx_slots = axg_tdm_slots_total(tx_mask);
	rx_slots = axg_tdm_slots_total(rx_mask);

	/* We should at least have a slot for a valid interface */
	if (!tx_slots && !rx_slots) {
		dev_err(dai->dev, "interface has no slot\n");
		return -EINVAL;
	}

	iface->slots = slots;

	switch (slot_width) {
	case 0:
		slot_width = 32;
		fallthrough;
	case 32:
		fmt |= SNDRV_PCM_FMTBIT_S32_LE;
		fallthrough;
	case 24:
		fmt |= SNDRV_PCM_FMTBIT_S24_LE;
		fmt |= SNDRV_PCM_FMTBIT_S20_LE;
		fallthrough;
	case 16:
		fmt |= SNDRV_PCM_FMTBIT_S16_LE;
		fallthrough;
	case 8:
		fmt |= SNDRV_PCM_FMTBIT_S8;
		break;
	default:
		dev_err(dai->dev, "unsupported slot width: %d\n", slot_width);
		return -EINVAL;
	}

	iface->slot_width = slot_width;

	/* Amend the dai driver and let dpcm merge do its job */
	if (tx) {
		tx->mask = tx_mask;
		dai->driver->playback.channels_max = tx_slots;
		dai->driver->playback.formats = fmt;
	}

	if (rx) {
		rx->mask = rx_mask;
		dai->driver->capture.channels_max = rx_slots;
		dai->driver->capture.formats = fmt;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(axg_tdm_set_tdm_slots);

static int axg_tdm_iface_set_sysclk(struct snd_soc_dai *dai, int clk_id,
				    unsigned int freq, int dir)
{
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);
	int ret = -ENOTSUPP;

	if (dir == SND_SOC_CLOCK_OUT && clk_id == 0) {
		if (!iface->mclk) {
			dev_warn(dai->dev, "master clock not provided\n");
		} else {
			ret = clk_set_rate(iface->mclk, freq);
			if (!ret)
				iface->mclk_rate = freq;
		}
	}

	return ret;
}

static int axg_tdm_iface_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
		if (!iface->mclk) {
			dev_err(dai->dev, "cpu clock master: mclk missing\n");
			return -ENODEV;
		}
		break;

	case SND_SOC_DAIFMT_BC_FC:
		break;

	case SND_SOC_DAIFMT_BP_FC:
	case SND_SOC_DAIFMT_BC_FP:
		dev_err(dai->dev, "only BP_FP and BC_FC are supported\n");
		fallthrough;
	default:
		return -EINVAL;
	}

	iface->fmt = fmt;
	return 0;
}

static int axg_tdm_iface_startup(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);
	struct axg_tdm_stream *ts =
		snd_soc_dai_get_dma_data(dai, substream);
	int peer_rate, ret;

	if (!axg_tdm_slots_total(ts->mask)) {
		dev_err(dai->dev, "interface has not slots\n");
		return -EINVAL;
	}

	/*
	 * A stream that is open but has no hw_params yet gives no rate to
	 * follow: hw_params checks the two against each other then
	 */
	peer_rate = axg_tdm_stream_peer_rate(ts);

	if (snd_soc_component_active(dai->component) &&
	    rtd->dai_link->be_hw_params_fixup) {
		/*
		 * The link sets this stream's rate apart from its front-end's,
		 * which shares this runtime: constraining it would pin the
		 * front-end too. The rate is checked in hw_params instead.
		 */
		ret = 0;
	} else if (peer_rate) {
		/* Apply component wide rate symmetry */
		ret = snd_pcm_hw_constraint_single(substream->runtime,
						   SNDRV_PCM_HW_PARAM_RATE,
						   peer_rate);

	} else {
		/* Limit rate according to the slot number and width */
		unsigned int max_rate =
			MAX_SCLK / (iface->slots * iface->slot_width);
		ret = snd_pcm_hw_constraint_minmax(substream->runtime,
						   SNDRV_PCM_HW_PARAM_RATE,
						   0, max_rate);
	}

	if (ret < 0)
		dev_err(dai->dev, "can't set iface rate constraint\n");
	else
		ret = 0;

	return ret;
}

static int axg_tdm_iface_set_stream(struct snd_pcm_substream *substream,
				    struct snd_pcm_hw_params *params,
				    struct snd_soc_dai *dai)
{
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);
	struct axg_tdm_stream *ts = snd_soc_dai_get_dma_data(dai, substream);
	unsigned int channels = params_channels(params);
	unsigned int width = params_width(params);
	int peer_rate = axg_tdm_stream_peer_rate(ts);

	/*
	 * Startup sets no constraint on a fixed-up link, nor on one opened
	 * before the other stream had its rate: check them here
	 */
	if (peer_rate && peer_rate != params_rate(params)) {
		dev_err(dai->dev, "interface runs at %d Hz, not %u Hz\n",
			peer_rate, params_rate(params));
		return -EINVAL;
	}

	/* Save rate and sample_bits for component symmetry */
	iface->rate = params_rate(params);

	/* Make sure this interface can cope with the stream */
	if (axg_tdm_slots_total(ts->mask) < channels) {
		dev_err(dai->dev, "not enough slots for channels\n");
		return -EINVAL;
	}

	if (iface->slot_width < width) {
		dev_err(dai->dev, "incompatible slots width for stream\n");
		return -EINVAL;
	}

	/* Save the parameter for tdmout/tdmin widgets */
	ts->physical_width = params_physical_width(params);
	ts->width = params_width(params);
	ts->channels = params_channels(params);

	return 0;
}

static int axg_tdm_iface_set_lrclk(struct snd_soc_dai *dai,
				   struct snd_pcm_hw_params *params)
{
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);
	unsigned int ratio_num;
	int ret;

	ret = clk_set_rate(iface->lrclk, params_rate(params));
	if (ret) {
		dev_err(dai->dev, "setting sample clock failed: %d\n", ret);
		return ret;
	}

	switch (iface->fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_LEFT_J:
	case SND_SOC_DAIFMT_RIGHT_J:
		/* 50% duty cycle ratio */
		ratio_num = 1;
		break;

	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		/*
		 * A zero duty cycle ratio will result in setting the mininum
		 * ratio possible which, for this clock, is 1 cycle of the
		 * parent bclk clock high and the rest low, This is exactly
		 * what we want here.
		 */
		ratio_num = 0;
		break;

	default:
		return -EINVAL;
	}

	ret = clk_set_duty_cycle(iface->lrclk, ratio_num, 2);
	if (ret) {
		dev_err(dai->dev,
			"setting sample clock duty cycle failed: %d\n", ret);
		return ret;
	}

	/* Set sample clock inversion */
	ret = clk_set_phase(iface->lrclk,
			    axg_tdm_lrclk_invert(iface->fmt) ? 180 : 0);
	if (ret) {
		dev_err(dai->dev,
			"setting sample clock phase failed: %d\n", ret);
		return ret;
	}

	return 0;
}

static int axg_tdm_iface_set_sclk(struct snd_soc_dai *dai,
				  struct snd_pcm_hw_params *params)
{
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);
	unsigned long srate;
	int ret;

	srate = iface->slots * iface->slot_width * params_rate(params);

	if (!iface->mclk_rate) {
		/* If no specific mclk is requested, default to bit clock * 2 */
		clk_set_rate(iface->mclk, 2 * srate);
	} else {
		/* Check if we can actually get the bit clock from mclk */
		if (iface->mclk_rate % srate) {
			dev_err(dai->dev,
				"can't derive sclk %lu from mclk %lu\n",
				srate, iface->mclk_rate);
			return -EINVAL;
		}
	}

	ret = clk_set_rate(iface->sclk, srate);
	if (ret) {
		dev_err(dai->dev, "setting bit clock failed: %d\n", ret);
		return ret;
	}

	/* Set the bit clock inversion */
	ret = clk_set_phase(iface->sclk,
			    axg_tdm_sclk_invert(iface->fmt) ? 0 : 180);
	if (ret) {
		dev_err(dai->dev, "setting bit clock phase failed: %d\n", ret);
		return ret;
	}

	return ret;
}

static bool axg_tdm_iface_clk_pinned(struct axg_tdm_iface *iface,
				     struct snd_pcm_hw_params *params);
static void axg_tdm_iface_clk_use(struct axg_tdm_stream *ts, bool use);
static int axg_tdm_iface_clk_share_rearm(struct snd_pcm_substream *substream,
					 struct axg_tdm_stream *ts);

static int axg_tdm_iface_hw_params(struct snd_pcm_substream *substream,
				   struct snd_pcm_hw_params *params,
				   struct snd_soc_dai *dai)
{
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);
	struct axg_tdm_stream *ts = snd_soc_dai_get_dma_data(dai, substream);
	unsigned int fmt;
	int ret;

	switch (iface->fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_LEFT_J:
	case SND_SOC_DAIFMT_RIGHT_J:
		if (iface->slots > 2) {
			dev_err(dai->dev, "bad slot number for format: %d\n",
				iface->slots);
			return -EINVAL;
		}
		break;

	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		break;

	default:
		dev_err(dai->dev, "unsupported dai format\n");
		return -EINVAL;
	}

	ret = axg_tdm_iface_set_stream(substream, params, dai);
	if (ret)
		return ret;

	if ((iface->fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) ==
	    SND_SOC_DAIFMT_BP_FP) {
		/* Other interfaces run on these clocks: they cannot change */
		if (axg_tdm_iface_clk_pinned(iface, params)) {
			dev_err(dai->dev, "clocks shared at another rate\n");
			return -EBUSY;
		}

		ret = axg_tdm_iface_set_sclk(dai, params);
		if (ret)
			return ret;

		ret = axg_tdm_iface_set_lrclk(dai, params);
		if (ret)
			return ret;
	}

	/*
	 * When the interface provides the clocks, run them from hw_params
	 * to hw_free, as SND_SOC_DAIFMT_CONT does. The sample clock dividers
	 * are gated by holding them at 0 and do not restart from a clean
	 * count: enabled at the trigger, the interface's first frame comes
	 * 0 to about 18 frames late, by a different amount on each start and
	 * on each interface. Running before the trigger, they put the first
	 * frame on the next frame edge, so streams linked across interfaces
	 * start together.
	 */
	fmt = iface->fmt;
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) == SND_SOC_DAIFMT_BP_FP)
		fmt |= SND_SOC_DAIFMT_CONT;

	ret = axg_tdm_stream_set_cont_clocks(ts, fmt);
	if (ret) {
		dev_err(dai->dev, "failed to apply continuous clock setting\n");
		return ret;
	}

	axg_tdm_iface_clk_use(ts, true);

	return 0;
}

static void axg_tdm_iface_unhold(struct axg_tdm_stream *ts);

static int axg_tdm_iface_hw_free(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct axg_tdm_stream *ts = snd_soc_dai_get_dma_data(dai, substream);
	int ret;

	/* Disarm formatters a prepare armed but no trigger started */
	axg_tdm_iface_unhold(ts);
	axg_tdm_stream_stop(ts);

	ret = axg_tdm_stream_set_cont_clocks(ts, 0);
	axg_tdm_iface_clk_use(ts, false);

	return ret;
}

static int axg_tdm_iface_prepare(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct axg_tdm_stream *ts = snd_soc_dai_get_dma_data(dai, substream);
	int ret;

	ret = axg_tdm_iface_clk_share_rearm(substream, ts);
	if (ret)
		return ret;

	return axg_tdm_stream_prepare(ts);
}

/*
 * The streams of a linked group trigger one after the other. A formatter
 * starts on the frame after its enable, so when a frame edge falls between
 * two streams' enables they start a frame apart. Hold the starts of a linked
 * group until its last TDM stream triggers, then enable them all at once.
 */
static DEFINE_MUTEX(axg_tdm_group_lock);
static LIST_HEAD(axg_tdm_group_pending);

static const struct snd_soc_dai_ops axg_tdm_iface_ops;

/* The front-end feeding this back-end, if it has exactly one */
static struct snd_pcm_substream *
axg_tdm_iface_fe(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *be = snd_soc_substream_to_rtd(substream);
	struct snd_pcm_substream *fe = NULL;
	struct snd_soc_dpcm *dpcm;

	for_each_dpcm_fe(be, substream->stream, dpcm) {
		if (fe)
			return NULL;
		fe = snd_soc_dpcm_get_substream(dpcm->fe, substream->stream);
	}

	return fe;
}

/*
 * How many TDM back-ends of the group this start will trigger: those fed by
 * exactly one front-end and that DPCM will send a START. The streams already
 * triggered no longer qualify, so only the first to trigger counts.
 */
static unsigned int axg_tdm_iface_group_size(struct snd_pcm_substream *fe_ss,
					     struct snd_soc_pcm_runtime *self)
{
	struct snd_pcm_substream *s;
	unsigned int n = 0;

	snd_pcm_group_for_each_entry(s, fe_ss) {
		struct snd_soc_pcm_runtime *fe;
		struct snd_soc_dpcm *dpcm;

		if (s->pcm->card != fe_ss->pcm->card)
			continue;

		fe = snd_soc_substream_to_rtd(s);
		if (!fe->dai_link->dynamic)
			continue;

		for_each_dpcm_be(fe, s->stream, dpcm) {
			struct snd_soc_pcm_runtime *be = dpcm->be;
			struct snd_soc_dpcm *other;
			enum snd_soc_dpcm_state state = be->dpcm[s->stream].state;
			unsigned int fes = 0;

			if (snd_soc_rtd_to_cpu(be, 0)->driver->ops != &axg_tdm_iface_ops)
				continue;
			/*
			 * dpcm_be_dai_trigger() sends these, and only these, a
			 * START; it counts the start of the one it is
			 * triggering (self) before the call
			 */
			if (be != self &&
			    (be->dpcm[s->stream].be_start ||
			     (state != SND_SOC_DPCM_STATE_PREPARE &&
			      state != SND_SOC_DPCM_STATE_STOP)))
				continue;
			for_each_dpcm_fe(be, s->stream, other)
				fes++;
			if (fes == 1)
				n++;
		}
	}

	return n;
}

static int axg_tdm_iface_start(struct snd_pcm_substream *substream,
			       struct axg_tdm_stream *ts)
{
	struct snd_pcm_substream *fe_ss = axg_tdm_iface_fe(substream);
	struct axg_tdm_stream *group[AXG_TDM_GROUP_MAX];
	struct axg_tdm_stream *p, *tmp;
	unsigned int size = 0, n = 0;
	int ret;

	if (!fe_ss || !snd_pcm_stream_linked(fe_ss))
		return axg_tdm_stream_start(ts);

	ret = axg_tdm_iface_clk_share_rearm(substream, ts);
	if (ret)
		return ret;

	guard(mutex)(&axg_tdm_group_lock);

	/* The first stream of the group to trigger sizes it */
	list_for_each_entry(p, &axg_tdm_group_pending, group_node) {
		if (p->group == fe_ss->group) {
			size = p->group_size;
			break;
		}
	}
	if (!size)
		size = axg_tdm_iface_group_size(fe_ss,
						snd_soc_substream_to_rtd(substream));
	if (size < 2 || size > AXG_TDM_GROUP_MAX)
		return axg_tdm_stream_start(ts);

	ts->group = fe_ss->group;
	ts->group_size = size;
	list_add_tail(&ts->group_node, &axg_tdm_group_pending);

	list_for_each_entry(p, &axg_tdm_group_pending, group_node)
		if (p->group == ts->group)
			n++;
	if (n < size)
		return 0;

	n = 0;
	list_for_each_entry_safe(p, tmp, &axg_tdm_group_pending, group_node) {
		if (p->group != ts->group)
			continue;
		list_del_init(&p->group_node);
		p->group = NULL;
		group[n++] = p;
	}

	return axg_tdm_streams_start(group, n);
}

/* Drop a held start: the group was stopped before its last stream came */
static void axg_tdm_iface_unhold(struct axg_tdm_stream *ts)
{
	guard(mutex)(&axg_tdm_group_lock);

	if (ts->group) {
		list_del_init(&ts->group_node);
		ts->group = NULL;
	}
}

/*
 * Two interfaces on their own clocks run two frame grids whose phase is set
 * afresh at each open, so streams linked across them land one frame apart
 * whenever an edge of one grid falls between those of the other. When their
 * bit and sample clocks run at the same rates and in the same format, one
 * grid serves both: the formatters of a linked interface with no pads are
 * reparented to the clocks of the group's first interface. The share lasts
 * while the follower has a stream set up, and pins the leader's rates.
 */
static DEFINE_MUTEX(axg_tdm_clk_lock);
static atomic_t axg_tdm_clk_ranks = ATOMIC_INIT(0);

static bool axg_tdm_iface_provider(struct axg_tdm_iface *iface)
{
	return (iface->fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) ==
		SND_SOC_DAIFMT_BP_FP;
}

static bool axg_tdm_iface_clk_pinned(struct axg_tdm_iface *iface,
				     struct snd_pcm_hw_params *params)
{
	unsigned long srate = iface->slots * iface->slot_width *
			      params_rate(params);

	guard(mutex)(&axg_tdm_clk_lock);

	/* The rates the dividers would give, not the asked ones */
	return iface->clk_followers &&
	       (clk_get_rate(iface->lrclk) !=
			clk_round_rate(iface->lrclk, params_rate(params)) ||
		clk_get_rate(iface->sclk) != clk_round_rate(iface->sclk, srate));
}

static bool axg_tdm_iface_clk_match(struct axg_tdm_iface *a,
				    struct axg_tdm_iface *b)
{
	const unsigned int mask = SND_SOC_DAIFMT_FORMAT_MASK |
				  SND_SOC_DAIFMT_INV_MASK;

	return (a->fmt & mask) == (b->fmt & mask) &&
	       clk_get_rate(a->sclk) == clk_get_rate(b->sclk) &&
	       clk_get_rate(a->lrclk) == clk_get_rate(b->lrclk);
}

/* Release the clocks of the interface @iface follows */
static void axg_tdm_iface_clk_unshare(struct axg_tdm_iface *iface)
{
	struct axg_tdm_iface *leader = iface->clk_src;

	if (!leader)
		return;

	clk_disable_unprepare(leader->lrclk);
	clk_disable_unprepare(leader->sclk);
	leader->clk_followers--;
	iface->clk_src = NULL;
}

static void axg_tdm_iface_clk_use(struct axg_tdm_stream *ts, bool use)
{
	struct axg_tdm_iface *iface = ts->iface;

	guard(mutex)(&axg_tdm_clk_lock);

	/*
	 * New hw_params on the stream an interface's share rests on: drop
	 * the share, which the next prepare chooses again for the new rates
	 */
	if (use && ts->clk_counted && iface->clk_users == 1 && iface->clk_src) {
		axg_tdm_iface_clk_unshare(iface);
		axg_tdm_stream_stop(ts);
	}

	if (use == ts->clk_counted)
		return;

	ts->clk_counted = use;
	if (use)
		iface->clk_users++;
	else if (!--iface->clk_users)
		axg_tdm_iface_clk_unshare(iface);
}

/*
 * Which of two candidate leaders every member of a group picks, whatever
 * order it meets them in: one with pads, which cannot follow, then the
 * first probed
 */
static bool axg_tdm_iface_clk_before(struct axg_tdm_iface *a,
				     struct axg_tdm_iface *b)
{
	if (a->clk_shareable != b->clk_shareable)
		return !a->clk_shareable;

	return a->clk_rank < b->clk_rank;
}

/*
 * The clock leader of the linked group of @fe_ss: of the providing TDM
 * interfaces, each followed back to the clocks it runs on, that have their
 * clocks set up and match @iface, the one axg_tdm_iface_clk_before() puts
 * first. It may be @iface itself.
 */
static struct axg_tdm_iface *
axg_tdm_iface_clk_leader(struct snd_pcm_substream *fe_ss,
			 struct axg_tdm_iface *iface)
{
	struct axg_tdm_iface *leader = NULL;
	struct snd_pcm_substream *s;

	snd_pcm_group_for_each_entry(s, fe_ss) {
		struct snd_soc_pcm_runtime *fe;
		struct snd_soc_dpcm *dpcm;

		if (s->pcm->card != fe_ss->pcm->card)
			continue;

		fe = snd_soc_substream_to_rtd(s);
		if (!fe->dai_link->dynamic)
			continue;

		for_each_dpcm_be(fe, s->stream, dpcm) {
			struct snd_soc_dai *dai = snd_soc_rtd_to_cpu(dpcm->be, 0);
			struct axg_tdm_iface *other;

			if (dai->driver->ops != &axg_tdm_iface_ops)
				continue;

			other = axg_tdm_iface_clk_src(snd_soc_dai_get_drvdata(dai));
			if (axg_tdm_iface_provider(other) && other->clk_users &&
			    axg_tdm_iface_clk_match(other, iface) &&
			    (!leader || axg_tdm_iface_clk_before(other, leader)))
				leader = other;
		}
	}

	return leader;
}

/*
 * Run the formatters of a linked interface on the clocks of its group's
 * leader. Asked at prepare and at the start, as a stream can be linked after
 * its last prepare. The choice is made only while this stream is the
 * interface's one user, so no running formatter changes clocks; the
 * formatters take it when they arm. True when the share is new.
 */
static bool axg_tdm_iface_clk_share(struct snd_pcm_substream *substream,
				    struct axg_tdm_stream *ts)
{
	struct axg_tdm_iface *iface = ts->iface;
	struct snd_pcm_substream *fe_ss;
	struct axg_tdm_iface *leader;

	if (!iface->clk_shareable || !axg_tdm_iface_provider(iface))
		return false;

	fe_ss = axg_tdm_iface_fe(substream);
	if (!fe_ss || !snd_pcm_stream_linked(fe_ss))
		return false;

	guard(mutex)(&axg_tdm_clk_lock);

	if (iface->clk_src || iface->clk_followers || iface->clk_users != 1)
		return false;

	leader = axg_tdm_iface_clk_leader(fe_ss, iface);
	if (!leader || leader == iface)
		return false;

	if (clk_prepare_enable(leader->sclk))
		return false;
	if (clk_prepare_enable(leader->lrclk)) {
		clk_disable_unprepare(leader->sclk);
		return false;
	}

	iface->clk_src = leader;
	leader->clk_followers++;

	return true;
}

/*
 * Share the group's clocks if this stream can, and re-arm its formatters on
 * them: they may be armed on the interface's own clocks, as alsa-lib
 * prepares a stream in hw_params, before it is linked
 */
static int axg_tdm_iface_clk_share_rearm(struct snd_pcm_substream *substream,
					 struct axg_tdm_stream *ts)
{
	if (!axg_tdm_iface_clk_share(substream, ts))
		return 0;

	axg_tdm_stream_stop(ts);

	return axg_tdm_stream_prepare(ts);
}

static int axg_tdm_iface_trigger(struct snd_pcm_substream *substream,
				 int cmd,
				 struct snd_soc_dai *dai)
{
	struct axg_tdm_stream *ts =
		snd_soc_dai_get_dma_data(dai, substream);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		axg_tdm_iface_start(substream, ts);
		break;
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		axg_tdm_stream_start(ts);
		break;
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
	case SNDRV_PCM_TRIGGER_STOP:
		axg_tdm_iface_unhold(ts);
		axg_tdm_stream_stop(ts);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int axg_tdm_iface_remove_dai(struct snd_soc_dai *dai)
{
	int stream;

	for_each_pcm_streams(stream) {
		struct axg_tdm_stream *ts = snd_soc_dai_dma_data_get(dai, stream);

		if (ts)
			axg_tdm_stream_free(ts);
	}

	return 0;
}

static int axg_tdm_iface_probe_dai(struct snd_soc_dai *dai)
{
	struct axg_tdm_iface *iface = snd_soc_dai_get_drvdata(dai);
	int stream;

	for_each_pcm_streams(stream) {
		struct axg_tdm_stream *ts;

		if (!snd_soc_dai_get_widget(dai, stream))
			continue;

		ts = axg_tdm_stream_alloc(iface);
		if (!ts) {
			axg_tdm_iface_remove_dai(dai);
			return -ENOMEM;
		}
		snd_soc_dai_dma_data_set(dai, stream, ts);
	}

	return 0;
}

static const struct snd_soc_dai_ops axg_tdm_iface_ops = {
	.probe		= axg_tdm_iface_probe_dai,
	.remove		= axg_tdm_iface_remove_dai,
	.set_sysclk	= axg_tdm_iface_set_sysclk,
	.set_fmt	= axg_tdm_iface_set_fmt,
	.startup	= axg_tdm_iface_startup,
	.hw_params	= axg_tdm_iface_hw_params,
	.hw_free	= axg_tdm_iface_hw_free,
	.prepare	= axg_tdm_iface_prepare,
	.trigger	= axg_tdm_iface_trigger,
};

/* TDM Backend DAIs */
static const struct snd_soc_dai_driver axg_tdm_iface_dai_drv[] = {
	[TDM_IFACE_PAD] = {
		.name = "TDM Pad",
		.playback = {
			.stream_name	= "Playback",
			.channels_min	= 1,
			.channels_max	= AXG_TDM_CHANNEL_MAX,
			.rates		= SNDRV_PCM_RATE_CONTINUOUS,
			.rate_min	= 5512,
			.rate_max	= 768000,
			.formats	= AXG_TDM_FORMATS,
		},
		.capture = {
			.stream_name	= "Capture",
			.channels_min	= 1,
			.channels_max	= AXG_TDM_CHANNEL_MAX,
			.rates		= SNDRV_PCM_RATE_CONTINUOUS,
			.rate_min	= 5512,
			.rate_max	= 768000,
			.formats	= AXG_TDM_FORMATS,
		},
		.id = TDM_IFACE_PAD,
		.ops = &axg_tdm_iface_ops,
	},
	[TDM_IFACE_LOOPBACK] = {
		.name = "TDM Loopback",
		.capture = {
			.stream_name	= "Loopback",
			.channels_min	= 1,
			.channels_max	= AXG_TDM_CHANNEL_MAX,
			.rates		= SNDRV_PCM_RATE_CONTINUOUS,
			.rate_min	= 5512,
			.rate_max	= 768000,
			.formats	= AXG_TDM_FORMATS,
		},
		.id = TDM_IFACE_LOOPBACK,
		.ops = &axg_tdm_iface_ops,
	},
};

static int axg_tdm_iface_set_bias_level(struct snd_soc_component *component,
					enum snd_soc_bias_level level)
{
	struct axg_tdm_iface *iface = snd_soc_component_get_drvdata(component);
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(component);
	enum snd_soc_bias_level now = snd_soc_dapm_get_bias_level(dapm);
	int ret = 0;

	switch (level) {
	case SND_SOC_BIAS_PREPARE:
		if (now == SND_SOC_BIAS_STANDBY)
			ret = clk_prepare_enable(iface->mclk);
		break;

	case SND_SOC_BIAS_STANDBY:
		if (now == SND_SOC_BIAS_PREPARE)
			clk_disable_unprepare(iface->mclk);
		break;

	case SND_SOC_BIAS_OFF:
	case SND_SOC_BIAS_ON:
		break;
	}

	return ret;
}

static const struct snd_soc_dapm_widget axg_tdm_iface_dapm_widgets[] = {
	SND_SOC_DAPM_SIGGEN("Playback Signal"),
};

static const struct snd_soc_dapm_route axg_tdm_iface_dapm_routes[] = {
	{ "Loopback", NULL, "Playback Signal" },
};

static const struct snd_soc_component_driver axg_tdm_iface_component_drv = {
	.dapm_widgets		= axg_tdm_iface_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(axg_tdm_iface_dapm_widgets),
	.dapm_routes		= axg_tdm_iface_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(axg_tdm_iface_dapm_routes),
	.set_bias_level		= axg_tdm_iface_set_bias_level,
};

static const struct of_device_id axg_tdm_iface_of_match[] = {
	{ .compatible = "amlogic,axg-tdm-iface", },
	{}
};
MODULE_DEVICE_TABLE(of, axg_tdm_iface_of_match);

static int axg_tdm_iface_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_driver *dai_drv;
	struct axg_tdm_iface *iface;

	iface = devm_kzalloc_obj(dev, *iface);
	if (!iface)
		return -ENOMEM;
	platform_set_drvdata(pdev, iface);

	/*
	 * Duplicate dai driver: depending on the slot masks configuration
	 * We'll change the number of channel provided by DAI stream, so dpcm
	 * channel merge can be done properly
	 */
	dai_drv = devm_kmemdup_array(dev, axg_tdm_iface_dai_drv, ARRAY_SIZE(axg_tdm_iface_dai_drv),
				     sizeof(axg_tdm_iface_dai_drv[0]), GFP_KERNEL);
	if (!dai_drv)
		return -ENOMEM;

	/* Bit clock provided on the pad */
	iface->sclk = devm_clk_get(dev, "sclk");
	if (IS_ERR(iface->sclk))
		return dev_err_probe(dev, PTR_ERR(iface->sclk), "failed to get sclk\n");

	/* Sample clock provided on the pad */
	iface->lrclk = devm_clk_get(dev, "lrclk");
	if (IS_ERR(iface->lrclk))
		return dev_err_probe(dev, PTR_ERR(iface->lrclk), "failed to get lrclk\n");

	/*
	 * mclk maybe be missing when the cpu dai is in slave mode and
	 * the codec does not require it to provide a master clock.
	 * At this point, ignore the error if mclk is missing. We'll
	 * throw an error if the cpu dai is master and mclk is missing
	 */
	iface->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(iface->mclk))
		return dev_err_probe(dev, PTR_ERR(iface->mclk), "failed to get mclk\n");

	/* With no pads, nothing outside the SoC sees which clocks it runs on */
	iface->clk_shareable = !of_property_present(dev->of_node, "pinctrl-0");
	iface->clk_rank = atomic_inc_return(&axg_tdm_clk_ranks);

	return devm_snd_soc_register_component(dev,
					&axg_tdm_iface_component_drv, dai_drv,
					ARRAY_SIZE(axg_tdm_iface_dai_drv));
}

static struct platform_driver axg_tdm_iface_pdrv = {
	.probe = axg_tdm_iface_probe,
	.driver = {
		.name = "axg-tdm-iface",
		.of_match_table = axg_tdm_iface_of_match,
	},
};
module_platform_driver(axg_tdm_iface_pdrv);

MODULE_DESCRIPTION("Amlogic AXG TDM interface driver");
MODULE_AUTHOR("Jerome Brunet <jbrunet@baylibre.com>");
MODULE_LICENSE("GPL v2");
