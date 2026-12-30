// SPDX-License-Identifier: GPL-2.0
//
// Copyright (c) 2020 BayLibre, SAS.
// Author: Jerome Brunet <jbrunet@baylibre.com>

#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "meson-card.h"

#define MESON_CARD_JACK_DEBOUNCE_MS	150

struct meson_card_jack {
	struct snd_soc_jack jack;
	struct delayed_work work;
	struct gpio_desc *gpiod;
	int irq;
};

int meson_card_i2s_set_sysclk(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params,
			      unsigned int mclk_fs)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai;
	unsigned int mclk;
	int ret, i;

	if (!mclk_fs)
		return 0;

	mclk = params_rate(params) * mclk_fs;

	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		ret = snd_soc_dai_set_sysclk(codec_dai, 0, mclk,
					     SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}

	ret = snd_soc_dai_set_sysclk(snd_soc_rtd_to_cpu(rtd, 0), 0, mclk,
				     SND_SOC_CLOCK_OUT);
	if (ret && ret != -ENOTSUPP)
		return ret;

	return 0;
}
EXPORT_SYMBOL_GPL(meson_card_i2s_set_sysclk);

int meson_card_reallocate_links(struct snd_soc_card *card,
				unsigned int num_links)
{
	struct meson_card *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_dai_link *links;
	void **ldata;

	links = krealloc(priv->card.dai_link,
			 num_links * sizeof(*priv->card.dai_link),
			 GFP_KERNEL | __GFP_ZERO);
	if (!links)
		return -ENOMEM;

	priv->card.dai_link = links;
	priv->card.num_links = num_links;

	ldata = krealloc(priv->link_data,
			 num_links * sizeof(*priv->link_data),
			 GFP_KERNEL | __GFP_ZERO);
	/* meson_card_clean_references() will free the links on this error path */
	if (!ldata)
		return -ENOMEM;

	priv->link_data = ldata;
	return 0;
}
EXPORT_SYMBOL_GPL(meson_card_reallocate_links);

int meson_card_parse_dai(struct snd_soc_card *card,
			 struct device_node *node,
			 struct snd_soc_dai_link_component *dlc)
{
	struct device *dev = card->dev;
	int ret;

	if (!dlc || !node)
		return -EINVAL;

	ret = snd_soc_of_get_dlc(node, NULL, dlc, 0);
	if (ret)
		return dev_err_probe(dev, ret, "can't parse dai\n");

	return ret;
}
EXPORT_SYMBOL_GPL(meson_card_parse_dai);

static int meson_card_set_link_name(struct snd_soc_card *card,
				    struct snd_soc_dai_link *link,
				    struct device_node *node,
				    const char *prefix)
{
	struct device *dev = card->dev;
	char *name = devm_kasprintf(dev, GFP_KERNEL, "%s.%s",
				    prefix, node->full_name);
	if (!name)
		return -ENOMEM;

	link->name = name;
	link->stream_name = name;

	return 0;
}

unsigned int meson_card_parse_daifmt(struct device_node *node,
				     struct device_node *cpu_node)
{
	struct device_node *bitclkmaster = NULL;
	struct device_node *framemaster = NULL;
	unsigned int daifmt;

	daifmt = snd_soc_daifmt_parse_format(node, NULL);

	snd_soc_daifmt_parse_clock_provider_as_phandle(node, NULL, &bitclkmaster, &framemaster);

	/* If no master is provided, default to cpu master */
	if (!bitclkmaster || bitclkmaster == cpu_node) {
		daifmt |= (!framemaster || framemaster == cpu_node) ?
			SND_SOC_DAIFMT_CBC_CFC : SND_SOC_DAIFMT_CBC_CFP;
	} else {
		daifmt |= (!framemaster || framemaster == cpu_node) ?
			SND_SOC_DAIFMT_CBP_CFC : SND_SOC_DAIFMT_CBP_CFP;
	}

	of_node_put(bitclkmaster);
	of_node_put(framemaster);

	return daifmt;
}
EXPORT_SYMBOL_GPL(meson_card_parse_daifmt);

int meson_card_set_be_link(struct snd_soc_card *card,
			   struct snd_soc_dai_link *link,
			   struct device_node *node)
{
	struct snd_soc_dai_link_component *codec;
	struct device *dev = card->dev;
	int ret, num_codecs;

	num_codecs = of_get_available_child_count(node);
	if (!num_codecs) {
		dev_err(dev, "be link %s has no codec\n",
			node->full_name);
		return -EINVAL;
	}

	codec = devm_kzalloc_objs(dev, *codec, num_codecs);
	if (!codec)
		return -ENOMEM;

	link->codecs = codec;
	link->num_codecs = num_codecs;

	for_each_available_child_of_node_scoped(node, np) {
		ret = meson_card_parse_dai(card, np, codec);
		if (ret)
			return ret;

		codec++;
	}

	ret = meson_card_set_link_name(card, link, node, "be");
	if (ret)
		dev_err(dev, "error setting %pOFn link name\n", node);

	return ret;
}
EXPORT_SYMBOL_GPL(meson_card_set_be_link);

int meson_card_set_fe_link(struct snd_soc_card *card,
			   struct snd_soc_dai_link *link,
			   struct device_node *node,
			   bool is_playback)
{
	link->codecs = &snd_soc_dummy_dlc;
	link->num_codecs = 1;

	link->dynamic = 1;
	link->dpcm_merged_format = 1;
	link->dpcm_merged_chan = 1;
	link->dpcm_merged_rate = 1;

	if (is_playback)
		link->playback_only = 1;
	else
		link->capture_only = 1;

	return meson_card_set_link_name(card, link, node, "fe");
}
EXPORT_SYMBOL_GPL(meson_card_set_fe_link);

static int meson_card_add_links(struct snd_soc_card *card)
{
	struct meson_card *priv = snd_soc_card_get_drvdata(card);
	struct device *dev = card->dev;
	struct device_node *node = dev->of_node;
	int num, i, ret;

	num = of_get_available_child_count(node);
	if (!num) {
		dev_err(dev, "card has no links\n");
		return -EINVAL;
	}

	ret = meson_card_reallocate_links(card, num);
	if (ret)
		return ret;

	i = 0;
	for_each_available_child_of_node_scoped(node, np) {
		int first = i;

		ret = priv->match_data->add_link(card, np, &i);
		if (ret)
			return ret;

		/*
		 * A link the board keeps running through system suspend, such
		 * as the path feeding a wake-on-voice detector. add_link() may
		 * have added more than one link for this node (a TDM loopback).
		 */
		if (of_property_read_bool(np, "amlogic,ignore-suspend"))
			for (; first <= i; first++)
				card->dai_link[first].ignore_suspend = 1;

		i++;
	}

	return 0;
}

/*
 * DAPM drops an active DAI widget from its path at suspend unless the
 * widget itself ignores suspend, so a link that ignores suspend needs its
 * DAI widgets marked as well. So does a signal generator that feeds such a
 * widget from inside its component: the source end of a TDM loopback is
 * the interface's "Playback Signal".
 */
static void meson_card_keep_dai_widget(struct snd_soc_dapm_widget *w)
{
	struct snd_soc_dapm_path *p;

	w->ignore_suspend = 1;
	snd_soc_dapm_widget_for_each_source_path(w, p)
		if (p->source->id == snd_soc_dapm_siggen)
			p->source->ignore_suspend = 1;
}

/*
 * snd_soc_jack_add_gpios() needs an interrupt from the GPIO controller. The
 * pin controller of the newer SoCs has none to give: there the device tree
 * names the line of the separate GPIO interrupt controller.
 */
static int meson_card_parse_jack(struct meson_card *priv,
				 struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct meson_card_jack *jack;
	struct gpio_desc *gpiod;

	gpiod = devm_gpiod_get_optional(dev, "hp-det", GPIOD_IN);
	if (IS_ERR(gpiod))
		return dev_err_probe(dev, PTR_ERR(gpiod),
				     "failed to get the hp-det gpio\n");
	if (!gpiod)
		return 0;

	jack = devm_kzalloc_obj(dev, *jack);
	if (!jack)
		return -ENOMEM;

	jack->gpiod = gpiod;
	jack->irq = platform_get_irq_optional(pdev, 0);
	if (jack->irq == -ENXIO)
		jack->irq = gpiod_to_irq(gpiod);
	if (jack->irq < 0)
		return dev_err_probe(dev, jack->irq,
				     "no interrupt for the hp-det gpio\n");

	priv->jack = jack;

	return 0;
}

static void meson_card_jack_work(struct work_struct *work)
{
	struct meson_card_jack *jack =
		container_of(work, struct meson_card_jack, work.work);
	int ret = gpiod_get_value_cansleep(jack->gpiod);

	if (ret < 0)
		return;

	snd_soc_jack_report(&jack->jack, ret ? SND_JACK_HEADPHONE : 0,
			    SND_JACK_HEADPHONE);
}

static irqreturn_t meson_card_jack_irq(int irq, void *data)
{
	struct meson_card_jack *jack = data;

	mod_delayed_work(system_power_efficient_wq, &jack->work,
			 msecs_to_jiffies(MESON_CARD_JACK_DEBOUNCE_MS));

	return IRQ_HANDLED;
}

/*
 * The jack has no DAPM pins: it only tells user space about the plug. If the
 * switch is misread, sound still plays.
 */
static int meson_card_jack_init(struct snd_soc_card *card)
{
	struct meson_card *priv = snd_soc_card_get_drvdata(card);
	struct meson_card_jack *jack = priv->jack;
	int ret;

	if (!jack)
		return 0;

	ret = snd_soc_card_jack_new(card, "Headphone", SND_JACK_HEADPHONE,
				    &jack->jack);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&jack->work, meson_card_jack_work);

	ret = request_any_context_irq(jack->irq, meson_card_jack_irq,
				      IRQF_TRIGGER_RISING |
				      IRQF_TRIGGER_FALLING,
				      "headphone-detect", jack);
	if (ret < 0)
		return dev_err_probe(card->dev, ret,
				     "failed to request the hp-det interrupt\n");

	/* Report the state at boot */
	schedule_delayed_work(&jack->work, 0);

	return 0;
}

static int meson_card_unbind(struct snd_soc_card *card)
{
	struct meson_card *priv = snd_soc_card_get_drvdata(card);

	if (priv->jack) {
		free_irq(priv->jack->irq, priv->jack);
		cancel_delayed_work_sync(&priv->jack->work);
	}

	return 0;
}

/* The plug may have changed while the interrupt was off */
static int meson_card_resume_post(struct snd_soc_card *card)
{
	struct meson_card *priv = snd_soc_card_get_drvdata(card);

	if (priv->jack)
		mod_delayed_work(system_power_efficient_wq, &priv->jack->work,
				 msecs_to_jiffies(MESON_CARD_JACK_DEBOUNCE_MS));

	return 0;
}

static int meson_card_late_probe(struct snd_soc_card *card)
{
	struct device_node *node = card->dev->of_node;
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dapm_widget *w;
	struct snd_soc_dai *dai;
	const char *name;
	int i, stream, n, ret;

	/*
	 * Card-level widgets (from "audio-widgets") that stay powered
	 * through suspend: an endpoint without ignore_suspend drops its path
	 * at suspend even when every link on the path ignores suspend.
	 */
	n = of_property_count_strings(node, "amlogic,ignore-suspend-widgets");
	for (i = 0; i < n; i++) {
		ret = of_property_read_string_index(node,
				"amlogic,ignore-suspend-widgets", i, &name);
		if (ret)
			return ret;
		ret = snd_soc_dapm_ignore_suspend(snd_soc_card_to_dapm(card),
						  name);
		if (ret)
			return dev_err_probe(card->dev, ret,
					     "no widget %s to keep in suspend\n",
					     name);
	}

	for_each_card_rtds(card, rtd) {
		if (!rtd->dai_link->ignore_suspend)
			continue;

		for_each_rtd_dais(rtd, i, dai)
			for_each_pcm_streams(stream) {
				w = snd_soc_dai_get_widget(dai, stream);
				if (w)
					meson_card_keep_dai_widget(w);
			}
	}

	return meson_card_jack_init(card);
}

static int meson_card_parse_of_optional(struct snd_soc_card *card,
					const char *propname,
					int (*func)(struct snd_soc_card *c,
						    const char *p))
{
	struct device *dev = card->dev;

	/* If property is not provided, don't fail ... */
	if (!of_property_present(dev->of_node, propname))
		return 0;

	/* ... but do fail if it is provided and the parsing fails */
	return func(card, propname);
}

static void meson_card_clean_references(struct meson_card *priv)
{
	struct snd_soc_card *card = &priv->card;
	struct snd_soc_dai_link *link;
	struct snd_soc_dai_link_component *codec;
	struct snd_soc_aux_dev *aux;
	int i, j;

	if (card->dai_link) {
		for_each_card_prelinks(card, i, link) {
			if (link->cpus)
				of_node_put(link->cpus->of_node);
			for_each_link_codecs(link, j, codec)
				of_node_put(codec->of_node);
		}
	}

	if (card->aux_dev) {
		for_each_card_pre_auxs(card, i, aux)
			of_node_put(aux->dlc.of_node);
	}

	kfree(card->dai_link);
	kfree(priv->link_data);
}

int meson_card_probe(struct platform_device *pdev)
{
	const struct meson_card_match_data *data;
	struct device *dev = &pdev->dev;
	struct meson_card *priv;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data) {
		dev_err(dev, "failed to match device\n");
		return -ENODEV;
	}

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	snd_soc_card_set_drvdata(&priv->card, priv);

	priv->card.owner = THIS_MODULE;
	priv->card.dev = dev;
	priv->card.driver_name = dev->driver->name;
	priv->card.late_probe = meson_card_late_probe;
	priv->card.remove = meson_card_unbind;
	priv->card.resume_post = meson_card_resume_post;
	priv->match_data = data;

	ret = snd_soc_of_parse_card_name(&priv->card, "model");
	if (ret < 0)
		return ret;

	ret = meson_card_parse_of_optional(&priv->card, "audio-routing",
					   snd_soc_of_parse_audio_routing);
	if (ret) {
		dev_err(dev, "error while parsing routing\n");
		return ret;
	}

	ret = meson_card_parse_of_optional(&priv->card, "audio-widgets",
					   snd_soc_of_parse_audio_simple_widgets);
	if (ret) {
		dev_err(dev, "error while parsing widgets\n");
		return ret;
	}

	ret = meson_card_parse_jack(priv, pdev);
	if (ret)
		return ret;

	ret = meson_card_add_links(&priv->card);
	if (ret)
		goto out_err;

	ret = snd_soc_of_parse_aux_devs(&priv->card, "audio-aux-devs");
	if (ret)
		goto out_err;

	/*
	 * Not devm: the card must be unregistered before
	 * meson_card_clean_references() frees the links it was bound with,
	 * and devres would unregister it only after .remove returns.
	 */
	ret = snd_soc_register_card(&priv->card);
	if (ret)
		goto out_err;

	return 0;

out_err:
	meson_card_clean_references(priv);
	return ret;
}
EXPORT_SYMBOL_GPL(meson_card_probe);

void meson_card_remove(struct platform_device *pdev)
{
	/* snd_soc_register_card() replaced the drvdata with the card */
	struct snd_soc_card *card = platform_get_drvdata(pdev);
	struct meson_card *priv = snd_soc_card_get_drvdata(card);

	snd_soc_unregister_card(card);
	meson_card_clean_references(priv);
}
EXPORT_SYMBOL_GPL(meson_card_remove);

MODULE_DESCRIPTION("Amlogic Sound Card Utils");
MODULE_AUTHOR("Jerome Brunet <jbrunet@baylibre.com>");
MODULE_LICENSE("GPL v2");
