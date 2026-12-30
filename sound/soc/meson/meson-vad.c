// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic SM1 voice activity detector (VAD)
 *
 * Copyright (c) 2026 Libre Computer
 *
 * The SM1 VAD is its own register block of 50 words. It decimates a capture
 * source to 16 kHz, takes per-frame power and cepstral features and raises
 * a wakeup interrupt when it judges a frame to be speech. A second
 * interrupt fires on every frame. The source itself is chosen outside the
 * block, in the audio bus's EE_AUDIO_TOVAD_CTRL0. From TDM, the block
 * computes only through loopback A (source 7, see meson-loopback.c).
 *
 * Userspace sees three controls:
 *  - "VAD Switch" runs the detector, programmed as the vendor driver does;
 *  - "VAD Source" picks its input;
 *  - "Voice Activity Detected" reads 1 from a wakeup interrupt until a
 *    second has passed without one, and each change is announced with
 *    snd_ctl_notify(). The audio that triggered it is read from a capture
 *    FIFO on the same source (TODDR input 7 for loopback A).
 *
 * The bus gate (TOVAD) and the core clock are taken at probe and held until
 * unbind: a read with the bus gate off stalls the bus, so nothing can find
 * the block without its clocks.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/scmi_lc_wake_cfg.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>
#include <sound/control.h>
#include <sound/soc.h>

#include "meson-vad-coef.h"

#define VAD_TOP_CTRL0		0x000
#define  VAD_TOP_CTRL0_EN	GENMASK(31, 20)
#define  VAD_TOP_CTRL0_RUN	(BIT(31) | BIT(30) | BIT(29) | BIT(28) | \
				 BIT(27) | BIT(23) | BIT(22))
#define VAD_TOP_CTRL1		0x004
#define VAD_TOP_CTRL2		0x008
#define VAD_FIR_CTRL		0x00c
#define VAD_FIR_EMP		0x010
#define VAD_FIR_COEF(n)		(0x014 + 4 * (n))	/* 0..12 */
#define VAD_FRAME_CTRL0		0x048
#define VAD_FRAME_CTRL1		0x04c
#define VAD_FRAME_CTRL2		0x050
#define VAD_CEP_CTRL0		0x054
#define VAD_CEP_CTRL5		0x068
#define VAD_DEC_CTRL		0x06c
#define VAD_TOP_STS0		0x070
#define VAD_DEC_STS1		0x0ac
#define VAD_LUT_CTRL		0x0b0
#define  VAD_LUT_CTRL_WRITE	BIT(31)
#define VAD_LUT_WR		0x0b4
#define VAD_LUT_RD		0x0b8
#define VAD_IN_SEL0		0x0bc
#define VAD_IN_SEL1		0x0c0
#define VAD_TO_DDR		0x0c4

/* EE_AUDIO_TOVAD_CTRL0, the second register resource */
#define TOVAD_CTRL0		0x0
#define  TOVAD_ENABLE		BIT(31)
#define  TOVAD_BIT30		BIT(30)	/* the vendor sets it with enable */
#define  TOVAD_SRC		GENMASK(16, 12)

#define VAD_SRC_LOOPBACK_A	7

/* Frames (10 ms each) without a wakeup before activity reads 0 again */
#define VAD_HOLD_FRAMES		100

/* The vendor's fixed words (auge/vad_hw.c, auge/vad.c vad_set_enable()) */
static const u32 meson_vad_cep[] = {
	0x11050000, 0x0000001b, 0x00c001fd, 0x137f0000, 0x186d0000, 0x0fd00f61,
};

struct meson_vad {
	struct device *dev;
	struct regmap *map;
	struct regmap *tovad;
	struct snd_soc_component *component;
	struct work_struct notify_work;
	int irq_wakeup;
	int irq_frame;
	unsigned int src;
	bool running;
	bool wake_armed;
	atomic_t active;
	atomic_t quiet_frames;
};

/*
 * The window table is reached through ports at VAD_LUT_WR and VAD_LUT_RD.
 * The vendor driver never reads the block, and a read of a write-only
 * coefficient port stalls the bus on the SM1 resampler, so neither port is
 * read.
 */
static bool meson_vad_readable(struct device *dev, unsigned int reg)
{
	return reg != VAD_LUT_WR && reg != VAD_LUT_RD;
}

static bool meson_vad_volatile(struct device *dev, unsigned int reg)
{
	return reg >= VAD_TOP_STS0 && reg <= VAD_DEC_STS1;
}

static void meson_vad_notify(struct work_struct *work)
{
	struct meson_vad *vad = container_of(work, struct meson_vad,
					     notify_work);
	struct snd_soc_component *component = vad->component;
	struct snd_kcontrol *kctl;

	if (!component || !component->card)
		return;
	kctl = snd_soc_component_get_kcontrol(component,
					      "Voice Activity Detected");
	if (kctl)
		snd_ctl_notify(component->card->snd_card,
			       SNDRV_CTL_EVENT_MASK_VALUE, &kctl->id);
}

static irqreturn_t meson_vad_wakeup_irq(int irq, void *data)
{
	struct meson_vad *vad = data;

	atomic_set(&vad->quiet_frames, 0);
	pm_wakeup_event(vad->dev, 0);
	if (!atomic_xchg(&vad->active, 1))
		schedule_work(&vad->notify_work);
	return IRQ_HANDLED;
}

static irqreturn_t meson_vad_frame_irq(int irq, void *data)
{
	struct meson_vad *vad = data;

	if (atomic_read(&vad->active) &&
	    atomic_inc_return(&vad->quiet_frames) >= VAD_HOLD_FRAMES &&
	    atomic_xchg(&vad->active, 0))
		schedule_work(&vad->notify_work);
	return IRQ_HANDLED;
}

/* vad_set_enable(): TOVAD enable, then pulse and set TOP_CTRL0/1 */
static void meson_vad_enable(struct meson_vad *vad, bool on)
{
	regmap_update_bits(vad->tovad, TOVAD_CTRL0, TOVAD_ENABLE | TOVAD_BIT30,
			   (on ? TOVAD_ENABLE : 0) | TOVAD_BIT30);
	if (on) {
		regmap_write(vad->map, VAD_TOP_CTRL0, 0x7ff);
		regmap_write(vad->map, VAD_TOP_CTRL0, 0);
		regmap_write(vad->map, VAD_TOP_CTRL1, 0xff);
		regmap_write(vad->map, VAD_TOP_CTRL1, 0);
		regmap_update_bits(vad->map, VAD_TOP_CTRL0, VAD_TOP_CTRL0_EN,
				   VAD_TOP_CTRL0_RUN);
	} else {
		regmap_write(vad->map, VAD_TOP_CTRL0, 0);
		regmap_write(vad->map, VAD_TOP_CTRL1, 0);
	}
}

/* The vendor's vad_enable(true) sequence (auge/vad.c, auge/vad_hw.c) */
static void meson_vad_start(struct meson_vad *vad)
{
	unsigned int i;

	meson_vad_enable(vad, true);
	for (i = 0; i < ARRAY_SIZE(meson_vad_window); i++) {
		regmap_write(vad->map, VAD_LUT_WR, meson_vad_window[i]);
		regmap_write(vad->map, VAD_LUT_CTRL, VAD_LUT_CTRL_WRITE | i);
	}
	for (i = 0; i < ARRAY_SIZE(meson_vad_fir_16k); i++)
		regmap_write(vad->map, VAD_FIR_CTRL + 4 * i,
			     meson_vad_fir_16k[i]);
	regmap_write(vad->map, VAD_FRAME_CTRL0, 0x81010000);
	regmap_write(vad->map, VAD_FRAME_CTRL1, 0x00000d65);
	regmap_write(vad->map, VAD_FRAME_CTRL2, 0xd00103ff);
	for (i = 0; i < ARRAY_SIZE(meson_vad_cep); i++)
		regmap_write(vad->map, VAD_CEP_CTRL0 + 4 * i, meson_vad_cep[i]);
	regmap_write(vad->map, VAD_DEC_CTRL, 0x10030001);
	regmap_update_bits(vad->tovad, TOVAD_CTRL0, TOVAD_SRC,
			   FIELD_PREP(TOVAD_SRC, vad->src));
	regmap_write(vad->map, VAD_IN_SEL0, 1);
	regmap_write(vad->map, VAD_IN_SEL1, 2);
	regmap_write(vad->map, VAD_TO_DDR, 0xa0000719);
	meson_vad_enable(vad, false);
	meson_vad_enable(vad, true);
}

static void meson_vad_stop(struct meson_vad *vad)
{
	meson_vad_enable(vad, false);
	atomic_set(&vad->quiet_frames, 0);
	if (atomic_xchg(&vad->active, 0))
		schedule_work(&vad->notify_work);
}

static int meson_vad_switch_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct meson_vad *vad = snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = vad->running;
	return 0;
}

static int meson_vad_switch_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct meson_vad *vad = snd_soc_component_get_drvdata(component);
	bool on = ucontrol->value.integer.value[0];

	if (on == vad->running)
		return 0;
	if (on)
		meson_vad_start(vad);
	else
		meson_vad_stop(vad);
	vad->running = on;
	return 1;
}

static const char * const meson_vad_src_texts[] = {
	"TDMIN_A", "TDMIN_B", "TDMIN_C", "SPDIFIN", "PDMIN", "LOOPBACK_B",
	"TDMIN_LB", "LOOPBACK_A",
};

static int meson_vad_src_info(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_info *uinfo)
{
	return snd_ctl_enum_info(uinfo, 1, ARRAY_SIZE(meson_vad_src_texts),
				 meson_vad_src_texts);
}

static int meson_vad_src_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct meson_vad *vad = snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = vad->src;
	return 0;
}

/* Takes effect at the next start */
static int meson_vad_src_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct meson_vad *vad = snd_soc_component_get_drvdata(component);
	unsigned int src = ucontrol->value.enumerated.item[0];

	if (src >= ARRAY_SIZE(meson_vad_src_texts))
		return -EINVAL;
	if (src == vad->src)
		return 0;
	vad->src = src;
	return 1;
}

static int meson_vad_active_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct meson_vad *vad = snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = atomic_read(&vad->active);
	return 0;
}

static const struct snd_kcontrol_new meson_vad_controls[] = {
	SOC_SINGLE_BOOL_EXT("VAD Switch", 0, meson_vad_switch_get,
			    meson_vad_switch_put),
	{
		.iface	= SNDRV_CTL_ELEM_IFACE_MIXER,
		.name	= "VAD Source",
		.info	= meson_vad_src_info,
		.get	= meson_vad_src_get,
		.put	= meson_vad_src_put,
	},
	{
		.iface	= SNDRV_CTL_ELEM_IFACE_MIXER,
		.name	= "Voice Activity Detected",
		.access	= SNDRV_CTL_ELEM_ACCESS_READ |
			  SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info	= snd_ctl_boolean_mono_info,
		.get	= meson_vad_active_get,
	},
};

static int meson_vad_component_probe(struct snd_soc_component *component)
{
	struct meson_vad *vad = snd_soc_component_get_drvdata(component);

	vad->component = component;
	return 0;
}

static void meson_vad_component_remove(struct snd_soc_component *component)
{
	struct meson_vad *vad = snd_soc_component_get_drvdata(component);

	if (vad->running) {
		meson_vad_stop(vad);
		vad->running = false;
	}
	cancel_work_sync(&vad->notify_work);
	vad->component = NULL;
}

static const struct snd_soc_component_driver meson_vad_component_drv = {
	.probe		= meson_vad_component_probe,
	.remove		= meson_vad_component_remove,
	.controls	= meson_vad_controls,
	.num_controls	= ARRAY_SIZE(meson_vad_controls),
};

/*
 * The block keeps its clocks through system suspend. If it is running and
 * may wake the system, its wakeup interrupt is armed. Its input must keep
 * running too: the card's links on that path carry "amlogic,ignore-suspend".
 *
 * s2idle needs nothing more. A suspend to RAM (`echo mem`) ends in the open
 * SC, whose sleep puts DRAM into self-refresh, which would starve the VAD's
 * DRAM-fed input; asking it to listen keeps DRAM refreshing for that one
 * sleep and makes the SC wake on the VAD. An SC without the VAD messages
 * answers -EOPNOTSUPP (or there is none: -ENODEV), and the sleep is as before.
 */
static int meson_vad_suspend(struct device *dev)
{
	struct meson_vad *vad = dev_get_drvdata(dev);
	int ret;

	if (vad->running && device_may_wakeup(dev) &&
	    !enable_irq_wake(vad->irq_wakeup))
		vad->wake_armed = true;

	if (vad->wake_armed && pm_suspend_target_state == PM_SUSPEND_MEM) {
		ret = lc_scmi_vad_wake_set(SCMI_LC_WAKE_CFG_VAD_LISTEN);
		if (ret && ret != -ENODEV && ret != -EOPNOTSUPP)
			dev_warn(dev, "SC did not take the VAD wake: %d\n", ret);
	}
	return 0;
}

static int meson_vad_resume(struct device *dev)
{
	struct meson_vad *vad = dev_get_drvdata(dev);

	if (vad->wake_armed) {
		disable_irq_wake(vad->irq_wakeup);
		vad->wake_armed = false;
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(meson_vad_pm_ops, meson_vad_suspend,
				meson_vad_resume);

static const struct regmap_config meson_vad_regmap_cfg = {
	.name		= "vad",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= VAD_TO_DDR,
	.readable_reg	= meson_vad_readable,
	.volatile_reg	= meson_vad_volatile,
	.cache_type	= REGCACHE_NONE,
};

static const struct regmap_config meson_vad_tovad_regmap_cfg = {
	.name		= "tovad",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= TOVAD_CTRL0,
};

static void meson_vad_cancel_work(void *data)
{
	struct meson_vad *vad = data;

	cancel_work_sync(&vad->notify_work);
}

static int meson_vad_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct meson_vad *vad;
	struct clk *clk;
	void __iomem *regs;
	int ret;

	vad = devm_kzalloc(dev, sizeof(*vad), GFP_KERNEL);
	if (!vad)
		return -ENOMEM;
	vad->dev = dev;
	vad->src = VAD_SRC_LOOPBACK_A;
	INIT_WORK(&vad->notify_work, meson_vad_notify);
	platform_set_drvdata(pdev, vad);

	/* Held until unbind: see the top of this file */
	clk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get pclk\n");
	clk = devm_clk_get_enabled(dev, "vad");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get vad clock\n");

	regs = devm_platform_ioremap_resource_byname(pdev, "vad");
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	vad->map = devm_regmap_init_mmio(dev, regs, &meson_vad_regmap_cfg);
	if (IS_ERR(vad->map))
		return dev_err_probe(dev, PTR_ERR(vad->map),
				     "failed to init regmap\n");

	regs = devm_platform_ioremap_resource_byname(pdev, "tovad");
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	vad->tovad = devm_regmap_init_mmio(dev, regs,
					   &meson_vad_tovad_regmap_cfg);
	if (IS_ERR(vad->tovad))
		return dev_err_probe(dev, PTR_ERR(vad->tovad),
				     "failed to init tovad regmap\n");

	/* Off until "VAD Switch" */
	meson_vad_enable(vad, false);

	/* Runs after both interrupts are freed: nothing can queue it again */
	ret = devm_add_action_or_reset(dev, meson_vad_cancel_work, vad);
	if (ret)
		return ret;

	vad->irq_wakeup = platform_get_irq_byname(pdev, "wakeup");
	if (vad->irq_wakeup < 0)
		return vad->irq_wakeup;
	vad->irq_frame = platform_get_irq_byname(pdev, "frame");
	if (vad->irq_frame < 0)
		return vad->irq_frame;

	ret = devm_request_irq(dev, vad->irq_wakeup, meson_vad_wakeup_irq, 0,
			       "meson-vad-wakeup", vad);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request wakeup irq\n");
	ret = devm_request_irq(dev, vad->irq_frame, meson_vad_frame_irq, 0,
			       "meson-vad-frame", vad);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request frame irq\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init wakeup\n");

	return devm_snd_soc_register_component(dev, &meson_vad_component_drv,
					       NULL, 0);
}

static const struct of_device_id meson_vad_of_match[] = {
	{ .compatible = "amlogic,sm1-vad" },
	{}
};
MODULE_DEVICE_TABLE(of, meson_vad_of_match);

static struct platform_driver meson_vad_pdrv = {
	.probe = meson_vad_probe,
	.driver = {
		.name = "meson-vad",
		.of_match_table = meson_vad_of_match,
		.pm = pm_sleep_ptr(&meson_vad_pm_ops),
	},
};
module_platform_driver(meson_vad_pdrv);

MODULE_DESCRIPTION("Amlogic SM1 voice activity detector");
MODULE_LICENSE("GPL");
