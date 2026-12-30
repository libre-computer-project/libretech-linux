// SPDX-License-Identifier: GPL-2.0
//
// Amlogic G12A/G12B and SM1 audio effect (AED) block: EQ and DRC on the
// playback path.
//
// The G12A/G12B block (the vendor's "G12X" layout) runs from its
// peripheral clock alone; SM1 adds a processing clock.
//
// The peripheral clock (the AED's gate in the audio clock controller) is
// held for as long as the device is bound. Turning that gate off can hang
// an S905D3 outright, inside the write that clears it (seen when an
// Android boot runtime-suspends the block at probe), and the vendor
// driver never turns it off either. Runtime PM gates only the processing
// clock. While the device is suspended the regmap stays cache-only, and
// the cache is written back on resume.
//
// On SM1 the block sits between a playback FIFO and a TDM output. It is a
// codec DAI on that TDM interface's back-end link: hw_params tells it the
// sample format the FIFO delivers, and prepare starts it, ahead of the
// FIFO and TDMOUT as the vendor driver orders them. The
// route also takes a bit in the FIFO (FRDDR CTRL2 bit 3) and one in the
// TDM output (TDMOUT CTRL1 bit 31); those drivers own them as switches.
// G12A/G12B take the same place with the G12X registers, and without the
// FIFO bit.
// The filter chain is a bytes control in the audio-pp chain format.

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "meson-aed-coef.h"

#define AED_AUTOSUSPEND_MS	100

/* Version 3 (SM1) register layout, byte offsets */
#define AED_COEF_RAM_CNTL	0x000
#define  AED_COEF_RAM_WRITE	(BIT(1) | BIT(0))
#define AED_COEF_RAM_DATA	0x004
#define AED_EQ_EN		0x008
#define AED_EQ_TAP_CNTL		0x00c
#define  AED_EQ1_TAPS		GENMASK(4, 0)
#define  AED_EQ2_TAPS		GENMASK(9, 5)
/*
 * Volume: the master in 0.125 dB steps (bits 23:16), each channel in
 * 0.5 dB steps (15:8, 7:0), larger values quieter; 0xc0 and 0x30 are
 * 0 dB. Measured on an S905D3 through the applied-gain registers. The
 * reset value mutes the master.
 *
 * The block clips after the mixer and before the volume stages, and at
 * 0 dB each stage applies 0x3ffff where unity is 0x40000: its output
 * then stops 64 codes short of full scale at 24 bits. The master at
 * +4 dB and the channels at -4 dB apply 0x656f0 and 0x28619, a product
 * of 1 + 1.1e-7, so the block's unity has the master at +4 dB and the
 * channels at -4 dB, and the first biquad cancels the small excess.
 */
#define AED_EQ_VOLUME		0x010
#define  AED_VOLUME_UNITY	0x00a03838
#define  AED_VOLUME_UNITY_GAIN	(0x656f0ULL * 0x28619ULL)	/* Q36 */
#define AED_EQ_VOLUME_SLEW_CNT	0x014
#define AED_MUTE		0x018
#define AED_MIX0_LL		0x18c
#define AED_MIX0_RL		0x190
#define AED_MIX0_LR		0x194
#define AED_MIX0_RR		0x198
#define  AED_MIX_UNITY		0x40000
#define AED_CLIP_THD		0x19c
#define AED_DC_EN		0x14c
#define AED_ED_CNTL		0x148
#define AED_TOP_CTL		0x20c
#define  AED_TOP_EN		BIT(0)
#define  AED_TOP_EN_CORE	GENMASK(2, 1)
#define  AED_TOP_FIFO_ID	GENMASK(4, 3)
#define  AED_TOP_MSB		GENMASK(10, 6)
#define  AED_TOP_TYPE		GENMASK(13, 11)
#define  AED_TOP_START		BIT(31)
#define AED_TOP_CTL1		0x210
#define  AED_TOP1_CH_NUM	GENMASK(3, 0)
#define  AED_TOP1_BITS_4_5	(BIT(5) | BIT(4))
#define  AED_TOP1_LANE_LO	GENMASK(19, 16)
#define  AED_TOP1_LANE_HI	GENMASK(23, 20)
#define AED_TOP_CTL2		0x214
#define  AED_TOP2_REQ_SEL0	GENMASK(2, 0)
#define  AED_TOP2_REQ_EN0	BIT(3)
#define  AED_TOP2_CH_NUM	GENMASK(19, 12)
#define AED_TOP_ST		0x218

/*
 * The multiband DRC (auge/regs.h:931-981): the control, then one block of
 * ten words per band from 0x0d0: the RMS, release and attack one-pole
 * pairs, THD, K, and the band's gain and offset (band 0 has gain first,
 * bands 1 and 2 offset first). The vendor sets bits 0-5 and clears bit
 * 16 (auge/effects_hw_v2.c:252-256).
 */
#define AED_DRC_CNTL		0x01c	/* the full-band DRC, kept off */
#define  AED_DRC_EN		BIT(0)
#define AED_MDRC_CNTL		0x0cc
#define  AED_MDRC_BANDS		GENMASK(5, 0)
#define  AED_MDRC_EN		BIT(8)
#define  AED_MDRC_BIT16		BIT(16)
#define AED_MDRC_BAND(n)	(0x0d0 + 0x28 * (n))
#define  AED_MDRC_RMS		0x00
#define  AED_MDRC_RELEASE	0x08
#define  AED_MDRC_ATTACK	0x10
#define  AED_MDRC_THD		0x18
#define  AED_MDRC_K		0x1c
#define AED_MDRC_GAIN(n)	(AED_MDRC_BAND(n) + ((n) ? 0x24 : 0x20))
#define AED_MDRC_OFFSET(n)	(AED_MDRC_BAND(n) + ((n) ? 0x20 : 0x24))
#define  AED_MDRC_UNITY		0x40000

/*
 * SM1 noise detector (EE_AED_ND_*, auge/effects_hw_v2.c:220-238):
 * 15 registers from 0x150 to 0x188, absent on G12X.
 */
#define AED_ND_LOW_THD		0x150
#define AED_ND_HIGH_THD		0x154
#define AED_ND_CNT_THD		0x158
#define AED_ND_SUM_NUM		0x15c
#define AED_ND_CZ_NUM		0x160
#define AED_ND_SUM_THD0		0x164
#define AED_ND_SUM_THD1		0x168
#define AED_ND_CZ_THD0		0x16c
#define AED_ND_CZ_THD1		0x170
#define AED_ND_COND_CNTL	0x174
#define AED_ND_RELEASE_COEF0	0x178
#define AED_ND_RELEASE_COEF1	0x17c
#define AED_ND_ATTACK_COEF0	0x180
#define AED_ND_ATTACK_COEF1	0x184
#define AED_ND_CNTL		0x188
#define  AED_ND_EN		BIT(0)
#define  AED_ND_CH_EN		GENMASK(2, 1)

/*
 * The G12X layout (G12A/G12B, the vendor's version 1: auge/regs.h:737-875,
 * auge/effects_hw.c). The EQ is 10 biquads per channel as plain
 * registers, b0 b1 b2 a1 a2 each, channel 0 first; there is no
 * coefficient RAM, crossover or multiband DRC. TOP_CTL has the SM1 format
 * fields at the same bits, the FIFO id at 5:4, the lane mask at 17:14 and
 * the channel mask at 25:18; the request select is its own register.
 */
#define AED_G12X_EQ_COEF(n)	(4 * (n))
#define AED_G12X_EQ_EN		0x190
#define AED_G12X_EQ_VOLUME	0x194
#define  AED_G12X_VOLUME_0DB	0x00c03030	/* auge/effects.c:264 */
#define AED_G12X_EQ_VOLUME_SLEW	0x198
#define AED_G12X_MUTE		0x19c
#define AED_G12X_DRC_EN		0x1a0
/* AE AA AD, then their 1M words (auge/regs.h:842-847) */
#define AED_G12X_DRC_TIME(n)	(0x1a4 + 4 * (n))
/* OFFSET0 OFFSET1 THD0 THD1 K0 K1 (auge/regs.h:848-853) */
#define AED_G12X_DRC_TKO(n)	(0x1bc + 4 * (n))
#define AED_G12X_NG_CTL		0x1e4
#define  AED_G12X_NG_OFF	(3U << 30)
#define AED_G12X_ED_CTL		0x1e8
#define AED_G12X_TOP_CTL	0x220
#define  AED_G12X_TOP_FIFO_ID	GENMASK(5, 4)
#define  AED_G12X_TOP_LANES	GENMASK(17, 14)
#define  AED_G12X_TOP_CHANNELS	GENMASK(25, 18)
#define AED_G12X_REQ_CTL	0x224
#define  AED_G12X_REQ_SEL0	GENMASK(2, 0)
#define  AED_G12X_REQ_EN0	BIT(3)

/* Coefficient RAM, in words: DC cut, 20 biquads per channel, crossover */
#define AED_RAM_EQ		5
#define AED_RAM_XOVER		205

/*
 * A chain: the header and up to 40 biquad stages, two channels apart,
 * plus a two-split crossover and three band DRCs
 */
#define AED_CHAIN_MAX		(AUDIOPP_CHAIN_HDR + 2 * MESON_AED_BIQUADS * \
				 (AUDIOPP_STAGE_HDR + AUDIOPP_BIQUAD_STAGE) + \
				 AUDIOPP_STAGE_HDR + 2 * AUDIOPP_XOVER_STAGE + \
				 MESON_AED_BANDS * (AUDIOPP_STAGE_HDR + \
						    AUDIOPP_DRC_STAGE))

struct meson_aed_data {
	/* byte offset of the last register */
	unsigned int max_register;
	bool has_eqdrc_clk;
	/* the data path, its DAI and its controls */
	bool has_data_path;
	/* the G12X register layout, not version 3's */
	bool g12x;
	const struct audiopp_chain_caps *caps;
	const struct snd_soc_component_driver *component;
};

struct meson_aed {
	struct device *dev;
	const struct meson_aed_data *data;
	struct regmap *map;
	struct clk *pclk;
	struct clk *eqdrc;

	/*
	 * The chain as written by userspace, and its coefficient image at
	 * the stream's rate. rate is 0 while no stream is set up.
	 */
	struct mutex chain_lock;
	u8 chain[AED_CHAIN_MAX];
	unsigned int chain_len;
	struct meson_aed_chain coefs;
	unsigned int rate;

	/*
	 * "AED Switch": whether a stream goes through the block. Off, the
	 * block issues no requests, so the FIFO feeds TDMOUT alone (bypass,
	 * with the FRDDR and TDMOUT switches off), and the link takes any
	 * stream shape. It is read at hw_params into active, which prepare
	 * uses.
	 */
	bool enabled;
	bool active;
	bool nd_enabled;

	/*
	 * The block is started (TOP_EN set) and holds a runtime PM reference.
	 * A start resets the volume stage's applied gain to 0, and the gain
	 * then ramps to unity over the first samples through the block, some
	 * 1000 frames at a slew count of 1 (it needs samples, and a count of
	 * 0 holds it at 0). So the block is started once and kept running
	 * across streams, and restarted only to take a new configuration:
	 * the fade comes once, not with every stream. fmt and live are the
	 * TOP_CTL format and the coefficient image it runs with. Under
	 * chain_lock.
	 */
	bool running;
	unsigned int fmt;
	unsigned int live_fmt;
	struct meson_aed_chain live;
};

static bool meson_aed_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case AED_COEF_RAM_CNTL:
	case AED_COEF_RAM_DATA:
	case AED_TOP_ST:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config meson_aed_regmap_cfg = {
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.cache_type	= REGCACHE_FLAT,
};

/*
 * The coefficient image of @chain (or of no chain, the identity) at
 * @rate: the chain keeps its physical units and is recomputed for the
 * rate the stream runs at. The caller holds chain_lock.
 */
static int meson_aed_chain_at(struct meson_aed *aed, const u8 *chain,
			      unsigned int len, unsigned int rate,
			      struct meson_aed_chain *out)
{
	u8 *buf;
	int ret;

	if (!len) {
		static const u8 empty[AUDIOPP_CHAIN_HDR] = {
			0x41, 0x45, 0x43, 0x48, 0x01, 0x00, 0x00, 0x00,
			0x80, 0xbb, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
		};

		return meson_aed_chain_parse_caps(empty, sizeof(empty),
						  aed->data->caps, out);
	}

	buf = kmemdup(chain, len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf[8] = rate;
	buf[9] = rate >> 8;
	buf[10] = rate >> 16;
	buf[11] = rate >> 24;
	ret = meson_aed_chain_parse_caps(buf, len, aed->data->caps, out);
	kfree(buf);

	return ret;
}

/*
 * A numerator coefficient of each channel's first biquad, scaled by the
 * inverse of the volume stages' gain at AED_VOLUME_UNITY and rounded:
 * the identity's b0, 0x800000, becomes 0x7fffff. The factor is under 1,
 * so nothing is boosted ahead of the block's clip. On an S905D3 the
 * identity then kept every sample of a full-scale PRBS, full scale
 * included, within one LSB at 24 bits.
 */
static s32 meson_aed_volume_comp(s32 b)
{
	u64 m = b < 0 ? -(s64)b : b;

	m = div64_u64((m << 36) + AED_VOLUME_UNITY_GAIN / 2,
		      AED_VOLUME_UNITY_GAIN);

	return b < 0 ? -(s64)m : m;
}

static void meson_aed_ram_word(struct meson_aed *aed, unsigned int addr,
			       s32 v)
{
	regmap_write(aed->map, AED_COEF_RAM_DATA, v & MESON_AED_COEF_MASK);
	regmap_write(aed->map, AED_COEF_RAM_CNTL, addr << 2 | AED_COEF_RAM_WRITE);
}

/*
 * Both channels' 20 biquads and the crossover's four filters into the
 * coefficient RAM; the device is up
 */
static void meson_aed_write_ram(struct meson_aed *aed,
				const struct meson_aed_chain *c)
{
	unsigned int ch, bq, i, addr = AED_RAM_EQ;

	for (ch = 0; ch < MESON_AED_CHANNELS; ch++)
		for (bq = 0; bq < MESON_AED_BIQUADS; bq++)
			for (i = 0; i < 5; i++, addr++) {
				s32 v = c->coef[ch][bq][i];

				/* b0 b1 b2 of the first biquad */
				if (bq == 0 && i < 3)
					v = meson_aed_volume_comp(v);
				meson_aed_ram_word(aed, addr, v);
			}

	addr = AED_RAM_XOVER;
	for (bq = 0; bq < 4; bq++)
		for (i = 0; i < 5; i++, addr++)
			meson_aed_ram_word(aed, addr, c->xover[bq][i]);
}

/* The multiband DRC's bands, and its enable; the device is up */
static void meson_aed_write_mdrc(struct meson_aed *aed,
				 const struct meson_aed_chain *c)
{
	unsigned int n;

	for (n = 0; n < MESON_AED_BANDS; n++) {
		const struct meson_aed_drc_regs *r = &c->band[n];
		unsigned int b = AED_MDRC_BAND(n);

		regmap_write(aed->map, b + AED_MDRC_RMS, r->rms[0]);
		regmap_write(aed->map, b + AED_MDRC_RMS + 4, r->rms[1]);
		regmap_write(aed->map, b + AED_MDRC_RELEASE, r->release[0]);
		regmap_write(aed->map, b + AED_MDRC_RELEASE + 4, r->release[1]);
		regmap_write(aed->map, b + AED_MDRC_ATTACK, r->attack[0]);
		regmap_write(aed->map, b + AED_MDRC_ATTACK + 4, r->attack[1]);
		regmap_write(aed->map, b + AED_MDRC_THD, r->thd);
		regmap_write(aed->map, b + AED_MDRC_K, r->k);
		regmap_write(aed->map, AED_MDRC_GAIN(n), AED_MDRC_UNITY);
		regmap_write(aed->map, AED_MDRC_OFFSET(n), 0);
	}

	regmap_update_bits(aed->map, AED_MDRC_CNTL,
			   AED_MDRC_BIT16 | AED_MDRC_EN | AED_MDRC_BANDS,
			   AED_MDRC_BANDS | (c->mdrc ? AED_MDRC_EN : 0));
	regmap_update_bits(aed->map, AED_DRC_CNTL, AED_DRC_EN, 0);
}

/*
 * G12X applies 0x3ffff/2^18 after the EQ whatever the volume word: on an
 * A311D the vendor's 0 dB and SM1's unity word gave the same output, and
 * so did the EQ switched off. A numerator coefficient of each channel's
 * first biquad is scaled by its inverse and rounded: the identity's b0,
 * 0x800000, becomes 0x800020.
 */
#define AED_G12X_LOSS	0x3ffffULL	/* Q18 */

static s32 meson_aed_g12x_comp(s32 b)
{
	u64 m = b < 0 ? -(s64)b : b;

	m = div64_u64((m << 18) + AED_G12X_LOSS / 2, AED_G12X_LOSS);

	return b < 0 ? -(s64)m : m;
}

/* G12X: both channels' 10 biquads into the EQ registers; the device is up */
static void meson_aed_g12x_write_eq(struct meson_aed *aed,
				    const struct meson_aed_chain *c)
{
	unsigned int ch, bq, i, n = 0;

	for (ch = 0; ch < MESON_AED_CHANNELS; ch++)
		for (bq = 0; bq < aed->data->caps->biquads; bq++)
			for (i = 0; i < 5; i++, n++) {
				s32 v = c->coef[ch][bq][i];

				/* b0 b1 b2 of the first biquad */
				if (bq == 0 && i < 3)
					v = meson_aed_g12x_comp(v);
				regmap_write(aed->map, AED_G12X_EQ_COEF(n),
					     v & MESON_AED_COEF_MASK);
			}
}

/*
 * G12X: the full-band DRC's words, then its enable. Without a DRC stage
 * the block's DRC is off and its words are left as they are.
 */
static void meson_aed_g12x_write_drc(struct meson_aed *aed,
				     const struct meson_aed_chain *c)
{
	const struct meson_aed_full_drc_regs *r = &c->full;
	const u32 time[6] = {
		r->ae[0], r->aa[0], r->ad[0], r->ae[1], r->aa[1], r->ad[1],
	};
	const u32 tko[6] = {
		r->offset[0], r->offset[1], r->thd[0], r->thd[1],
		r->k[0], r->k[1],
	};
	unsigned int i;

	if (c->fdrc) {
		for (i = 0; i < ARRAY_SIZE(time); i++) {
			regmap_write(aed->map, AED_G12X_DRC_TIME(i), time[i]);
			regmap_write(aed->map, AED_G12X_DRC_TKO(i), tko[i]);
		}
	}
	regmap_write(aed->map, AED_G12X_DRC_EN, !!c->fdrc);
}

/* The chain's coefficients into the block; the device is up */
static void meson_aed_write_coefs(struct meson_aed *aed,
				  const struct meson_aed_chain *c)
{
	if (aed->data->g12x) {
		meson_aed_g12x_write_eq(aed, c);
		meson_aed_g12x_write_drc(aed, c);
		return;
	}
	meson_aed_write_ram(aed, c);
	meson_aed_write_mdrc(aed, c);
}

static int meson_aed_clks_on(struct meson_aed *aed)
{
	return clk_prepare_enable(aed->eqdrc);
}

static void meson_aed_clks_off(struct meson_aed *aed)
{
	clk_disable_unprepare(aed->eqdrc);
}

static int meson_aed_runtime_suspend(struct device *dev)
{
	struct meson_aed *aed = dev_get_drvdata(dev);

	regcache_cache_only(aed->map, true);
	meson_aed_clks_off(aed);

	return 0;
}

static int meson_aed_runtime_resume(struct device *dev)
{
	struct meson_aed *aed = dev_get_drvdata(dev);
	int ret;

	ret = meson_aed_clks_on(aed);
	if (ret)
		return ret;

	regcache_cache_only(aed->map, false);
	ret = regcache_sync(aed->map);
	if (ret) {
		regcache_cache_only(aed->map, true);
		meson_aed_clks_off(aed);
	}

	return ret;
}

static void meson_aed_nd_apply(struct meson_aed *aed)
{
	if (aed->nd_enabled) {
		regmap_write(aed->map, AED_ND_LOW_THD, 0x100);
		regmap_write(aed->map, AED_ND_HIGH_THD, 0x200);
		regmap_write(aed->map, AED_ND_CNT_THD, 0x100);
		regmap_write(aed->map, AED_ND_SUM_NUM, 0x200);
		regmap_write(aed->map, AED_ND_CZ_NUM, 0x800);
		regmap_write(aed->map, AED_ND_SUM_THD0, 0x20000);
		regmap_write(aed->map, AED_ND_SUM_THD1, 0x30000);
		regmap_write(aed->map, AED_ND_CZ_THD0, 0x200);
		regmap_write(aed->map, AED_ND_CZ_THD1, 0x100);
		regmap_write(aed->map, AED_ND_COND_CNTL, 0x3f);
		regmap_write(aed->map, AED_ND_RELEASE_COEF0, 0x3263a);
		regmap_write(aed->map, AED_ND_RELEASE_COEF1, 0x7cd9c6);
		regmap_write(aed->map, AED_ND_ATTACK_COEF0, 0x5188);
		regmap_write(aed->map, AED_ND_ATTACK_COEF1, 0x7fae78);
	}

	regmap_write(aed->map, AED_ND_CNTL,
		     (aed->nd_enabled ? AED_ND_EN : 0) | AED_ND_CH_EN);
}

/*
 * The vendor's enable and disable sequences (auge/effects_hw_v2.c:381-397,
 * "don't change this flow"). AED_TOP_START is a pulse the hardware clears:
 * it is written past the cache, which keeps it 0, so that every start
 * writes it and no other update of AED_TOP_CTL repeats it.
 */
static void meson_aed_start(struct meson_aed *aed)
{
	unsigned int top;

	/* called with a stream's reference held, so the device is active */
	pm_runtime_get_noresume(aed->dev);

	meson_aed_nd_apply(aed);

	regmap_write(aed->map, AED_ED_CNTL, 1);
	regmap_write(aed->map, AED_ED_CNTL, 1);
	regmap_update_bits(aed->map, AED_TOP_CTL, AED_TOP_EN_CORE,
			   AED_TOP_EN_CORE);
	regmap_update_bits(aed->map, AED_TOP_CTL, AED_TOP_EN, AED_TOP_EN);

	regmap_read(aed->map, AED_TOP_CTL, &top);
	regcache_cache_bypass(aed->map, true);
	regmap_write(aed->map, AED_TOP_CTL, top | AED_TOP_START);
	regcache_cache_bypass(aed->map, false);

	aed->running = true;
}

/*
 * A running block keeps what it fetched from the FIFO when a stream stops,
 * and the next stream through it would start with some 36 frames of the
 * last one. Clearing and setting TOP_EN, then the start pulse, with the
 * FIFO stopped, empties it and leaves the applied gain at unity; with the
 * FIFO running, the same writes scramble the stream (measured on an
 * S905D3). So it runs at prepare, before the FIFO starts.
 */
static void meson_aed_flush(struct meson_aed *aed)
{
	unsigned int top;

	regmap_update_bits(aed->map, AED_TOP_CTL, AED_TOP_EN, 0);
	regmap_update_bits(aed->map, AED_TOP_CTL, AED_TOP_EN, AED_TOP_EN);
	regmap_read(aed->map, AED_TOP_CTL, &top);
	regcache_cache_bypass(aed->map, true);
	regmap_write(aed->map, AED_TOP_CTL, top | AED_TOP_START);
	regcache_cache_bypass(aed->map, false);
}

/*
 * G12X has no start pulse and no core enables: the vendor sets the format,
 * the request and TOP_CTL's enable (auge/ddr_mngr.c:1768-1776), after a
 * soft reset and with the noise gate off at init (auge/effects_hw.c:26-35).
 * A flush clears and sets the enable; whether that empties the block as
 * on SM1 is not yet measured.
 */
static void meson_aed_g12x_start(struct meson_aed *aed)
{
	pm_runtime_get_noresume(aed->dev);

	regmap_write(aed->map, AED_G12X_ED_CTL, 1);
	msleep(20);
	regmap_write(aed->map, AED_G12X_ED_CTL, 0);
	regmap_write(aed->map, AED_G12X_NG_CTL, AED_G12X_NG_OFF);
	regmap_update_bits(aed->map, AED_G12X_TOP_CTL, AED_TOP_EN, AED_TOP_EN);

	aed->running = true;
}

static void meson_aed_g12x_flush(struct meson_aed *aed)
{
	regmap_update_bits(aed->map, AED_G12X_TOP_CTL, AED_TOP_EN, 0);
	regmap_update_bits(aed->map, AED_G12X_TOP_CTL, AED_TOP_EN, AED_TOP_EN);
}

static void meson_aed_stop(struct meson_aed *aed)
{
	if (aed->data->g12x) {
		regmap_update_bits(aed->map, AED_G12X_TOP_CTL, AED_TOP_EN, 0);
	} else {
		regmap_update_bits(aed->map, AED_TOP_CTL, AED_TOP_EN, 0);
		regmap_write(aed->map, AED_ED_CNTL, 1);
		regmap_write(aed->map, AED_ED_CNTL, 1);
		regmap_update_bits(aed->map, AED_TOP_CTL, AED_TOP_EN_CORE, 0);
	}

	aed->running = false;
	pm_runtime_mark_last_busy(aed->dev);
	pm_runtime_put_autosuspend(aed->dev);
}

static int meson_aed_startup(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	return pm_runtime_resume_and_get(dai->dev);
}

static void meson_aed_shutdown(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct meson_aed *aed = snd_soc_dai_get_drvdata(dai);

	/* a started block keeps running, with its own reference */
	mutex_lock(&aed->chain_lock);
	aed->rate = 0;
	mutex_unlock(&aed->chain_lock);

	pm_runtime_mark_last_busy(dai->dev);
	pm_runtime_put_autosuspend(dai->dev);
}

static int meson_aed_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct meson_aed *aed = snd_soc_dai_get_drvdata(dai);
	unsigned int type, rate = params_rate(params);
	int ret;

	/* Off, the link's streams pass by the block whatever their shape */
	mutex_lock(&aed->chain_lock);
	aed->active = aed->enabled;
	mutex_unlock(&aed->chain_lock);
	if (!aed->active)
		return 0;

	/* the block filters two channels on one lane */
	if (params_channels(params) != 2 ||
	    rate < AUDIOPP_RATE_MIN || rate > AUDIOPP_RATE_MAX)
		return -EINVAL;

	/* the FIFO's sample layout, as axg-tdmout describes it to TDMOUT */
	switch (params_physical_width(params)) {
	case 8:
		type = 0;
		break;
	case 16:
		type = 2;
		break;
	case 32:
		type = 4;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&aed->chain_lock);
	ret = meson_aed_chain_at(aed, aed->chain, aed->chain_len, rate,
				 &aed->coefs);
	if (ret) {
		/* a chain that cannot run at this rate leaves the identity */
		dev_warn(dai->dev, "chain refused at %u Hz (%d), identity\n",
			 rate, ret);
		ret = meson_aed_chain_at(aed, NULL, 0, rate, &aed->coefs);
	}
	if (!ret) {
		aed->rate = rate;
		aed->fmt = FIELD_PREP(AED_TOP_TYPE, type) |
			   FIELD_PREP(AED_TOP_MSB, params_width(params) - 1);
	}
	mutex_unlock(&aed->chain_lock);

	return ret;
}

/* G12X's prepare: the same decisions as version 3's, on its registers */
static void meson_aed_g12x_prepare(struct meson_aed *aed)
{
	/*
	 * Off: G12X has no FIFO bit to keep the stream away from the block,
	 * and a running block still takes the FIFO named by "AED Input",
	 * which starves the TDM output going around it. So stop it.
	 */
	if (!aed->active) {
		regmap_update_bits(aed->map, AED_G12X_REQ_CTL,
				   AED_G12X_REQ_EN0, 0);
		if (aed->running)
			meson_aed_stop(aed);
		return;
	}

	if (aed->running && aed->live_fmt == aed->fmt &&
	    !memcmp(&aed->live, &aed->coefs, sizeof(aed->live))) {
		regmap_update_bits(aed->map, AED_G12X_REQ_CTL,
				   AED_G12X_REQ_EN0, AED_G12X_REQ_EN0);
		meson_aed_g12x_flush(aed);
		return;
	}

	if (aed->running)
		meson_aed_stop(aed);

	/* the format, then two channels on lane 0 (auge/effects_hw.c:143-199) */
	regmap_update_bits(aed->map, AED_G12X_TOP_CTL,
			   AED_TOP_TYPE | AED_TOP_MSB | AED_G12X_TOP_LANES |
			   AED_G12X_TOP_CHANNELS,
			   aed->fmt | FIELD_PREP(AED_G12X_TOP_LANES, 1) |
			   FIELD_PREP(AED_G12X_TOP_CHANNELS, 3));

	meson_aed_g12x_write_eq(aed, &aed->coefs);
	regmap_write(aed->map, AED_G12X_EQ_EN, 1);
	meson_aed_g12x_write_drc(aed, &aed->coefs);

	/*
	 * The vendor's 0 dB (auge/effects.c:264), no mute. The slew count is
	 * SM1's shortest measured ramp, 1; G12X's is not yet measured.
	 */
	regmap_write(aed->map, AED_G12X_EQ_VOLUME, AED_G12X_VOLUME_0DB);
	regmap_write(aed->map, AED_G12X_EQ_VOLUME_SLEW, 1);
	regmap_write(aed->map, AED_G12X_MUTE, 0);

	/* the request select: the output module named by "AED Output" */
	regmap_update_bits(aed->map, AED_G12X_REQ_CTL, AED_G12X_REQ_EN0,
			   AED_G12X_REQ_EN0);

	meson_aed_g12x_start(aed);
	aed->live_fmt = aed->fmt;
	aed->live = aed->coefs;
}

static int meson_aed_prepare(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct meson_aed *aed = snd_soc_dai_get_drvdata(dai);

	mutex_lock(&aed->chain_lock);

	if (aed->data->g12x) {
		meson_aed_g12x_prepare(aed);
		goto out;
	}

	/* the request is the switch: a running block holds its gain idle */
	if (!aed->active) {
		regmap_update_bits(aed->map, AED_TOP_CTL2, AED_TOP2_REQ_EN0, 0);
		goto out;
	}

	/* running already with this configuration: no restart, no fade */
	if (aed->running && aed->live_fmt == aed->fmt &&
	    !memcmp(&aed->live, &aed->coefs, sizeof(aed->live))) {
		regmap_update_bits(aed->map, AED_TOP_CTL2, AED_TOP2_REQ_EN0,
				   AED_TOP2_REQ_EN0);
		meson_aed_flush(aed);
		goto out;
	}

	if (aed->running)
		meson_aed_stop(aed);

	regmap_update_bits(aed->map, AED_TOP_CTL, AED_TOP_TYPE | AED_TOP_MSB,
			   aed->fmt);

	/* two channels on lane 0 (auge/effects_hw_v2.c:307-328) */
	regmap_update_bits(aed->map, AED_TOP_CTL1,
			   AED_TOP1_LANE_HI | AED_TOP1_LANE_LO |
			   AED_TOP1_BITS_4_5 | AED_TOP1_CH_NUM,
			   FIELD_PREP(AED_TOP1_LANE_HI, 1) |
			   FIELD_PREP(AED_TOP1_LANE_LO, 0) |
			   AED_TOP1_BITS_4_5 | FIELD_PREP(AED_TOP1_CH_NUM, 1));
	regmap_update_bits(aed->map, AED_TOP_CTL2, AED_TOP2_CH_NUM,
			   FIELD_PREP(AED_TOP2_CH_NUM, 1));

	meson_aed_write_coefs(aed, &aed->coefs);

	/* all 20 biquads in EQ1, the DC cut off, EQ on */
	regmap_update_bits(aed->map, AED_EQ_TAP_CNTL,
			   AED_EQ1_TAPS | AED_EQ2_TAPS,
			   FIELD_PREP(AED_EQ1_TAPS, MESON_AED_BIQUADS));
	regmap_write(aed->map, AED_DC_EN, 0);
	regmap_write(aed->map, AED_EQ_EN, 1);

	/*
	 * 0 dB, no mute, and the mixer passing each channel straight through
	 * (auge/effects_hw_v2.c:201-208, :274-285). The slew count is the
	 * shortest ramp measured, 1 (the vendor's 2 takes twice as long).
	 */
	regmap_write(aed->map, AED_EQ_VOLUME, AED_VOLUME_UNITY);
	regmap_write(aed->map, AED_EQ_VOLUME_SLEW_CNT, 1);
	regmap_write(aed->map, AED_MUTE, 0);
	regmap_write(aed->map, AED_MIX0_LL, AED_MIX_UNITY);
	regmap_write(aed->map, AED_MIX0_RL, 0);
	regmap_write(aed->map, AED_MIX0_LR, 0);
	regmap_write(aed->map, AED_MIX0_RR, AED_MIX_UNITY);
	regmap_write(aed->map, AED_CLIP_THD, 0x7fffff);

	/* the request select: the output module named by "AED Output" */
	regmap_update_bits(aed->map, AED_TOP_CTL2, AED_TOP2_REQ_EN0,
			   AED_TOP2_REQ_EN0);

	/*
	 * The vendor starts the block before TDMOUT and before the FIFO
	 * (auge/tdm.c:1592, "don't change this flow"). On this card the
	 * front end (the FIFO) triggers first and a codec last, so the block
	 * starts here, before any trigger, and runs on across the triggers:
	 * the FIFO stops and starts under it. The FIFO has no RESUME, so a
	 * stream that resumes from suspend is prepared again.
	 */
	meson_aed_start(aed);
	aed->live_fmt = aed->fmt;
	aed->live = aed->coefs;
out:
	mutex_unlock(&aed->chain_lock);

	return 0;
}

static const struct snd_soc_dai_ops meson_aed_dai_ops = {
	.startup	= meson_aed_startup,
	.shutdown	= meson_aed_shutdown,
	.hw_params	= meson_aed_hw_params,
	.prepare	= meson_aed_prepare,
};

static struct snd_soc_dai_driver meson_aed_dai_drv = {
	.name = "AED",
	/*
	 * As wide as the TDM interface: DPCM merges these into the link's
	 * front end, and in bypass the block must not narrow the link.
	 * hw_params refuses what the block cannot filter when it is on.
	 */
	.playback = {
		.stream_name	= "AED Playback",
		.channels_min	= 1,
		.channels_max	= 32,
		.rates		= SNDRV_PCM_RATE_CONTINUOUS,
		.rate_min	= 5512,
		.rate_max	= 768000,
		.formats	= SNDRV_PCM_FMTBIT_S8 |
				  SNDRV_PCM_FMTBIT_S16_LE |
				  SNDRV_PCM_FMTBIT_S20_LE |
				  SNDRV_PCM_FMTBIT_S24_LE |
				  SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &meson_aed_dai_ops,
};

static int meson_aed_chain_get(struct snd_kcontrol *kcontrol,
			       unsigned int __user *data, unsigned int size)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct meson_aed *aed = snd_soc_component_get_drvdata(c);
	unsigned int hdr[2];
	int ret = 0;

	/* the buffer starts with the TLV header: a type, then a length */
	mutex_lock(&aed->chain_lock);
	hdr[0] = 0;
	hdr[1] = aed->chain_len;
	if (size < sizeof(hdr) + aed->chain_len)
		ret = -ENOSPC;
	else if (copy_to_user(data, hdr, sizeof(hdr)) ||
		 copy_to_user(data + 2, aed->chain, aed->chain_len))
		ret = -EFAULT;
	mutex_unlock(&aed->chain_lock);

	return ret;
}

/*
 * A chain the parser refuses leaves the old one in place (D4). One that
 * parses at its own rate is kept; while a stream runs it is recomputed
 * for the stream's rate and written to the RAM at once.
 */
static int meson_aed_chain_put(struct snd_kcontrol *kcontrol,
			       const unsigned int __user *data,
			       unsigned int size)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct meson_aed *aed = snd_soc_component_get_drvdata(c);
	struct meson_aed_chain *scratch;
	unsigned int hdr[2];
	u8 *buf;
	int ret;

	/* the buffer starts with the TLV header: a type, then a length */
	if (size < sizeof(hdr))
		return -EINVAL;
	if (copy_from_user(hdr, data, sizeof(hdr)))
		return -EFAULT;
	size -= sizeof(hdr);
	if (hdr[1] > size || hdr[1] > AED_CHAIN_MAX)
		return -EINVAL;
	size = hdr[1];

	buf = memdup_user(data + 2, size);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	scratch = kmalloc(sizeof(*scratch), GFP_KERNEL);
	if (!scratch) {
		kfree(buf);
		return -ENOMEM;
	}

	mutex_lock(&aed->chain_lock);
	ret = meson_aed_chain_parse_caps(buf, size, aed->data->caps, scratch);
	if (!ret && aed->rate)
		ret = meson_aed_chain_at(aed, buf, size, aed->rate, scratch);
	if (!ret) {
		memcpy(aed->chain, buf, size);
		aed->chain_len = size;
		if (aed->rate) {
			aed->coefs = *scratch;
			meson_aed_write_coefs(aed, &aed->coefs);
			if (aed->running)
				aed->live = aed->coefs;
		}
		ret = 1;	/* the value changed */
	}
	mutex_unlock(&aed->chain_lock);

	kfree(scratch);
	kfree(buf);
	return ret;
}

static int meson_aed_switch_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct meson_aed *aed = snd_soc_component_get_drvdata(c);

	mutex_lock(&aed->chain_lock);
	ucontrol->value.integer.value[0] = aed->enabled;
	mutex_unlock(&aed->chain_lock);

	return 0;
}

static int meson_aed_switch_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct meson_aed *aed = snd_soc_component_get_drvdata(c);
	bool on = ucontrol->value.integer.value[0];
	int changed;

	mutex_lock(&aed->chain_lock);
	changed = aed->enabled != on;
	aed->enabled = on;
	mutex_unlock(&aed->chain_lock);

	return changed;
}

static const char * const meson_aed_input_texts[] = {
	"FRDDR_A", "FRDDR_B", "FRDDR_C",
};

static const char * const meson_aed_output_texts[] = {
	"TDMOUT_A", "TDMOUT_B", "TDMOUT_C",
};

static SOC_ENUM_SINGLE_DECL(meson_aed_input_enum, AED_TOP_CTL, 3,
			    meson_aed_input_texts);
static SOC_ENUM_SINGLE_DECL(meson_aed_output_enum, AED_TOP_CTL2, 0,
			    meson_aed_output_texts);

static int meson_aed_nd_switch_get(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct meson_aed *aed = snd_soc_component_get_drvdata(c);

	mutex_lock(&aed->chain_lock);
	ucontrol->value.integer.value[0] = aed->nd_enabled;
	mutex_unlock(&aed->chain_lock);

	return 0;
}

static int meson_aed_nd_switch_put(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct meson_aed *aed = snd_soc_component_get_drvdata(c);
	bool on = ucontrol->value.integer.value[0];
	int changed;

	mutex_lock(&aed->chain_lock);
	changed = aed->nd_enabled != on;
	aed->nd_enabled = on;
	if (changed && aed->running)
		meson_aed_nd_apply(aed);
	mutex_unlock(&aed->chain_lock);

	return changed;
}

static const struct snd_kcontrol_new meson_aed_controls[] = {
	SOC_SINGLE_BOOL_EXT("AED Switch", 0, meson_aed_switch_get,
			    meson_aed_switch_put),
	SOC_SINGLE_BOOL_EXT("AED Noise Detector Switch", 0,
			    meson_aed_nd_switch_get, meson_aed_nd_switch_put),
	SOC_ENUM("AED Input", meson_aed_input_enum),
	SOC_ENUM("AED Output", meson_aed_output_enum),
	SND_SOC_BYTES_TLV("AED Chain", 2 * sizeof(unsigned int) + AED_CHAIN_MAX,
			  meson_aed_chain_get, meson_aed_chain_put),
};

static SOC_ENUM_SINGLE_DECL(meson_aed_g12x_input_enum, AED_G12X_TOP_CTL, 4,
			    meson_aed_input_texts);
static SOC_ENUM_SINGLE_DECL(meson_aed_g12x_output_enum, AED_G12X_REQ_CTL, 0,
			    meson_aed_output_texts);

static const struct snd_kcontrol_new meson_aed_g12x_controls[] = {
	SOC_SINGLE_BOOL_EXT("AED Switch", 0, meson_aed_switch_get,
			    meson_aed_switch_put),
	SOC_ENUM("AED Input", meson_aed_g12x_input_enum),
	SOC_ENUM("AED Output", meson_aed_g12x_output_enum),
	SND_SOC_BYTES_TLV("AED Chain", 2 * sizeof(unsigned int) + AED_CHAIN_MAX,
			  meson_aed_chain_get, meson_aed_chain_put),
};

static int meson_aed_component_probe(struct snd_soc_component *component)
{
	struct meson_aed *aed = snd_soc_component_get_drvdata(component);

	snd_soc_component_init_regmap(component, aed->map);

	return 0;
}

/* the card going away or to sleep stops the block; a prepare restarts it */
static void meson_aed_halt(struct snd_soc_component *component)
{
	struct meson_aed *aed = snd_soc_component_get_drvdata(component);

	mutex_lock(&aed->chain_lock);
	if (aed->running)
		meson_aed_stop(aed);
	mutex_unlock(&aed->chain_lock);
}

static void meson_aed_component_remove(struct snd_soc_component *component)
{
	meson_aed_halt(component);
}

static int meson_aed_component_suspend(struct snd_soc_component *component)
{
	meson_aed_halt(component);

	return 0;
}

static const struct snd_soc_component_driver meson_aed_component_drv = {
	.probe		= meson_aed_component_probe,
	.remove		= meson_aed_component_remove,
	.suspend	= meson_aed_component_suspend,
	.controls	= meson_aed_controls,
	.num_controls	= ARRAY_SIZE(meson_aed_controls),
	.endianness	= 1,
};

static const struct snd_soc_component_driver meson_aed_g12x_component_drv = {
	.probe		= meson_aed_component_probe,
	.remove		= meson_aed_component_remove,
	.suspend	= meson_aed_component_suspend,
	.controls	= meson_aed_g12x_controls,
	.num_controls	= ARRAY_SIZE(meson_aed_g12x_controls),
	.endianness	= 1,
};

static void meson_aed_pm_disable(void *data)
{
	struct device *dev = data;

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		meson_aed_runtime_suspend(dev);
	pm_runtime_set_suspended(dev);
}

static int meson_aed_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct meson_aed_data *data;
	struct regmap_config cfg = meson_aed_regmap_cfg;
	struct meson_aed *aed;
	void __iomem *regs;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;
	cfg.max_register = data->max_register;
	cfg.num_reg_defaults_raw = data->max_register / 4 + 1;
	/* the coefficient RAM's port and the status; G12X has neither */
	if (data->has_data_path && !data->g12x)
		cfg.volatile_reg = meson_aed_volatile_reg;

	aed = devm_kzalloc(dev, sizeof(*aed), GFP_KERNEL);
	if (!aed)
		return -ENOMEM;
	aed->dev = dev;
	aed->data = data;
	platform_set_drvdata(pdev, aed);

	ret = devm_mutex_init(dev, &aed->chain_lock);
	if (ret)
		return ret;

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	/* Held until unbind: see the top of this file */
	aed->pclk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(aed->pclk))
		return dev_err_probe(dev, PTR_ERR(aed->pclk),
				     "failed to get pclk\n");

	/* Without a processing clock aed->eqdrc stays NULL, a no-op clock */
	if (data->has_eqdrc_clk) {
		aed->eqdrc = devm_clk_get(dev, "eqdrc");
		if (IS_ERR(aed->eqdrc))
			return dev_err_probe(dev, PTR_ERR(aed->eqdrc),
					     "failed to get eqdrc clock\n");
	}

	/* The cache is read from the hardware here, with the block clocked */
	ret = meson_aed_clks_on(aed);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable clocks\n");

	aed->map = devm_regmap_init_mmio(dev, regs, &cfg);
	if (IS_ERR(aed->map)) {
		meson_aed_clks_off(aed);
		return dev_err_probe(dev, PTR_ERR(aed->map),
				     "failed to init regmap\n");
	}

	pm_runtime_set_autosuspend_delay(dev, AED_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = devm_add_action_or_reset(dev, meson_aed_pm_disable, dev);
	if (ret)
		return ret;

	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	if (aed->eqdrc)
		dev_info(dev, "eqdrc clock %lu Hz\n", clk_get_rate(aed->eqdrc));

	if (!data->has_data_path)
		return 0;

	return devm_snd_soc_register_component(dev, data->component,
					       &meson_aed_dai_drv, 1);
}

/* G12X layout: AED_TOP_REQ_CTL_G12X is word 0x89 */
static const struct meson_aed_data g12a_aed_data = {
	.max_register	= AED_G12X_REQ_CTL,
	.has_eqdrc_clk	= false,
	.has_data_path	= true,
	.g12x		= true,
	.caps		= &meson_aed_g12x_caps,
	.component	= &meson_aed_g12x_component_drv,
};

/*
 * Version 3 layout: the request select is AED_TOP_CTL2 (word 0x85) and
 * the status AED_TOP_ST (word 0x86), past the datasheet's last register.
 */
static const struct meson_aed_data sm1_aed_data = {
	.max_register	= AED_TOP_ST,
	.has_eqdrc_clk	= true,
	.has_data_path	= true,
	.caps		= &meson_aed_sm1_caps,
	.component	= &meson_aed_component_drv,
};

static const struct dev_pm_ops meson_aed_pm_ops = {
	RUNTIME_PM_OPS(meson_aed_runtime_suspend, meson_aed_runtime_resume,
		       NULL)
};

static const struct of_device_id meson_aed_of_match[] = {
	{ .compatible = "amlogic,g12a-aed", .data = &g12a_aed_data },
	{ .compatible = "amlogic,sm1-aed", .data = &sm1_aed_data },
	{}
};
MODULE_DEVICE_TABLE(of, meson_aed_of_match);

static struct platform_driver meson_aed_pdrv = {
	.probe = meson_aed_probe,
	.driver = {
		.name = "meson-aed",
		.of_match_table = meson_aed_of_match,
		.pm = pm_ptr(&meson_aed_pm_ops),
	},
};
module_platform_driver(meson_aed_pdrv);

MODULE_DESCRIPTION("Amlogic G12A/SM1 audio effect (EQ/DRC) block");
MODULE_LICENSE("GPL");
