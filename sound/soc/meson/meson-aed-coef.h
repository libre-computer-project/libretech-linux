/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
/*
 * Biquad coefficients and DRC words for the Amlogic AED from physical
 * units, and the AED's reading of an audio-pp chain (<sound/audiopp-chain.h>).
 *
 * Integer arithmetic only, so the same source builds in the kernel and in
 * userspace (libaudiopp), and the CPU fallback filters with exactly the
 * coefficients the hardware is given.
 */

#ifndef __MESON_AED_COEF_H
#define __MESON_AED_COEF_H

#include <linux/types.h>
#include <sound/audiopp-chain.h>

/* A coefficient word is a 26-bit two's-complement Q23: [-4, 4) */
#define MESON_AED_COEF_FRAC	23
#define MESON_AED_COEF_MIN	(-(1 << 25))
#define MESON_AED_COEF_MAX	((1 << 25) - 1)
#define MESON_AED_COEF_MASK	0x3ffffff

/*
 * Computes b0 b1 b2 a1 a2, normalised by a0, as signed Q23 values in the
 * order the AED's coefficient RAM takes them. a1 and a2 keep the sign of
 * the denominator: y = b0 x + b1 x1 + b2 x2 - a1 y1 - a2 y2.
 *
 * Returns 0, -EINVAL for an input outside the format's limits, or -ERANGE
 * when a coefficient does not fit the block's [-4, 4) range.
 */
int meson_aed_biquad_coefs(u32 rate_hz, const struct audiopp_biquad *bq,
			   s32 coef[5]);

/*
 * A flat gain as a biquad: b0 = 10^(gain / 20 dB), the rest 0. Returns 0,
 * -EINVAL beyond +-AUDIOPP_GAIN_MAX, or -ERANGE at +12.04 dB and above.
 */
int meson_aed_gain_coefs(s32 gain_mdb, s32 coef[5]);

#define MESON_AED_DRC_RMS_US		5000	/* the level detector's time */

/*
 * The block's level detector reads an RMS level this far below the
 * signal's own, the same on a uniform PRBS and a sine (measured on
 * S905D3: 2.419 and 2.429 dB); the threshold word is lowered to match.
 */
#define MESON_AED_DRC_DET_OFFSET_MDB	2424

/* What a DRC band's registers take */
struct meson_aed_drc_regs {
	u32 thd;	/* threshold, detector scale, dB in Q23 */
	u32 k;		/* output slope above it, Q18 (0x40000 = 1) */
	u32 rms[2];	/* one-pole pairs: c0, c1 = 2^23 - c0, Q23 */
	u32 release[2];
	u32 attack[2];
};

/*
 * Computes a band's register words. Each one-pole's c0 is
 * audiopp_pole_q30() of its time; the level detector uses
 * MESON_AED_DRC_RMS_US. Returns 0 or -EINVAL for an input outside the
 * limits.
 */
int meson_aed_drc_regs(u32 rate_hz, const struct audiopp_drc *drc,
		       struct meson_aed_drc_regs *out);

/*
 * The block's static curve for the programmed @regs: the output's RMS
 * level in millidecibels for a steady input at @in_mdb. The model the
 * CPU fallback and the tests share.
 */
s32 meson_aed_drc_static_mdb(const struct meson_aed_drc_regs *regs,
			     s32 in_mdb);

/*
 * G12X's full-band DRC (measured on A311D). The gain is
 * 2 (k0 - 1) (L - T0) below T0, 0 from T0 to T1, and 2 (k1 - 1) (L - T1)
 * above T1, with T a signed word / 2^24 dB of the input's RMS and
 * k a word / 0x40000. L is the detector's reading: a one-pole on
 * x^2 >> 18 with its two products rounded apart, c0 = ae[0] and
 * c1 = 2^23 - ae[0], written as the 26-bit word ae[1] = -(2^23 - ae[0]).
 * It runs per sample, so its words are the vendor's at any rate, and it
 * alone sets the DRC's timing: the gain follows the law at each sample.
 * The attack and decay pairs take the same form; see
 * meson_aed_full_drc_regs() for why they are written as 1.
 */
struct meson_aed_full_drc_regs {
	u32 ae[2];	/* the level detector: c0, its 26-bit "1M" word */
	u32 aa[2];	/* attack */
	u32 ad[2];	/* decay */
	u32 offset[2];	/* output gain, 2 dB per 0x01000000 (0.125 dB steps) */
	u32 thd[2];	/* T0, T1: dB in Q24, signed */
	u32 k[2];	/* k0, k1: Q18, 0x40000 = no change */
};

/* the vendor's level-detector word (auge/effects.c:43-46) */
#define MESON_AED_FULL_DRC_AE		0x111c

/*
 * The full-band DRC's words for a compressor: T1 = @drc's threshold with
 * k1 = (1 + 1/ratio) / 2, so the output rises 1/ratio dB per dB above it,
 * and nothing below (k0 = 1, T0 = T1). The stage's attack and release are
 * checked against the limits but cannot be honoured on G12X: its timing is
 * the level detector's. Returns 0 or -EINVAL for an input outside the
 * limits.
 */
int meson_aed_full_drc_regs(u32 rate_hz, const struct audiopp_drc *drc,
			    struct meson_aed_full_drc_regs *out);

/*
 * The full-band DRC's static curve on a steady input whose detector
 * reading is @in_mdb: the output level in millidecibels, from the law
 * above (no offset, no gain cap).
 */
s32 meson_aed_full_drc_static_mdb(const struct meson_aed_full_drc_regs *regs,
				  s32 in_mdb);

#define MESON_AED_CHANNELS	2
#define MESON_AED_BIQUADS	20	/* per channel */

/*
 * The multiband DRC: three bands from the crossover's four filters, in
 * the order LP1 HP1 LP2 HP2. The block forms low = LP1 LP2 x,
 * mid = HP1 LP2 x and high = HP2 x, compresses each, and sums them with
 * the high band through the low split's allpass: low - mid -
 * high (LP1 - HP1) (measured on S905D3). Each split is an LR2 pair
 * (Q 0.5), whose LP - HP is an allpass, so the sum is
 * (LP1 - HP1)(LP2 - HP2): flat for one split or two.
 */
#define MESON_AED_BANDS		AUDIOPP_BANDS
#define MESON_AED_XOVER_Q	500	/* LR2 */

/* What a chain becomes: every biquad slot of both channels, in order */
struct meson_aed_chain {
	u32 rate_hz;
	u32 channels;
	u32 n_biquads[MESON_AED_CHANNELS];	/* slots the chain used */
	s32 coef[MESON_AED_CHANNELS][MESON_AED_BIQUADS][5];
	/*
	 * mdrc: a crossover or a band DRC stage is present, and the
	 * multiband DRC runs. Without a crossover the whole signal is
	 * band 0 (LP1 = LP2 = the identity, HP1 = HP2 = 0). Bands without a
	 * DRC stage pass at a slope of 1.
	 */
	u32 mdrc;	/* a flag; u32 so the struct has no padding to compare */
	s32 xover[4][5];
	struct meson_aed_drc_regs band[MESON_AED_BANDS];
	/* fdrc: a full-band DRC stage is present; full is all 0 without one */
	u32 fdrc;
	struct meson_aed_full_drc_regs full;
};

/*
 * Parses a v1 chain into coefficients, through audiopp_chain_walk() with
 * meson_aed_sm1_caps. Biquad and gain stages each take one slot of every
 * channel in their mask; slots a chain leaves unused are the identity, so
 * @out is a complete image of the coefficient RAM. The crossover's splits
 * become LR2 pairs, and each band DRC stage its band's words.
 *
 * Returns 0; -EINVAL for a chain the walk refuses; or -ERANGE when a
 * stage's coefficients leave the block's range. @out is undefined on
 * error, so a caller that must keep its old chain parses into a scratch
 * copy.
 */
int meson_aed_chain_parse(const void *buf, size_t len,
			  struct meson_aed_chain *out);

/*
 * What a block can run. SM1 (version 3): 20 biquads per channel and the
 * multiband DRC (its full-band DRC is not modelled, so not offered).
 * G12A/G12B (G12X): 10 biquads per channel and the full-band DRC, no
 * crossover or multiband DRC.
 */
extern const struct audiopp_chain_caps meson_aed_sm1_caps;
extern const struct audiopp_chain_caps meson_aed_g12x_caps;

/*
 * meson_aed_chain_parse() for the block @caps describes (at most
 * MESON_AED_BIQUADS biquads); slots past caps->biquads stay the identity.
 */
int meson_aed_chain_parse_caps(const void *buf, size_t len,
			       const struct audiopp_chain_caps *caps,
			       struct meson_aed_chain *out);

#endif /* __MESON_AED_COEF_H */
