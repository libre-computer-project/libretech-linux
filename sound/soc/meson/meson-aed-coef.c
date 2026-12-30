// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
//
// Biquad coefficients for the Amlogic AED from physical units, in integer
// arithmetic (the Audio EQ Cookbook forms, R. Bristow-Johnson).
//
// Working values are signed Q30 in 64 bits; products and quotients go
// through 128-bit intermediates (mul_u64_u64_shr, mul_u64_u64_div_u64).
// sin/cos and 2^x (audiopp_exp2_q30()) are Taylor series on reduced
// arguments, truncated well below the Q30 step, so each result word is
// within one Q23 step of the exactly rounded value.

#include <kunit/visibility.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/math64.h>
#include <linux/string.h>

#include "meson-aed-coef.h"

#define Q		30
#define ONE		(1LL << Q)
#define TWO_PI_Q30	6746518852ULL	/* round(2 pi 2^30) */
#define LOG2_10_Q30	3566893132LL	/* round(log2(10) 2^30) */

#define TURN_HALF	(1ULL << 31)	/* turns in Q32 */
#define TURN_QUARTER	(1ULL << 30)
#define TURN_EIGHTH	(1ULL << 29)

static u64 abs64(s64 v)
{
	return v < 0 ? -(u64)v : (u64)v;
}

/* a * b in Q30, rounded to nearest */
static s64 qmul(s64 a, s64 b)
{
	u64 r = (mul_u64_u64_shr(abs64(a), abs64(b), Q - 1) + 1) >> 1;

	return (a < 0) != (b < 0) ? -(s64)r : (s64)r;
}

/* a / b in Q30, rounded to nearest; b != 0 */
static s64 qdiv(s64 a, s64 b)
{
	u64 r = (mul_u64_u64_div_u64(abs64(a), 2ULL << Q, abs64(b)) + 1) >> 1;

	return (a < 0) != (b < 0) ? -(s64)r : (s64)r;
}

/* sin and cos of x radians, Q30, for 0 <= x <= pi/4 */
static void sincos_octant(s64 x, s64 *s, s64 *c)
{
	s64 x2 = qmul(x, x);
	s64 ps = ONE, pc = ONE;
	int k;

	/* x (1 - x^2/(2*3) (1 - x^2/(4*5) (...))), through x^15 */
	for (k = 7; k >= 1; k--)
		ps = ONE - div_s64(qmul(x2, ps), (2 * k) * (2 * k + 1));
	/* 1 - x^2/(1*2) (1 - x^2/(3*4) (...)), through x^16 */
	for (k = 8; k >= 1; k--)
		pc = ONE - div_s64(qmul(x2, pc), (2 * k - 1) * (2 * k));

	*s = qmul(x, ps);
	*c = pc;
}

/* sin and cos of 2 pi t, Q30, for t in turns (Q32), 0 <= t < 1/2 */
static void sincos_turns(u64 t, s64 *s, s64 *c)
{
	bool neg_cos = false, swap = false;
	s64 sn, cs;

	if (t > TURN_QUARTER) {		/* sin(pi - x), -cos(pi - x) */
		t = TURN_HALF - t;
		neg_cos = true;
	}
	if (t > TURN_EIGHTH) {		/* sin = cos(pi/2 - x) */
		t = TURN_QUARTER - t;
		swap = true;
	}

	sincos_octant((s64)mul_u64_u64_shr(t, TWO_PI_Q30, 32), &sn, &cs);
	if (swap) {
		s64 tmp = sn;

		sn = cs;
		cs = tmp;
	}
	*s = sn;
	*c = neg_cos ? -cs : cs;
}

static int to_q23(s64 v, s32 *out)
{
	s64 r = (v + (1LL << (Q - MESON_AED_COEF_FRAC - 1))) >>
		(Q - MESON_AED_COEF_FRAC);

	if (r < MESON_AED_COEF_MIN || r > MESON_AED_COEF_MAX)
		return -ERANGE;
	*out = (s32)r;
	return 0;
}

int meson_aed_biquad_coefs(u32 rate_hz, const struct audiopp_biquad *bq,
			   s32 coef[5])
{
	s64 sn, cs, alpha, a, sa, ap1, am1, b[3], d[3];
	s32 out[5];
	u64 t;
	int i, ret;

	if (rate_hz < AUDIOPP_RATE_MIN || rate_hz > AUDIOPP_RATE_MAX ||
	    bq->f0_mhz <= 0 || (u64)bq->f0_mhz * 2 >= (u64)rate_hz * 1000 ||
	    bq->q_milli < AUDIOPP_Q_MIN || bq->q_milli > AUDIOPP_Q_MAX ||
	    bq->gain_mdb < -AUDIOPP_GAIN_MAX ||
	    bq->gain_mdb > AUDIOPP_GAIN_MAX)
		return -EINVAL;

	/* f0 / fs in turns, Q32, rounded */
	t = div64_u64(((u64)bq->f0_mhz << 32) + (u64)rate_hz * 500,
		      (u64)rate_hz * 1000);
	sincos_turns(t, &sn, &cs);
	alpha = div_s64(sn * 1000, 2 * bq->q_milli);

	/* A = 10^(gain / 40 dB) = 2^(gain log2(10) / 40) */
	a = audiopp_exp2_q30(div_s64((s64)bq->gain_mdb * LOG2_10_Q30, 40000));

	switch (bq->kind) {
	case AUDIOPP_BQ_PEAK:
		b[0] = ONE + qmul(alpha, a);
		b[1] = -2 * cs;
		b[2] = ONE - qmul(alpha, a);
		d[0] = ONE + qdiv(alpha, a);
		d[1] = -2 * cs;
		d[2] = ONE - qdiv(alpha, a);
		break;
	case AUDIOPP_BQ_LOW_SHELF:
	case AUDIOPP_BQ_HIGH_SHELF: {
		s64 sqrt_a = audiopp_exp2_q30(div_s64((s64)bq->gain_mdb *
						      LOG2_10_Q30, 80000));
		s64 sgn = bq->kind == AUDIOPP_BQ_LOW_SHELF ? 1 : -1;

		sa = 2 * qmul(sqrt_a, alpha);
		ap1 = a + ONE;
		am1 = a - ONE;
		/* the high shelf is the low shelf with the sign of cos turned */
		b[0] = qmul(a, ap1 - sgn * qmul(am1, cs) + sa);
		b[1] = sgn * 2 * qmul(a, am1 - sgn * qmul(ap1, cs));
		b[2] = qmul(a, ap1 - sgn * qmul(am1, cs) - sa);
		d[0] = ap1 + sgn * qmul(am1, cs) + sa;
		d[1] = -sgn * 2 * (am1 + sgn * qmul(ap1, cs));
		d[2] = ap1 + sgn * qmul(am1, cs) - sa;
		break;
	}
	case AUDIOPP_BQ_LOW_PASS:
		b[1] = ONE - cs;
		b[0] = b[1] / 2;
		b[2] = b[0];
		goto common_den;
	case AUDIOPP_BQ_HIGH_PASS:
		b[1] = -(ONE + cs);
		b[0] = (ONE + cs) / 2;
		b[2] = b[0];
		goto common_den;
	case AUDIOPP_BQ_BAND_PASS:
		b[0] = alpha;
		b[1] = 0;
		b[2] = -alpha;
		goto common_den;
	case AUDIOPP_BQ_NOTCH:
		b[0] = ONE;
		b[1] = -2 * cs;
		b[2] = ONE;
common_den:
		d[0] = ONE + alpha;
		d[1] = -2 * cs;
		d[2] = ONE - alpha;
		break;
	default:
		return -EINVAL;
	}

	for (i = 0; i < 3; i++) {
		ret = to_q23(qdiv(b[i], d[0]), &out[i]);
		if (ret)
			return ret;
	}
	for (i = 1; i < 3; i++) {
		ret = to_q23(qdiv(d[i], d[0]), &out[2 + i]);
		if (ret)
			return ret;
	}

	for (i = 0; i < 5; i++)
		coef[i] = out[i];
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(meson_aed_biquad_coefs);

int meson_aed_gain_coefs(s32 gain_mdb, s32 coef[5])
{
	s32 b0;
	int ret;

	if (gain_mdb < -AUDIOPP_GAIN_MAX || gain_mdb > AUDIOPP_GAIN_MAX)
		return -EINVAL;

	/* 10^(gain / 20 dB) = 2^(gain log2(10) / 20) */
	ret = to_q23(audiopp_exp2_q30(div_s64((s64)gain_mdb * LOG2_10_Q30,
					      20000)), &b0);
	if (ret)
		return ret;

	coef[0] = b0;
	coef[1] = 0;
	coef[2] = 0;
	coef[3] = 0;
	coef[4] = 0;
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(meson_aed_gain_coefs);

/* c0, c1 of a one-pole with 10-90 % time @t_us */
static int drc_pole(u32 rate_hz, u32 t_us, u32 pair[2])
{
	s32 c0;
	int ret;

	ret = to_q23(audiopp_pole_q30(rate_hz, t_us), &c0);
	if (ret)
		return ret;
	pair[0] = c0;
	pair[1] = (1U << MESON_AED_COEF_FRAC) - c0;
	return 0;
}

/* a / b rounded to nearest, b > 0 */
static s64 div_round(s64 a, s64 b)
{
	return div_s64(a + (a < 0 ? -b / 2 : b / 2), b);
}

int meson_aed_drc_regs(u32 rate_hz, const struct audiopp_drc *drc,
		       struct meson_aed_drc_regs *out)
{
	int ret;

	if (rate_hz < AUDIOPP_RATE_MIN || rate_hz > AUDIOPP_RATE_MAX ||
	    drc->threshold_mdb < AUDIOPP_DRC_THD_MIN ||
	    drc->threshold_mdb > AUDIOPP_DRC_THD_MAX ||
	    drc->ratio_milli < AUDIOPP_DRC_RATIO_MIN ||
	    drc->ratio_milli > AUDIOPP_DRC_RATIO_MAX ||
	    drc->attack_us < AUDIOPP_DRC_TIME_MIN ||
	    drc->attack_us > AUDIOPP_DRC_TIME_MAX ||
	    drc->release_us < AUDIOPP_DRC_TIME_MIN ||
	    drc->release_us > AUDIOPP_DRC_TIME_MAX)
		return -EINVAL;

	out->thd = (u32)div_round((s64)(drc->threshold_mdb -
					MESON_AED_DRC_DET_OFFSET_MDB) *
				  (1LL << MESON_AED_COEF_FRAC), 1000);
	out->k = (u32)div_round(1000LL << 18, drc->ratio_milli);

	ret = drc_pole(rate_hz, MESON_AED_DRC_RMS_US, out->rms);
	if (!ret)
		ret = drc_pole(rate_hz, drc->release_us, out->release);
	if (!ret)
		ret = drc_pole(rate_hz, drc->attack_us, out->attack);
	return ret;
}
EXPORT_SYMBOL_IF_KUNIT(meson_aed_drc_regs);

s32 meson_aed_drc_static_mdb(const struct meson_aed_drc_regs *regs,
			     s32 in_mdb)
{
	/* the threshold in input terms: the word's dB plus the detector's offset */
	s64 t = div_round((s64)(s32)regs->thd * 1000, 1LL << MESON_AED_COEF_FRAC) +
		MESON_AED_DRC_DET_OFFSET_MDB;

	if (in_mdb <= t)
		return in_mdb;
	return (s32)(t + div_round((in_mdb - t) * (s64)regs->k, 1LL << 18));
}
EXPORT_SYMBOL_IF_KUNIT(meson_aed_drc_static_mdb);

/* a one-pole's 26-bit "1M" word: -(2^23 - c0), two's complement */
static u32 word_1m(u32 c0)
{
	return (c0 - (1U << MESON_AED_COEF_FRAC)) & 0x3ffffff;
}

int meson_aed_full_drc_regs(u32 rate_hz, const struct audiopp_drc *drc,
			    struct meson_aed_full_drc_regs *out)
{
	s32 thd;

	if (rate_hz < AUDIOPP_RATE_MIN || rate_hz > AUDIOPP_RATE_MAX ||
	    drc->threshold_mdb < AUDIOPP_DRC_THD_MIN ||
	    drc->threshold_mdb > AUDIOPP_DRC_THD_MAX ||
	    drc->ratio_milli < AUDIOPP_DRC_RATIO_MIN ||
	    drc->ratio_milli > AUDIOPP_DRC_RATIO_MAX ||
	    drc->attack_us < AUDIOPP_DRC_TIME_MIN ||
	    drc->attack_us > AUDIOPP_DRC_TIME_MAX ||
	    drc->release_us < AUDIOPP_DRC_TIME_MIN ||
	    drc->release_us > AUDIOPP_DRC_TIME_MAX)
		return -EINVAL;

	/*
	 * The gain follows the law at each sample while the block compresses;
	 * the attack and decay words do not shape it. When the gain leaves the
	 * compressing region, though, it restarts from 0 and rises by the
	 * attack word's c0 each sample: a dropout of a few ms at a slow
	 * attack. Both words are 1, so that restart takes one sample.
	 */
	thd = (s32)div_round((s64)drc->threshold_mdb * (1LL << 24), 1000);
	out->ae[0] = MESON_AED_FULL_DRC_AE;
	out->ae[1] = word_1m(MESON_AED_FULL_DRC_AE);
	out->aa[0] = 1U << MESON_AED_COEF_FRAC;
	out->aa[1] = word_1m(out->aa[0]);
	out->ad[0] = 1U << MESON_AED_COEF_FRAC;
	out->ad[1] = word_1m(out->ad[0]);
	out->offset[0] = 0;
	out->offset[1] = 0;
	out->thd[0] = thd;
	out->thd[1] = thd;
	out->k[0] = 1U << 18;
	/* 2 (k1 - 1) = 1/ratio - 1 */
	out->k[1] = (1U << 17) +
		    (u32)div_round(1000LL << 17, drc->ratio_milli);
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(meson_aed_full_drc_regs);

s32 meson_aed_full_drc_static_mdb(const struct meson_aed_full_drc_regs *regs,
				  s32 in_mdb)
{
	s64 t0 = div_round((s64)(s32)regs->thd[0] * 1000, 1LL << 24);
	s64 t1 = div_round((s64)(s32)regs->thd[1] * 1000, 1LL << 24);
	s64 g = 0;

	/* gain = 2 (k - 1) (L - T), k in Q18 */
	if (in_mdb < t0)
		g = div_round(((s64)regs->k[0] - (1LL << 18)) * (in_mdb - t0),
			      1LL << 17);
	else if (in_mdb > t1)
		g = div_round(((s64)regs->k[1] - (1LL << 18)) * (in_mdb - t1),
			      1LL << 17);
	return (s32)(in_mdb + g);
}
EXPORT_SYMBOL_IF_KUNIT(meson_aed_full_drc_static_mdb);

static void coef_set(s32 c[5], s32 b0)
{
	c[0] = b0;
	c[1] = 0;
	c[2] = 0;
	c[3] = 0;
	c[4] = 0;
}

/* LP and HP of one LR2 split at @f0_mhz into @lp and @hp */
static int xover_split(u32 rate_hz, s32 f0_mhz, s32 lp[5], s32 hp[5])
{
	struct audiopp_biquad bq = {
		.kind = AUDIOPP_BQ_LOW_PASS,
		.f0_mhz = f0_mhz,
		.q_milli = MESON_AED_XOVER_Q,
	};
	int ret;

	ret = meson_aed_biquad_coefs(rate_hz, &bq, lp);
	if (ret)
		return ret;
	bq.kind = AUDIOPP_BQ_HIGH_PASS;
	return meson_aed_biquad_coefs(rate_hz, &bq, hp);
}

const struct audiopp_chain_caps meson_aed_sm1_caps = {
	.biquads	= MESON_AED_BIQUADS,
	.multiband	= true,
	.fullband	= false,
};
EXPORT_SYMBOL_IF_KUNIT(meson_aed_sm1_caps);

const struct audiopp_chain_caps meson_aed_g12x_caps = {
	.biquads	= 10,
	.multiband	= false,
	.fullband	= true,
};
EXPORT_SYMBOL_IF_KUNIT(meson_aed_g12x_caps);

struct chain_ctx {
	struct meson_aed_chain *out;
	u32 n_splits;
	s32 split[2];
};

/* One stage the walk accepted, into the block's words */
static int chain_stage(void *ctx, const struct audiopp_chain_hdr *hdr,
		       const struct audiopp_stage *st)
{
	struct chain_ctx *c = ctx;
	struct meson_aed_chain *out = c->out;
	unsigned int ch, i;
	s32 coef[5];
	int ret;

	switch (st->type) {
	case AUDIOPP_STAGE_CROSSOVER:
		c->n_splits = st->xover.n_splits;
		for (i = 0; i < c->n_splits; i++)
			c->split[i] = st->xover.f0_mhz[i];
		out->mdrc = true;
		return 0;
	case AUDIOPP_STAGE_BAND_DRC:
		out->mdrc = true;
		return meson_aed_drc_regs(hdr->rate_hz, &st->band.drc,
					  &out->band[st->band.band]);
	case AUDIOPP_STAGE_FULL_DRC:
		out->fdrc = 1;
		return meson_aed_full_drc_regs(hdr->rate_hz, &st->full,
					       &out->full);
	case AUDIOPP_STAGE_BIQUAD:
		ret = meson_aed_biquad_coefs(hdr->rate_hz, &st->bq, coef);
		break;
	case AUDIOPP_STAGE_GAIN:
		ret = meson_aed_gain_coefs(st->gain_mdb, coef);
		break;
	default:
		return -EINVAL;
	}
	if (ret)
		return ret;

	/* the walk counted the slots against the caps */
	for (ch = 0; ch < out->channels; ch++) {
		if (!(st->mask & BIT(ch)))
			continue;
		for (i = 0; i < 5; i++)
			out->coef[ch][out->n_biquads[ch]][i] = coef[i];
		out->n_biquads[ch]++;
	}
	return 0;
}

int meson_aed_chain_parse(const void *buf, size_t len,
			  struct meson_aed_chain *out)
{
	return meson_aed_chain_parse_caps(buf, len, &meson_aed_sm1_caps, out);
}
EXPORT_SYMBOL_IF_KUNIT(meson_aed_chain_parse);

int meson_aed_chain_parse_caps(const void *buf, size_t len,
			       const struct audiopp_chain_caps *caps,
			       struct meson_aed_chain *out)
{
	static const struct audiopp_drc flat = { 0, 1000, 10000, 100000 };
	struct chain_ctx c = { .out = out };
	struct audiopp_chain_hdr hdr;
	unsigned int ch, i;
	int ret;

	if (!caps->biquads || caps->biquads > MESON_AED_BIQUADS)
		return -EINVAL;
	ret = audiopp_chain_header(buf, len, &hdr);
	if (ret)
		return ret;
	out->rate_hz = hdr.rate_hz;
	out->channels = hdr.channels;

	for (ch = 0; ch < MESON_AED_CHANNELS; ch++) {
		out->n_biquads[ch] = 0;
		for (i = 0; i < MESON_AED_BIQUADS; i++)
			coef_set(out->coef[ch][i], 1 << MESON_AED_COEF_FRAC);
	}

	/*
	 * Every band starts flat (a slope of 1); a DRC stage overwrites its
	 * band. A block band the chain does not use gets no signal: its
	 * crossover filter is 0.
	 */
	out->mdrc = 0;
	out->fdrc = 0;
	memset(&out->full, 0, sizeof(out->full));
	for (i = 0; i < MESON_AED_BANDS; i++) {
		ret = meson_aed_drc_regs(out->rate_hz, &flat, &out->band[i]);
		if (ret)
			return ret;
	}

	ret = audiopp_chain_walk(buf, len, 0, caps, chain_stage, &c);
	if (ret)
		return ret;

	/*
	 * The splits: none puts everything in band 0. One uses LP1/HP1 with
	 * LP2 the identity, so the bands are low and mid and the sum is the
	 * allpass LP1 - HP1.
	 */
	coef_set(out->xover[0], 1 << MESON_AED_COEF_FRAC);
	coef_set(out->xover[1], 0);
	coef_set(out->xover[2], 1 << MESON_AED_COEF_FRAC);
	coef_set(out->xover[3], 0);
	if (c.n_splits >= 1)
		ret = xover_split(out->rate_hz, c.split[0], out->xover[0],
				  out->xover[1]);
	if (!ret && c.n_splits == 2)
		ret = xover_split(out->rate_hz, c.split[1], out->xover[2],
				  out->xover[3]);
	return ret;
}
EXPORT_SYMBOL_IF_KUNIT(meson_aed_chain_parse_caps);
