// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
//
// The audio-pp chain format, v1: its parser and its time constant, shared
// by every backend that runs a chain (see <sound/audiopp-chain.h>).
//
// Working values are signed Q30 in 64 bits; products go through 128-bit
// intermediates (mul_u64_u64_shr, mul_u64_u64_div_u64). 2^x is a Taylor
// series on a reduced argument, truncated well below the Q30 step.

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/string.h>
#include <sound/audiopp-chain.h>

#define Q		30
#define ONE		(1LL << Q)
#define LN2_Q30		744261118LL	/* round(ln 2 2^30) */
#define LOG2_9_Q30	3403681053ULL	/* round(log2(9) 2^30) */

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

s64 audiopp_exp2_q30(s64 y)
{
	s64 n = y >> Q;			/* floor */
	s64 z = qmul(y - n * ONE, LN2_Q30);	/* [0, ln 2) */
	s64 e = ONE;
	int k;

	/* e^z = 1 + z (1 + z/2 (1 + z/3 (...))), through z^14 */
	for (k = 14; k >= 1; k--)
		e = ONE + div_s64(qmul(z, e), k);

	if (n >= 0)
		return e << n;
	return (e + (1LL << (-n - 1))) >> -n;
}
EXPORT_SYMBOL_GPL(audiopp_exp2_q30);

/* c0 = 1 - 2^(-log2(9) / (t fs)) */
s64 audiopp_pole_q30(u32 rate_hz, u32 t_us)
{
	s64 y = -(s64)mul_u64_u64_div_u64(LOG2_9_Q30, 1000000,
					  (u64)t_us * rate_hz);

	return ONE - audiopp_exp2_q30(y);
}
EXPORT_SYMBOL_GPL(audiopp_pole_q30);

static u16 rd16(const u8 *p)
{
	return p[0] | p[1] << 8;
}

static u32 rd32(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

static s32 rds32(const u8 *p)
{
	return (s32)rd32(p);
}

static bool rate_ok(u32 rate_hz)
{
	return rate_hz >= AUDIOPP_RATE_MIN && rate_hz <= AUDIOPP_RATE_MAX;
}

/* above 0 and below Nyquist */
static bool f0_ok(u32 rate_hz, s32 f0_mhz)
{
	return f0_mhz > 0 && (u64)f0_mhz * 2 < (u64)rate_hz * 1000;
}

static bool gain_ok(s32 gain_mdb)
{
	return gain_mdb >= -AUDIOPP_GAIN_MAX && gain_mdb <= AUDIOPP_GAIN_MAX;
}

static bool drc_ok(const struct audiopp_drc *d)
{
	return d->threshold_mdb >= AUDIOPP_DRC_THD_MIN &&
	       d->threshold_mdb <= AUDIOPP_DRC_THD_MAX &&
	       d->ratio_milli >= AUDIOPP_DRC_RATIO_MIN &&
	       d->ratio_milli <= AUDIOPP_DRC_RATIO_MAX &&
	       d->attack_us >= AUDIOPP_DRC_TIME_MIN &&
	       d->attack_us <= AUDIOPP_DRC_TIME_MAX &&
	       d->release_us >= AUDIOPP_DRC_TIME_MIN &&
	       d->release_us <= AUDIOPP_DRC_TIME_MAX;
}

static void rd_drc(const u8 *p, struct audiopp_drc *d)
{
	d->threshold_mdb = rds32(p);
	d->ratio_milli = rd32(p + 4);
	d->attack_us = rd32(p + 8);
	d->release_us = rd32(p + 12);
}

int audiopp_chain_header(const void *buf, size_t len,
			 struct audiopp_chain_hdr *hdr)
{
	const u8 *p = buf;

	if (len < AUDIOPP_CHAIN_HDR ||
	    rd32(p) != AUDIOPP_CHAIN_MAGIC ||
	    rd16(p + 4) != AUDIOPP_CHAIN_VERSION ||
	    rd16(p + 14) != 0)
		return -EINVAL;

	hdr->rate_hz = rd32(p + 8);
	hdr->channels = rd16(p + 12);
	if (!rate_ok(hdr->rate_hz) ||
	    hdr->channels < 1 || hdr->channels > AUDIOPP_CHANNELS)
		return -EINVAL;
	return 0;
}
EXPORT_SYMBOL_GPL(audiopp_chain_header);

int audiopp_chain_walk(const void *buf, size_t len, u32 rate_hz,
		       const struct audiopp_chain_caps *caps,
		       int (*fn)(void *ctx, const struct audiopp_chain_hdr *hdr,
				 const struct audiopp_stage *st),
		       void *ctx)
{
	const u8 *p = buf, *end = p + len;
	struct audiopp_chain_hdr hdr;
	u32 slots[AUDIOPP_CHANNELS] = { 0 };
	unsigned int n_stages, s, ch, i, n_splits = 0, bands_set = 0;
	bool xover = false, fdrc = false, eq_done = false;
	u32 all_ch;
	int ret;

	ret = audiopp_chain_header(buf, len, &hdr);
	if (ret)
		return ret;
	if (rate_hz) {
		if (!rate_ok(rate_hz))
			return -EINVAL;
		hdr.rate_hz = rate_hz;
	}
	n_stages = rd16(p + 6);
	all_ch = (1U << hdr.channels) - 1;

	p += AUDIOPP_CHAIN_HDR;
	for (s = 0; s < n_stages; s++) {
		struct audiopp_stage st;
		u32 plen;

		if (end - p < AUDIOPP_STAGE_HDR)
			return -EINVAL;
		memset(&st, 0, sizeof(st));
		st.type = rd16(p);
		st.mask = rd16(p + 2);
		plen = rd32(p + 4);
		p += AUDIOPP_STAGE_HDR;
		if (plen > (size_t)(end - p) || !st.mask || (st.mask & ~all_ch))
			return -EINVAL;

		switch (st.type) {
		case AUDIOPP_STAGE_BIQUAD:
			if (plen != AUDIOPP_BIQUAD_STAGE || eq_done)
				return -EINVAL;
			st.bq.kind = rd32(p);
			st.bq.f0_mhz = rds32(p + 4);
			st.bq.q_milli = rds32(p + 8);
			st.bq.gain_mdb = rds32(p + 12);
			if (st.bq.kind < AUDIOPP_BQ_PEAK ||
			    st.bq.kind > AUDIOPP_BQ_NOTCH ||
			    !f0_ok(hdr.rate_hz, st.bq.f0_mhz) ||
			    st.bq.q_milli < AUDIOPP_Q_MIN ||
			    st.bq.q_milli > AUDIOPP_Q_MAX ||
			    !gain_ok(st.bq.gain_mdb))
				return -EINVAL;
			break;
		case AUDIOPP_STAGE_GAIN:
			if (plen != AUDIOPP_GAIN_STAGE || eq_done)
				return -EINVAL;
			st.gain_mdb = rds32(p);
			if (!gain_ok(st.gain_mdb))
				return -EINVAL;
			break;
		case AUDIOPP_STAGE_CROSSOVER:
			/* once, after the EQ, before any band DRC, every channel */
			if (!caps->multiband || xover || bands_set ||
			    st.mask != all_ch ||
			    (plen != AUDIOPP_XOVER_STAGE &&
			     plen != 2 * AUDIOPP_XOVER_STAGE))
				return -EINVAL;
			st.xover.n_splits = plen / AUDIOPP_XOVER_STAGE;
			for (i = 0; i < st.xover.n_splits; i++) {
				st.xover.f0_mhz[i] = rds32(p + AUDIOPP_XOVER_STAGE * i);
				if (!f0_ok(hdr.rate_hz, st.xover.f0_mhz[i]))
					return -EINVAL;
			}
			if (st.xover.n_splits == 2 &&
			    st.xover.f0_mhz[0] >= st.xover.f0_mhz[1])
				return -EINVAL;
			xover = true;
			n_splits = st.xover.n_splits;
			eq_done = true;
			break;
		case AUDIOPP_STAGE_BAND_DRC:
			if (!caps->multiband || plen != AUDIOPP_DRC_STAGE ||
			    st.mask != all_ch)
				return -EINVAL;
			st.band.band = rd32(p);
			if (st.band.band > n_splits ||
			    (bands_set & BIT(st.band.band)))
				return -EINVAL;
			rd_drc(p + 4, &st.band.drc);
			if (!drc_ok(&st.band.drc))
				return -EINVAL;
			bands_set |= BIT(st.band.band);
			eq_done = true;
			break;
		case AUDIOPP_STAGE_FULL_DRC:
			/* once, after the EQ, every channel */
			if (!caps->fullband || fdrc ||
			    plen != AUDIOPP_FULL_DRC_STAGE || st.mask != all_ch)
				return -EINVAL;
			rd_drc(p, &st.full);
			if (!drc_ok(&st.full))
				return -EINVAL;
			fdrc = true;
			eq_done = true;
			break;
		default:
			return -EINVAL;
		}

		/* biquad and gain stages take one slot of each channel named */
		if (st.type == AUDIOPP_STAGE_BIQUAD ||
		    st.type == AUDIOPP_STAGE_GAIN) {
			for (ch = 0; ch < hdr.channels; ch++)
				if ((st.mask & BIT(ch)) &&
				    slots[ch] == caps->biquads)
					return -EINVAL;
			for (ch = 0; ch < hdr.channels; ch++)
				if (st.mask & BIT(ch))
					slots[ch]++;
		}

		ret = fn(ctx, &hdr, &st);
		if (ret)
			return ret;
		p += plen;
	}

	/* trailing bytes mean the stage count and the payload disagree */
	if (p != end)
		return -EINVAL;
	return 0;
}
EXPORT_SYMBOL_GPL(audiopp_chain_walk);

MODULE_DESCRIPTION("audio-pp chain format parser");
MODULE_LICENSE("Dual MIT/GPL");
