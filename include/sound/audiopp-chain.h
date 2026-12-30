/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
/*
 * The audio-pp chain format, v1: a playback processing chain in physical
 * units, written as one blob to a codec's bytes control. Every backend
 * (an EQ/DRC block, or the CPU fallback in userspace) reads it through
 * audiopp_chain_walk(), so the format's rules live in one place and each
 * backend only turns stages into its own register words.
 *
 * Integer arithmetic only, so the same source builds in the kernel and in
 * userspace (libaudiopp).
 *
 * Layout, little-endian:
 *   header   u32 magic "AECH", u16 version, u16 stages, u32 rate_hz,
 *            u16 channels, u16 0
 *   stage    u16 type, u16 channel mask, u32 payload length, payload
 */

#ifndef __SOUND_AUDIOPP_CHAIN_H
#define __SOUND_AUDIOPP_CHAIN_H

#include <linux/types.h>

#define AUDIOPP_CHAIN_MAGIC	0x48434541	/* "AECH" */
#define AUDIOPP_CHAIN_VERSION	1
#define AUDIOPP_CHAIN_HDR	16
#define AUDIOPP_STAGE_HDR	8

enum audiopp_stage_type {
	AUDIOPP_STAGE_BIQUAD = 1,
	AUDIOPP_STAGE_CROSSOVER,
	AUDIOPP_STAGE_BAND_DRC,
	AUDIOPP_STAGE_FULL_DRC,
	AUDIOPP_STAGE_GAIN,
};

/* Payload lengths */
#define AUDIOPP_BIQUAD_STAGE	16	/* kind, f0, Q, gain */
#define AUDIOPP_GAIN_STAGE	4	/* gain */
#define AUDIOPP_XOVER_STAGE	4	/* bytes per split */
#define AUDIOPP_DRC_STAGE	20	/* band, threshold, ratio, attack, release */
#define AUDIOPP_FULL_DRC_STAGE	16	/* threshold, ratio, attack, release */

#define AUDIOPP_CHANNELS	2
#define AUDIOPP_BANDS		3	/* a crossover makes two or three */

/* Biquad kinds, numbered as in the v1 format */
enum audiopp_bq_kind {
	AUDIOPP_BQ_PEAK = 1,
	AUDIOPP_BQ_LOW_SHELF,
	AUDIOPP_BQ_HIGH_SHELF,
	AUDIOPP_BQ_LOW_PASS,
	AUDIOPP_BQ_HIGH_PASS,
	AUDIOPP_BQ_BAND_PASS,
	AUDIOPP_BQ_NOTCH,
};

struct audiopp_biquad {
	u32 kind;	/* enum audiopp_bq_kind */
	s32 f0_mhz;	/* centre or corner frequency, millihertz */
	s32 q_milli;	/* Q, thousandths */
	s32 gain_mdb;	/* gain, millidecibels: peak and shelves only */
};

/*
 * A DRC (a band of the multiband DRC, or the full-band DRC) in physical
 * units: a hard knee at @threshold_mdb, the input's RMS level in dBFS (a
 * full-scale square wave is 0 dB), above which the output level rises
 * 1000/@ratio_milli dB per dB. @attack_us and @release_us are the gain's
 * 10-90 % times (see audiopp_pole_q30()).
 */
struct audiopp_drc {
	s32 threshold_mdb;
	u32 ratio_milli;
	u32 attack_us;
	u32 release_us;
};

/* Input limits; a stage outside them is refused with -EINVAL */
#define AUDIOPP_RATE_MIN	8000
#define AUDIOPP_RATE_MAX	192000
#define AUDIOPP_Q_MIN		100	/* 0.1 */
#define AUDIOPP_Q_MAX		100000	/* 100 */
#define AUDIOPP_GAIN_MAX	48000	/* +-48 dB */
#define AUDIOPP_DRC_THD_MIN	(-90000)
#define AUDIOPP_DRC_THD_MAX	0
#define AUDIOPP_DRC_RATIO_MIN	1000	/* 1:1 */
#define AUDIOPP_DRC_RATIO_MAX	100000	/* 100:1 */
#define AUDIOPP_DRC_TIME_MIN	100	/* us */
#define AUDIOPP_DRC_TIME_MAX	10000000

/* One stage as the walk hands it to a backend, its inputs within the limits */
struct audiopp_stage {
	u16 type;	/* enum audiopp_stage_type */
	u16 mask;	/* channels it applies to */
	union {
		struct audiopp_biquad bq;	/* AUDIOPP_STAGE_BIQUAD */
		s32 gain_mdb;			/* AUDIOPP_STAGE_GAIN */
		struct {			/* AUDIOPP_STAGE_CROSSOVER */
			u32 n_splits;		/* 1 or 2 */
			s32 f0_mhz[2];		/* ascending */
		} xover;
		struct {			/* AUDIOPP_STAGE_BAND_DRC */
			u32 band;		/* < the crossover's bands */
			struct audiopp_drc drc;
		} band;
		struct audiopp_drc full;	/* AUDIOPP_STAGE_FULL_DRC */
	};
};

/*
 * What a backend can run:
 * @biquads:   biquad and gain stages per channel (each takes one slot of
 *             every channel in its mask); 0 for a backend with no EQ
 * @multiband: crossover and band DRC stages
 * @fullband:  a full-band DRC stage
 */
struct audiopp_chain_caps {
	u32 biquads;
	bool multiband;
	bool fullband;
};

struct audiopp_chain_hdr {
	u32 rate_hz;
	u32 channels;
};

/*
 * Reads a v1 chain's header into @hdr. Returns 0, or -EINVAL for a bad
 * magic, version, length, rate (outside AUDIOPP_RATE_MIN..MAX) or channel
 * count (1..AUDIOPP_CHANNELS).
 */
int audiopp_chain_header(const void *buf, size_t len,
			 struct audiopp_chain_hdr *hdr);

/*
 * Checks a v1 chain against the format and @caps, calling @fn for each
 * stage in order with @ctx. The rules, each refused with -EINVAL:
 *  - the header as audiopp_chain_header();
 *  - a stage's mask is not 0 and names only the chain's channels, and its
 *    payload has its type's length and fits the blob; unknown types;
 *  - biquad and gain stages come before every crossover, DRC stage, and
 *    take no more than @caps->biquads slots on any channel;
 *  - a crossover (at most one; one or two ascending splits) comes before
 *    every band DRC; a band DRC names a band the crossover makes (band 0
 *    without one), once; both apply to every channel and need
 *    @caps->multiband;
 *  - a full-band DRC (at most one) applies to every channel and needs
 *    @caps->fullband;
 *  - a biquad's kind is one of enum audiopp_bq_kind, every input is
 *    within the limits above (a biquad's f0 also above 0 and below the
 *    chain's Nyquist frequency), and no bytes follow the last stage.
 *
 * A chain keeps its physical units at any rate: a non-zero @rate_hz
 * (within the limits) replaces the header's, as for a stream at another
 * rate, and @fn's @hdr carries it.
 *
 * Returns 0; -EINVAL; or what @fn returns, which stops the walk when it
 * is not 0.
 */
int audiopp_chain_walk(const void *buf, size_t len, u32 rate_hz,
		       const struct audiopp_chain_caps *caps,
		       int (*fn)(void *ctx, const struct audiopp_chain_hdr *hdr,
				 const struct audiopp_stage *st),
		       void *ctx);

/*
 * The format's time constant: c0 = 1 - 9^(-1 / (t fs)) of the one-pole
 * y += c0 (x - y), whose step response rises from 10 % to 90 % in
 * @t_us at @rate_hz, for a rate and time within the limits. Signed Q30.
 */
s64 audiopp_pole_q30(u32 rate_hz, u32 t_us);

/* 2^@y, Q30 in and out, for |y| < 8 */
s64 audiopp_exp2_q30(s64 y);

#endif /* __SOUND_AUDIOPP_CHAIN_H */
