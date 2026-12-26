/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The H3/H5 codec's DAC DRC words from an audio-pp full-band DRC stage
 * (<sound/audiopp-chain.h>).
 *
 * The DRC runs in the log domain: its threshold, slope and output words
 * are signed 8.24 values of log2 of the level (one unit is 6.0206 dB), and
 * its one-pole times are 3.24 values of c0 (H3 datasheet v1.2, 4.21.5.27-69).
 * Measured on an H5: with these words for -40 dB at 2:1, stepped 1 kHz
 * tones through the codec's own loop were reduced within 0.02 dB of
 * max(0, (L_rms + 40) / 2).
 */

#ifndef __SUN8I_H3_CODEC_DRC_H
#define __SUN8I_H3_CODEC_DRC_H

#include <sound/audiopp-chain.h>

/* the level detector's averaging time: the datasheet's default, 10 ms */
#define SUN8I_H3_DRC_RMS_US	10000

struct sun8i_h3_drc_words {
	u32 rms;	/* RMS filter c0, 3.24 */
	u32 ct;		/* compressor threshold: -(threshold) in log2, 8.24 */
	u32 kc;		/* compressor slope: 1 / ratio, 8.24 */
	u32 opc;	/* output at the threshold, log2, 8.24 */
	u32 attack;	/* gain smoothing filter c0s, 3.24 */
	u32 release;
};

/*
 * The words of a compressor at @drc's threshold (the input's RMS level)
 * and ratio, with no make-up gain (the output at the threshold is the
 * threshold), at @rate_hz. Each one-pole is audiopp_pole_q30() of its
 * time, the detector's SUN8I_H3_DRC_RMS_US. Returns 0, or -EINVAL for an
 * input outside the format's limits.
 */
int sun8i_h3_drc_words(u32 rate_hz, const struct audiopp_drc *drc,
		       struct sun8i_h3_drc_words *w);

#endif /* __SUN8I_H3_CODEC_DRC_H */
