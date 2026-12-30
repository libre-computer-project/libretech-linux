/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Shared VP9 backward probability adaptation for Amlogic VDEC_HEVC
 * (used by both stateful codec_vp9 and stateless codec_vp9_lc).
 */

#ifndef __CODEC_VP9_PROBS_H_
#define __CODEC_VP9_PROBS_H_

void meson_vp9_adapt_coef_probs(int prev_kf, int cur_kf, int pre_fc,
				unsigned int *prev_prob,
				unsigned int *cur_prob,
				unsigned int *count);

#endif
