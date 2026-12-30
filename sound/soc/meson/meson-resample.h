/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Amlogic G12A/SM1 audio resampler: the interface a capture FIFO uses.
 */

#ifndef _MESON_RESAMPLE_H
#define _MESON_RESAMPLE_H

#include <linux/err.h>

struct device;
struct meson_resample;

#if IS_REACHABLE(CONFIG_SND_MESON_RESAMPLE)
struct meson_resample *devm_meson_resample_get(struct device *dev,
					       unsigned int *src);
int meson_resample_start(struct meson_resample *rs, unsigned int src,
			 unsigned int in_rate, unsigned int out_rate,
			 unsigned int channels);
void meson_resample_stop(struct meson_resample *rs);
#else
static inline struct meson_resample *
devm_meson_resample_get(struct device *dev, unsigned int *src)
{
	return NULL;
}

static inline int meson_resample_start(struct meson_resample *rs,
				       unsigned int src, unsigned int in_rate,
				       unsigned int out_rate,
				       unsigned int channels)
{
	return -EOPNOTSUPP;
}

static inline void meson_resample_stop(struct meson_resample *rs)
{
}
#endif

#endif /* _MESON_RESAMPLE_H */
