/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * DE2 FCE auto-contrast: the mixer's luma histogram turned into a contrast
 * (CE) curve every frame, after the Allwinner BSP (de_fce.c).
 */

#ifndef _SUN8I_FCE_H_
#define _SUN8I_FCE_H_

#include <linux/spinlock.h>
#include <linux/types.h>

struct sun8i_mixer;

#define SUN8I_FCE_AVG_NUM	8

/* the BSP's hist_data: what one frame's histogram model leaves the next */
struct sun8i_fce_model {
	u32	hist_mean;
	int	hist_mean_diff;
	u32	avg_mean_saved[SUN8I_FCE_AVG_NUM];
	u32	avg_mean_idx;
	u32	avg_mean;
	int	diff_coeff;
	int	black_thr0, black_thr1, white_thr0, white_thr1;
};

struct sun8i_fce {
	spinlock_t		lock;	/* commit vs vblank */
	u8			mode;	/* AUTO_CONTRAST: 0 off, 1 strong, 2 mild */
	u32			w, h;
	unsigned int		frames;	/* histograms read since enable */
	u32			sum;
	u32			hist[256], hist_p[256];
	u32			hist_r[256], p[256];
	u8			lut[256];	/* the model's latest curve */
	u8			lut_hw[256];	/* the curve in the block */
	struct sun8i_fce_model	model;
};

void sun8i_fce_set(struct sun8i_mixer *mixer, u8 mode, u32 w, u32 h);
void sun8i_fce_vblank(struct sun8i_mixer *mixer);

#endif /* _SUN8I_FCE_H_ */
