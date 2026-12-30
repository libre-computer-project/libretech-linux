/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * AV1 helpers for stateless decoder drivers (drivers/media/v4l2-core/v4l2-av1.c):
 * the film-grain synthesis of the AV1 specification, 7.18.3.
 */

#ifndef _MEDIA_V4L2_AV1_H_
#define _MEDIA_V4L2_AV1_H_

#include <linux/types.h>

/* The luma grain template (AV1 LumaGrain, 7.18.3.3) of one frame. */
void v4l2_av1_generate_luma_grain_block(s32 (*luma_grain_block)[73][82],
					s32 bitdepth,
					u8 num_y_points,
					s32 grain_scale_shift,
					s32 ar_coeff_lag,
					s32 (*ar_coeffs_y)[24],
					s32 ar_coeff_shift,
					s32 grain_min,
					s32 grain_max,
					u16 random_seed);

/* The 4:2:0 chroma grain templates (CbGrain, CrGrain) of one frame. */
void v4l2_av1_generate_chroma_grain_block(s32 (*luma_grain_block)[73][82],
					  s32 (*cb_grain_block)[38][44],
					  s32 (*cr_grain_block)[38][44],
					  s32 bitdepth,
					  u8 num_y_points,
					  u8 num_cb_points,
					  u8 num_cr_points,
					  s32 grain_scale_shift,
					  s32 ar_coeff_lag,
					  s32 (*ar_coeffs_cb)[25],
					  s32 (*ar_coeffs_cr)[25],
					  s32 ar_coeff_shift,
					  s32 grain_min,
					  s32 grain_max,
					  u8 chroma_scaling_from_luma,
					  u16 random_seed);

/* An 8-bit-indexed scaling function (7.18.3.5) from its points. */
void v4l2_av1_init_scaling_function(const u8 *values, const u8 *scaling,
				    u8 num_points, u8 *scaling_lut);

#endif /* _MEDIA_V4L2_AV1_H_ */
