// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * DE2 FCE auto-contrast for the CRTC's AUTO_CONTRAST.
 *
 * The FCE of VI channel 0 counts a 256-bin luma histogram of every frame
 * (every other pixel) and maps luma through a 256-entry contrast (CE) curve.
 * At each vblank the histogram is read and the next curve computed with the
 * Allwinner BSP's models (de_fce.c auto_bws_model and auto_ce_model, with the
 * parameters of de_ce_tasklet and de_fce_info2para), then written through the
 * CE_STATUS bus switch.
 *
 * Differences from the BSP, all where its arithmetic leaves its own range:
 * the black slope limit is clamped at 256 rather than wrapping as unsigned for
 * a mean above 240; and the histogram model's thresholds are clamped to the
 * tables' index range (1-255) instead of panicking. The BSP's four slopes are not
 * kept: only the knees they place reach the curve.
 */

#include <linux/bits.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/regmap.h>
#include <linux/string.h>

#include "sun8i_fce.h"
#include "sun8i_mixer.h"

#define FCE_LOWEST_BLACK	4
#define FCE_HIGHEST_WHITE	252
#define FCE_CE_THR		21
#define FCE_PRESENT_BLACK	53
#define FCE_PRESENT_WHITE	235
#define FCE_BLACK_PERCENT	5
#define FCE_WHITE_PERCENT	4

/* de_fce_info2para auto_ce_para, by AUTO_CONTRAST value */
static const struct {
	u32 up, down, change, slope_black, slope_white;
} sun8i_fce_params[3] = {
	[1] = { 15, 15, 16, 384, 384 },	/* strong: BSP mode 1 */
	[2] = { 10, 10, 8, 300, 300 },	/* mild: BSP mode 2 */
};

static void sun8i_fce_bws(struct sun8i_fce *f, int slope_black_lmt,
			  int slope_white_lmt)
{
	struct sun8i_fce_model *m = &f->model;
	const int lowest_black = FCE_LOWEST_BLACK;
	const int highest_white = FCE_HIGHEST_WHITE;
	int total = 0, diff_hist = 0, validcnt, validsum, mean, k, tmp;
	int pd_ymin = lowest_black, pd_ymax = highest_white;
	int pd_black, pd_white, pd_ymin_fix, pd_ymax_fix;
	int pd_s1, pd_s2;
	u32 i;

	for (k = 0; k < 256; k++) {
		diff_hist += abs((int)f->hist[k] - (int)f->hist_p[k]);
		total += f->hist[k];
	}
	if (total == 0)
		m->diff_coeff = diff_hist ? 200 : 0;
	else
		m->diff_coeff = 100 * diff_hist / total;

	/* the lowest black and the highest white leave the sum and the count */
	validsum = f->sum;
	for (k = 0; k < lowest_black; k++) {
		if (validsum < (int)(f->hist[k] * k))
			break;
		validsum -= f->hist[k] * k;
	}
	for (k = 255; k > highest_white - 1; k--) {
		if (validsum < (int)(f->hist[k] * k))
			break;
		validsum -= f->hist[k] * k;
	}

	validcnt = total;
	for (k = 0; k < lowest_black; k++)
		validcnt -= f->hist[k];
	if (validcnt == 0) {
		mean = lowest_black;
	} else {
		for (k = 255; k > highest_white - 1; k--)
			validcnt -= f->hist[k];
		mean = validcnt ? validsum / validcnt : highest_white;
	}

	if (validcnt != 0) {
		int ratio_b = validcnt * FCE_BLACK_PERCENT / 100;
		int ratio_w = validcnt * FCE_WHITE_PERCENT / 100;
		int cdf_b = 0, cdf_w = 0;

		for (k = lowest_black; k < 255; k++) {
			cdf_b += f->hist[k];
			if (cdf_b > ratio_b) {
				pd_ymin = k;
				break;
			}
		}
		for (k = highest_white; k >= 0; k--) {
			cdf_w += f->hist[k];
			if (cdf_w > ratio_w) {
				pd_ymax = k;
				break;
			}
		}

		if (m->hist_mean > 16) {
			int step = max(slope_black_lmt - 256, 0);

			slope_black_lmt -= (int)m->hist_mean * step / (5 * 16);
			slope_black_lmt = max(slope_black_lmt, 256);
		}

		/* black and white do not cross the mean */
		pd_black = min(FCE_PRESENT_BLACK, mean * 3 / 2);
		pd_white = max(FCE_PRESENT_WHITE, mean);

		pd_s1 = pd_ymin < pd_black ?
			(pd_black << 8) / (pd_black - pd_ymin) : 256;
		pd_s1 = min(pd_s1, slope_black_lmt);
		pd_s2 = pd_ymax > pd_white ?
			((255 - pd_white) << 8) / (pd_ymax - pd_white) : 256;
		pd_s2 = min(pd_s2, slope_white_lmt);

		tmp = pd_black + ((pd_s1 * (pd_ymin - pd_black) + 128) >> 8);
		if (tmp > 0 && pd_ymin < pd_black && pd_ymin > 0)
			pd_ymin_fix = pd_ymin;
		else if (pd_ymin >= pd_black)
			pd_ymin_fix = 16;
		else
			pd_ymin_fix = -((pd_black << 8) - 128) / pd_s1 + pd_black;

		/* the BSP's slopes 0-3 feed nothing past here; the knees do */
		tmp = pd_white + ((pd_s2 * (pd_ymax - pd_white)) >> 8);
		if (tmp < 255 && pd_ymax > pd_white && pd_ymax < 255)
			pd_ymax_fix = pd_ymax;
		else if (pd_ymax <= pd_white)
			pd_ymax_fix = 255;
		else
			pd_ymax_fix = (((255 - pd_white) << 8) - 128) / pd_s2 +
				      pd_white;
	} else {	/* not enough pixels */
		pd_ymin_fix = 16;
		pd_black = 32;
		pd_white = 224;
		pd_ymax_fix = 240;
	}

	if (mean < 0 || pd_ymin_fix < 0 || pd_black < 0 || pd_white > 255 ||
	    pd_white < 0 || pd_ymax_fix < 0 || pd_ymax_fix > 255) {
		mean = 0;
		pd_ymin_fix = 16;
		pd_black = 32;
		pd_white = 224;
		pd_ymax_fix = 240;
	}

	m->hist_mean = mean;
	m->avg_mean_saved[m->avg_mean_idx] = mean;
	m->avg_mean_idx = (m->avg_mean_idx + 1) % SUN8I_FCE_AVG_NUM;
	m->avg_mean = 0;
	for (i = 0; i < SUN8I_FCE_AVG_NUM; i++)
		m->avg_mean += m->avg_mean_saved[i];
	m->avg_mean /= SUN8I_FCE_AVG_NUM;
	m->hist_mean_diff = (int)m->avg_mean - (int)m->hist_mean;

	m->black_thr0 = pd_ymin_fix;
	m->black_thr1 = pd_black;
	m->white_thr0 = pd_white;
	m->white_thr1 = pd_ymax_fix;
}

/* the BSP's toupdate(), its fall-through on a mean above 96 included */
static bool sun8i_fce_toupdate(int hist_mean, int hist_diff, int diff_coeff,
			       int change_thr)
{
	int diff_div = hist_diff < 0 ? 2 : 1;

	if (hist_mean > 96)
		change_thr = 3 * change_thr / diff_div;
	if (hist_mean > 64)
		change_thr = 2 * change_thr / diff_div;
	else
		change_thr = change_thr / diff_div;

	hist_diff = abs(hist_diff);

	return hist_diff > change_thr ||
	       (diff_coeff > 100 && hist_diff > change_thr / 8) ||
	       (diff_coeff > 64 && hist_diff > change_thr / 4) ||
	       (diff_coeff > 32 && hist_diff > change_thr / 2);
}

/*
 * A model threshold as a loop bound. The BSP's loops may run past
 * highest_white (a white knee of 255 is common) and those bins count, so
 * only what would index outside the tables is clamped: p[i - 1] needs i >= 1.
 */
static u32 sun8i_fce_bound(int thr)
{
	return clamp(thr, 1, 255);
}

static void sun8i_fce_ce(struct sun8i_fce *f, u32 up, u32 down, u32 change_thr)
{
	struct sun8i_fce_model *m = &f->model;
	const u32 lowest_black = FCE_LOWEST_BLACK;
	const u32 highest_white = FCE_HIGHEST_WHITE;
	u32 *hist = f->hist, *hist_r = f->hist_r, *p = f->p;
	u32 total_pixel, total_size, total_pixel_r, mean, rate, half;
	u32 black_str_lv, white_str_lv, b0, b1, w0, w1, i;
	s32 uthr, lthr;

	if (f->h % 2 == 0)
		total_size = (f->w * f->h) >> 1;
	else
		total_size = (f->w * (f->h - 1) + f->w + 1) >> 1;
	total_pixel = total_size;
	for (i = 0; i < lowest_black; i++)
		total_pixel -= hist[i];
	for (i = highest_white; i < 256; i++)
		total_pixel -= hist[i];
	if (total_size > 3 * total_pixel)
		total_size = 0;

	mean = total_pixel / (highest_white - lowest_black);

	if (mean == 0 || m->hist_mean < FCE_CE_THR || total_size == 0) {
		for (i = 0; i < 256; i++)
			f->lut[i] = i;
		return;
	}

	uthr = mean + mean * up / 100;
	lthr = mean - mean * down / 100;
	white_str_lv = lthr / 3;
	if (m->hist_mean > 96)
		black_str_lv = lthr;
	else if (m->hist_mean > 64)
		black_str_lv = lthr * 2 / 3;
	else if (m->hist_mean < 21)
		black_str_lv = lthr / 3;
	else
		black_str_lv = lthr / 3 + m->hist_mean * lthr / (64 * 3);

	b0 = sun8i_fce_bound(m->black_thr0);
	b1 = sun8i_fce_bound(m->black_thr1);
	w0 = sun8i_fce_bound(m->white_thr0);
	w1 = sun8i_fce_bound(m->white_thr1);

	i = lowest_black;
	hist_r[i] = hist[i] > mean ? mean :
		    hist[i] > black_str_lv ? hist[i] : black_str_lv;
	total_pixel_r = hist_r[i];
	p[i] = hist_r[i];

	for (i = lowest_black + 1; i < b0; i++) {	/* black zone */
		hist_r[i] = hist[i] > mean ? mean :
			    hist[i] > black_str_lv ? hist[i] : black_str_lv;
		total_pixel_r += hist_r[i];
		p[i] = p[i - 1] + hist_r[i];
	}
	for (i = b0; i < b1; i++) {
		hist_r[i] = hist[i] > mean ? mean :
			    hist[i] > (u32)lthr ? hist[i] : lthr;
		total_pixel_r += hist_r[i];
		p[i] = p[i - 1] + hist_r[i];
	}
	for (i = b1; i < w0; i++) {
		hist_r[i] = hist[i] > (u32)uthr ? uthr :
			    hist[i] > (u32)lthr ? hist[i] : lthr;
		total_pixel_r += hist_r[i];
		p[i] = p[i - 1] + hist_r[i];
	}
	for (i = w0; i < w1; i++) {			/* white zone */
		hist_r[i] = hist[i] > (u32)uthr ? uthr :
			    hist[i] > white_str_lv ? hist[i] : lthr;
		total_pixel_r += hist_r[i];
		p[i] = p[i - 1] + hist_r[i];
	}
	for (i = w1; i < highest_white; i++) {
		hist_r[i] = hist[i] > (u32)uthr ? uthr :
			    hist[i] > white_str_lv ? hist[i] : white_str_lv;
		total_pixel_r += hist_r[i];
		p[i] = p[i - 1] + hist_r[i];
	}

	if (total_pixel_r)
		rate = total_pixel * (highest_white - lowest_black) /
		       total_pixel_r;
	else
		rate = highest_white - lowest_black;
	half = rate >> 1;

	if (!sun8i_fce_toupdate(m->hist_mean, m->hist_mean_diff, m->diff_coeff,
				change_thr))
		return;

	for (i = lowest_black; i < highest_white; i++) {
		u64 v = div_u64((u64)p[i] * rate + half, total_pixel) +
			lowest_black;

		f->lut[i] = min_t(u64, v, highest_white - 1);
	}
	for (i = 0; i < lowest_black; i++)
		f->lut[i] = i;
	for (i = highest_white; i < 256; i++)
		f->lut[i] = i;
}

static void sun8i_fce_write_lut(struct regmap *regs, const u8 *lut)
{
	int i;

	regmap_write(regs, SUN8I_MIXER_FCE_CE_STATUS,
		     SUN8I_MIXER_FCE_CE_STATUS_BUS);
	for (i = 0; i < 64; i++)
		regmap_write(regs, SUN8I_MIXER_FCE_CE_LUT(i),
			     lut[4 * i] | lut[4 * i + 1] << 8 |
			     lut[4 * i + 2] << 16 | (u32)lut[4 * i + 3] << 24);
	regmap_write(regs, SUN8I_MIXER_FCE_CE_STATUS, 0);
}

/*
 * AUTO_CONTRAST (0 off) for a VI plane output of w x h (0 when not visible).
 * Any change restarts the model from an identity curve, as the BSP does when
 * its auto-contrast setting changes.
 */
void sun8i_fce_set(struct sun8i_mixer *mixer, u8 mode, u32 w, u32 h)
{
	struct sun8i_fce *f = mixer->fce;
	struct regmap *regs = mixer->engine.regs;
	unsigned long flags;
	int i;

	if (mode >= ARRAY_SIZE(sun8i_fce_params) || !w || !h)
		mode = 0;

	spin_lock_irqsave(&f->lock, flags);
	if (mode == f->mode && (!mode || (w == f->w && h == f->h)))
		goto out;

	f->mode = mode;
	if (!mode) {
		regmap_write(regs, SUN8I_MIXER_FCE_EN, 0);
		goto out;
	}

	f->w = w;
	f->h = h;
	f->frames = 0;
	memset(f->hist, 0, sizeof(f->hist));
	memset(&f->model, 0, sizeof(f->model));
	for (i = 0; i < 256; i++)
		f->lut[i] = i;

	regmap_write(regs, SUN8I_MIXER_FCE_SIZE, SUN8I_MIXER_FCE_SIZE_VAL(w, h));
	sun8i_fce_write_lut(regs, f->lut);
	memcpy(f->lut_hw, f->lut, sizeof(f->lut));
	regmap_write(regs, SUN8I_MIXER_FCE_EN, SUN8I_MIXER_FCE_EN_ENABLE |
		     SUN8I_MIXER_FCE_HIST_EN | SUN8I_MIXER_FCE_CE_EN);
out:
	spin_unlock_irqrestore(&f->lock, flags);
}

/* at vblank: read the frame's histogram, write the next curve */
void sun8i_fce_vblank(struct sun8i_mixer *mixer)
{
	struct sun8i_fce *f = mixer->fce;
	struct regmap *regs = mixer->engine.regs;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&f->lock, flags);
	if (!f->mode)
		goto out;

	/*
	 * The curve the last vblank computed goes in first, and only when it
	 * changed: while CE_STATUS hands the table to the bus, the lines being
	 * scanned out are not mapped through it, so a write that outlasts the
	 * blanking tears the top of the next frame (seen on the H5, whose
	 * histogram read and model run used to precede it).
	 */
	if (memcmp(f->lut_hw, f->lut, sizeof(f->lut))) {
		sun8i_fce_write_lut(regs, f->lut);
		memcpy(f->lut_hw, f->lut, sizeof(f->lut));
	}

	memcpy(f->hist_p, f->hist, sizeof(f->hist));
	regmap_bulk_read(regs, SUN8I_MIXER_FCE_HIST(0), f->hist, 256);
	for (i = 0; i < 256; i++)
		f->hist[i] &= SUN8I_MIXER_FCE_HIST_MASK;
	regmap_read(regs, SUN8I_MIXER_FCE_HIST_SUM, &f->sum);

	/* the BSP models a frame once three histograms have been read */
	if (f->frames < 3)
		f->frames++;
	if (f->frames < 3)
		goto out;

	sun8i_fce_bws(f, sun8i_fce_params[f->mode].slope_black,
		      sun8i_fce_params[f->mode].slope_white);
	sun8i_fce_ce(f, sun8i_fce_params[f->mode].up,
		     sun8i_fce_params[f->mode].down,
		     sun8i_fce_params[f->mode].change);
out:
	spin_unlock_irqrestore(&f->lock, flags);
}
