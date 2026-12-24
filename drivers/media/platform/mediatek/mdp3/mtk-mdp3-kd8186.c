// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT8186 kernel-direct MDP config: the img_config_8195 the MT8186 SCP
 * (corsola_scp) returns for a frame, computed on the AP.
 *
 * MT8186 runs one pipe, RDMA0 -> HDR0 -> AAL0 -> RSZ0 -> TDSHP0 -> MDPOT0 ->
 * WROT0. RSZ0 scales (bypassed for a same-size frame), TDSHP0 is bypassed,
 * WROT0 rotates; every engine works in the source orientation, and only the
 * WROT plane offsets see the rotated output. An unscaled 32-bit RGB to 32-bit
 * RGB frame uses RDMA0 -> WROT0 alone (kd_copy). An unscaled frame is cut
 * into columns of the RDMA width (kd_tile_w), one subframe each; a frame
 * with RSZ0 active (a scale, or a crop off the origin) is cut into the
 * overlapping columns of MediaTek's tile scheduler (mdp_tile_core.c, run
 * with the MT8186 limits, kd_sched_run). The words are the ones the stock
 * SCP writes, checked per frame against its config (debugfs
 * mtk-mdp3/cfg8195_snapshot) over the format matrix, scaled, cropped,
 * rotated, flipped, wide and block-source sets. This file builds both in
 * the kernel and on the host, where mdp-kd8186-host.c checks it against
 * saved SCP configs.
 *
 * Covered: one input, one output, any crop and scale the driver accepts,
 * rotation 0/90/180/270 with or without a horizontal flip, in any number of
 * columns up to the SCP ABI's subframes. Anything else (several inputs or
 * outputs, sub-pixel crops, other flags) returns -EOPNOTSUPP and the caller
 * keeps the SCP path.
 */
#ifdef __KERNEL__
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/string.h>
#endif
#include "mtk-mdp3-kd8186.h"
#include "mdp_tile_core.h"
#include "mdp_tile_comp.h"

/* enum mdp_color bit fields, as mtk-mdp3-regs.h decodes them. */
#define KD_COLOR_IS_UFP(c)	(((c) >> 25) & 1)
#define KD_COLOR_IS_BLOCK(c)	(((c) >> 23) & 1)
#define KD_COLOR_PLANES(c)	(((c) >> 21) & 3)
#define KD_COLOR_HSUB(c)	(((c) >> 19) & 3)
#define KD_COLOR_VSUB(c)	(((c) >> 18) & 1)
#define KD_COLOR_BITS(c)	(((c) >> 8) & 0x3ff)
#define KD_COLOR_GROUP(c)	(((c) >> 6) & 3)
#define KD_COLOR_SWAP(c)	(((c) >> 5) & 1)
#define KD_COLOR_HW(c)		((c) & 0x1f)
#define KD_COLOR_IS_RGB(c)	(KD_COLOR_GROUP(c) == 0)
#define KD_COLOR_IS_YUV(c)	(KD_COLOR_GROUP(c) == 1)

/* The path, in MT8195 inner component ids (as the SCP config is unpacked). */
static const u32 kd8186_path[] = { 12, 13, 14, 16, 18, 22, 23 };
#define KD_RDMA		0
#define KD_HDR		1
#define KD_AAL		2
#define KD_RSZ		3
#define KD_TDSHP	4
#define KD_MDPOT	5
#define KD_WROT		6
#define KD_NCOMP	7

/* The SCP cuts a frame into columns, left to right, of at most 1024 pixels
 * halved for each chroma subsampling of the source: 256 for 4:2:0 (384 wide
 * is 256 + 128, 1920 is seven of 256 and one of 128), 512 for 4:2:2, 1024
 * for RGB and grey. */
static u32 kd_tile_w(u32 src_fmt)
{
	return 1024 >> (KD_COLOR_HSUB(src_fmt) + KD_COLOR_VSUB(src_fmt));
}

/* A frame: source iw x ih, scaled (still source orientation) sw x sh, output
 * buffer ow x oh (sw x sh turned by rot), cut into n columns of tw. */
struct kd_geom {
	u32 iw, ih, sw, sh, ow, oh, rot, n, tw, flip, fw, fh;
};

/* One column: left edge x, width w, index t of n. */
struct kd_tile {
	u32 x, w, t, n;
};

static u32 kd_hw(u32 w, u32 h)
{
	return (h << 16) | w;
}

static bool kd_is_grey(u32 c)
{
	return KD_COLOR_IS_YUV(c) && KD_COLOR_PLANES(c) == 1 &&
	       KD_COLOR_HSUB(c) == 0 && KD_COLOR_HW(c) == 7;
}

/* Bytes from the left edge of plane p to pixel column x of format c. A plane
 * the format does not have is zero bytes wide. */
static u32 kd_plane_bytes(u32 c, u32 p, u32 x)
{
	u32 np = KD_COLOR_PLANES(c);
	u32 b = x * KD_COLOR_BITS(c) / 8;

	if (p == 0 || np == 2)
		return b;
	if (np == 3)
		return b >> KD_COLOR_HSUB(c);
	return 0;
}

static void kd_rdma(const struct img_image_buffer *in, u32 dst_fmt,
		    struct mdp_rdma_data_8195 *r)
{
	u32 c = in->format.colorformat;
	u32 np = KD_COLOR_PLANES(c);
	u32 i;

	r->src_ctrl = KD_COLOR_HW(c) | (KD_COLOR_SWAP(c) << 14) |
		      (KD_COLOR_IS_BLOCK(c) << 15);
	/* 0x600 is set except for a linear 4:2:0 source going to anything but
	 * 4:2:0 (RGB, grey, 4:2:2); a block source always has it. */
	if (!(KD_COLOR_IS_YUV(c) && KD_COLOR_VSUB(c) && !KD_COLOR_IS_BLOCK(c)) ||
	    (KD_COLOR_IS_YUV(dst_fmt) && KD_COLOR_VSUB(dst_fmt)))
		r->src_ctrl |= 0x600;
	r->control = KD_COLOR_IS_BLOCK(c) ? 0x10 : 0x1010;
	for (i = 0; i < np && i < IMG_MAX_PLANES; i++) {
		r->iova[i] = in->iova[i];
		r->iova_end[i] = in->iova[i] + in->format.plane_fmt[i].size;
	}
	r->mf_bkgd = in->format.plane_fmt[0].stride;
	if (np > 1)
		r->sf_bkgd = in->format.plane_fmt[1].stride;
	if (KD_COLOR_IS_RGB(c))
		r->transform = 0x10000;
	/* A UFO-compressed block source (MT21): the decoder reads its length
	 * tables at the end of each plane. */
	if (KD_COLOR_IS_UFP(c)) {
		r->comp_ctrl = 0x80000000;
		r->ufo_dec_y = r->iova_end[0];
		r->ufo_dec_c = r->iova_end[1];
	}
}

/*
 * Bits 31..28 of the WROT control word, by output class and rotation (0, 90,
 * 180, 270): the chroma sample selection for a subsampled output, and the RGB
 * output bits. A flipped frame (WROT bit 24; a vertical flip arrives as a
 * horizontal one turned 180) has its own entries.
 */
static u32 kd_wrot_sel(u32 c, const struct kd_geom *g)
{
	static const u8 sel420[2][4] = { { 0x0, 0x4, 0x5, 0x1 },
					 { 0x1, 0x0, 0x4, 0x5 } };
	static const u8 sel422[2][4] = { { 0x8, 0x6, 0x9, 0x2 },
					 { 0x9, 0x2, 0x8, 0x6 } };
	u32 r = g->rot / 90;

	if (KD_COLOR_IS_RGB(c))
		return 0xa;
	if (kd_is_grey(c))
		return 0;
	return KD_COLOR_VSUB(c) ? sel420[g->flip][r] : sel422[g->flip][r];
}

static void kd_wrot_strides(const struct img_image_buffer *out,
			    struct mdp_wrot_data_8195 *wr)
{
	u32 np = KD_COLOR_PLANES(out->format.colorformat);

	wr->stride[0] = out->format.plane_fmt[0].stride;
	if (np == 2) {
		wr->stride[1] = out->format.plane_fmt[1].stride;
		wr->stride[2] = out->format.plane_fmt[1].stride;
	} else if (np == 3) {
		wr->stride[1] = out->format.plane_fmt[1].stride;
		wr->stride[2] = out->format.plane_fmt[2].stride;
	}
}

/*
 * The byte the WROT writes first in each output plane for the column that
 * starts at source column x: where the source pixel (x, 0) lands once the
 * frame is turned clockwise by rot and then mirrored left-right by flip. At
 * 0 that is (x, 0), at 90 (ow - 1, x), at 180 (ow - 1 - x, oh - 1), at 270
 * (0, oh - 1 - x), and the flip takes X to ow - 1 - X. Where the output row
 * runs right to left (90 and 180, either one flipped back) the offset is the
 * pixel's last byte. A plane the format does not have counts as zero bytes
 * wide, one row high and zero bytes apart, as the SCP computes it.
 */
static void kd_wrot_rot_offsets(u32 c, struct mdp_wrot_data_8195 *wr,
				const struct kd_geom *g, u32 t, u32 x)
{
	u32 np = KD_COLOR_PLANES(c);
	bool rev = (g->rot == 90 || g->rot == 180) ^ !!g->flip;
	u32 p;

	for (p = 0; p < IMG_MAX_PLANES; p++) {
		u32 rows = p == 0 ? g->oh :
			   np > 1 ? g->oh >> KD_COLOR_VSUB(c) : 1;
		u32 xr = p == 0 ? x : np > 1 ? x >> KD_COLOR_VSUB(c) : 0;
		u32 X, Y;

		switch (g->rot) {
		case 90:
			X = g->ow - 1;
			Y = xr;
			break;
		case 180:
			X = g->ow - 1 - x;
			Y = rows - 1;
			break;
		case 270:
			X = 0;
			Y = rows - 1 - xr;
			break;
		default:
			X = x;
			Y = 0;
			break;
		}
		if (g->flip)
			X = g->ow - 1 - X;
		wr->subfrms[t].offset[p] = Y * wr->stride[p] +
			(rev ? kd_plane_bytes(c, p, X + 1) - 1 : kd_plane_bytes(c, p, X));
	}
}

static u32 kd_ceil(u32 n, u32 d)
{
	return (n + d - 1) / d;
}

/*
 * VIDO_MAIN_BUF_SIZE line count for a column w wide: the output class's
 * default (32 for RGB and packed YUV, 64 for grey and 4:2:0, 48 for 4:2:2),
 * lowered by 4 until the luma block, ceil(w / lines) * lines wide and lines
 * high, fits the luma buffer (16384 for a one-plane output, 32768 otherwise)
 * and the chroma block fits 12288. The method is MediaTek's WROT buffer check
 * (AIoT mtk-v6.6 mdp_alg_wrot.c wrot_check_buf); the sizes are the MT8186
 * engine's, read off the SCP's configs.
 */
static u32 kd_wrot_lines(u32 c, u32 w, u32 rot)
{
	u32 np = KD_COLOR_PLANES(c);
	u32 ysize = np == 1 ? 16384 : 32768;
	u32 l;

	if (KD_COLOR_IS_RGB(c) || np == 1)
		l = kd_is_grey(c) ? 64 : 32;
	else
		l = KD_COLOR_VSUB(c) ? 64 : 48;
	/* never more lines than the column is wide, rounded up to 4 */
	if (l > ((w + 3) & ~3u))
		l = (w + 3) & ~3u;
	for (; l > 4; l -= 4) {
		u32 uvw, uvl;

		if (kd_ceil(w, l) * l * l > ysize)
			continue;
		if (np == 1)
			break;
		if (KD_COLOR_VSUB(c)) {
			uvw = w >> 1;
			uvl = l >> 1;
		} else if (rot == 0 || rot == 180) {
			uvw = w >> 1;
			uvl = l;
		} else {
			uvw = w;
			uvl = l >> 1;
		}
		if (kd_ceil(uvw, uvl) * uvl * uvl <= 12288)
			break;
	}
	return l;
}

static void kd_wrot(const struct img_image_buffer *out, u32 src_fmt,
		    struct mdp_wrot_data_8195 *wr, const struct kd_geom *g)
{
	u32 c = out->format.colorformat;
	u32 np = KD_COLOR_PLANES(c);
	u32 i;

	wr->control = KD_COLOR_HW(c) | (KD_COLOR_SWAP(c) << 8) | 0x5000 |
		      ((g->rot / 90) << 20) | (g->flip << 24) |
		      (kd_wrot_sel(c, g) << 28);
	for (i = 0; i < np && i < IMG_MAX_PLANES; i++)
		wr->iova[i] = out->iova[i];
	/* A V-first three-plane output (YV12, YM21): the engine writes U to
	 * iova[1], so the planes are swapped. */
	if (np == 3 && KD_COLOR_SWAP(c)) {
		wr->iova[1] = out->iova[2];
		wr->iova[2] = out->iova[1];
	}
	kd_wrot_strides(out, wr);
	/* The colour matrix, by input and output class. */
	if (KD_COLOR_IS_RGB(c))
		wr->mat_ctrl = KD_COLOR_IS_RGB(src_fmt) ? 0x41 : 0x61;
	else if (KD_COLOR_IS_RGB(src_fmt))
		wr->mat_ctrl = 0x81;
	wr->fifo_test = 0x100;
}

/* The frame words of one engine taking iw x ih to ow x oh. */
static void kd_frame(struct img_compparam_8195 *p, u32 type, u32 iw, u32 ih,
		     u32 ow, u32 oh, u32 cw, u32 ch, u32 in_total,
		     u32 out_total, bool bypass, u32 n)
{
	struct img_comp_frame_8195 *f = &p->frame;

	p->type = type;
	p->num_outputs = 1;
	p->num_subfrms = n;
	f->in_width = iw;
	f->in_height = ih;
	f->out_width = ow;
	f->out_height = oh;
	f->crop.width = cw;
	f->crop.height = ch;
	f->in_total_width = in_total;
	f->out_total_width = out_total;
	f->bypass = bypass;
}

/* One engine's subframe region: input columns [ix, ix+iw), output columns
 * [ox, ox+ow), full height. The last column carries out_vertical 1, every
 * other column t carries out_horizontal t + 1, as the SCP numbers them. */
static void kd_subfrm(struct img_compparam_8195 *p, const struct kd_tile *k,
		      u32 ix, u32 iw, u32 ih, u32 ox, u32 ow, u32 oh)
{
	struct img_comp_subfrm_8195 *s = &p->subfrms[k->t];

	s->in.left = ix;
	s->in.right = ix + iw - 1;
	s->in.bottom = ih - 1;
	s->out.left = ox;
	s->out.right = ox + ow - 1;
	s->out.bottom = oh - 1;
	if (k->t == k->n - 1)
		s->out_vertical = 1;
	else
		s->out_horizontal = k->t + 1;
}

/*
 * The SCP computes the RSZ coefficient steps in single-precision float, as
 * MediaTek's MT8183 MDP framework does: (int)((float)num / den + add), add 1
 * for a downscale step and 0.5 for an upscale one. Near a rounding boundary
 * that differs from the exact rational (47 << 20 / 63 rounds up to 782271.0,
 * so the step is 782272), so the float steps are reproduced bit for bit:
 * the quotient rounded to a 24-bit significand (nearest, ties to even), the
 * sum rounded again, then truncated. num < 2^34, den < 2^24, quotient >= 1.
 */
#define KD_F32_FRAC	24

static u64 kd_f32_round(u64 x, bool sticky)
{
	int m = fls64(x), drop = m - 24;
	u64 half, low;

	if (drop <= 0)
		return x;
	half = 1ull << (drop - 1);
	low = x & ((1ull << drop) - 1);
	x >>= drop;
	if (low > half || (low == half && (sticky || (x & 1))))
		x++;
	return x << drop;
}

static u32 kd_f32_step(u64 num, u32 den, u64 add_fx)
{
	u64 q = div_u64(num << KD_F32_FRAC, den);
	bool sticky = q * den != num << KD_F32_FRAC;

	q = kd_f32_round(q, sticky);
	q = kd_f32_round(q + add_fx, false);
	return (u32)(q >> KD_F32_FRAC);
}

/* Downscale (cubic-accumulate) step, precision 2^20. */
static u32 kd_step_down(u32 in, u32 out)
{
	return kd_f32_step((u64)(out - 1) << 20, in - 1, 1ull << KD_F32_FRAC);
}

/* Upscale (6-tap) step, precision 2^15. */
static u32 kd_step_up(u32 in, u32 out)
{
	return kd_f32_step((u64)(in - 1) << 15, out - 1, 1ull << (KD_F32_FRAC - 1));
}

/* The mux words, subsys 6, in the SCP's order, for every subframe. */
static void kd_mux(struct img_config_8195 *cfg, const u32 (*sets)[2], u32 n)
{
	u32 t, i;

	for (t = 0; t < cfg->num_subfrms; t++) {
		for (i = 0; i < n; i++) {
			cfg->ctrls[t].sets[i].reg = sets[i][0];
			cfg->ctrls[t].sets[i].value = sets[i][1];
			cfg->ctrls[t].sets[i].subsys_id = 6;
		}
		cfg->ctrls[t].num_sets = n;
	}
}

static void kd_rdma_tile(const struct img_image_buffer *in,
			 struct mdp_rdma_data_8195 *r, const struct kd_tile *k,
			 u32 ih)
{
	u32 c = in->format.colorformat;
	u32 p;

	for (p = 0; p < IMG_MAX_PLANES; p++)
		r->subfrms[k->t].offset[p] = kd_plane_bytes(c, p, k->x);
	r->subfrms[k->t].src = kd_hw(k->w, ih);
	r->subfrms[k->t].clip = kd_hw(k->w, ih);
}

static void kd_wrot_tile(const struct img_image_buffer *out,
			 struct mdp_wrot_data_8195 *wr, const struct kd_tile *k,
			 u32 h, u32 lines)
{
	u32 c = out->format.colorformat;
	u32 p;

	for (p = 0; p < IMG_MAX_PLANES; p++)
		wr->subfrms[k->t].offset[p] = kd_plane_bytes(c, p, k->x);
	wr->subfrms[k->t].src = kd_hw(k->w, h);
	wr->subfrms[k->t].clip = kd_hw(k->w, h);
	wr->subfrms[k->t].main_buf = (k->w << 16) | (lines << 8);
}

/*
 * Unscaled 32-bit RGB -> 32-bit RGB: RDMA0 -> WROT0 alone, alpha carried
 * through (RDMA src_ctrl bit 25, WROT control bit 16). The WROT byte swap is
 * the source's swap XOR the output's, and its matrix is 0x40.
 */
static void kd_copy(const struct img_image_buffer *in,
		    const struct img_image_buffer *out,
		    struct img_config_8195 *cfg, const struct kd_geom *g)
{
	static const u32 mux[][2] = { { 0x1b000f20, 2 }, { 0x1b000f70, 0 } };
	u32 ic = in->format.colorformat, oc = out->format.colorformat;
	struct img_compparam_8195 *c = cfg->components;
	struct mdp_rdma_data_8195 *r = &c[0].rdma;
	struct mdp_wrot_data_8195 *wr = &c[1].wrot;
	struct kd_tile k = { .n = g->n };

	cfg->num_components = 2;
	kd_frame(&c[0], kd8186_path[KD_RDMA], g->fw, g->fh, g->iw, g->ih,
		 g->iw, g->ih, g->iw, g->iw, false, g->n);
	kd_frame(&c[1], kd8186_path[KD_WROT], g->iw, g->ih, g->iw, g->ih,
		 g->iw, g->ih, g->iw, g->iw, false, g->n);

	r->src_ctrl = KD_COLOR_HW(ic) | (KD_COLOR_SWAP(ic) << 14) | 0x600 |
		      0x02000000;
	r->control = 0x1010;
	r->iova[0] = in->iova[0];
	r->iova_end[0] = in->iova[0] + in->format.plane_fmt[0].size;
	r->mf_bkgd = in->format.plane_fmt[0].stride;

	wr->iova[0] = out->iova[0];
	wr->control = KD_COLOR_HW(oc) |
		      ((KD_COLOR_SWAP(ic) ^ KD_COLOR_SWAP(oc)) << 8) |
		      0x5000 | 0x10000 | ((g->rot / 90) << 20) |
		      (g->flip << 24) | 0xa0000000;
	kd_wrot_strides(out, wr);
	wr->mat_ctrl = 0x40;
	wr->fifo_test = 0x100;

	for (k.t = 0; k.t < g->n; k.t++) {
		k.x = k.t * g->tw;
		k.w = g->iw - k.x < g->tw ? g->iw - k.x : g->tw;
		kd_subfrm(&c[0], &k, k.x, k.w, g->ih, k.x, k.w, g->ih);
		kd_subfrm(&c[1], &k, k.x, k.w, g->ih, k.x, k.w, g->ih);
		u32 l = 16;

		/* The copy path's line count: 16, lowered by 4 until the
		 * block fits 8192. */
		while (l > 4 && kd_ceil(k.w, l) * l * l > 8192)
			l -= 4;
		kd_rdma_tile(in, r, &k, g->ih);
		kd_wrot_tile(out, wr, &k, g->ih, l);
		if (g->rot || g->flip)
			kd_wrot_rot_offsets(oc, wr, g, k.t, k.x);
	}

	kd_mux(cfg, mux, ARRAY_SIZE(mux));
}

/* The per-column words of the seven-engine path. With one column the source
 * and scaled sizes may differ; with more they are equal. */
static void kd_pipe_tile(const struct img_image_buffer *in,
			 const struct img_image_buffer *out,
			 struct img_config_8195 *cfg, const struct kd_geom *g,
			 const struct kd_tile *k)
{
	struct img_compparam_8195 *c = cfg->components;
	u32 iw = g->n == 1 ? g->iw : k->w, sw = g->n == 1 ? g->sw : k->w;
	u32 ix = k->x, ih = g->ih, sh = g->sh;
	bool first = k->t == 0, last = k->t == k->n - 1;
	struct mdp_hdr_subfrm_8195 *hd = &c[KD_HDR].hdr.subfrms[k->t];
	struct mdp_rsz_subfrm_8195 *rz = &c[KD_RSZ].rsz.subfrms[k->t];
	u32 i;

	for (i = 0; i < KD_NCOMP; i++) {
		if (i <= KD_AAL)
			kd_subfrm(&c[i], k, ix, iw, ih, ix, iw, ih);
		else if (i == KD_RSZ)
			kd_subfrm(&c[i], k, ix, iw, ih, ix, sw, sh);
		else
			kd_subfrm(&c[i], k, ix, sw, sh, ix, sw, sh);
	}

	kd_rdma_tile(in, &c[KD_RDMA].rdma, k, ih);

	hd->win_size = ix;
	hd->src = kd_hw(iw, ih);
	hd->clip_ofst0 = (iw - 1) << 16;
	hd->clip_ofst1 = (ih - 1) << 16;
	hd->hist_ctrl_1 = iw - 1;
	hd->hdr_top = (first ? 0x20 : 0) | (last ? 0x40 : 0);
	hd->hist_addr = first ? 0x200 : 0;

	c[KD_AAL].aal.subfrms[k->t].src = (iw << 16) | ih;
	c[KD_AAL].aal.subfrms[k->t].clip = (iw << 16) | ih;

	/* control2: bit 12 when the input column ends on an odd pixel, bit 11
	 * when it does not start at the frame's left edge, bit 13 when the
	 * output column ends before the frame's right edge. */
	rz->control2 = (((ix + iw - 1) & 1) << 12) | (ix ? 1u << 11 : 0) |
		       (last ? 0 : 1u << 13);
	rz->src = kd_hw(iw, ih);
	rz->clip = kd_hw(sw, sh);

	c[KD_TDSHP].tdshp.subfrms[k->t].src = (sw << 16) | sh;
	c[KD_TDSHP].tdshp.subfrms[k->t].clip = (sw << 16) | sh;
	c[KD_TDSHP].tdshp.subfrms[k->t].hist_cfg_0 = (sw - 1) << 16;
	c[KD_TDSHP].tdshp.subfrms[k->t].hist_cfg_1 = (sh - 1) << 16;

	kd_wrot_tile(out, &c[KD_WROT].wrot, k, sh,
		     kd_wrot_lines(out->format.colorformat, sw, g->rot));
	c[KD_WROT].wrot.subfrms[k->t].src = kd_hw(sw, sh);
	c[KD_WROT].wrot.subfrms[k->t].clip = kd_hw(sw, sh);
	c[KD_WROT].wrot.subfrms[k->t].main_buf =
		(sw << 16) | (kd_wrot_lines(out->format.colorformat, sw, g->rot) << 8);
}

/*
 * One axis of an active RSZ0 frame: the crop [c, c + cw) of a frame cut at
 * its end (fe = c + cw), scaled to o. 6-tap at precision 2^15 for 1:1 and up,
 * cubic-accumulate at 2^20 for down. The input window [s, fe) and the luma
 * phase (off, frac) are MediaTek's tile scaler's (AIoT mtk-v6.6
 * mdp_tile_scaler.c backward_6_taps / backward_cub_acc and the forward
 * offset), for the whole output span; align 2 makes s even.
 */
struct kd_axis {
	bool tap6;
	u32 step, s;
	s32 off, frac;
};

static void kd_axis(struct kd_axis *a, u32 c, u32 cw, u32 o, u32 align)
{
	s64 prec, start, offset;

	a->tap6 = o >= cw;
	if (a->tap6) {
		prec = 1 << 15;
		a->step = o == cw ? 1 << 15 : kd_step_up(cw, o);
		/* backward_6_taps, out_start 0 */
		start = (s64)c * prec;
		if (start <= 3 * prec) {
			a->s = 0;
		} else {
			start = start / prec - 3;
			a->s = (align == 1 || !(start & 1)) ? start : start - 1;
		}
		offset = (s64)c * prec - (s64)a->s * prec;
	} else {
		prec = 1 << 20;
		a->step = kd_step_down(cw, o);
		/* backward_cub_acc, out_start 0 */
		start = (s64)c * a->step - 2 * prec;
		if (start <= 0) {
			a->s = 0;
		} else {
			start = div_s64(start, a->step);
			a->s = (align == 1 || !(start & 1)) ? start : start - 1;
		}
		offset = (s64)c * a->step - (s64)a->s * a->step;
	}
	a->off = div_s64(offset, prec);
	a->frac = offset - (s64)a->off * prec;
	if (a->frac < 0) {
		a->off--;
		a->frac += prec;
	}
}

/*
 * The column split of a frame with RSZ0 active: MediaTek's tile scheduler
 * (mdp_tile_core.c, from the AIoT BSP) run on the MT8186 path with the
 * MT8186 limits: an RDMA0 tile of 256 (512 for 4:2:2, 1024 for RGB and
 * grey), an RSZ0 line buffer of 543 (MT8183's 544 less 3: 541 output
 * columns 6-tap, 269 accumulating), WROT0 not limiting, and RSZ0's forward
 * output end kept (mdp_tile_comp.c). That reproduces the SCP's columns on
 * every captured frame (host
 * fit). HDR0 and TDSHP0 are
 * relays; MDPOT0 is not a tile engine and follows TDSHP0.
 */
#define KD_SCHED_RDMA_W		256
#define KD_SCHED_RSZ_W		543
#define KD_SCHED_WROT_W		1024
#define KD_SCHED_PASS_W		8191
#define KD_SCHED_MAX_COLS	14	/* the MT8186 SCP ABI's subframes */

enum { KS_RDMA, KS_HDR, KS_AAL, KS_RSZ, KS_TDSHP, KS_WROT, KS_N };

struct kd_col {
	s32 ixs, ixe, oxs, oxe;
	s32 bias, frac;
};

struct kd_sched {
	struct tile_reg_map map;
	struct func_description fd;
	struct tile_func_block blk[KS_N];
	union mdl_alg_tile_data data[KS_N];
	struct mdp_alg_path_tp path;
	u32 n;
	struct kd_col col[KD_SCHED_MAX_COLS][KS_N];
};

#ifdef __KERNEL__
#define kd_zalloc(n)	kvzalloc(n, GFP_KERNEL)
#define kd_free(p)	kvfree(p)
#else
#define kd_zalloc(n)	calloc(1, n)
#define kd_free(p)	free(p)
#endif

static int kd_sched_run(struct kd_sched *s, u32 ic, u32 oc, u32 iw, u32 ih,
			const struct img_crop *cr, const struct kd_geom *g,
			const struct kd_axis *ax, const struct kd_axis *ay)
{
	u32 fw = cr->left + cr->width, fh = cr->top + cr->height;
	struct tile_data_rsz *z = &s->data[KS_RSZ].rsz;
	struct tile_func_block *b;
	bool stop = false;
	u32 i, t = 0;

	for (i = 0; i < KS_N; i++) {
		s->path.nodes[i].id = i;
		s->path.nodes[i].prev[0] = i ? &s->path.nodes[i - 1] : NULL;
		s->path.tile_engines[i] = i;
		s->fd.func_list[i] = &s->blk[i];
	}
	s->path.tile_engine_cnt = KS_N;
	tile_convert_func(&s->map, &s->fd, &s->path);

	/* RDMA0 cuts the frame at the crop's end; RSZ0 crops left and top. */
	b = &s->blk[KS_RDMA];
	s->data[KS_RDMA].rdma.src_fmt = ic;
	s->data[KS_RDMA].rdma.blk_shift_w = KD_COLOR_IS_BLOCK(ic) ? 4 : 0;
	s->data[KS_RDMA].rdma.blk_shift_h = KD_COLOR_IS_BLOCK(ic) ? 5 : 0;
	s->data[KS_RDMA].rdma.max_width = KD_SCHED_RDMA_W;
	s->data[KS_RDMA].rdma.crop.width = fw;
	s->data[KS_RDMA].rdma.crop.height = fh;
	b->type = TILE_TYPE_RDMA | TILE_TYPE_CROP_EN;
	b->init_func = tile_rdma_init;
	b->for_func = tile_rdma_for;
	b->back_func = tile_rdma_back;
	b->data = &s->data[KS_RDMA];
	b->full_size_x_in = iw;
	b->full_size_y_in = ih;
	b->full_size_x_out = fw;
	b->full_size_y_out = fh;

	b = &s->blk[KS_HDR];
	b->for_func = tile_crop_for;
	b->enable_flag = false;
	b->full_size_x_in = b->full_size_x_out = fw;
	b->full_size_y_in = b->full_size_y_out = fh;
	b->in_tile_width = b->out_tile_width = KD_SCHED_PASS_W;
	b->in_tile_height = b->out_tile_height = 65535;

	b = &s->blk[KS_AAL];
	b->for_func = tile_aal_for;
	b->full_size_x_in = b->full_size_x_out = fw;
	b->full_size_y_in = b->full_size_y_out = fh;
	b->in_tile_width = b->out_tile_width = KD_SCHED_PASS_W;
	b->in_tile_height = b->out_tile_height = 65535;

	z->hor_scale = true;
	z->hor_algo = ax->tap6 ? SCALER_6_TAPS : SCALER_CUB_ACC;
	z->coeff_step_x = ax->step;
	z->precision_x = ax->tap6 ? 1 << 15 : 1 << 20;
	z->ver_scale = true;
	z->ver_algo = ay->tap6 ? SCALER_6_TAPS : SCALER_CUB_ACC;
	z->coeff_step_y = ay->step;
	z->precision_y = ay->tap6 ? 1 << 15 : 1 << 20;
	z->use_121filter = !KD_COLOR_HSUB(ic);
	z->crop.left = cr->left;
	z->crop.top = cr->top;
	z->crop.width = cr->width;
	z->crop.height = cr->height;
	/* The columns are output-limited even for a horizontal upscale. */
	z->ver_first = false;
	z->max_width = KD_SCHED_RSZ_W;
	b = &s->blk[KS_RSZ];
	b->type = TILE_TYPE_CROP_EN;
	b->init_func = tile_prz_init;
	b->for_func = tile_prz_for;
	b->back_func = tile_prz_back;
	b->data = &s->data[KS_RSZ];
	b->full_size_x_in = fw;
	b->full_size_y_in = fh;
	b->full_size_x_out = g->sw;
	b->full_size_y_out = g->sh;

	b = &s->blk[KS_TDSHP];
	s->data[KS_TDSHP].tdshp.relay_mode = true;
	s->data[KS_TDSHP].tdshp.max_width = KD_SCHED_PASS_W;
	b->type = TILE_TYPE_CROP_EN;
	b->init_func = tile_tdshp_init;
	b->for_func = tile_crop_for;
	b->data = &s->data[KS_TDSHP];
	b->enable_flag = false;
	b->full_size_x_in = b->full_size_x_out = g->sw;
	b->full_size_y_in = b->full_size_y_out = g->sh;

	b = &s->blk[KS_WROT];
	s->data[KS_WROT].wrot.dest_fmt = oc;
	s->data[KS_WROT].wrot.rotate = g->rot / 90;
	s->data[KS_WROT].wrot.flip = g->flip;
	s->data[KS_WROT].wrot.max_width = KD_SCHED_WROT_W;
	b->type = TILE_TYPE_WDMA | TILE_TYPE_CROP_EN;
	b->init_func = tile_wrot_init;
	b->for_func = tile_wrot_for;
	b->back_func = tile_wrot_back;
	b->data = &s->data[KS_WROT];
	b->full_size_x_in = b->full_size_x_out = g->sw;
	b->full_size_y_in = b->full_size_y_out = g->sh;

	if (tile_init_config(&s->map, &s->fd) != T_OK ||
	    tile_frame_mode_init(&s->map, &s->fd) != T_OK ||
	    tile_proc_main_single(&s->map, &s->fd, 0, &stop) != T_OK ||
	    tile_frame_mode_close(&s->map, &s->fd) != T_OK ||
	    tile_mode_init(&s->map, &s->fd) != T_OK)
		return -EOPNOTSUPP;
	stop = false;
	while (!stop) {
		if (t >= KD_SCHED_MAX_COLS ||
		    tile_proc_main_single(&s->map, &s->fd, t, &stop) != T_OK)
			return -EOPNOTSUPP;
		for (i = 0; i < KS_N; i++) {
			const struct tile_func_block *f = &s->blk[i];
			struct kd_col *k = &s->col[t][i];

			k->ixs = f->in_pos_xs;
			k->ixe = f->in_pos_xe;
			k->oxs = f->out_pos_xs;
			k->oxe = f->out_pos_xe;
			k->bias = f->bias_x;
			k->frac = f->offset_x;
		}
		t++;
	}
	s->n = t;
	return 0;
}

/* One engine's frame words with its totals: the sums of its columns. */
static void kd_frame_sum(struct img_compparam_8195 *p, u32 type, u32 iw, u32 ih,
			 u32 ow, u32 oh, u32 cw, u32 ch, bool bypass,
			 const struct kd_sched *s, u32 e)
{
	u32 t, it = 0, ot = 0;

	for (t = 0; t < s->n; t++) {
		it += s->col[t][e].ixe - s->col[t][e].ixs + 1;
		ot += s->col[t][e].oxe - s->col[t][e].oxs + 1;
	}
	kd_frame(p, type, iw, ih, ow, oh, cw, ch, it, ot, bypass, s->n);
}

/* One engine's subframe t: input columns [ixs, ixe], output [oxs, oxe]. */
static void kd_subfrm_x(struct img_compparam_8195 *p, u32 t, u32 n,
			const struct kd_col *k, u32 ih, u32 oh)
{
	struct kd_tile kt = { .t = t, .n = n };

	kd_subfrm(p, &kt, k->ixs, k->ixe - k->ixs + 1, ih, k->oxs,
		  k->oxe - k->oxs + 1, oh);
}

/*
 * A frame with RSZ0 active (a crop off the origin, or a scale), in the
 * scheduler's columns. RDMA0 takes the frame cut at the crop's end and reads
 * each column's window: a full-chroma source reads two more columns on the
 * left for the 1-2-1 chroma filter (RSZ control1 bit 26, control2 bit 11),
 * a block (MT21 / MM21) source reads whole 16-pixel blocks and clips the
 * rest (clip_ofst x), and a vertically subsampled one starts its read on an
 * even row, clipping the extra row (clip_ofst y). HDR0 and AAL0 carry
 * RDMA0's window, RSZ0 the phase. The histogram windows (HDR hist_ctrl_0,
 * TDSHP hist_cfg_0) start past the columns the previous subframe covered.
 * Vertically the frame is one band: the window and phase are kd_axis's.
 */
static int kd_pipe_sched(const struct img_image_buffer *in,
			 const struct img_image_buffer *out,
			 const struct img_crop *cr, struct img_config_8195 *cfg,
			 const struct kd_geom *g)
{
	u32 ic = in->format.colorformat, oc = out->format.colorformat;
	struct img_compparam_8195 *c = cfg->components;
	bool use121 = !KD_COLOR_HSUB(ic), blk = KD_COLOR_IS_BLOCK(ic);
	u32 fw = cr->left + cr->width, fh = cr->top + cr->height;
	struct mdp_rdma_data_8195 *r = &c[KD_RDMA].rdma;
	struct mdp_rsz_data_8195 *z = &c[KD_RSZ].rsz;
	struct kd_sched *s;
	struct kd_axis ax, ay;
	u32 ry, rh, by, bh, zh, rx, rw, n, t, p;
	int ret = -EOPNOTSUPP;

	kd_axis(&ax, cr->left, cr->width, g->sw, 2);
	kd_axis(&ay, cr->top, cr->height, g->sh, 1);
	ry = KD_COLOR_VSUB(ic) ? ay.s & ~1u : ay.s;
	rh = fh - ry;
	/*
	 * A block source reads whole 32-row blocks, from the block row holding
	 * ry (by) down to the frame's end, and clips the rows above ay.s.
	 */
	by = blk ? ry & ~31u : ry;
	bh = blk ? ((fh + 31) & ~31u) - by : rh;
	zh = fh - ay.s;

	s = kd_zalloc(sizeof(*s));
	if (!s)
		return -ENOMEM;
	if (kd_sched_run(s, ic, oc, g->iw, g->ih, cr, g, &ax, &ay))
		goto out;
	n = s->n;
	rx = s->col[0][KS_RDMA].ixs;
	rw = fw - rx;

	cfg->num_subfrms = n;
	cfg->num_components = KD_NCOMP;
	kd_frame_sum(&c[KD_RDMA], kd8186_path[KD_RDMA], g->iw, g->ih, fw, fh,
		     rw, rh, false, s, KS_RDMA);
	c[KD_RDMA].frame.crop.left = rx;
	c[KD_RDMA].frame.crop.top = ry;
	kd_frame_sum(&c[KD_HDR], kd8186_path[KD_HDR], fw, fh, fw, fh, 0, 0,
		     false, s, KS_HDR);
	kd_frame_sum(&c[KD_AAL], kd8186_path[KD_AAL], fw, fh, fw, fh, 0, 0,
		     false, s, KS_AAL);
	kd_frame_sum(&c[KD_RSZ], kd8186_path[KD_RSZ], fw, fh, g->sw, g->sh,
		     rw, rh, false, s, KS_RSZ);
	c[KD_RSZ].frame.crop.left = rx;
	c[KD_RSZ].frame.crop.top = ry;
	kd_frame_sum(&c[KD_TDSHP], kd8186_path[KD_TDSHP], fw, fh, g->sw, g->sh,
		     g->sw, g->sh, true, s, KS_TDSHP);
	kd_frame_sum(&c[KD_MDPOT], kd8186_path[KD_MDPOT], g->sw, g->sh, g->sw,
		     g->sh, g->sw, g->sh, false, s, KS_TDSHP);
	kd_frame_sum(&c[KD_WROT], kd8186_path[KD_WROT], g->sw, g->sh, g->sw,
		     g->sh, g->sw, g->sh, false, s, KS_WROT);

	kd_rdma(in, oc, r);
	c[KD_HDR].hdr.relay = 1;
	c[KD_AAL].aal.cfg_main = 0x80;
	c[KD_AAL].aal.cfg = 1;
	/* control1 per axis: table 27 / algorithm 0 (6-tap) for 1:1 and up,
	 * table 17 / algorithm 2 (cubic accumulate) for down; bit 4 for a
	 * horizontal upscale, bit 26 for a full-chroma source (1-2-1). */
	z->control1 = ((ay.tap6 ? 27u : 17u) << 21) | ((ax.tap6 ? 27u : 17u) << 16) |
		      ((ay.tap6 ? 0u : 2u) << 7) | ((ax.tap6 ? 0u : 2u) << 5) |
		      (g->sw > cr->width ? 1u << 4 : 0) | 0x3 |
		      (use121 ? 1u << 26 : 0);
	z->coeff_step_x = ax.step;
	z->coeff_step_y = ay.step;
	c[KD_TDSHP].tdshp.cfg = 1;
	kd_wrot(out, ic, &c[KD_WROT].wrot, g);

	for (t = 0; t < n; t++) {
		const struct kd_col *kr = &s->col[t][KS_RDMA];
		const struct kd_col *kz = &s->col[t][KS_RSZ];
		const struct kd_col *kd = &s->col[t][KS_TDSHP];
		const struct kd_col *kw = &s->col[t][KS_WROT];
		struct mdp_rdma_subfrm_8195 *rs = &r->subfrms[t];
		struct mdp_hdr_subfrm_8195 *hd = &c[KD_HDR].hdr.subfrms[t];
		struct mdp_rsz_subfrm_8195 *zs = &z->subfrms[t];
		struct mdp_tdshp_subfrm_8195 *ds = &c[KD_TDSHP].tdshp.subfrms[t];
		struct mdp_wrot_subfrm_8195 *ws = &c[KD_WROT].wrot.subfrms[t];
		/* RDMA0 passes [oxs, oxe]; a block read runs on to the block end. */
		u32 w = kr->oxe - kr->oxs + 1, zw = kz->oxe - kz->oxs + 1;
		u32 wi = kw->ixe - kw->ixs + 1, wo = kw->oxe - kw->oxs + 1;
		u32 bx = blk ? (u32)kr->ixs & ~15u : (u32)kr->ixs, lines;
		bool first = t == 0, last = t == n - 1;
		struct img_comp_subfrm_8195 *ss;

		/* Subframe regions: RDMA reads rows from ry and passes them from
		 * ay.s; HDR, AAL and RSZ take rows from ay.s. */
		kd_subfrm_x(&c[KD_RDMA], t, n, kr, by + bh, fh);
		c[KD_RDMA].subfrms[t].in.top = ry;
		c[KD_RDMA].subfrms[t].out.top = ay.s;
		c[KD_RDMA].subfrms[t].luma.top = ay.s - ry;
		kd_subfrm_x(&c[KD_HDR], t, n, &s->col[t][KS_HDR], fh, fh);
		kd_subfrm_x(&c[KD_AAL], t, n, &s->col[t][KS_AAL], fh, fh);
		kd_subfrm_x(&c[KD_RSZ], t, n, kz, fh, g->sh);
		kd_subfrm_x(&c[KD_TDSHP], t, n, kd, g->sh, g->sh);
		kd_subfrm_x(&c[KD_MDPOT], t, n, kd, g->sh, g->sh);
		kd_subfrm_x(&c[KD_WROT], t, n, kw, g->sh, g->sh);
		for (p = KD_HDR; p <= KD_RSZ; p++)
			c[p].subfrms[t].in.top = ay.s;
		c[KD_HDR].subfrms[t].out.top = ay.s;
		c[KD_AAL].subfrms[t].out.top = ay.s;
		ss = &c[KD_RSZ].subfrms[t];
		ss->luma.left = kz->bias;
		ss->luma.left_subpix = kz->frac;
		ss->luma.top = ay.off;
		ss->luma.top_subpix = ay.frac;
		ss->chroma = ss->luma;

		/* Plane offsets: the rows read past times the stride, plus the
		 * bytes left of the read. A block source's stride is a whole
		 * 32-row block row (16 rows of 4:2:0 chroma), so it skips by / 32
		 * of them in every plane, and its chroma blocks are half the luma
		 * bytes. */
		for (p = 0; p < IMG_MAX_PLANES; p++) {
			u32 xb = kd_plane_bytes(ic, p, bx);
			u32 rows = blk ? by >> 5 : p == 0 ? by : by >> KD_COLOR_VSUB(ic);

			if (blk && p)
				xb >>= KD_COLOR_VSUB(ic);
			rs->offset[p] = rows *
				(p == 0 ? in->format.plane_fmt[0].stride :
				 KD_COLOR_PLANES(ic) > 1 ?
				 in->format.plane_fmt[KD_COLOR_PLANES(ic) == 3 ? p : 1].stride : 0) +
				xb;
		}
		rs->src = kd_hw(kr->ixe + 1 - bx, bh);
		rs->clip = kd_hw(w, zh);
		rs->clip_ofst = ((ay.s - by) << 16) | (kr->ixs - bx);

		hd->win_size = (ay.s << 16) | kr->ixs;
		hd->src = kd_hw(w, zh);
		hd->clip_ofst0 = (w - 1) << 16;
		hd->clip_ofst1 = (zh - 1) << 16;
		hd->hist_ctrl_0 = first ? 0 : s->col[t - 1][KS_HDR].ixe + 1 - kr->ixs;
		hd->hist_ctrl_1 = w - 1;
		hd->hdr_top = (first ? 0x20 : 0) | (last ? 0x40 : 0);
		hd->hist_addr = first ? 0x200 : 0;

		c[KD_AAL].aal.subfrms[t].src = (w << 16) | zh;
		c[KD_AAL].aal.subfrms[t].clip = (w << 16) | zh;

		zs->control2 = ((kz->ixe & 1) << 12) |
			       (use121 && kz->ixs ? 1u << 11 : 0) |
			       (last ? 0 : 1u << 13);
		zs->src = kd_hw(kz->ixe - kz->ixs + 1, zh);
		zs->clip = kd_hw(zw, g->sh);

		ds->src = (zw << 16) | g->sh;
		ds->clip = (zw << 16) | g->sh;
		ds->hist_cfg_0 = ((zw - 1) << 16) |
				 (first ? 0 : s->col[t - 1][KS_TDSHP].oxe + 1 - kd->oxs);
		ds->hist_cfg_1 = (g->sh - 1) << 16;

		lines = kd_wrot_lines(oc, wo, g->rot);
		for (p = 0; p < IMG_MAX_PLANES; p++)
			ws->offset[p] = kd_plane_bytes(oc, p, kw->oxs);
		ws->src = kd_hw(wi, g->sh);
		ws->clip = kd_hw(wo, g->sh);
		ws->clip_ofst = kw->oxs - kw->ixs;
		/* WROT0's subframe carries the columns it drops as luma.left. */
		c[KD_WROT].subfrms[t].luma.left = kw->oxs - kw->ixs;
		ws->main_buf = (wo << 16) | (lines << 8);
	}
	for (t = 0; (g->rot || g->flip) && t < n; t++)
		kd_wrot_rot_offsets(oc, &c[KD_WROT].wrot, g, t, s->col[t][KS_WROT].oxs);
	ret = 0;
out:
	kd_free(s);
	return ret;
}

int mdp_kd8186_compute(const struct img_ipi_frameparam *param,
		       struct img_config_8195 *cfg)
{
	static const u32 mux[][2] = {
		{ 0x1b000f20, 1 }, { 0x1b000f28, 1 }, { 0x1b000f30, 0 },
		{ 0x1b000f44, 0 }, { 0x1b000f70, 1 }, { 0x1b000f40, 0 },
		{ 0x1b000f80, 0 },
	};
	const struct img_image_buffer *in = &param->inputs[0].buffer;
	const struct img_output *o = &param->outputs[0];
	const struct img_image_buffer *out = &o->buffer;
	u32 ic = in->format.colorformat, oc = out->format.colorformat;
	struct img_compparam_8195 *c = cfg->components;
	struct kd_geom g;
	struct kd_tile k;

	if (param->num_inputs != 1 || param->num_outputs != 1)
		return -EOPNOTSUPP;
	g.iw = in->format.width;
	g.ih = in->format.height;
	g.ow = out->format.width;
	g.oh = out->format.height;
	g.rot = o->rotation;
	g.flip = o->flags & IMG_CTRL_FLAG_HFLIP ? 1 : 0;
	if ((g.rot != 0 && g.rot != 90 && g.rot != 180 && g.rot != 270))
		return -EOPNOTSUPP;
	g.sw = (g.rot == 90 || g.rot == 270) ? g.oh : g.ow;
	g.sh = (g.rot == 90 || g.rot == 270) ? g.ow : g.oh;
	if (o->crop.left < 0 || o->crop.top < 0 || o->crop.width < 2 ||
	    o->crop.height < 2 || (u32)o->crop.left > g.iw ||
	    o->crop.width > g.iw - o->crop.left ||
	    (u32)o->crop.top > g.ih ||
	    o->crop.height > g.ih - o->crop.top || o->crop.left_subpix ||
	    o->crop.top_subpix || o->crop.width_subpix || o->crop.height_subpix ||
	    (o->flags & ~IMG_CTRL_FLAG_HFLIP) || g.sw < 2 || g.sh < 2)
		return -EOPNOTSUPP;
	/* A crop off the origin, or a scale, runs RSZ0 in the scheduler's
	 * columns. */
	if (o->crop.left || o->crop.top || g.sw != o->crop.width ||
	    g.sh != o->crop.height) {
		g.tw = kd_tile_w(ic);
		memset(cfg, 0, sizeof(*cfg));
		if (kd_pipe_sched(in, out, &o->crop, cfg, &g))
			return -EOPNOTSUPP;
		kd_mux(cfg, mux, ARRAY_SIZE(mux));
		return 0;
	}
	/* A crop at the origin, unscaled: the frame cut at the crop's end. */
	g.fw = g.iw;
	g.fh = g.ih;
	g.iw = o->crop.width;
	g.ih = o->crop.height;
	g.tw = kd_tile_w(ic);
	g.n = (g.iw + g.tw - 1) / g.tw;
	if (g.n > IMG_MAX_SUBFRAMES_8195)
		return -EOPNOTSUPP;

	memset(cfg, 0, sizeof(*cfg));
	cfg->num_subfrms = g.n;
	/* An unscaled 32-bit RGB -> 32-bit RGB frame takes the two-engine path. */
	if (KD_COLOR_IS_RGB(ic) && KD_COLOR_IS_RGB(oc) &&
	    KD_COLOR_HW(ic) >= 2 && KD_COLOR_HW(oc) >= 2) {
		kd_copy(in, out, cfg, &g);
		return 0;
	}

	cfg->num_components = KD_NCOMP;
	kd_frame(&c[KD_RDMA], kd8186_path[KD_RDMA], g.fw, g.fh, g.iw, g.ih,
		 g.iw, g.ih, g.iw, g.iw, false, g.n);
	kd_frame(&c[KD_HDR], kd8186_path[KD_HDR], g.iw, g.ih, g.iw, g.ih,
		 0, 0, g.iw, g.iw, false, g.n);
	kd_frame(&c[KD_AAL], kd8186_path[KD_AAL], g.iw, g.ih, g.iw, g.ih,
		 0, 0, g.iw, g.iw, false, g.n);
	kd_frame(&c[KD_RSZ], kd8186_path[KD_RSZ], g.iw, g.ih, g.sw, g.sh,
		 g.iw, g.ih, g.iw, g.sw, true, g.n);
	kd_frame(&c[KD_TDSHP], kd8186_path[KD_TDSHP], g.iw, g.ih, g.sw, g.sh,
		 g.sw, g.sh, g.sw, g.sw, true, g.n);
	kd_frame(&c[KD_MDPOT], kd8186_path[KD_MDPOT], g.sw, g.sh, g.sw, g.sh,
		 g.sw, g.sh, g.sw, g.sw, false, g.n);
	kd_frame(&c[KD_WROT], kd8186_path[KD_WROT], g.sw, g.sh, g.sw, g.sh,
		 g.sw, g.sh, g.sw, g.sw, false, g.n);

	kd_rdma(in, oc, &c[KD_RDMA].rdma);
	c[KD_HDR].hdr.relay = 1;
	c[KD_AAL].aal.cfg_main = 0x80;
	c[KD_AAL].aal.cfg = 1;
	c[KD_TDSHP].tdshp.cfg = 1;
	kd_wrot(out, ic, &c[KD_WROT].wrot, &g);

	k.n = g.n;
	for (k.t = 0; k.t < g.n; k.t++) {
		k.x = k.t * g.tw;
		k.w = g.iw - k.x < g.tw ? g.iw - k.x : g.tw;
		kd_pipe_tile(in, out, cfg, &g, &k);
	}
	for (k.t = 0; (g.rot || g.flip) && k.t < g.n; k.t++)
		kd_wrot_rot_offsets(oc, &c[KD_WROT].wrot, &g, k.t, k.t * g.tw);

	kd_mux(cfg, mux, ARRAY_SIZE(mux));
	return 0;
}
