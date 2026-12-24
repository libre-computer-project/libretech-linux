// SPDX-License-Identifier: GPL-2.0+
/*
 * H.263 host VLD for gxl_h263.bin (KI-065).
 *
 * The dedicated H.263 firmware does not parse H.263.  It reads a stream the
 * host has already entropy-decoded: every field is a fixed-width word, and
 * the firmware only runs MV-driven motion compensation, the inverse
 * transform and the reconstruction.  The Amlogic BSP builds that stream in
 * userspace with a software VLD it ships no source for; a V4L2 decoder
 * receives raw H.263, so this file does the conversion in the feed path.
 *
 * Input: baseline H.263 (ITU-T H.263 sections 5 and 6), source formats
 * sub-QCIF to 16CIF, I and P pictures, optional GOB headers.  Annexes D-G
 * and PLUSPTYPE are refused.  Each OUTPUT buffer must hold whole pictures.
 *
 * Output, per picture (measured on SM1, 2026-11-20
 * h263-preparsed-*, h263-converter-ip-decodes):
 *
 *   00 00 01 B6, u8 0, u16 width, u16 height, u8 type (1), u8 0
 *   then one record per MB in raster order:
 *     u8 mode: 0 skip, 1 intra, 2 inter 16x16
 *     inter: u16 mv_x, u16 mv_y -- absolute (the host predicts),
 *            quarter-pel, 14-bit two's complement with bits 15:14 clear
 *            (a negative y with them set stalls the MC)
 *     six blocks of u16 words, coded or not:
 *       RLLL  run R (0-14) zeros, then the dequantized level LLL (signed
 *             12-bit); intra blocks start with the DC as run 0, 8 * DC
 *       F0RR LLLL  escape: run in the low 6 bits, then a 16-bit level
 *       F000  end of block
 *
 * The firmware reports picture n when it reads picture n + 1's start word,
 * and waits for more than 1 KiB in the VIFIFO before each MB, so the end of
 * stream needs h263_vld_eos_sequence behind the last picture.
 *
 * VLC tables: ITU-T H.263 tables 7 (MCBPC I), 8 (MCBPC P), 12 (CBPY),
 * 14 (MVD) and 16 (TCOEF), as (code, length).
 */

#include <linux/dma-mapping.h>
#include <linux/slab.h>

#include "codec_h263_vld.h"
#include "esparser.h"

/* Every field the firmware takes is big-endian in the VIFIFO. */
#define H263_PIC_START		0x000001b6
#define H263_MODE_SKIP		0
#define H263_MODE_INTRA		1
#define H263_MODE_INTER		2
/* Picture type the firmware treats as a reference (0 and 1 both are). */
#define H263_FW_PIC_TYPE_REF	1
#define H263_WORD_EOB		0xf000
#define H263_WORD_ESCAPE	0xf000
#define H263_WORD_MAX_RUN	14

/* Worst case per MB: mode, 2 MV words, 6 blocks of 64 escapes + EOB. */
#define H263_MB_WORST_BYTES	(1 + 4 + 6 * (64 * 4 + 2))
#define H263_PIC_HDR_BYTES	12
/* Room esparser needs behind the payload: pad to 4 KiB + search pattern. */
#define H263_TAIL_RESERVE	(ESPARSER_MIN_PACKET_SIZE + SZ_1K)

#define H263_MAX_W		1408
#define H263_MAX_H		1152

const u8 h263_vld_eos_sequence[SZ_4K] = { 0x00, 0x00, 0x01, 0xb6 };

struct h263_vld {
	void *vaddr;
	dma_addr_t paddr;
	u32 size;
	s8 (*mv)[2];
	u32 mv_count;
	u32 pictures;
};

/* (code, length) pairs */
static const u8 h263_intra_mcbpc[9][2] = {
	{ 1, 1 }, { 1, 3 }, { 2, 3 }, { 3, 3 },
	{ 1, 4 }, { 1, 6 }, { 2, 6 }, { 3, 6 },
	{ 1, 9 },	/* stuffing */
};

#define H263_I_MCBPC_STUFFING	8

/*
 * Index = mb_type * 4 + cbpc: 0 inter, 1 intra, 2 inter+Q, 3 intra+Q,
 * 4 inter-4V, 5 stuffing (index 20 only), 6 inter-4V+Q.
 */
static const u8 h263_inter_mcbpc[28][2] = {
	{ 1, 1 }, { 3, 4 }, { 2, 4 }, { 5, 6 },
	{ 3, 5 }, { 4, 8 }, { 3, 8 }, { 3, 7 },
	{ 3, 3 }, { 7, 7 }, { 6, 7 }, { 5, 9 },
	{ 4, 6 }, { 4, 9 }, { 3, 9 }, { 2, 9 },
	{ 2, 3 }, { 5, 7 }, { 4, 7 }, { 5, 8 },
	{ 1, 9 }, { 0, 0 }, { 0, 0 }, { 0, 0 },
	{ 2, 11 }, { 12, 13 }, { 14, 13 }, { 15, 13 },
};

#define H263_P_MCBPC_STUFFING	20

static const u8 h263_cbpy[16][2] = {
	{ 3, 4 }, { 5, 5 }, { 4, 5 }, { 9, 4 }, { 3, 5 }, { 7, 4 }, { 2, 6 },
	{ 11, 4 }, { 2, 5 }, { 3, 6 }, { 5, 4 }, { 10, 4 }, { 4, 4 }, { 8, 4 },
	{ 6, 4 }, { 3, 2 },
};

static const u8 h263_mvd[33][2] = {
	{ 1, 1 }, { 1, 2 }, { 1, 3 }, { 1, 4 }, { 3, 6 }, { 5, 7 },
	{ 4, 7 }, { 3, 7 }, { 11, 9 }, { 10, 9 }, { 9, 9 }, { 17, 10 },
	{ 16, 10 }, { 15, 10 }, { 14, 10 }, { 13, 10 }, { 12, 10 }, { 11, 10 },
	{ 10, 10 }, { 9, 10 }, { 8, 10 }, { 7, 10 }, { 6, 10 }, { 5, 10 },
	{ 4, 10 }, { 7, 11 }, { 6, 11 }, { 5, 11 }, { 4, 11 }, { 3, 11 },
	{ 2, 11 }, { 3, 12 }, { 2, 12 },
};

/* TCOEF: entries 0-57 have LAST = 0, 58-101 LAST = 1, 102 is ESCAPE. */
static const u8 h263_tcoef[103][2] = {
	{ 0x2, 2 }, { 0xf, 4 }, { 0x15, 6 }, { 0x17, 7 },
	{ 0x1f, 8 }, { 0x25, 9 }, { 0x24, 9 }, { 0x21, 10 },
	{ 0x20, 10 }, { 0x7, 11 }, { 0x6, 11 }, { 0x20, 11 },
	{ 0x6, 3 }, { 0x14, 6 }, { 0x1e, 8 }, { 0xf, 10 },
	{ 0x21, 11 }, { 0x50, 12 }, { 0xe, 4 }, { 0x1d, 8 },
	{ 0xe, 10 }, { 0x51, 12 }, { 0xd, 5 }, { 0x23, 9 },
	{ 0xd, 10 }, { 0xc, 5 }, { 0x22, 9 }, { 0x52, 12 },
	{ 0xb, 5 }, { 0xc, 10 }, { 0x53, 12 }, { 0x13, 6 },
	{ 0xb, 10 }, { 0x54, 12 }, { 0x12, 6 }, { 0xa, 10 },
	{ 0x11, 6 }, { 0x9, 10 }, { 0x10, 6 }, { 0x8, 10 },
	{ 0x16, 7 }, { 0x55, 12 }, { 0x15, 7 }, { 0x14, 7 },
	{ 0x1c, 8 }, { 0x1b, 8 }, { 0x21, 9 }, { 0x20, 9 },
	{ 0x1f, 9 }, { 0x1e, 9 }, { 0x1d, 9 }, { 0x1c, 9 },
	{ 0x1b, 9 }, { 0x1a, 9 }, { 0x22, 11 }, { 0x23, 11 },
	{ 0x56, 12 }, { 0x57, 12 }, { 0x7, 4 }, { 0x19, 9 },
	{ 0x5, 11 }, { 0xf, 6 }, { 0x4, 11 }, { 0xe, 6 },
	{ 0xd, 6 }, { 0xc, 6 }, { 0x13, 7 }, { 0x12, 7 },
	{ 0x11, 7 }, { 0x10, 7 }, { 0x1a, 8 }, { 0x19, 8 },
	{ 0x18, 8 }, { 0x17, 8 }, { 0x16, 8 }, { 0x15, 8 },
	{ 0x14, 8 }, { 0x13, 8 }, { 0x18, 9 }, { 0x17, 9 },
	{ 0x16, 9 }, { 0x15, 9 }, { 0x14, 9 }, { 0x13, 9 },
	{ 0x12, 9 }, { 0x11, 9 }, { 0x7, 10 }, { 0x6, 10 },
	{ 0x5, 10 }, { 0x4, 10 }, { 0x24, 11 }, { 0x25, 11 },
	{ 0x26, 11 }, { 0x27, 11 }, { 0x58, 12 }, { 0x59, 12 },
	{ 0x5a, 12 }, { 0x5b, 12 }, { 0x5c, 12 }, { 0x5d, 12 },
	{ 0x5e, 12 }, { 0x5f, 12 }, { 0x3, 7 },
};

#define H263_TCOEF_LAST_FIRST	58
#define H263_TCOEF_ESCAPE	102

static const u8 h263_tcoef_run[102] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1,
	1, 1, 2, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 5, 6,
	6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 12, 13, 14, 15, 16,
	17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 0, 0, 0, 1, 1, 2,
	3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
	19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34,
	35, 36, 37, 38, 39, 40,
};

static const u8 h263_tcoef_level[102] = {
	1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 1, 2, 3, 4,
	5, 6, 1, 2, 3, 4, 1, 2, 3, 1, 2, 3, 1, 2, 3, 1,
	2, 3, 1, 2, 1, 2, 1, 2, 1, 2, 1, 1, 1, 1, 1, 1,
	1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 3, 1, 2, 1,
	1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
	1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
	1, 1, 1, 1, 1, 1,
};

/*
 * Direct lookup tables, indexed by the next maxlen bits.  An entry is
 * (length << 8) | symbol; 0 is no code.
 */
#define H263_I_MCBPC_BITS	9
#define H263_P_MCBPC_BITS	13
#define H263_CBPY_BITS		6
#define H263_MVD_BITS		12
#define H263_TCOEF_BITS		12

static u16 lut_i_mcbpc[1 << H263_I_MCBPC_BITS];
static u16 lut_p_mcbpc[1 << H263_P_MCBPC_BITS];
static u16 lut_cbpy[1 << H263_CBPY_BITS];
static u16 lut_mvd[1 << H263_MVD_BITS];
static u16 lut_tcoef[1 << H263_TCOEF_BITS];

static void h263_lut_fill(u16 *lut, unsigned int maxlen,
			  const u8 (*tab)[2], unsigned int n)
{
	unsigned int i, j;

	for (i = 0; i < n; i++) {
		unsigned int code = tab[i][0], len = tab[i][1];
		unsigned int shift;

		if (!len)
			continue;
		shift = maxlen - len;
		for (j = 0; j < (1u << shift); j++)
			lut[(code << shift) + j] = (len << 8) | i;
	}
}

void h263_vld_init(void)
{
	h263_lut_fill(lut_i_mcbpc, H263_I_MCBPC_BITS, h263_intra_mcbpc,
		      ARRAY_SIZE(h263_intra_mcbpc));
	h263_lut_fill(lut_p_mcbpc, H263_P_MCBPC_BITS, h263_inter_mcbpc,
		      ARRAY_SIZE(h263_inter_mcbpc));
	h263_lut_fill(lut_cbpy, H263_CBPY_BITS, h263_cbpy,
		      ARRAY_SIZE(h263_cbpy));
	h263_lut_fill(lut_mvd, H263_MVD_BITS, h263_mvd, ARRAY_SIZE(h263_mvd));
	h263_lut_fill(lut_tcoef, H263_TCOEF_BITS, h263_tcoef,
		      ARRAY_SIZE(h263_tcoef));
}

struct h263_br {
	const u8 *d;
	u32 len;	/* bytes */
	u32 pos;	/* bits */
	bool over;
};

/* Next n (<= 25) bits, zeros past the end. */
static u32 br_peek(struct h263_br *b, unsigned int n)
{
	u32 byte = b->pos >> 3;
	u64 v = 0;
	int i;

	for (i = 0; i < 5; i++)
		v = (v << 8) | (byte + i < b->len ? b->d[byte + i] : 0);
	return (v >> (40 - (b->pos & 7) - n)) & ((1u << n) - 1);
}

static void br_skip(struct h263_br *b, unsigned int n)
{
	b->pos += n;
	if (b->pos > b->len * 8)
		b->over = true;
}

static u32 br_get(struct h263_br *b, unsigned int n)
{
	u32 v = br_peek(b, n);

	br_skip(b, n);
	return v;
}

static int br_vlc(struct h263_br *b, const u16 *lut, unsigned int maxlen)
{
	u16 e = lut[br_peek(b, maxlen)];

	if (!e)
		return -1;
	br_skip(b, e >> 8);
	return e & 0xff;
}

struct h263_ow {
	u8 *p;
	u32 pos;
	u32 cap;
	bool over;
};

static void ow_put8(struct h263_ow *w, u8 v)
{
	if (w->pos + 1 > w->cap) {
		w->over = true;
		return;
	}
	w->p[w->pos++] = v;
}

static void ow_put16(struct h263_ow *w, u16 v)
{
	ow_put8(w, v >> 8);
	ow_put8(w, v & 0xff);
}

/* Reconstruction level (H.263 6.2.1), clipped to [-2048, 2047]. */
static int h263_dequant(int level, int q)
{
	int a = abs(level);
	int r = q * (2 * a + 1) - ((q & 1) ? 0 : 1);

	return level > 0 ? min(r, 2047) : -min(r, 2048);
}

static void h263_put_coef(struct h263_ow *w, unsigned int run, int level)
{
	if (run <= H263_WORD_MAX_RUN) {
		ow_put16(w, (run << 12) | (level & 0x0fff));
	} else {
		ow_put16(w, H263_WORD_ESCAPE | (run & 0x3f));
		ow_put16(w, level & 0xffff);
	}
}

static int h263_block(struct h263_br *b, struct h263_ow *w, bool intra,
		      bool coded, int q)
{
	unsigned int pos = 0;

	if (intra) {
		u32 dc = br_get(b, 8);

		/* INTRADC 255 codes 128 (table 15); 8 * DC is the level. */
		if (dc == 255)
			dc = 128;
		h263_put_coef(w, 0, 8 * dc);
		pos = 1;
	}

	while (coded) {
		int sym = br_vlc(b, lut_tcoef, H263_TCOEF_BITS);
		unsigned int run;
		int last, lv;

		if (sym < 0)
			return -EINVAL;
		if (sym == H263_TCOEF_ESCAPE) {
			last = br_get(b, 1);
			run = br_get(b, 6);
			lv = (s8)br_get(b, 8);
		} else {
			last = sym >= H263_TCOEF_LAST_FIRST;
			run = h263_tcoef_run[sym];
			lv = h263_tcoef_level[sym];
			if (br_get(b, 1))
				lv = -lv;
		}
		if (!lv || b->over)
			return -EINVAL;
		pos += run + 1;
		if (pos > 64)
			return -EINVAL;
		h263_put_coef(w, run, h263_dequant(lv, q));
		if (last)
			break;
	}

	ow_put16(w, H263_WORD_EOB);
	return 0;
}

static int median3(int a, int b, int c)
{
	return max(min(a, b), min(max(a, b), c));
}

/* Baseline MV range is [-16, 15.5] px: wrap to 6-bit half-pel. */
static int h263_wrap_mv(int v)
{
	return ((v + 32) & 63) - 32;
}

/* Skip a GOB header if one starts here (H.263 5.2), returning GQUANT. */
static int h263_gob_header(struct h263_br *b)
{
	/* GBSC (17 bits 0...01), optionally after GSTUF zeros to a byte. */
	unsigned int stuff = (8 - (b->pos & 7)) & 7;
	unsigned int k = 0;

	for (;;) {
		if ((!k || !br_peek(b, k)) &&
		    (br_peek(b, k + 17) & 0x1ffff) == 1) {
			br_skip(b, k + 17);
			br_skip(b, 5);			/* GN */
			br_skip(b, 2);			/* GFID */
			return br_get(b, 5);		/* GQUANT */
		}
		if (k == stuff)
			return -1;
		k = stuff;
	}
}

static int h263_picture(struct amvdec_session *sess, struct h263_vld *vld,
			struct h263_br *b, struct h263_ow *w)
{
	static const u16 sizes[8][2] = {
		[1] = { 128, 96 }, [2] = { 176, 144 }, [3] = { 352, 288 },
		[4] = { 704, 576 }, [5] = { 1408, 1152 },
	};
	static const s8 dquant[4] = { -1, -2, 1, 2 };
	unsigned int mbw, mbh, mbx, mby, gob_top = 0, gob_rows;
	unsigned int fmt, w_px, h_px;
	bool pcode;
	u32 pt;
	int q;

	br_skip(b, 22);		/* PSC */
	br_skip(b, 8);		/* TR */
	pt = br_get(b, 13);	/* PTYPE */
	if (!((pt >> 12) & 1) || ((pt >> 11) & 1))
		return -EINVAL;
	if (pt & 0xf) {
		dev_warn_ratelimited(sess->core->dev,
				     "H.263: annex D/E/F/G not supported (PTYPE %04x)\n",
				     pt);
		return -EOPNOTSUPP;
	}
	fmt = (pt >> 5) & 7;
	if (!sizes[fmt][0]) {
		dev_warn_ratelimited(sess->core->dev,
				     "H.263: source format %u not supported\n",
				     fmt);
		return -EOPNOTSUPP;
	}
	w_px = sizes[fmt][0];
	h_px = sizes[fmt][1];
	if (w_px != sess->width || h_px != sess->height) {
		dev_warn_ratelimited(sess->core->dev,
				     "H.263: picture %ux%u, session %ux%u\n",
				     w_px, h_px, sess->width, sess->height);
		return -EINVAL;
	}
	pcode = (pt >> 4) & 1;
	q = br_get(b, 5);	/* PQUANT */
	if (br_get(b, 1)) {	/* CPM */
		dev_warn_ratelimited(sess->core->dev,
				     "H.263: continuous presence not supported\n");
		return -EOPNOTSUPP;
	}
	while (br_get(b, 1) && !b->over)	/* PEI + PSPARE */
		br_skip(b, 8);
	if (!q || b->over)
		return -EINVAL;

	mbw = w_px / 16;
	mbh = h_px / 16;
	gob_rows = h_px <= 400 ? 1 : (h_px <= 800 ? 2 : 4);
	if (mbw * mbh > vld->mv_count)
		return -EINVAL;

	ow_put16(w, H263_PIC_START >> 16);
	ow_put16(w, H263_PIC_START & 0xffff);
	ow_put8(w, 0);
	ow_put16(w, w_px);
	ow_put16(w, h_px);
	ow_put8(w, H263_FW_PIC_TYPE_REF);
	ow_put8(w, 0);

	for (mby = 0; mby < mbh; mby++) {
		if (mby && mby % gob_rows == 0) {
			int gq = h263_gob_header(b);

			if (gq > 0) {
				q = gq;
				gob_top = mby;
			}
		}
		for (mbx = 0; mbx < mbw; mbx++) {
			s8 *mv = vld->mv[mby * mbw + mbx];
			bool intra, dq;
			int mb, cbpy, cbp, blk;

			if (pcode) {
				do {
					if (br_get(b, 1)) {	/* COD */
						mb = -2;
						break;
					}
					mb = br_vlc(b, lut_p_mcbpc,
						    H263_P_MCBPC_BITS);
				} while (mb == H263_P_MCBPC_STUFFING &&
					 !b->over);
			} else {
				do {
					mb = br_vlc(b, lut_i_mcbpc,
						    H263_I_MCBPC_BITS);
				} while (mb == H263_I_MCBPC_STUFFING &&
					 !b->over);
			}
			if (b->over || mb == -1)
				return -EINVAL;
			if (mb == -2) {
				ow_put8(w, H263_MODE_SKIP);
				mv[0] = 0;
				mv[1] = 0;
				continue;
			}

			if (pcode) {
				int kind = mb >> 2;

				if (kind == 4 || kind == 6)	/* annex F */
					return -EINVAL;
				intra = kind == 1 || kind == 3;
				dq = kind == 2 || kind == 3;
			} else {
				intra = true;
				dq = mb >= 4;
			}
			cbpy = br_vlc(b, lut_cbpy, H263_CBPY_BITS);
			if (cbpy < 0)
				return -EINVAL;
			if (!intra)
				cbpy ^= 0xf;
			if (dq)
				q = clamp(q + dquant[br_get(b, 2)], 1, 31);
			cbp = (cbpy << 2) | (mb & 3);

			if (intra) {
				ow_put8(w, H263_MODE_INTRA);
				mv[0] = 0;
				mv[1] = 0;
			} else {
				/*
				 * MV prediction (H.263 6.1.1): median of left,
				 * above and above-right.  Outside the picture
				 * or above the GOB a candidate is 0, except
				 * that a missing above row takes left for both.
				 */
				int l[2] = { 0, 0 }, a[2], ar[2], i;

				if (mbx > 0) {
					l[0] = vld->mv[mby * mbw + mbx - 1][0];
					l[1] = vld->mv[mby * mbw + mbx - 1][1];
				}
				if (mby == 0 || mby - 1 < gob_top) {
					a[0] = ar[0] = l[0];
					a[1] = ar[1] = l[1];
				} else {
					s8 (*up)[2] = &vld->mv[(mby - 1) * mbw + mbx];

					a[0] = up[0][0];
					a[1] = up[0][1];
					if (mbx + 1 < mbw) {
						ar[0] = up[1][0];
						ar[1] = up[1][1];
					} else {
						ar[0] = 0;
						ar[1] = 0;
					}
				}
				for (i = 0; i < 2; i++) {
					int d = br_vlc(b, lut_mvd, H263_MVD_BITS);

					if (d < 0)
						return -EINVAL;
					if (d && br_get(b, 1))
						d = -d;
					mv[i] = h263_wrap_mv(median3(l[i], a[i],
								     ar[i]) + d);
				}
				ow_put8(w, H263_MODE_INTER);
				/* half-pel x 2 = quarter-pel, 14-bit */
				ow_put16(w, (2 * mv[0]) & 0x3fff);
				ow_put16(w, (2 * mv[1]) & 0x3fff);
			}

			for (blk = 0; blk < 6; blk++) {
				int ret = h263_block(b, w, intra,
						     (cbp >> (5 - blk)) & 1, q);

				if (ret)
					return ret;
			}
		}
	}

	return b->over ? -EINVAL : 0;
}

/* Byte-aligned PSC (22 bits 0000 0000 0000 0000 1000 00) at or after pos. */
static bool h263_find_psc(struct h263_br *b)
{
	u32 i = DIV_ROUND_UP(b->pos, 8);

	for (; i + 2 < b->len; i++) {
		if (!b->d[i] && !b->d[i + 1] && (b->d[i + 2] & 0xfc) == 0x80) {
			b->pos = i * 8;
			return true;
		}
	}
	return false;
}

int h263_vld_transcode(struct amvdec_session *sess, struct h263_vld *vld,
		       const u8 *in, u32 in_len,
		       struct amvdec_transcoded *out)
{
	struct h263_br b = { .d = in, .len = in_len };
	struct h263_ow w = {
		.p = vld->vaddr,
		.cap = vld->size - H263_TAIL_RESERVE,
	};
	int n = 0;

	while (h263_find_psc(&b)) {
		int ret = h263_picture(sess, vld, &b, &w);

		if (ret) {
			dev_warn_ratelimited(sess->core->dev,
					     "H.263: picture %u (buffer picture %d) at bit %u: %d\n",
					     vld->pictures, n, b.pos, ret);
			return ret;
		}
		if (w.over) {
			dev_warn_ratelimited(sess->core->dev,
					     "H.263: buffer picture %d exceeds the %u-byte transcode buffer\n",
					     n, w.cap);
			return -ENOSPC;
		}
		n++;
		vld->pictures++;
	}
	if (!n)
		return -EINVAL;

	out->vaddr = vld->vaddr;
	out->paddr = vld->paddr;
	out->size = vld->size;
	out->len = w.pos;
	return 0;
}

struct h263_vld *h263_vld_create(struct amvdec_session *sess)
{
	struct device *dev = sess->core->dev;
	u32 w = min_t(u32, ALIGN(sess->width, 16), H263_MAX_W);
	u32 h = min_t(u32, ALIGN(sess->height, 16), H263_MAX_H);
	u32 mbs = (w / 16) * (h / 16);
	struct h263_vld *vld;

	vld = kzalloc(sizeof(*vld), GFP_KERNEL);
	if (!vld)
		return NULL;

	vld->mv_count = mbs;
	vld->mv = kcalloc(mbs, sizeof(*vld->mv), GFP_KERNEL);
	if (!vld->mv)
		goto free_vld;

	vld->size = PAGE_ALIGN(mbs * H263_MB_WORST_BYTES + H263_PIC_HDR_BYTES +
			       H263_TAIL_RESERVE);
	vld->vaddr = dma_alloc_coherent(dev, vld->size, &vld->paddr,
					GFP_KERNEL);
	if (!vld->vaddr)
		goto free_mv;

	return vld;

free_mv:
	kfree(vld->mv);
free_vld:
	kfree(vld);
	return NULL;
}

void h263_vld_destroy(struct amvdec_session *sess, struct h263_vld *vld)
{
	if (!vld)
		return;
	dma_free_coherent(sess->core->dev, vld->size, vld->vaddr, vld->paddr);
	kfree(vld->mv);
	kfree(vld);
}
