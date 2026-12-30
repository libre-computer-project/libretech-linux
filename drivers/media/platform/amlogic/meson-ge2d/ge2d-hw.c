// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * meson-ge2d hardware unit: register programming, completion, reset, clocks, probe
 */
#include <drm/drm_fourcc.h>
#include <uapi/drm/twod_drm.h>
#include <linux/dma-mapping.h>
#include "ge2d-priv.h"

static unsigned int ge2d_settle_us;

/*
 * One canvas entry this blit needs: which LUT slot, which address, and the two
 * numbers the entry holds for it. Declared up here because both the allocator
 * and the program below are sized by it.
 */
struct ge2d_canvas_cfg {
	u8 index;
	dma_addr_t addr;
	u32 stride;
	u32 height;
	u8 endian;	/* MESON_CANVAS_ENDIAN_*, 0 for none */
};

/*
 * The most any one blit configures: Y, Cb and Cr (or the interleaved CbCr) on
 * each of the source and the destination, plus SRC2 -- seven. The count is
 * decided by the format, which is single-plane, semi-planar or planar on each
 * side, so it is bounded here; ge2d_apply_canvases() refuses a program that
 * claims more rather than dropping one, because a channel left at its previous
 * entry is the fault this is here to close.
 */
#define GE2D_CANVAS_MAX	7
module_param(ge2d_settle_us, uint, 0644);
MODULE_PARM_DESC(ge2d_settle_us,
	"Reset settle delay in microseconds (default 0)");

static const u32 filt_coef_bicubic[] = {
	0x00800000, 0x007f0100, 0xff7f0200, 0xfe7f0300,
	0xfd7e0500, 0xfc7e0600, 0xfb7d0800, 0xfb7c0900,
	0xfa7b0b00, 0xfa7a0dff, 0xf9790fff, 0xf97711ff,
	0xf87613ff, 0xf87416fe, 0xf87218fe, 0xf8701afe,
	0xf76f1dfd, 0xf76d1ffd, 0xf76b21fd, 0xf76824fd,
	0xf76627fc, 0xf76429fc, 0xf7612cfc, 0xf75f2ffb,
	0xf75d31fb, 0xf75a34fb, 0xf75837fa, 0xf7553afa,
	0xf8523cfa, 0xf8503ff9, 0xf84d42f9, 0xf84a45f9,
	0xf84848f8,
};

/*
 * A tent two source samples wide on each side. Entry k is the phase k / 64
 * past tap 1, with the taps on source samples -1, 0, 1 and 2:
 * 32 - ceil(k / 2), 64 - floor(k / 2), 32 + ceil(k / 2), floor(k / 2), over
 * 128. Their centroid is exactly k / 64, and entry 32 reads the same in both
 * directions, which the hardware needs: for a phase past one half it reads
 * the table backwards with the taps reversed.
 *
 * The vendor's "3 point triangle" table (64, 64, 0, 0 at phase 0 and 26, 76,
 * 26, 0 at one half) has neither property: its centroid is half a sample
 * early up to one half and half a sample late after it, so neighbouring
 * output samples were displaced in opposite directions (GI-044).
 */
static const u32 filt_coef_triangle[] = {
	0x20402000, 0x1f402100, 0x1f3f2101, 0x1e3f2201,
	0x1e3e2202, 0x1d3e2302, 0x1d3d2303, 0x1c3d2403,
	0x1c3c2404, 0x1b3c2504, 0x1b3b2505, 0x1a3b2605,
	0x1a3a2606, 0x193a2706, 0x19392707, 0x18392807,
	0x18382808, 0x17382908, 0x17372909, 0x16372a09,
	0x16362a0a, 0x15362b0a, 0x15352b0b, 0x14352c0b,
	0x14342c0c, 0x13342d0c, 0x13332d0d, 0x12332e0d,
	0x12322e0e, 0x11322f0e, 0x11312f0f, 0x1031300f,
	0x10303010,
};

static const u32 filt_coef_bilinear[] = {
	0x00800000, 0x007e0200, 0x007c0400, 0x007a0600,
	0x00780800, 0x00760a00, 0x00740c00, 0x00720e00,
	0x00701000, 0x006e1200, 0x006c1400, 0x006a1600,
	0x00681800, 0x00661a00, 0x00641c00, 0x00621e00,
	0x00602000, 0x005e2200, 0x005c2400, 0x005a2600,
	0x00582800, 0x00562a00, 0x00542c00, 0x00522e00,
	0x00503000, 0x004e3200, 0x004c3400, 0x004a3600,
	0x00483800, 0x00463a00, 0x00443c00, 0x00423e00,
	0x00404000,
};

static const u32 *filt_coef_tables[] = {
	[0] = filt_coef_bilinear,   /* BILINEAR (default) */
	[1] = filt_coef_bicubic,    /* BICUBIC (sharper) */
	[2] = filt_coef_triangle,   /* TRIANGLE (smoother) */
};

/*
 * Load @coef unless it is the table already in the coefficient RAM: 66 writes
 * through the index port cost about 15 us on SM1, on every scaled job. The RAM
 * is written only between jobs (it is not double-buffered: a write reaches a
 * running job), so what was loaded stays until the next load or reset.
 */
static void ge2d_load_scale_coef(struct meson_ge2d *ge2d, const u32 *coef)
{
	int i;

	if (ge2d->coef_loaded == coef)
		return;
	ge2d->coef_loaded = coef;
	ge2d_write(ge2d, GE2D_SCALE_COEF_IDX, 0x0000);
	for (i = 0; i < 33; i++)
		ge2d_write(ge2d, GE2D_SCALE_COEF, coef[i]);

	ge2d_write(ge2d, GE2D_SCALE_COEF_IDX, 0x0100);
	for (i = 0; i < 33; i++)
		ge2d_write(ge2d, GE2D_SCALE_COEF, coef[i]);
}

/*
 * CSC matrix coefficients.  The hardware uses 13-bit signed
 * fixed-point values (S2.10) for the 3x3 matrix.  Values >= 0x1000
 * represent negative numbers in two's-complement.
 *
 * Pre-offsets are 10-bit signed packed (Y:20, Cb:10, Cr:0).
 * Post-offsets are 10-bit unsigned packed the same way.
 *
 * Sources: BSP ge2d_hw.c for BT.601, BSP vdin_ctl.c for BT.709
 * (VDIN_MATRIX_YUV709_RGB and VDIN_MATRIX_RGB_YUV709).
 */

/* BT.601 YCbCr(16-235) -> RGB(0-255) (BSP ge2d_hw.c:938-946) */
static const u16 csc_bt601_yuv2rgb[9] = {
	0x04a8, 0x0000, 0x0662,
	0x04a8, 0x1e6f, 0x1cbf,
	0x04a8, 0x0811, 0x0000,
};

/*
 * BT.601 YCbCr(0-255) -> RGB(0-255), the JPEG / JFIF encoding
 * (BSP ge2d_hw.c MATRIX_FULL_RANGE_YCC_TO_RGB)
 * 0     1  0         1.402
 * -128  1 -0.34414  -0.71414
 * -128  1  1.772     0
 */
static const u16 csc_bt601f_yuv2rgb[9] = {
	0x0400, 0x0000, 0x059c,
	0x0400, 0x1ea0, 0x1d25,
	0x0400, 0x0717, 0x0000,
};

/* BT.601 RGB(0-255) -> YCbCr(16-235) (BSP ge2d_hw.c:973-981) */
static const u16 csc_bt601_rgb2yuv[9] = {
	0x0107, 0x0204, 0x0064,
	0x1f68, 0x1ed6, 0x01c2,
	0x01c2, 0x1e87, 0x1fb7,
};

/*
 * BT.709 YCbCr(16-235) -> RGB(0-255) (BSP vdin_ctl.c:404-408)
 * -16   1.164  0      1.793    0
 * -128  1.164 -0.213 -0.534    0
 * -128  1.164  2.115  0        0
 */
static const u16 csc_bt709_yuv2rgb[9] = {
	0x04a8, 0x0000, 0x072c,
	0x04a8, 0x1f26, 0x1ddd,
	0x04a8, 0x0876, 0x0000,
};

/*
 * BT.709 RGB(0-255) -> YCbCr(16-235) (BSP ge2d_hw.c:959-967)
 * 0.183  0.614  0.062    16
 * -0.101 -0.338  0.439   128
 * 0.439 -0.399 -0.04    128
 */
static const u16 csc_bt709_rgb2yuv[9] = {
	0x00bb, 0x0275, 0x003f,
	0x1f99, 0x1ea6, 0x01c2,
	0x01c2, 0x1e67, 0x1fd7,
};

/* BT.601 RGB(0-255) -> YCbCr(0-255) full range */
static const u16 csc_bt601f_rgb2yuv[9] = {
	0x0132, 0x0259, 0x0075,
	0x1f53, 0x1ead, 0x0200,
	0x0200, 0x1e53, 0x1fad,
};

/* BT.709 YCbCr(0-255) -> RGB(0-255) full range */
static const u16 csc_bt709f_yuv2rgb[9] = {
	0x0400, 0x0000, 0x064d,
	0x0400, 0x1f40, 0x1e21,
	0x0400, 0x076c, 0x0000,
};

/* BT.709 RGB(0-255) -> YCbCr(0-255) full range */
static const u16 csc_bt709f_rgb2yuv[9] = {
	0x00da, 0x02dc, 0x004a,
	0x1f8b, 0x1e75, 0x0200,
	0x0200, 0x1e2f, 0x1fd1,
};

/* BT.2020 YCbCr(16-235) -> RGB(0-255) */
static const u16 csc_bt2020_yuv2rgb[9] = {
	0x04a8, 0x0000, 0x06b7,
	0x04a8, 0x1f40, 0x1d66,
	0x04a8, 0x0891, 0x0000,
};

/* BT.2020 RGB(0-255) -> YCbCr(16-235) */
static const u16 csc_bt2020_rgb2yuv[9] = {
	0x00e7, 0x0254, 0x0034,
	0x1f82, 0x1ebc, 0x01c2,
	0x01c2, 0x1e62, 0x1fdc,
};

static void ge2d_write_csc(struct meson_ge2d *ge2d, const u16 coef[9],
			   u32 pre_off, u32 post_off, bool sat_in)
{
	ge2d_write(ge2d, GE2D_MATRIX_PRE_OFFSET, pre_off);
	ge2d_write(ge2d, GE2D_MATRIX_COEF00_01, (coef[0] << 16) | coef[1]);
	ge2d_write(ge2d, GE2D_MATRIX_COEF02_10, (coef[2] << 16) | coef[3]);
	ge2d_write(ge2d, GE2D_MATRIX_COEF11_12, (coef[4] << 16) | coef[5]);
	ge2d_write(ge2d, GE2D_MATRIX_COEF20_21, (coef[6] << 16) | coef[7]);
	ge2d_write(ge2d, GE2D_MATRIX_COEF22_CTRL,
		   (coef[8] << 16) |
		   (sat_in ? GE2D_MATRIX_SAT_IN_EN : 0) |
		   GE2D_MATRIX_EN);
	ge2d_write(ge2d, GE2D_MATRIX_OFFSET, post_off);
}

static void ge2d_set_csc_mode(struct meson_ge2d *ge2d, bool yuv2rgb,
			      u32 mode, const s16 *custom_coef,
			      const s16 *custom_pre, const u16 *custom_post)
{
	u16 c[9];
	u32 pre, post;
	int i;

	switch (mode) {
	case DRM_TWOD_CSC_BT709_LIMITED:
		ge2d_write_csc(ge2d,
			       yuv2rgb ? csc_bt709_yuv2rgb : csc_bt709_rgb2yuv,
			       yuv2rgb ? ((0x1f0 << 20) | (0x180 << 10) | 0x180) : 0,
			       yuv2rgb ? 0 : ((16 << 20) | (128 << 10) | 128),
			       yuv2rgb);
		return;
	case DRM_TWOD_CSC_BT601_FULL:
		ge2d_write_csc(ge2d,
			       yuv2rgb ? csc_bt601f_yuv2rgb : csc_bt601f_rgb2yuv,
			       yuv2rgb ? ((0x180 << 10) | 0x180) : 0,
			       yuv2rgb ? 0 : ((128 << 10) | 128),
			       false);
		return;
	case DRM_TWOD_CSC_BT709_FULL:
		ge2d_write_csc(ge2d,
			       yuv2rgb ? csc_bt709f_yuv2rgb : csc_bt709f_rgb2yuv,
			       yuv2rgb ? ((0x180 << 10) | 0x180) : 0,
			       yuv2rgb ? 0 : ((128 << 10) | 128),
			       false);
		return;
	case DRM_TWOD_CSC_BT2020_LIMITED:
		ge2d_write_csc(ge2d,
			       yuv2rgb ? csc_bt2020_yuv2rgb : csc_bt2020_rgb2yuv,
			       yuv2rgb ? ((0x1f0 << 20) | (0x180 << 10) | 0x180) : 0,
			       yuv2rgb ? 0 : ((16 << 20) | (128 << 10) | 128),
			       yuv2rgb);
		return;
	case DRM_TWOD_CSC_CUSTOM:
		for (i = 0; i < 9; i++)
			c[i] = custom_coef[i] & 0x1fff;
		pre = ((u32)(custom_pre[0] & 0x3ff) << 20) |
		      ((u32)(custom_pre[1] & 0x3ff) << 10) |
		      (u32)(custom_pre[2] & 0x3ff);
		post = ((u32)(custom_post[0] & 0x3ff) << 20) |
		       ((u32)(custom_post[1] & 0x3ff) << 10) |
		       (u32)(custom_post[2] & 0x3ff);
		ge2d_write_csc(ge2d, c, pre, post, false);
		return;
	default:
		ge2d_write_csc(ge2d,
			       yuv2rgb ? csc_bt601_yuv2rgb : csc_bt601_rgb2yuv,
			       yuv2rgb ? ((0x1f0 << 20) | (0x180 << 10) | 0x180) : 0,
			       yuv2rgb ? 0 : ((16 << 20) | (128 << 10) | 128),
			       yuv2rgb);
		return;
	}
}

/*
 * Program the GE2D color space conversion matrix.
 * @ge2d: device
 * @yuv2rgb: true for YUV->RGB, false for RGB->YUV
 * @bt709: true for BT.709 matrix, false for BT.601
 * @full: YUV->RGB from full-range (0-255) BT.601 YCbCr, as a JPEG decodes
 *	  to; ignored for BT.709 and for RGB->YUV
 */
static void ge2d_set_csc_matrix(struct meson_ge2d *ge2d, bool yuv2rgb,
				bool bt709, bool full)
{
	const u16 *coef;

	full = full && yuv2rgb && !bt709;
	if (full)
		coef = csc_bt601f_yuv2rgb;
	else if (yuv2rgb)
		coef = bt709 ? csc_bt709_yuv2rgb : csc_bt601_yuv2rgb;
	else
		coef = bt709 ? csc_bt709_rgb2yuv : csc_bt601_rgb2yuv;

	/*
	 * Pre-offset: subtract bias from input before matrix multiply.
	 * YUV->RGB: Y-16, Cb-128, Cr-128 (limited range YUV input);
	 * Cb-128, Cr-128 only for full range.
	 * RGB->YUV: no pre-offset (full range RGB input).
	 * Same pre-offsets for BT.601 and BT.709 (BSP vdin_ctl.c:408).
	 */
	if (full) {
		ge2d_write(ge2d, GE2D_MATRIX_PRE_OFFSET,
			     (0x180 << 10) | 0x180);
	} else if (yuv2rgb) {
		ge2d_write(ge2d, GE2D_MATRIX_PRE_OFFSET,
			     (0x1f0 << 20) | (0x180 << 10) | 0x180);
	} else {
		ge2d_write(ge2d, GE2D_MATRIX_PRE_OFFSET, 0);
	}

	ge2d_write(ge2d, GE2D_MATRIX_COEF00_01,
		     (coef[0] << 16) | coef[1]);
	ge2d_write(ge2d, GE2D_MATRIX_COEF02_10,
		     (coef[2] << 16) | coef[3]);
	ge2d_write(ge2d, GE2D_MATRIX_COEF11_12,
		     (coef[4] << 16) | coef[5]);
	ge2d_write(ge2d, GE2D_MATRIX_COEF20_21,
		     (coef[6] << 16) | coef[7]);
	ge2d_write(ge2d, GE2D_MATRIX_COEF22_CTRL,
		     (coef[8] << 16) |
		     (yuv2rgb && !full ? GE2D_MATRIX_SAT_IN_EN : 0) |
		     GE2D_MATRIX_EN);

	/*
	 * Post-offset: add bias after matrix multiply.
	 * YUV->RGB: no post-offset (output is full range RGB).
	 * RGB->YUV: +16 for Y, +128 for Cb/Cr (limited range YUV output).
	 * Same post-offsets for BT.601 and BT.709.
	 */
	if (yuv2rgb) {
		ge2d_write(ge2d, GE2D_MATRIX_OFFSET, 0);
	} else {
		ge2d_write(ge2d, GE2D_MATRIX_OFFSET,
			     (16 << 20) | (128 << 10) | 128);
	}
}

/*
 * Determine whether BT.709 CSC should be used based on the V4L2
 * colorspace and ycbcr_enc fields.  The source format's colorspace
 * is authoritative -- userspace sets it when providing YUV data or
 * when requesting specific YUV output encoding.
 */
static bool ge2d_is_bt709(const struct v4l2_pix_format_mplane *pix)
{
	if (pix->ycbcr_enc == V4L2_YCBCR_ENC_709)
		return true;
	if (pix->colorspace == V4L2_COLORSPACE_REC709)
		return true;
	return false;
}

/* Whether a YUV source is full range (0-255), as a JPEG decodes to. */
static bool ge2d_is_full_range(const struct v4l2_pix_format_mplane *pix)
{
	if (pix->quantization == V4L2_QUANTIZATION_FULL_RANGE)
		return true;
	return pix->quantization == V4L2_QUANTIZATION_DEFAULT &&
	       pix->colorspace == V4L2_COLORSPACE_JPEG;
}

/*
 * Take the canvas IDs one blit of this format programs, or none of them.
 *
 * The IDs live in the context and are cached across a streaming session; this
 * runs on the first blit after a stream start. Every ID is allocated into its
 * context slot and the whole set is taken before any is kept: the provider
 * leaves its index argument untouched when the 256-entry pool is empty
 * (drivers/soc/amlogic/meson-canvas.c meson_canvas_alloc() returns -ENODEV
 * without writing *canvas_index), so an ignored return leaves a zeroed context
 * holding ID 0 -- a canvas another block owns. This job would then write its
 * own address into that block's entry and program GE2D to fetch through it,
 * and the two blocks share one address from then on: this caller reads the
 * other's pixels into its own destination, and the other block writes into
 * this one's buffers. The in-kernel path has checked these returns all along
 * (ge2d_kapi_setup_addr()); the V4L2 path did not.
 *
 * What was taken goes back on a failure, and only what was taken: freeing an
 * ID that was never returned to us would release the owning block's canvas to
 * nobody, which is the same fault from the other side.
 */
static int ge2d_ctx_alloc_canvases(struct meson_ge2d *ge2d, struct ge2d_ctx *ctx,
				   bool src_nv, bool src_planar,
				   bool dst_nv, bool dst_planar)
{
	u8 *slot[GE2D_CANVAS_MAX];
	unsigned int n = 0, i;
	int ret;

	/* the three every blit programs, then the chroma extras this format needs */
	slot[n++] = &ctx->src1_canvas;
	slot[n++] = &ctx->src2_canvas;
	slot[n++] = &ctx->dst1_canvas;
	if (src_nv)
		slot[n++] = &ctx->src1_canvas_uv;
	else if (src_planar) {
		slot[n++] = &ctx->src1_canvas_cb;
		slot[n++] = &ctx->src1_canvas_cr;
	}
	if (dst_nv)
		slot[n++] = &ctx->dst2_canvas;
	else if (dst_planar) {
		slot[n++] = &ctx->dst_canvas_cb;
		slot[n++] = &ctx->dst_canvas_cr;
	}

	ctx->has_src_uv_canvas = false;
	ctx->has_dst2_canvas = false;
	ctx->has_src_planar_canvas = false;
	ctx->has_dst_planar_canvas = false;

	for (i = 0; i < n; i++) {
		ret = meson_canvas_alloc(ge2d->canvas, slot[i]);
		if (ret)
			goto failed;
	}

	/*
	 * The has_* flags are what ge2d-v4l2.c's ge2d_stop_streaming() frees
	 * by; they are set only once every ID behind them is held, so a refused
	 * allocation leaves no flag claiming an ID this context does not own.
	 */
	ctx->has_src_uv_canvas = src_nv;
	ctx->has_dst2_canvas = dst_nv;
	ctx->has_src_planar_canvas = src_planar && !src_nv;
	ctx->has_dst_planar_canvas = dst_planar && !dst_nv;
	ctx->canvases_allocated = true;

	return 0;

failed:
	{
		unsigned int taken = i;

		while (i--)
			meson_canvas_free(ge2d->canvas, *slot[i]);
		dev_err(ge2d->dev,
			"canvas IDs: %u of %u taken, the pool is empty (%d) -- blit refused\n",
			taken, n, ret);
	}
	return ret;
}

/* Queue one canvas entry; the queued set is written by ge2d_apply_canvases(). */
static void ge2d_want_canvas(struct ge2d_canvas_cfg *cfg, unsigned int *n,
			     u8 index, dma_addr_t addr, u32 stride, u32 height)
{
	if (*n < GE2D_CANVAS_MAX)
		cfg[*n] = (struct ge2d_canvas_cfg){ .index = index, .addr = addr,
						   .stride = stride,
						   .height = height };
	(*n)++;
}

/*
 * Write the queued entries, or none of them.
 *
 * meson_canvas_config() refuses a stride past MESON_CANVAS_MAX_STRIDE or a
 * height past MESON_CANVAS_MAX_HEIGHT, because either would spill into the
 * field above it in the 64-bit LUT entry; when it refuses it does not write
 * (drivers/soc/amlogic/meson-canvas.c meson_canvas_config()). Ignoring that
 * answer is worse than the geometry that provoked it: the entry keeps whatever
 * the last job left in it, the block is still programmed with that canvas's ID,
 * and the pixels it fetches belong to something else -- an SRC2 this context
 * dropped, an earlier job's destination, or another owner's buffer. The caller
 * reads them into its own destination and is told the job succeeded.
 *
 * So the refusal is the job's end. This runs at precommit: nothing has been
 * kicked and no buffer has been written, and the error reaches the caller when
 * the buffer comes back.
 */
static int ge2d_apply_canvases(struct meson_ge2d *ge2d,
			       const struct ge2d_canvas_cfg *cfg, unsigned int n)
{
	unsigned int i;

	if (WARN_ON_ONCE(n > GE2D_CANVAS_MAX))
		return -E2BIG;

	for (i = 0; i < n; i++) {
		int ret = meson_canvas_config(ge2d->canvas, cfg[i].index,
					      cfg[i].addr, cfg[i].stride,
					      cfg[i].height,
					      MESON_CANVAS_WRAP_NONE,
					      MESON_CANVAS_BLKMODE_LINEAR,
					      cfg[i].endian);

		if (ret) {
			dev_err(ge2d->dev,
				"canvas %u refused: address %pad stride %u height %u (%d) -- blit not started\n",
				cfg[i].index, &cfg[i].addr, cfg[i].stride,
				cfg[i].height, ret);
			return ret;
		}
	}

	return 0;
}

/*
 * The INI_CTRL word that centre-aligns one axis of the V4L2 path's scaler.
 * @step is the axis's phase step, 1 << 24 one pixel at the scaler's input,
 * @pre whether the axis runs behind the /2 pre-decimator (every downscale).
 *
 * Measured on G12B, ini being the initial phase as a fraction of a pixel and
 * rpt the repeat count in bits 30:29. Without the pre-decimator the first
 * output pixel samples the source at 1 + ini - rpt. With it the first sample
 * is at 2.5 + 2 * ini - 2 * rpt source pixels horizontally and at
 * 2.5 + 2 * ini - rpt vertically. Centre alignment wants (ratio - 1) / 2,
 * which behind the pre-decimator is step - 0.5.
 */
static u32 ge2d_v4l2_ini_ctrl(u32 step, bool pre, bool vertical)
{
	const u32 one = 1U << 24;
	const u32 need = 3 * (one >> 1);
	u32 unit = vertical ? one >> 1 : one;
	u32 half = step >> 1, rpt, deficit;

	if (!pre) {
		/* an unscaled axis of a scaled job starts on its first pixel */
		if (step >= one)
			return 1U << 29;
		return (2U << 29) | ((step + one) >> 1);
	}
	/* the phase field holds less than one pixel: 10:1 and up stay early */
	if (half >= need)
		return min(half - need, one - 1);
	deficit = need - half;
	rpt = DIV_ROUND_UP(deficit, unit);
	return (rpt << 29) | (rpt * unit - deficit);
}

/* A9: point one plane at its memory; the block takes whole 64-bit words only */
static int ge2d_set_plane(struct meson_ge2d *ge2d, unsigned int plane,
			  dma_addr_t addr, u32 stride)
{
	if (!addr || !stride || !IS_ALIGNED(addr, 8) || !IS_ALIGNED(stride, 8) ||
	    upper_32_bits(addr >> 3) || stride >> 3 > GE2D_PLANE_STRIDE_WORDS) {
		dev_err(ge2d->dev, "plane at %pad, stride %u: not possible\n",
			&addr, stride);
		return -EINVAL;
	}

	ge2d_write(ge2d, GE2D_PLANE_BADDR(plane), lower_32_bits(addr >> 3));
	ge2d_write(ge2d, GE2D_PLANE_STRIDE(plane), stride >> 3);
	return 0;
}

/* A9: SRC1's matrix converts, as on the older SoCs; the two others pass through */
static void ge2d_bypass_extra_matrices(struct meson_ge2d *ge2d)
{
	ge2d_write(ge2d, GE2D_MATRIX2_COEF22_CTRL, 0);
	ge2d_write(ge2d, GE2D_MATRIX3_COEF22_CTRL, 0);
}

/* A9: the planes of a V4L2 job, laid out as the canvases of the older SoCs */
static int ge2d_a9_set_planes(struct meson_ge2d *ge2d, const struct ge2d_params *p,
			      struct twod_job *tj)
{
	const struct v4l2_pix_format_mplane *in = &p->in.pix_mp, *out = &p->out.pix_mp;
	u32 in_stride = in->plane_fmt[0].bytesperline;
	u32 out_stride = out->plane_fmt[0].bytesperline;
	dma_addr_t src = twod_job_dma(tj, GE2D_SURF_SRC1);
	dma_addr_t dst = twod_job_dma(tj, GE2D_SURF_DST);
	dma_addr_t src_c = src + in_stride * in->height;
	int ret;

	ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC1_Y, src, in_stride);
	if (ret)
		return ret;

	if (p->in.fmt->nv) {
		if (p->in.fmt->num_planes > 1)
			src_c = twod_job_dma(tj, GE2D_SURF_SRC1_UV);
		ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC1_CB, src_c, in_stride);
	} else if (p->in.fmt->planar) {
		u32 c_stride = in_stride / p->in.fmt->uv_hdiv;
		dma_addr_t cb = src_c;
		dma_addr_t cr = src_c + c_stride * (in->height / p->in.fmt->uv_vdiv);

		if (p->in.fmt->fourcc == V4L2_PIX_FMT_YVU420)
			swap(cb, cr);
		ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC1_CB, cb, c_stride);
		if (!ret)
			ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC1_CR, cr, c_stride);
	}
	if (ret)
		return ret;

	/* SRC2: the blend surface, or the destination read back */
	if (p->blend_mode && !(p->src2_flags & MESON_GE2D_SRC2_FLAG_FILL_COLOR))
		ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC2,
				     twod_job_dma(tj, GE2D_SURF_SRC2),
				     p->src2_bytesperline);
	else
		ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC2, dst, out_stride);
	if (ret)
		return ret;

	ret = ge2d_set_plane(ge2d, GE2D_PLANE_DST1, dst, out_stride);
	if (ret)
		return ret;

	if (p->out.fmt->planar)		/* TRY_FMT refuses it */
		return -EINVAL;
	if (p->out.fmt->nv) {
		dma_addr_t dst_c = p->out.fmt->num_planes > 1 ?
				   twod_job_dma(tj, GE2D_SURF_DST_UV) :
				   dst + out_stride * out->height;

		ret = ge2d_set_plane(ge2d, GE2D_PLANE_DST2, dst_c, out_stride);
	}
	return ret;
}

/*
 * A V4L2 job's register program: the parameters are its state, the buffer
 * addresses its surfaces, and the context only supplies its canvas cache.
 */
static int ge2d_hw_start(struct meson_ge2d *ge2d, struct ge2d_ctx *ctx,
			 const struct ge2d_params *p, struct twod_job *tj)
{
	bool src_yuv = p->in.fmt->yuv;
	bool dst_yuv = p->out.fmt->yuv;
	bool src_nv = p->in.fmt->nv;
	bool dst_nv = p->out.fmt->nv;
	bool src_planar = p->in.fmt->planar;
	bool dst_planar = p->out.fmt->planar;
	bool src_pal8 = p->in.fmt->fourcc == V4L2_PIX_FMT_PAL8;

	/*
	 * SRC1 PAL8 requires a palette uploaded via VIDIOC_MESON_GE2D_SET_CLUT8
	 * before the first blit.  Reject the job rather than program undefined
	 * LUT contents; device_run() will report this to v4l2-m2m.
	 */
	if (src_pal8 && !p->clut8_present) {
		dev_err(ge2d->dev,
			"SRC1 PAL8 requires VIDIOC_MESON_GE2D_SET_CLUT8 first\n");
		return -EINVAL;
	}
	/*
	 * Source has horizontal chroma subsampling (4:2:2 or 4:2:0):
	 *   - semi-planar (NV12/NV21/NM12/NM21/NV16/NV61): always subsampled
	 *   - planar (YU12/YV12/422P): always subsampled
	 *   - packed 16-bit YUV (YUYV): 4:2:2
	 *   - MESON deep-color YUV422 (AM2A Y10P422, AM2C Y12P422): 4:2:2
	 *     packed in wider containers (depth 20 / 24), so the depth==16
	 *     check above misses them. Without HFMT_EN the hardware reads
	 *     subsampled chroma as 4:4:4 and stalls the SRC1 pipeline --
	 *     observed hang 2026-04-24 on G12B/SM1 (KI-2026-04-24-A). The
	 *     BSP derives this from GE2D_FORMAT_16BIT with the deep_color
	 *     bit (ge2dgen.c:19 / ge2d_hw.c:447).
	 *     AM4A (Y10P444, GE2D_FORMAT_24BIT) is native 4:4:4 and must
	 *     not set this bit.
	 */
	bool src_x_yc_ratio = src_yuv &&
			       (src_nv || src_planar ||
				p->in.fmt->depth == 16 ||
				(p->in.fmt->deep_color &&
				 p->in.fmt->hw_fmt == GE2D_FORMAT_16BIT));
	/* Source has vertical chroma subsampling (4:2:0 only) */
	bool src_y_yc_ratio = (src_nv || src_planar) &&
			       p->in.fmt->uv_vdiv == 2;
	u32 widthi, heighti, widtho, heighto;
	u32 hsc_en = 0, vsc_en = 0;
	u32 reg;

	/*
	 * No soft reset per job. Every register a blit depends on is written
	 * below, the block is reset on runtime resume and after a watchdog
	 * timeout, and the BSP resets only at power-on and on a timeout
	 * (ge2d_wq.c ge2d_pwr_config() / the timeout paths). The per-job
	 * reset and its usleep_range(100, 200) set the job floor: 262 us
	 * p50 for a 16x16 copy on SM1.
	 */

	/*
	 * Clear stale SRC2 blend state from a prior blend blit (this ctx
	 * or another).  The non-blend path's full GEN_CTRL2 write overwrites
	 * SRC2 format bits [15:8], and CMD_CTRL is written fresh every blit.
	 * Only GEN_CTRL0 bit 29 (SRC2 key) and GEN_CTRL5 bit 8 (SRC2
	 * gb_alpha) persist and must be explicitly cleared.
	 */
	if (!p->blend_mode) {
		ge2d_update_bits(ge2d, GE2D_GEN_CTRL0, BIT(29), 0);
		if (ge2d->has_src2_alp)
			ge2d_update_bits(ge2d, GE2D_GEN_CTRL5,
					   BIT(8), 0);
	}

	/* Set SRC1 outside-region alpha from the V4L2 alpha control.
	 * BSP ge2d_hw.c programs bits [7:0] = SRC1 outside_alpha.
	 * When alpha < 255 (blend mode active), outside-region pixels
	 * use the same global alpha for clean compositing borders.
	 * When alpha == 255 (copy mode), outside alpha is 255 (opaque).
	 */
	ge2d_write(ge2d, GE2D_SRC_OUTSIDE_ALPHA,
		     p->alpha & 0xff);

	/*
	 * GE2D_GEN_CTRL4: bit 0 is hang_flag (set per blit on G12A/G12B/SM1 to
	 * disable the dp_out_done/scale_out_done hang fix; no effect on GXL/AXG).
	 * Bits [28:16] are the AXI FIFO/burst config (ge2d->burst_ctrl4).
	 *
	 * GI-016: the 64-byte AXI max-burst (live on G12B/SM1, dead on GXL)
	 * corrupts destination lines whose byte stride is not 64-byte-aligned --
	 * odd lines then start mid-burst and the right portion is mis-written
	 * (non-deterministic). Drop the burst for this blit when either the src
	 * or dst plane-0 stride is unaligned; aligned strides (e.g. 4K, the
	 * perf-critical case) keep the full burst and its +27%-at-4K gain.
	 * Confirmed: burst_config=0 eliminates the corruption.
	 *
	 * A9 keeps it: the BSP asks for 64-byte bursts wherever there are no
	 * canvases, whatever the stride (ge2d_wq.c ge2d_pre_init()).
	 */
	{
		u32 burst = ge2d->burst_ctrl4;

		if (!ge2d->is_a9 &&
		    ((p->in.pix_mp.plane_fmt[0].bytesperline & 63) ||
		     (p->out.pix_mp.plane_fmt[0].bytesperline & 63)))
			burst = 0;
		ge2d_write(ge2d, GE2D_GEN_CTRL4,
			     (ge2d->has_hang_flag ? BIT(0) : 0) | burst);
	}

	/* Datapath duty-cycle: BSP inits to 0 (always on, no duty-cycle gating).
	 * bit 31 = dp_onoff_mode, bits [30:16] = dp_on_cnt,
	 * bit 15 = vfmt_onoff_en, bits [14:0] = dp_off_cnt.
	 */
	ge2d_write(ge2d, GE2D_DP_ONOFF_CTRL, 0);

	if (ge2d->is_a9) {
		int ret = ge2d_a9_set_planes(ge2d, p, tj);

		if (ret)
			return ret;
		ge2d_bypass_extra_matrices(ge2d);
	} else if (ge2d->has_baddr) {
		dma_addr_t src_dma = twod_job_dma(tj, GE2D_SURF_SRC1);
		dma_addr_t dst_dma = twod_job_dma(tj, GE2D_SURF_DST);

		dev_info(ge2d->dev,
			 "blit: src=%pad/%u dst=%pad/%u %ux%u->%ux%u\n",
			 &src_dma, p->in.pix_mp.plane_fmt[0].bytesperline,
			 &dst_dma, p->out.pix_mp.plane_fmt[0].bytesperline,
			 p->in.pix_mp.width, p->in.pix_mp.height,
			 p->out.pix_mp.width, p->out.pix_mp.height);

		ge2d_write(ge2d, GE2D_SRC1_BADDR_CTRL,
			     (src_dma + 7) >> 3);
		ge2d_write(ge2d, GE2D_SRC1_STRIDE_CTRL,
			     (p->in.pix_mp.plane_fmt[0].bytesperline + 7) >> 3);
		/* SRC2 address: from SRC2 DMABUF when blending, from DST for readback */
		if (p->blend_mode &&
		    !(p->src2_flags & MESON_GE2D_SRC2_FLAG_FILL_COLOR)) {
			ge2d_write(ge2d, GE2D_SRC2_BADDR_CTRL,
				     (twod_job_dma(tj, GE2D_SURF_SRC2) + 7) >> 3);
			ge2d_write(ge2d, GE2D_SRC2_STRIDE_CTRL,
				     (p->src2_bytesperline + 7) >> 3);
		} else {
			ge2d_write(ge2d, GE2D_SRC2_BADDR_CTRL,
				     (dst_dma + 7) >> 3);
			ge2d_write(ge2d, GE2D_SRC2_STRIDE_CTRL,
				     (p->out.pix_mp.plane_fmt[0].bytesperline + 7) >> 3);
		}
		ge2d_write(ge2d, GE2D_DST1_BADDR_CTRL,
			     (dst_dma + 7) >> 3);
		ge2d_write(ge2d, GE2D_DST1_STRIDE_CTRL,
			     (p->out.pix_mp.plane_fmt[0].bytesperline + 7) >> 3);

		/*
		 * Multi-plane output (NV12/NV21/NV16/NV61/planar):
		 * Program DST2 base address and stride via C1 registers
		 * so the chroma plane DMA has a valid target address.
		 * Without this, GE2D_DST2_ENABLE in GEN_CTRL3 tells the
		 * hardware to write chroma but the DMA address is 0,
		 * hanging the hardware.
		 */
		if (dst_nv || dst_planar) {
			u32 y_size = p->out.pix_mp.plane_fmt[0].bytesperline *
				     p->out.pix_mp.height;
			dma_addr_t dst2_dma;
			u32 dst2_stride;

			if (p->out.fmt->num_planes > 1)
				dst2_dma = twod_job_dma(tj, GE2D_SURF_DST_UV);
			else
				dst2_dma = dst_dma + y_size;
			/*
			 * Half the luma stride, the caller's own number: ge2d-hw.c and
			 * ge2d-v4l2.c must divide the same way userspace does, or the
			 * chroma shears against its luma. The width that makes this a
			 * whole number of words is guaranteed by ge2d_set_format_geometry()
			 * aligning the luma stride to eight times uv_hdiv.
			 */
			dst2_stride = dst_planar ?
				p->out.pix_mp.plane_fmt[0].bytesperline /
				p->out.fmt->uv_hdiv :
				p->out.pix_mp.plane_fmt[0].bytesperline;

			ge2d_write(ge2d, GE2D_C1_DST2_BADDR_CTRL,
				     (dst2_dma + 7) >> 3);
			ge2d_write(ge2d, GE2D_C1_DST2_STRIDE_CTRL,
				     (dst2_stride + 7) >> 3);
		}
	} else {
		u8 src1_canvas, src2_canvas, dst1_canvas;
		dma_addr_t src1_addr, dst1_addr;
		u32 src1_canvas_reg, dst_canvas_reg;
		struct ge2d_canvas_cfg cfg[GE2D_CANVAS_MAX];
		unsigned int ncfg = 0;

		src1_addr = twod_job_dma(tj, GE2D_SURF_SRC1);
		dst1_addr = twod_job_dma(tj, GE2D_SURF_DST);

		/*
		 * Canvas ID caching: allocate IDs only on the first blit of a
		 * streaming session.  Format and resolution are fixed while
		 * streaming, so the same IDs are reused for every subsequent
		 * blit.  Only meson_canvas_config() (DMA address update) runs
		 * every blit because the vb2 buffer address changes each time.
		 * IDs are freed in ge2d_stop_streaming() on the OUTPUT queue.
		 */
		if (!ctx->canvases_allocated) {
			int ret = ge2d_ctx_alloc_canvases(ge2d, ctx, src_nv, src_planar,
							  dst_nv, dst_planar);

			/*
			 * Refused, so nothing is programmed and the job fails: the
			 * engine is never kicked and DQBUF returns the buffer with
			 * the error. Going on with the IDs that were not given out
			 * is what turned an exhausted pool into a cross-client read.
			 */
			if (ret)
				return ret;
		}

		/* Read cached IDs into locals for config calls below */
		src1_canvas = ctx->src1_canvas;
		src2_canvas = ctx->src2_canvas;
		dst1_canvas = ctx->dst1_canvas;

		/*
		 * Source canvas setup:
		 * - NV12/NV21/NV16/NV61: Y canvas + CbCr canvas (2 planes)
		 * - I420/YV12/YUV422P: Y canvas + Cb canvas + Cr canvas (3 planes)
		 * - Single-plane: just one canvas
		 * Always re-config: DMA addresses change per blit.
		 */
		if (src_nv) {
			dma_addr_t uv_addr;
			u32 y_size;
			u32 uv_height;

			y_size = p->in.pix_mp.plane_fmt[0].bytesperline *
				 p->in.pix_mp.height;
			if (p->in.fmt->num_planes > 1)
				uv_addr = twod_job_dma(tj, GE2D_SURF_SRC1_UV);
			else
				uv_addr = src1_addr + y_size;
			uv_height = p->in.pix_mp.height /
				    p->in.fmt->uv_vdiv;

			ge2d_want_canvas(cfg, &ncfg, src1_canvas, src1_addr,
					 p->in.pix_mp.plane_fmt[0].bytesperline,
					 p->in.pix_mp.height);
			ge2d_want_canvas(cfg, &ncfg, ctx->src1_canvas_uv, uv_addr,
					 p->in.pix_mp.plane_fmt[0].bytesperline,
					 uv_height);
		} else if (src_planar) {
			dma_addr_t cb_addr, cr_addr;
			u32 y_size, cb_size;
			u32 uv_stride, uv_height;

			uv_stride = p->in.pix_mp.plane_fmt[0].bytesperline /
				    p->in.fmt->uv_hdiv;
			uv_height = p->in.pix_mp.height /
				    p->in.fmt->uv_vdiv;
			y_size = p->in.pix_mp.plane_fmt[0].bytesperline *
				 p->in.pix_mp.height;
			cb_size = uv_stride * uv_height;

			/*
			 * I420: Y + Cb + Cr (U before V)
			 * YV12: Y + Cr + Cb (V before U)
			 * The hw_map field is unused for planar; the
			 * canvas order determines Cb/Cr assignment.
			 * For YV12 (V4L2_PIX_FMT_YVU420), V comes
			 * before U in memory, so swap the addresses.
			 */
			if (p->in.fmt->fourcc == V4L2_PIX_FMT_YVU420) {
				cr_addr = src1_addr + y_size;
				cb_addr = cr_addr + cb_size;
			} else {
				cb_addr = src1_addr + y_size;
				cr_addr = cb_addr + cb_size;
			}

			ge2d_want_canvas(cfg, &ncfg, src1_canvas, src1_addr,
					 p->in.pix_mp.plane_fmt[0].bytesperline,
					 p->in.pix_mp.height);
			ge2d_want_canvas(cfg, &ncfg, ctx->src1_canvas_cb, cb_addr,
					 uv_stride, uv_height);
			ge2d_want_canvas(cfg, &ncfg, ctx->src1_canvas_cr, cr_addr,
					 uv_stride, uv_height);
		} else {
			ge2d_want_canvas(cfg, &ncfg, src1_canvas, src1_addr,
					 p->in.pix_mp.plane_fmt[0].bytesperline,
					 p->in.pix_mp.height);
		}

		/*
		 * Destination canvas setup:
		 * - NV12/NV21/NV16/NV61: Y canvas (DST1) + CbCr canvas (DST2)
		 * - I420/YV12/YUV422P: Y (DST1) + Cb (DST2) + Cr via extra canvas
		 * - Single-plane: just DST1
		 */
		if (dst_nv) {
			dma_addr_t dst_uv_addr;
			u32 dst_y_size;
			u32 dst_uv_height;

			dst_y_size = p->out.pix_mp.plane_fmt[0].bytesperline *
				     p->out.pix_mp.height;
			if (p->out.fmt->num_planes > 1)
				dst_uv_addr = twod_job_dma(tj, GE2D_SURF_DST_UV);
			else
				dst_uv_addr = dst1_addr + dst_y_size;
			dst_uv_height = p->out.pix_mp.height /
					p->out.fmt->uv_vdiv;

			/* SRC2: the blend surface, or the DST Y plane to read back */
			if (p->blend_mode &&
			    !(p->src2_flags & MESON_GE2D_SRC2_FLAG_FILL_COLOR))
				ge2d_want_canvas(cfg, &ncfg, src2_canvas,
						 twod_job_dma(tj, GE2D_SURF_SRC2),
						 p->src2_bytesperline,
						 p->src2_height);
			else
				ge2d_want_canvas(cfg, &ncfg, src2_canvas, dst1_addr,
						 p->out.pix_mp.plane_fmt[0].bytesperline,
						 p->out.pix_mp.height);
			ge2d_want_canvas(cfg, &ncfg, dst1_canvas, dst1_addr,
					 p->out.pix_mp.plane_fmt[0].bytesperline,
					 p->out.pix_mp.height);
			ge2d_want_canvas(cfg, &ncfg, ctx->dst2_canvas, dst_uv_addr,
					 p->out.pix_mp.plane_fmt[0].bytesperline,
					 dst_uv_height);
		} else if (dst_planar) {
			dma_addr_t dst_cb_addr, dst_cr_addr;
			u32 dst_y_size, dst_cb_size;
			u32 dst_uv_stride, dst_uv_height;

			dst_uv_stride = p->out.pix_mp.plane_fmt[0].bytesperline /
					p->out.fmt->uv_hdiv;
			dst_uv_height = p->out.pix_mp.height /
					p->out.fmt->uv_vdiv;
			dst_y_size = p->out.pix_mp.plane_fmt[0].bytesperline *
				     p->out.pix_mp.height;
			dst_cb_size = dst_uv_stride * dst_uv_height;

			if (p->out.fmt->fourcc == V4L2_PIX_FMT_YVU420) {
				dst_cr_addr = dst1_addr + dst_y_size;
				dst_cb_addr = dst_cr_addr + dst_cb_size;
			} else {
				dst_cb_addr = dst1_addr + dst_y_size;
				dst_cr_addr = dst_cb_addr + dst_cb_size;
			}

			/* SRC2: from SRC2 buffer when blending, else DST Y plane */
			if (p->blend_mode &&
			    !(p->src2_flags & MESON_GE2D_SRC2_FLAG_FILL_COLOR))
				ge2d_want_canvas(cfg, &ncfg, src2_canvas,
						 twod_job_dma(tj, GE2D_SURF_SRC2),
						 p->src2_bytesperline,
						 p->src2_height);
			else
				ge2d_want_canvas(cfg, &ncfg, src2_canvas, dst1_addr,
						 p->out.pix_mp.plane_fmt[0].bytesperline,
						 p->out.pix_mp.height);
			ge2d_want_canvas(cfg, &ncfg, dst1_canvas, dst1_addr,
					 p->out.pix_mp.plane_fmt[0].bytesperline,
					 p->out.pix_mp.height);

			/* DST2 = Cb plane */
			ge2d_want_canvas(cfg, &ncfg, ctx->dst_canvas_cb, dst_cb_addr,
					 dst_uv_stride, dst_uv_height);

			/* Extra canvas for Cr plane */
			ge2d_want_canvas(cfg, &ncfg, ctx->dst_canvas_cr, dst_cr_addr,
					 dst_uv_stride, dst_uv_height);
		} else {
			/* SRC2 canvas: blend from SRC2 buffer, else from DST */
			if (p->blend_mode &&
			    !(p->src2_flags & MESON_GE2D_SRC2_FLAG_FILL_COLOR))
				ge2d_want_canvas(cfg, &ncfg, src2_canvas,
						 twod_job_dma(tj, GE2D_SURF_SRC2),
						 p->src2_bytesperline,
						 p->src2_height);
			else
				ge2d_want_canvas(cfg, &ncfg, src2_canvas, dst1_addr,
						 p->out.pix_mp.plane_fmt[0].bytesperline,
						 p->out.pix_mp.height);
			ge2d_want_canvas(cfg, &ncfg, dst1_canvas, dst1_addr,
					 p->out.pix_mp.plane_fmt[0].bytesperline,
					 p->out.pix_mp.height);
		}

		/*
		 * Every entry this blit reads or writes, written now and none of
		 * them on a refusal -- see ge2d_apply_canvases(), which is also
		 * the only place this path calls the provider.
		 */
		{
			int ret = ge2d_apply_canvases(ge2d, cfg, ncfg);

			if (ret)
				return ret;
		}

		/*
		 * SRC1_CANVAS: bits 31:24 = Y canvas, 23:16 = Cb canvas,
		 *              15:8 = Cr canvas.
		 * For NV: Y + CbCr (Cr slot unused).
		 * For planar: Y + Cb + Cr.
		 * For single-plane: only Y canvas is set.
		 */
		src1_canvas_reg = FIELD_PREP(GE2D_SRC1_CANVAS_ADDR,
					     src1_canvas);
		if (src_nv)
			src1_canvas_reg |= (u32)ctx->src1_canvas_uv << 16;
		else if (src_planar)
			src1_canvas_reg |= (u32)ctx->src1_canvas_cb << 16 |
					   (u32)ctx->src1_canvas_cr << 8;

		ge2d_write(ge2d, GE2D_SRC1_CANVAS, src1_canvas_reg);

		/*
		 * SRC2_DST_CANVAS: bits 23:16 = DST2 canvas (chroma out),
		 *                  bits 15:8 = SRC2 canvas,
		 *                  bits 7:0 = DST1 canvas (Y out).
		 */
		dst_canvas_reg = FIELD_PREP(GE2D_SRC2_CANVAS_ADDR,
					    src2_canvas) |
				 FIELD_PREP(GE2D_DST1_CANVAS_ADDR,
					    dst1_canvas);
		if (dst_nv)
			dst_canvas_reg |= FIELD_PREP(GE2D_DST2_CANVAS_ADDR,
						     ctx->dst2_canvas);
		else if (dst_planar)
			dst_canvas_reg = FIELD_PREP(GE2D_DST2_CANVAS_ADDR,
						    ctx->dst_canvas_cr) |
					 FIELD_PREP(GE2D_SRC2_CANVAS_ADDR,
						    ctx->dst_canvas_cb) |
					 FIELD_PREP(GE2D_DST1_CANVAS_ADDR,
						    dst1_canvas);

		ge2d_write(ge2d, GE2D_SRC2_DST_CANVAS, dst_canvas_reg);
	}

	/*
	 * GEN_CTRL0: SRC1 YC ratio flags and separate enable.
	 * Bits 10-11 control the SRC1 chroma formatter despite their
	 * position in the register (confirmed by BSP ge2d_hw.c:418-420).
	 * SRC1_X_YC_RATIO: source has horizontal chroma subsampling.
	 * SRC1_Y_YC_RATIO: source has vertical chroma subsampling.
	 * SRC1_SEP_EN: separate canvas for chroma (semi-planar/planar).
	 */
	reg = src_x_yc_ratio ? GE2D_SRC1_X_YC_RATIO : 0;
	if (src_nv || src_planar)
		reg |= GE2D_SRC1_SEP_EN;
	if (src_y_yc_ratio)
		reg |= GE2D_SRC1_Y_YC_RATIO;
	/* Color keying: enable SRC1 key when mask is non-zero */
	if (p->colorkey_mask) {
		reg |= GE2D_SRC1_KEY_EN;
		ge2d_write(ge2d, GE2D_SRC1_KEY, p->colorkey);
		ge2d_write(ge2d, GE2D_SRC1_KEY_MASK, p->colorkey_mask);
	}

	/*
	 * Solid fill: SRC1 reads SRC1_DEF_COLOR instead of its buffer.  The
	 * switch is CMD_CTRL SRC1_FILL_COLOR_EN, set at job start below, as
	 * the BSP fillrect does (fillrect.c:50 src1_fill_color_en = 1).
	 * GEN_CTRL0 SRC1_FILL_MODE is a different setting -- what SRC1
	 * reads OUTSIDE its clip window -- and alone it copied SRC1 (N7).
	 */
	if (p->fillcolor)
		ge2d_write(ge2d, GE2D_SRC1_DEF_COLOR, p->fillcolor);

	/* Bitmask: selective per-pixel write control */
	if (p->bitmask) {
		reg |= GE2D_DST_BITMASK_EN;
		ge2d_write(ge2d, GE2D_DST_BITMASK, p->bitmask);
	}

	/*
	 * CLUT8 (F-10): when SRC1 format is PAL8, engage the 256-entry
	 * ARGB8888 LUT.  GEN_CTRL2 below programs GE2D_FORMAT_8BIT for
	 * SRC1 (via fmt->hw_fmt) so the engine reads one byte per pixel,
	 * then substitutes the 32-bit LUT entry before CSC / scaler / ALU.
	 */
	if (src_pal8)
		reg |= GE2D_SRC1_LUT_EN;

	ge2d_write(ge2d, GE2D_GEN_CTRL0, reg);

	/*
	 * Upload the CLUT8 palette after enabling LUT_EN.  The write
	 * pointer is reset by writing GE2D_SRC1_LUT_ADDR = 0 (GE2D_LUT_READ
	 * bit clear = write mode, address 0); the 256 data writes then
	 * auto-increment through the table.  p->clut8[] is zero-padded
	 * for counts < 256, so the full 256 entries always have defined
	 * contents.
	 */
	if (src_pal8) {
		unsigned int i;

		ge2d_write(ge2d, GE2D_SRC1_LUT_ADDR, 0);
		for (i = 0; i < 256; i++)
			ge2d_write(ge2d, GE2D_SRC1_LUT_DAT,
				     p->clut8[i]);
	}

	/* Anti-flicker filter: BSP ge2d_hw.c:807-880 default coefficients */
	if (p->antiflicker) {
		ge2d_write(ge2d, GE2D_ANTIFLICK_CTRL0, 0x80000000);
		ge2d_write(ge2d, GE2D_ANTIFLICK_CTRL1,
			     (1 << 25) | (1 << 24) | (0x42 << 16) | (0x81 << 8) | 0x19);
		ge2d_write(ge2d, GE2D_ANTIFLICK_COLOR_FILT0,
			     (8 << 24) | (0 << 16) | (128 << 8) | 0);
		ge2d_write(ge2d, GE2D_ANTIFLICK_COLOR_FILT1,
			     (16 << 24) | (16 << 16) | (96 << 8) | 16);
		ge2d_write(ge2d, GE2D_ANTIFLICK_COLOR_FILT2,
			     (64 << 24) | (32 << 16) | (64 << 8) | 32);
		ge2d_write(ge2d, GE2D_ANTIFLICK_COLOR_FILT3,
			     (32 << 16) | (64 << 8) | 32);
		ge2d_write(ge2d, GE2D_ANTIFLICK_ALPHA_FILT0,
			     (8 << 24) | (0 << 16) | (128 << 8) | 0);
		ge2d_write(ge2d, GE2D_ANTIFLICK_ALPHA_FILT1,
			     (16 << 24) | (16 << 16) | (96 << 8) | 16);
		ge2d_write(ge2d, GE2D_ANTIFLICK_ALPHA_FILT2,
			     (64 << 24) | (32 << 16) | (64 << 8) | 32);
		ge2d_write(ge2d, GE2D_ANTIFLICK_ALPHA_FILT3,
			     (32 << 16) | (64 << 8) | 32);
	} else {
		ge2d_write(ge2d, GE2D_ANTIFLICK_CTRL0, 0);
	}


	/* Field interlacing (F-11): pic_struct controls field traversal */
	{
		u32 src_ps = 0, dst_ps = 0;
		switch (p->in.pix_mp.field) {
		case V4L2_FIELD_TOP: case V4L2_FIELD_INTERLACED_TB:
			src_ps = 1; break;
		case V4L2_FIELD_BOTTOM: case V4L2_FIELD_INTERLACED_BT:
			src_ps = 2; break;
		default: break;
		}
		switch (p->out.pix_mp.field) {
		case V4L2_FIELD_TOP: case V4L2_FIELD_INTERLACED_TB:
			dst_ps = 1; break;
		case V4L2_FIELD_BOTTOM: case V4L2_FIELD_INTERLACED_BT:
			dst_ps = 2; break;
		default: break;
		}
		ge2d_update_bits(ge2d, GE2D_GEN_CTRL0,
				   GENMASK(2, 1), src_ps << 1);
		ge2d_update_bits(ge2d, GE2D_GEN_CTRL1,
				   GENMASK(15, 14), dst_ps << 14);
	}
	ge2d_write(ge2d, GE2D_GEN_CTRL1,
		     FIELD_PREP(GE2D_INTERRUPT_CTRL, 2) |
		     FIELD_PREP(GE2D_SRC2_BURST_SIZE_CTRL, 3) |
		     FIELD_PREP(GE2D_SRC1_BURST_SIZE_CTRL, 0x3f) |
		     FIELD_PREP(GE2D_SRC1_GB_ALPHA, p->alpha));

	/*
	 * GEN_CTRL2: format and color map for all ports.
	 * BSP: NV12 dst uses format=0 (8-bit), NV12 src uses format=2 (24-bit).
	 * Planar dst also uses format=0 (8-bit per canvas).
	 * SRC2 format depends on blend_mode:
	 *   blend_mode=true: SRC2 format from p->src2_fmt (the user's buffer)
	 *   blend_mode=false: SRC2 reads DST for readback, so same format as DST.
	 */
	ge2d_write(ge2d, GE2D_GEN_CTRL2,
		     /*
		      * deep_color: bit 2 enables 10/12-bit SRC pipeline.
		      * BSP sets this from the SRC format only (ge2dgen.c:32).
		      * DST deep_color formats (MESON_Y10P444 etc.) do not
		      * require this bit -- their 10/12-bit packing comes from
		      * the color_map value, not the pipeline width.
		      * Setting deep_color=1 with an 8-bit SRC corrupts the
		      * input interpretation and produces garbage CSC output
		      * (probed 2026-04-23 on G12B).
		      */
		     (p->in.fmt->deep_color ? BIT(2) : 0) |
		     /*
		      * Every port LITTLE: the endian bit is a byte reversal within
		      * each 64-bit word (BIG = reversed), applied per port. The old
		      * per-format choice (YUV BIG, RGB LITTLE, after the BSP's
		      * GE2D_FMT_* words) was right only when SRC and DST matched, the
		      * two reversals cancelling; every mixed pair came out reversed
		      * per 8 bytes. A gray ramp that changes at every pixel shows it
		      * on 6.18 SM1: RGB -> NV12 Y 9.7 dB, NV12 -> XRGB 8.3 dB, while
		      * NV12 -> NV12 and RGB -> RGB read 99 dB. Flat and bar patterns
		      * (and the format matrix) cannot see an in-word reversal.
		      */
		     GE2D_SRC1_LITTLE_ENDIAN |
		     GE2D_SRC2_LITTLE_ENDIAN |
		     GE2D_DST_LITTLE_ENDIAN |
		     (p->alpha < 255 ? GE2D_SRC1_GB_ALPHA_EN : 0) |
		     GE2D_SRC2_COLOR_EXPAND_MODE |
		     GE2D_SRC1_COLOR_EXPAND_MODE |
		     FIELD_PREP(GE2D_DST1_COLOR_MAP, p->out.fmt->hw_map) |
		     FIELD_PREP(GE2D_DST1_FORMAT,
				(dst_nv || dst_planar) ? GE2D_FORMAT_8BIT :
				p->out.fmt->hw_fmt) |
		     FIELD_PREP(GE2D_SRC2_COLOR_MAP,
				(p->blend_mode && p->src2_fmt) ?
				p->src2_fmt->hw_map :
				p->out.fmt->hw_map) |
		     FIELD_PREP(GE2D_SRC2_FORMAT,
				(p->blend_mode && p->src2_fmt) ?
				p->src2_fmt->hw_fmt :
				(dst_nv || dst_planar) ? GE2D_FORMAT_8BIT :
				p->out.fmt->hw_fmt) |
		     FIELD_PREP(GE2D_SRC1_COLOR_MAP, p->in.fmt->hw_map) |
		     FIELD_PREP(GE2D_SRC1_FORMAT, p->in.fmt->hw_fmt));

	/* GEN_CTRL3: DST1 enable + DST2 for multi-plane output */
	if (dst_nv) {
		u32 dst2_map = p->out.fmt->hw_map >= 5 ?
			       p->out.fmt->hw_map - 5 : 0;
		u32 x_discard = 3;  /* NV420: discard every other sample */
		u32 y_discard = (p->out.fmt->uv_vdiv == 2) ? 3 : 0;

		ge2d_write(ge2d, GE2D_GEN_CTRL3,
			     GE2D_DST1_ENABLE |
			     GE2D_DST2_ENABLE |
			     FIELD_PREP(GE2D_DST2_X_DISCARD_MODE, x_discard) |
			     FIELD_PREP(GE2D_DST2_Y_DISCARD_MODE, y_discard) |
			     FIELD_PREP(GE2D_DST2_COLOR_MAP, dst2_map) |
			     FIELD_PREP(GE2D_DST2_FORMAT, GE2D_FORMAT_16BIT));
	} else if (dst_planar) {
		/*
		 * Planar output: DST1 = Y, DST2 = Cb.
		 * Cr plane is handled via the third canvas (BSP uses
		 * 3-canvas mode where the hardware writes Y/Cb/Cr to
		 * three separate canvas addresses).
		 * X discard = 3 (horizontal 2:1 subsampling for Cb/Cr).
		 * Y discard depends on vertical subsampling.
		 */
		u32 y_discard = (p->out.fmt->uv_vdiv == 2) ? 3 : 0;

		ge2d_write(ge2d, GE2D_GEN_CTRL3,
			     GE2D_DST1_ENABLE |
			     GE2D_DST2_ENABLE |
			     FIELD_PREP(GE2D_DST2_X_DISCARD_MODE, 3) |
			     FIELD_PREP(GE2D_DST2_Y_DISCARD_MODE, y_discard) |
			     FIELD_PREP(GE2D_DST2_FORMAT, GE2D_FORMAT_8BIT));
	} else {
		ge2d_write(ge2d, GE2D_GEN_CTRL3,
			     GE2D_DST1_ENABLE);
	}

	/*
	 * Colorspace conversion: select BT.601 or BT.709 matrix based
	 * on the source colorspace.  For YUV->RGB, the source YUV encoding
	 * determines the matrix.  For RGB->YUV, the destination encoding
	 * determines the matrix (the source is the YUV side for the
	 * inverse transform, so check the capture format).
	 */
	if (src_yuv && !dst_yuv)
		ge2d_set_csc_matrix(ge2d, true,
				    ge2d_is_bt709(&p->in.pix_mp),
				    ge2d_is_full_range(&p->in.pix_mp));
	else if (!src_yuv && dst_yuv)
		ge2d_set_csc_matrix(ge2d, false,
				    ge2d_is_bt709(&p->out.pix_mp), false);
	else
		ge2d_write(ge2d, GE2D_MATRIX_COEF22_CTRL, 0);

	/*
	 * SRC1 chroma formatter: only enable horizontal/vertical formatters
	 * when the source actually has subsampled chroma.  The BSP gates
	 * HFMT_EN on x_yc_ratio (ge2d_hw.c:447-452).  Enabling HFMT_EN
	 * without x_yc_ratio set in GEN_CTRL0 stalls the SRC1 reader.
	 */
	if (src_x_yc_ratio) {
		u32 fmt_ctrl;

		/*
		 * X_CHR_PHASE 0x08 with the SRC1_X_START_END x-start extra bits
		 * 0 (below) puts 4:2:2 chroma co-sited: even pixels take their
		 * sample, odd pixels the mean of the two neighbours.  Measured on
		 * SM1 (tests/ge2d/ge2d-yuv422-probe.c) for UYVY and NV16 sources
		 * into both AYUV32 and XRGB32.  The BSP pairs extra bits 2 with
		 * 0x08 for YUV->YUV and 0xc4 for YUV->RGB (ge2d_hw.c:1157-1205):
		 * the first lags chroma one 2-pixel group, the second half a
		 * pixel (status GI-032).
		 */
		fmt_ctrl = GE2D_SRC1_HFMT_EN |
			   FIELD_PREP(GE2D_SRC1_X_CHR_PHASE, 0x08);

		/*
		 * Multi-plane with vertical subsampling (4:2:0): enable vertical
		 * chroma upsampling.  Y_CHR_PHASE 0xc4, with the SRC1_Y_START_END
		 * extra bits 2/3 below, sites chroma between its two luma rows
		 * (MPEG-2): measured on SM1 (tests/ge2d/ge2d-yuv422-probe.c NV12,
		 * a sweep of extra bits 0..3 x eleven phases) as exactly C-4/C+4
		 * on a 16-per-row chroma ramp.  The BSP uses 0xc4 for YUV->RGB
		 * (ge2d_hw.c:1170-1178) but 0x4c for YUV->YUV (:1194-1202),
		 * which lags chroma one luma row (status GI-033).
		 */
		if (src_y_yc_ratio)
			fmt_ctrl |= GE2D_SRC1_VFMT_EN |
				    FIELD_PREP(GE2D_SRC1_Y_CHR_PHASE, 0xc4);

		/*
		 * CHFMT/CVFMT_RPT_PIX stay clear, as the BSP keeps them
		 * (ge2d_wq.c chfmt_rpt_pix = cvfmt_rpt_pix = 0 on every path).
		 * Set at unscaled sizes, as this driver did until 2026-10, the
		 * chroma formatter lagged one 2-pixel group: a UYVY source's
		 * pixels 2-3 took the Cb/Cr of pixels 0-1.
		 */
		ge2d_write(ge2d, GE2D_SRC1_FMT_CTRL, fmt_ctrl);
	} else {
		ge2d_write(ge2d, GE2D_SRC1_FMT_CTRL, 0);
	}

	ge2d_write(ge2d, GE2D_SRC1_CLIPY_START_END,
		     FIELD_PREP(GE2D_START, p->in.crop.top) |
		     FIELD_PREP(GE2D_END, p->in.crop.top + p->in.crop.height - 1));
	ge2d_write(ge2d, GE2D_SRC1_CLIPX_START_END,
		     FIELD_PREP(GE2D_START, p->in.crop.left) |
		     FIELD_PREP(GE2D_END, p->in.crop.left + p->in.crop.width - 1));
	ge2d_write(ge2d, GE2D_SRC2_CLIPY_START_END,
		     FIELD_PREP(GE2D_START, p->out.crop.top) |
		     FIELD_PREP(GE2D_END, p->out.crop.top + p->out.crop.height - 1));
	ge2d_write(ge2d, GE2D_SRC2_CLIPX_START_END,
		     FIELD_PREP(GE2D_START, p->out.crop.left) |
		     FIELD_PREP(GE2D_END, p->out.crop.left + p->out.crop.width - 1));
	ge2d_write(ge2d, GE2D_DST_CLIPY_START_END,
		     FIELD_PREP(GE2D_START, p->out.crop.top) |
		     FIELD_PREP(GE2D_END, p->out.crop.top + p->out.crop.height - 1));
	ge2d_write(ge2d, GE2D_DST_CLIPX_START_END,
		     FIELD_PREP(GE2D_START, p->out.crop.left) |
		     FIELD_PREP(GE2D_END, p->out.crop.left + p->out.crop.width - 1));

	/*
	 * SRC1_X/Y_START_END is the SRC1 *read window* and MUST be the
	 * cropped source rectangle, not the full frame -- the polyphase
	 * scaler input dimensions (widthi/heighti below) are derived from
	 * p->in.crop, so the read-window extents have to agree with them.
	 * The BSP programs this register from cfg->src1_{x,y}_{start,end}
	 * (the crop rect) and derives the scaler input from the same
	 * start/end (ge2d_hw.c:1206-1218 + 1222-1223: widthi =
	 * src1_x_end - src1_x_start + 1). Upstream previously wrote
	 * START=0 / END=pix_mp.{width,height}-1 (the full frame), which is
	 * self-consistent only when the crop origin is 0. With a non-zero
	 * S_SELECTION crop origin *and* a scale, the SRC1 reader is told to
	 * fetch the whole frame while the scaler is configured for the
	 * smaller cropped window -- the SRC1 read command then stalls
	 * (STATUS0.BUSY=1, STATUS1.SRC1_CMD_BUSY=1, no completion edge),
	 * the true crop-offset+scale hang (GI-022, the design notes).
	 *
	 * Y end gets the BSP's +1 expansion when y_yc_ratio is set
	 * (ge2d_hw.c:1144 expands src1_y_end by one line so the vertical
	 * chroma formatter has an extra line to interpolate); the
	 * y_extra_bit_start=2 / y_extra_bit_end=3 chroma-addressing bits
	 * are BSP ge2d_hw.c:1170-1179/1194-1203 (non-reversed 4:2:0).
	 *
	 * A vertical scale gets the +1 for every format: the BSP's expansion
	 * is unconditional, and without it the last row of an upscale, which
	 * filters one line past the source, mixed in a zero line (GI-043, as
	 * GI-041 on the kernel-API path).
	 */
	ge2d_write(ge2d, GE2D_SRC1_Y_START_END,
		     (src_y_yc_ratio ? (2 << 30) : 0) |
		     FIELD_PREP(GE2D_START, p->in.crop.top) |
		     FIELD_PREP(GE2D_END,
				src_y_yc_ratio ||
				p->in.crop.height != (p->xy_swap ? p->out.crop.width :
								   p->out.crop.height) ?
					p->in.crop.top + p->in.crop.height :
					p->in.crop.top + p->in.crop.height - 1) |
		     (src_y_yc_ratio ? (3 << 14) : 0));
	/*
	 * SRC1_X_START_END: same crop-window rule. For a source with
	 * horizontal chroma subsampling, the x-start extra bits [31:30] stay 0
	 * and the x-end extra bits [15:14] are 3. With x-start extra 2 (the
	 * BSP value, ge2d_hw.c:1165-1166 and :1188-1189) chroma lagged (see
	 * X_CHR_PHASE above); 0 and 1 measured the same, and the end bits had
	 * no measured effect at 0..3.
	 */
	ge2d_write(ge2d, GE2D_SRC1_X_START_END,
		     FIELD_PREP(GE2D_START, p->in.crop.left) |
		     FIELD_PREP(GE2D_END,
				p->in.crop.left + p->in.crop.width - 1) |
		     (src_x_yc_ratio ? (3 << 14) : 0));
	/*
	 * DST_X/Y_START_END is the *write window*: the scaler's output
	 * starts at its start, so it MUST be the compose rectangle, the
	 * same rule as SRC1's read window above (the BSP programs it from
	 * cfg->dst_{x,y}_{start,end}, ge2d_hw.c). As the full frame, with a
	 * compose origin below 0,0 the scaled image began at row/column 0
	 * and the DST clip kept only its tail: a 1280x720 frame composed
	 * at 0,140 640x360 showed source rows 280-719 at the top of the
	 * rectangle and nothing below. SRC2 (the DST read back, or a
	 * frame-sized SRC2 buffer) is read over the same window so it
	 * stays aligned with DST. With the compose origin at 0,0, the
	 * default, nothing changes.
	 */
	ge2d_write(ge2d, GE2D_SRC2_Y_START_END,
		     FIELD_PREP(GE2D_START, p->out.crop.top) |
		     FIELD_PREP(GE2D_END, p->out.crop.top + p->out.crop.height - 1));
	ge2d_write(ge2d, GE2D_SRC2_X_START_END,
		     FIELD_PREP(GE2D_START, p->out.crop.left) |
		     FIELD_PREP(GE2D_END, p->out.crop.left + p->out.crop.width - 1));
	ge2d_write(ge2d, GE2D_DST_Y_START_END,
		     FIELD_PREP(GE2D_START, p->out.crop.top) |
		     FIELD_PREP(GE2D_END, p->out.crop.top + p->out.crop.height - 1));
	ge2d_write(ge2d, GE2D_DST_X_START_END,
		     FIELD_PREP(GE2D_START, p->out.crop.left) |
		     FIELD_PREP(GE2D_END, p->out.crop.left + p->out.crop.width - 1));

	/* Scaler setup */
	widthi  = p->in.crop.width;
	heighti = p->in.crop.height;
	widtho  = p->xy_swap ? p->out.crop.height : p->out.crop.width;
	heighto = p->xy_swap ? p->out.crop.width : p->out.crop.height;

	if (widthi != widtho || heighti != heighto) {
		u32 sc_prehsc_en, sc_prevsc_en;
		u32 tmp_widthi, tmp_heighti;
		u32 hsc_phase_step, vsc_phase_step;
		u32 hsc_div_length_val;
		u32 hsc_adv_num, hsc_adv_phase;

		/*
		 * The polyphase scaler cannot decimate: a source step > 1.0
		 * deadlocks the blit (the m2m device wedges, needs a reset).
		 * The pre-decimator (/2) was gated on >2x only, leaving every
		 * 1x-2x downscale to drive the polyphase at step > 1 -> stall.
		 * Force the pre-decimator for ANY downscale so the polyphase
		 * always sees step <= 1.0.  (A single /2 still leaves >2x at
		 * step > 1; that remains unsupported -- it needs cascaded
		 * decimation -- but it already stalled before this change.)
		 */
		sc_prehsc_en = (widthi > widtho) ? 1 : 0;
		sc_prevsc_en = (heighti > heighto) ? 1 : 0;

		tmp_widthi = sc_prehsc_en ? ((widthi + 1) >> 1) : widthi;
		tmp_heighti = sc_prevsc_en ? ((heighti + 1) >> 1) : heighti;

		hsc_phase_step = (u32)(((u64)tmp_widthi << 18) / widtho) << 6;
		vsc_phase_step = (u32)(((u64)tmp_heighti << 18) / heighto) << 6;

		/*
		 * Horizontal scaler divider + advance controller.  Required
		 * by the pipeline whenever HSC is active: the pre-decimator
		 * stage needs a divider length so its output rate matches
		 * the polyphase kernel input rate.  Without this, >2x
		 * downscale stalls the scaler on GXL (KI-2026-04-24-B).
		 *
		 * BSP ge2d_hw.c:1246-1264 formulas:
		 *   hsc_div_length = (124 << 24) / hsc_phase_step (G12A+)
		 *                  = (120 << 24) / hsc_phase_step (pre-G12A)
		 *   multo          = hsc_phase_step * hsc_div_length
		 *   hsc_adv_num    = multo >> 24
		 *   hsc_adv_phase  = multo & 0xffffff
		 *
		 * We use 124 unconditionally: the two BSP-gated cases
		 * (pre-G12A and two C2-family SoCs) are either out of
		 * scope or non-GE2D-upstream targets.
		 */
		{
			u64 multo;
			u32 hsc_div_length = (124U << 24) / hsc_phase_step;

			hsc_div_length_val = hsc_div_length;
			multo = (u64)hsc_phase_step * hsc_div_length;
			hsc_adv_num = multo >> 24;
			hsc_adv_phase = multo & 0xffffff;
		}

		vsc_en = 1;
		hsc_en = 1;

		ge2d_load_scale_coef(ge2d, filt_coef_tables[p->scale_filter]);

		ge2d_write(ge2d, GE2D_SC_MISC_CTRL,
			     (hsc_en ? GE2D_SC_HSC_DIV_EN : 0) |
			     FIELD_PREP(GE2D_SC_HSC_DIV_LENGTH, hsc_div_length_val) |
			     FIELD_PREP(GE2D_SC_PREHSC_EN, sc_prehsc_en) |
			     FIELD_PREP(GE2D_SC_PREVSC_EN, sc_prevsc_en) |
			     (vsc_en ? GE2D_SC_VSC_EN : 0) |
			     (hsc_en ? GE2D_SC_HSC_EN : 0) |
			     FIELD_PREP(GE2D_SC_VSC_BANK_LENGTH, 4) |
			     FIELD_PREP(GE2D_SC_HSC_BANK_LENGTH, 4));

		ge2d_write(ge2d, GE2D_HSC_START_PHASE_STEP, hsc_phase_step);
		ge2d_write(ge2d, GE2D_HSC_PHASE_SLOPE, 0);
		ge2d_write(ge2d, GE2D_HSC_INI_CTRL,
			     ge2d_v4l2_ini_ctrl(hsc_phase_step, sc_prehsc_en, false));
		ge2d_write(ge2d, GE2D_HSC_ADV_CTRL,
			     FIELD_PREP(GE2D_HSC_ADV_NUM, hsc_adv_num & 0xff) |
			     FIELD_PREP(GE2D_HSC_ADV_PHASE, hsc_adv_phase));

		ge2d_write(ge2d, GE2D_VSC_START_PHASE_STEP, vsc_phase_step);
		ge2d_write(ge2d, GE2D_VSC_PHASE_SLOPE, 0);
		ge2d_write(ge2d, GE2D_VSC_INI_CTRL,
			     ge2d_v4l2_ini_ctrl(vsc_phase_step, sc_prevsc_en, true));
		ge2d_write(ge2d, GE2D_VSC_NRND_POINT, 0);
		ge2d_write(ge2d, GE2D_VSC_NRND_PHASE, 0);
		ge2d_write(ge2d, GE2D_HSC_NRND_POINT, 0);
		ge2d_write(ge2d, GE2D_HSC_NRND_PHASE, 0);
	} else {
		ge2d_write(ge2d, GE2D_SC_MISC_CTRL, 0);
		ge2d_write(ge2d, GE2D_HSC_START_PHASE_STEP, 0);
		ge2d_write(ge2d, GE2D_VSC_START_PHASE_STEP, 0);
		ge2d_write(ge2d, GE2D_HSC_INI_CTRL, 0);
		ge2d_write(ge2d, GE2D_VSC_INI_CTRL, 0);
		ge2d_write(ge2d, GE2D_HSC_ADV_CTRL, 0);
		ge2d_write(ge2d, GE2D_VSC_NRND_POINT, 0);
		ge2d_write(ge2d, GE2D_VSC_NRND_PHASE, 0);
		ge2d_write(ge2d, GE2D_HSC_NRND_POINT, 0);
		ge2d_write(ge2d, GE2D_HSC_NRND_PHASE, 0);
	}

	/*
	 * ALU blending setup.
	 *
	 * Three modes, in priority order:
	 * 1. blend_mode (SRC2 ioctl): user-defined ALU factors from blend_op
	 * 2. alpha < 255: Porter-Duff source-over with DST readback
	 * 3. alpha == 255: logic operation (copy/clear/xor/and/or)
	 */
	if (p->blend_mode) {
		/* SRC2 compositing: parse blend_op into ALU factors */
		u32 color_mode  = (p->blend_op >> 24) & 0x7;
		u32 color_src_f = (p->blend_op >> 20) & 0xf;
		u32 color_dst_f = (p->blend_op >> 16) & 0xf;
		u32 alpha_mode  = (p->blend_op >> 8) & 0x7;
		u32 alpha_src_f = (p->blend_op >> 4) & 0xf;
		u32 alpha_dst_f = (p->blend_op >> 0) & 0xf;

		if (color_mode == OPERATION_LOGIC)
			reg = GE2D_ALU_DO_COLOR_OPERATION_LOGIC(
				color_dst_f, color_src_f);
		else
			reg = GE2D_ALU_COLOR_OP(color_mode,
						color_src_f, color_dst_f);

		if (alpha_mode == OPERATION_LOGIC)
			reg |= GE2D_ALU_DO_ALPHA_OPERATION_LOGIC(
				alpha_dst_f, alpha_src_f);
		else
			reg |= GE2D_ALU_ALPHA_OP(alpha_mode,
						  alpha_src_f, alpha_dst_f);

		/*
		 * Premultiplication control:
		 * FLAG_SRC1_PREMULTIPLIED=0 (default): hardware premultiplies
		 *   SRC1 color by SRC1 alpha (cmult_asel=1).
		 * FLAG_SRC1_PREMULTIPLIED=1: skip premultiply (cmult_asel=0).
		 */
		if (!(p->src2_flags & MESON_GE2D_SRC2_FLAG_SRC1_PREMULTIPLIED))
			reg |= FIELD_PREP(GE2D_SRC1_COLOR_MULT_ALPHA_SEL, 1);
		if (p->src2_flags & MESON_GE2D_SRC2_FLAG_SRC2_CMULT_ADMODE)
			reg |= GE2D_SRC2_COLOR_MULT_ALPHA_SEL;

		ge2d_write(ge2d, GE2D_ALU_CONST_COLOR, p->const_color);
	} else if (p->alpha < 255) {
		/* Porter-Duff source-over: Cd = Cs*As + Cd*(1-As) */
		reg = GE2D_ALU_COLOR_OP(OPERATION_ADD,
					COLOR_FACTOR_SRC_ALPHA,
					COLOR_FACTOR_ONE_MINUS_SRC_ALPHA);
		reg |= GE2D_ALU_ALPHA_OP(OPERATION_ADD,
					  ALPHA_FACTOR_ONE,
					  ALPHA_FACTOR_ONE_MINUS_SRC_ALPHA);
		/*
		 * Premultiply source color by source alpha for correct
		 * Porter-Duff compositing (BSP ge2d_hw.c uses
		 * SRC1_COLOR_MULT_ALPHA_SEL = 1 for blend operations).
		 */
		reg |= FIELD_PREP(GE2D_SRC1_COLOR_MULT_ALPHA_SEL, 1);
	} else {
		/*
		 * No blending (alpha == 255).  Apply the selected logic
		 * operation.  For COPY (default) and CLEAR/SET/XOR/AND/OR the
		 * color channel uses the requested logic op.  The alpha channel
		 * always preserves or fills correctly regardless of the logic op.
		 */
		u8 hw_op = ge2d_logic_op_hw[p->logic_op];

		reg = GE2D_ALU_DO_COLOR_OPERATION_LOGIC(
			hw_op, COLOR_FACTOR_SRC_COLOR);

		if (p->in.fmt->alpha && p->out.fmt->alpha)
			/* Take source alpha */
			reg |= GE2D_ALU_DO_ALPHA_OPERATION_LOGIC(
				LOGIC_OPERATION_COPY,
				COLOR_FACTOR_SRC_ALPHA);
		else if (!p->out.fmt->alpha)
			/* Set alpha to 0 */
			reg |= GE2D_ALU_DO_ALPHA_OPERATION_LOGIC(
				LOGIC_OPERATION_SET, COLOR_FACTOR_ZERO);
		else
			/* Keep original alpha */
			reg |= GE2D_ALU_DO_ALPHA_OPERATION_LOGIC(
				LOGIC_OPERATION_COPY,
				COLOR_FACTOR_DST_ALPHA);
	}

	ge2d_write(ge2d, GE2D_ALU_OP_CTRL, reg);

	/* Step 8: SRC2 global alpha (G12B/SM1+ only) */
	if (p->blend_mode && p->src2_gb_alpha > 0 && ge2d->has_src2_alp)
		ge2d_update_bits(ge2d, GE2D_GEN_CTRL5,
				   GENMASK(8, 0),
				   BIT(8) | (p->src2_gb_alpha & 0xff));

	/* Step 9: SRC2 coordinates when blending */
	if (p->blend_mode) {
		u32 dst_w = p->out.pix_mp.width;
		u32 dst_h = p->out.pix_mp.height;
		u32 out_w = p->xy_swap ? dst_h : dst_w;
		u32 out_h = p->xy_swap ? dst_w : dst_h;
		u32 src2_read_w = out_w >> p->src2_repeat_x;
		u32 src2_read_h = out_h >> p->src2_repeat_y;
		u32 src2_x_start = (u32)p->src2_x_offset;
		u32 src2_y_start = (u32)p->src2_y_offset;
		u32 src2_x_end = src2_x_start + src2_read_w - 1;
		u32 src2_y_end = src2_y_start + src2_read_h - 1;

		/* Clamp to SRC2 surface bounds */
		if (src2_x_end >= p->src2_width)
			src2_x_end = p->src2_width - 1;
		if (src2_y_end >= p->src2_height)
			src2_y_end = p->src2_height - 1;

		ge2d_write(ge2d, GE2D_SRC2_X_START_END,
			     FIELD_PREP(GE2D_START, src2_x_start) |
			     FIELD_PREP(GE2D_END, src2_x_end));
		ge2d_write(ge2d, GE2D_SRC2_Y_START_END,
			     FIELD_PREP(GE2D_START, src2_y_start) |
			     FIELD_PREP(GE2D_END, src2_y_end));
		ge2d_write(ge2d, GE2D_SRC2_CLIPX_START_END,
			     FIELD_PREP(GE2D_START, src2_x_start) |
			     FIELD_PREP(GE2D_END, src2_x_end));
		ge2d_write(ge2d, GE2D_SRC2_CLIPY_START_END,
			     FIELD_PREP(GE2D_START, src2_y_start) |
			     FIELD_PREP(GE2D_END, src2_y_end));

		/* SRC2 default color (always written in blend mode) */
		ge2d_write(ge2d, GE2D_SRC2_DEF_COLOR, p->def_color);

		/* SRC2 color key */
		if (p->src2_color_key_mask) {
			u32 key_bits = GE2D_SRC2_KEY_EN |
				((p->src2_flags & MESON_GE2D_SRC2_FLAG_SRC2_KEY_MODE) ?
				 GE2D_SRC2_KEY_MODE : 0);

			ge2d_write(ge2d, GE2D_SRC2_KEY,
				     p->src2_color_key);
			ge2d_write(ge2d, GE2D_SRC2_KEY_MASK,
				     p->src2_color_key_mask);
			ge2d_update_bits(ge2d, GE2D_GEN_CTRL0,
					 GE2D_SRC2_KEY_EN | GE2D_SRC2_KEY_MODE,
					 key_bits);
		} else {
			ge2d_update_bits(ge2d, GE2D_GEN_CTRL0,
					 GE2D_SRC2_KEY_EN | GE2D_SRC2_KEY_MODE, 0);
		}

		ge2d_update_bits(ge2d, GE2D_GEN_CTRL1, GE2D_DST1_COLOR_ROUND_MODE,
				 (p->src2_flags & MESON_GE2D_SRC2_FLAG_DST_ROUND) ?
				 GE2D_DST1_COLOR_ROUND_MODE : 0);
	}

	/* Start -- CMD_CTRL with blend-mode flags */
	{
		u32 cmd = (p->xy_swap ? GE2D_DST_XY_SWAP : 0) |
			  (p->hflip ? GE2D_SRC1_X_REV : 0) |
			  (p->vflip ? GE2D_SRC1_Y_REV : 0) |
			  (p->fillcolor ? GE2D_SRC1_FILL_COLOR_EN : 0) |
			  GE2D_CBUS_CMD_WR;

		if (p->blend_mode) {
			cmd |= (p->src2_repeat_x & 0x3) << 12;
			cmd |= (p->src2_repeat_y & 0x3) << 10;
			if (p->src2_flags & MESON_GE2D_SRC2_FLAG_FILL_COLOR)
				cmd |= GE2D_SRC2_FILL_COLOR_EN;
			if (p->src2_flags & MESON_GE2D_SRC2_FLAG_SRC2_X_REV)
				cmd |= GE2D_SRC2_X_REV;
			if (p->src2_flags & MESON_GE2D_SRC2_FLAG_SRC2_Y_REV)
				cmd |= GE2D_SRC2_Y_REV;
		}

		ge2d_write(ge2d, GE2D_CMD_CTRL, cmd);
	}

	return 0;
}

/* Is a command running? @st gets the status register read, for a message */
static bool ge2d_is_busy(struct meson_ge2d *ge2d, u32 *st)
{
	if (ge2d->is_a9) {
		regmap_read(ge2d->map, GE2D_STATUS2, st);
		return *st & GE2D_STATUS2_GE2D_BUSY;
	}

	regmap_read(ge2d->map, GE2D_STATUS0, st);
	return *st & GE2D_GE2D_BUSY;
}

/*
 * Reset the IP in place after a blit timed out, so a wedged engine stops
 * reading and writing the job's buffers before they are handed back, and
 * carries no state into the next job. Mirrors ge2d_runtime_resume()'s reset
 * sequence (the pm_runtime_put after it would reset again on the next get,
 * but the engine must be quiet now), plus the BSP's timeout soft reset
 * (ge2d_wq.c). Process context.
 *
 * The soft reset comes first and the engine gets up to a millisecond to go
 * idle before the reset line is asserted: asserting it with the engine still
 * moving a job's data hung the SoC on the next register access (SM1, a
 * 4096x2048 copy timed out mid-run, two of two). The BSP's timeout recovery
 * is the soft reset alone; the line follows only once the engine reads idle,
 * so it is never asserted under a running DMA.
 *
 * Return: 0 with the engine stopped and reset; -ETIMEDOUT if BUSY is still
 * set a millisecond after the soft reset, the line left alone, so the core
 * marks the engine dead.
 */
static int ge2d_timeout_reset(struct meson_ge2d *ge2d)
{
	ktime_t end;
	bool busy;
	u32 st;

	ge2d->coef_loaded = NULL;	/* the reset may clear the coefficient RAM */
	ge2d_shadow_forget(ge2d);
	/* GEN_CTRL1 bit 31 SOFT_RST: pulse the engine's soft reset */
	ge2d_update_bits(ge2d, GE2D_GEN_CTRL1, GE2D_SOFT_RST, GE2D_SOFT_RST);
	ge2d_update_bits(ge2d, GE2D_GEN_CTRL1, GE2D_SOFT_RST, 0);
	/* the engine may still be running a command */
	end = ktime_add_us(ktime_get(), 1000);
	do {
		busy = ge2d_is_busy(ge2d, &st);
	} while (busy && ktime_before(ktime_get(), end));
	if (busy) {
		dev_err(ge2d->dev, "reset: still busy 1 ms after soft reset (STATUS%u %#x)\n",
			ge2d->is_a9 ? 2 : 0, st);
		return -ETIMEDOUT;
	}

	reset_control_assert(ge2d->rst);
	if (ge2d_settle_us)
		udelay(ge2d_settle_us);
	reset_control_deassert(ge2d->rst);
	if (ge2d_settle_us)
		udelay(ge2d_settle_us);
	ge2d_update_bits(ge2d, GE2D_GEN_CTRL1,
			   GE2D_SOFT_RST, GE2D_SOFT_RST);
	ge2d_update_bits(ge2d, GE2D_GEN_CTRL1,
			   GE2D_SOFT_RST, 0);
	return 0;
}

static irqreturn_t ge2d_isr(int irq, void *priv)
{
	struct meson_ge2d *ge2d = priv;
	u32 st;

	/*
	 * The engine went idle: the job on it completed. The core ends it --
	 * the V4L2 buffers come back through its fence callback, a kernel-API
	 * caller wakes on its fence -- and drops the runtime-PM reference with
	 * autosuspend, so a queue of jobs keeps the device powered between
	 * them (the 1 s delay set at probe; GI-021).
	 */
	if (!ge2d_is_busy(ge2d, &st))
		twod_engine_job_done(ge2d->eng);

	return IRQ_HANDLED;
}

static const struct regmap_config meson_ge2d_regmap_conf = {
	.reg_bits = 8,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = GE2D_SRC2_STRIDE_CTRL,
};

/* debugfs would read from offset 0, which reg_base puts in front of the mapping */
static const struct regmap_range meson_ge2d_a9_rd_range =
	regmap_reg_range(GE2D_MATRIX2_PRE_OFFSET, GE2D_PLANE_STRIDE(GE2D_PLANE_SRC2));

static const struct regmap_access_table meson_ge2d_a9_rd_table = {
	.yes_ranges = &meson_ge2d_a9_rd_range,
	.n_yes_ranges = 1,
};

static const struct regmap_config meson_ge2d_a9_regmap_conf = {
	.reg_bits = 8,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = GE2D_PLANE_STRIDE(GE2D_PLANE_SRC2),
	.rd_table = &meson_ge2d_a9_rd_table,
};

static unsigned long ge2d_clock_rate(struct meson_ge2d *ge2d)
{
	if (READ_ONCE(ge2d->turbo) && ge2d->turbo_rate)
		return ge2d->turbo_rate;

	return ge2d->max_rate;
}

static ssize_t turbo_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct meson_ge2d *ge2d = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%d\n", ge2d->turbo);
}

static ssize_t turbo_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct meson_ge2d *ge2d = dev_get_drvdata(dev);
	bool val;
	int ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	WRITE_ONCE(ge2d->turbo, val);
	dev_info(dev, "turbo %s (rate target: %lu MHz)\n",
		 val ? "enabled" : "disabled",
		 ge2d_clock_rate(ge2d) / 1000000);
	return count;
}

static DEVICE_ATTR_RW(turbo);

static ssize_t burst_config_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct meson_ge2d *ge2d = dev_get_drvdata(dev);
	return sysfs_emit(buf, "0x%x\n", ge2d->burst_ctrl4);
}

static ssize_t burst_config_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct meson_ge2d *ge2d = dev_get_drvdata(dev);
	u32 val;
	int ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;
	ge2d->burst_ctrl4 = val & GENMASK(28, 16);
	return count;
}

static DEVICE_ATTR_RW(burst_config);

static struct attribute *ge2d_attrs[] = {
	&dev_attr_turbo.attr,
	&dev_attr_burst_config.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ge2d);

static const struct twod_backend_ops ge2d_backend;
static const struct twod_backend_ops ge2d_backend_own_domain;

static int ge2d_probe(struct platform_device *pdev)
{
	const struct meson_ge2d_match_data *match;
	struct meson_ge2d *ge2d;
	void __iomem *regs;
	int ret = 0;
	int irq;

	if (!pdev->dev.of_node)
		return -ENODEV;

	match = of_device_get_match_data(&pdev->dev);

	ge2d = devm_kzalloc_obj(&pdev->dev, *ge2d);
	if (!ge2d)
		return -ENOMEM;

	ge2d->dev = &pdev->dev;

	/*
	 * Constrain the advertised max resolution by the board's CMA pool.  The
	 * 8K hardware max (MAX_WIDTH/HEIGHT) implies an 8192x8192x4 = 256 MB
	 * single DMA buffer, which fits S905X/SM1 (980 MB CMA) but NOT S805X
	 * (256 MB CMA) -- there an S_FMT at that size makes dma_alloc fail with a
	 * page-alloc WARN.  totalcma_pages is not exported to modules, so estimate
	 * CMA as totalram/4 (CMA defaults to ~25% of RAM on Amlogic: cma=1G on 4GB,
	 * cma=256M on 1GB) with 70% headroom -- the same proxy the meson-vdec
	 * driver uses (vdec.c).  A ge2d M2M op needs a src AND a dst contiguous
	 * buffer at worst case 4 bytes/pixel, so budget both within `usable`
	 * (divide by 2*4=8) and derive the square max dimension.  Result: ~4672 on
	 * S805X (1GB RAM/256 MB CMA), 8192 (== hw max) on S905X/SM1 (4GB/980 MB) --
	 * the clamp only ever reduces below the hw max on small-CMA boards.  Per
	 * the hardware maximum, constrained by CMA.
	 */
	{
		u64 ram_bytes = (u64)totalram_pages() << PAGE_SHIFT;
		u64 usable = (ram_bytes / 4) * 70 / 100;   /* CMA est * headroom */
		u32 dim = int_sqrt(usable / 8);            /* /(src+dst * 4 Bpp) */

		/*
		 * The two axes are clamped by different limits on purpose. The
		 * width's is the engine's, and the line it produces is held
		 * under MAX_STRIDE by try_fmt; the height's is the canvas LUT's
		 * field, because the height travels into that entry unchanged.
		 * Both keep the 64-alignment, so the height the probe prints is
		 * a height a board can actually select.
		 */
		dim = min_t(u32, dim, MAX_WIDTH) & ~63u;   /* clamp to hw max, 64-align */
		if (dim < 256)
			dim = 256;                         /* sanity floor */
		ge2d->max_width = dim;
		ge2d->max_height = max_t(u32, min_t(u32, dim, MAX_HEIGHT) & ~63u, 256);
		dev_info(&pdev->dev,
			 "max resolution %ux%u (RAM %llu MiB, CMA est %llu MiB)\n",
			 ge2d->max_width, ge2d->max_height, ram_bytes >> 20,
			 (ram_bytes / 4) >> 20);
	}

	/*
	 * No mutex here: the lock the vb2 queues and the open/release path take
	 * belongs to the V4L2 half (struct ge2d_v4l2), whose lifetime is the open
	 * files', not this driver's.
	 */
	ge2d->eng = devm_twod_engine_create(&pdev->dev, "meson-ge2d",
					    match->own_domain ? &ge2d_backend_own_domain :
								&ge2d_backend,
					    ge2d);
	if (IS_ERR(ge2d->eng))
		return PTR_ERR(ge2d->eng);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	/*
	 * Adjust base for GXL register layout.
	 * GXL uses CBUS-relative register indices (0xa0+) while G12A/SM1/AXG
	 * use VAPB3-relative indices (0x8a0+). The GE2D_REG() macro always
	 * uses the 0x8a0 base. Adding reg_base (-0x2000 for GXL) to the
	 * ioremap pointer compensates so GE2D_REG(x) hits the right offset.
	 * A9 has GXL's offsets.
	 */
	if (match)
		regs += match->reg_base;

	ge2d->is_a9 = match && match->is_a9;	/* the interrupt handler reads it */
	ge2d->map = devm_regmap_init_mmio(ge2d->dev, regs,
					  ge2d->is_a9 ? &meson_ge2d_a9_regmap_conf :
							&meson_ge2d_regmap_conf);
	if (IS_ERR(ge2d->map))
		return PTR_ERR(ge2d->map);

	if (ge2d->is_a9) {
		/* the address registers hold 32 bits, in units of 8 bytes */
		ret = dma_set_mask_and_coherent(ge2d->dev, DMA_BIT_MASK(35));
		if (ret)
			return ret;
	}

	irq = platform_get_irq(pdev, 0);
	ret = devm_request_irq(ge2d->dev, irq, ge2d_isr, 0,
			       dev_name(ge2d->dev), ge2d);
	if (ret < 0) {
		dev_err(ge2d->dev, "failed to request irq\n");
		return ret;
	}
	/* off across every core reset, a handler in flight waited for */
	twod_engine_set_irq(ge2d->eng, irq);

	ge2d->rst = devm_reset_control_get(ge2d->dev, NULL);
	if (IS_ERR(ge2d->rst)) {
		dev_err(ge2d->dev, "failed to get core reset controller\n");
		return PTR_ERR(ge2d->rst);
	}

	if (ge2d->is_a9) {
		ge2d->clk_gate = devm_clk_get(ge2d->dev, "bus");
		if (IS_ERR(ge2d->clk_gate))
			return dev_err_probe(ge2d->dev, PTR_ERR(ge2d->clk_gate),
					     "failed to get bus clock\n");
		ge2d->clk = devm_clk_get(ge2d->dev, "core");
		if (IS_ERR(ge2d->clk))
			return dev_err_probe(ge2d->dev, PTR_ERR(ge2d->clk),
					     "failed to get core clock\n");
		ge2d->clk_arb = devm_clk_get(ge2d->dev, "arb");
		if (IS_ERR(ge2d->clk_arb))
			return dev_err_probe(ge2d->dev, PTR_ERR(ge2d->clk_arb),
					     "failed to get arb clock\n");
		goto have_clocks;
	}

	ge2d->clk = devm_clk_get(ge2d->dev, "vapb");
	if (IS_ERR(ge2d->clk)) {
		/* Fallback: unnamed clock (for old DT compat) */
		ge2d->clk = devm_clk_get(ge2d->dev, NULL);
		if (IS_ERR(ge2d->clk)) {
			dev_err(ge2d->dev, "failed to get vapb clock\n");
			return PTR_ERR(ge2d->clk);
		}
	}

	/* Optional bus gate clock (HHI_GCLK_MPEG1 GE2D gate) */
	ge2d->clk_gate = devm_clk_get_optional(ge2d->dev, "g2d");
	if (IS_ERR(ge2d->clk_gate))
		return PTR_ERR(ge2d->clk_gate);

have_clocks:
	ge2d->has_baddr     = match ? match->has_baddr     : true;
	ge2d->has_src2_alp  = match ? match->has_src2_alp  : false;
	ge2d->has_hang_flag = match ? match->has_hang_flag : false;
	ge2d->has_deep_color = match ? match->has_deep_color : false;
	ge2d->has_canvas_swap = match ? match->has_canvas_swap : false;
	ge2d->max_rate      = match ? match->max_rate      : 250000000;
	ge2d->turbo_rate    = match ? match->turbo_rate    : 0;
	/* Default burst: max on G12B/SM1 (live bits), harmless on GXL (dead bits) */
	ge2d->burst_ctrl4   = (3 << 16) | BIT(28);
	/* A9, as the BSP: 64-byte bursts, FIFO and burst controls 0 */
	if (ge2d->is_a9)
		ge2d->burst_ctrl4 = BIT(28);

	if (!ge2d->has_baddr) {
		ge2d->canvas = meson_canvas_get(ge2d->dev);
		if (IS_ERR(ge2d->canvas)) {
			dev_err(ge2d->dev, "failed to get canvas provider\n");
			return PTR_ERR(ge2d->canvas);
		}
	}

	platform_set_drvdata(pdev, ge2d);

	pm_runtime_enable(&pdev->dev);
	pm_runtime_use_autosuspend(&pdev->dev);
	/*
	 * Keep-power across the m2m queue (GI-021).  The autosuspend delay is
	 * the window the power domain + VAPB clock stay up after the last blit
	 * before the runtime-suspend gate fires.  At the old 50ms a streaming
	 * blit burst that spaces blits >50ms apart got a full
	 * runtime_suspend->runtime_resume cycle BETWEEN consecutive blits, and
	 * each runtime_resume re-runs reset_control_assert/deassert(RESET_GE2D)
	 * -- the per-blit reset/clock-gate that is the busy->idle EDGE-IRQ
	 * drop window (the IRQ has no pending/clear register, so an edge lost
	 * while the clock is gated is gone forever).  Raise it to 1s so a
	 * back-to-back burst stays powered and the IP is reset ONCE per real
	 * power-on, mirroring the BSP "power on once, run the queue, power off"
	 * model.  An idle ge2d still autosuspends after 1s, so the static-power
	 * cost when truly idle is unchanged.
	 */
	pm_runtime_set_autosuspend_delay(&pdev->dev, 1000);
	ret = pm_runtime_resume_and_get(&pdev->dev);
	if (ret) {
		dev_err(ge2d->dev, "failed to enable power: %d\n", ret);
		goto disable_pm;
	}

	if (ge2d->is_a9)
		dev_info(&pdev->dev, "GE2D clock: %lu MHz\n",
			 clk_get_rate(ge2d->clk) / 1000000);
	else
		dev_info(&pdev->dev, "GE2D clock: %lu MHz (max %lu MHz, turbo %lu MHz)\n",
			 clk_get_rate(ge2d->clk) / 1000000,
			 ge2d->max_rate / 1000000,
			 ge2d->turbo_rate / 1000000);

	pm_runtime_put(&pdev->dev);

	/*
	 * The V4L2 m2m device is a client: an auxiliary device the ge2d_v4l2
	 * module binds to (and registers the video node from).
	 */
	ret = twod_engine_add_client(ge2d->eng, "meson_ge2d_v4l2");
	if (ret)
		goto disable_pm;

	ret = twod_engine_add_client(ge2d->eng, "drm");
	if (ret)
		goto disable_pm;

	/*
	 * SM1 (own_domain) has the filed GI-028 decoder-contention hazard:
	 *  attach a 5 ms SFQ bandwidth bucket to the global
	 * decoder-protection registry so active meson-vdec traffic engages it.
	 */
	if (match->own_domain) {
		ge2d->bw_bucket = twod_bw_bucket_create(5000000ULL);
		if (!IS_ERR(ge2d->bw_bucket)) {
			twod_bw_bucket_attach(ge2d->eng, ge2d->bw_bucket);
			twod_bw_bucket_register_global(ge2d->bw_bucket);
		} else {
			ge2d->bw_bucket = NULL;
		}
	}

	/* in-kernel clients naming this node (the DRM writeback) bind from here */
	twod_engine_publish(ge2d->eng);

	return 0;

disable_pm:
	pm_runtime_disable(&pdev->dev);

	return ret;
}

static void ge2d_remove(struct platform_device *pdev)
{
	struct meson_ge2d *ge2d = platform_get_drvdata(pdev);

	/*
	 * Unbind the in-kernel clients (each one's jobs ended, its queue
	 * destroyed; the next use finds the engine again after a rebind) and
	 * remove the clients (the V4L2 driver's remove unregisters the video
	 * node and releases its m2m device), then stop the engine's watchdog,
	 * so no job armed afterwards fires from the devm-freed engine after
	 * .remove() returns (the use-after-free panic of 2026-06-06,
	 * list-poison fn pointer in __run_timer_base).
	 */
	if (ge2d->bw_bucket) {
		twod_bw_bucket_unregister_global(ge2d->bw_bucket);
		twod_bw_bucket_detach(ge2d->eng);
		twod_bw_bucket_destroy(ge2d->bw_bucket);
		ge2d->bw_bucket = NULL;
	}
	twod_engine_shutdown(ge2d->eng);

	pm_runtime_disable(&pdev->dev);
}

static int ge2d_runtime_suspend(struct device *dev)
{
	struct meson_ge2d *ge2d = dev_get_drvdata(dev);

	dev_dbg(dev, "runtime_suspend: disabling clk\n");
	clk_disable_unprepare(ge2d->clk);
	clk_disable_unprepare(ge2d->clk_arb);
	clk_disable_unprepare(ge2d->clk_gate);
	return 0;
}

static int ge2d_runtime_resume(struct device *dev)
{
	struct meson_ge2d *ge2d = dev_get_drvdata(dev);
	int ret;

	dev_dbg(dev, "runtime_resume: enabling clk+reset\n");

	/* Enable bus gate first so registers become accessible */
	ret = clk_prepare_enable(ge2d->clk_gate);
	if (ret) {
		dev_err(dev, "Cannot enable ge2d bus gate: %d\n", ret);
		return ret;
	}

	ret = clk_prepare_enable(ge2d->clk_arb);
	if (ret) {
		dev_err(dev, "Cannot enable ge2d arb clock: %d\n", ret);
		clk_disable_unprepare(ge2d->clk_gate);
		return ret;
	}

	ret = clk_prepare_enable(ge2d->clk);
	if (ret) {
		dev_err(dev, "Cannot enable ge2d sclk: %d\n", ret);
		clk_disable_unprepare(ge2d->clk_arb);
		clk_disable_unprepare(ge2d->clk_gate);
		return ret;
	}

	/*
	 * Set the rate only when it would change: turbo moved, or the clock no
	 * longer reads what the last set left (VAPB is shared with the VPU).
	 * clk_set_rate() of the rate already running took 123-135 us of a
	 * 280 us resume on SM1. On A9 the rate is not this driver's to set.
	 */
	if (!ge2d->is_a9) {
		unsigned long want = ge2d_clock_rate(ge2d);

		if (want != ge2d->rate_req || clk_get_rate(ge2d->clk) != ge2d->rate_got) {
			clk_set_rate(ge2d->clk, want);
			ge2d->rate_req = want;
			ge2d->rate_got = clk_get_rate(ge2d->clk);
		}
	}
	dev_dbg(dev, "DFS: %luMHz (turbo=%d)\n",
		clk_get_rate(ge2d->clk) / 1000000,
		ge2d->turbo);

	reset_control_assert(ge2d->rst);
	if (ge2d_settle_us)
		udelay(ge2d_settle_us);
	reset_control_deassert(ge2d->rst);
	if (ge2d_settle_us)
		udelay(ge2d_settle_us);
	ge2d->coef_loaded = NULL;	/* reset, and the domain may have been off */
	ge2d_shadow_forget(ge2d);

	return 0;
}

/*
 * System sleep: the 2D core drains the
 * engine and powers it down. The V4L2 client is a child device, so its own
 * suspend has paused the m2m device already.
 */
static int ge2d_suspend(struct device *dev)
{
	struct meson_ge2d *ge2d = dev_get_drvdata(dev);

	return twod_engine_suspend(ge2d->eng);
}

static int ge2d_resume(struct device *dev)
{
	struct meson_ge2d *ge2d = dev_get_drvdata(dev);

	return twod_engine_resume(ge2d->eng);
}

static const struct dev_pm_ops ge2d_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(ge2d_suspend, ge2d_resume)
	RUNTIME_PM_OPS(ge2d_runtime_suspend, ge2d_runtime_resume, NULL)
};

static const struct of_device_id meson_ge2d_match[] = {
	{ .compatible = "amlogic,axg-ge2d", .data = &ge2d_axg },
	{ .compatible = "amlogic,gxl-ge2d", .data = &ge2d_gxl },
	{ .compatible = "amlogic,g12a-ge2d", .data = &ge2d_g12a },
	{ .compatible = "amlogic,sm1-ge2d", .data = &ge2d_sm1 },
	{ .compatible = "amlogic,a9-ge2d", .data = &ge2d_a9 },
	{},
};

MODULE_DEVICE_TABLE(of, meson_ge2d_match);

static struct platform_driver ge2d_drv = {
	.probe = ge2d_probe,
	.remove = ge2d_remove,
	.driver = {
		.name = "meson-ge2d",
		.of_match_table = meson_ge2d_match,
		.pm = &ge2d_pm_ops,
		.dev_groups = ge2d_groups,
	},
};

module_platform_driver(ge2d_drv);

MODULE_AUTHOR("Neil Armstrong <narmstrong@baylibre.com>");
MODULE_DESCRIPTION("Amlogic 2D Graphic Acceleration Unit");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");

/* The kernel-API job format: its formats, canvases and register program */

static const struct {
	unsigned int hw_fmt;
	unsigned int hw_map;
	unsigned int depth;
	bool yuv;
	bool alpha;
} ge2d_kapi_fmts[] = {
	[GE2D_FMT_XRGB8888] = { GE2D_FORMAT_32BIT, GE2D_COLOR_MAP_ARGB8888,
				 32, false, false },
	[GE2D_FMT_ARGB8888] = { GE2D_FORMAT_32BIT, GE2D_COLOR_MAP_ARGB8888,
				 32, false, true },
	/* DRM RGB888 = memory {B,G,R}: hw map RGB888 (V4L2 BGR24 uses it) */
	[GE2D_FMT_RGB888]   = { GE2D_FORMAT_24BIT, GE2D_COLOR_MAP_RGB888,
				 24, false, false },
	/* DRM BGR888 = memory {R,G,B}: hw map BGR888 (V4L2 RGB24 uses it) */
	[GE2D_FMT_BGR888]   = { GE2D_FORMAT_24BIT, GE2D_COLOR_MAP_BGR888,
				 24, false, false },
	[GE2D_FMT_RGB565]   = { GE2D_FORMAT_16BIT, GE2D_COLOR_MAP_RGB565,
				 16, false, false },
	/* hw map 0 = memory {Cb,Y0,Cr,Y1}, see the V4L2 UYVY entry */
	[GE2D_FMT_UYVY]     = { GE2D_FORMAT_16BIT, GE2D_COLOR_MAP_YUV422,
				 16, true, false },
	/* the same map: the canvas swaps the bytes, see ge2d_kapi_endian() */
	[GE2D_FMT_YUYV]     = { GE2D_FORMAT_16BIT, GE2D_COLOR_MAP_YUV422,
				 16, true, false },
	[GE2D_FMT_NV12]     = { GE2D_FORMAT_24BIT, GE2D_COLOR_MAP_NV12,
				 8, true, false },
	[GE2D_FMT_NV21]     = { GE2D_FORMAT_24BIT, GE2D_COLOR_MAP_NV21,
				 8, true, false },
	/* DRM XBGR/ABGR8888 = memory {R,G,B,A}: hw map ABGR8888 (V4L2 RGBX32/RGBA32 use it) */
	[GE2D_FMT_XBGR8888] = { GE2D_FORMAT_32BIT, GE2D_COLOR_MAP_ABGR8888,
				 32, false, false },
	[GE2D_FMT_ABGR8888] = { GE2D_FORMAT_32BIT, GE2D_COLOR_MAP_ABGR8888,
				 32, false, true },
};


static bool ge2d_kapi_fmt_is_nv(enum meson_ge2d_fmt fmt)
{
	return fmt == GE2D_FMT_NV12 || fmt == GE2D_FMT_NV21;
}

/*
 * The engine's only 16-bit YUV 4:2:2 order is UYVY. The canvas can swap the two
 * bytes of every 16-bit word on the way to and from memory, which makes it YUYV.
 */
static u8 ge2d_kapi_endian(enum meson_ge2d_fmt fmt)
{
	return fmt == GE2D_FMT_YUYV ? MESON_CANVAS_ENDIAN_SWAP16 : 0;
}

static bool ge2d_kapi_fmt_ok(const struct meson_ge2d *ge2d, enum meson_ge2d_fmt fmt)
{
	return !ge2d_kapi_endian(fmt) || ge2d->has_canvas_swap;
}

static int ge2d_kapi_setup_addr(struct meson_ge2d *ge2d,
				const struct meson_ge2d_job *job, struct twod_job *tj,
				bool src_nv, bool dst_nv,
				u8 *src1_canvas, u8 *src1_canvas_uv,
				u8 *src2_canvas,
				u8 *dst1_canvas, u8 *dst2_canvas)
{
	dma_addr_t src_dma = twod_job_dma(tj, GE2D_SURF_SRC1);
	dma_addr_t dst_dma = twod_job_dma(tj, tj->from_drm ? 1 : GE2D_SURF_DST);
	u32 src_full_h = job->src_buf_h ? job->src_buf_h : (job->src_y + job->src_h);
	u32 dst_full_h = job->dst_buf_h ? job->dst_buf_h : (job->dst_y + job->dst_h);
	dma_addr_t src_uv_dma = (tj->from_drm && src_nv) ?
				(src_dma + (dma_addr_t)job->src_stride * src_full_h) :
				twod_job_dma(tj, GE2D_SURF_SRC1_UV);
	dma_addr_t dst_uv_dma = (tj->from_drm && dst_nv) ?
				(dst_dma + (dma_addr_t)job->dst_stride * dst_full_h) :
				twod_job_dma(tj, GE2D_SURF_DST_UV);
	u32 src1_canvas_reg, dst_canvas_reg;
	struct ge2d_canvas_cfg cfg[GE2D_CANVAS_MAX];
	unsigned int ncfg = 0;
	int ret;

	if (ge2d->is_a9) {
		ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC1_Y, src_dma, job->src_stride);
		if (!ret && src_nv)
			ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC1_CB, src_uv_dma,
					     job->src_stride);
		/* SRC2 reads the destination Y plane, as below */
		if (!ret)
			ret = ge2d_set_plane(ge2d, GE2D_PLANE_SRC2, dst_dma,
					     job->dst_stride);
		if (!ret)
			ret = ge2d_set_plane(ge2d, GE2D_PLANE_DST1, dst_dma,
					     job->dst_stride);
		if (!ret && dst_nv)
			ret = ge2d_set_plane(ge2d, GE2D_PLANE_DST2, dst_uv_dma,
					     job->dst_stride);
		if (ret)
			return ret;
		ge2d_bypass_extra_matrices(ge2d);
	} else if (ge2d->has_baddr) {
		ge2d_write(ge2d, GE2D_SRC1_BADDR_CTRL,
			     (src_dma + 7) >> 3);
		ge2d_write(ge2d, GE2D_SRC1_STRIDE_CTRL,
			     (job->src_stride + 7) >> 3);
		ge2d_write(ge2d, GE2D_SRC2_BADDR_CTRL,
			     (dst_dma + 7) >> 3);
		ge2d_write(ge2d, GE2D_SRC2_STRIDE_CTRL,
			     (job->dst_stride + 7) >> 3);
		ge2d_write(ge2d, GE2D_DST1_BADDR_CTRL,
			     (dst_dma + 7) >> 3);
		ge2d_write(ge2d, GE2D_DST1_STRIDE_CTRL,
			     (job->dst_stride + 7) >> 3);
		/* NV12: BADDR mode only provides Y plane; UV is ignored. */
	} else {
		ret = meson_canvas_alloc(ge2d->canvas, src1_canvas);
		if (ret)
			return ret;
		ret = meson_canvas_alloc(ge2d->canvas, src2_canvas);
		if (ret)
			goto free_src1;
		ret = meson_canvas_alloc(ge2d->canvas, dst1_canvas);
		if (ret)
			goto free_src2;

		ge2d_want_canvas(cfg, &ncfg, *src1_canvas,
				 src_dma, job->src_stride,
				 src_full_h);
		/* SRC2 reads the destination Y plane for blend feedback */
		ge2d_want_canvas(cfg, &ncfg, *src2_canvas,
				 dst_dma, job->dst_stride,
				 dst_full_h);
		ge2d_want_canvas(cfg, &ncfg, *dst1_canvas,
				 dst_dma, job->dst_stride,
				 dst_full_h);
		cfg[0].endian = ge2d_kapi_endian(job->src_fmt);
		cfg[1].endian = ge2d_kapi_endian(job->dst_fmt);
		cfg[2].endian = cfg[1].endian;

		/* NV12/NV21 source: allocate UV canvas (interleaved CbCr) */
		if (src_nv) {
			ret = meson_canvas_alloc(ge2d->canvas, src1_canvas_uv);
			if (ret)
				goto free_dst1;
			ge2d_want_canvas(cfg, &ncfg, *src1_canvas_uv,
					 src_uv_dma,
					 job->src_stride, src_full_h / 2);
		}

		/* NV12/NV21 destination: allocate UV canvas (interleaved CbCr) */
		if (dst_nv) {
			ret = meson_canvas_alloc(ge2d->canvas, dst2_canvas);
			if (ret)
				goto free_src1_uv;
			ge2d_want_canvas(cfg, &ncfg, *dst2_canvas,
					 dst_uv_dma,
					 job->dst_stride, dst_full_h / 2);
		}

		/*
		 * None of the entries is written unless all of them can be.
		 * A refusal here leaves every ID this job took to the unwind
		 * below, and the caller refuses the job -- see
		 * ge2d_apply_canvases() for why the answer is not ignorable.
		 */
		ret = ge2d_apply_canvases(ge2d, cfg, ncfg);
		if (ret)
			goto free_all;

		/*
		 * SRC1_CANVAS: bits 31:24 = Y canvas, 23:16 = UV canvas
		 * (bits 23:16 are the CbCr canvas for NV; zero for packed).
		 */
		src1_canvas_reg = FIELD_PREP(GE2D_SRC1_CANVAS_ADDR, *src1_canvas);
		if (src_nv)
			src1_canvas_reg |= (u32)(*src1_canvas_uv) << 16;
		ge2d_write(ge2d, GE2D_SRC1_CANVAS, src1_canvas_reg);

		/*
		 * SRC2_DST_CANVAS: bits 23:16 = DST2 (UV out), 15:8 = SRC2,
		 *                  7:0 = DST1 (Y out).
		 */
		dst_canvas_reg = FIELD_PREP(GE2D_SRC2_CANVAS_ADDR, *src2_canvas) |
				 FIELD_PREP(GE2D_DST1_CANVAS_ADDR, *dst1_canvas);
		if (dst_nv)
			dst_canvas_reg |= FIELD_PREP(GE2D_DST2_CANVAS_ADDR,
						     *dst2_canvas);
		ge2d_write(ge2d, GE2D_SRC2_DST_CANVAS, dst_canvas_reg);
	}
	return 0;

free_all:
	if (dst_nv)
		meson_canvas_free(ge2d->canvas, *dst2_canvas);
free_src1_uv:
	if (src_nv)
		meson_canvas_free(ge2d->canvas, *src1_canvas_uv);
free_dst1:
	meson_canvas_free(ge2d->canvas, *dst1_canvas);
free_src2:
	meson_canvas_free(ge2d->canvas, *src2_canvas);
free_src1:
	meson_canvas_free(ge2d->canvas, *src1_canvas);
	return ret;
}

/* The kernel-API register program: formats and sizes only, from the job's state */
/*
 * The INI_CTRL word that centre-aligns one axis of the render-node scaler for
 * @step, the phase step with 1 << 24 one source pixel.
 *
 * Measured on G12B with no pre-decimator: the first output pixel samples the
 * source at 1 + ini - rpt, ini being the initial phase as a fraction of a source
 * pixel and rpt the repeat count in bits 30:29. Centre alignment wants it at
 * (step - 1) / 2. The phase field holds less than one pixel, so from a 5:1
 * downscale up the word is the field's maximum and the picture stays
 * (step - 1) / 2 - 2 source pixels early.
 */
static u32 ge2d_kapi_ini_ctrl(u32 step)
{
	const u32 one = 1U << 24;
	u32 d;

	if (step < one)
		return (2U << 29) | ((step + one) >> 1);
	d = (step - one) >> 1;
	if (d < one)
		return (1U << 29) | d;
	if (d < 2 * one)
		return d - one;
	return one - 1;
}

/*
 * @y0 and @rows select the rows of an unscaled job this start runs, counted
 * from the job's first row: all of them, or one strip of a split job. The
 * clip windows stay the whole job's, so a strip's first and last rows read
 * the chroma lines next to them as the unsplit job does, and only the job's
 * own edges repeat.
 */
static void ge2d_kapi_hw_start(struct meson_ge2d *ge2d,
			       const struct meson_ge2d_job *job,
			       u32 y0, u32 rows)
{
	u32 src_y = job->src_y + y0, dst_y = job->dst_y + y0;
	u32 src_h = rows == job->dst_h ? job->src_h : rows;
	u32 dst_h = rows;
	bool src_yuv = ge2d_kapi_fmts[job->src_fmt].yuv;
	bool dst_yuv = ge2d_kapi_fmts[job->dst_fmt].yuv;
	bool src_alpha = ge2d_kapi_fmts[job->src_fmt].alpha;
	bool dst_alpha = ge2d_kapi_fmts[job->dst_fmt].alpha;
	bool src_nv = ge2d_kapi_fmt_is_nv(job->src_fmt);
	bool dst_nv = ge2d_kapi_fmt_is_nv(job->dst_fmt);
	/* Source has horizontal chroma subsampling (422 or 420) */
	bool src_x_yc_ratio = src_yuv &&
			       (src_nv ||
				ge2d_kapi_fmts[job->src_fmt].depth == 16);
	u32 reg;

	/* No soft reset per job: see ge2d_hw_start(). */

	/* Init outside-source alpha to 0 (transparent) for both SRC1 and SRC2.
	 * BSP ge2d_hw.c programs bits [7:0] = SRC1 outside_alpha,
	 * bits [23:16] = SRC2 outside_alpha. Zero = fully transparent
	 * outside the source clip rectangle.
	 */
	ge2d_write(ge2d, GE2D_SRC_OUTSIDE_ALPHA, 0);

	/*
	 * GE2D_GEN_CTRL4: bit 0 is hang_flag. BSP sets it to 1 on G12A/G12B/SM1
	 * per blit to disable the dp_out_done/scale_out_done hang fix present on
	 * those SoCs (which can trigger at high downscale ratios). GXL/AXG do not
	 * have the hang fix hardware so bit 0 has no effect and is left 0.
	 * Bits [28:16] are FIFO/burst config; BSP defaults all to 0 (512-entry
	 * FIFO, 24x64 burst, canvas mode), so we write only the hang_flag bit.
	 */
	ge2d_write(ge2d, GE2D_GEN_CTRL4,
		     (ge2d->has_hang_flag ? BIT(0) : 0) | ge2d->burst_ctrl4);

	/* Datapath duty-cycle: BSP inits to 0 (always on, no duty-cycle gating).
	 * bit 31 = dp_onoff_mode, bits [30:16] = dp_on_cnt,
	 * bit 15 = vfmt_onoff_en, bits [14:0] = dp_off_cnt.
	 */
	ge2d_write(ge2d, GE2D_DP_ONOFF_CTRL, 0);

	/* GEN_CTRL0: SRC1 YC ratio flags and separate enable */
	reg = src_x_yc_ratio ? GE2D_SRC1_X_YC_RATIO : 0;
	if (src_nv)
		reg |= GE2D_SRC1_Y_YC_RATIO | GE2D_SRC1_SEP_EN;
	ge2d_write(ge2d, GE2D_GEN_CTRL0, reg);

	ge2d_write(ge2d, GE2D_GEN_CTRL1,
		     FIELD_PREP(GE2D_INTERRUPT_CTRL, 2) |
		     FIELD_PREP(GE2D_SRC2_BURST_SIZE_CTRL, 3) |
		     FIELD_PREP(GE2D_SRC1_BURST_SIZE_CTRL, 0x3f) |
		     FIELD_PREP(GE2D_SRC1_GB_ALPHA, 255));
	ge2d_write(ge2d, GE2D_GEN_CTRL2,
		     /*
		      * Every port LITTLE, as the V4L2 path: the endian bit
		      * reverses the bytes of each 64-bit word, per port. BIG on
		      * the NV ports cancelled only for an unscaled NV to NV
		      * copy; a scaled one and every NV/RGB pair came out
		      * reversed per 8 bytes.
		      */
		     GE2D_SRC1_LITTLE_ENDIAN |
		     GE2D_SRC2_LITTLE_ENDIAN |
		     GE2D_DST_LITTLE_ENDIAN |
		     GE2D_SRC2_COLOR_EXPAND_MODE |
		     GE2D_SRC1_COLOR_EXPAND_MODE |
		     FIELD_PREP(GE2D_DST1_COLOR_MAP,
				ge2d_kapi_fmts[job->dst_fmt].hw_map) |
		     FIELD_PREP(GE2D_DST1_FORMAT,
				dst_nv ? GE2D_FORMAT_8BIT :
				ge2d_kapi_fmts[job->dst_fmt].hw_fmt) |
		     FIELD_PREP(GE2D_SRC2_COLOR_MAP,
				ge2d_kapi_fmts[job->dst_fmt].hw_map) |
		     FIELD_PREP(GE2D_SRC2_FORMAT,
				dst_nv ? GE2D_FORMAT_8BIT :
				ge2d_kapi_fmts[job->dst_fmt].hw_fmt) |
		     FIELD_PREP(GE2D_SRC1_COLOR_MAP,
				ge2d_kapi_fmts[job->src_fmt].hw_map) |
		     FIELD_PREP(GE2D_SRC1_FORMAT,
				ge2d_kapi_fmts[job->src_fmt].hw_fmt));

	/* GEN_CTRL3: DST1 enable + DST2 for NV12/NV21 output */
	if (dst_nv) {
		u32 dst2_map = ge2d_kapi_fmts[job->dst_fmt].hw_map >= 5 ?
			       ge2d_kapi_fmts[job->dst_fmt].hw_map - 5 : 0;

		ge2d_write(ge2d, GE2D_GEN_CTRL3,
			     GE2D_DST1_ENABLE |
			     GE2D_DST2_ENABLE |
			     (job->round_mode ? GE2D_DST2_COLOR_ROUND_MODE : 0) |
			     FIELD_PREP(GE2D_DST2_X_DISCARD_MODE, 3) |
			     FIELD_PREP(GE2D_DST2_Y_DISCARD_MODE, 3) |
			     FIELD_PREP(GE2D_DST2_COLOR_MAP, dst2_map) |
			     FIELD_PREP(GE2D_DST2_FORMAT, GE2D_FORMAT_16BIT));
	} else {
		ge2d_write(ge2d, GE2D_GEN_CTRL3, GE2D_DST1_ENABLE);
	}

	ge2d_update_bits(ge2d, GE2D_GEN_CTRL1, GE2D_DST1_COLOR_ROUND_MODE,
			 job->round_mode ? GE2D_DST1_COLOR_ROUND_MODE : 0);

	/* CSC: honour job->csc_mode (defaults to BT.601 limited when 0) */
	if (src_yuv && !dst_yuv)
		ge2d_set_csc_mode(ge2d, true, job->csc_mode,
				  job->csc_coef, job->csc_pre, job->csc_post);
	else if (!src_yuv && dst_yuv)
		ge2d_set_csc_mode(ge2d, false, job->csc_mode,
				  job->csc_coef, job->csc_pre, job->csc_post);
	else if (job->csc_mode == DRM_TWOD_CSC_CUSTOM)
		ge2d_set_csc_mode(ge2d, false, DRM_TWOD_CSC_CUSTOM,
				  job->csc_coef, job->csc_pre, job->csc_post);
	else
		ge2d_write(ge2d, GE2D_MATRIX_COEF22_CTRL, 0);

	/* Chroma formatter: only for sources with chroma subsampling */
	if (src_x_yc_ratio) {
		/* co-sited horizontal chroma, as the V4L2 path (GI-032) */
		u32 fmt_ctrl = GE2D_SRC1_HFMT_EN |
			       FIELD_PREP(GE2D_SRC1_X_CHR_PHASE, 0x08);

		/* NV12/NV21: vertical chroma sited as the V4L2 path (GI-033) */
		if (src_nv)
			fmt_ctrl |= GE2D_SRC1_VFMT_EN |
				    FIELD_PREP(GE2D_SRC1_Y_CHR_PHASE, 0xc4);

		ge2d_write(ge2d, GE2D_SRC1_FMT_CTRL, fmt_ctrl);
	} else {
		ge2d_write(ge2d, GE2D_SRC1_FMT_CTRL, 0);
	}

	/* Clip/window */
	ge2d_write(ge2d, GE2D_SRC1_CLIPY_START_END,
		     FIELD_PREP(GE2D_START, job->src_y) |
		     FIELD_PREP(GE2D_END, job->src_y + job->src_h - 1));
	ge2d_write(ge2d, GE2D_SRC1_CLIPX_START_END,
		     FIELD_PREP(GE2D_START, job->src_x) |
		     FIELD_PREP(GE2D_END, job->src_x + job->src_w - 1));
	ge2d_write(ge2d, GE2D_SRC2_CLIPY_START_END,
		     FIELD_PREP(GE2D_START, job->dst_y) |
		     FIELD_PREP(GE2D_END, job->dst_y + job->dst_h - 1));
	ge2d_write(ge2d, GE2D_SRC2_CLIPX_START_END,
		     FIELD_PREP(GE2D_START, job->dst_x) |
		     FIELD_PREP(GE2D_END, job->dst_x + job->dst_w - 1));
	ge2d_write(ge2d, GE2D_DST_CLIPY_START_END,
		     FIELD_PREP(GE2D_START, job->dst_y) |
		     FIELD_PREP(GE2D_END, job->dst_y + job->dst_h - 1));
	ge2d_write(ge2d, GE2D_DST_CLIPX_START_END,
		     FIELD_PREP(GE2D_START, job->dst_x) |
		     FIELD_PREP(GE2D_END, job->dst_x + job->dst_w - 1));
	/*
	 * SRC1_Y_START_END: same fix as v4l2 path -- set extra bits
	 * and expand Y end by +1 for 4:2:0 vertical chroma formatter.
	 *
	 * A vertical scale gets the +1 for every format, as the BSP expands
	 * the source region by one line unconditionally (ge2d_hw.c:1144-1145):
	 * an upscale's last row filters one line past the source, and without
	 * the expansion that line read as zero in colour and alpha instead of
	 * as the clip window's edge (GI-041).
	 */
	ge2d_write(ge2d, GE2D_SRC1_Y_START_END,
		     (src_nv ? (2 << 30) : 0) |
		     FIELD_PREP(GE2D_START, src_y) |
		     FIELD_PREP(GE2D_END,
				src_y + (src_nv || job->src_h != job->dst_h ?
					 src_h : src_h - 1)) |
		     (src_nv ? (3 << 14) : 0));
	ge2d_write(ge2d, GE2D_SRC1_X_START_END,
		     FIELD_PREP(GE2D_START, job->src_x) |
		     FIELD_PREP(GE2D_END, job->src_x + job->src_w - 1) |
		     (src_x_yc_ratio && !dst_yuv ? (3 << 14) : 0));
	ge2d_write(ge2d, GE2D_SRC2_Y_START_END,
		     FIELD_PREP(GE2D_START, dst_y) |
		     FIELD_PREP(GE2D_END, dst_y + dst_h - 1));
	ge2d_write(ge2d, GE2D_SRC2_X_START_END,
		     FIELD_PREP(GE2D_START, job->dst_x) |
		     FIELD_PREP(GE2D_END, job->dst_x + job->dst_w - 1));
	ge2d_write(ge2d, GE2D_DST_Y_START_END,
		     FIELD_PREP(GE2D_START, dst_y) |
		     FIELD_PREP(GE2D_END, dst_y + dst_h - 1));
	ge2d_write(ge2d, GE2D_DST_X_START_END,
		     FIELD_PREP(GE2D_START, job->dst_x) |
		     FIELD_PREP(GE2D_END, job->dst_x + job->dst_w - 1));

	/* Scaler */
	if (job->src_w != job->dst_w || job->src_h != job->dst_h) {
		u32 hsc_phase_step, vsc_phase_step;

		hsc_phase_step = (u32)(((u64)job->src_w << 18) /
				       job->dst_w) << 6;
		vsc_phase_step = (u32)(((u64)job->src_h << 18) /
				       job->dst_h) << 6;

		ge2d_load_scale_coef(ge2d, filt_coef_bilinear);

		ge2d_write(ge2d, GE2D_SC_MISC_CTRL,
			     GE2D_SC_VSC_EN | GE2D_SC_HSC_EN |
			     FIELD_PREP(GE2D_SC_VSC_BANK_LENGTH, 4) |
			     FIELD_PREP(GE2D_SC_HSC_BANK_LENGTH, 4));
		ge2d_write(ge2d, GE2D_HSC_START_PHASE_STEP,
			     hsc_phase_step);
		ge2d_write(ge2d, GE2D_HSC_PHASE_SLOPE, 0);
		ge2d_write(ge2d, GE2D_HSC_INI_CTRL,
			     ge2d_kapi_ini_ctrl(hsc_phase_step));
		ge2d_write(ge2d, GE2D_HSC_ADV_CTRL, 0);
		ge2d_write(ge2d, GE2D_VSC_START_PHASE_STEP,
			     vsc_phase_step);
		ge2d_write(ge2d, GE2D_VSC_PHASE_SLOPE, 0);
		ge2d_write(ge2d, GE2D_VSC_INI_CTRL,
			     ge2d_kapi_ini_ctrl(vsc_phase_step));
		ge2d_write(ge2d, GE2D_VSC_NRND_POINT, 0);
		ge2d_write(ge2d, GE2D_VSC_NRND_PHASE, 0);
		ge2d_write(ge2d, GE2D_HSC_NRND_POINT, 0);
		ge2d_write(ge2d, GE2D_HSC_NRND_PHASE, 0);
	} else {
		ge2d_write(ge2d, GE2D_SC_MISC_CTRL, 0);
		ge2d_write(ge2d, GE2D_HSC_START_PHASE_STEP, 0);
		ge2d_write(ge2d, GE2D_VSC_START_PHASE_STEP, 0);
		ge2d_write(ge2d, GE2D_HSC_INI_CTRL, 0);
		ge2d_write(ge2d, GE2D_VSC_INI_CTRL, 0);
		ge2d_write(ge2d, GE2D_HSC_ADV_CTRL, 0);
		ge2d_write(ge2d, GE2D_VSC_NRND_POINT, 0);
		ge2d_write(ge2d, GE2D_VSC_NRND_PHASE, 0);
		ge2d_write(ge2d, GE2D_HSC_NRND_POINT, 0);
		ge2d_write(ge2d, GE2D_HSC_NRND_PHASE, 0);
	}

	/* ALU: copy source color and alpha */
	reg = GE2D_ALU_DO_COLOR_OPERATION_LOGIC(LOGIC_OPERATION_COPY,
						COLOR_FACTOR_SRC_COLOR);
	if (src_alpha && dst_alpha)
		reg |= GE2D_ALU_DO_ALPHA_OPERATION_LOGIC(LOGIC_OPERATION_COPY,
							  COLOR_FACTOR_SRC_ALPHA);
	else
		reg |= GE2D_ALU_DO_ALPHA_OPERATION_LOGIC(LOGIC_OPERATION_SET,
							  COLOR_FACTOR_ZERO);
	ge2d_write(ge2d, GE2D_ALU_OP_CTRL, reg);

	/* Start */
	ge2d_write(ge2d, GE2D_CMD_CTRL, GE2D_CBUS_CMD_WR);
}

/* ---- The backend ops ---- */

/* A kernel-API job's canvases, in the order ge2d_kapi_blit() freed them */
static void ge2d_be_release_canvases(struct meson_ge2d *ge2d, struct ge2d_kapi_canvases *cv)
{
	if (cv->dst_nv)
		meson_canvas_free(ge2d->canvas, cv->dst2);
	meson_canvas_free(ge2d->canvas, cv->dst1);
	meson_canvas_free(ge2d->canvas, cv->src2);
	if (cv->src_nv)
		meson_canvas_free(ge2d->canvas, cv->src1_uv);
	meson_canvas_free(ge2d->canvas, cv->src1);
}

static int ge2d_drm_fourcc_to_fmt(u32 fourcc, enum meson_ge2d_fmt *out,
				  u32 *min_bpp_bytes, bool *is_nv)
{
	switch (fourcc) {
	case DRM_FORMAT_XRGB8888:
		*out = GE2D_FMT_XRGB8888;
		*min_bpp_bytes = 4;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_ARGB8888:
		*out = GE2D_FMT_ARGB8888;
		*min_bpp_bytes = 4;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_XBGR8888:
		*out = GE2D_FMT_XBGR8888;
		*min_bpp_bytes = 4;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_ABGR8888:
		*out = GE2D_FMT_ABGR8888;
		*min_bpp_bytes = 4;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_RGB888:
		*out = GE2D_FMT_RGB888;
		*min_bpp_bytes = 3;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_BGR888:
		*out = GE2D_FMT_BGR888;
		*min_bpp_bytes = 3;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_RGB565:
		*out = GE2D_FMT_RGB565;
		*min_bpp_bytes = 2;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_UYVY:
		*out = GE2D_FMT_UYVY;
		*min_bpp_bytes = 2;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_YUYV:
		*out = GE2D_FMT_YUYV;
		*min_bpp_bytes = 2;
		*is_nv = false;
		return 0;
	case DRM_FORMAT_NV12:
		*out = GE2D_FMT_NV12;
		*min_bpp_bytes = 1;
		*is_nv = true;
		return 0;
	case DRM_FORMAT_NV21:
		*out = GE2D_FMT_NV21;
		*min_bpp_bytes = 1;
		*is_nv = true;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ge2d_be_validate_drm(struct meson_ge2d *ge2d, struct twod_job *tj)
{
	struct ge2d_hwjob *job = twod_job_priv(tj);
	const struct drm_twod_blit_params *bp;
	const struct drm_twod_blit_params_v2 *bp2 = NULL;
	const struct drm_twod_blit_params_v3 *bp3 = NULL;
	enum meson_ge2d_fmt sfmt, dfmt;
	u32 sbpp, dbpp, sx = 0, sy = 0, dx = 0, dy = 0, sbh = 0, dbh = 0;
	u32 csc_mode = DRM_TWOD_CSC_BT601_LIMITED, round_mode = 0;
	bool snv, dnv;
	u64 sfull_h, dfull_h, sbytes, dbytes;

	if (!tj->state || !tj->surf[0] || !tj->surf[1])
		return -EINVAL;
	if (!ge2d->has_baddr && !ge2d->canvas)
		return -ENOTSUPP;

	if (tj->state->size == sizeof(*bp)) {
		bp = twod_state_params(tj->state);
		if (bp->magic != DRM_TWOD_STATE_BLIT_MAGIC || bp->flags)
			return -EINVAL;
	} else if (tj->state->size == sizeof(*bp2)) {
		bp2 = twod_state_params(tj->state);
		if (bp2->magic != DRM_TWOD_STATE_BLIT2_MAGIC || bp2->flags)
			return -EINVAL;
		bp = (const struct drm_twod_blit_params *)bp2;
		sx = bp2->src_x;
		sy = bp2->src_y;
		dx = bp2->dst_x;
		dy = bp2->dst_y;
		sbh = bp2->src_buf_h;
		dbh = bp2->dst_buf_h;
	} else if (tj->state->size == sizeof(*bp3)) {
		bp3 = twod_state_params(tj->state);
		if (bp3->magic != DRM_TWOD_STATE_BLIT3_MAGIC || bp3->flags ||
		    bp3->reserved || bp3->csc_mode > DRM_TWOD_CSC_CUSTOM ||
		    bp3->round_mode > 1)
			return -EINVAL;
		bp = (const struct drm_twod_blit_params *)bp3;
		sx = bp3->src_x;
		sy = bp3->src_y;
		dx = bp3->dst_x;
		dy = bp3->dst_y;
		sbh = bp3->src_buf_h;
		dbh = bp3->dst_buf_h;
		csc_mode = bp3->csc_mode;
		round_mode = bp3->round_mode;
	} else {
		return -EINVAL;
	}

	if (bp->src_w < 16 || bp->src_w > MAX_WIDTH ||
	    bp->src_h < 16 || bp->src_h > MAX_HEIGHT ||
	    bp->dst_w < 16 || bp->dst_w > MAX_WIDTH ||
	    bp->dst_h < 16 || bp->dst_h > MAX_HEIGHT)
		return -EINVAL;
	if ((u64)sx + bp->src_w > MAX_WIDTH || (u64)sy + bp->src_h > MAX_HEIGHT ||
	    (u64)dx + bp->dst_w > MAX_WIDTH || (u64)dy + bp->dst_h > MAX_HEIGHT)
		return -EINVAL;
	if (ge2d_drm_fourcc_to_fmt(bp->src_fourcc, &sfmt, &sbpp, &snv) ||
	    ge2d_drm_fourcc_to_fmt(bp->dst_fourcc, &dfmt, &dbpp, &dnv))
		return -EINVAL;
	if (!ge2d_kapi_fmt_ok(ge2d, sfmt) || !ge2d_kapi_fmt_ok(ge2d, dfmt))
		return -EINVAL;
	if ((snv && ((sx | sy | bp->src_w | bp->src_h | sbh) & 1)) ||
	    (dnv && ((dx | dy | bp->dst_w | bp->dst_h | dbh) & 1)))
		return -EINVAL;
	if ((u64)bp->src_stride < ((u64)sx + bp->src_w) * sbpp ||
	    (u64)bp->dst_stride < ((u64)dx + bp->dst_w) * dbpp)
		return -EINVAL;
	if ((bp->src_stride & 7) || (bp->dst_stride & 7))
		return -EINVAL;

	sfull_h = sbh ? (u64)sbh : ((u64)sy + bp->src_h);
	dfull_h = dbh ? (u64)dbh : ((u64)dy + bp->dst_h);
	if (sfull_h < (u64)sy + bp->src_h || dfull_h < (u64)dy + bp->dst_h ||
	    sfull_h > MAX_HEIGHT || dfull_h > MAX_HEIGHT)
		return -EINVAL;

	sbytes = (u64)bp->src_stride * (snv ? (sfull_h + sfull_h / 2) : sfull_h);
	dbytes = (u64)bp->dst_stride * (dnv ? (dfull_h + dfull_h / 2) : dfull_h);
	if (sbytes > tj->surf[0]->size || dbytes > tj->surf[1]->size)
		return -EINVAL;

	job->drm_kp.src_x = sx;
	job->drm_kp.src_y = sy;
	job->drm_kp.src_w = bp->src_w;
	job->drm_kp.src_h = bp->src_h;
	job->drm_kp.src_stride = bp->src_stride;
	job->drm_kp.src_buf_h = (u32)sfull_h;
	job->drm_kp.src_fmt = sfmt;
	job->drm_kp.dst_x = dx;
	job->drm_kp.dst_y = dy;
	job->drm_kp.dst_w = bp->dst_w;
	job->drm_kp.dst_h = bp->dst_h;
	job->drm_kp.dst_stride = bp->dst_stride;
	job->drm_kp.dst_buf_h = (u32)dfull_h;
	job->drm_kp.dst_fmt = dfmt;
	job->drm_kp.csc_mode = csc_mode;
	job->drm_kp.round_mode = round_mode;
	if (bp3 && csc_mode == DRM_TWOD_CSC_CUSTOM) {
		memcpy(job->drm_kp.csc_coef, bp3->csc_coef, sizeof(bp3->csc_coef));
		memcpy(job->drm_kp.csc_pre, bp3->csc_pre, sizeof(bp3->csc_pre));
		memcpy(job->drm_kp.csc_post, bp3->csc_post, sizeof(bp3->csc_post));
	}
	return 0;
}

static int ge2d_be_validate(struct twod_engine *eng, struct twod_job *tj)
{
	struct meson_ge2d *ge2d = twod_engine_priv(eng);

	const struct meson_ge2d_job *kp;

	if (tj->from_drm)
		return ge2d_be_validate_drm(ge2d, tj);

	/* every job is built from a state and its source and destination surfaces */
	if (!tj->state || !tj->surf[GE2D_SURF_SRC1] || !tj->surf[GE2D_SURF_DST])
		return -EINVAL;
	/* a V4L2 job's parameters are validated at S_FMT and buf_prepare */
	if (!tj->in_kernel)
		return 0;
	kp = twod_state_params(tj->state);
	if (tj->state->size != sizeof(*kp))
		return -EINVAL;
	if (!ge2d->has_baddr && !ge2d->canvas)
		return -ENOTSUPP;
	if (kp->src_fmt >= ARRAY_SIZE(ge2d_kapi_fmts) ||
	    kp->dst_fmt >= ARRAY_SIZE(ge2d_kapi_fmts))
		return -EINVAL;
	if (!ge2d_kapi_fmt_ok(ge2d, kp->src_fmt) || !ge2d_kapi_fmt_ok(ge2d, kp->dst_fmt))
		return -EINVAL;
	/*
	 * A two-plane format's chroma is its own surface; an empty chroma slot
	 * programs address 0, as a 0 chroma address always did (the DRM
	 * writeback caller passes 0).
	 */
	return 0;
}

/*
 * Run the job's register program into the engine's register image: the V4L2
 * program (ge2d_hw_start() for the job's context) or the kernel-API one
 * (canvases, then ge2d_kapi_hw_start()). Nothing reaches the engine's
 * registers; the canvases are memory-controller writes. On failure nothing
 * was written, so a scaler table the program meant to load is not in the
 * engine either. Runs with the engine's slot held.
 */
static int ge2d_be_precommit(struct twod_engine *eng, struct twod_job *tj)
{
	struct meson_ge2d *ge2d = twod_engine_priv(eng);
	struct ge2d_hwjob *job = twod_job_priv(tj);
	struct ge2d_regimg *img = &ge2d->img;
	int ret = 0;

	img->n = 0;
	img->kick_set = false;
	img->overflow = false;
	ge2d->rec = img;
	if (tj->in_kernel || tj->from_drm) {
		const struct meson_ge2d_job *kp = tj->from_drm ?
			&job->drm_kp : twod_state_params(tj->state);
		struct ge2d_kapi_canvases *cv = &job->cv;

		cv->src_nv = ge2d_kapi_fmt_is_nv(kp->src_fmt);
		cv->dst_nv = ge2d_kapi_fmt_is_nv(kp->dst_fmt);
		ret = ge2d_kapi_setup_addr(ge2d, kp, tj, cv->src_nv, cv->dst_nv,
					   &cv->src1, &cv->src1_uv, &cv->src2,
					   &cv->dst1, &cv->dst2);
		if (!ret && tj->nr_strips > 1) {
			u32 y0 = tj->strip * job->strip_rows;

			/* the last strip takes the rows left over */
			ge2d_kapi_hw_start(ge2d, kp, y0,
					   tj->strip + 1 == tj->nr_strips ?
					   kp->dst_h - y0 : job->strip_rows);
		} else if (!ret) {
			ge2d_kapi_hw_start(ge2d, kp, 0, kp->dst_h);
		}
	} else {
		ret = ge2d_hw_start(ge2d, job->ctx, twod_state_params(tj->state), tj);
	}
	ge2d->rec = NULL;
	if (!ret && (img->overflow || !img->kick_set)) {
		dev_err(ge2d->dev, "GE2D program: %s\n",
			img->overflow ? "register image overflow" : "no start");
		if ((tj->in_kernel || tj->from_drm) && !ge2d->has_baddr)
			ge2d_be_release_canvases(ge2d, &job->cv);
		ret = -EINVAL;
	}
	if (ret)
		ge2d->coef_loaded = NULL;
	return ret;
}

/*
 * Destination pixels one strip may hold:
 * about one 500 us quantum of an unscaled NV12 to XRGB8888 conversion, which
 * runs a 1920x1080 frame in about 4 ms.
 */
#define GE2D_STRIP_PIXELS	(256 * 1024)

/*
 * How many strips a render-node job runs in. Only an unscaled job is split:
 * a scaled strip needs its own initial phase and the filter's source overlap.
 * A job whose source and destination share memory is not split either, since
 * a later strip would read rows an earlier one wrote. Strips are a multiple
 * of 8 rows, so a two-plane format's chroma lines are never divided, and the
 * last strip is never shorter than the engine's minimum height.
 */
static unsigned int ge2d_be_split(struct twod_engine *eng, struct twod_job *tj)
{
	struct ge2d_hwjob *job = twod_job_priv(tj);
	const struct meson_ge2d_job *kp = &job->drm_kp;
	const struct twod_surface *s, *d;
	u32 rows, n;

	job->strip_rows = 0;
	if (!tj->from_drm)
		return 1;
	if (kp->src_w != kp->dst_w || kp->src_h != kp->dst_h)
		return 1;
	s = tj->surf[0];
	d = tj->surf[1];
	if (s->dma < d->dma + d->size && d->dma < s->dma + s->size)
		return 1;
	rows = max(round_down(GE2D_STRIP_PIXELS / kp->dst_w, 8), 16U);
	n = DIV_ROUND_UP(kp->dst_h, rows);
	if (n > 1 && kp->dst_h - (n - 1) * rows < 16)
		n--;
	if (n < 2)
		return 1;
	job->strip_rows = rows;
	return n;
}

/* Write the image in the program's order; ge2d_write() skips what the engine holds */
static void ge2d_be_commit(struct twod_engine *eng, struct twod_job *tj)
{
	struct meson_ge2d *ge2d = twod_engine_priv(eng);
	const struct ge2d_regimg *img = &ge2d->img;
	unsigned int i;

	for (i = 0; i < img->n; i++) {
		const struct ge2d_img_entry *e = &img->e[i];

		if (e->op == GE2D_IMG_RMW)
			ge2d_update_bits(ge2d, e->reg, e->mask, e->val);
		else
			ge2d_write(ge2d, e->reg, e->val);
	}
}

static void ge2d_be_kick(struct twod_engine *eng, struct twod_job *tj)
{
	struct meson_ge2d *ge2d = twod_engine_priv(eng);

	ge2d_write(ge2d, GE2D_CMD_CTRL, ge2d->img.kick);
}

/* Any context: the canvas driver's free takes a spinlock_irqsave */
static void ge2d_be_release_job(struct twod_engine *eng, struct twod_job *tj)
{
	struct meson_ge2d *ge2d = twod_engine_priv(eng);
	struct ge2d_hwjob *job = twod_job_priv(tj);

	if ((tj->in_kernel || tj->from_drm) && !ge2d->has_baddr)
		ge2d_be_release_canvases(ge2d, &job->cv);
}

static int ge2d_be_reset(struct twod_engine *eng)
{
	return ge2d_timeout_reset(twod_engine_priv(eng));
}

static const struct twod_caps ge2d_caps = {
	.dispatch_class = TWOD_DISPATCH_ATOMIC_SLOT,
	.mem_class = TWOD_MEM_CONTIG,
	.min_width = 16,
	.min_height = 16,
	.max_width = MAX_WIDTH,
	.max_height = MAX_HEIGHT,
	.quantum_us = 500,
	.max_rects = 1,
};

#define GE2D_BACKEND_OPS					\
	.caps = &ge2d_caps,					\
	.job_priv_size = sizeof(struct ge2d_hwjob),		\
	.validate = ge2d_be_validate,				\
	.split = ge2d_be_split,					\
	.precommit = ge2d_be_precommit,				\
	.commit = ge2d_be_commit,				\
	.kick = ge2d_be_kick,					\
	.release_job = ge2d_be_release_job,			\
	.reset = ge2d_be_reset

/*
 * GXL and G12A/G12B put GE2D in the VPU domain, which the display keeps
 * on, and AXG gives it none: a runtime suspend there leaves the engine
 * running, so the core keeps a dead engine's leaked memory until a reboot.
 * A9 has a domain for GE2D, but nobody has seen it stop a running engine yet.
 */
static const struct twod_backend_ops ge2d_backend = {
	GE2D_BACKEND_OPS,
};

/*
 * SM1's GE2D domain is the engine's own: it powers the engine off, and
 * its power-on leaves it in reset (the domain names no resets; runtime
 * resume pulses the line).
 */
static const struct twod_backend_ops ge2d_backend_own_domain = {
	GE2D_BACKEND_OPS,
	.domain_off_stops = true,
};
