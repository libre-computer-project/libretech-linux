// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * meson-ge2d V4L2 m2m unit: formats, controls, vb2 and m2m ops; its own
 * module, an auxiliary driver bound to the GE2D engine's twod client device
 */
#include <linux/auxiliary_bus.h>
#include <linux/fcntl.h>
#include "ge2d-priv.h"
#include "ge2d-src2.h"		/* the SRC2 read window, as arithmetic and as a gate */

#define FMT(_fourcc, _alpha, _depth, _map)		\
{							\
	.fourcc = _fourcc,				\
	.alpha = (_alpha),				\
	.depth = (_depth),				\
	.hw_fmt = GE2D_FORMAT_ ## _depth ## BIT,	\
	.hw_map = GE2D_COLOR_MAP_ ## _map,		\
	.num_planes = 1,				\
}

#define FMTYUV(_fourcc, _alpha, _depth, _map)		\
{							\
	.fourcc = _fourcc,				\
	.alpha = (_alpha),				\
	.yuv = true,					\
	.depth = (_depth),				\
	.hw_fmt = GE2D_FORMAT_ ## _depth ## BIT,	\
	.hw_map = GE2D_COLOR_MAP_ ## _map,		\
	.num_planes = 1,				\
}

/* Semi-planar NV12/NV21 (4:2:0): UV height = Y height / 2 */
#define FMTNV(_fourcc, _map)				\
{							\
	.fourcc = _fourcc,				\
	.yuv = true,					\
	.nv = true,					\
	.depth = 8,					\
	.hw_fmt = GE2D_FORMAT_24BIT,			\
	.hw_map = GE2D_COLOR_MAP_ ## _map,		\
	.uv_vdiv = 2,					\
	.num_planes = 1,				\
}

/* Semi-planar NV16/NV61 (4:2:2): UV height = Y height */
#define FMTNV422(_fourcc, _map)				\
{							\
	.fourcc = _fourcc,				\
	.yuv = true,					\
	.nv = true,					\
	.depth = 8,					\
	.hw_fmt = GE2D_FORMAT_24BIT,			\
	.hw_map = GE2D_COLOR_MAP_ ## _map,		\
	.uv_vdiv = 1,					\
	.num_planes = 1,				\
}

/*
 * 3-plane planar YUV: Y + Cb + Cr in separate planes.
 * _vdiv: vertical subsampling of chroma (2 = 4:2:0, 1 = 4:2:2)
 * _hdiv: horizontal subsampling of chroma (2 = half width)
 * hw_fmt: GE2D_FORMAT_8BIT -- each canvas is 8-bit per component
 */
#define FMTPLANAR(_fourcc, _vdiv, _hdiv)		\
{							\
	.fourcc = _fourcc,				\
	.yuv = true,					\
	.planar = true,					\
	.depth = 8,					\
	.hw_fmt = GE2D_FORMAT_8BIT,			\
	.hw_map = 0,					\
	.uv_vdiv = _vdiv,				\
	.uv_hdiv = _hdiv,				\
	.num_planes = 1,				\
}

static const struct ge2d_fmt formats[] = {
	/*
	 * 32-bit RGB formats.
	 *
	 * V4L2 32-bit RGB fourccs are defined by their MEMORY byte order,
	 * byte 0 first (pixfmt-rgb.rst, "8 Bits Per Component"); they are
	 * NOT the DRM names.  E.g. ARGB32 'BA24' = {A,R,G,B} and
	 * ABGR32 'AR24' = {B,G,R,A} (the DRM ARGB8888 layout).
	 *
	 * GE2D color map names give the 32-bit word MSB to LSB, read
	 * little-endian: ARGB8888 = 0xAARRGGBB = memory {B,G,R,A}.  So:
	 *   ARGB8888 (1) = {B,G,R,A}: ABGR32, XBGR32, BGR32
	 *   RGBA8888 (0) = {A,B,G,R}: BGRA32, BGRX32
	 *   ABGR8888 (2) = {R,G,B,A}: RGBA32, RGBX32
	 *   BGRA8888 (3) = {A,R,G,B}: ARGB32, XRGB32, RGB32
	 * The alpha lane the hardware writes for a no-alpha format is that
	 * map's A byte, i.e. the X byte of the fourcc.
	 *
	 * Until 2026-10 this table read the spec's byte columns backwards
	 * and every entry was byte-mirrored (N5): XBGR32 copies forced
	 * byte 0 (blue) to 0xFF, and every conversion between a 32-bit
	 * RGB format and any other format swapped channels.
	 * The deprecated RGB32 'RGB4' is {A,R,G,B} and BGR32 'BGR4' is
	 * {B,G,R,A} (pixfmt-rgb.rst, deprecated table).
	 */
	FMT(V4L2_PIX_FMT_XRGB32, false, 32, BGRA8888),
	FMT(V4L2_PIX_FMT_RGB32, true, 32, BGRA8888),
	FMT(V4L2_PIX_FMT_ARGB32, true, 32, BGRA8888),
	FMT(V4L2_PIX_FMT_RGBX32, false, 32, ABGR8888),
	FMT(V4L2_PIX_FMT_RGBA32, true, 32, ABGR8888),
	FMT(V4L2_PIX_FMT_BGRX32, false, 32, RGBA8888),
	FMT(V4L2_PIX_FMT_BGRA32, true, 32, RGBA8888),
	FMT(V4L2_PIX_FMT_BGR32, true, 32, ARGB8888),
	FMT(V4L2_PIX_FMT_ABGR32, true, 32, ARGB8888),
	FMT(V4L2_PIX_FMT_XBGR32, false, 32, ARGB8888),

	FMT(V4L2_PIX_FMT_RGB24, false, 24, BGR888),
	FMT(V4L2_PIX_FMT_BGR24, false, 24, RGB888),

	FMT(V4L2_PIX_FMT_XRGB555X, false, 16, ARGB1555),
	FMT(V4L2_PIX_FMT_ARGB555X, true, 16, ARGB1555),
	FMT(V4L2_PIX_FMT_RGB565, false, 16, RGB565),
	FMT(V4L2_PIX_FMT_RGBX444, false, 16, RGBA4444),
	FMT(V4L2_PIX_FMT_RGBA444, true, 16, RGBA4444),
	FMT(V4L2_PIX_FMT_XRGB444, false, 16, ARGB4444),
	FMT(V4L2_PIX_FMT_ARGB444, true, 16, ARGB4444),

	/*
	 * 16-bit packed YUV422, hw color_map 0: memory {Cb,Y0,Cr,Y1} = UYVY.
	 * Measured on SM1 with every port little-endian
	 * (tests/ge2d/ge2d-yuv422-probe.c): luma from the odd bytes, Cb from
	 * byte 0, Cr from byte 2.  GI-023 (2026-06-07) labelled it VYUY, but
	 * measured it while YUV ports were big-endian, which reversed every
	 * 64-bit word.  The hardware has no other 16-bit YUV422 order.
	 */
	FMTYUV(V4L2_PIX_FMT_UYVY, false, 16, YUV422),

	/*
	 * 16-bit packed YUV565 (V4L2_PIX_FMT_YUV565, hw color_map 5 + yuv flag)
	 * REMOVED 2026-06-07 (GI-026): the source datapath is colour-broken on
	 * this HW -- every input (incl. white, a non-zero 0xEC10 packed word)
	 * decodes to BLACK (0,0,0) regardless of byte order (LE and BE both
	 * tested via ge2d-color-characterize.sh). Do not advertise a corrupting
	 * format (the GI-023 footgun); re-add only behind a confirmed datapath.
	 */

	/*
	 * 24-bit packed YUV444 YUV24 'YUV3' = memory {Y,Cb,Cr}.  The YUV
	 * maps share codes with the RGB maps channel for channel (R=Y,
	 * G=Cb, B=Cr), so it takes VUY888 (5), the map RGB24 {R,G,B}
	 * uses.  GI-024 (2026-06-07) dropped it as colour-broken, but it
	 * was mapped YUV444 (0) and measured under the big-endian port
	 * setting, which scrambles 3-byte pixels across 64-bit words.
	 */
	FMTYUV(V4L2_PIX_FMT_YUV24, false, 24, VUY888),

	/*
	 * 32-bit packed YUV, memory order per pixfmt-packed-yuv.rst, maps
	 * by the same rule as the 32-bit RGB block above:
	 *   AYUV8888 (1) = {Cr,Cb,Y,A}: VUYA32, VUYX32
	 *   AVUY8888 (2) = {Y,Cb,Cr,A}: YUVA32, YUVX32
	 *   VUYA8888 (3) = {A,Y,Cb,Cr}: AYUV32, XYUV32, YUV32
	 * These were byte-mirrored with the RGB block (N5); the test
	 * packer had been calibrated to the mirror.
	 */
	FMTYUV(V4L2_PIX_FMT_YUV32, false, 32, VUYA8888),
	FMTYUV(V4L2_PIX_FMT_YUVA32, true, 32, AVUY8888),
	FMTYUV(V4L2_PIX_FMT_YUVX32, false, 32, AVUY8888),
	FMTYUV(V4L2_PIX_FMT_AYUV32, true, 32, VUYA8888),
	FMTYUV(V4L2_PIX_FMT_VUYA32, true, 32, AYUV8888),
	FMTYUV(V4L2_PIX_FMT_VUYX32, false, 32, AYUV8888),
	FMTYUV(V4L2_PIX_FMT_XYUV32, false, 32, VUYA8888),

	/* NV12/NV21 semi-planar YUV420 -- multi-canvas addressing */
	FMTNV(V4L2_PIX_FMT_NV12, NV12),
	FMTNV(V4L2_PIX_FMT_NV21, NV21),

	/* Multi-planar NV12M/NV21M -- separate Y and UV DMA buffers */
	{ .fourcc = V4L2_PIX_FMT_NV12M, .yuv = true, .nv = true, .depth = 8,
	  .hw_fmt = GE2D_FORMAT_24BIT, .hw_map = GE2D_COLOR_MAP_NV12,
	  .uv_vdiv = 2, .num_planes = 2 },
	{ .fourcc = V4L2_PIX_FMT_NV21M, .yuv = true, .nv = true, .depth = 8,
	  .hw_fmt = GE2D_FORMAT_24BIT, .hw_map = GE2D_COLOR_MAP_NV21,
	  .uv_vdiv = 2, .num_planes = 2 },

	/* NV16/NV61 semi-planar YUV422 -- multi-canvas, full-height UV */
	FMTNV422(V4L2_PIX_FMT_NV16, NV12),
	FMTNV422(V4L2_PIX_FMT_NV61, NV21),

	/* 3-plane planar YUV420 (I420 / YV12) */
	FMTPLANAR(V4L2_PIX_FMT_YUV420, 2, 2),
	FMTPLANAR(V4L2_PIX_FMT_YVU420, 2, 2),

	/* 3-plane planar YUV422 */
	FMTPLANAR(V4L2_PIX_FMT_YUV422P, 1, 2),

	/*
	 * 8-bit indexed palette (F-10).
	 *
	 * SRC1 reads one byte per pixel.  When this format is the OUTPUT
	 * fourcc and a palette has been uploaded via VIDIOC_MESON_GE2D_SET_CLUT8,
	 * the hardware sets GE2D_GEN_CTRL0 bit 3 (SRC1_LUT_EN) and looks each
	 * SRC1 byte up in the 256-entry ARGB8888 LUT before feeding it into
	 * the rest of the SRC1 path (CSC, scaler, ALU).  Only valid on the
	 * OUTPUT queue -- the hardware has no LUT on the DST path.
	 */
	{ .fourcc = V4L2_PIX_FMT_PAL8, .depth = 8, .hw_fmt = GE2D_FORMAT_8BIT,
	  .hw_map = 0, .num_planes = 1 },

	/*
	 * 10-bit / 12-bit deep color formats (G12A+ only).
	 * Placeholder entries: fourcc + hw_fmt/hw_map are correct, but
	 * ge2d_hw_start() does not yet set GEN_CTRL2 deep_color bit.
	 * These formats will be rejected at S_FMT until the deep_color
	 * path is wired and gated by has_deep_color in match_data.
	 *
	 * 10-bit YUV444: 30-bit packed, format=24BIT, map=YUV444.
	 * 10-bit YUV422: 20-bit packed, format=16BIT, map=YUV422.
	 * 12-bit YUV422: 24-bit packed, format=16BIT, map=12BIT_YUV422.
	 * 10-bit RGB:    30-bit packed, format=24BIT, map=RGB888.
	 */
	{ .fourcc = V4L2_PIX_FMT_MESON_Y10P444, .yuv = true, .le = true, .num_planes = 1,
	  .deep_color = true, .depth = 32, .hw_fmt = GE2D_FORMAT_24BIT,
	  .hw_map = GE2D_COLOR_MAP_10BIT_YUV444 },
	{ .fourcc = V4L2_PIX_FMT_MESON_Y10P422, .yuv = true, .le = true, .num_planes = 1,
	  .deep_color = true, .depth = 20, .hw_fmt = GE2D_FORMAT_16BIT,
	  .hw_map = GE2D_COLOR_MAP_10BIT_YUV422 },
	{ .fourcc = V4L2_PIX_FMT_MESON_Y12P422, .yuv = true, .le = true, .num_planes = 1,
	  .deep_color = true, .depth = 24, .hw_fmt = GE2D_FORMAT_16BIT,
	  .hw_map = GE2D_COLOR_MAP_12BIT_YUV422 },
	{ .fourcc = V4L2_PIX_FMT_MESON_R10P, .le = true, .num_planes = 1,
	  .deep_color = true, .depth = 32, .hw_fmt = GE2D_FORMAT_24BIT,
	  .hw_map = GE2D_COLOR_MAP_RGB888 },

	/* Little-endian ARGB/XRGB 1555 (native byte order) */
	FMT(V4L2_PIX_FMT_XRGB555, false, 16, ARGB1555),
	FMT(V4L2_PIX_FMT_ARGB555, true, 16, ARGB1555),
};

#define NUM_FORMATS ARRAY_SIZE(formats)

static const struct ge2d_fmt *find_fmt(struct v4l2_format *f)
{
	unsigned int i;

	for (i = 0; i < NUM_FORMATS; i++) {
		if (formats[i].fourcc == f->fmt.pix_mp.pixelformat)
			return &formats[i];
	}

	/*
	 * Unknown fourcc -- return NULL so vidioc_try_fmt_{cap,out} can
	 * surface -EINVAL.  The V4L2 spec allows TRY_FMT/S_FMT to rewrite
	 * an unsupported request to a working alternative, but the prior
	 * fallback (`return &formats[0]` = `V4L2_PIX_FMT_XRGB32`) combined
	 * with `def_frame.pix_mp.width/height = 128` silently masked every
	 * userspace bug as "stuck 128x128 BX24" (KI-054).  Strict rejection
	 * here lets v4l2-compliance / userspace diagnose the request.
	 */
	return NULL;
}

static const struct ge2d_fmt *find_fmt_by_fourcc(u32 pixelformat)
{
	unsigned int i;

	for (i = 0; i < NUM_FORMATS; i++) {
		if (formats[i].fourcc == pixelformat)
			return &formats[i];
	}
	return NULL;
}

static struct ge2d_frame *get_frame(struct ge2d_ctx *ctx,
				    enum v4l2_buf_type type)
{
	switch (type) {
	/*
	 * The V4L2 core (v4l2-ioctl.c v4l_g/s_selection) maps an _MPLANE
	 * buffer type to its non-MPLANE counterpart before dispatching to the
	 * driver, so accept both forms here. (S_FMT/REQBUFS still arrive as
	 * _MPLANE on this mplane-only node; selection ioctls do not.)
	 */
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
	case V4L2_BUF_TYPE_VIDEO_OUTPUT:
		return &ctx->p.in;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
	case V4L2_BUF_TYPE_VIDEO_CAPTURE:
		return &ctx->p.out;
	default:
		/* This should never happen, warn and return OUTPUT frame */
		dev_warn(ctx->ge2d->dev, "%s: invalid buffer type\n", __func__);
		return &ctx->p.in;
	}
}

/*
 * GI-018: round-trippable colorimetry on the OUTPUT/CAPTURE queues.
 *
 * GE2D only runs a CSC matrix on YUV<->RGB conversions; a YUV->YUV blit
 * (the dmabuf rotate/scale path a HW encoder sits behind) takes the
 * MATRIX_COEF22_CTRL=0 / no-CSC branch in the blit setup, so the pixel
 * values -- and therefore the colorimetry (colorspace / ycbcr_enc /
 * xfer_func / quantization) -- pass through unchanged.  The CAPTURE
 * (DST) queue MUST be allowed to advertise the SAME colorimetry the
 * caller set on the OUTPUT (SRC) side, so an identity bt709->bt709
 * pairing round-trips and gst links the encoder with no CPU
 * videoconvert.
 *
 * The previous code unconditionally OVERWROTE all four fields (and never
 * set xfer_func, leaving it 0/DEFAULT) which forced a fixed
 * 2:3:<default>:1 result and rejected the caller's request.  We instead
 * HONOR each caller-supplied field, supplying a sane default only when
 * the caller left a field unset (DEFAULT == 0).  No CSC matrix is keyed
 * off these fields for YUV->YUV, so honoring them cannot mis-program the
 * hardware; ge2d_is_bt709() (used only for the YUV<->RGB matrix select)
 * still reads colorspace/ycbcr_enc independently.
 */
static void ge2d_fixup_colorimetry(struct v4l2_pix_format_mplane *pix,
				   bool yuv)
{
	if (!yuv) {
		/*
		 * RGB: default to full-range sRGB but honor explicitly-set
		 * colorimetry so every field round-trips (V4L2 colorimetry
		 * conformance -- the OUTPUT colorimetry is caller metadata).
		 * ycbcr_enc/xfer_func DEFAULT are valid round-trip values --
		 * leave them untouched.
		 */
		if (pix->colorspace == V4L2_COLORSPACE_DEFAULT)
			pix->colorspace = V4L2_COLORSPACE_SRGB;
		if (pix->quantization == V4L2_QUANTIZATION_DEFAULT)
			pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
		return;
	}

	/*
	 * YUV: honor what the caller asked for, defaulting per-field only
	 * when unset.  Keep colorspace and ycbcr_enc INDEPENDENT so a
	 * (SMPTE170M colorspace + ENC_709) request -- the combination gst
	 * builds from a bt709 decoder -- round-trips instead of being
	 * coerced to REC709.
	 */
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT)
		pix->colorspace = V4L2_COLORSPACE_SMPTE170M;

	if (pix->ycbcr_enc == V4L2_YCBCR_ENC_DEFAULT) {
		pix->ycbcr_enc = (pix->colorspace == V4L2_COLORSPACE_REC709) ?
				 V4L2_YCBCR_ENC_709 : V4L2_YCBCR_ENC_601;
	}

	/* xfer_func DEFAULT (0) is a valid round-trip value -- leave it. */

	if (pix->quantization == V4L2_QUANTIZATION_DEFAULT)
		pix->quantization = pix->colorspace == V4L2_COLORSPACE_JPEG ?
				    V4L2_QUANTIZATION_FULL_RANGE :
				    V4L2_QUANTIZATION_LIM_RANGE;
}

/* SRC2 compositing helpers (F-04) */

/*
 * The gate's field widths are written out in ge2d-src2.h so the host test can
 * read them; these three lines are what keeps them honest against the provider
 * and the register definitions, which are the hardware's answer and not ours.
 */
static_assert(GE2D_SRC2_MAX_STRIDE == MESON_CANVAS_MAX_STRIDE);
static_assert(GE2D_SRC2_MAX_LINE == MESON_CANVAS_MAX_HEIGHT);

/*
 * The last reference to an import went: unmap, detach, and hand the dma-buf
 * back. All three may sleep, which is why this is reached only through the
 * surface's unpin -- the core's surface-free work, in process context
 * (__twod_surface_create()) -- and never from a job's end or an interrupt.
 *
 * Each field is tested because a map that failed partway is released here too,
 * with whatever it had managed to take.
 */
static void ge2d_src2_map_release(struct kref *ref)
{
	struct ge2d_src2_map *map = container_of(ref, struct ge2d_src2_map, ref);

	if (!map->dmabuf)
		return;
	if (map->sgt)
		dma_buf_unmap_attachment_unlocked(map->attach, map->sgt,
						  DMA_TO_DEVICE);
	if (map->attach)
		dma_buf_detach(map->dmabuf, map->attach);
	dma_buf_put(map->dmabuf);
}

static void ge2d_src2_map_put(struct ge2d_src2_map *map)
{
	if (map)
		kref_put(&map->ref, ge2d_src2_map_release);
}

/* The surface's pin: putting it is putting the mapping it was built from. */
static void ge2d_src2_map_unpin(void *pin)
{
	ge2d_src2_map_put(pin);
}

static void ge2d_src2_cleanup(struct ge2d_ctx *ctx)
{
	/*
	 * Both puts are the context's own. A job already on the engine holds
	 * the surface, the surface holds this mapping, and so the unmap waits
	 * for the engine to be done with the addresses it was programmed with
	 * -- whoever asked for the teardown, the ioctl, a streamoff, or a
	 * closing file. Before this, the teardown was unconditional: the
	 * comment here used to say "a job in flight keeps its own reference to
	 * the surface, not to the mapping", which was the hole rather than the
	 * defence. twod_job_dma() had already handed the block the address out
	 * of that mapping, the dma-buf reference the surface took keeps the
	 * memory allocated, and the mapping is what says those addresses mean
	 * this memory today: an exporter that moves, or a swiotlb slot going
	 * back to the pool, puts someone else's bytes under the same numbers.
	 */
	twod_surface_put(ctx->src2_surf);
	ctx->src2_surf = NULL;
	ge2d_src2_map_put(ctx->src2_map);
	ctx->src2_map = NULL;
	ctx->src2_bound_fd = -1;
	/* with the mapping gone there is no window any geometry can be inside */
	ctx->p.blend_mode = false;
	ge2d_params_changed(ctx);
}

/*
 * Is the context's current SRC2 binding named by a job that has not ended --
 * queued on the engine or running on it? That is the window in which the
 * binding must not move, and it is the reason SET_SRC2 refuses with -EBUSY
 * there.
 *
 * This is the racing-rebind ruling of the twod security model, not a hang fix.
 * What is measured on the S905D3 in canvas mode is that the ioctl is accepted at
 * all while a job still names the binding: the second SET_SRC2 returns 0, the
 * import goes, and the block the engine was programmed with holds the address of
 * a mapping that has just been dropped. Whether that job then faults, reads stale
 * pages or completes is engine timing this driver does not control, and on the
 * board it completed and blitted the buffer that was bound at queue time. The
 * earlier reading of a job that never comes back came from the test's own
 * poll(POLLPRI) wait timing out, not from the engine, and is
 * corrected here.
 *
 * So the caller is told to wait instead of being left to learn the difference
 * between "the blit is fine" and "the blit read something else" by inspecting its
 * own destination. The refcounting in ge2d_src2_cleanup() is what keeps the memory
 * and the mapping alive under a job whatever happens, so a rebind inside the
 * window was never a use-after-free either.
 *
 * Only a job that took the surface counts. A blit submitted with no binding is
 * reading nothing through it, and a caller that binds for its next job while
 * such a one runs is disturbing nothing -- which is what keeps the arm that
 * binds and streams today working.
 */
static bool ge2d_src2_busy(const struct ge2d_ctx *ctx)
{
	return ctx->src2_surf && atomic_read(&ctx->src2_jobs) != 0;
}

static int ge2d_set_src2(struct ge2d_ctx *ctx, void *arg)
{
	struct meson_ge2d_src2_info *info = arg;
	const struct ge2d_fmt *fmt;
	bool bound = false;
	u64 want, limit;

	if (info->reserved[0] || info->reserved[1])
		return -EINVAL;

	/*
	 * SRC2 pixel repeat (CMD_CTRL [13:10]) exists only on C2/SC2/T7 and
	 * later (BSP device data src2_repeat). Of the SoCs this driver binds
	 * only A9 has it, where it is untested, so a non-zero request is
	 * refused rather than written.
	 */
	if (info->repeat_x || info->repeat_y)
		return -EINVAL;

	/*
	 * Every path below can move what the running job is reading through: the
	 * bind drops the old import and takes a new one, fd == -1 drops it and
	 * leaves no binding at all, fd == -2 and the same-buffer shortcut rewrite
	 * the geometry the block was told to fetch. Refusing at the entry, rather
	 * than on the bind alone, is the one rule that covers all four -- a
	 * caller that wants a different source waits for the job, which is what
	 * its own DQBUF already tells it.
	 */
	if (ge2d_src2_busy(ctx)) {
		dev_info_ratelimited(ctx->ge2d->dev,
				 "SRC2 ioctl (fd %d) refused: a blit submitted with the current binding has not ended -- EBUSY\n",
				 info->fd);
		return -EBUSY;
	}

	/* fd == -1: disable SRC2, release buffer */
	if (info->fd == -1) {
		ge2d_src2_cleanup(ctx);
		ctx->p.blend_mode = false;
		return 0;
	}

	/* FLAG_FILL_COLOR: no buffer needed, skip DMABUF handling */
	if (info->flags & MESON_GE2D_SRC2_FLAG_FILL_COLOR)
		goto update_params;

	/* fd == -2: keep current buffer, update parameters only */
	if (info->fd == -2) {
		if (!ctx->p.blend_mode)
			return -EINVAL;
		goto update_params;
	}

	/* fd >= 0: bind a buffer. The identity is the dma-buf and the format, not the
	 * fd number -- a caller that closed the buffer it bound and took the same
	 * number again for another one (deliberately with dup2, by luck with a fresh
	 * allocation) would otherwise leave the block pointing at memory the caller
	 * gave up, and a caller that changes the format on the same buffer would go
	 * on being charged for the old depth. The number is kept only for the readback. */
	if (info->fd >= 0) {
		struct dma_buf *db;
		struct ge2d_src2_map *map;
		bool same;

		fmt = find_fmt_by_fourcc(info->pixelformat);
		if (!fmt || fmt->nv || fmt->planar)
			return -EINVAL;

		db = dma_buf_get(info->fd);
		if (IS_ERR(db))
			return PTR_ERR(db);
		same = (ctx->src2_map && db == ctx->src2_map->dmabuf &&
			fmt == ctx->p.src2_fmt);
		dma_buf_put(db);
		if (same)
			goto update_params;	/* the same bytes in, the same way out */

		ge2d_src2_cleanup(ctx);

		map = kzalloc(sizeof(*map), GFP_KERNEL);
		if (!map)
			return -ENOMEM;
		kref_init(&map->ref);
		ctx->src2_map = map;	/* the context's own reference */

		map->dmabuf = dma_buf_get(info->fd);
		if (IS_ERR(map->dmabuf)) {
			int ret = PTR_ERR(map->dmabuf);

			map->dmabuf = NULL;
			ge2d_src2_cleanup(ctx);
			return ret;
		}
		map->attach = dma_buf_attach(map->dmabuf, ctx->ge2d->dev);
		if (IS_ERR(map->attach)) {
			int ret = PTR_ERR(map->attach);

			map->attach = NULL;
			ge2d_src2_map_put(map);
			ctx->src2_map = NULL;
			return ret;
		}
		/*
		 * The _unlocked pair. dma_buf_map_attachment() asserts the
		 * caller holds the exporter's reservation lock (dma-buf.c:1113,
		 * and the unmap at :1222), because the mapping is the exporter's
		 * state; this thread does not hold it and must not take it here,
		 * since it is the lock an importer takes only under the
		 * exporter's rules. The _unlocked variants take it themselves,
		 * which both answers the assert -- every SRC2 bind on a
		 * CONFIG_PROVE_LOCKING kernel was raising that WARNING, and any
		 * opener could raise it on demand -- and serialises the bind
		 * against an exporter that maps and moves under the same lock.
		 */
		map->sgt = dma_buf_map_attachment_unlocked(map->attach,
							   DMA_TO_DEVICE);
		if (IS_ERR(map->sgt)) {
			int ret = PTR_ERR(map->sgt);

			map->sgt = NULL;
			ge2d_src2_map_put(map);
			ctx->src2_map = NULL;
			return ret;
		}
		/*
		 * One segment, or none of it. The canvas is configured with a single
		 * address -- sg_dma_address() of the mapping's first entry, in
		 * ge2d-hw.c's meson_canvas_config() call -- and GE2D has no IOMMU to
		 * make the rest of a scatter list reachable, so a buffer the block
		 * sees as N segments has no second address to be given: it would read
		 * the physical memory that happens to follow the first segment, for
		 * however long the geometry below asks for. Refusing is the only
		 * honest answer a driver without an MMU can give, and the count is
		 * printed because a caller that believes its buffer is contiguous
		 * needs to hear what the mapping said, not only that it was wrong.
		 */
		if (map->sgt->nents != 1) {
			dev_info(ctx->ge2d->dev,
				 "SRC2 fd %d mapped as %u DMA segments -- only one address can be bound\n",
				 info->fd, map->sgt->nents);
			ge2d_src2_cleanup(ctx);
			return -EINVAL;
		}

		/*
		 * The extent the block can be pointed at, from what the import and the
		 * mapping report -- and both counts and both lengths recorded, because
		 * "your buffer is not one DMA segment" and "this mapping says nothing
		 * about its length" are different answers, and the next reader of this
		 * line has to be able to tell them apart. The axis checked is nents (the
		 * count AFTER mapping): the block is handed sg_dma_address() of the first
		 * entry, so what matters is how many DMA runs the mapping produced. The
		 * CPU-page count orig_nents is printed beside it and is not the rule --
		 * an IOMMU would merge many pages into one run, and one run is exactly
		 * what this block can be given. See ge2d_src2_extent(): dma_length and
		 * length are different fields, and a self-built single-entry table leaves
		 * dma_length at 0, which is not an empty buffer.
		 */
		{
			struct scatterlist *sgl = map->sgt->sgl;
			unsigned int why = 0;

			if (!sgl) {
				dev_info(ctx->ge2d->dev,
					 "SRC2 fd %d: mapping has no first entry -- refused\n",
					 info->fd);
				ge2d_src2_cleanup(ctx);
				return -EINVAL;
			}

			if (!ge2d_src2_extent(map->sgt->nents, sg_dma_len(sgl),
						sgl->length,
						(u64)map->dmabuf->size,
						&limit, &why)) {
				dev_info(ctx->ge2d->dev,
					 "SRC2 fd %d: %u DMA segment(s) of %u page entry(ies), dma_len %u, length %u, size %llu -- no extent to bound a window by (rule %u)\n",
					 info->fd, map->sgt->nents,
					 map->sgt->orig_nents, sg_dma_len(sgl),
					 sgl->length, (u64)map->dmabuf->size, why);
				ge2d_src2_cleanup(ctx);
				return -EINVAL;
			}
			dev_info(ctx->ge2d->dev,
				 "SRC2 fd %d bound: %u DMA segment(s) of %u page entry(ies), dma_len %u, length %u, size %llu -- window bounded at %llu\n",
				 info->fd, map->sgt->nents,
				 map->sgt->orig_nents, sg_dma_len(sgl),
				 sgl->length, (u64)map->dmabuf->size, limit);
		}
		map->extent = limit;

		/*
		 * The surface pins this binding for as long as anything can name
		 * its address: it carries a reference to the map, and the core
		 * puts that when the surface is finally freed -- once every job
		 * that used it has ended. The extent it is given is the one the
		 * mapping reported, not the exporter's size, so a caller that
		 * tries to read past what was mapped is refused the bind rather
		 * than given the next page over.
		 */
		kref_get(&map->ref);		/* the reference twod_surface_create() takes */
		ctx->src2_surf = twod_surface_create(ctx->ge2d->eng,
						     sg_dma_address(map->sgt->sgl),
						     limit,
						     ge2d_src2_map_unpin, map,
						     GFP_KERNEL);
		if (!ctx->src2_surf) {
			kref_put(&map->ref, ge2d_src2_map_release);
			ge2d_src2_cleanup(ctx);
			return -ENOMEM;
		}
		ctx->src2_bound_fd = info->fd;
		ctx->p.src2_fmt = fmt;
		bound = true;
	}

update_params:
	/*
	 * The gate, sitting on the one path every layout goes through rather than
	 * on the bind alone -- and checking, and storing, the layout the caller
	 * actually passed. Every way of reaching here can move the read window: the
	 * bind brings its own geometry; fd == -2 keeps the buffer; the same-fd
	 * shortcut keeps the buffer and is the path a caller uses to move the read
	 * start -- so a check at the bind only would let the offsets, which add
	 * (x_offset + width) * depth / 8 bytes to every one of (y_offset + height)
	 * lines, be reviewed against a geometry that is not the one the block would
	 * fetch. A fill-color source reads no memory at all (ge2d-hw.c leaves
	 * GE2D_SRC2_BADDR_CTRL alone in that mode), so it is gated on its
	 * arithmetic -- no negative start, no overflow -- and not against a buffer
	 * it never had.
	 */
	if (info->flags & MESON_GE2D_SRC2_FLAG_FILL_COLOR) {
		unsigned int why = 0;

		/*
		 * A fill source is gated on its arithmetic and not on a buffer it
		 * never had -- but the start is still written into the same 13-bit
		 * GE2D_START fields, so it is bounded the same way.
		 */
		if (!ge2d_src2_offsets_fit(info->x_offset, info->y_offset, &why)) {
			dev_info(ctx->ge2d->dev,
				 "SRC2 fill: start (%d,%d) outside the window fields (rule %u) -- refused\n",
				 info->x_offset, info->y_offset, why);
			return -EINVAL;
		}
	} else {
		const struct ge2d_fmt *f = bound ? fmt : ctx->p.src2_fmt;
		u32 w = info->width, h = info->height, bpl = info->bytesperline;
		unsigned int why = 0;

		if (!bound && (!ctx->p.blend_mode || !f || !ctx->src2_map ||
			    !ctx->src2_map->extent))
			return -EINVAL;	/* no buffer imported: there is nothing to read */
		/*
		 * First whether the block can be told about the layout at all, then
		 * whether the bytes it would fetch are its own. The two are not in
		 * any order of size -- a 65536-byte stride across one line of a
		 * large import passes the window and fails the field -- and the
		 * field failure is the one that would otherwise be answered by
		 * meson_canvas_config() at commit time, after the ioctl returned 0,
		 * with the block left reading through the entry's previous owner.
		 */
		if (!ge2d_src2_fields_ok(w, h, bpl, info->x_offset, info->y_offset,
					 &why)) {
			dev_info(ctx->ge2d->dev,
				 "SRC2 %ux%u stride %u at (%d,%d): %s is past the field it is written into -- refused\n",
				 w, h, bpl, info->x_offset, info->y_offset,
				 why <= 3 ? "start" : why == 4 ? "stride" :
				 why == 5 ? "height" : "width");
			if (bound)
				ge2d_src2_cleanup(ctx);
			return -EINVAL;
		}
		/* A bind whose layout fails the gate takes its own import down with it:
		 * an import bound on the promise of a layout the caller then did not
		 * satisfy would sit under the geometry the *previous* call left in the
		 * context, which is the same over-read wearing a different hat. An
		 * update that fails leaves the last accepted state standing -- it was
		 * validated against this same buffer, and the caller's earlier request
		 * is still what the context means.
		 */
		if (!ge2d_src2_window_bytes(f->depth, w, h, bpl,
					    info->x_offset, info->y_offset, &want)) {
			dev_info(ctx->ge2d->dev,
				 "SRC2 %ux%u stride %u at (%d,%d) is not a layout the block can fetch (depth %u) -- refused\n",
				 w, h, bpl, info->x_offset, info->y_offset, f->depth);
			if (bound)
				ge2d_src2_cleanup(ctx);
			return -EINVAL;
		}
		if (want > ctx->src2_map->extent) {
			dev_info(ctx->ge2d->dev,
				 "SRC2 %ux%u stride %u at (%d,%d) would read %llu bytes of a %llu-byte buffer -- refused\n",
				 w, h, bpl, info->x_offset, info->y_offset, want,
				 ctx->src2_map->extent);
			if (bound)
				ge2d_src2_cleanup(ctx);
			return -EINVAL;
		}
		ctx->p.src2_width = w;
		ctx->p.src2_height = h;
		ctx->p.src2_bytesperline = bpl;
	}

	ctx->p.src2_x_offset = info->x_offset;
	ctx->p.src2_y_offset = info->y_offset;
	ctx->p.blend_op = info->blend_op;
	ctx->p.src2_gb_alpha = info->src2_gb_alpha;
	ctx->p.const_color = info->const_color;
	ctx->p.def_color = info->def_color;
	ctx->p.src2_color_key = info->color_key;
	ctx->p.src2_color_key_mask = info->color_key_mask;
	ctx->p.src2_repeat_x = min_t(u32, info->repeat_x, 3);
	ctx->p.src2_repeat_y = min_t(u32, info->repeat_y, 3);
	ctx->p.src2_flags = info->flags;
	ctx->p.blend_mode = true;
	return 0;
}

static int ge2d_get_src2(struct ge2d_ctx *ctx, void *arg)
{
	struct meson_ge2d_src2_info *info = arg;

	memset(info, 0, sizeof(*info));
	if (!ctx->p.blend_mode) {
		info->fd = -1;
		return 0;
	}
	info->fd = ctx->src2_bound_fd;
	info->pixelformat = ctx->p.src2_fmt ? ctx->p.src2_fmt->fourcc : 0;
	info->width = ctx->p.src2_width;
	info->height = ctx->p.src2_height;
	info->bytesperline = ctx->p.src2_bytesperline;
	info->x_offset = ctx->p.src2_x_offset;
	info->y_offset = ctx->p.src2_y_offset;
	info->blend_op = ctx->p.blend_op;
	info->src2_gb_alpha = ctx->p.src2_gb_alpha;
	info->const_color = ctx->p.const_color;
	info->def_color = ctx->p.def_color;
	info->color_key = ctx->p.src2_color_key;
	info->color_key_mask = ctx->p.src2_color_key_mask;
	info->repeat_x = ctx->p.src2_repeat_x;
	info->repeat_y = ctx->p.src2_repeat_y;
	info->flags = ctx->p.src2_flags;
	return 0;
}

/*
 * CLUT8 palette upload handler (F-10).
 *
 * Copies the user-supplied ARGB8888 palette into ctx->p.clut8[].  The
 * palette is uploaded to hardware lazily in ge2d_hw_start() when the
 * SRC1 format is V4L2_PIX_FMT_PAL8.
 */
static int ge2d_set_clut8(struct ge2d_ctx *ctx, void *arg)
{
	struct meson_ge2d_clut8_info *info = arg;

	if (info->flags != 0)
		return -EINVAL;
	if (info->reserved[0] != 0 || info->reserved[1] != 0 ||
	    info->reserved[2] != 0)
		return -EINVAL;
	if (info->count == 0 || info->count > 256)
		return -EINVAL;

	memcpy(ctx->p.clut8, info->data, info->count * sizeof(u32));
	/* Zero any unset tail so the hardware sees stable contents. */
	if (info->count < 256)
		memset(&ctx->p.clut8[info->count], 0,
		       (256 - info->count) * sizeof(u32));
	ctx->p.clut8_count = info->count;
	ctx->p.clut8_present = true;
	return 0;
}

static long ge2d_ioctl_default(struct file *file, void *fh,
			       bool valid_prio, unsigned int cmd, void *arg)
{
	/* 6.18: v4l2-ioctl.c dispatches .vidioc_default with fh == NULL */
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);
	long ret;

	switch (cmd) {
	case VIDIOC_MESON_GE2D_SET_SRC2:
		ret = ge2d_set_src2(ctx, arg);
		ge2d_params_changed(ctx);
		return ret;
	case VIDIOC_MESON_GE2D_GET_SRC2:
		return ge2d_get_src2(ctx, arg);
	case VIDIOC_MESON_GE2D_SET_CLUT8:
		ret = ge2d_set_clut8(ctx, arg);
		ge2d_params_changed(ctx);
		return ret;
	default:
		return -ENOTTY;
	}
}

/* Hand the context's current buffers back, done or errored, and let the next job run */
static void ge2d_v4l2_finish(struct ge2d_ctx *ctx, int status)
{
	struct ge2d_v4l2 *ge2d = ctx->ge2d;
	struct vb2_v4l2_buffer *src, *dst;

	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!status && src && dst) {
		src->sequence = ctx->sequence_out++;
		dst->sequence = ctx->sequence_cap++;
		dst->timecode = src->timecode;
		dst->vb2_buf.timestamp = src->vb2_buf.timestamp;
		dst->flags = src->flags;
	}
	/*
	 * Canvas IDs are cached across blits (canvases_allocated) and freed in
	 * ge2d_stop_streaming() on the OUTPUT queue, not here.
	 */
	if (src)
		v4l2_m2m_buf_done(src, status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	if (dst)
		v4l2_m2m_buf_done(dst, status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	v4l2_m2m_job_finish(ge2d->m2m_dev, ctx->fh.m2m_ctx);
}

/*
 * The job ended (the fence callback: atomic context, under the fence lock).
 * Completed by the interrupt, or failed by the core's watchdog after it reset
 * the engine, so DQBUF returns an errored buffer instead of hanging.
 */
static void ge2d_v4l2_job_done(struct twod_job *job, int status)
{
	struct ge2d_ctx *ctx = job->client;
	struct ge2d_hwjob *hw = twod_job_priv(job);

	if (status == -ETIMEDOUT)
		dev_err(ctx->ge2d->dev, "GE2D V4L2 blit timeout -- reset\n");
	/*
	 * Before the buffers go back, not after: ge2d_v4l2_finish() is what
	 * makes the job visible to the client's DQBUF, and the ioctl that follows
	 * the dequeue is exactly the rebind the row's must-accept arm makes. The
	 * job has ended here -- the engine is done fetching -- so the reference
	 * goes now, and a rebind that the client asks for as soon as it has its
	 * answer is answered yes.
	 */
	if (hw->src2_held)
		atomic_dec(&ctx->src2_jobs);
	ge2d_v4l2_finish(ctx, status);
}

static void ge2d_submit_work(struct work_struct *work)
{
	struct ge2d_ctx *ctx = container_of(work, struct ge2d_ctx, submit_work);

	mutex_lock(&ctx->submit_lock);
	while (!list_empty(&ctx->submit_list)) {
		struct ge2d_hwjob *hw = list_first_entry(&ctx->submit_list,
							 struct ge2d_hwjob,
							 submit_node);
		struct twod_job *job = hw->tj;
		bool src2_held = hw->src2_held;
		int ret;

		list_del_init(&hw->submit_node);
		if (ctx->stopping) {
			mutex_unlock(&ctx->submit_lock);
			twod_job_put(job);
			if (src2_held)
				atomic_dec(&ctx->src2_jobs);
			ge2d_v4l2_finish(ctx, -ECANCELED);
			mutex_lock(&ctx->submit_lock);
			continue;
		}
		ctx->submit_in_flight = true;
		mutex_unlock(&ctx->submit_lock);

		ret = twod_job_submit(job);
		twod_job_put(job);

		mutex_lock(&ctx->submit_lock);
		ctx->submit_in_flight = false;
		if (ret) {
			mutex_unlock(&ctx->submit_lock);
			if (src2_held)
				atomic_dec(&ctx->src2_jobs);
			ge2d_v4l2_finish(ctx, ret);
			mutex_lock(&ctx->submit_lock);
		}
	}
	mutex_unlock(&ctx->submit_lock);
}

static void device_run(void *priv)
{
	struct ge2d_ctx *ctx = priv;
	struct ge2d_v4l2 *ge2d = ctx->ge2d;
	struct ge2d_hwjob *hw;
	struct twod_job *job;
	bool src2_held = false;
	int ret;

	ctx->in_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	ctx->out_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	/*
	 * Process context (v4l2-mem2mem runs device_run from a caller or its
	 * job work, never an interrupt): the submit waits out a kernel-API
	 * blit on the engine. The watchdog is 700 ms, more than the kernel
	 * API's 500 ms, so it never pre-empts a slow but live blit.
	 */
	/*
	 * The job's state: the context's last one while its parameters are
	 * unchanged, else a new snapshot. Unchanged means no handler wrote
	 * them since (ge2d_params_changed()).
	 */
	{
		unsigned long gen = smp_load_acquire(&ctx->p_gen);

		if (!ctx->state || gen != ctx->state_gen) {
			struct twod_state *st;

			st = twod_state_create(ge2d->eng, &ctx->p, sizeof(ctx->p), GFP_KERNEL);
			if (IS_ERR(st)) {
				ge2d_v4l2_finish(ctx, PTR_ERR(st));
				return;
			}
			twod_state_put(ctx->state);
			ctx->state = st;
			ctx->state_gen = gen;
		}
	}

	job = twod_job_alloc(ctx->queue, sizeof(*hw), GFP_KERNEL);
	if (!job) {
		ge2d_v4l2_finish(ctx, -ENOMEM);
		return;
	}
	twod_job_set_state(job, ctx->state);
	hw = twod_job_priv(job);
	{
		struct ge2d_buf *src = to_ge2d_buf(ctx->in_buf);
		struct ge2d_buf *dst = to_ge2d_buf(ctx->out_buf);

		twod_job_set_surface(job, GE2D_SURF_SRC1, src->surf[0]);
		if (src->surf[1])
			twod_job_set_surface(job, GE2D_SURF_SRC1_UV, src->surf[1]);
		twod_job_set_surface(job, GE2D_SURF_DST, dst->surf[0]);
		if (dst->surf[1])
			twod_job_set_surface(job, GE2D_SURF_DST_UV, dst->surf[1]);
		if (ctx->src2_surf) {
			twod_job_set_surface(job, GE2D_SURF_SRC2, ctx->src2_surf);
			/*
			 * Taken before the submit, and by the same hand that puts
			 * the surface in the job's slot: the job is nameable from
			 * the moment it is on the queue, and a submit that fails
			 * never called the end, so it is given back below. The priv
			 * comes zeroed from twod_job_alloc(), so the other case --
			 * no binding, no count -- needs no line.
			 */
			hw->src2_held = true;
			src2_held = true;
			atomic_inc(&ctx->src2_jobs);
		}
	}
	hw->ctx = ctx;
	hw->tj = job;
	INIT_LIST_HEAD(&hw->submit_node);
	job->done = ge2d_v4l2_job_done;
	job->client = ctx;
	job->timeout_ms = 700;

	/*
	 * Non-blocking direct submit: if all credits are in use
	 * (-EAGAIN) or earlier frames are already deferred, hand off to the
	 * context's ordered submit work instead of sleeping in device_run().
	 */
	mutex_lock(&ctx->submit_lock);
	if (ctx->stopping) {
		mutex_unlock(&ctx->submit_lock);
		twod_job_put(job);
		if (src2_held)
			atomic_dec(&ctx->src2_jobs);
		ge2d_v4l2_finish(ctx, -ECANCELED);
		return;
	}
	if (!list_empty(&ctx->submit_list) || ctx->submit_in_flight) {
		list_add_tail(&hw->submit_node, &ctx->submit_list);
		schedule_work(&ctx->submit_work);
		mutex_unlock(&ctx->submit_lock);
		return;
	}
	ret = twod_job_submit_nowait(job);
	if (ret == -EAGAIN) {
		list_add_tail(&hw->submit_node, &ctx->submit_list);
		schedule_work(&ctx->submit_work);
		mutex_unlock(&ctx->submit_lock);
		return;
	}
	mutex_unlock(&ctx->submit_lock);
	twod_job_put(job);
	/* refused: nothing reached the engine and done is not called. Read the local,
	 * not hw: this put is the last reference on a job that never reached the
	 * engine, so the priv it carries may be gone by here. */
	if (ret) {
		if (src2_held)
			atomic_dec(&ctx->src2_jobs);
		ge2d_v4l2_finish(ctx, ret);
	}
}

static const struct v4l2_m2m_ops ge2d_m2m_ops = {
	.device_run = device_run,
};

static int ge2d_queue_setup(struct vb2_queue *vq,
			    unsigned int *nbuffers, unsigned int *nplanes,
			    unsigned int sizes[], struct device *alloc_devs[])
{
	struct ge2d_ctx *ctx = vb2_get_drv_priv(vq);
	struct ge2d_frame *f = get_frame(ctx, vq->type);
	unsigned int i;

	if (*nplanes) {
		if (*nplanes != f->fmt->num_planes)
			return -EINVAL;
		for (i = 0; i < *nplanes; i++)
			if (sizes[i] < f->pix_mp.plane_fmt[i].sizeimage)
				return -EINVAL;
		return 0;
	}

	*nplanes = f->fmt->num_planes;
	for (i = 0; i < *nplanes; i++)
		sizes[i] = f->pix_mp.plane_fmt[i].sizeimage;

	return 0;
}

static int ge2d_buf_prepare(struct vb2_buffer *vb)
{
	struct ge2d_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct ge2d_frame *f = get_frame(ctx, vb->vb2_queue->type);
	unsigned int i;

	vbuf->field = V4L2_FIELD_NONE;

	for (i = 0; i < f->fmt->num_planes; i++) {
		size_t need = f->pix_mp.plane_fmt[i].sizeimage;

		/*
		 * An imported buffer is compared by vb2 against the length REQBUFS
		 * was handed, not against what this format says the plane is, and the
		 * queue's geometry can have moved under it since an S_FMT(OUTPUT) or a
		 * ROTATE rewrote the capture format. That is finding K70's other half:
		 * DST, and the second plane of a single-buffer NV12, are programmed from
		 * sizeimage, so a plane shorter than that is written past its end by a
		 * buffer the caller believed was fine. Ask the attachment itself.
		 */
		if (vb->memory == VB2_MEMORY_DMABUF) {
			struct dma_buf *db = vb->planes[i].dbuf;

			if (!db || db->size < need) {
				v4l2_err(&ctx->ge2d->v4l2_dev,
					 "plane %u is %lld bytes, %zu needed for %ux%u %4.4s -- refused\n",
					 i, db ? (long long)db->size : 0LL, need,
					 f->pix_mp.width, f->pix_mp.height,
					 &f->fmt->fourcc);
				return -EINVAL;
			}
		} else if (vb2_plane_size(vb, i) < need) {
			/*
			 * The same question for a buffer vb2 allocated or pinned:
			 * its length was fixed at REQBUFS (or QBUF), from the
			 * format of that moment.
			 */
			v4l2_err(&ctx->ge2d->v4l2_dev,
				 "plane %u is %lu bytes, %zu needed for %ux%u %4.4s -- refused\n",
				 i, vb2_plane_size(vb, i), need,
				 f->pix_mp.width, f->pix_mp.height,
				 &f->fmt->fourcc);
			return -EINVAL;
		}
		vb2_set_plane_payload(vb, i, need);
	}

	return 0;
}

/*
 * A dma-buf reference on a plane's memory, for its surface's pin: one the
 * get_dmabuf memop exports for an MMAP buffer (it holds the vb2 buffer), or
 * the imported dma-buf of a DMABUF one. NULL if the export failed.
 */
static struct dma_buf *ge2d_plane_dmabuf(struct vb2_buffer *vb, unsigned int plane)
{
	if (vb->memory == VB2_MEMORY_DMABUF) {
		get_dma_buf(vb->planes[plane].dbuf);
		return vb->planes[plane].dbuf;
	}
	return vb->vb2_queue->mem_ops->get_dmabuf(vb, vb->planes[plane].mem_priv, O_RDWR);
}

/*
 * A buffer's memory is allocated or imported (and mapped): give each plane a
 * core surface, which pins that memory. vb2 calls buf_cleanup before it
 * unmaps, frees or reimports it, once the buffer is back from the driver;
 * after a failed reset that can be while the dead engine may still be
 * running the buffer's job, whose leaked surfaces then keep the memory
 * allocated after vb2's own put.
 */
static int ge2d_buf_init(struct vb2_buffer *vb)
{
	struct ge2d_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct ge2d_buf *gb = to_ge2d_buf(to_vb2_v4l2_buffer(vb));
	struct dma_buf *dmabuf;
	unsigned int i;

	for (i = 0; i < vb->num_planes && i < ARRAY_SIZE(gb->surf); i++) {
		dmabuf = ge2d_plane_dmabuf(vb, i);
		if (!dmabuf)
			goto fail;
		gb->surf[i] = twod_surface_create_dmabuf(ctx->ge2d->eng,
							 vb2_dma_contig_plane_dma_addr(vb, i),
							 vb2_plane_size(vb, i), dmabuf,
							 GFP_KERNEL);
		if (!gb->surf[i]) {
			dma_buf_put(dmabuf);
			goto fail;
		}
	}
	return 0;

fail:
	while (i--) {
		twod_surface_put(gb->surf[i]);
		gb->surf[i] = NULL;
	}
	return -ENOMEM;
}

static void ge2d_buf_cleanup(struct vb2_buffer *vb)
{
	struct ge2d_buf *gb = to_ge2d_buf(to_vb2_v4l2_buffer(vb));
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gb->surf); i++) {
		twod_surface_put(gb->surf[i]);
		gb->surf[i] = NULL;
	}
}

static void ge2d_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct ge2d_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int ge2d_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct ge2d_ctx *ctx = vb2_get_drv_priv(vq);

	mutex_lock(&ctx->submit_lock);
	ctx->stopping = false;
	mutex_unlock(&ctx->submit_lock);

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		ctx->sequence_out = 0;
	else
		ctx->sequence_cap = 0;

	return 0;
}

static void ge2d_stop_streaming(struct vb2_queue *vq)
{
	struct ge2d_ctx *ctx = vb2_get_drv_priv(vq);
	struct ge2d_v4l2 *ge2d = ctx->ge2d;
	struct vb2_v4l2_buffer *vbuf;

	mutex_lock(&ctx->submit_lock);
	ctx->stopping = true;
	mutex_unlock(&ctx->submit_lock);
	flush_work(&ctx->submit_work);

	/*
	 * v4l2-mem2mem waited out this context's running job before calling
	 * here; let a watchdog that fired finish ending it before the buffers
	 * are reclaimed, so it cannot hand back one this loop returns. Only a
	 * flush: the watchdog of another context's job on the engine stays
	 * armed. Process context; the core's timeout work takes no lock held
	 * here.
	 */
	twod_engine_flush(ge2d->eng);

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}

	/*
	 * Free cached canvas IDs when the OUTPUT queue stops.  Only the
	 * OUTPUT queue triggers the free to avoid a double-free from the
	 * capture queue's stop_streaming calling this too.  The canvas
	 * driver uses spinlock_irqsave internally; safe to call here.
	 */
	if (V4L2_TYPE_IS_OUTPUT(vq->type) && ctx->canvases_allocated &&
	    !ge2d->has_baddr && ge2d->canvas) {
		meson_canvas_free(ge2d->canvas, ctx->src1_canvas);
		meson_canvas_free(ge2d->canvas, ctx->src2_canvas);
		meson_canvas_free(ge2d->canvas, ctx->dst1_canvas);
		if (ctx->has_src_uv_canvas)
			meson_canvas_free(ge2d->canvas, ctx->src1_canvas_uv);
		if (ctx->has_dst2_canvas)
			meson_canvas_free(ge2d->canvas, ctx->dst2_canvas);
		if (ctx->has_src_planar_canvas) {
			meson_canvas_free(ge2d->canvas, ctx->src1_canvas_cb);
			meson_canvas_free(ge2d->canvas, ctx->src1_canvas_cr);
		}
		if (ctx->has_dst_planar_canvas) {
			meson_canvas_free(ge2d->canvas, ctx->dst_canvas_cb);
			meson_canvas_free(ge2d->canvas, ctx->dst_canvas_cr);
		}
		ctx->canvases_allocated = false;
	}

	/* Release SRC2 DMABUF on OUTPUT queue stop */
	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		ge2d_src2_cleanup(ctx);
}

static const struct vb2_ops ge2d_qops = {
	.queue_setup = ge2d_queue_setup,
	.buf_init = ge2d_buf_init,
	.buf_cleanup = ge2d_buf_cleanup,
	.buf_prepare = ge2d_buf_prepare,
	.buf_queue = ge2d_buf_queue,
	.start_streaming = ge2d_start_streaming,
	.stop_streaming = ge2d_stop_streaming,
};

static int
queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct ge2d_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &ge2d_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->buf_struct_size = sizeof(struct ge2d_buf);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->ge2d->mutex;
	src_vq->dev = ctx->ge2d->dev;	/* the GE2D device: DMA and allocations */

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &ge2d_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->buf_struct_size = sizeof(struct ge2d_buf);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->ge2d->mutex;
	dst_vq->dev = ctx->ge2d->dev;	/* the GE2D device: DMA and allocations */
	/*
	 * The destination is written by the hardware alone; a client that reads
	 * it with the CPU may ask for non-coherent MMAP buffers, which vb2 maps
	 * cached and syncs at queue and done. Coherent unless it asks.
	 */
	dst_vq->allow_cache_hints = 1;

	return vb2_queue_init(dst_vq);
}

static int
vidioc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, GE2D_NAME, sizeof(cap->driver));
	strscpy(cap->card, GE2D_NAME, sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" GE2D_NAME, sizeof(cap->bus_info));

	return 0;
}

static int vidioc_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index >= NUM_FORMATS)
		return -EINVAL;

	f->pixelformat = formats[f->index].fourcc;

	return 0;
}

static int vidioc_g_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);
	struct ge2d_frame *f;
	bool use_frame = false;

	/*
	 * The V4L2 core remaps the _MPLANE buffer type to its non-MPLANE
	 * counterpart before dispatching selection ioctls (v4l2-ioctl.c
	 * v4l_g_selection). Normalize back to _MPLANE so the per-target type
	 * checks below stay simple; otherwise a userspace _MPLANE crop request
	 * arrives here as plain VIDEO_OUTPUT and falls through to -EINVAL.
	 */
	if (s->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		s->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	else if (s->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
		s->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	f = get_frame(ctx, s->type);

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_COMPOSE:
		if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			return -EINVAL;
		use_frame = true;
		break;
	case V4L2_SEL_TGT_CROP:
		if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
			return -EINVAL;
		use_frame = true;
		break;
	default:
		return -EINVAL;
	}

	if (use_frame) {
		s->r = f->crop;
	} else {
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = f->pix_mp.width;
		s->r.height = f->pix_mp.height;
	}

	return 0;
}

static int vidioc_s_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);
	struct ge2d_v4l2 *ge2d = ctx->ge2d;
	struct ge2d_frame *f;
	int ret = 0;

	/*
	 * The V4L2 core remaps the _MPLANE buffer type to its non-MPLANE
	 * counterpart before dispatching selection ioctls (v4l2-ioctl.c
	 * v4l_s_selection). Normalize back to _MPLANE so the per-target type
	 * checks below stay simple; otherwise a userspace _MPLANE crop request
	 * arrives here as plain VIDEO_OUTPUT and falls through to -EINVAL.
	 */
	if (s->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		s->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	else if (s->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
		s->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	f = get_frame(ctx, s->type);

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
		/*
		 * COMPOSE target is only valid for capture buffer type, return
		 * error for output buffer type
		 */
		if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_CROP:
		/*
		 * CROP target is only valid for output buffer type, return
		 * error for capture buffer type
		 */
		if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
			return -EINVAL;
		break;
	/*
	 * bound and default crop/compose targets are invalid targets to
	 * try/set
	 */
	default:
		return -EINVAL;
	}

	if (s->r.top < 0 || s->r.left < 0) {
		v4l2_err(&ge2d->v4l2_dev,
			 "doesn't support negative values for top & left.\n");
		return -EINVAL;
	}

	/*
	 * The corner, checked on the side that cannot wrap. s->r.left is __s32 and
	 * s->r.width __u32, so the sum this test used is unsigned and is computed
	 * after the sign check above: left = 1 with width = 0xFFFFFFFF sums to 0,
	 * is not greater than the frame, and passes -- and a rectangle with no
	 * columns or no lines passed too, because nothing bounded them here.
	 *
	 * What survives is what the block is programmed with. The END fields are
	 * 13 bits wide (GE2D_SRC_*_END/GE2D_DST_*_END, ge2d-regs.h:182), so the
	 * masked value reaches row and column 8191 at the frame's stride, on the
	 * read window and the write window both; on AXG the address goes in
	 * directly (has_baddr) and on GXL/G12A/SM1 the canvas is sized to the
	 * format's height, which is a limit we do not verify from here.
	 */
	if (s->r.width == 0 || s->r.height == 0 ||
	    (__u32)s->r.left >= f->pix_mp.width ||
	    s->r.width > f->pix_mp.width - (__u32)s->r.left ||
	    (__u32)s->r.top >= f->pix_mp.height ||
	    s->r.height > f->pix_mp.height - (__u32)s->r.top) {
		v4l2_err(&ge2d->v4l2_dev,
			 "rectangle %ux%u at (%d,%d) is not inside a %ux%u frame -- refused\n",
			 s->r.width, s->r.height, s->r.left, s->r.top,
			 f->pix_mp.width, f->pix_mp.height);
		return -EINVAL;
	}

	f->crop = s->r;

	return ret;
}

static void ge2d_set_format_geometry(struct v4l2_pix_format_mplane *pix,
				     const struct ge2d_fmt *fmt, bool as_src);

static void vidioc_setup_cap_fmt(struct ge2d_ctx *ctx,
				 struct v4l2_pix_format_mplane *f)
{
	struct ge2d_frame *frm_out = get_frame(ctx,
					       V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	/*
	 * The rectangle this function decides is not in the format below. It is the
	 * capture frame's own crop -- struct ge2d_frame's member, the same one
	 * ge2d-hw.c programs into GE2D_DST_START/END -- so it is fetched here
	 * rather than read off `f`, which is a pix format and has no crop at all
	 * (`f` is the capture frame's pix_mp on the S_FMT(OUTPUT) path and a
	 * temporary on the ROTATE control's, which is stored into the frame after
	 * this returns).
	 */
	struct ge2d_frame *frm_cap = get_frame(ctx,
					       V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	struct v4l2_rect *crop = &frm_cap->crop;
	unsigned int i;

	*f = frm_out->pix_mp;

	if (ctx->p.xy_swap) {
		f->width = frm_out->pix_mp.height;
		f->height = frm_out->pix_mp.width;
	}

	/*
	 * Only the frame's size and colorimetry come from the source. Its
	 * strides and sizes are laid out for the source's pixel and the
	 * source's width; the block writes the capture frame in the capture's
	 * own format (frm_cap->fmt, the one G_FMT reports and ge2d-hw.c
	 * programs) and, under a quarter turn, at the source's height. Copied,
	 * they told the caller a buffer smaller than the block then wrote:
	 * K71's second half, a 256-byte stride over a 4096-byte image after
	 * ROTATE 90 (about 12 KB past the buffer on SM1), and row 100's, an
	 * RGB565 source's 128-byte stride for an XRGB32 capture whose rows are
	 * 256 bytes. So they are derived again, for the capture's format, by
	 * the one rule every S_FMT goes through.
	 */
	for (i = 0; i < VIDEO_MAX_PLANES; i++) {
		f->plane_fmt[i].bytesperline = 0;
		f->plane_fmt[i].sizeimage = 0;
	}
	if (frm_cap->fmt) {
		f->pixelformat = frm_cap->fmt->fourcc;
		ge2d_set_format_geometry(f, frm_cap->fmt, false);
	}

	/*
	 * The capture geometry has just changed underneath the crop -- an
	 * S_FMT(OUTPUT) through the copy above, or the ROTATE control's swap --
	 * and nothing reconciled the two. That is finding K70: the block writes the
	 * crop it was given into a buffer sized by the format, so a rectangle left
	 * over from before this call reaches past the buffer written into. The two
	 * findings are one hole, because the swap is the same path with the axes
	 * exchanged, and K71's rotation is that path taken by the control.
	 *
	 * So the crop is reset to the whole frame whenever what is there does not
	 * fit. A silent clamp rather than a refusal, because this runs on paths
	 * (S_FMT, the ROTATE control) where the caller never asked about the crop
	 * and has no rectangle of its own to be told is wrong; a caller that does
	 * set one goes through S_SELECTION, which refuses.
	 */
	if (crop->left < 0 || crop->top < 0 ||
	    crop->width == 0 || crop->height == 0 ||
	    (__u32)crop->left >= f->width ||
	    (__u32)crop->top >= f->height ||
	    crop->width > f->width - (__u32)crop->left ||
	    crop->height > f->height - (__u32)crop->top) {
		crop->left = 0;
		crop->top = 0;
		crop->width = f->width;
		crop->height = f->height;
	}
}

/*
 * The smallest stride one row of this format can have, in bytes.
 *
 * The arithmetic is ge2d_src2_min_stride() in ge2d-src2.h, and it lives there
 * rather than here so the host selftest
 * (amlogic/software/tests/ge2d-src2-selftest.c) checks the same text the build
 * produces -- the stride the queue hands out and the stride the test asserts are
 * then one number, not two that can disagree.
 *
 * What it replaces was ALIGN((width * depth) >> 3, 32): the row's bit length
 * divided by eight and rounded *down*, then aligned. For a format whose pixel is
 * not a whole number of bytes the truncation can carry the row past the
 * alignment it lands on, and the caller is then told a stride shorter than the
 * row the block writes -- MESON_Y10P422 (depth 20, so 2 pixels in 5 bytes) at
 * width 13 is a 35-byte row that became 32, three bytes per line outside where
 * the caller put them. Rounding at the pixel group is the fix; the align to 32
 * is kept because it is the layout every existing caller was given.
 */
static u32 ge2d_min_stride(const struct ge2d_fmt *fmt, u32 width)
{
	return ge2d_src2_min_stride(fmt->depth, width);
}

/*
 * The chroma stride, in bytes, of a planar layout whose luma stride is set.
 *
 * Exactly half the luma stride -- the caller's own number, unrounded -- because
 * that is the stride userspace lays its Cb and Cr rows out with, and the
 * hardware is given the same expression (ge2d-hw.c divides it by eight for the
 * Cb/Cr stride registers and for the canvas entry's 12-bit word count). What
 * makes that safe is the luma rule in ge2d_set_format_geometry(): a planar
 * format's luma stride is a multiple of eight times the horizontal subsampling,
 * so this quotient is a whole number of words. Rounding here instead would be a
 * second answer, and the wrong one: the block would advance by a stride the
 * caller never used and the picture would shear.
 */
static u32 ge2d_uv_stride(const struct v4l2_pix_format_mplane *pix,
			  const struct ge2d_fmt *fmt)
{
	return pix->plane_fmt[0].bytesperline / fmt->uv_hdiv;
}

/*
 * Lay out one queue's buffer: the stride the block advances by, and the sizeimage
 * that covers everything it can then reach.
 *
 * Three rules, all of them "the buffer the caller is told to allocate must cover
 * what the hardware does with it", and none of them visible to the caller's own
 * arithmetic -- which is why they belong here rather than in the caller:
 *
 * 1. a subsampled format gets an even number of luma rows. The chroma plane was
 *    sized floor(height / vdiv); the write window is the whole height, and the
 *    block produces a chroma row for a trailing odd luma row, so an odd height
 *    wrote one row past the chroma plane -- for a single-buffer NV12, past the
 *    end of the buffer, into whatever the allocator had put next. v4l2 requires a
 *    subsampled height to be a multiple of the subsampling anyway, so this
 *    rounds rather than refuses.
 * 2. every stride is a multiple of the word the block counts strides in, before
 *    sizeimage is computed: eight, or eight times the horizontal subsampling for
 *    a planar format, so that the chroma stride -- half the luma stride, the
 *    caller's own number -- is a whole number of words too. See
 *    GE2D_STRIDE_UNIT's comment in ge2d-src2.h for the 4097 case.
 * 3. a vertically subsampled *source* is given one luma row more than its height.
 *    SRC1_Y_START_END's end is crop.top + crop.height when the chroma formatter
 *    is enabled (ge2d-hw.c, the BSP's one-line expansion), so the filter has a
 *    row below the frame to interpolate against: the engine reads it. In canvas
 *    mode the LUT entry bounds that fetch; in base-address mode -- AXG, and any
 *    canvas the caller overrides -- nothing bounds it, and the row under an
 *    exactly sized plane is somebody else's memory, which is the K1 read-leak
 *    class arriving from a direction no caller asked for. Asking for the row is
 *    the fix that cannot change the picture.
 *
 * @as_src: this queue feeds the block (the OUTPUT queue) rather than being
 * written by it: only a source is read one row long.
 */
static void ge2d_set_format_geometry(struct v4l2_pix_format_mplane *pix,
				     const struct ge2d_fmt *fmt, bool as_src)
{
	u32 *bpl = &pix->plane_fmt[0].bytesperline;
	/*
	 * The unit this format's stride must be a multiple of. Eight everywhere,
	 * because that is the word the block counts strides in -- and for a planar
	 * format eight times the horizontal subsampling, because the chroma stride
	 * is half the luma stride and it has to be a whole number of words too.
	 * Rounding the chroma stride itself instead would be the wrong half of the
	 * pair to move: userspace lays its Cb and Cr rows out at bpl / hdiv, so if
	 * the block advances by a rounded-up stride the chroma shears against its
	 * own luma. Making the luma stride wide enough is the same guarantee with
	 * no second answer -- for I420, a multiple of sixteen.
	 */
	u32 unit = fmt->planar ? GE2D_STRIDE_UNIT * fmt->uv_hdiv
			       : GE2D_STRIDE_UNIT;

	if (fmt->uv_vdiv > 1)
		pix->height = ALIGN(pix->height, fmt->uv_vdiv);

	*bpl = max_t(u32, *bpl, ge2d_min_stride(fmt, pix->width));
	*bpl = ALIGN(*bpl, unit);
	/* Clamp to the canvas stride limit (12-bit field, max 32760 bytes) */
	while (*bpl > MAX_STRIDE && pix->width > 1) {
		pix->width -= 1;
		*bpl = ALIGN(ge2d_min_stride(fmt, pix->width), unit);
	}

	pix->num_planes = fmt->num_planes;

	if (fmt->nv && fmt->num_planes > 1) {
		/* Multi-planar NV12M/NV21M: Y in plane 0, UV in plane 1 */
		pix->plane_fmt[0].sizeimage = *bpl * pix->height;
		pix->plane_fmt[1].bytesperline = *bpl;
		pix->plane_fmt[1].sizeimage =
			*bpl * (pix->height / fmt->uv_vdiv);
	} else if (fmt->nv) {
		/* Single-buffer semi-planar: Y + UV contiguous */
		pix->plane_fmt[0].sizeimage =
			*bpl * pix->height +
			*bpl * (pix->height / fmt->uv_vdiv);
	} else if (fmt->planar) {
		/* Planar: Y + Cb + Cr in one contiguous buffer */
		pix->plane_fmt[0].sizeimage =
			*bpl * pix->height +
			2 * ge2d_uv_stride(pix, fmt) *
			(pix->height / fmt->uv_vdiv);
	} else {
		pix->plane_fmt[0].sizeimage =
			max(pix->plane_fmt[0].sizeimage,
			    pix->height * *bpl);
	}

	if (as_src && fmt->uv_vdiv > 1)
		pix->plane_fmt[0].sizeimage += *bpl;
}

static int vidioc_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	const struct ge2d_fmt *fmt = find_fmt(f);
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);

	if (!fmt)
		return -EINVAL;

	/*
	 * Drop format flags not supported by the chosen fmt.
	 * PREMUL_ALPHA is only meaningful on alpha-bearing formats; SET_CSC
	 * only on YUV (we own the CSC matrix).  Sanitize before the rest of
	 * the try_fmt path uses pix_mp.flags so userspace cannot pass
	 * unsupported flags through to S_FMT.
	 */
	if (!fmt->alpha)
		f->fmt.pix_mp.flags &= ~V4L2_PIX_FMT_FLAG_PREMUL_ALPHA;
	if (!fmt->yuv)
		f->fmt.pix_mp.flags &= ~V4L2_PIX_FMT_FLAG_SET_CSC;

	/* Reject deep_color formats on SoCs without has_deep_color */
	if (fmt->deep_color) {
		if (!ctx->ge2d->has_deep_color)
			return -EINVAL;
	}

	/*
	 * PAL8 requires the SRC1 LUT which exists only on the OUTPUT (SRC1)
	 * path.  The DST path has no palette hardware, so reject PAL8 on the
	 * CAPTURE queue.
	 */
	if (fmt->fourcc == V4L2_PIX_FMT_PAL8)
		return -EINVAL;

	/* A9 has address registers for two destination planes, not for three */
	if (fmt->planar && ctx->ge2d->is_a9)
		return -EINVAL;

	/* Accept progressive and field-based interlacing modes.
	 * pic_struct register bits handle field addressing in hardware.
	 */
	switch (f->fmt.pix_mp.field) {
	case V4L2_FIELD_NONE:
	case V4L2_FIELD_TOP:
	case V4L2_FIELD_BOTTOM:
	case V4L2_FIELD_INTERLACED_TB:
	case V4L2_FIELD_INTERLACED_BT:
		break;
	default:
		f->fmt.pix_mp.field = V4L2_FIELD_NONE;
		break;
	}
	f->fmt.pix_mp.pixelformat = fmt->fourcc;

	if (f->fmt.pix_mp.width > ctx->ge2d->max_width)
		f->fmt.pix_mp.width = ctx->ge2d->max_width;
	if (f->fmt.pix_mp.height > ctx->ge2d->max_height)
		f->fmt.pix_mp.height = ctx->ge2d->max_height;

	ge2d_set_format_geometry(&f->fmt.pix_mp, fmt, false);

	/*
	 * GI-018: advertise a round-trippable colorimetry on the CAPTURE
	 * (DST) queue.  Honor the caller's colorspace/ycbcr_enc/xfer_func/
	 * quantization (YUV->YUV uses no CSC matrix) so an identity
	 * bt709->bt709 pairing is accepted and gst links a downstream HW
	 * encoder with no CPU videoconvert.
	 */
	ge2d_fixup_colorimetry(&f->fmt.pix_mp, fmt->yuv);

	return 0;
}

static int vidioc_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);
	struct ge2d_v4l2 *ge2d = ctx->ge2d;
	struct vb2_queue *vq;
	struct ge2d_frame *frm;
	int ret = 0;

	/* Adjust all values accordingly to the hardware capabilities
	 * and chosen format.
	 */
	ret = vidioc_try_fmt_cap(file, priv, f);
	if (ret)
		return ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq)) {
		v4l2_err(&ge2d->v4l2_dev, "queue (%d) bust\n", f->type);
		return -EBUSY;
	}

	frm = get_frame(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	frm->pix_mp = f->fmt.pix_mp;
	frm->fmt = find_fmt(f);
	if (WARN_ON(!frm->fmt))
		return -EINVAL;
	f->fmt.pix_mp.pixelformat = frm->fmt->fourcc;

	/* Reset crop settings */
	frm->crop.left = 0;
	frm->crop.top = 0;
	frm->crop.width = frm->pix_mp.width;
	frm->crop.height = frm->pix_mp.height;

	return 0;
}

static int vidioc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);
	struct ge2d_frame *frm;

	frm = get_frame(ctx, f->type);

	f->fmt.pix_mp = frm->pix_mp;
	f->fmt.pix_mp.pixelformat = frm->fmt->fourcc;

	return 0;
}

static int vidioc_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	const struct ge2d_fmt *fmt = find_fmt(f);
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);

	if (!fmt)
		return -EINVAL;

	/* Same flag sanitization as vidioc_try_fmt_cap. */
	if (!fmt->alpha)
		f->fmt.pix_mp.flags &= ~V4L2_PIX_FMT_FLAG_PREMUL_ALPHA;
	if (!fmt->yuv)
		f->fmt.pix_mp.flags &= ~V4L2_PIX_FMT_FLAG_SET_CSC;

	/* Reject deep_color formats on SoCs without has_deep_color */
	if (fmt->deep_color) {
		if (!ctx->ge2d->has_deep_color)
			return -EINVAL;
	}


	switch (f->fmt.pix_mp.field) {
	case V4L2_FIELD_NONE:
	case V4L2_FIELD_TOP:
	case V4L2_FIELD_BOTTOM:
	case V4L2_FIELD_INTERLACED_TB:
	case V4L2_FIELD_INTERLACED_BT:
		break;
	default:
		f->fmt.pix_mp.field = V4L2_FIELD_NONE;
		break;
	}
	f->fmt.pix_mp.pixelformat = fmt->fourcc;

	if (f->fmt.pix_mp.width > ctx->ge2d->max_width)
		f->fmt.pix_mp.width = ctx->ge2d->max_width;
	if (f->fmt.pix_mp.height > ctx->ge2d->max_height)
		f->fmt.pix_mp.height = ctx->ge2d->max_height;

	ge2d_set_format_geometry(&f->fmt.pix_mp, fmt, true);

	/* GI-018: honor caller colorimetry -- see vidioc_try_fmt_cap. */
	ge2d_fixup_colorimetry(&f->fmt.pix_mp, fmt->yuv);

	return 0;
}

static int vidioc_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);
	struct ge2d_v4l2 *ge2d = ctx->ge2d;
	struct vb2_queue *vq;
	struct ge2d_frame *frm, *frm_cap;
	int ret = 0;

	/* Adjust all values accordingly to the hardware capabilities
	 * and chosen format.
	 */
	ret = vidioc_try_fmt_out(file, priv, f);
	if (ret)
		return ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq)) {
		v4l2_err(&ge2d->v4l2_dev, "queue (%d) bust\n", f->type);
		return -EBUSY;
	}

	/*
	 * This call rewrites the capture format too (vidioc_setup_cap_fmt()
	 * below), so it is refused while the capture queue holds buffers, as
	 * the ROTATE control already is. Otherwise the capture frame grows
	 * under buffers allocated for the old one: an MMAP buffer is not a
	 * dma-buf, buf_prepare's attachment check never sees it, and the block
	 * writes the new sizeimage into it.
	 */
	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (vb2_is_busy(vq)) {
		v4l2_err(&ge2d->v4l2_dev,
			 "capture queue holds buffers; S_FMT(OUTPUT) would resize them -- refused\n");
		return -EBUSY;
	}

	frm = get_frame(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	frm_cap = get_frame(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	frm->pix_mp = f->fmt.pix_mp;
	frm->fmt = find_fmt(f);
	if (WARN_ON(!frm->fmt))
		return -EINVAL;
	f->fmt.pix_mp.pixelformat = frm->fmt->fourcc;

	/* Reset crop settings */
	frm->crop.left = 0;
	frm->crop.top = 0;
	frm->crop.width = frm->pix_mp.width;
	frm->crop.height = frm->pix_mp.height;

	/* Propagate settings to capture */
	vidioc_setup_cap_fmt(ctx, &frm_cap->pix_mp);

	return 0;
}

/* The parameter-writing ioctls, each followed by ge2d_params_changed() on every return */
static int ge2d_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	int ret = vidioc_s_fmt_cap(file, priv, f);

	ge2d_params_changed(file_to_ge2d_ctx(file));
	return ret;
}

static int ge2d_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	int ret = vidioc_s_fmt_out(file, priv, f);

	ge2d_params_changed(file_to_ge2d_ctx(file));
	return ret;
}

static int ge2d_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	int ret = vidioc_s_selection(file, priv, s);

	ge2d_params_changed(file_to_ge2d_ctx(file));
	return ret;
}

static const struct v4l2_ioctl_ops ge2d_ioctl_ops = {
	.vidioc_querycap = vidioc_querycap,

	.vidioc_enum_fmt_vid_cap = vidioc_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = vidioc_try_fmt_cap,
	.vidioc_s_fmt_vid_cap_mplane = ge2d_s_fmt_cap,

	.vidioc_enum_fmt_vid_out = vidioc_enum_fmt,
	.vidioc_g_fmt_vid_out_mplane = vidioc_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = vidioc_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane = ge2d_s_fmt_out,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_g_selection = vidioc_g_selection,
	.vidioc_s_selection = ge2d_s_selection,

	.vidioc_default = ge2d_ioctl_default,
};

static int ge2d_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ge2d_ctx *ctx = container_of(ctrl->handler, struct ge2d_ctx,
					   ctrl_handler);
	struct v4l2_pix_format_mplane fmt;
	struct vb2_queue *vq;

	switch (ctrl->id) {
	case V4L2_CID_HFLIP:
		ctx->p.hflip = ctrl->val;
		break;
	case V4L2_CID_VFLIP:
		ctx->p.vflip = ctrl->val;
		break;
	case V4L2_CID_ALPHA_COMPONENT:
		ctx->p.alpha = ctrl->val;
		break;
	case V4L2_CID_USER_MESON_GE2D_LOGIC_OP:
		if (ctrl->val >= ARRAY_SIZE(ge2d_logic_op_hw))
			return -EINVAL;
		ctx->p.logic_op = ctrl->val;
		break;
	case V4L2_CID_USER_MESON_GE2D_COLORKEY:
		ctx->p.colorkey = ctrl->val;
		break;
	case V4L2_CID_USER_MESON_GE2D_COLORKEY_MASK:
		ctx->p.colorkey_mask = ctrl->val;
		break;
	case V4L2_CID_USER_MESON_GE2D_FILLCOLOR:
		ctx->p.fillcolor = ctrl->val;
		break;
	case V4L2_CID_USER_MESON_GE2D_SCALE_FILTER:
		if (ctrl->val > 2)
			return -EINVAL;
		ctx->p.scale_filter = ctrl->val;
		break;
	case V4L2_CID_USER_MESON_GE2D_BITMASK:
		ctx->p.bitmask = ctrl->val;
		break;
	case V4L2_CID_USER_MESON_GE2D_ANTIFLICKER:
		ctx->p.antiflicker = ctrl->val;
		break;
	case V4L2_CID_ROTATE:
		vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
		if (vb2_is_busy(vq))
			return -EBUSY;

		if (ctrl->val == 90) {
			ctx->p.hflip = 1;
			ctx->p.vflip = 0;
			ctx->p.xy_swap = 1;
		} else if (ctrl->val == 180) {
			ctx->p.hflip = 1;
			ctx->p.vflip = 1;
			ctx->p.xy_swap = 0;
		} else if (ctrl->val == 270) {
			ctx->p.hflip = 0;
			ctx->p.vflip = 1;
			ctx->p.xy_swap = 1;
		} else {
			ctx->p.hflip = 0;
			ctx->p.vflip = 0;
			ctx->p.xy_swap = 0;
		}

		vidioc_setup_cap_fmt(ctx, &fmt);

		/*
		 * If the rotation parameter changes the OUTPUT frames
		 * parameters, take them in account
		 */
		ctx->p.out.pix_mp = fmt;

		break;
	}

	return 0;
}

static int ge2d_s_ctrl_changed(struct v4l2_ctrl *ctrl)
{
	int ret = ge2d_s_ctrl(ctrl);

	ge2d_params_changed(container_of(ctrl->handler, struct ge2d_ctx, ctrl_handler));
	return ret;
}

static const struct v4l2_ctrl_ops ge2d_ctrl_ops = {
	.s_ctrl = ge2d_s_ctrl_changed,
};

/*
 * The colour key, key mask, fill colour and bitmask are full 32-bit
 * register values, written as given.  An INTEGER control
 * stops at 0x7FFFFFFF, which cannot carry alpha 0xFF; a BITMASK control
 * is the 32-bit unsigned scalar V4L2 offers on G/S_CTRL.
 */
static const struct v4l2_ctrl_config ge2d_ctrl_colorkey = {
	.ops  = &ge2d_ctrl_ops,
	.id   = V4L2_CID_USER_MESON_GE2D_COLORKEY,
	.name = "Color Key",
	.type = V4L2_CTRL_TYPE_BITMASK,
	.max  = 0xFFFFFFFF, .def = 0,
};

static const struct v4l2_ctrl_config ge2d_ctrl_colorkey_mask = {
	.ops  = &ge2d_ctrl_ops,
	.id   = V4L2_CID_USER_MESON_GE2D_COLORKEY_MASK,
	.name = "Color Key Mask",
	.type = V4L2_CTRL_TYPE_BITMASK,
	.max  = 0xFFFFFFFF, .def = 0,
};

/*
 * Non-zero fills the destination with this colour instead of reading
 * SRC1.  The value is 0xRRGGBBAA whatever the formats: SRC1_DEF_COLOR is
 * consumed after the colour map (measured on SM1 into AR24, AB24 and
 * BA24), the same order as the SRC2 def_color.  Zero means no fill;
 * LOGIC_OP CLEAR gives an all-zero output.
 */
static const struct v4l2_ctrl_config ge2d_ctrl_fillcolor = {
	.ops  = &ge2d_ctrl_ops,
	.id   = V4L2_CID_USER_MESON_GE2D_FILLCOLOR,
	.name = "Fill Color",
	.type = V4L2_CTRL_TYPE_BITMASK,
	.max  = 0xFFFFFFFF, .def = 0,
};

static const struct v4l2_ctrl_config ge2d_ctrl_antiflicker = {
	.ops  = &ge2d_ctrl_ops,
	.id   = V4L2_CID_USER_MESON_GE2D_ANTIFLICKER,
	.name = "Anti-Flicker Filter",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min  = 0, .max = 1, .step = 1, .def = 0,
};

static const struct v4l2_ctrl_config ge2d_ctrl_bitmask = {
	.ops  = &ge2d_ctrl_ops,
	.id   = V4L2_CID_USER_MESON_GE2D_BITMASK,
	.name = "Destination Bitmask",
	.type = V4L2_CTRL_TYPE_BITMASK,
	.max  = 0xFFFFFFFF, .def = 0,
};

/*
 * Logic operation for single-source blits (alpha == 255, no SRC2).  Only
 * the one-operand ops are offered: XOR, AND and OR combine with the ALU's
 * destination operand, which is SRC2, and SRC2 is not programmed outside
 * blend mode -- two-operand logic goes through VIDIOC_MESON_GE2D_SET_SRC2
 * with blend_op colour/alpha mode LOGIC.
 */
static const struct v4l2_ctrl_config ge2d_ctrl_logic_op = {
	.ops  = &ge2d_ctrl_ops,
	.id   = V4L2_CID_USER_MESON_GE2D_LOGIC_OP,
	.name = "Logic Operation",
	.type = V4L2_CTRL_TYPE_MENU,
	.max  = GE2D_LOGIC_OP_OR,
	.def  = GE2D_LOGIC_OP_COPY,
	.menu_skip_mask = BIT(GE2D_LOGIC_OP_XOR) | BIT(GE2D_LOGIC_OP_AND) |
			  BIT(GE2D_LOGIC_OP_OR),
	.qmenu = ge2d_logic_op_menu_items,
};

static const struct v4l2_ctrl_config ge2d_ctrl_scale_filter = {
	.ops  = &ge2d_ctrl_ops,
	.id   = V4L2_CID_USER_MESON_GE2D_SCALE_FILTER,
	.name = "Scaling Filter",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min  = 0, .max = 2, .step = 1, .def = 0,
};

static int ge2d_setup_ctrls(struct ge2d_ctx *ctx)
{
	struct ge2d_v4l2 *ge2d = ctx->ge2d;

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, 10);

	v4l2_ctrl_new_std(&ctx->ctrl_handler, &ge2d_ctrl_ops,
			  V4L2_CID_HFLIP, 0, 1, 1, 0);

	v4l2_ctrl_new_std(&ctx->ctrl_handler, &ge2d_ctrl_ops,
			  V4L2_CID_VFLIP, 0, 1, 1, 0);

	v4l2_ctrl_new_std(&ctx->ctrl_handler, &ge2d_ctrl_ops,
			  V4L2_CID_ROTATE, 0, 270, 90, 0);

	v4l2_ctrl_new_std(&ctx->ctrl_handler, &ge2d_ctrl_ops,
			  V4L2_CID_ALPHA_COMPONENT, 0, 255, 1, 255);

	/* Color keying: match source pixels against key color with mask */
	v4l2_ctrl_new_custom(&ctx->ctrl_handler, &ge2d_ctrl_colorkey, NULL);
	v4l2_ctrl_new_custom(&ctx->ctrl_handler, &ge2d_ctrl_colorkey_mask, NULL);
	/* Fill mode: non-zero value fills destination with constant color */
	v4l2_ctrl_new_custom(&ctx->ctrl_handler, &ge2d_ctrl_fillcolor, NULL);
	/* Scaling filter: bilinear(0), bicubic(1), triangle(2) */
	v4l2_ctrl_new_custom(&ctx->ctrl_handler, &ge2d_ctrl_scale_filter, NULL);
	/* Destination bitmask: selective per-pixel write masking */
	v4l2_ctrl_new_custom(&ctx->ctrl_handler, &ge2d_ctrl_bitmask, NULL);
	/* Anti-flicker: vertical low-pass filter for interlaced output */
	v4l2_ctrl_new_custom(&ctx->ctrl_handler, &ge2d_ctrl_antiflicker, NULL);
	/* Logic op for single-source blits: copy, clear, set */
	v4l2_ctrl_new_custom(&ctx->ctrl_handler, &ge2d_ctrl_logic_op, NULL);

	if (ctx->ctrl_handler.error) {
		int err = ctx->ctrl_handler.error;

		v4l2_err(&ge2d->v4l2_dev, "%s failed\n", __func__);
		v4l2_ctrl_handler_free(&ctx->ctrl_handler);
		return err;
	}

	return 0;
}

static const struct ge2d_frame def_frame = {
	.pix_mp = {
		.width = DEFAULT_WIDTH,
		.height = DEFAULT_HEIGHT,
		.pixelformat = V4L2_PIX_FMT_XRGB32,
		.field = V4L2_FIELD_NONE,
		.num_planes = 1,
		.plane_fmt = {
			{ .bytesperline = DEFAULT_STRIDE,
			  .sizeimage = DEFAULT_STRIDE * DEFAULT_HEIGHT },
		},
	},
	.crop.width = DEFAULT_WIDTH,
	.crop.height = DEFAULT_HEIGHT,
	.fmt = &formats[0],
};

/*
 * The last reference to the client state. The bind's went at the auxiliary
 * driver's remove and the open files' go with their closes, so this runs after
 * the backend is gone and touches only what the client owns: the m2m device
 * (v4l2_m2m_init()'s, ours to free) and the engine reference. The video device
 * is not freed here -- video_unregister_device() left its last put with the
 * openers, and the core's release frees it.
 */
static void ge2d_v4l2_release(struct kref *ref)
{
	struct ge2d_v4l2 *ge2d = container_of(ref, struct ge2d_v4l2, ref);

	v4l2_m2m_release(ge2d->m2m_dev);
	twod_engine_put(ge2d->eng);
	kfree(ge2d);
}

static int ge2d_open(struct file *file)
{
	struct ge2d_v4l2 *ge2d = video_drvdata(file);
	struct ge2d_ctx *ctx = NULL;
	int ret = 0;

	if (!ge2d->bound)
		return -ENODEV;	/* the engine's module unbound; the node is going */
	/*
	 * One reference for the file: it holds the client state, and through it
	 * the engine, for as long as the close has not run -- which may be after
	 * the backend's module is gone.
	 */
	kref_get(&ge2d->ref);
	ctx = kzalloc_obj(*ctx);
	if (!ctx) {
		kref_put(&ge2d->ref, ge2d_v4l2_release);
		return -ENOMEM;
	}
	ctx->ge2d = ge2d;
	ctx->src2_bound_fd = -1;
	atomic_set(&ctx->src2_jobs, 0);
	mutex_init(&ctx->submit_lock);
	INIT_LIST_HEAD(&ctx->submit_list);
	INIT_WORK(&ctx->submit_work, ge2d_submit_work);
	/*
	 * The context's queue on the engine: v4l2-mem2mem runs one of the
	 * context's jobs at a time, so two credits never make a submit wait.
	 */
	ctx->queue = twod_queue_create(ge2d->eng, "meson-ge2d-m2m", 2);
	if (IS_ERR(ctx->queue)) {
		ret = PTR_ERR(ctx->queue);
		kfree(ctx);
		kref_put(&ge2d->ref, ge2d_v4l2_release);
		return ret;
	}

	/* Set default formats */
	ctx->p.in = def_frame;
	ctx->p.out = def_frame;

	/*
	 * GI-020: normalize the default colorimetry up front.  vidioc_g_fmt
	 * returns the stored format verbatim, but vidioc_try_fmt/s_fmt run
	 * ge2d_fixup_colorimetry (which forces colorspace=SRGB +
	 * quantization=FULL_RANGE on the RGB default).  Without this the very
	 * first TRY_FMT(G_FMT)/S_FMT(G_FMT) after open flips those two fields,
	 * which fails the V4L2 format-idempotency conformance check.  Run the
	 * same fixup once so G_FMT and TRY_FMT agree from the start.
	 */
	ge2d_fixup_colorimetry(&ctx->p.in.pix_mp, ctx->p.in.fmt->yuv);
	ge2d_fixup_colorimetry(&ctx->p.out.pix_mp, ctx->p.out.fmt->yuv);

	if (mutex_lock_interruptible(&ge2d->mutex)) {
		twod_queue_destroy(ctx->queue);
		kfree(ctx);
		kref_put(&ge2d->ref, ge2d_v4l2_release);
		return -ERESTARTSYS;
	}
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(ge2d->m2m_dev, ctx, &queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&ge2d->mutex);
		twod_queue_destroy(ctx->queue);
		kfree(ctx);
		kref_put(&ge2d->ref, ge2d_v4l2_release);
		return ret;
	}
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	v4l2_fh_add(&ctx->fh, file);

	ge2d_setup_ctrls(ctx);

	/* Write the default values to the ctx struct */
	v4l2_ctrl_handler_setup(&ctx->ctrl_handler);

	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	mutex_unlock(&ge2d->mutex);

	return 0;
}

static int ge2d_release(struct file *file)
{
	struct ge2d_ctx *ctx = file_to_ge2d_ctx(file);
	struct ge2d_v4l2 *ge2d = ctx->ge2d;

	mutex_lock(&ge2d->mutex);

	ge2d_src2_cleanup(ctx);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_lock(&ctx->submit_lock);
	ctx->stopping = true;
	mutex_unlock(&ctx->submit_lock);
	flush_work(&ctx->submit_work);

	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	/*
	 * The m2m release waited out the context's jobs; the queue's destroy
	 * waits for any that still hold a credit. A job keeps its own
	 * references to its state and queue.
	 */
	twod_queue_destroy(ctx->queue);
	twod_state_put(ctx->state);
	kfree(ctx);

	mutex_unlock(&ge2d->mutex);
	kref_put(&ge2d->ref, ge2d_v4l2_release);

	return 0;
}

static const struct v4l2_file_operations ge2d_fops = {
	.owner = THIS_MODULE,
	.open = ge2d_open,
	.release = ge2d_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static const struct video_device ge2d_videodev = {
	.name = "meson-ge2d",
	.fops = &ge2d_fops,
	.ioctl_ops = &ge2d_ioctl_ops,
	.minor = -1,
	.release = video_device_release,
	.vfl_dir = VFL_DIR_M2M,
	.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING,
};

/*
 * The V4L2 m2m device, bound to the engine's client device. The video node's
 * parent is the GE2D platform device, the engine's, so it keeps its sysfs
 * parent, by-path name, name and QUERYCAP. The v4l2_device is registered
 * with no device of its own: v4l2_device_register() and _unregister() set
 * and clear the drvdata of a device they are given, and the GE2D platform
 * device's drvdata (the GE2D state, at the v4l2_device's address) must
 * outlive this module.
 */
static int ge2d_v4l2_probe(struct auxiliary_device *adev,
			   const struct auxiliary_device_id *id)
{
	struct twod_engine *eng = twod_client_engine(adev);
	struct meson_ge2d *ge2d = twod_engine_priv(eng);
	struct ge2d_v4l2 *v4l2;
	struct video_device *vfd;
	int ret;

	/*
	 * The client's own state, none of it in the backend's devm group: an
	 * open file outlives the backend's remove, and its close runs
	 * ge2d_release(), which reaches every piece of this.
	 */
	v4l2 = kzalloc(sizeof(*v4l2), GFP_KERNEL);
	if (!v4l2)
		return -ENOMEM;
	kref_init(&v4l2->ref);
	v4l2->bound = true;
	mutex_init(&v4l2->mutex);
	/*
	 * The bind's engine reference. A file opened from here keeps the count
	 * above zero, so the engine -- the core's object -- stays alive for as
	 * long as any context is open, and the backend's module is pinned for as long
	 * as the engine is held, so that module cannot be removed underneath a client
	 * that still holds it.
	 */
	v4l2->eng = twod_engine_get(eng);
	if (!v4l2->eng) {
		kfree(v4l2);
		return -ENODEV;		/* the engine is shutting down */
	}
	v4l2->dev = ge2d->dev;
	/* the block's limits, copied so streaming never reads the backend struct */
	v4l2->canvas = ge2d->canvas;
	v4l2->max_width = ge2d->max_width;
	v4l2->max_height = ge2d->max_height;
	v4l2->has_baddr = ge2d->has_baddr;
	v4l2->has_deep_color = ge2d->has_deep_color;
	v4l2->is_a9 = ge2d->is_a9;

	/* the name v4l2_device_register() gave it from the platform device */
	snprintf(v4l2->v4l2_dev.name, sizeof(v4l2->v4l2_dev.name), "%s %s",
		 dev_driver_string(v4l2->dev), dev_name(v4l2->dev));
	ret = v4l2_device_register(NULL, &v4l2->v4l2_dev);
	if (ret)
		goto free_v4l2;

	vfd = video_device_alloc();
	if (!vfd) {
		v4l2_err(&v4l2->v4l2_dev, "Failed to allocate video device\n");
		ret = -ENOMEM;
		goto unreg_v4l2_dev;
	}

	*vfd = ge2d_videodev;
	vfd->lock = &v4l2->mutex;
	vfd->v4l2_dev = &v4l2->v4l2_dev;
	vfd->dev_parent = v4l2->dev;

	video_set_drvdata(vfd, v4l2);
	v4l2->vfd = vfd;

	v4l2->m2m_dev = v4l2_m2m_init(&ge2d_m2m_ops);
	if (IS_ERR(v4l2->m2m_dev)) {
		v4l2_err(&v4l2->v4l2_dev, "Failed to init mem2mem device\n");
		ret = PTR_ERR(v4l2->m2m_dev);
		goto rel_vdev;
	}

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_err(&v4l2->v4l2_dev, "Failed to register video device\n");
		goto rel_m2m;
	}

#ifdef CONFIG_MEDIA_CONTROLLER
	v4l2->mdev.dev = v4l2->dev;
	strscpy(v4l2->mdev.model, "meson-ge2d", sizeof(v4l2->mdev.model));
	media_device_init(&v4l2->mdev);
	v4l2->v4l2_dev.mdev = &v4l2->mdev;

	ret = v4l2_m2m_register_media_controller(v4l2->m2m_dev, vfd,
						 MEDIA_ENT_F_PROC_VIDEO_PIXEL_FORMATTER);
	if (ret) {
		v4l2_err(&v4l2->v4l2_dev, "Failed to init media controller\n");
		goto unreg_vdev;
	}

	ret = media_device_register(&v4l2->mdev);
	if (ret) {
		v4l2_err(&v4l2->v4l2_dev, "Failed to register media device\n");
		goto unreg_m2m_mc;
	}
#endif

	v4l2_info(&v4l2->v4l2_dev, "Registered %s as /dev/%s\n",
		  vfd->name, video_device_node_name(vfd));
	auxiliary_set_drvdata(adev, v4l2);
	return 0;

#ifdef CONFIG_MEDIA_CONTROLLER
unreg_m2m_mc:
	v4l2_m2m_unregister_media_controller(v4l2->m2m_dev);
unreg_vdev:
	media_device_cleanup(&v4l2->mdev);
	video_unregister_device(vfd);
	v4l2_m2m_release(v4l2->m2m_dev);
	goto unreg_v4l2_dev;
#endif
rel_m2m:
	v4l2_m2m_release(v4l2->m2m_dev);
rel_vdev:
	video_device_release(v4l2->vfd);
	v4l2->vfd = NULL;
unreg_v4l2_dev:
	v4l2_device_unregister(&v4l2->v4l2_dev);
free_v4l2:
	twod_engine_put(v4l2->eng);
	kfree(v4l2);
	return ret;
}

static void ge2d_v4l2_remove(struct auxiliary_device *adev)
{
	struct ge2d_v4l2 *v4l2 = auxiliary_get_drvdata(adev);

	/*
	 * No new context on an unbinding node, and the node goes away for
	 * userspace. An open file is not waited for -- the kernel offers no such
	 * wait -- so its close still runs ge2d_release(): the m2m device and the
	 * engine reference go only at the last reference, in ge2d_v4l2_release().
	 */
	v4l2->bound = false;
#ifdef CONFIG_MEDIA_CONTROLLER
	media_device_unregister(&v4l2->mdev);
	v4l2_m2m_unregister_media_controller(v4l2->m2m_dev);
	media_device_cleanup(&v4l2->mdev);
#endif
	video_unregister_device(v4l2->vfd);
	v4l2_device_unregister(&v4l2->v4l2_dev);
	kref_put(&v4l2->ref, ge2d_v4l2_release);
}

static const struct auxiliary_device_id ge2d_v4l2_ids[] = {
	{ .name = "twod_core.meson_ge2d_v4l2" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, ge2d_v4l2_ids);

/*
 * System sleep: this device is a child of
 * the GE2D platform device, so it suspends first; pausing the m2m device here
 * means no device_run is mid-submit when the core drains the engine.
 */
static int ge2d_v4l2_suspend(struct device *dev)
{
	struct ge2d_v4l2 *v4l2 = dev_get_drvdata(dev);

	v4l2_m2m_suspend(v4l2->m2m_dev);
	return 0;
}

static int ge2d_v4l2_resume(struct device *dev)
{
	struct ge2d_v4l2 *v4l2 = dev_get_drvdata(dev);

	v4l2_m2m_resume(v4l2->m2m_dev);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ge2d_v4l2_pm, ge2d_v4l2_suspend, ge2d_v4l2_resume);

static struct auxiliary_driver ge2d_v4l2_driver = {
	.probe = ge2d_v4l2_probe,
	.remove = ge2d_v4l2_remove,
	.id_table = ge2d_v4l2_ids,
	.driver = {
		.pm = pm_sleep_ptr(&ge2d_v4l2_pm),
	},
};
module_auxiliary_driver(ge2d_v4l2_driver);

MODULE_DESCRIPTION("Amlogic GE2D V4L2 m2m device, a twod client");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
