// SPDX-License-Identifier: GPL-2.0

#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <linux/module.h>

#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_dec_pm.h"
#include "vdec_drv_if.h"

/**
 * struct mtk_stateless_control  - CID control type
 * @cfg: control configuration
 * @codec_type: codec type (V4L2 pixel format) for CID control type
 * @not_on_lat: do not register on the LAT architecture (MT8192 / MT8195 /
 *	MT8188), whose backends never read it. Registering a control changes
 *	what userspace sends: GStreamer drives an HEVC decoder that exposes
 *	SLICE_PARAMS as "frame based with slices", and a one-element array
 *	cannot carry a multi-slice picture, so every such picture fails.
 * @linear_only: register only where the linear-capture MDP3 pass exists
 *	(mtk_vdec_linear_chip()). The AV1 film grain is applied there and
 *	nowhere else: the decoder cores take no grain parameters (the VSI has
 *	none) and write the frame without grain. A chip without that pass does
 *	not claim the control, so userspace knows the grain is not applied.
 */
struct mtk_stateless_control {
	struct v4l2_ctrl_config cfg;
	int codec_type;
	bool not_on_lat;
	bool linear_only;
};

static const struct mtk_stateless_control mtk_stateless_controls[] = {
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_SPS,
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_PPS,
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_SCALING_MATRIX,
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_DECODE_PARAMS,
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
	},
	{
		/*
		 * The mt8365 direct-register backend reads header_bit_size from
		 * this to advance the VLD to slice_data() (vdec_h264_mt8365_if.c).
		 * The SCP backends ignore it; LAT does not offer it (@not_on_lat).
		 */
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_SLICE_PARAMS,
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
		.not_on_lat = true,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			.def = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
			.max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			.menu_skip_mask =
				BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
				BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_0,
			.def = V4L2_MPEG_VIDEO_H264_LEVEL_4_1,
			.max = V4L2_MPEG_VIDEO_H264_LEVEL_4_2,
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
			.min = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
			.def = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
			.max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_H264_START_CODE,
			.min = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
			.def = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
			.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		},
		.codec_type = V4L2_PIX_FMT_H264_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_VP8_FRAME,
		},
		.codec_type = V4L2_PIX_FMT_VP8_FRAME,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_VP8_PROFILE,
			.min = V4L2_MPEG_VIDEO_VP8_PROFILE_0,
			.def = V4L2_MPEG_VIDEO_VP8_PROFILE_0,
			.max = V4L2_MPEG_VIDEO_VP8_PROFILE_3,
		},
		.codec_type = V4L2_PIX_FMT_VP8_FRAME,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_VP9_FRAME,
		},
		.codec_type = V4L2_PIX_FMT_VP9_FRAME,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
			.min = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
			.def = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
			.max = V4L2_MPEG_VIDEO_VP9_PROFILE_2,
			.menu_skip_mask = BIT(V4L2_MPEG_VIDEO_VP9_PROFILE_1),
		},
		.codec_type = V4L2_PIX_FMT_VP9_FRAME,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_VP9_LEVEL,
			.min = V4L2_MPEG_VIDEO_VP9_LEVEL_1_0,
			.def = V4L2_MPEG_VIDEO_VP9_LEVEL_4_0,
			.max = V4L2_MPEG_VIDEO_VP9_LEVEL_4_1,
		},
		.codec_type = V4L2_PIX_FMT_VP9_FRAME,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_MPEG2_SEQUENCE,
		},
		.codec_type = V4L2_PIX_FMT_MPEG2_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_MPEG2_PICTURE,
		},
		.codec_type = V4L2_PIX_FMT_MPEG2_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_MPEG2_QUANTISATION,
		},
		.codec_type = V4L2_PIX_FMT_MPEG2_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_SPS,
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_PPS,
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX,
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
	},
	{
		/*
		 * The mt8365 direct-register backend packs the whole HEVCVLD
		 * slice-header block (+0x0c0..+0x0f4) out of this
		 * (vdec_hevc_mt8365_if.c) -- without it the VLD has no slice
		 * type, no QP and no deblocking parameters. Frame-based mode:
		 * the backend reads only the first slice segment of the
		 * picture, and the hardware decodes the rest from the bitstream.
		 * The single-core SCP backend (vdec_hevc_req_if.c, MT8183 and
		 * MT8186) reads entry 0 too. A dynamic array, so a client that
		 * sends one entry per slice (GStreamer's v4l2slh265dec on a
		 * multi-slice picture) is accepted; 600 is the HEVC maximum
		 * slice-segment count per picture (Table A.8, level 6.2). The
		 * LAT backend reads none of it, and offering it there is not
		 * harmless: see @not_on_lat.
		 */
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
			.flags = V4L2_CTRL_FLAG_DYNAMIC_ARRAY,
			.dims = { 600 },
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
		.not_on_lat = true,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			.def = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
			.max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
			.min = V4L2_MPEG_VIDEO_HEVC_LEVEL_1,
			.def = V4L2_MPEG_VIDEO_HEVC_LEVEL_4,
			.max = V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1,
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
	},

	{
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
			.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
			.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
			.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_HEVC_START_CODE,
			.min = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
			.def = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
			.max = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		},
		.codec_type = V4L2_PIX_FMT_HEVC_SLICE,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_AV1_SEQUENCE,

		},
		.codec_type = V4L2_PIX_FMT_AV1_FRAME,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_AV1_FRAME,

		},
		.codec_type = V4L2_PIX_FMT_AV1_FRAME,
	},
	{
		.cfg = {
			.id = V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY,
			.dims = { V4L2_AV1_MAX_TILE_COUNT },

		},
		.codec_type = V4L2_PIX_FMT_AV1_FRAME,
	},
	{
		/* applied by the linear-capture MDP3 pass (mtk_vcodec_dec_linear.c) */
		.cfg = {
			.id = V4L2_CID_STATELESS_AV1_FILM_GRAIN,
		},
		.codec_type = V4L2_PIX_FMT_AV1_FRAME,
		.linear_only = true,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_AV1_PROFILE,
			.min = V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN,
			.def = V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN,
			.max = V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN,
		},
		.codec_type = V4L2_PIX_FMT_AV1_FRAME,
	},
	{
		.cfg = {
			.id = V4L2_CID_MPEG_VIDEO_AV1_LEVEL,
			.min = V4L2_MPEG_VIDEO_AV1_LEVEL_2_0,
			.def = V4L2_MPEG_VIDEO_AV1_LEVEL_4_0,
			.max = V4L2_MPEG_VIDEO_AV1_LEVEL_5_1,
		},
		.codec_type = V4L2_PIX_FMT_AV1_FRAME,
	},
};

#define NUM_CTRLS ARRAY_SIZE(mtk_stateless_controls)

static struct mtk_video_fmt mtk_video_formats[16];

static struct mtk_video_fmt default_out_format;
static struct mtk_video_fmt default_cap_format;
static unsigned int num_formats;

static const struct v4l2_frmsize_stepwise stepwise_fhd = {
	.min_width = MTK_VDEC_MIN_W,
	.max_width = MTK_VDEC_MAX_W,
	.step_width = 16,
	.min_height = MTK_VDEC_MIN_H,
	.max_height = MTK_VDEC_MAX_H,
	.step_height = 16
};

static void mtk_vcodec_dec_request_release(struct kref *ref)
{
	struct mtk_vcodec_dec_request *req =
		container_of(ref, struct mtk_vcodec_dec_request, refcount);
	media_request_manual_complete(&req->req);
}

/*
 * The VDEC block's DECLARED decode capability, per codec.
 *
 * Why a gate exists at all. An out-of-capability program does not make this
 * block return an error -- it makes it HANG. Fed a High 10 profile, 4:2:0
 * 10-bit 1920x1088 stream, the block accepts the job, walks ~160 pictures and
 * then never raises a completion interrupt again; SYS[0x00 hw_active] sticks
 * at 0x111 and every subsequent decode on the device times out. Nothing the AP
 * owns recovers it: a plain retry, an unbind/bind of 16000000.codec that drops
 * the power domain, and a full module reload that mints a new /dev/video0 were
 * all measured negative. Only a reboot clears it. The board this was measured
 * on has no remote power rail.
 *
 * So the refusal has to happen BEFORE the first hardware kick, which is what
 * makes the sequence-header control the right place: when the same stream is
 * refused by the slice-header parse at the second buffer the engine survives;
 * when it reaches the block it dies.
 *
 * The bounds are not invented. They are the vendor HAL's own static
 * per-chip/per-codec table (libvpud_vcodec.so `rVdecHWCabTbl`, read by
 * eVDecDrvInit, mt8365 selects block 4), whose entry layout is
 * [min_w, min_h, max_w, max_h, bit_depth_luma, bit_depth_chroma, level].
 * The vendor stack does not enforce its own table for H.264 -- it accepted
 * this stream and hung too -- so this gate is ours to write, not because the
 * vendor got it right but because nobody did.
 *
 * NOT every declared column is enforced, and that is deliberate. A bound the
 * silicon is measured to EXCEED is not a bound, and enforcing it is a pure
 * regression with no wedge to show for it:
 *
 *   - min 64x64 is NOT enforced. The same table declares it, but 60 staged VP9
 *     vectors sit below 64x64 on this SoC and all 60 decode correctly today
 *     (19.7 % of that suite). The floor is demonstrably not binding.
 *   - level 42 is NOT enforced. No staged vector in either H.264 suite exceeds
 *     it, so the arm has never been shown to separate anything; it would be a
 *     refusal path with zero measured benefit.
 *   - max 1920x1088 is not enforced HERE either. It is corrected on the
 *     ADVERTISING side (mtk_vcodec_add_formats) so ENUM_FRAMESIZES stops
 *     claiming 4096x2304, but no stream is refused on geometry: whether the
 *     upper bound is a wedge axis is open and unmeasured, and inventing a
 *     refusal for it would narrow the driver on a guess.
 *
 * What IS enforced is bit depth -- the demonstrated axis -- and
 * chroma_format_idc > 1, which is measured free (0 of 204 staged H.264 vectors
 * that pass today are refused by it) and removes 21 hardware decode watchdogs
 * per JVT-FR-EXT run, each of which is a draw against the same wedge.
 */
struct mtk_vdec_cap_bound {
	u32 max_width;
	u32 max_height;
	u8 max_bit_depth;
};

/*
 * Default ON. The knob exists so the guard can be measured against a paired
 * control on ONE boot -- writable at runtime, read per S_EXT_CTRLS, so a
 * conformance suite can be scored both ways without a rebuild or a reboot.
 * Setting it to 0 restores the pre-gate behaviour, which is to hand the block
 * a program it has declared it cannot execute.
 */
static int mt8365_h264_capgate = 1;
module_param(mt8365_h264_capgate, int, 0644);
MODULE_PARM_DESC(mt8365_h264_capgate,
		 "MT8365: refuse an H.264 sequence outside the block's declared capability (default 1)");

/*
 * rVdecHWCabTbl block 4, codec id 6 (H.264): 64, 64, 1920, 1088, 8, 8, 42.
 * Only the columns this driver enforces are carried; see the block comment
 * above for why min_w/min_h and level are read and deliberately not enforced.
 */
static const struct mtk_vdec_cap_bound mt8365_h264_cap = {
	.max_width	= 1920,
	.max_height	= 1088,
	.max_bit_depth	= 8,
};

/*
 * Refuse an H.264 sequence the MT8365 VDEC has not declared it can decode.
 *
 * Scoped to MT8365 deliberately. The capability table above was read out of
 * the vendor HAL for THIS chip block; there is no equivalent reading for the
 * other supported SoCs and extrapolating one would narrow what those accept on
 * a guess. That includes the 10-bit fall-through below, which is a latent bug
 * on every SoC with no 10-bit capture format but is only fixed here, where it
 * has been measured.
 *
 * chroma_format_idc has no column in the table -- the table has no chroma
 * field at all. The 4:2:0-only bound comes from the HAL's complete decode
 * output-format set (three 4:2:0 formats; zero 422/YUY2/UYVY/NV16 anywhere in
 * the binary). The test is `> 1`, not `!= 1`, because monochrome
 * (chroma_format_idc == 0) is a real decode path on this backend.
 */
static int mtk_vdec_mt8365_check_h264_sps(struct mtk_vcodec_dec_ctx *ctx,
					  const struct v4l2_ctrl_h264_sps *sps)
{
	const struct mtk_vdec_cap_bound *cap = &mt8365_h264_cap;
	u32 bit_depth_luma = sps->bit_depth_luma_minus8 + 8;
	u32 bit_depth_chroma = sps->bit_depth_chroma_minus8 + 8;

	if (bit_depth_luma > cap->max_bit_depth ||
	    bit_depth_chroma > cap->max_bit_depth) {
		mtk_v4l2_vdec_err(ctx,
				  "H264 SPS refused: bit depth %u/%u exceeds the declared %u/%u",
				  bit_depth_luma, bit_depth_chroma,
				  cap->max_bit_depth, cap->max_bit_depth);
		return -EINVAL;
	}

	if (sps->chroma_format_idc > 1) {
		mtk_v4l2_vdec_err(ctx,
				  "H264 SPS refused: chroma_format_idc %u, only 4:2:0 and monochrome are decodable",
				  sps->chroma_format_idc);
		return -EINVAL;
	}

	return 0;
}

/*
 * Return a decoded capture buffer and drop the frame's hold on its request
 * (7.4's request refcount: the request completes when the last holder goes).
 */
void mtk_vdec_stateless_cap_finish(struct mtk_vcodec_dec_ctx *ctx,
				   struct vb2_v4l2_buffer *dst_buf,
				   struct media_request *mreq, bool error)
{
	if (dst_buf)
		v4l2_m2m_buf_done(dst_buf, error ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	else
		mtk_v4l2_vdec_err(ctx, "dst buffer is NULL");
	kref_put(&req_to_dec_req(mreq)->refcount, mtk_vcodec_dec_request_release);
}

/*
 * Drop the frame's hold on its request without returning a capture buffer:
 * a first field whose OUTPUT buffer held CAPTURE for the second field.
 */
void mtk_vdec_stateless_req_finish(struct media_request *mreq)
{
	kref_put(&req_to_dec_req(mreq)->refcount, mtk_vcodec_dec_request_release);
}

static void mtk_vdec_stateless_cap_to_disp(struct mtk_vcodec_dec_ctx *ctx, int error,
					   struct media_request *mreq)
{
	struct vb2_v4l2_buffer *dst_buf;

	/*
	 * Linear capture: the frame is in the shadow; MDP3 writes the client's
	 * buffer, applying the film grain of this frame's request. The
	 * conversion finishes the buffer and the request from its callback, so
	 * the next frame decodes while it runs.
	 */
	if (!error && ctx->cap_linear) {
		dst_buf = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
		if (dst_buf && !mtk_vdec_linear_convert(ctx, dst_buf, mreq))
			return;
		mtk_vdec_stateless_cap_finish(ctx, dst_buf, mreq, true);
		return;
	}

	dst_buf = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
	mtk_vdec_stateless_cap_finish(ctx, dst_buf, mreq, error);
}

static struct vdec_fb *vdec_get_cap_buffer(struct mtk_vcodec_dec_ctx *ctx)
{
	struct mtk_video_dec_buf *framebuf;
	struct vb2_v4l2_buffer *vb2_v4l2;
	struct vb2_buffer *dst_buf;
	struct vdec_fb *pfb;

	vb2_v4l2 = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	if (!vb2_v4l2) {
		mtk_v4l2_vdec_dbg(1, ctx, "[%d] dst_buf empty!!", ctx->id);
		return NULL;
	}

	dst_buf = &vb2_v4l2->vb2_buf;
	framebuf = container_of(vb2_v4l2, struct mtk_video_dec_buf, m2m_buf.vb);

	pfb = &framebuf->frame_buffer;
	/* Linear capture: the hardware writes the shadow, which has no CPU mapping here. */
	pfb->base_y.va = ctx->cap_linear ? NULL : vb2_plane_vaddr(dst_buf, 0);
	pfb->base_y.dma_addr = mtk_vdec_cap_plane_addr(dst_buf, 0);
	pfb->base_y.size = ctx->q_data[MTK_Q_DATA_DST].sizeimage[0];

	if (ctx->q_data[MTK_Q_DATA_DST].fmt->num_planes == 2) {
		pfb->base_c.va = ctx->cap_linear ? NULL : vb2_plane_vaddr(dst_buf, 1);
		pfb->base_c.dma_addr = mtk_vdec_cap_plane_addr(dst_buf, 1);
		pfb->base_c.size = ctx->q_data[MTK_Q_DATA_DST].sizeimage[1];
	}
	mtk_v4l2_vdec_dbg(1, ctx,
			  "id=%d Framebuf pfb=%p VA=%p Y/C_DMA=%pad_%pad Sz=%zx frame_count = %d",
			  dst_buf->index, pfb, pfb->base_y.va, &pfb->base_y.dma_addr,
			  &pfb->base_c.dma_addr, pfb->base_y.size, ctx->decoded_frame_cnt);

	return pfb;
}

static void vb2ops_vdec_buf_request_complete(struct vb2_buffer *vb)
{
	struct mtk_vcodec_dec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_hdl);
	media_request_manual_complete(vb->req_obj.req);
}

/*
 * Finish a job whose CAPTURE the job itself does not return: the LAT path,
 * where the core stage returns it later, and the no-buffer exits. With the
 * OUTPUT queue advertising the hold (an H.264 field pair on a LAT firmware
 * that reads fields, mtk_vdec_update_hold_capture_buf()), the core stage
 * returns CAPTURE or keeps it for the pair's second field.
 */
static void mtk_vdec_job_finish(struct mtk_vcodec_dec_ctx *ctx)
{
	if (ctx->m2m_ctx->out_q_ctx.q.subsystem_flags &
	    VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF)
		v4l2_m2m_job_finish_capture_later(ctx->dev->m2m_dev_dec, ctx->m2m_ctx);
	else
		v4l2_m2m_job_finish(ctx->dev->m2m_dev_dec, ctx->m2m_ctx);
}

static void mtk_vdec_worker(struct work_struct *work)
{
	struct mtk_vcodec_dec_ctx *ctx =
		container_of(work, struct mtk_vcodec_dec_ctx, decode_work);
	struct mtk_vcodec_dec_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *vb2_v4l2_src;
	struct vb2_buffer *vb2_src;
	struct mtk_vcodec_mem *bs_src;
	struct mtk_video_dec_buf *dec_buf_src;
	struct media_request *mreq;
	struct mtk_vcodec_dec_request *req;
	enum vb2_buffer_state buf_state;
	bool res_chg = false;
	int ret;

	vb2_v4l2_src = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!vb2_v4l2_src) {
		mtk_vdec_job_finish(ctx);
		mtk_v4l2_vdec_dbg(1, ctx, "[%d] no available source buffer", ctx->id);
		return;
	}

	vb2_src = &vb2_v4l2_src->vb2_buf;
	dec_buf_src = container_of(vb2_v4l2_src, struct mtk_video_dec_buf,
				   m2m_buf.vb);
	bs_src = &dec_buf_src->bs_buffer;

	mtk_v4l2_vdec_dbg(3, ctx, "[%d] (%d) id=%d, vb=%p", ctx->id,
			  vb2_src->vb2_queue->type, vb2_src->index, vb2_src);

	bs_src->va = vb2_plane_vaddr(vb2_src, 0);
	bs_src->dma_addr = vb2_dma_contig_plane_dma_addr(vb2_src, 0);
	bs_src->size = (size_t)vb2_src->planes[0].bytesused;
	if (!bs_src->va) {
		mtk_vdec_job_finish(ctx);
		mtk_v4l2_vdec_err(ctx, "[%d] id=%d source buffer is NULL", ctx->id,
				  vb2_src->index);
		return;
	}

	mtk_v4l2_vdec_dbg(3, ctx, "[%d] Bitstream VA=%p DMA=%pad Size=%zx vb=%p",
			  ctx->id, bs_src->va, &bs_src->dma_addr, bs_src->size, vb2_src);
	/* Apply request controls. */
	mreq = vb2_src->req_obj.req;
	if (WARN_ON(!mreq)) {
		mtk_vdec_job_finish(ctx);
		mtk_v4l2_vdec_err(ctx, "vb2 buffer media request is NULL");
		return;
	}

	v4l2_ctrl_request_setup(mreq, &ctx->ctrl_hdl);

	/* Keep a reference so that if the processing completes before this function
	 * ends, we won't accidently update a freshly queued request.
	 */
	req = req_to_dec_req(mreq);
	kref_get(&req->refcount);

	ret = vdec_if_decode(ctx, bs_src, NULL, &res_chg);
	if (ret == -EAGAIN)
		goto done;

	if (ret) {
		mtk_v4l2_vdec_err(ctx,
				  "[%d] decode src_buf[%d] sz=0x%zx pts=%llu ret=%d res_chg=%d",
				  ctx->id, vb2_src->index, bs_src->size,
				  vb2_src->timestamp, ret, res_chg);
		if (ret == -EIO) {
			mutex_lock(&ctx->lock);
			dec_buf_src->error = true;
			mutex_unlock(&ctx->lock);
		}

		buf_state = VB2_BUF_STATE_ERROR;
	} else {
		buf_state = VB2_BUF_STATE_DONE;
	}

	v4l2_ctrl_request_complete(mreq, &ctx->ctrl_hdl);

	/*
	 * A single-core H.264 / MPEG-2 slice context advertises the capture
	 * hold (mtk_vdec_update_hold_capture_buf(): field pictures pair into
	 * one CAPTURE buffer). The core honours the hold, and accepts the job
	 * end, only through v4l2_m2m_buf_done_and_job_finish(): it keeps a held
	 * CAPTURE buffer queued for the next field and returns it otherwise;
	 * plain v4l2_m2m_job_finish() WARNs on every such job. Then drop this
	 * frame's hold on its request (what cap_to_disp's cap_finish does)
	 * and the worker's own, after the buffers are done. Linear capture
	 * finishes CAPTURE from the MDP3 callback, so it keeps the path below.
	 * A LAT context with the hold (H.264 on a firmware that reads fields)
	 * writes CAPTURE in its core stage, after this job: it takes the path
	 * below, and the core stage keeps or returns CAPTURE.
	 */
	if (!IS_VDEC_LAT_ARCH(dev->vdec_pdata->hw_arch) && !ctx->cap_linear &&
	    (v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)->subsystem_flags &
	     VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF)) {
		v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx, buf_state);
		kref_put(&req->refcount, mtk_vcodec_dec_request_release);
		kref_put(&req->refcount, mtk_vcodec_dec_request_release);
		return;
	}

	v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
	v4l2_m2m_buf_done(vb2_v4l2_src, buf_state);

	if (ret || !IS_VDEC_LAT_ARCH(dev->vdec_pdata->hw_arch) ||
	    ctx->current_codec == V4L2_PIX_FMT_VP8_FRAME)
		mtk_vdec_stateless_cap_to_disp(ctx, ret, mreq);

done:
	kref_put(&req->refcount, mtk_vcodec_dec_request_release);
	mtk_vdec_job_finish(ctx);
}

static void vb2ops_vdec_stateless_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_vcodec_dec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vb2_v4l2 = to_vb2_v4l2_buffer(vb);

	mtk_v4l2_vdec_dbg(3, ctx, "[%d] (%d) id=%d, vb=%p", ctx->id, vb->vb2_queue->type,
			  vb->index, vb);

	mutex_lock(&ctx->lock);
	v4l2_m2m_buf_queue(ctx->m2m_ctx, vb2_v4l2);
	mutex_unlock(&ctx->lock);
	if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return;

	/* If an OUTPUT buffer, we may need to update the state */
	if (ctx->state == MTK_STATE_INIT) {
		ctx->state = MTK_STATE_HEADER;
		mtk_v4l2_vdec_dbg(1, ctx, "Init driver from init to header.");
	} else {
		mtk_v4l2_vdec_dbg(3, ctx, "[%d] already init driver %d", ctx->id, ctx->state);
	}
}

static int mtk_vdec_flush_decoder(struct mtk_vcodec_dec_ctx *ctx)
{
	bool res_chg;

	return vdec_if_decode(ctx, NULL, NULL, &res_chg);
}

static int mtk_vcodec_get_pic_info(struct mtk_vcodec_dec_ctx *ctx)
{
	struct mtk_q_data *q_data;
	int ret = 0;

	q_data = &ctx->q_data[MTK_Q_DATA_DST];
	if (q_data->fmt->num_planes == 1) {
		mtk_v4l2_vdec_err(ctx, "[%d]Error!! 10bit mode not support one plane", ctx->id);
		return -EINVAL;
	}

	ctx->capture_fourcc = q_data->fmt->fourcc;
	ret = vdec_if_get_param(ctx, GET_PARAM_PIC_INFO, &ctx->picinfo);
	if (ret) {
		mtk_v4l2_vdec_err(ctx, "[%d]Error!! Get GET_PARAM_PICTURE_INFO Fail", ctx->id);
		return ret;
	}

	ctx->last_decoded_picinfo = ctx->picinfo;

	q_data->sizeimage[0] = ctx->picinfo.fb_sz[0];
	q_data->bytesperline[0] = ctx->picinfo.buf_w * 5 / 4;

	q_data->sizeimage[1] = ctx->picinfo.fb_sz[1];
	q_data->bytesperline[1] = ctx->picinfo.buf_w * 5 / 4;

	q_data->coded_width = ctx->picinfo.buf_w;
	q_data->coded_height = ctx->picinfo.buf_h;
	mtk_v4l2_vdec_dbg(1, ctx, "[%d] wxh=%dx%d pic wxh=%dx%d sz[0]=0x%x sz[1]=0x%x",
			  ctx->id, ctx->picinfo.buf_w, ctx->picinfo.buf_h,
			  ctx->picinfo.pic_w, ctx->picinfo.pic_h,
			  q_data->sizeimage[0], q_data->sizeimage[1]);

	return ret;
}

/*
 * An AV1 sequence with film grain on MT8195: make linear capture (NV12 for
 * 8 bits, P010 for 10) the capture format -- the one G_FMT reports after the
 * sequence header -- and stop offering the block format (MM21 / MT2110T,
 * mtk_vdec_get_cap_fmt), because only linear capture carries the grain.
 * GStreamer, for one, ranks the block format above the linear one whatever
 * the driver prefers, so offering both would hand it grain-free frames. Not
 * while capture buffers exist; a client may still S_FMT the block format
 * (grain-free). If MDP3 cannot be attached, the block format stays.
 * Sequences without grain keep the block format.
 */
static void mtk_vdec_prefer_linear(struct mtk_vcodec_dec_ctx *ctx)
{
	const struct mtk_vcodec_dec_pdata *dec_pdata = ctx->dev->vdec_pdata;
	u32 fourcc = ctx->is_10bit_bitstream ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
	int i;

	if (!mtk_vdec_linear_allowed(ctx) || ctx->cap_linear ||
	    vb2_is_busy(&ctx->m2m_ctx->cap_q_ctx.q))
		return;
	for (i = 0; i < *dec_pdata->num_formats; i++) {
		const struct mtk_video_fmt *fmt = &dec_pdata->vdec_formats[i];

		if (fmt->fourcc != fourcc)
			continue;
		if (!mtk_vdec_linear_select(ctx, true)) {
			struct mtk_q_data *q = &ctx->q_data[MTK_Q_DATA_DST];

			q->fmt = fmt;
			ctx->capture_fourcc = fmt->fourcc;
			/*
			 * Sized as S_FMT sizes a single-plane capture: a client
			 * that takes the current format does not S_FMT it, and
			 * allocates what G_FMT reports.
			 */
			if (fourcc == V4L2_PIX_FMT_P010) {
				mtk_vdec_linear_size_p010(ctx);
			} else {
				q->sizeimage[0] = ctx->picinfo.fb_sz[0] +
						  ctx->picinfo.fb_sz[1];
				q->bytesperline[0] = ctx->picinfo.buf_w;
			}
		}
		return;
	}
}

static int mtk_vdec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_vcodec_dec_ctx *ctx = ctrl_to_dec_ctx(ctrl);
	struct v4l2_ctrl_h264_sps *h264;
	struct v4l2_ctrl_hevc_sps *h265;
	struct v4l2_ctrl_vp9_frame *frame;
	struct v4l2_ctrl_av1_sequence *seq;
	struct v4l2_ctrl *hdr_ctrl;
	const struct mtk_vcodec_dec_pdata *dec_pdata = ctx->dev->vdec_pdata;
	const struct mtk_video_fmt *fmt;
	int i = 0, ret = 0;

	hdr_ctrl = ctrl;
	if (!hdr_ctrl || !hdr_ctrl->p_new.p)
		return -EINVAL;

	switch (hdr_ctrl->id) {
	case V4L2_CID_STATELESS_H264_SPS:
		h264 = (struct v4l2_ctrl_h264_sps *)hdr_ctrl->p_new.p;

		/*
		 * The capability gate, and the only point in the pipeline that
		 * is unambiguously before the first hardware kick. Userspace
		 * writes this control from its new_sequence() handler, i.e.
		 * once the sequence header is parsed and before any OUTPUT
		 * buffer is queued, so an -EINVAL here comes back as a failed
		 * VIDIOC_S_EXT_CTRLS and the block is never programmed.
		 */
		if (ctx->dev->chip_name == MTK_VDEC_MT8365 &&
		    mt8365_h264_capgate) {
			ret = mtk_vdec_mt8365_check_h264_sps(ctx, h264);
			if (ret)
				return ret;
		}

		/*
		 * 8/8 and 10/10 are the decodable depth pairs; any other pair,
		 * including one with a single 8-bit component, is refused here
		 * rather than decoded onto buffers sized for the other depth.
		 */
		if (h264->bit_depth_chroma_minus8 == 2 && h264->bit_depth_luma_minus8 == 2) {
			ctx->is_10bit_bitstream = true;
		} else if (h264->bit_depth_chroma_minus8 != 0 ||
			   h264->bit_depth_luma_minus8 != 0) {
			mtk_v4l2_vdec_err(ctx, "H264: chroma_minus8:%d, luma_minus8:%d",
					  h264->bit_depth_chroma_minus8,
					  h264->bit_depth_luma_minus8);
			return -EINVAL;
		}
		break;
	case V4L2_CID_STATELESS_HEVC_SPS:
		h265 = (struct v4l2_ctrl_hevc_sps *)hdr_ctrl->p_new.p;

		if (h265->bit_depth_chroma_minus8 == 2 && h265->bit_depth_luma_minus8 == 2) {
			ctx->is_10bit_bitstream = true;
		} else if (h265->bit_depth_chroma_minus8 != 0 ||
			   h265->bit_depth_luma_minus8 != 0) {
			mtk_v4l2_vdec_err(ctx, "HEVC: chroma_minus8:%d, luma_minus8:%d",
					  h265->bit_depth_chroma_minus8,
					  h265->bit_depth_luma_minus8);
			return -EINVAL;
		}
		break;
	case V4L2_CID_STATELESS_VP9_FRAME:
		frame = (struct v4l2_ctrl_vp9_frame *)hdr_ctrl->p_new.p;

		if (frame->bit_depth == 10) {
			ctx->is_10bit_bitstream = true;
		} else if (frame->bit_depth != 8) {
			mtk_v4l2_vdec_err(ctx, "VP9: bit_depth:%d", frame->bit_depth);
			return -EINVAL;
		}

		if (!(frame->flags & V4L2_VP9_FRAME_FLAG_X_SUBSAMPLING) ||
		    !(frame->flags & V4L2_VP9_FRAME_FLAG_Y_SUBSAMPLING)) {
			mtk_v4l2_vdec_err(ctx, "VP9: only 420 subsampling is supported");
			return -EINVAL;
		}
		break;
	case V4L2_CID_STATELESS_AV1_SEQUENCE:
		seq = (struct v4l2_ctrl_av1_sequence *)hdr_ctrl->p_new.p;

		if (seq->bit_depth == 10) {
			ctx->is_10bit_bitstream = true;
		} else if (seq->bit_depth != 8) {
			mtk_v4l2_vdec_err(ctx, "AV1: bit_depth:%d", seq->bit_depth);
			return -EINVAL;
		}
		ctx->av1_grain_present = seq->flags &
			V4L2_AV1_SEQUENCE_FLAG_FILM_GRAIN_PARAMS_PRESENT;
		/* 10-bit: below, once the MT2110T geometry is known */
		if (ctx->av1_grain_present && !ctx->is_10bit_bitstream)
			mtk_vdec_prefer_linear(ctx);
		break;
	default:
		mtk_v4l2_vdec_dbg(3, ctx, "Not supported to set ctrl id: 0x%x\n", hdr_ctrl->id);
		return ret;
	}

	if (!ctx->is_10bit_bitstream)
		return ret;

	/*
	 * 10-bit capture defaults to the MT2110 block format; a client may then
	 * S_FMT P010 (linear, through MDP3). Never while capture buffers exist
	 * (a bit-depth change reallocates), and a P010 capture that is already
	 * allocated keeps its format: the control comes with every AV1 request.
	 */
	if (!vb2_is_busy(&ctx->m2m_ctx->cap_q_ctx.q))
		mtk_vdec_linear_select(ctx, false);
	if (ctx->cap_linear)
		return ret;
	for (i = 0; i < *dec_pdata->num_formats; i++) {
		fmt = &dec_pdata->vdec_formats[i];
		if (fmt->fourcc == V4L2_PIX_FMT_MT2110R &&
		    hdr_ctrl->id == V4L2_CID_STATELESS_H264_SPS) {
			ctx->q_data[MTK_Q_DATA_DST].fmt = fmt;
			break;
		}

		if (fmt->fourcc == V4L2_PIX_FMT_MT2110T &&
		    (hdr_ctrl->id == V4L2_CID_STATELESS_HEVC_SPS ||
		    hdr_ctrl->id == V4L2_CID_STATELESS_VP9_FRAME ||
		    hdr_ctrl->id == V4L2_CID_STATELESS_AV1_SEQUENCE)) {
			ctx->q_data[MTK_Q_DATA_DST].fmt = fmt;
			break;
		}
	}
	ret = mtk_vcodec_get_pic_info(ctx);
	if (!ret && hdr_ctrl->id == V4L2_CID_STATELESS_AV1_SEQUENCE &&
	    ctx->av1_grain_present)
		mtk_vdec_prefer_linear(ctx);

	return ret;
}

static const struct v4l2_ctrl_ops mtk_vcodec_dec_ctrl_ops = {
	.s_ctrl = mtk_vdec_s_ctrl,
};

static void mtk_vcodec_dec_fill_h264_level(struct v4l2_ctrl_config *cfg,
					   struct mtk_vcodec_dec_ctx *ctx)
{
	switch (ctx->dev->chip_name) {
	case MTK_VDEC_MT8192:
	case MTK_VDEC_MT8188:
	case MTK_VDEC_MT8189:
		cfg->max = V4L2_MPEG_VIDEO_H264_LEVEL_5_2;
		break;
	case MTK_VDEC_MT8195:
	case MTK_VDEC_MT8196:
		cfg->max = V4L2_MPEG_VIDEO_H264_LEVEL_6_0;
		break;
	case MTK_VDEC_MT8183:
	case MTK_VDEC_MT8186:
		cfg->max = V4L2_MPEG_VIDEO_H264_LEVEL_4_2;
		break;
	default:
		cfg->max = V4L2_MPEG_VIDEO_H264_LEVEL_4_1;
		break;
	}
}

static void mtk_vcodec_dec_fill_h264_profile(struct v4l2_ctrl_config *cfg,
					     struct mtk_vcodec_dec_ctx *ctx)
{
	switch (ctx->dev->chip_name) {
	case MTK_VDEC_MT8188:
	case MTK_VDEC_MT8189:
	case MTK_VDEC_MT8195:
	case MTK_VDEC_MT8196:
		cfg->max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_10;
		break;
	default:
		cfg->max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH;
		break;
	}
}

static void mtk_vcodec_dec_fill_h265_level(struct v4l2_ctrl_config *cfg,
					   struct mtk_vcodec_dec_ctx *ctx)
{
	switch (ctx->dev->chip_name) {
	case MTK_VDEC_MT8188:
		cfg->max = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1;
		break;
	case MTK_VDEC_MT8195:
	case MTK_VDEC_MT8196:
		cfg->max = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_2;
		break;
	default:
		cfg->max = V4L2_MPEG_VIDEO_HEVC_LEVEL_4;
		break;
	}
}

static void mtk_vcodec_dec_fill_h265_profile(struct v4l2_ctrl_config *cfg,
					     struct mtk_vcodec_dec_ctx *ctx)
{
	switch (ctx->dev->chip_name) {
	case MTK_VDEC_MT8188:
	case MTK_VDEC_MT8195:
		cfg->max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10;
		break;
	default:
		cfg->max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE;
		break;
	}
}

static void mtk_vcodec_dec_fill_vp9_level(struct v4l2_ctrl_config *cfg,
					  struct mtk_vcodec_dec_ctx *ctx)
{
	switch (ctx->dev->chip_name) {
	case MTK_VDEC_MT8192:
	case MTK_VDEC_MT8188:
		cfg->max = V4L2_MPEG_VIDEO_VP9_LEVEL_5_1;
		break;
	case MTK_VDEC_MT8189:
	case MTK_VDEC_MT8195:
	case MTK_VDEC_MT8196:
		cfg->max = V4L2_MPEG_VIDEO_VP9_LEVEL_5_2;
		break;
	case MTK_VDEC_MT8186:
		cfg->max = V4L2_MPEG_VIDEO_VP9_LEVEL_4_1;
		break;
	default:
		cfg->max = V4L2_MPEG_VIDEO_VP9_LEVEL_4_0;
		break;
	}
}

static void mtk_vcodec_dec_fill_vp9_profile(struct v4l2_ctrl_config *cfg,
					    struct mtk_vcodec_dec_ctx *ctx)
{
	switch (ctx->dev->chip_name) {
	case MTK_VDEC_MT8188:
	case MTK_VDEC_MT8189:
	case MTK_VDEC_MT8195:
		cfg->max = V4L2_MPEG_VIDEO_VP9_PROFILE_2;
		break;
	default:
		cfg->max = V4L2_MPEG_VIDEO_VP9_PROFILE_1;
		break;
	}
}

static void mtk_vcodec_dec_reset_controls(struct v4l2_ctrl_config *cfg,
					  struct mtk_vcodec_dec_ctx *ctx)
{
	switch (cfg->id) {
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		mtk_vcodec_dec_fill_h264_level(cfg, ctx);
		mtk_v4l2_vdec_dbg(3, ctx, "h264 supported level: %lld %lld", cfg->max, cfg->def);
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_LEVEL:
		mtk_vcodec_dec_fill_h265_level(cfg, ctx);
		mtk_v4l2_vdec_dbg(3, ctx, "h265 supported level: %lld %lld", cfg->max, cfg->def);
		break;
	case V4L2_CID_MPEG_VIDEO_VP9_LEVEL:
		mtk_vcodec_dec_fill_vp9_level(cfg, ctx);
		mtk_v4l2_vdec_dbg(3, ctx, "vp9 supported level: %lld %lld", cfg->max, cfg->def);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		mtk_vcodec_dec_fill_h264_profile(cfg, ctx);
		mtk_v4l2_vdec_dbg(3, ctx, "h264 supported profile: %lld %lld", cfg->max,
				  cfg->menu_skip_mask);
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_PROFILE:
		mtk_vcodec_dec_fill_h265_profile(cfg, ctx);
		mtk_v4l2_vdec_dbg(3, ctx, "h265 supported profile: %lld %lld", cfg->max,
				  cfg->menu_skip_mask);
		break;
	case V4L2_CID_MPEG_VIDEO_VP9_PROFILE:
		mtk_vcodec_dec_fill_vp9_profile(cfg, ctx);
		mtk_v4l2_vdec_dbg(3, ctx, "vp9 supported profile: %lld %lld", cfg->max,
				  cfg->menu_skip_mask);
		break;
	default:
		break;
	}
}

static int mtk_vcodec_dec_ctrls_setup(struct mtk_vcodec_dec_ctx *ctx)
{
	unsigned int i;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, NUM_CTRLS);
	if (ctx->ctrl_hdl.error) {
		mtk_v4l2_vdec_err(ctx, "v4l2_ctrl_handler_init failed\n");
		return ctx->ctrl_hdl.error;
	}

	for (i = 0; i < NUM_CTRLS; i++) {
		struct v4l2_ctrl_config cfg = mtk_stateless_controls[i].cfg;

		if (mtk_stateless_controls[i].not_on_lat &&
		    IS_VDEC_LAT_ARCH(ctx->dev->vdec_pdata->hw_arch))
			continue;
		if (mtk_stateless_controls[i].linear_only &&
		    !mtk_vdec_linear_chip(ctx->dev))
			continue;
		cfg.ops = &mtk_vcodec_dec_ctrl_ops;

		mtk_vcodec_dec_reset_controls(&cfg, ctx);
		v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &cfg, NULL);
		if (ctx->ctrl_hdl.error) {
			mtk_v4l2_vdec_err(ctx, "Adding control %d failed %d", i,
					  ctx->ctrl_hdl.error);
			return ctx->ctrl_hdl.error;
		}
	}

	v4l2_ctrl_handler_setup(&ctx->ctrl_hdl);

	return 0;
}

static struct media_request *fops_media_request_alloc(struct media_device *mdev)
{
	struct mtk_vcodec_dec_request *req;

	req = kzalloc_obj(*req);

	return &req->req;
}

static void fops_media_request_free(struct media_request *mreq)
{
	struct mtk_vcodec_dec_request *req = req_to_dec_req(mreq);

	kfree(req);
}

static int fops_media_request_validate(struct media_request *mreq)
{
	const unsigned int buffer_cnt = vb2_request_buffer_cnt(mreq);

	switch (buffer_cnt) {
	case 1:
		/* We expect exactly one buffer with the request */
		break;
	case 0:
		pr_debug(MTK_DBG_VCODEC_STR "No buffer provided with the request.");
		return -ENOENT;
	default:
		pr_debug(MTK_DBG_VCODEC_STR "Too many buffers (%d) provided with the request.",
			 buffer_cnt);
		return -EINVAL;
	}

	return vb2_request_validate(mreq);
}

static void fops_media_request_queue(struct media_request *mreq)
{
	struct mtk_vcodec_dec_request *req = req_to_dec_req(mreq);

	media_request_mark_manual_completion(mreq);
	kref_init(&req->refcount);
	v4l2_m2m_request_queue(mreq);
}

const struct media_device_ops mtk_vcodec_media_ops = {
	.req_alloc      = fops_media_request_alloc,
	.req_free      = fops_media_request_free,
	.req_validate	= fops_media_request_validate,
	.req_queue	= fops_media_request_queue,
};

static void mtk_vcodec_add_formats(unsigned int fourcc,
				   struct mtk_vcodec_dec_ctx *ctx)
{
	struct mtk_vcodec_dec_dev *dev = ctx->dev;
	const struct mtk_vcodec_dec_pdata *pdata = dev->vdec_pdata;
	int count_formats = *pdata->num_formats;

	switch (fourcc) {
	case V4L2_PIX_FMT_H264_SLICE:
	case V4L2_PIX_FMT_VP8_FRAME:
	case V4L2_PIX_FMT_VP9_FRAME:
	case V4L2_PIX_FMT_HEVC_SLICE:
	case V4L2_PIX_FMT_MPEG2_SLICE:
	case V4L2_PIX_FMT_AV1_FRAME:
		mtk_video_formats[count_formats].fourcc = fourcc;
		mtk_video_formats[count_formats].type = MTK_FMT_DEC;
		mtk_video_formats[count_formats].num_planes = 1;
		mtk_video_formats[count_formats].frmsize = stepwise_fhd;

		if (!(ctx->dev->dec_capability & VCODEC_CAPABILITY_4K_DISABLED) &&
		    fourcc != V4L2_PIX_FMT_VP8_FRAME &&
		    /* the mt8365 capability table declares MPEG-2 at
		     * 16x16 - 1920x1088; do not advertise past the silicon */
		    fourcc != V4L2_PIX_FMT_MPEG2_SLICE &&
		    /*
		     * Same for H.264: the mt8365 block declares 64x64 -
		     * 1920x1088 (rVdecHWCabTbl block 4, codec id 6), yet the
		     * 4K bump below advertised 4096x2304 for it. This is the
		     * declarative half of the capability gate in
		     * mtk_vdec_mt8365_check_h264_sps() -- ENUM_FRAMESIZES and
		     * TRY_FMT now agree with what the sequence gate enforces,
		     * instead of inviting a program the block cannot execute.
		     * Only H.264 is corrected here: it is the codec whose two
		     * conformance suites were re-scored to prove the change
		     * refuses nothing that decodes today. The other mt8365
		     * entries are declared 1920x1088 too and are still
		     * over-advertised; correcting them needs their own
		     * measurement.
		     */
		    !(ctx->dev->chip_name == MTK_VDEC_MT8365 &&
		      fourcc == V4L2_PIX_FMT_H264_SLICE)) {
			/*
			 * MT8195's HEVC and H.264 line buffer is 8192-wide
			 * (bisected, see VCODEC_DEC_8K_CODED_WIDTH); the 4K caps
			 * under-advertise those. VP9 and AV1, however, are limited
			 * to a 4096-px single tile column on this HW -- a wider
			 * frame needs multiple tile columns the decoder does not
			 * handle and HANGS (bisected: bit-exact at 4096, watchdog
			 * timeout at 4160+). So gate the 8K caps to MT8195 HEVC +
			 * H.264 only; VP9/AV1 (and all other chips) keep 4K.
			 */
			if (ctx->dev->chip_name == MTK_VDEC_MT8195 &&
			    (fourcc == V4L2_PIX_FMT_HEVC_SLICE ||
			     fourcc == V4L2_PIX_FMT_H264_SLICE)) {
				mtk_video_formats[count_formats].frmsize.max_width =
					VCODEC_DEC_8K_CODED_WIDTH;
				mtk_video_formats[count_formats].frmsize.max_height =
					VCODEC_DEC_8K_CODED_HEIGHT;
			} else {
				mtk_video_formats[count_formats].frmsize.max_width =
					VCODEC_DEC_4K_CODED_WIDTH;
				mtk_video_formats[count_formats].frmsize.max_height =
					VCODEC_DEC_4K_CODED_HEIGHT;
			}
		}
		break;
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_P010:
		mtk_video_formats[count_formats].fourcc = fourcc;
		mtk_video_formats[count_formats].type = MTK_FMT_FRAME;
		mtk_video_formats[count_formats].num_planes = 1;
		break;
	case V4L2_PIX_FMT_NV12M:
	case V4L2_PIX_FMT_MM21:
	case V4L2_PIX_FMT_MT21C:
	case V4L2_PIX_FMT_MT2110T:
	case V4L2_PIX_FMT_MT2110R:
		mtk_video_formats[count_formats].fourcc = fourcc;
		mtk_video_formats[count_formats].type = MTK_FMT_FRAME;
		mtk_video_formats[count_formats].num_planes = 2;
		break;
	default:
		mtk_v4l2_vdec_err(ctx, "Can not add unsupported format type");
		return;
	}

	num_formats++;
	mtk_v4l2_vdec_dbg(3, ctx, "num_formats: %d dec_capability: 0x%x",
			  count_formats, ctx->dev->dec_capability);
}

static void mtk_vcodec_get_supported_formats(struct mtk_vcodec_dec_ctx *ctx)
{
	int cap_format_count = 0, out_format_count = 0;

	if (num_formats)
		return;

	if (ctx->dev->dec_capability & MTK_VDEC_FORMAT_MT21C) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_MT21C, ctx);
		cap_format_count++;
	}
	if (ctx->dev->dec_capability & MTK_VDEC_IS_SUPPORT_10BIT) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_MT2110T, ctx);
		cap_format_count++;
		mtk_vcodec_add_formats(V4L2_PIX_FMT_MT2110R, ctx);
		cap_format_count++;
	}
	if (ctx->dev->dec_capability & MTK_VDEC_FORMAT_MM21) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_MM21, ctx);
		cap_format_count++;
	}
	if (ctx->dev->dec_capability & MTK_VDEC_FORMAT_H264_SLICE) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_H264_SLICE, ctx);
		out_format_count++;
	}
	if (ctx->dev->dec_capability & MTK_VDEC_FORMAT_VP8_FRAME) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_VP8_FRAME, ctx);
		out_format_count++;
	}
	if (ctx->dev->dec_capability & MTK_VDEC_FORMAT_VP9_FRAME) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_VP9_FRAME, ctx);
		out_format_count++;
	}
	if (ctx->dev->dec_capability & MTK_VDEC_FORMAT_MPEG2_SLICE) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_MPEG2_SLICE, ctx);
		out_format_count++;
	}
	if (ctx->dev->dec_capability & MTK_VDEC_FORMAT_HEVC_FRAME) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_HEVC_SLICE, ctx);
		out_format_count++;
	}
	if (ctx->dev->dec_capability & MTK_VDEC_FORMAT_AV1_FRAME) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_AV1_FRAME, ctx);
		out_format_count++;
	}

	if (cap_format_count)
		default_cap_format = mtk_video_formats[cap_format_count - 1];
	if (out_format_count)
		default_out_format =
			mtk_video_formats[cap_format_count + out_format_count - 1];

	/*
	 * Linear capture through MDP3 (mtk_vcodec_dec_linear.c), offered per
	 * context by mtk_vdec_linear_allowed(). Added last so it is never the
	 * default capture format and the index arithmetic above holds.
	 */
	if (IS_REACHABLE(CONFIG_VIDEO_MEDIATEK_MDP3) &&
	    (ctx->dev->chip_name == MTK_VDEC_MT8195 ||
	     ctx->dev->chip_name == MTK_VDEC_MT8188)) {
		mtk_vcodec_add_formats(V4L2_PIX_FMT_NV12, ctx);
		mtk_vcodec_add_formats(V4L2_PIX_FMT_NV12M, ctx);
		/* a 10-bit sequence's linear capture: MT2110T through MDP3 */
		if (ctx->dev->dec_capability & MTK_VDEC_IS_SUPPORT_10BIT)
			mtk_vcodec_add_formats(V4L2_PIX_FMT_P010, ctx);
	}
}

static void mtk_init_vdec_params(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vb2_queue *src_vq;

	src_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
				 V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	if (!ctx->dev->vdec_pdata->is_subdev_supported)
		ctx->dev->dec_capability |=
			MTK_VDEC_FORMAT_H264_SLICE | MTK_VDEC_FORMAT_MM21;
	/*
	 * MT8365 (no_firmware): the capability is static, not firmware-reported.
	 * The direct-register backends cover H.264 (vdec_h264_mt8365_if), VP8
	 * (vdec_vp8_mt8365_if) and VP9 keyframes (vdec_vp9_mt8365_if), so
	 * advertise VP80 and VP90 on OUTPUT too.
	 *
	 * HEVC (vdec_hevc_mt8365_if) is a FIRST-CUT backend whose register
	 * program is default-OFF (module parameter mt8365_hevc_arm): S265
	 * enumerates and negotiates, and the decode path returns -EIO without
	 * touching a register until the arm is set. Advertising it costs the
	 * other three codecs nothing -- the dispatch in vdec_drv_if.c is keyed
	 * on V4L2_PIX_FMT_HEVC_SLICE alone.
	 *
	 * MPEG-2 (vdec_mpeg2_mt8365_if) is the same shape: its register
	 * program is default-OFF behind mt8365_mpeg2_arm, MG2S enumerates and
	 * negotiates, and decode returns -EIO without touching a register
	 * until the arm is set.
	 */
	if (ctx->dev->vdec_pdata->no_firmware)
		ctx->dev->dec_capability |= MTK_VDEC_FORMAT_VP8_FRAME |
					    MTK_VDEC_FORMAT_VP9_FRAME |
					    MTK_VDEC_FORMAT_HEVC_FRAME |
					    MTK_VDEC_FORMAT_MPEG2_SLICE;
	mtk_vcodec_get_supported_formats(ctx);

	/* Support request api for output plane */
	src_vq->supports_requests = true;
	src_vq->requires_requests = true;
}

static int vb2ops_vdec_out_buf_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static const struct vb2_ops mtk_vdec_request_vb2_ops = {
	.queue_setup	= vb2ops_vdec_queue_setup,
	.start_streaming	= vb2ops_vdec_start_streaming,
	.stop_streaming	= vb2ops_vdec_stop_streaming,

	.buf_queue	= vb2ops_vdec_stateless_buf_queue,
	.buf_out_validate = vb2ops_vdec_out_buf_validate,
	.buf_init	= vb2ops_vdec_buf_init,
	.buf_cleanup	= vb2ops_vdec_buf_cleanup,
	.buf_prepare	= vb2ops_vdec_buf_prepare,
	.buf_finish	= vb2ops_vdec_buf_finish,
	.buf_request_complete = vb2ops_vdec_buf_request_complete,
};

const struct mtk_vcodec_dec_pdata mtk_vdec_8183_pdata = {
	.init_vdec_params = mtk_init_vdec_params,
	.ctrls_setup = mtk_vcodec_dec_ctrls_setup,
	.vdec_vb2_ops = &mtk_vdec_request_vb2_ops,
	.vdec_formats = mtk_video_formats,
	.num_formats = &num_formats,
	.default_out_fmt = &default_out_format,
	.default_cap_fmt = &default_cap_format,
	.uses_stateless_api = true,
	.worker = mtk_vdec_worker,
	.flush_decoder = mtk_vdec_flush_decoder,
	.cap_to_disp = mtk_vdec_stateless_cap_to_disp,
	.get_cap_buffer = vdec_get_cap_buffer,
	.is_subdev_supported = false,
	.hw_arch = MTK_VDEC_PURE_SINGLE_CORE,
};

/* This platform data is used for one lat and one core architecture. */
const struct mtk_vcodec_dec_pdata mtk_lat_sig_core_pdata = {
	.init_vdec_params = mtk_init_vdec_params,
	.ctrls_setup = mtk_vcodec_dec_ctrls_setup,
	.vdec_vb2_ops = &mtk_vdec_request_vb2_ops,
	.vdec_formats = mtk_video_formats,
	.num_formats = &num_formats,
	.default_out_fmt = &default_out_format,
	.default_cap_fmt = &default_cap_format,
	.uses_stateless_api = true,
	.worker = mtk_vdec_worker,
	.flush_decoder = mtk_vdec_flush_decoder,
	.cap_to_disp = mtk_vdec_stateless_cap_to_disp,
	.get_cap_buffer = vdec_get_cap_buffer,
	.is_subdev_supported = true,
	.hw_arch = MTK_VDEC_LAT_SINGLE_CORE,
};

const struct mtk_vcodec_dec_pdata mtk_vdec_single_core_pdata = {
	.init_vdec_params = mtk_init_vdec_params,
	.ctrls_setup = mtk_vcodec_dec_ctrls_setup,
	.vdec_vb2_ops = &mtk_vdec_request_vb2_ops,
	.vdec_formats = mtk_video_formats,
	.num_formats = &num_formats,
	.default_out_fmt = &default_out_format,
	.default_cap_fmt = &default_cap_format,
	.uses_stateless_api = true,
	.worker = mtk_vdec_worker,
	.flush_decoder = mtk_vdec_flush_decoder,
	.cap_to_disp = mtk_vdec_stateless_cap_to_disp,
	.get_cap_buffer = vdec_get_cap_buffer,
	.is_subdev_supported = true,
	.hw_arch = MTK_VDEC_PURE_SINGLE_CORE,
};

/*
 * MT8365 (Genio 350): single-core, NO SCP, NO codec firmware. The H.264 decode
 * is driven by direct register programming (vdec_h264_mt8365_if). no_firmware
 * makes the probe skip firmware select/load/capability (the capability is set
 * statically) and the dispatch select the direct-register backend.
 */
const struct mtk_vcodec_dec_pdata mtk_vdec_mt8365_pdata = {
	.init_vdec_params = mtk_init_vdec_params,
	.ctrls_setup = mtk_vcodec_dec_ctrls_setup,
	.vdec_vb2_ops = &mtk_vdec_request_vb2_ops,
	.vdec_formats = mtk_video_formats,
	.num_formats = &num_formats,
	.default_out_fmt = &default_out_format,
	.default_cap_fmt = &default_cap_format,
	.uses_stateless_api = true,
	.worker = mtk_vdec_worker,
	.flush_decoder = mtk_vdec_flush_decoder,
	.cap_to_disp = mtk_vdec_stateless_cap_to_disp,
	.get_cap_buffer = vdec_get_cap_buffer,
	.is_subdev_supported = false,
	.hw_arch = MTK_VDEC_PURE_SINGLE_CORE,
	.no_firmware = true,
};
