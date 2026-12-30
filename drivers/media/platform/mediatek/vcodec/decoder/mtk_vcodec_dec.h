/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: PC Chen <pc.chen@mediatek.com>
 *         Tiffany Lin <tiffany.lin@mediatek.com>
 */

#ifndef _MTK_VCODEC_DEC_H_
#define _MTK_VCODEC_DEC_H_

#include <media/videobuf2-core.h>
#include <media/v4l2-mem2mem.h>

#include "mtk_vcodec_dec_drv.h"

#define VCODEC_DEC_ALIGNED_64 64

/*
 * Buffers the CAPTURE queue may hold. A frame-threaded client (ffmpeg's
 * VA-API decode) keeps the frames of its previous surface pool while its
 * threads still reference them and allocates the next pool at a resolution
 * change, so two pools of buffers live at once; VB2_MAX_FRAME (32) runs out
 * there. rkvdec allows 64 for the same reason. Arrays a codec keys by
 * buffer index are sized by this.
 */
#define MTK_VDEC_MAX_CAPTURE_BUFS	64
#define VCODEC_CAPABILITY_4K_DISABLED	0x10
#define VCODEC_DEC_4K_CODED_WIDTH	4096U
#define VCODEC_DEC_4K_CODED_HEIGHT	2304U
/*
 * MT8195's HEVC and H.264 decode line buffer is 8192-wide, not 4K: bisected on
 * demo-mt8195 (per-codec PSNR sweep, 2026-06-10) -- HEVC + H.264 bit-exact up to
 * 8192 px wide (progressive corruption beyond), height bit-exact past 16320. The
 * shared 4K constants above under-advertised those, wrongly rejecting
 * >4K-in-one-dimension / 8K streams (and conformance vectors PICSIZE_C/D at
 * 4216 px). 8192 wide x 4352 tall covers 8K coded (7680x4352) + the recovered
 * conformance, kept near the bisected-decodable area (~33.6 Mpix at 8192x4096).
 * Applied ONLY to MT8195 HEVC + H.264 (see mtk_vcodec_dec_stateless.c): VP9 and
 * AV1 on this HW are 4096-px tile-column limited (hang beyond 4096), and other
 * chips are unbisected -- all keep the 4K caps.
 *
 * Do not raise the height on the strength of the untiled bisect: the height
 * bisect had no HEVC tiles. Conformance vector PICSIZE_A_Bossen (1056x8440,
 * four tile columns one 132-CTB tile row tall), admitted with an 8448 height,
 * makes the core's reconstruction writer (larb21 VDEC_PP_EXT) write past the
 * end of the Y plane -- an IOMMU fault only once it reaches an unmapped page,
 * with whatever is mapped before that overwritten -- then time out. A 2-tile
 * stream 66 CTBs tall (PICSIZE_C) decodes exactly. 4352 keeps tiled streams
 * at or below 68 CTB rows.
 */
#define VCODEC_DEC_8K_CODED_WIDTH	8192U
#define VCODEC_DEC_8K_CODED_HEIGHT	4352U
#define MTK_VDEC_MAX_W	2048U
#define MTK_VDEC_MAX_H	1088U
#define MTK_VDEC_MIN_W	64U
#define MTK_VDEC_MIN_H	64U

#define MTK_VDEC_IRQ_STATUS_DEC_SUCCESS        0x10000

/**
 * struct vdec_fb  - decoder frame buffer
 * @base_y	: Y plane memory info
 * @base_c	: C plane memory info
 * @status      : frame buffer status (vdec_fb_status)
 */
struct vdec_fb {
	struct mtk_vcodec_mem	base_y;
	struct mtk_vcodec_mem	base_c;
	unsigned int	status;
};

/**
 * struct mtk_video_dec_buf - Private data related to each VB2 buffer.
 * @m2m_buf:	M2M buffer
 * @used:	Capture buffer contain decoded frame data and keep in
 *			codec data structure
 * @queued_in_vb2:	Capture buffer is queue in vb2
 * @queued_in_v4l2:	Capture buffer is in v4l2 driver, but not in vb2
 *			queue yet
 * @error:		An unrecoverable error occurs on this buffer.
 * @frame_buffer:	Decode status, and buffer information of Capture buffer
 * @bs_buffer:	Output buffer info
 *
 * Note : These status information help us track and debug buffer state
 */
#define MTK_VDEC_SHADOW_PLANES	2

/**
 * struct mtk_vdec_shadow - the MM21 planes behind a linear capture buffer
 * @priv:	capture-queue mem_ops allocation of each plane (NULL: none)
 * @dma:	its dma address, for the decoder hardware
 * @dbuf:	its dma-buf, for MDP3
 * @cap_dbuf:	the client buffer's planes exported as dma-bufs (MMAP queues)
 * @n:		number of planes, the client format's (1: NV12, 2: NV12M)
 */
struct mtk_vdec_shadow {
	unsigned int n;
	void *priv[MTK_VDEC_SHADOW_PLANES];
	dma_addr_t dma[MTK_VDEC_SHADOW_PLANES];
	struct dma_buf *dbuf[MTK_VDEC_SHADOW_PLANES];
	struct dma_buf *cap_dbuf[MTK_VDEC_SHADOW_PLANES];
	/* the shadow's and the client's planes mapped for MDP3 once */
	struct mtk_mdp3_map *src_map[MTK_VDEC_SHADOW_PLANES];
	struct mtk_mdp3_map *dst_map[MTK_VDEC_SHADOW_PLANES];
};

struct mtk_video_dec_buf {
	struct v4l2_m2m_buffer	m2m_buf;

	bool	used;
	bool	queued_in_vb2;
	bool	queued_in_v4l2;
	bool	error;

	union {
		struct vdec_fb	frame_buffer;
		struct mtk_vcodec_mem	bs_buffer;
	};
	struct mtk_vdec_shadow	shadow;
};

extern const struct v4l2_ioctl_ops mtk_vdec_ioctl_ops;
extern const struct v4l2_m2m_ops mtk_vdec_m2m_ops;
extern const struct media_device_ops mtk_vcodec_media_ops;
extern const struct mtk_vcodec_dec_pdata mtk_vdec_8173_pdata;
extern const struct mtk_vcodec_dec_pdata mtk_vdec_8183_pdata;
extern const struct mtk_vcodec_dec_pdata mtk_lat_sig_core_pdata;
extern const struct mtk_vcodec_dec_pdata mtk_vdec_single_core_pdata;
extern const struct mtk_vcodec_dec_pdata mtk_vdec_mt8365_pdata;


/*
 * mtk_vdec_lock/mtk_vdec_unlock are for ctx instance to
 * get/release lock before/after access decoder hw.
 * mtk_vdec_lock get decoder hw lock and set curr_ctx
 * to ctx instance that get lock
 */
void mtk_vdec_unlock(struct mtk_vcodec_dec_ctx *ctx);
void mtk_vdec_lock(struct mtk_vcodec_dec_ctx *ctx);
int mtk_vcodec_dec_queue_init(void *priv, struct vb2_queue *src_vq,
			   struct vb2_queue *dst_vq);
void mtk_vcodec_dec_set_default_params(struct mtk_vcodec_dec_ctx *ctx);
void mtk_vcodec_dec_release(struct mtk_vcodec_dec_ctx *ctx);

/*
 * N45: audit + write-barrier for a bitstream submission on the MT8365
 * direct-register backends. Replaces the illegal
 * dma_sync_single_for_device(bs->dma_addr, bs->size) those backends used to
 * make -- see the block comment in mtk_vcodec_dec_drv.c.
 */
void mtk_vcodec_mt8365_bs_audit(struct mtk_vcodec_dec_ctx *ctx,
				dma_addr_t dma_addr, size_t len);

/*
 * VB2 ops
 */
int vb2ops_vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[]);
int vb2ops_vdec_buf_prepare(struct vb2_buffer *vb);
void vb2ops_vdec_buf_finish(struct vb2_buffer *vb);
int vb2ops_vdec_buf_init(struct vb2_buffer *vb);
void vb2ops_vdec_buf_cleanup(struct vb2_buffer *vb);
int vb2ops_vdec_start_streaming(struct vb2_queue *q, unsigned int count);
void vb2ops_vdec_stop_streaming(struct vb2_queue *q);

/* Linear (NV12M) capture through MDP3: mtk_vcodec_dec_linear.c */
bool mtk_vdec_is_linear_fourcc(u32 fourcc);
bool mtk_vdec_linear_chip(struct mtk_vcodec_dec_dev *dev);
bool mtk_vdec_linear_allowed(struct mtk_vcodec_dec_ctx *ctx);
bool mtk_vdec_linear_fourcc_ok(struct mtk_vcodec_dec_ctx *ctx, u32 fourcc);
void mtk_vdec_linear_size_p010(struct mtk_vcodec_dec_ctx *ctx);
int mtk_vdec_linear_select(struct mtk_vcodec_dec_ctx *ctx, bool on);
void mtk_vdec_linear_release(struct mtk_vcodec_dec_ctx *ctx);
int mtk_vdec_linear_buf_init(struct mtk_vcodec_dec_ctx *ctx, struct vb2_buffer *vb);
void mtk_vdec_linear_buf_cleanup(struct vb2_buffer *vb);
/*
 * Start the MDP3 pass of a capture buffer taken off the m2m queue. 0: the
 * pass completes @dst (DONE or ERROR) and @req's controls; negative: the
 * caller still owns both.
 */
int mtk_vdec_linear_convert(struct mtk_vcodec_dec_ctx *ctx, struct vb2_v4l2_buffer *dst,
			    struct media_request *req);
/* Wait until no MDP3 pass of @ctx is in flight. */
void mtk_vdec_linear_drain(struct mtk_vcodec_dec_ctx *ctx);
/* Return a decoded capture buffer and release the frame's request hold. */
void mtk_vdec_stateless_cap_finish(struct mtk_vcodec_dec_ctx *ctx,
				   struct vb2_v4l2_buffer *dst_buf,
				   struct media_request *mreq, bool error);
/* Release the frame's request hold, keeping CAPTURE queued (a held first field). */
void mtk_vdec_stateless_req_finish(struct media_request *mreq);
/* The address the decoder hardware uses for a capture plane (shadow or own). */
dma_addr_t mtk_vdec_cap_plane_addr(struct vb2_buffer *vb, unsigned int plane);
/*
 * A CPU pointer to the plane the decoder hardware writes (shadow or own), or
 * NULL when no CPU write to it can be made visible without cache maintenance
 * this driver does not own: only a coherent MMAP plane or a shadow of a
 * coherent queue (both mapped uncached) qualifies.
 */
void *mtk_vdec_cap_plane_uncached_vaddr(struct vb2_buffer *vb, unsigned int plane);
/*
 * Give a monochrome (4:0:0) frame its neutral chroma, 1 << (@bitdepth - 1), in
 * the block chroma plane of the capture buffer being decoded: @len bytes, in
 * plane 1, or at @single_off in plane 0 of a single-plane capture.
 */
void mtk_vdec_mono_chroma_fill(struct mtk_vcodec_dec_ctx *ctx, unsigned int bitdepth,
			       size_t single_off, size_t len);


#endif /* _MTK_VCODEC_DEC_H_ */
