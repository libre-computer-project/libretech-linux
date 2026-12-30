/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Rockchip VEPU540 and VEPU580 (RKVENC) stateless video encoder driver
 */

#ifndef RKVENC_H_
#define RKVENC_H_

#include <linux/clk.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-h264-enc.h>
#include <media/v4l2-hevc-enc.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-dma-contig.h>

#include "rkvenc-regs.h"

struct rkvenc_ctx;
struct rkvenc_core;

/**
 * struct rkvenc_aux_buf - driver-internal DMA buffer
 * @cpu: kernel address, or NULL when allocated without a kernel mapping
 * @dma: device address (IOVA in the shared IOMMU domain)
 * @size: size in bytes
 * @attrs: DMA attributes used for the allocation
 */
struct rkvenc_aux_buf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	unsigned long attrs;
};

/**
 * struct rkvenc_rec_buf - reconstructed / reference picture
 * @pixel: FBC header followed by the FBC body
 * @thumb: 1/4 x 1/4 down-scaled luma used by the coarse motion search
 * @colmv: collocated motion vectors (HEVC TMVP only)
 * @fbc_hdr_size: offset of the FBC body inside @pixel
 * @colmv_valid: the hardware stored the motion vectors of the picture in
 *		 @colmv (HEVC, inter pictures only)
 */
struct rkvenc_rec_buf {
	struct rkvenc_aux_buf pixel;
	struct rkvenc_aux_buf thumb;
	struct rkvenc_aux_buf colmv;
	size_t fbc_hdr_size;
	bool colmv_valid;
};

enum rkvenc_pnum {
	RKVENC_PNUM_P64,
	RKVENC_PNUM_P32,
	RKVENC_PNUM_P16,
	RKVENC_PNUM_P8,
	RKVENC_PNUM_I32,
	RKVENC_PNUM_I16,
	RKVENC_PNUM_I8,
	RKVENC_PNUM_I4,
	RKVENC_PNUM_COUNT,
};

/**
 * struct rkvenc_feedback - per-frame values read back from the status block
 * @pnum: number of inter (P64..P8) and intra (I32..I4) coded blocks per
 *	  block size, see &enum rkvenc_pnum
 * @qp_min: lowest QP of an 8x8 block, -1 when the histogram is empty
 * @qp_max: highest QP of an 8x8 block, -1 when the histogram is empty
 */
struct rkvenc_feedback {
	u32 int_sta;
	u64 bs_len;
	u64 sse;
	u32 qp_sum;
	u32 madi;
	u32 madp;
	u32 intra_blocks;
	u32 pnum[RKVENC_PNUM_COUNT];
	int qp_min;
	int qp_max;
	u32 cycles;
};

/**
 * struct rkvenc_run - state of one hardware job
 */
struct rkvenc_run {
	struct vb2_v4l2_buffer *src;
	struct vb2_v4l2_buffer *dst;
	/* Bytes written by software at the start of @dst (parameter sets). */
	unsigned int hdr_bytes;
	/* Hardware pass of the picture, counted from 0. */
	unsigned int pass;
	/* Status read-back of the finished passes, summed. */
	struct rkvenc_feedback fb;
};

/**
 * struct rkvenc_codec_ops - per-codec backend
 * @adjust_fmt: adjust the coded (CAPTURE) format
 * @start: called on STREAMON of both queues, allocates codec state
 * @stop: called on STREAMOFF, frees codec state
 * @run: prepare the job: produce software headers and fill @core's shadow
 *	 registers (codec syntax, rate control and references)
 * @next_pass: optional, called after each hardware pass that finished without
 *	       error, with the status of the passes so far summed in @run->fb.
 *	       Returns RKVENC_PASS_NEXT after updating @core's shadow registers
 *	       for another pass of the same picture, RKVENC_PASS_AGAIN after
 *	       setting them up to encode the whole picture again (the status
 *	       of the passes so far is dropped), 0 when the picture is
 *	       complete, or a negative error code.
 * @done: called after the hardware finished; @fb holds the status read-back.
 *	  The backend sets the CAPTURE payload and may change @state.
 */
#define RKVENC_PASS_NEXT	1
#define RKVENC_PASS_AGAIN	2

struct rkvenc_codec_ops {
	int (*adjust_fmt)(struct rkvenc_ctx *ctx, struct v4l2_format *f);
	int (*start)(struct rkvenc_ctx *ctx);
	void (*stop)(struct rkvenc_ctx *ctx);
	int (*run)(struct rkvenc_ctx *ctx, struct rkvenc_core *core,
		   struct rkvenc_run *run);
	int (*next_pass)(struct rkvenc_ctx *ctx, struct rkvenc_core *core,
			 struct rkvenc_run *run);
	void (*done)(struct rkvenc_ctx *ctx, struct rkvenc_run *run,
		     const struct rkvenc_feedback *fb,
		     enum vb2_buffer_state *state);
};

struct rkvenc_ctrls {
	const struct v4l2_ctrl_config *ctrls;
	unsigned int num_ctrls;
};

/**
 * struct rkvenc_coded_fmt_desc - coded (CAPTURE) format description
 * @size_align: alignment of the encoded picture size (enc_rsl), the
 *		hardware pads the source up to it
 * @ext_line_buf: pictures wider than 4096 pixels are encoded in one pass
 *		  with the external line buffer
 */
struct rkvenc_coded_fmt_desc {
	u32 fourcc;
	unsigned int size_align;
	bool ext_line_buf;
	struct v4l2_frmsize_stepwise frmsize;
	const struct rkvenc_ctrls *ctrls;
	const struct rkvenc_codec_ops *ops;
};

/**
 * struct rkvenc_raw_fmt - raw (OUTPUT) format and its hardware mapping
 */
struct rkvenc_raw_fmt {
	u32 fourcc;
	u8 hw_fmt;
	u8 rbuv_swap;
};

struct rkvenc_dev;

/**
 * struct rkvenc_h264_regs - where a variant has the registers that
 *			     rkvenc-h264.c fills; their fields are the same
 */
struct rkvenc_h264_regs {
	u16 enc_pic;
	u16 rfpw_h, rfpw_b;
	u16 rfpr_h, rfpr_b;
	u16 dspw, dspr;
	u16 rdo_cfg;
	u16 nal, sps, pps;
	u16 sli0, sli1, sli2;
	u16 refm0, refm1, refm2;
};

/**
 * struct rkvenc_hevc_regs - where a variant has the registers that
 *			     rkvenc-hevc.c fills; their fields are the same
 * @rdo_cu_inter: the inter CU shapes to try, a value for @rdo_cfg: these fields
 *		  differ
 */
struct rkvenc_hevc_regs {
	u16 enc_pic;
	u16 dtrns_cfg, src_proc;
	u16 rfpw_h, rfpw_b;
	u16 rfpr_h, rfpr_b;
	u16 dspw, dspr;
	u16 cmvw, cmvr;
	u16 lpfw, lpfr;
	u16 bsbs;
	u16 rdo_cfg;
	u16 nal, sps, pps;
	u16 sli0, sli1, sli2;
	u16 refm0, refm1, refm2, refm3;
	u16 long_refm0, long_refm1;
	u16 tile_cfg, tile_pos;
	u32 rdo_cu_inter;
};

struct vepu580_row_rc;

/**
 * struct rkvenc_variant - hardware generation, one per backend
 * @card: card name for VIDIOC_QUERYCAP
 * @coded_fmts: coded formats, the first one is the default
 * @num_coded_fmts: number of @coded_fmts
 * @num_raw_fmts: number of raw formats offered, from the start of the
 *		  driver's list
 * @shadow_size: size of the software shadow of the registers in bytes
 * @int_msk: offset of the interrupt mask register
 * @int_clr: offset of the interrupt clear register
 * @int_sta: offset of the interrupt status register. The VEPU580_INT_* bits
 *	     are the same in all generations
 * @reset_closes_bus: registers are out of reach during @hw_reset, so the
 *		      interrupt handler has to be kept from running
 * @init: optional, called once when the master device probes
 * @alloc_line_buf: optional, called on STREAMON
 * @free_line_buf: optional, called on STREAMOFF
 * @hw_prepare: optional, called before each job with the core powered; an
 *		error fails the job
 * @hw_start: write the shadow registers and start the core
 * @hw_reset: stop and reset the core after an error or a timeout
 * @read_feedback: read the status registers of a finished picture
 * @h264_regs: registers filled by rkvenc-h264.c
 * @h264_rec_height_align: alignment of the picture height in the size of a
 *			   reconstructed picture
 * @hevc_regs: registers filled by rkvenc-hevc.c
 * @hevc_all_refs: every HEVC picture is given all the addresses it could read
 *		   from, as in MPP: without a collocated picture those of the
 *		   reference, without a reference its own. Whether the hardware
 *		   reads them then is not described
 * @hevc_min_p_rows: optional, the least height in rows of CTUs of an HEVC P
 *		     picture that the hardware finishes; one with fewer rows is
 *		     encoded as an I picture
 * @setup_common: clear the shadow and set up everything not codec specific
 * @setup_h264_me: set up the motion search
 * @setup_h264_tuning: set up the mode decision
 * @setup_hevc_me: set up the motion search, but for what depends on the tile
 * @setup_hevc_cime: set up the memory of the coarse motion search for a tile
 * @setup_hevc_tuning: set up the mode decision; runs after the addresses and
 *		       the syntax are set
 * @setup_row_rc: optional, set up the hardware row rate control
 * @setup_fixed_qp: set up one QP for the whole picture; runs after the syntax
 *		    is set
 */
struct rkvenc_variant {
	const char *card;
	const struct rkvenc_coded_fmt_desc * const *coded_fmts;
	unsigned int num_coded_fmts;
	unsigned int num_raw_fmts;
	size_t shadow_size;
	u16 int_msk, int_clr, int_sta;
	bool reset_closes_bus;

	int (*init)(struct rkvenc_dev *rkvenc);
	int (*alloc_line_buf)(struct rkvenc_ctx *ctx);
	void (*free_line_buf)(struct rkvenc_ctx *ctx);

	int (*hw_prepare)(struct rkvenc_core *core);
	void (*hw_start)(struct rkvenc_core *core);
	void (*hw_reset)(struct rkvenc_core *core);
	void (*read_feedback)(struct rkvenc_core *core,
			      struct rkvenc_feedback *fb);

	const struct rkvenc_h264_regs *h264_regs;
	unsigned int h264_rec_height_align;
	const struct rkvenc_hevc_regs *hevc_regs;
	bool hevc_all_refs;
	unsigned int hevc_min_p_rows;
	void (*setup_common)(struct rkvenc_ctx *ctx, struct rkvenc_core *core,
			     struct rkvenc_run *run);
	void (*setup_h264_me)(struct rkvenc_core *core, unsigned int width_mbs,
			      unsigned int height_mbs, unsigned int level_idc,
			      bool intra);
	void (*setup_h264_tuning)(struct rkvenc_dev *rkvenc,
				  struct rkvenc_core *core, bool intra);
	void (*setup_hevc_me)(struct rkvenc_core *core, unsigned int width,
			      unsigned int height, bool colmv_stor,
			      bool colmv_load);
	void (*setup_hevc_cime)(struct rkvenc_core *core, unsigned int width,
				unsigned int tile_x, unsigned int tile_w);
	void (*setup_hevc_tuning)(struct rkvenc_core *core, bool intra);
	void (*setup_row_rc)(struct rkvenc_core *core,
			     const struct vepu580_row_rc *cfg, unsigned int qp,
			     unsigned int qp_min, unsigned int qp_max,
			     unsigned int qp_range, u64 target_bits,
			     unsigned int num_blocks,
			     unsigned int blocks_per_row);
	void (*setup_fixed_qp)(struct rkvenc_core *core, unsigned int qp);
};

/**
 * struct rkvenc_core - one hardware core
 */
struct rkvenc_core {
	struct device *dev;
	struct rkvenc_dev *rkvenc;
	void __iomem *regs;
	struct clk_bulk_data *clocks;
	int num_clocks;
	struct clk *core_clk;
	struct reset_control *rstc;
	struct iommu_domain *empty_domain;
	struct delayed_work watchdog_work;
	/* Context whose job is running, protected by rkvenc->cores_lock. */
	struct rkvenc_ctx *curr_ctx;
	struct rkvenc_run run;
	/* Shadow of the frame configuration registers. */
	u32 *shadow;
	unsigned long irq_count;
	int id;
	const struct rkvenc_variant *variant;
	int irq;
	/* VEPU540: the last reset failed, no picture may start. */
	bool reset_failed;
	/* VEPU540: the registers are out of reach until the next boot. */
	bool bus_closed;
};

/**
 * struct rkvenc_dev - V4L2 device, shared by all cores
 */
struct rkvenc_dev {
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct device *dev;
	/* Serializes ioctls. */
	struct mutex vdev_lock;
	struct rkvenc_core **cores;
	unsigned int num_cores;
	unsigned int core_count;
	unsigned long idle_cores;
	/* Protects idle_cores and core->curr_ctx. */
	spinlock_t cores_lock;
	struct rkvenc_core *main_core;
	struct iommu_domain *iommu_domain;
	/* The cores are bound and the V4L2 devices registered. */
	bool bound;
	/* H.264 flat quantisation tables, generated once (VEPU580). */
	u32 *h264_scl;
	const struct rkvenc_variant *variant;
};

/**
 * struct rkvenc_h264_ctx - H.264 per-context state
 * @enc: H.264 stateless encode core
 * @hw_rc: the current picture uses the hardware row rate control
 */
struct rkvenc_h264_ctx {
	struct v4l2_h264_enc enc;
	bool hw_rc;
};

/**
 * struct rkvenc_hevc_ctx - HEVC per-context state
 * @enc: HEVC stateless encode core
 * @hw_rc: the current picture uses the hardware row rate control
 * @tile_buf: loop filter data at the tile column boundaries, one part of
 *	      @tile_buf_size bytes per tile column (pictures wider than 4096)
 * @tile_buf_size: size of one part of @tile_buf
 * @tile: tile column the current hardware pass encodes
 */
struct rkvenc_hevc_ctx {
	struct v4l2_hevc_enc enc;
	bool hw_rc;
	struct rkvenc_aux_buf tile_buf;
	size_t tile_buf_size;
	unsigned int tile;
};

struct rkvenc_ctx {
	struct v4l2_fh fh;
	struct rkvenc_dev *dev;
	struct v4l2_format coded_fmt;
	struct v4l2_format src_fmt;
	const struct rkvenc_coded_fmt_desc *coded_fmt_desc;
	const struct rkvenc_raw_fmt *raw_fmt;
	struct v4l2_fract timeperframe;
	struct v4l2_ctrl_handler ctrl_hdl;
	struct rkvenc_core *core;
	struct v4l2_ctrl *avg_qp_ctrl;
	/* External line buffer, only for pictures wider than 4096 pixels. */
	struct rkvenc_aux_buf line_buf;
	void *priv;
	bool started;
};

static inline struct rkvenc_ctx *file_to_rkvenc_ctx(struct file *filp)
{
	return container_of(file_to_v4l2_fh(filp), struct rkvenc_ctx, fh);
}

static inline void rkvenc_set(struct rkvenc_core *core, u32 reg, u32 val)
{
	core->shadow[reg / 4] = val;
}

static inline void rkvenc_or(struct rkvenc_core *core, u32 reg, u32 val)
{
	core->shadow[reg / 4] |= val;
}

static inline void rkvenc_update(struct rkvenc_core *core, u32 reg, u32 mask,
				 u32 val)
{
	core->shadow[reg / 4] = (core->shadow[reg / 4] & ~mask) | (val & mask);
}

#define RKVENC_SW_TIMEOUT_MS		1000

/* Called by a backend right before it starts the core. */
static inline void rkvenc_arm_watchdog(struct rkvenc_core *core)
{
	schedule_delayed_work(&core->watchdog_work,
			      msecs_to_jiffies(RKVENC_SW_TIMEOUT_MS));
}

/*
 * H.264 motion search range, in units of 4 pixels: +-44 x +-28 pixels, less
 * at the lowest levels and in small pictures.
 */
static inline void rkvenc_h264_search_range(unsigned int width_mbs,
					    unsigned int height_mbs,
					    unsigned int level_idc,
					    unsigned int *srch_h,
					    unsigned int *srch_v)
{
	unsigned int blk_w = 44, blk_h = 28, hal;

	/* Level 1.0 / 1b restrict the vertical range (H.264 table A-1). */
	if (level_idc == 9 || level_idc == 10)
		blk_h = 12;

	if (blk_w / 4 * 2 > (width_mbs * 2 + 1) / 2)
		blk_w = (width_mbs * 2 + 1) / 2 / 2 * 4;

	hal = ALIGN(height_mbs * 16, 64);
	if (blk_h / 4 > hal / 128 * 4)
		blk_h = hal / 128 * 16;

	*srch_h = blk_w / 4;
	*srch_v = blk_h / 4;
}

/**
 * struct rkvenc_planes - the source picture as the hardware reads it
 * @addr: address of each plane, 0 for the planes the format does not have
 * @ystride: bytes per line of the first plane
 * @cstride: bytes per line of the chroma planes, 0 for packed formats
 */
struct rkvenc_planes {
	dma_addr_t addr[3];
	unsigned int ystride;
	unsigned int cstride;
};

/* Helpers for all backends (rkvenc-vepu580.c). */
int rkvenc_alloc_aux(struct rkvenc_dev *rkvenc, struct rkvenc_aux_buf *buf,
		     size_t size, bool kernel_mapping);
void rkvenc_free_aux(struct rkvenc_dev *rkvenc, struct rkvenc_aux_buf *buf);
void rkvenc_src_planes(struct rkvenc_ctx *ctx, struct rkvenc_run *run,
		       struct rkvenc_planes *planes);
void rkvenc_set_klut(struct rkvenc_core *core, u32 reg, unsigned int first);
extern const u32 vepu580_h264_lambda[58];
u32 rkvenc_hevc_lambda_satd(unsigned int qp);
u32 rkvenc_hevc_lambda_rdo(bool intra, unsigned int qp);
void rkvenc_set_hevc_intra_modes(struct rkvenc_core *core, int cla, int sobel,
				 u16 t2, u16 t3, u8 c32);

/**
 * struct vepu580_row_rc - codec-specific row rate control parameters
 * @qp_adj: QP adjustment for each of the nine deviation buckets
 * @dthd_outer: multiple of the base threshold for the outer buckets
 */
struct vepu580_row_rc {
	s8 qp_adj[9];
	unsigned int dthd_outer;
};

extern const struct vepu580_row_rc vepu580_h264_row_rc;
extern unsigned int rkvenc_row_rc_qp_range;

dma_addr_t rkvenc_dst_addr(struct rkvenc_run *run);
size_t rkvenc_dst_size(struct rkvenc_run *run);

extern const struct rkvenc_coded_fmt_desc rkvenc_h264_fmt_desc;
extern const struct rkvenc_coded_fmt_desc rkvenc_vepu540_h264_fmt_desc;
extern const struct rkvenc_coded_fmt_desc rkvenc_hevc_fmt_desc;
extern const struct rkvenc_coded_fmt_desc rkvenc_vepu540_hevc_fmt_desc;

extern const struct rkvenc_variant vepu580_variant;
extern const struct rkvenc_variant vepu540_variant;

#endif /* RKVENC_H_ */
