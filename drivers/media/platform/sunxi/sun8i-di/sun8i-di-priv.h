/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Allwinner Deinterlace driver -- what the two units share.
 *
 * Copyright (C) 2019 Jernej Skrabec <jernej.skrabec@siol.net>
 *
 * The structs both units need, the register accessors, and the symbols the
 * V4L2 unit takes from the hardware unit. The register map itself stays in
 * sun8i-di.h, which only the hardware unit includes: the V4L2 side reaches
 * the engine through the four declarations at the bottom and nothing else.
 */

#ifndef _SUN8I_DI_PRIV_H_
#define _SUN8I_DI_PRIV_H_

#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/reset.h>
#include <linux/types.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include <drm/twod.h>

#include "sun8i-di.h"

#define FLAG_SIZE (DEINTERLACE_MAX_WIDTH * DEINTERLACE_MAX_HEIGHT / 4)

/* The registers the driver writes run to the last coefficient bank at 0x9FC */
#define DEINTERLACE_SHADOW_N		(0xa00 / 4)

struct deinterlace_ctx;
struct deinterlace_dev;	/* the block's state, defined below; the setter's argument */

/*
 * The register program, as a precommit builds it. The whole program is 26
 * writes (the geometry, the formats, the addresses, the scale factors); the
 * image is sized for that with room for a client that sets more, and a
 * program that overflows it is refused having written nothing.
 */
#define DEINTERLACE_IMG_MAX		48

enum deinterlace_img_op {
	DEINTERLACE_IMG_WRITE,
	DEINTERLACE_IMG_RMW,	/* replayed as clr/set: mask cleared, val set */
};

struct deinterlace_img_entry {
	u32 reg;
	u32 mask;
	u32 val;
	u8 op;
};

struct deinterlace_regimg {
	unsigned int n;
	bool overflow;		/* more than DEINTERLACE_IMG_MAX entries: refused */
	struct deinterlace_img_entry e[DEINTERLACE_IMG_MAX];
};

/*
 * The backend's job data (twod_backend_ops.job_priv_size): the context whose
 * buffers the job is. The V4L2 unit sets it when it allocates the job and the
 * hardware unit reads it in the ops, which is how a core-submitted job reaches
 * the registers it was programmed from.
 */
struct deinterlace_hwjob {
	struct deinterlace_ctx *ctx;
	struct twod_job *tj;		/* self-link while on ctx->submit_list */
	struct list_head submit_node;	/* on ctx->submit_list */
	struct vb2_v4l2_buffer *src;
	struct vb2_v4l2_buffer *prev;	/* NULL in bob/weave or first frame */
	struct vb2_v4l2_buffer *dst;	/* this field/frame job's capture buffer */
	u32 mode;			/* snapshotted DEINTERLACE_CTRL_MODE_* */
	unsigned int field;		/* 0 or 1 (DEINTERLACE_FIELD_CTRL_FIELD_CNT) */
	bool wb_error;			/* set by deinterlace_irq on WB_ERROR */
	bool is_drm;			/* submitted via twod_drm render node */
	u32 drm_src_fcc, drm_dst_fcc;
	u32 drm_src_w, drm_src_h, drm_src_stride;
	u32 drm_dst_w, drm_dst_h, drm_dst_stride;
	dma_addr_t drm_src_dma, drm_dst_dma;
};

/*
 * The V4L2 m2m half's own state -- the twod client, an auxiliary driver bound
 * to the engine's client device. Everything an open file can still reach
 * belongs here and not in struct deinterlace_dev: video_unregister_device()
 * returns without waiting for its openers (drivers/media/v4l2-core/v4l2-dev.c
 * has no wait at all), so deinterlace_release() runs after the engine's module
 * unbound -- the row that measured it is in the design notes.
 * The engine is held with
 * twod_engine_get() (the core's object, alive to the last put, refusing every
 * call once the backend went), and the m2m device is freed at the last
 * reference rather than at the auxiliary driver's remove for the same reason.
 */
struct di_v4l2 {
	struct kref		ref;		/* the bind's, and one per open file */
	bool			bound;		/* the auxiliary driver's remove has run */
	struct twod_engine	*eng;		/* NULL once the bind's reference went */
	struct device		*dev;		/* the platform device, for messages and DMA */
	struct v4l2_device	v4l2_dev;
	struct v4l2_m2m_dev	*m2m_dev;
	struct video_device	*vfd;
	struct mutex		dev_mutex;	/* the node's file lock, and the vb2 queues' */
	/*
	 * Every open file's context. The unbind has to reach what a later close would
	 * free through the platform device -- coherent scratch, vb2 buffers, the runtime
	 * PM reference -- because the close is not waitable and may arrive after the
	 * device is gone (X56; see deinterlace_ctx_put_device_state()).
	 */
	struct list_head	ctxs;
};

struct deinterlace_ctx {
	struct v4l2_fh		fh;
	struct di_v4l2		*dev;
	struct list_head	link;		/* on di_v4l2::ctxs (see there) */

	/*
	 * V4L2_CID_DEINTERLACING_MODE. mode holds the DEINTERLACE_CTRL_MODE_* bits
	 * the context's next field is programmed with; the control's setter writes
	 * it, and the field's program reads it, so a change applies from the next
	 * field the block is given.
	 */
	struct v4l2_ctrl_handler hdl;
	u32			mode;

	struct v4l2_pix_format	src_fmt;
	struct v4l2_pix_format	dst_fmt;

	void			*flag1_buf;
	dma_addr_t		flag1_buf_dma;

	void			*flag2_buf;
	dma_addr_t		flag2_buf_dma;

	struct vb2_v4l2_buffer	*prev;		/* held previous source in MIXED mode only */

	/*
	 * Current m2m frame batch (K102): motion-adaptive and bob submit two
	 * field jobs per source, weave submits one frame job with one capture
	 * buffer. Each job's done hook returns its own capture buffer and
	 * decrements batch_remaining; the last job returns or rotates prev/src
	 * and calls v4l2_m2m_job_finish().
	 */
	struct vb2_v4l2_buffer	*batch_src;
	atomic_t		batch_remaining;
	int			batch_status;
	bool			batch_hold_prev;

	/* The context's queue on the engine: its jobs, their fences, their credits. */
	struct twod_queue	*queue;
	struct mutex		submit_lock;	/* non-blocking device_run / submit_work (K101) */
	struct list_head	submit_list;
	struct work_struct	submit_work;
	bool			submit_in_flight;
	bool			stopping;

	unsigned int		first_field;
};

enum deinterlace_coef_mode {
	DEINTERLACE_COEF_IDENTITY = 0,
	DEINTERLACE_COEF_BILINEAR,
	DEINTERLACE_COEF_DOWNSCALE,
};

struct deinterlace_dev {
	struct device		*dev;

	void __iomem		*base;

	struct clk		*bus_clk;
	struct clk		*mod_clk;
	struct clk		*ram_clk;

	struct reset_control	*rstc;

	/*
	 * The engine in the twod core, which owns the job on it: its queue, its
	 * runtime-PM reference, its watchdog and its end. The interrupt reports
	 * a completion to it (twod_engine_job_done()).
	 */
	struct twod_engine	*eng;

	/*
	 * The job currently on the block: set in kick() and cleared in
	 * release_job(). An interrupt arriving with this NULL belongs to a job
	 * the core already ended (timeout/reset) and is acknowledged only.
	 */
	struct deinterlace_hwjob *cur_job;

	/*
	 * What each register holds, as last written through deinterlace_write(),
	 * so a job writes only what differs from the job before: the identity
	 * coefficient banks -- 128 of the ~164 writes a field used to cost --
	 * are invariant for deinterlacing and are loaded once per power-up
	 * (coef_loaded says whether they are in the block). The registers run to
	 * the last coefficient bank at 0x9FC, so the shadow is indexed by offset
	 * over that window. Written by the hardware half alone, under the engine
	 * semaphore once the core owns the job; a reset or a power-up forgets it
	 * (deinterlace_shadow_forget()).
	 */
	u32 shadow[DEINTERLACE_SHADOW_N];
	DECLARE_BITMAP(shadow_valid, DEINTERLACE_SHADOW_N);
	bool coef_loaded;
	enum deinterlace_coef_mode coef_h_mode;
	enum deinterlace_coef_mode coef_v_mode;
	enum deinterlace_coef_mode req_h_mode;
	enum deinterlace_coef_mode req_v_mode;
	/*
	 * While a precommit runs, the image its writes go to instead of the
	 * block (NULL otherwise); img is the one job's image an atomic-slot
	 * engine needs, used under the engine semaphore.
	 */
	struct deinterlace_regimg *rec;
	struct deinterlace_regimg img;
};

/*
 * 4:2:2 (NV16/NV61) carries chroma at full height, 4:2:0 (NV12/NV21) at half.
 * Both units ask this of a fourcc -- the hardware unit to size the channels
 * and the V4L2 unit to size a buffer -- so it is the same answer by
 * construction.
 */
static inline bool deinterlace_is_yuv422(u32 pixelformat)
{
	return pixelformat == V4L2_PIX_FMT_NV16 ||
	       pixelformat == V4L2_PIX_FMT_NV61;
}

static inline u32 deinterlace_read(struct deinterlace_dev *dev, u32 reg)
{
	return readl(dev->base + reg);
}

/*
 * The shadow slot for @reg, or -1 for a register that must take every write:
 * the module enable, the frame control -- whose START bit is the job -- and the
 * interrupt enable, which arms the completion the whole design waits for.
 */
static inline int deinterlace_shadow_slot(u32 reg)
{
	switch (reg) {
	case DEINTERLACE_MOD_ENABLE:
	case DEINTERLACE_FRM_CTRL:
	case DEINTERLACE_INT_ENABLE:
		return -1;
	}

	return reg / 4 < DEINTERLACE_SHADOW_N ? reg / 4 : -1;
}

/*
 * During a precommit the program is recorded rather than written: true means
 * the caller has nothing left to do. An RMW is recorded as its mask and value
 * and replayed against whatever the register holds when the commit comes.
 */
static inline bool deinterlace_img_record(struct deinterlace_dev *dev, u8 op,
					  u32 reg, u32 mask, u32 val)
{
	struct deinterlace_regimg *img = dev->rec;

	if (!img)
		return false;

	if (img->n >= DEINTERLACE_IMG_MAX) {
		img->overflow = true;
		return true;
	}

	img->e[img->n++] = (struct deinterlace_img_entry){ .reg = reg, .mask = mask,
							    .val = val, .op = op };

	return true;
}

/* Write @value to @reg unless the block already holds it */
static inline void deinterlace_write(struct deinterlace_dev *dev,
				     u32 reg, u32 value)
{
	int i = deinterlace_shadow_slot(reg);

	if (deinterlace_img_record(dev, DEINTERLACE_IMG_WRITE, reg, 0, value))
		return;

	if (i >= 0 && test_bit(i, dev->shadow_valid) && dev->shadow[i] == value)
		return;

	writel(value, dev->base + reg);

	if (i >= 0) {
		dev->shadow[i] = value;
		__set_bit(i, dev->shadow_valid);
	}
}

/*
 * A read-modify-write the shadow does not follow: the register is forgotten,
 * so the next plain write to it is not skipped. The bits the block itself owns
 * -- START clearing, a write-back status to clear -- are only ever reached
 * through here, which is why they cannot go stale.
 */
static inline void deinterlace_clr_set_bits(struct deinterlace_dev *dev,
					    u32 reg, u32 clr, u32 set)
{
	int i = deinterlace_shadow_slot(reg);
	u32 val;

	if (deinterlace_img_record(dev, DEINTERLACE_IMG_RMW, reg, clr, set))
		return;

	val = readl(dev->base + reg);
	writel((val & ~clr) | set, dev->base + reg);

	if (i >= 0)
		__clear_bit(i, dev->shadow_valid);
}

static inline void deinterlace_set_bits(struct deinterlace_dev *dev,
					u32 reg, u32 bits)
{
	deinterlace_clr_set_bits(dev, reg, 0, bits);
}

/* After a reset or a power-up: the block holds its reset defaults, not the shadow */
static inline void deinterlace_shadow_forget(struct deinterlace_dev *dev)
{
	bitmap_zero(dev->shadow_valid, DEINTERLACE_SHADOW_N);
	dev->coef_loaded = false;
}

/* From sun8i-di-hw.c: the engine half, one job in flight. */
irqreturn_t deinterlace_irq(int irq, void *data);
int deinterlace_engine_setup(struct deinterlace_dev *dev);
extern const struct dev_pm_ops deinterlace_pm_ops;
/* The suspend the runtime PM core runs, for the one caller that must run it by hand. */
int deinterlace_runtime_suspend(struct device *device);

#endif /* _SUN8I_DI_PRIV_H_ */
