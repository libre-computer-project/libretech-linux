/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) Rockchip Electronics Co., Ltd.
 * Author: Jacob Chen <jacob-chen@iotwrt.com>
 */
#ifndef __RGA_H__
#define __RGA_H__

#include <linux/clk.h>
#include <linux/platform_device.h>
#include <media/videobuf2-v4l2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <drm/twod.h>

struct reset_control;

#define RGA_NAME "rockchip-rga"

/* rga_fmt.dir: which queue a format may be used on; 0 means both */
#define RGA_FMT_SRC	BIT(0)
#define RGA_FMT_DST	BIT(1)

struct rga_fmt {
	u32 fourcc;
	int depth;
	u8 uv_factor;
	u8 y_div;
	u8 x_div;
	u8 color_swap;
	u8 hw_format;
	u8 dir;
};

/*
 * Bytes per pixel of the LUMA plane -- the plane the corner arithmetic indexes
 * by pixel column (rga_get_addr_offset() in rga-hw.c, and the MMU bound in
 * rga-mmu.h, which is the same arithmetic).
 *
 * Not frm->stride / frm->width: a stride is padded, and a padded stride divided
 * by a width is a bytes-per-pixel only while the padding happens to stay under
 * one pixel's worth -- a layout that ever pads a row past that (a wider
 * alignment, or a minimum width below the padding) turns the quotient into a
 * different pixel width than the format has, and the corner walks sideways.
 *
 * Nor depth / 8 on its own: the depth is the whole picture's, and a 4:2:0 or
 * 4:2:2 YUV layout is 12 or 16 bits per PIXEL across its components while its
 * luma sample is one byte. So: one byte for every YUV layout this driver
 * carries (all are 8-bit luma), depth / 8 for the packed RGB ones.
 *
 * The RGA_COLOR_FMT_IS_YUV() it asks lives in rga-hw.h, which every user of this
 * header includes ahead of rga.h.
 */
static inline u32 rga_luma_pixel_width(const struct rga_fmt *fmt)
{
	if (RGA_COLOR_FMT_IS_YUV(fmt->hw_format))
		return 1;

	return fmt->depth / 8;
}

struct rga_frame {
	/* Original dimensions */
	u32 width;
	u32 height;
	u32 colorspace;
	u32 quantization;

	/* Crop */
	struct v4l2_rect crop;

	/* Image format */
	struct rga_fmt *fmt;
	struct v4l2_pix_format_mplane pix;

	/* Variables that can calculated once and reused */
	u32 stride;
	u32 size;
};

struct rga_dma_desc {
	u32 addr;
};

struct rockchip_rga_version {
	u32 major;
	u32 minor;
};

struct rga_addr_offset {
	unsigned int y_off;
	unsigned int u_off;
	unsigned int v_off;
};

/*
 * A context's parameters: both ports' layouts and the control values. Each
 * job's twod state is a snapshot of them, taken under ctrl_lock, and the
 * command is built from the state only.
 */
struct rga_params {
	struct rga_frame in;
	struct rga_frame out;

	/* Control values */
	u32 op;
	u32 hflip;
	u32 vflip;
	u32 rotate;
	u32 fill_color;
	u32 alpha;
};

struct rga_ctx {
	struct v4l2_fh fh;
	struct rockchip_rga *rga;
	struct rga_params p;		/* under rga->ctrl_lock */
	struct v4l2_ctrl_handler ctrl_handler;
	struct twod_queue *queue;	/* the context's queue on the engine */
	/*
	 * The parameters' generation, bumped after every handler that writes
	 * them; device_run reuses its last state while it is unchanged.
	 */
	atomic_t p_gen;
	int state_gen;
	struct twod_state *state;	/* device_run's; put at release */
	struct twod_job *last_job;	/* last submitted job, under submit_lock */
	/*
	 * Non-blocking device_run: when all queue credits are
	 * in use (-EAGAIN) or earlier frames are already deferred, device_run
	 * appends the job to submit_list and schedules submit_work, which
	 * submits in order with submit_lock dropped around twod_job_submit().
	 */
	struct mutex submit_lock;
	struct list_head submit_list;
	struct work_struct submit_work;
	bool submit_in_flight;
	bool stopping;

	int osequence;
	int csequence;
};

/* RGA's surface slots in a twod job: the buffers' RGA MMU tables */
enum rga_surf_slot {
	RGA_SURF_SRC,
	RGA_SURF_DST,
};

/*
 * RGA's job data in a twod job (twod_job_priv()): the context, its two
 * vb2 buffers (taken off the m2m queues at device_run and given back from
 * the job's end hook), and each buffer's plane offsets in its mapping.
 */
struct rga_hwjob {
	struct rga_ctx *ctx;
	struct twod_job *tj;		/* self-link while on ctx->submit_list */
	struct list_head submit_node;	/* on ctx->submit_list */
	bool finish_at_end;		/* the end hook finishes its m2m job */
	struct vb2_v4l2_buffer *src;
	struct vb2_v4l2_buffer *dst;
	struct rga_addr_offset src_off;
	struct rga_addr_offset dst_off;
	struct rga_params drm_p;	/* twod_drm render-node translated params */
};

/* After writing ctx->p: the next job snapshots them again (release ordering) */
static inline void rga_params_changed(struct rga_ctx *ctx)
{
	atomic_inc_return_release(&ctx->p_gen);
}

static inline struct rga_ctx *file_to_rga_ctx(struct file *filp)
{
	return container_of(file_to_v4l2_fh(filp), struct rga_ctx, fh);
}

struct rockchip_rga {
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	bool going;			/* remove() began: device_run takes no job (B272) */
	struct video_device *vfd;

	struct device *dev;
	struct regmap *grf;
	void __iomem *regs;
	int irq;
	bool bus_closed;		/* bus-idle release failed: no MMIO is safe (B277) */
	struct clk_bulk_data *clks;
	int num_clks;
	struct rockchip_rga_version version;

	/* vfd lock */
	struct mutex mutex;
	/* ctrl parm lock */
	spinlock_t ctrl_lock;

	/*
	 * The command buffer, a page: the running chain's commands, one per
	 * RGA_CMDBUF_SIZE slot, written by precommit_at under the engine's
	 * lock while no chain runs.
	 */
	dma_addr_t cmdbuf_phy;
	void *cmdbuf_virt;
	void *cmd;		/* the command rga_hw_build() is writing */

	/* the resets the core's reset op pulses after a timeout */
	struct reset_control *rst[3];
	/*
	 * The engine in the twod core, which owns the jobs on it: their
	 * queueing, chains, runtime-PM references, watchdog and ends. RGA's interrupt reports a
	 * chain's end to it (twod_engine_chain_done()).
	 */
	struct twod_engine *eng;
};

struct rga_vb_buffer {
	struct vb2_v4l2_buffer vb_buf;
	struct list_head queue;

	/* RGA MMU mapping for this buffer, and its core surface (made at buf_init) */
	struct rga_dma_desc *dma_desc;
	dma_addr_t dma_desc_pa;
	size_t n_desc;
	struct twod_surface *surf;

	/* Plane offsets of this buffer into the mapping */
	struct rga_addr_offset offset;
};

static inline struct rga_vb_buffer *vb_to_rga(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct rga_vb_buffer, vb_buf);
}

struct rga_frame *rga_get_frame(struct rga_ctx *ctx, enum v4l2_buf_type type);
void rga_ctx_drain(struct rga_ctx *ctx);
void rga_ctx_start(struct rga_ctx *ctx);

/* RGA Buffers Manage */
extern const struct vb2_ops rga_qops;

/* RGA Hardware */
static inline void rga_write(struct rockchip_rga *rga, u32 reg, u32 value)
{
	writel(value, rga->regs + reg);
};

static inline u32 rga_read(struct rockchip_rga *rga, u32 reg)
{
	return readl(rga->regs + reg);
};

static inline void rga_mod(struct rockchip_rga *rga, u32 reg, u32 val, u32 mask)
{
	u32 temp = rga_read(rga, reg) & ~(mask);

	temp |= val & mask;
	rga_write(rga, reg, temp);
};

void rga_hw_build(struct rockchip_rga *rga, unsigned int idx,
		  const struct rga_params *p,
		  dma_addr_t src, const struct rga_addr_offset *src_off,
		  dma_addr_t dst, const struct rga_addr_offset *dst_off);
void rga_hw_kick_chain(struct rockchip_rga *rga, unsigned int n);
bool rga_hw_soft_reset(struct rockchip_rga *rga);
unsigned int rga_hw_chain_progress(struct rockchip_rga *rga);

#endif
