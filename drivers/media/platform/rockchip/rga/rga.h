/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) Rockchip Electronics Co., Ltd.
 * Author: Jacob Chen <jacob-chen@iotwrt.com>
 */
#ifndef __RGA_H__
#define __RGA_H__

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/platform_device.h>
#include <media/videobuf2-v4l2.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <drm/twod.h>

struct reset_control;

#define RGA_NAME "rockchip-rga"

#define DEFAULT_WIDTH 100
#define DEFAULT_HEIGHT 100

/*
 * The two byte quantities the engine's walk is addressed in, from the format
 * alone, for the corner addresses (rga_get_corner_addrs()) and their bound
 * (rga_mmu_walk_inside_table()) alike, so the byte programmed and the byte
 * refused cannot drift apart.
 *
 * Bytes per pixel of the first plane: never stride / width, which is a
 * multiple of it whenever the stride covers more than the frame's width (a
 * caller's stride on the DRM blit path, a BLIT2 sub-rectangle whose frame is
 * x + w wide) and then puts every corner in the wrong place.
 */
static inline u32 rga_info_pixel_bytes(const struct v4l2_format_info *info)
{
	return info->bpp_div[0] ? info->bpp[0] / info->bpp_div[0] : info->bpp[0];
}

/*
 * Columns per chroma byte: what a chroma row's byte offset is divided by.
 * Not hdiv, the sampling: an interleaved CbCr plane (NV12, NV16) carries two
 * bytes per column pair, so its row is as long as the luma's (divisor 1),
 * where a planar U or V row is half of it (divisor 2).
 */
static inline u8 rga_info_chroma_xdiv(const struct v4l2_format_info *info)
{
	if (!info->bpp[1])
		return 1;
	return info->hdiv * info->bpp_div[1] / info->bpp[1];
}

struct rga_frame {
	/* Crop */
	struct v4l2_rect crop;

	/* Image format */
	void *fmt;
	struct v4l2_pix_format_mplane pix;
};

struct rga_dma_desc {
	u32 addr;
};

struct rockchip_rga_version {
	u32 major;
	u32 minor;
};

struct rga_ctx {
	struct v4l2_fh fh;
	struct rockchip_rga *rga;
	struct rga_frame in;
	struct rga_frame out;
	struct v4l2_ctrl_handler ctrl_handler;

	/* The context's command buffer: an engine off the twod core only */
	void *cmdbuf_virt;
	dma_addr_t cmdbuf_phy;
	/*
	 * The parameters changed (under ctrl_lock, or with no job running).
	 * Off the twod core: the command buffer is set up again. On it:
	 * device_run takes a new state, a snapshot of them.
	 */
	bool cmdbuf_dirty;

	int osequence;
	int csequence;

	/* Control values */
	u32 op;
	u32 hflip;
	u32 vflip;
	u32 rotate;
	u32 fill_color;
	u32 alpha;

	/* On the twod core (rga_on_twod()) */
	struct twod_queue *queue;	/* the context's queue on the engine */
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
};

/*
 * A context's parameters as a twod state holds them: both ports' layouts
 * and the control values, snapshotted from the context under ctrl_lock.
 * An engine on the twod core builds its command from the state only.
 */
struct rga_params {
	struct rga_frame in;
	struct rga_frame out;

	u32 op;
	u32 hflip;
	u32 vflip;
	u32 rotate;
	u32 fill_color;
	u32 alpha;
};

static inline struct rga_ctx *file_to_rga_ctx(struct file *filp)
{
	return container_of(file_to_v4l2_fh(filp), struct rga_ctx, fh);
}

struct rga_hw;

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

	/* the running context: an engine off the twod core only */
	struct rga_ctx *curr;

	const struct rga_hw *hw;

	/*
	 * On the twod core (rga_on_twod()): the command buffer, a page: the
	 * running chain's commands, one per RGA_CMDBUF_SIZE slot, written by
	 * precommit_at under the engine's lock while no chain runs; the
	 * resets the core's reset op pulses after a timeout; and the engine
	 * in the core, which owns the jobs on it: their queueing, chains,
	 * runtime-PM references, watchdog and ends. The interrupt reports a
	 * chain's end to it (twod_engine_chain_done()).
	 */
	dma_addr_t cmdbuf_phy;
	void *cmdbuf_virt;
	struct reset_control *rst[3];
	struct twod_backend_ops be;	/* rga_backend with this rga_hw's chain depth */
	struct twod_engine *eng;
};

struct rga_addrs {
	dma_addr_t y_addr;
	dma_addr_t u_addr;
	dma_addr_t v_addr;
};

struct rga_vb_buffer {
	struct vb2_v4l2_buffer vb_buf;
	struct list_head queue;

	/* RGA MMU mapping for this buffer */
	struct rga_dma_desc *dma_desc;
	dma_addr_t dma_desc_pa;
	size_t n_desc;
	/* on the twod core: the buffer's surface, its MMU table (made at buf_init) */
	struct twod_surface *surf;

	/* Plane DMA addresses after the MMU mapping of the buffer */
	struct rga_addrs dma_addrs;
};

static inline struct rga_vb_buffer *vb_to_rga(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct rga_vb_buffer, vb_buf);
}

/* RGA's surface slots in a twod job: the buffers' RGA MMU tables */
enum rga_surf_slot {
	RGA_SURF_SRC,
	RGA_SURF_DST,
};

/*
 * RGA's job data in a twod job (twod_job_priv()): the context, its two
 * vb2 buffers (taken off the m2m queues at device_run and given back from
 * the job's end hook), and each buffer's plane addresses in its mapping.
 */
struct rga_hwjob {
	struct rga_ctx *ctx;
	struct twod_job *tj;		/* self-link while on ctx->submit_list */
	struct list_head submit_node;	/* on ctx->submit_list */
	bool finish_at_end;		/* the end hook finishes its m2m job */
	struct vb2_v4l2_buffer *src;
	struct vb2_v4l2_buffer *dst;
	struct rga_addrs src_addrs;
	struct rga_addrs dst_addrs;
	struct rga_params drm_p;	/* twod_drm render-node translated params */
};

struct rga_frame *rga_get_frame(struct rga_ctx *ctx, enum v4l2_buf_type type);
void rga_ctx_drain(struct rga_ctx *ctx);
void rga_ctx_start(struct rga_ctx *ctx);

int rga_check_scaling(const struct rga_hw *hw, const struct v4l2_rect *crop_in,
		      const struct v4l2_rect *crop_out, u32 rotate);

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

#define RGA_FEATURE_FLIP	BIT(0)
#define RGA_FEATURE_ROTATE	BIT(1)
#define RGA_FEATURE_BG_COLOR	BIT(2)

struct rga_hw {
	const char *card_type;
	bool has_internal_iommu;
	size_t cmdbuf_size;
	u32 min_width, min_height;
	u32 max_width, max_height;
	u8 max_scaling_factor;
	u8 stride_alignment;
	u8 features;

	void (*setup_cmdbuf)(struct rga_ctx *ctx);
	void (*start)(struct rockchip_rga *rga,
		      struct rga_vb_buffer *src, struct rga_vb_buffer *dst);
	bool (*handle_irq)(struct rockchip_rga *rga);
	void (*get_version)(struct rockchip_rga *rga);
	void *(*adjust_and_map_format)(struct rga_ctx *ctx,
				       struct v4l2_pix_format_mplane *format,
				       bool is_output);
	int (*enum_format)(struct v4l2_fmtdesc *f);

	/*
	 * An engine on the twod core, in chains of up to chain_depth
	 * commands, gives these instead of setup_cmdbuf and start: build
	 * writes one job's command at slot @idx of the engine's command
	 * buffer from its parameters (memory only; @src and @dst are the
	 * buffers' RGA MMU tables, the addresses each plane's start in its
	 * mapping), kick_chain runs the first @n commands as one chain, and
	 * chain_progress reads how many of them have finished.
	 */
	unsigned int chain_depth;
	void (*build)(struct rockchip_rga *rga, unsigned int idx,
		      const struct rga_params *p,
		      dma_addr_t src, const struct rga_addrs *src_addrs,
		      dma_addr_t dst, const struct rga_addrs *dst_addrs);
	void (*kick_chain)(struct rockchip_rga *rga, unsigned int n);
	unsigned int (*chain_progress)(struct rockchip_rga *rga);
	/*
	 * And for that engine's recovery: chain_irq clears the interrupt and says
	 * whether the chain ended (done, or stopped on an error or MMU fault) and how
	 * many of its commands finished; soft_reset runs the block's protected soft
	 * reset and says whether it completed (atomic context); running says whether
	 * the block still reports a chain running.
	 */
	bool (*chain_irq)(struct rockchip_rga *rga, unsigned int *finished,
			  int *err_status);
	bool (*soft_reset)(struct rockchip_rga *rga);
	bool (*running)(struct rockchip_rga *rga);
};

static inline bool rga_has_internal_iommu(const struct rockchip_rga *rga)
{
	return rga->hw->has_internal_iommu;
}

/* The engine runs its jobs through the twod core */
static inline bool rga_on_twod(const struct rockchip_rga *rga)
{
	return rga->hw->build;
}

extern const struct rga_hw rga2_hw;
extern const struct rga_hw rga3_hw;

#endif
