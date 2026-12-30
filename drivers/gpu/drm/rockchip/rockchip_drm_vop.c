// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) Rockchip Electronics Co., Ltd.
 * Author:Mark Yao <mark.yao@rock-chips.com>
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/seq_file.h>
#include <linux/units.h>

#include <drm/drm.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_drv.h>
#include <drm/drm_crtc.h>
#include <drm/drm_edid.h>
#include <drm/drm_flip_work.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_property.h>
#include <drm/drm_self_refresh_helper.h>
#include <drm/drm_vblank.h>

#include <soc/rockchip/rockchip_ddrclk.h>
#include <drm/drm_writeback.h>

#ifdef CONFIG_DRM_ANALOGIX_DP
#include <drm/bridge/analogix_dp.h>
#endif

#include "rockchip_drm_drv.h"
#include "rockchip_drm_gem.h"
#include "rockchip_drm_fb.h"
#include "rockchip_drm_vop.h"
#include "rockchip_rgb.h"
#include "rockchip_vop_wb.h"

#define VOP_WIN_SET(vop, win, name, v) \
		vop_reg_set(vop, &win->phy->name, win->base, ~0, v, #name)
#define VOP_SCL_SET(vop, win, name, v) \
		vop_reg_set(vop, &win->phy->scl->name, win->base, ~0, v, #name)
#define VOP_SCL_SET_EXT(vop, win, name, v) \
		vop_reg_set(vop, &win->phy->scl->ext->name, \
			    win->base, ~0, v, #name)

#define VOP_WIN_YUV2YUV_SET(vop, win_yuv2yuv, name, v) \
	do { \
		if (win_yuv2yuv && win_yuv2yuv->name.mask) \
			vop_reg_set(vop, &win_yuv2yuv->name, 0, ~0, v, #name); \
	} while (0)

#define VOP_WIN_YUV2YUV_COEFFICIENT_SET(vop, win_yuv2yuv, name, v) \
	do { \
		if (win_yuv2yuv && win_yuv2yuv->phy->name.mask) \
			vop_reg_set(vop, &win_yuv2yuv->phy->name, win_yuv2yuv->base, ~0, v, #name); \
	} while (0)

#define VOP_INTR_SET_MASK(vop, name, mask, v) \
		vop_reg_set(vop, &vop->data->intr->name, 0, mask, v, #name)

#define VOP_REG_SET(vop, group, name, v) \
		    vop_reg_set(vop, &vop->data->group->name, 0, ~0, v, #name)

#define VOP_HAS_REG(vop, group, name) \
		(!!(vop->data->group->name.mask))

#define VOP_INTR_SET_TYPE(vop, name, type, v) \
	do { \
		int i, reg = 0, mask = 0; \
		for (i = 0; i < vop->data->intr->nintrs; i++) { \
			if (vop->data->intr->intrs[i] & type) { \
				reg |= (v) << i; \
				mask |= 1 << i; \
			} \
		} \
		VOP_INTR_SET_MASK(vop, name, mask, reg); \
	} while (0)
#define VOP_INTR_GET_TYPE(vop, name, type) \
		vop_get_intr_type(vop, &vop->data->intr->name, type)

#define VOP_WIN_GET(vop, win, name) \
		vop_read_reg(vop, win->base, &win->phy->name)

#define VOP_WIN_HAS_REG(win, name) \
	(!!(win->phy->name.mask))

#define VOP_WIN_GET_YRGBADDR(vop, win) \
		vop_readl(vop, win->base + win->phy->yrgb_mst.offset)

#define VOP_WIN_TO_INDEX(vop_win) \
	((vop_win) - (vop_win)->vop->win)

#define VOP_AFBC_SET(vop, name, v) \
	do { \
		if ((vop)->data->afbc) \
			vop_reg_set((vop), &(vop)->data->afbc->name, \
				    0, ~0, v, #name); \
	} while (0)

#define to_vop(x) container_of(x, struct vop, crtc)
#define to_vop_win(x) container_of(x, struct vop_win, base)

#define AFBC_FMT_RGB565		0x0
#define AFBC_FMT_U8U8U8U8	0x5
#define AFBC_FMT_U8U8U8		0x4

#define AFBC_TILE_16x16		BIT(4)

/*
 * The coefficients of the following matrix are all fixed points.
 * The format is S2.10 for the 3x3 part of the matrix, and S9.12 for the offsets.
 * They are all represented in two's complement.
 */
static const uint32_t vop_yuv2rgb[][NUM_YUV2YUV_COEFFICIENTS] = {
	[VOP_CSC_BT601L] = {
		0x4A8, 0x0,    0x662,
		0x4A8, 0x1E6F, 0x1CBF,
		0x4A8, 0x812,  0x0,
		0x321168, 0x0877CF, 0x2EB127
	},
	[VOP_CSC_BT709L] = {
		0x4A8, 0x0,    0x72C,
		0x4A8, 0x1F26, 0x1DDE,
		0x4A8, 0x873,  0x0,
		0x307E62, 0x04CE0D, 0x2DEFB8
	},
	[VOP_CSC_BT601F] = {
		0x400, 0x0,    0x59C,
		0x400, 0x1EA0, 0x1D25,
		0x400, 0x717,  0x0,
		0x34C8B4, 0x087758, 0x31D2F2
	},
	[VOP_CSC_BT2020L] = {
		0x4A8, 0x0,    0x6B7,
		0x4A8, 0x1F40, 0x1D66,
		0x4A8, 0x891,  0x0,
		0x3167FE, 0x0589A1, 0x2DB391
	},
};

enum vop_pending {
	VOP_PENDING_FB_UNREF,
};

struct vop_win {
	struct drm_plane base;
	const struct vop_win_data *data;
	const struct vop_win_yuv2yuv_data *yuv2yuv_data;
	struct vop *vop;
};

struct rockchip_rgb;
/*
 * One writeback job captures one frame. QUEUED: the connector commit has
 * programmed the block and set WB_EN. ARMED: the CRTC flush's cfg_done
 * latches that at the next frame start, which begins the captured frame.
 * RUNNING: at that frame start the IRQ latches WB_EN off for the frame
 * after, or, for an external capture with another queued behind it, that
 * one's buffer (vop_wb_ext_chain()), so captures run on consecutive frames.
 * At the next frame start the DMA-finish bit is read and the job is
 * signalled, so nothing writes the buffer once its fence has fired.
 */
/*
 * External captures failed in a row before the writeback counts as stuck: a
 * capture spans two frames, so 30 is about a second at 60 Hz. A healthy
 * block fails one capture at most around a mode change; a stuck one fails
 * every capture until a modeset.
 */
#define VOP_WB_STUCK_RUN	30

/*
 * Time after a CRTC enable before an external capture may start. A capture
 * armed in the first frames after a full modeset sometimes leaves the block
 * stuck (5 of 80 streams started at once after a mode change on RK3399,
 * 0 of 40 started a second later). A capture queued sooner waits, and the
 * first frame start past the deadline starts it.
 */
#define VOP_WB_SETTLE_MS	1000

enum vop_wb_state {
	VOP_WB_IDLE,
	VOP_WB_QUEUED,
	VOP_WB_ARMED,
	VOP_WB_RUNNING,
};

struct vop {
	struct drm_crtc crtc;
	struct device *dev;
	struct drm_device *drm_dev;
	bool is_enabled;

	struct completion dsp_hold_completion;
	unsigned int win_enabled;

	/* protected by dev->event_lock */
	struct drm_pending_vblank_event *event;

	struct drm_flip_work fb_unref_work;
	unsigned long pending;

	struct completion line_flag_completion;

	const struct vop_data *data;

	uint32_t *regsbak;
	void __iomem *regs;
	void __iomem *lut_regs;

	/* physical map length of vop register */
	uint32_t len;

	/* one time only one process allowed to config the register */
	spinlock_t reg_lock;
	/* lock vop irq reg */
	spinlock_t irq_lock;
	/* protects crtc enable/disable */
	struct mutex vop_lock;

	unsigned int irq;

	/* vop AHP clk */
	struct clk *hclk;
	/* vop dclk */
	struct clk *dclk;
	/* vop share memory frequency */
	struct clk *aclk;

	/* vop dclk reset */
	struct reset_control *dclk_rst;

	/* optional internal rgb encoder */
	struct rockchip_rgb *rgb;

	/* optional NoC QoS syscons (PRIORITY at +0x08, MODE at +0x0c) */
	struct regmap *qos[2];
	unsigned int nr_qos;

	/* frames in which each FIFO underrun flag was seen, since boot */
	unsigned int underrun_frames[VOP_UNDERRUN_NUM];
	/* false until the first frame after a CRTC enable has been seen */
	bool underrun_armed;

	/* the DDR devfreq's device, once a floor request is registered on it */
	struct device *ddr_dev;
	struct dev_pm_qos_request ddr_floor;
	/* on vop_ddr_list while ddr_dev is set; the CRTC holds the floor */
	struct list_head ddr_node;
	bool ddr_on;
	/* the DDR devfreq's highest OPP, 0 if its table could not be read */
	unsigned int ddr_top_khz;
	/* DDR switch sync feedback: the correction, and the mode and lead it is for */
	s64 ddr_sync_adj_ns;
	s64 ddr_sync_frame_ns;
	unsigned int ddr_sync_lead_us;

	/* writeback connector, on a VOP whose data has .wb */
	struct drm_writeback_connector wb_conn;
	bool wb_inited;
	/* protected by irq_lock */
	enum vop_wb_state wb_state;
	/*
	 * Captures for a node outside DRM (rockchip_vop_wb_queue()), protected
	 * by irq_lock: the queued ones and the one the block is on. They and
	 * DRM writeback jobs take turns. While any is queued or running the
	 * CRTC's vblank (the frame-start interrupt that drives them) is held.
	 * wb_ext_gen counts the CRTC's disables: a job for an earlier mode is
	 * refused. wb_ext_down is set from the disable's abort until the
	 * enable has turned vblank back on: no capture is queued in between.
	 */
	struct list_head wb_ext_jobs;
	struct rockchip_vop_wb_job *wb_ext_cur;
	/*
	 * The external capture latched for the frame after wb_ext_cur's, with
	 * WB_EN left on (vop_wb_ext_chain()); set only while wb_ext_cur runs.
	 */
	struct rockchip_vop_wb_job *wb_ext_next;
	bool wb_ext_vblank;
	bool wb_ext_down;
	u32 wb_ext_gen;
	wait_queue_head_t wb_ext_wq;
	void (*wb_ext_gone)(void *ctx);
	void *wb_ext_gone_ctx;
	/* told at each CRTC enable and disable (vop_wb_ext_notify()); vop_wb_ext_lock */
	void (*wb_ext_changed)(void *ctx, bool on, u32 width, u32 height);
	void *wb_ext_changed_ctx;

	/*
	 * A stuck writeback (no DMA finish on any capture, the output stage
	 * underrunning every frame while it is enabled) is cleared only by a
	 * CRTC off/on. wb_fail_run counts external captures failed in a row
	 * (irq_lock); at VOP_WB_STUCK_RUN the recovery work commits a modeset
	 * of this CRTC at its current mode, once per stuck spell.
	 */
	unsigned int wb_fail_run;
	/* no external capture starts before this (irq_lock; VOP_WB_SETTLE_MS) */
	ktime_t wb_settle_until;
	bool wb_recover_pending;
	struct work_struct wb_recover_work;
	unsigned long wb_modeset_recovers;

	struct vop_win win[];
};

static inline uint32_t vop_readl(struct vop *vop, uint32_t offset)
{
	return readl(vop->regs + offset);
}

static inline uint32_t vop_read_reg(struct vop *vop, uint32_t base,
				    const struct vop_reg *reg)
{
	return (vop_readl(vop, base + reg->offset) >> reg->shift) & reg->mask;
}

static void vop_reg_set(struct vop *vop, const struct vop_reg *reg,
			uint32_t _offset, uint32_t _mask, uint32_t v,
			const char *reg_name)
{
	int offset, mask, shift;

	if (!reg || !reg->mask) {
		DRM_DEV_DEBUG(vop->dev, "Warning: not support %s\n", reg_name);
		return;
	}

	offset = reg->offset + _offset;
	mask = reg->mask & _mask;
	shift = reg->shift;

	if (reg->write_mask) {
		v = ((v << shift) & 0xffff) | (mask << (shift + 16));
	} else {
		uint32_t cached_val = vop->regsbak[offset >> 2];

		v = (cached_val & ~(mask << shift)) | ((v & mask) << shift);
		vop->regsbak[offset >> 2] = v;
	}

	if (reg->relaxed)
		writel_relaxed(v, vop->regs + offset);
	else
		writel(v, vop->regs + offset);
}

static inline uint32_t vop_get_intr_type(struct vop *vop,
					 const struct vop_reg *reg, int type)
{
	uint32_t i, ret = 0;
	uint32_t regs = vop_read_reg(vop, 0, reg);

	for (i = 0; i < vop->data->intr->nintrs; i++) {
		if ((type & vop->data->intr->intrs[i]) && (regs & 1 << i))
			ret |= vop->data->intr->intrs[i];
	}

	return ret;
}

static inline void vop_cfg_done(struct vop *vop)
{
	VOP_REG_SET(vop, common, cfg_done, 1);
}

#define VOP_WB_SET(vop, name, v) \
		vop_reg_set(vop, &(vop)->data->wb->name, 0, ~0, v, #name)

/* The VOP whose writeback a capture node outside DRM uses (the first with one) */
static DEFINE_MUTEX(vop_wb_ext_lock);
static struct vop *vop_wb_ext_vop;

/*
 * Program one capture and set WB_EN; the caller's cfg_done latches it. @src_w
 * x @src_h is the mode: the horizontal scaler takes it to @width (factor 1.0
 * is the hand-verified 1:1 setting), and a @height of half of it keeps the
 * even rows. NV12 converts the CRTC's RGB with BT.601 or BT.709 (@bt709),
 * limited range. Called with irq_lock held.
 */
static void vop_wb_program(struct vop *vop, int hw_format, bool yuv, bool bt709,
			   u32 src_w, u32 src_h, u32 width, u32 height,
			   dma_addr_t y, dma_addr_t uv)
{
	VOP_WB_SET(vop, format, hw_format);
	VOP_WB_SET(vop, rgb2yuv_en, yuv);
	VOP_WB_SET(vop, rgb2yuv_mode, bt709);
	VOP_WB_SET(vop, xpsd_bil_en, 1);
	VOP_WB_SET(vop, xpsd_bil_factor, (src_w << 12) / width);
	VOP_WB_SET(vop, ythrow_en, height != src_h);
	VOP_WB_SET(vop, width, width);
	VOP_WB_SET(vop, yrgb_mst, y);
	VOP_WB_SET(vop, cbr_mst, uv);
	VOP_WB_SET(vop, intr_clear, VOP_WB_INTR_MASK);
	VOP_WB_SET(vop, enable, 1);
}

/* Whether the CRTC has run long enough since its enable for a capture (irq_lock held) */
static bool vop_wb_settled(struct vop *vop)
{
	return ktime_compare(ktime_get(), vop->wb_settle_until) >= 0;
}

/*
 * Start the next queued external capture (irq_lock held, the block idle): it
 * is latched by this cfg_done at the next frame start, and that frame is
 * the one captured (enum vop_wb_state).
 */
static void vop_wb_ext_start(struct vop *vop)
{
	struct rockchip_vop_wb_job *job;

	job = list_first_entry_or_null(&vop->wb_ext_jobs,
				       struct rockchip_vop_wb_job, list);
	if (!job)
		return;
	list_del(&job->list);
	vop->wb_ext_cur = job;
	vop_wb_program(vop, VOP_WB_FMT_YUV420SP, true, true, job->src_width,
		       job->src_height, job->width, job->height, job->y, job->uv);
	vop_cfg_done(vop);
	vop->wb_state = VOP_WB_ARMED;
}

/*
 * At the frame start that begins wb_ext_cur's frame (irq_lock held): latch
 * the next queued external capture of the same geometry for the frame after,
 * leaving WB_EN on, so consecutive frames are captured; with none, latch
 * WB_EN off. The block's buffer addresses are shadowed like WB_EN, so the
 * ones written now take effect at the next frame start.
 */
static void vop_wb_ext_chain(struct vop *vop)
{
	struct rockchip_vop_wb_job *cur = vop->wb_ext_cur, *job;

	job = list_first_entry_or_null(&vop->wb_ext_jobs,
				       struct rockchip_vop_wb_job, list);
	if (cur && job && job->width == cur->width &&
	    job->height == cur->height && job->src_width == cur->src_width &&
	    job->src_height == cur->src_height) {
		list_del(&job->list);
		vop->wb_ext_next = job;
		VOP_WB_SET(vop, yrgb_mst, job->y);
		VOP_WB_SET(vop, cbr_mst, job->uv);
	} else {
		VOP_WB_SET(vop, enable, 0);
	}
	vop_cfg_done(vop);
}

/* Complete external captures taken off the lists, outside irq_lock */
static void vop_wb_ext_complete(struct list_head *jobs, int status)
{
	struct rockchip_vop_wb_job *job, *tmp;

	list_for_each_entry_safe(job, tmp, jobs, list) {
		list_del(&job->list);
		job->done(job->ctx, status);
	}
}

/*
 * End a writeback job early (the CRTC is going down): stop the block and
 * signal the job with an error. External captures, queued or running, fail
 * with it, and later ones for this mode are refused (wb_ext_gen).
 */
static void vop_wb_abort(struct vop *vop)
{
	struct rockchip_vop_wb_job *ext;
	unsigned long flags;
	bool pending, put_ext;
	LIST_HEAD(failed);

	if (!vop->wb_inited)
		return;

	spin_lock_irqsave(&vop->irq_lock, flags);
	pending = vop->wb_state != VOP_WB_IDLE;
	if (pending) {
		VOP_WB_SET(vop, enable, 0);
		vop->wb_state = VOP_WB_IDLE;
	}
	ext = vop->wb_ext_cur;
	vop->wb_ext_cur = NULL;
	if (ext)
		list_add(&ext->list, &failed);
	if (vop->wb_ext_next) {
		list_add_tail(&vop->wb_ext_next->list, &failed);
		vop->wb_ext_next = NULL;
	}
	list_splice_tail_init(&vop->wb_ext_jobs, &failed);
	put_ext = vop->wb_ext_vblank;
	vop->wb_ext_vblank = false;
	vop->wb_ext_gen++;
	vop->wb_ext_down = true;
	spin_unlock_irqrestore(&vop->irq_lock, flags);

	if (pending && !ext) {
		drm_writeback_signal_completion(&vop->wb_conn, -ETIMEDOUT);
		drm_crtc_vblank_put(&vop->crtc);
	}
	vop_wb_ext_complete(&failed, -ETIMEDOUT);
	if (put_ext)
		drm_crtc_vblank_put(&vop->crtc);
	wake_up_all(&vop->wb_ext_wq);
}

/*
 * Tell a capture node outside DRM that its CRTC went off (@on false) or came
 * up at its current mode, so it can report a source change without waiting
 * for a capture to fail. Called from the CRTC's enable and disable, in
 * process context.
 */
static void vop_wb_ext_notify(struct vop *vop, bool on)
{
	const struct drm_display_mode *mode = &vop->crtc.state->mode;

	if (!vop->wb_inited)
		return;
	mutex_lock(&vop_wb_ext_lock);
	if (vop->wb_ext_changed)
		vop->wb_ext_changed(vop->wb_ext_changed_ctx, on,
				    on ? mode->hdisplay : 0, on ? mode->vdisplay : 0);
	mutex_unlock(&vop_wb_ext_lock);
}

/* The enable has turned vblank back on: external captures may queue again */
static void vop_wb_up(struct vop *vop)
{
	spin_lock_irq(&vop->irq_lock);
	vop->wb_ext_down = false;
	spin_unlock_irq(&vop->irq_lock);
}

static bool has_rb_swapped(uint32_t version, uint32_t format)
{
	switch (format) {
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_BGR565:
		return true;
	/*
	 * full framework (IP version 3.x) only need rb swapped for RGB888 and
	 * little framework (IP version 2.x) only need rb swapped for BGR888,
	 * check for 3.x to also only rb swap BGR888 for unknown vop version
	 */
	case DRM_FORMAT_RGB888:
		return VOP_MAJOR(version) == 3;
	case DRM_FORMAT_BGR888:
		return VOP_MAJOR(version) != 3;
	default:
		return false;
	}
}

static bool has_uv_swapped(uint32_t format)
{
	switch (format) {
	case DRM_FORMAT_NV21:
	case DRM_FORMAT_NV61:
	case DRM_FORMAT_NV42:
		return true;
	default:
		return false;
	}
}

static bool is_fmt_10(uint32_t format)
{
	switch (format) {
	case DRM_FORMAT_NV15:
	case DRM_FORMAT_NV20:
	case DRM_FORMAT_NV30:
		return true;
	default:
		return false;
	}
}

static enum vop_data_format vop_convert_format(uint32_t format)
{
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return VOP_FMT_ARGB8888;
	case DRM_FORMAT_RGB888:
	case DRM_FORMAT_BGR888:
		return VOP_FMT_RGB888;
	case DRM_FORMAT_RGB565:
	case DRM_FORMAT_BGR565:
		return VOP_FMT_RGB565;
	case DRM_FORMAT_NV12:
	case DRM_FORMAT_NV15:
	case DRM_FORMAT_NV21:
		return VOP_FMT_YUV420SP;
	case DRM_FORMAT_NV16:
	case DRM_FORMAT_NV20:
	case DRM_FORMAT_NV61:
		return VOP_FMT_YUV422SP;
	case DRM_FORMAT_NV24:
	case DRM_FORMAT_NV30:
	case DRM_FORMAT_NV42:
		return VOP_FMT_YUV444SP;
	default:
		DRM_ERROR("unsupported format[%08x]\n", format);
		return -EINVAL;
	}
}

static int vop_convert_afbc_format(uint32_t format)
{
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return AFBC_FMT_U8U8U8U8;
	case DRM_FORMAT_RGB888:
	case DRM_FORMAT_BGR888:
		return AFBC_FMT_U8U8U8;
	case DRM_FORMAT_RGB565:
	case DRM_FORMAT_BGR565:
		return AFBC_FMT_RGB565;
	default:
		DRM_DEBUG_KMS("unsupported AFBC format[%08x]\n", format);
		return -EINVAL;
	}
}

static uint16_t scl_vop_cal_scale(enum scale_mode mode, uint32_t src,
				  uint32_t dst, bool is_horizontal,
				  int vsu_mode, int *vskiplines)
{
	uint16_t val = 1 << SCL_FT_DEFAULT_FIXPOINT_SHIFT;

	if (vskiplines)
		*vskiplines = 0;

	if (is_horizontal) {
		if (mode == SCALE_UP)
			val = GET_SCL_FT_BIC(src, dst);
		else if (mode == SCALE_DOWN)
			val = GET_SCL_FT_BILI_DN(src, dst);
	} else {
		if (mode == SCALE_UP) {
			if (vsu_mode == SCALE_UP_BIL)
				val = GET_SCL_FT_BILI_UP(src, dst);
			else
				val = GET_SCL_FT_BIC(src, dst);
		} else if (mode == SCALE_DOWN) {
			if (vskiplines) {
				*vskiplines = scl_get_vskiplines(src, dst);
				val = scl_get_bili_dn_vskip(src, dst,
							    *vskiplines);
			} else {
				val = GET_SCL_FT_BILI_DN(src, dst);
			}
		}
	}

	return val;
}

static void scl_vop_cal_scl_fac(struct vop *vop, const struct vop_win_data *win,
			     uint32_t src_w, uint32_t src_h, uint32_t dst_w,
			     uint32_t dst_h, const struct drm_format_info *info)
{
	uint16_t yrgb_hor_scl_mode, yrgb_ver_scl_mode;
	uint16_t cbcr_hor_scl_mode = SCALE_NONE;
	uint16_t cbcr_ver_scl_mode = SCALE_NONE;
	bool is_yuv = false;
	uint16_t cbcr_src_w = src_w / info->hsub;
	uint16_t cbcr_src_h = src_h / info->vsub;
	uint16_t vsu_mode;
	uint16_t lb_mode;
	uint32_t val;
	int vskiplines;

	if (info->is_yuv)
		is_yuv = true;

	if (dst_w > 4096) {
		DRM_DEV_ERROR(vop->dev, "Maximum dst width (4096) exceeded\n");
		return;
	}

	if (!win->phy->scl->ext) {
		VOP_SCL_SET(vop, win, scale_yrgb_x,
			    scl_cal_scale2(src_w, dst_w));
		VOP_SCL_SET(vop, win, scale_yrgb_y,
			    scl_cal_scale2(src_h, dst_h));
		if (is_yuv) {
			VOP_SCL_SET(vop, win, scale_cbcr_x,
				    scl_cal_scale2(cbcr_src_w, dst_w));
			VOP_SCL_SET(vop, win, scale_cbcr_y,
				    scl_cal_scale2(cbcr_src_h, dst_h));
		}
		return;
	}

	yrgb_hor_scl_mode = scl_get_scl_mode(src_w, dst_w);
	yrgb_ver_scl_mode = scl_get_scl_mode(src_h, dst_h);

	if (is_yuv) {
		cbcr_hor_scl_mode = scl_get_scl_mode(cbcr_src_w, dst_w);
		cbcr_ver_scl_mode = scl_get_scl_mode(cbcr_src_h, dst_h);
		if (cbcr_hor_scl_mode == SCALE_DOWN)
			lb_mode = scl_vop_cal_lb_mode(dst_w, true);
		else
			lb_mode = scl_vop_cal_lb_mode(cbcr_src_w, true);
	} else {
		if (yrgb_hor_scl_mode == SCALE_DOWN)
			lb_mode = scl_vop_cal_lb_mode(dst_w, false);
		else
			lb_mode = scl_vop_cal_lb_mode(src_w, false);
	}

	VOP_SCL_SET_EXT(vop, win, lb_mode, lb_mode);
	if (lb_mode == LB_RGB_3840X2) {
		if (yrgb_ver_scl_mode != SCALE_NONE) {
			DRM_DEV_ERROR(vop->dev, "not allow yrgb ver scale\n");
			return;
		}
		if (cbcr_ver_scl_mode != SCALE_NONE) {
			DRM_DEV_ERROR(vop->dev, "not allow cbcr ver scale\n");
			return;
		}
		vsu_mode = SCALE_UP_BIL;
	} else if (lb_mode == LB_RGB_2560X4) {
		vsu_mode = SCALE_UP_BIL;
	} else {
		vsu_mode = SCALE_UP_BIC;
	}

	val = scl_vop_cal_scale(yrgb_hor_scl_mode, src_w, dst_w,
				true, 0, NULL);
	VOP_SCL_SET(vop, win, scale_yrgb_x, val);
	val = scl_vop_cal_scale(yrgb_ver_scl_mode, src_h, dst_h,
				false, vsu_mode, &vskiplines);
	VOP_SCL_SET(vop, win, scale_yrgb_y, val);

	VOP_SCL_SET_EXT(vop, win, vsd_yrgb_gt4, vskiplines == 4);
	VOP_SCL_SET_EXT(vop, win, vsd_yrgb_gt2, vskiplines == 2);

	VOP_SCL_SET_EXT(vop, win, yrgb_hor_scl_mode, yrgb_hor_scl_mode);
	VOP_SCL_SET_EXT(vop, win, yrgb_ver_scl_mode, yrgb_ver_scl_mode);
	VOP_SCL_SET_EXT(vop, win, yrgb_hsd_mode, SCALE_DOWN_BIL);
	VOP_SCL_SET_EXT(vop, win, yrgb_vsd_mode, SCALE_DOWN_BIL);
	VOP_SCL_SET_EXT(vop, win, yrgb_vsu_mode, vsu_mode);
	if (is_yuv) {
		val = scl_vop_cal_scale(cbcr_hor_scl_mode, cbcr_src_w,
					dst_w, true, 0, NULL);
		VOP_SCL_SET(vop, win, scale_cbcr_x, val);
		val = scl_vop_cal_scale(cbcr_ver_scl_mode, cbcr_src_h,
					dst_h, false, vsu_mode, &vskiplines);
		VOP_SCL_SET(vop, win, scale_cbcr_y, val);

		VOP_SCL_SET_EXT(vop, win, vsd_cbcr_gt4, vskiplines == 4);
		VOP_SCL_SET_EXT(vop, win, vsd_cbcr_gt2, vskiplines == 2);
		VOP_SCL_SET_EXT(vop, win, cbcr_hor_scl_mode, cbcr_hor_scl_mode);
		VOP_SCL_SET_EXT(vop, win, cbcr_ver_scl_mode, cbcr_ver_scl_mode);
		VOP_SCL_SET_EXT(vop, win, cbcr_hsd_mode, SCALE_DOWN_BIL);
		VOP_SCL_SET_EXT(vop, win, cbcr_vsd_mode, SCALE_DOWN_BIL);
		VOP_SCL_SET_EXT(vop, win, cbcr_vsu_mode, vsu_mode);
	}
}

static void vop_dsp_hold_valid_irq_enable(struct vop *vop)
{
	unsigned long flags;

	if (WARN_ON(!vop->is_enabled))
		return;

	spin_lock_irqsave(&vop->irq_lock, flags);

	VOP_INTR_SET_TYPE(vop, clear, DSP_HOLD_VALID_INTR, 1);
	VOP_INTR_SET_TYPE(vop, enable, DSP_HOLD_VALID_INTR, 1);

	spin_unlock_irqrestore(&vop->irq_lock, flags);
}

static void vop_dsp_hold_valid_irq_disable(struct vop *vop)
{
	unsigned long flags;

	if (WARN_ON(!vop->is_enabled))
		return;

	spin_lock_irqsave(&vop->irq_lock, flags);

	VOP_INTR_SET_TYPE(vop, enable, DSP_HOLD_VALID_INTR, 0);

	spin_unlock_irqrestore(&vop->irq_lock, flags);
}

/*
 * (1) each frame starts at the start of the Vsync pulse which is signaled by
 *     the "FRAME_SYNC" interrupt.
 * (2) the active data region of each frame ends at dsp_vact_end
 * (3) we should program this same number (dsp_vact_end) into dsp_line_frag_num,
 *      to get "LINE_FLAG" interrupt at the end of the active on screen data.
 *
 * VOP_INTR_CTRL0.dsp_line_frag_num = VOP_DSP_VACT_ST_END.dsp_vact_end
 * Interrupts
 * LINE_FLAG -------------------------------+
 * FRAME_SYNC ----+                         |
 *                |                         |
 *                v                         v
 *                | Vsync | Vbp |  Vactive  | Vfp |
 *                        ^     ^           ^     ^
 *                        |     |           |     |
 *                        |     |           |     |
 * dsp_vs_end ------------+     |           |     |   VOP_DSP_VTOTAL_VS_END
 * dsp_vact_start --------------+           |     |   VOP_DSP_VACT_ST_END
 * dsp_vact_end ----------------------------+     |   VOP_DSP_VACT_ST_END
 * dsp_total -------------------------------------+   VOP_DSP_VTOTAL_VS_END
 */
static bool vop_line_flag_irq_is_enabled(struct vop *vop)
{
	uint32_t line_flag_irq;
	unsigned long flags;

	spin_lock_irqsave(&vop->irq_lock, flags);

	line_flag_irq = VOP_INTR_GET_TYPE(vop, enable, LINE_FLAG_INTR);

	spin_unlock_irqrestore(&vop->irq_lock, flags);

	return !!line_flag_irq;
}

static void vop_line_flag_irq_enable(struct vop *vop)
{
	unsigned long flags;

	if (WARN_ON(!vop->is_enabled))
		return;

	spin_lock_irqsave(&vop->irq_lock, flags);

	VOP_INTR_SET_TYPE(vop, clear, LINE_FLAG_INTR, 1);
	VOP_INTR_SET_TYPE(vop, enable, LINE_FLAG_INTR, 1);

	spin_unlock_irqrestore(&vop->irq_lock, flags);
}

static void vop_line_flag_irq_disable(struct vop *vop)
{
	unsigned long flags;

	if (WARN_ON(!vop->is_enabled))
		return;

	spin_lock_irqsave(&vop->irq_lock, flags);

	VOP_INTR_SET_TYPE(vop, enable, LINE_FLAG_INTR, 0);

	spin_unlock_irqrestore(&vop->irq_lock, flags);
}

static int vop_core_clks_enable(struct vop *vop)
{
	int ret;

	ret = clk_enable(vop->hclk);
	if (ret < 0)
		return ret;

	ret = clk_enable(vop->aclk);
	if (ret < 0)
		goto err_disable_hclk;

	return 0;

err_disable_hclk:
	clk_disable(vop->hclk);
	return ret;
}

static void vop_core_clks_disable(struct vop *vop)
{
	clk_disable(vop->aclk);
	clk_disable(vop->hclk);
}

static void vop_win_disable(struct vop *vop, const struct vop_win *vop_win)
{
	const struct vop_win_data *win = vop_win->data;

	if (win->phy->scl && win->phy->scl->ext) {
		VOP_SCL_SET_EXT(vop, win, yrgb_hor_scl_mode, SCALE_NONE);
		VOP_SCL_SET_EXT(vop, win, yrgb_ver_scl_mode, SCALE_NONE);
		VOP_SCL_SET_EXT(vop, win, cbcr_hor_scl_mode, SCALE_NONE);
		VOP_SCL_SET_EXT(vop, win, cbcr_ver_scl_mode, SCALE_NONE);
	}

	VOP_WIN_SET(vop, win, enable, 0);
	vop->win_enabled &= ~BIT(VOP_WIN_TO_INDEX(vop_win));
}

static void vop_qos_apply(struct vop *vop)
{
	unsigned int i;

	for (i = 0; i < vop->nr_qos; i++) {
		regmap_write(vop->qos[i], 0x0c, 0x0);
		regmap_write(vop->qos[i], 0x08, 0xf);
	}
}

static int vop_enable(struct drm_crtc *crtc, struct drm_crtc_state *old_state)
{
	struct vop *vop = to_vop(crtc);
	int ret, i;

	ret = pm_runtime_resume_and_get(vop->dev);
	if (ret < 0) {
		DRM_DEV_ERROR(vop->dev, "failed to get pm runtime: %d\n", ret);
		return ret;
	}

	ret = vop_core_clks_enable(vop);
	if (WARN_ON(ret < 0))
		goto err_put_pm_runtime;

	ret = clk_enable(vop->dclk);
	if (WARN_ON(ret < 0))
		goto err_disable_core;

	/*
	 * Slave iommu shares power, irq and clock with vop.  It was associated
	 * automatically with this master device via common driver code.
	 * Now that we have enabled the clock we attach it to the shared drm
	 * mapping.
	 */
	ret = rockchip_drm_dma_attach_device(vop->drm_dev, vop->dev);
	if (ret) {
		DRM_DEV_ERROR(vop->dev,
			      "failed to attach dma mapping, %d\n", ret);
		goto err_disable_dclk;
	}

	spin_lock(&vop->reg_lock);
	for (i = 0; i < vop->len; i += 4)
		writel_relaxed(vop->regsbak[i / 4], vop->regs + i);

	/*
	 * We need to make sure that all windows are disabled before we
	 * enable the crtc. Otherwise we might try to scan from a destroyed
	 * buffer later.
	 *
	 * In the case of enable-after-PSR, we don't need to worry about this
	 * case since the buffer is guaranteed to be valid and disabling the
	 * window will result in screen glitches on PSR exit.
	 */
	if (!old_state || !old_state->self_refresh_active) {
		for (i = 0; i < vop->data->win_size; i++) {
			struct vop_win *vop_win = &vop->win[i];

			vop_win_disable(vop, vop_win);
		}
	}

	if (vop->data->afbc) {
		struct rockchip_crtc_state *s;
		/*
		 * Disable AFBC and forget there was a vop window with AFBC
		 */
		VOP_AFBC_SET(vop, enable, 0);
		s = to_rockchip_crtc_state(crtc->state);
		s->enable_afbc = false;
	}

	vop_cfg_done(vop);

	spin_unlock(&vop->reg_lock);

	/* external captures wait for the CRTC to settle (VOP_WB_SETTLE_MS) */
	spin_lock_irq(&vop->irq_lock);
	vop->wb_settle_until = ktime_add_ms(ktime_get(), VOP_WB_SETTLE_MS);
	spin_unlock_irq(&vop->irq_lock);

	/*
	 * At here, vop clock & iommu is enable, R/W vop regs would be safe.
	 */
	vop_qos_apply(vop);

	vop->is_enabled = true;

	spin_lock(&vop->reg_lock);

	VOP_REG_SET(vop, common, standby, 1);

	spin_unlock(&vop->reg_lock);

	drm_crtc_vblank_on(crtc);
	vop_wb_up(vop);
	vop_wb_ext_notify(vop, true);

	return 0;

err_disable_dclk:
	clk_disable(vop->dclk);
err_disable_core:
	vop_core_clks_disable(vop);
err_put_pm_runtime:
	pm_runtime_put_sync(vop->dev);
	return ret;
}

static void rockchip_drm_set_win_enabled(struct drm_crtc *crtc, bool enabled)
{
        struct vop *vop = to_vop(crtc);
        int i;

        spin_lock(&vop->reg_lock);

        for (i = 0; i < vop->data->win_size; i++) {
                struct vop_win *vop_win = &vop->win[i];
                const struct vop_win_data *win = vop_win->data;

                VOP_WIN_SET(vop, win, enable,
                            enabled && (vop->win_enabled & BIT(i)));
        }
        vop_cfg_done(vop);

        spin_unlock(&vop->reg_lock);
}

/*
 * A mode set or a resume loads the memory bus at once, and the DDR
 * governor raises the DDR rate only at its next sample: at the lowest rate
 * the first frames of a large mode run dry (RK3399, 3440x1440 at 200 MHz).
 * Hold the DDR devfreq named by the VOP's "rockchip,dmc-devfreq" at the SoC's
 * floor while the CRTC is on. The devfreq is looked up at the first enable,
 * so a DDR driver that probes after the VOP still gets the request.
 *
 * By default the floor is the DDR's TOP rate, which stops DDR rate changes
 * while a CRTC is on: an RK3399 DDR switch idles the VOPs' bus for longer
 * than a frame's vertical blanking at large modes (3440x1440 at 60 Hz has
 * about 460 us), so each switch costs a lost frame. ddr_pin_max=0 (writable
 * at runtime) falls back to the SoC floor and lets the governor scale again.
 */
static bool vop_ddr_pin_max = true;
static LIST_HEAD(vop_ddr_list);
static DEFINE_MUTEX(vop_ddr_lock);

static s32 vop_ddr_floor_value(struct vop *vop)
{
	if (!vop->ddr_on)
		return PM_QOS_MIN_FREQUENCY_DEFAULT_VALUE;
	if (vop_ddr_pin_max && vop->ddr_top_khz)
		return vop->ddr_top_khz;
	return vop->data->ddr_floor_khz;
}

static int vop_ddr_pin_max_set(const char *val, const struct kernel_param *kp)
{
	struct vop *vop;
	int ret;

	mutex_lock(&vop_ddr_lock);
	ret = param_set_bool(val, kp);
	if (!ret)
		list_for_each_entry(vop, &vop_ddr_list, ddr_node)
			dev_pm_qos_update_request(&vop->ddr_floor,
						  vop_ddr_floor_value(vop));
	mutex_unlock(&vop_ddr_lock);
	return ret;
}

static const struct kernel_param_ops vop_ddr_pin_max_ops = {
	.set = vop_ddr_pin_max_set,
	.get = param_get_bool,
};
module_param_cb(ddr_pin_max, &vop_ddr_pin_max_ops, &vop_ddr_pin_max, 0644);
MODULE_PARM_DESC(ddr_pin_max,
		 "Hold the DDR devfreq at its top rate while a CRTC is on (default: 1; 0: the SoC floor, the governor scales)");

/*
 * A BL31 built to time DDR switches into VOP_BIG's blanking waits for a line
 * flag 100 lines before dsp_vact_end, with every CPU stopped -- on average
 * half a frame. Called by the DDR clock before it stops the machine, this
 * sleeps until ddr_sync_lead_us before the next dsp_vact_end instead, so
 * BL31's wait shrinks to the lead. BL31 still waits for its own flag, so a
 * wrong lead costs stall time, never a mistimed switch. 0 (the default) skips
 * the sleep: a BL31 built without the vblank sync does not wait at all.
 *
 * The frame-start timestamp is not the scan's own: interrupt and idle-exit
 * latency, and BL31's work before its wait, put the first arrival about a
 * millisecond off at 3440x1440. So the lead only starts the loop: BL31
 * reports each switch's wait, and the next sleep moves by half its error
 * against ddr_sync_margin_us -- arriving that long before the flag leaves
 * room for the jitter, since arriving after it costs a frame: a whole one
 * spent stopped, or with a BL31 that refuses a late switch, a retry on the
 * next. Against such a BL31, 150 us stalls less than 250 us, and below
 * 100 us the retries climb.
 */
static unsigned int vop_ddr_sync_lead_us;
module_param_named(ddr_sync_lead_us, vop_ddr_sync_lead_us, uint, 0644);
MODULE_PARM_DESC(ddr_sync_lead_us,
		 "Start a DDR switch this many us before VOP_BIG's active-video end, before feedback (default: 0, off)");
/*
 * 30 us goes with the scan-line spin below, the stop it starts early
 * (ddr_sync_stop_lines) and that stop's deadline within a line
 * (ddr_sync_stop_frac), which narrow the arrival spread, and with a BL31 that
 * refuses an arrival past its anchor line, which turns a late one into a
 * retry; with ddr_sync_stop_frac off set this to 40, with ddr_sync_stop_lines
 * at 0 to 60, and with ddr_sync_scan_us at 0 to 150.
 */
static unsigned int vop_ddr_sync_margin_us = 30;
module_param_named(ddr_sync_margin_us, vop_ddr_sync_margin_us, uint, 0644);
MODULE_PARM_DESC(ddr_sync_margin_us,
		 "BL31 line-flag wait the DDR switch sync aims for (default: 30; 40 without ddr_sync_stop_frac, 60 without ddr_sync_stop_lines, 150 without ddr_sync_scan_us)");
/*
 * The frame-start timestamp is taken in the vblank interrupt, so a CPU deep
 * in idle stamps it late by its exit latency -- the same delay that wakes the
 * sync's sleep a median ~260 us and up to 1.6 ms late -- and a late stamp moves
 * the target as much. Holding the CPUs' exit latency down from before the
 * fresh frame until the switch takes that jitter out of the stamp (at 0 us,
 * 1 of 240 switches waited a frame against 3, mean stall 3803 against 4152
 * us). It is held only while a lead is set; negative leaves CPU idle alone.
 */
static int vop_ddr_sync_cpu_latency_us;
module_param_named(ddr_sync_cpu_latency_us, vop_ddr_sync_cpu_latency_us, int, 0644);
MODULE_PARM_DESC(ddr_sync_cpu_latency_us,
		 "CPU exit latency limit held over the DDR switch sync, in us (default: 0; negative: none)");
/*
 * The sleep's target is a time computed from the frame-start timestamp, and
 * both that stamp and the timer's wake-up are late by a varying amount, so the
 * arrival at BL31 spreads over about 200 us and the margin has to cover it.
 * With a scan window set, the sync wakes that much earlier and spins on
 * VOP_BIG's own scan line (VOP_STATUS) until it reaches the target's line,
 * on this CPU only and preemptible, leaving the jitter of stop_machine's start.
 */
/* RK3399_VOP_STATUS: only RK3399's VOP_BIG sets ddr_switch_sync */
#define VOP_DDR_SYNC_STATUS	0x02a4
#define VOP_DDR_SYNC_LINE	GENMASK(12, 0)
static unsigned int vop_ddr_sync_scan_us = 300;
module_param_named(ddr_sync_scan_us, vop_ddr_sync_scan_us, uint, 0644);
MODULE_PARM_DESC(ddr_sync_scan_us,
		 "Wake this many us early and spin to the DDR switch sync's scan line (default: 300; 0: off)");
/*
 * A wake past the target line by more than half the margin goes to BL31
 * late: after its line flag it is refused (a stall, then a retry), and in
 * the blanking after vact_end BL31 holds every CPU a whole frame for the
 * next flag (measured: scan line 1475 against 1443, vact_end 1478, then a
 * 16.4 ms flag wait). Sleep to the target line of the next frame instead,
 * with no CPU stopped; up to two tries.
 */
static bool vop_ddr_sync_late_resleep = true;
module_param_named(ddr_sync_late_resleep, vop_ddr_sync_late_resleep, bool, 0644);
MODULE_PARM_DESC(ddr_sync_late_resleep,
		 "Sleep to the next frame when the DDR switch sync wakes past its scan line (default: on)");
/*
 * Spin only to this many lines before the target line and hand the DDR clock
 * the target's time, from the line edge just seen: the machine stops in those
 * lines, and the switching CPU spins out the rest inside the stop. The stop's
 * launch, 24-87 us, then no longer moves the arrival at BL31. 8 lines (90 us
 * at 3440x1440@60) cover the launch and the hook's own exit; 5 did not.
 */
static unsigned int vop_ddr_sync_stop_lines = 8;
module_param_named(ddr_sync_stop_lines, vop_ddr_sync_stop_lines, uint, 0644);
MODULE_PARM_DESC(ddr_sync_stop_lines,
		 "Lines before the DDR switch sync's scan line to stop the machine, spinning to it inside the stop (default: 8; 0: off; needs ddr_sync_scan_us)");
/*
 * The scan line is a whole line, 11.258 us at 3440x1440@60, so a deadline at
 * its edge moves only when the feedback crosses a line. With this on, the
 * deadline also carries the target's place within its line, so every step of
 * the feedback moves the arrival.
 */
static bool vop_ddr_sync_stop_frac = true;
module_param_named(ddr_sync_stop_frac, vop_ddr_sync_stop_frac, bool, 0644);
MODULE_PARM_DESC(ddr_sync_stop_frac,
		 "Add the target's place within its scan line to the DDR switch sync's stop deadline (default: on; needs ddr_sync_stop_lines)");

/*
 * Spin until the scan reaches the target line. A first read at or past it (a
 * late wake) does not spin; a line below the first read is the next frame's,
 * and twice the window bounds a scan that stops.
 */
static u32 vop_ddr_sync_spin(struct vop *vop, u32 first_line, u32 target_line,
			     ktime_t woke, unsigned int scan_us)
{
	ktime_t spin_end = ktime_add_us(woke, 2 * scan_us);
	u32 line = first_line;

	while (line < target_line && line >= first_line &&
	       ktime_before(ktime_get(), spin_end)) {
		cpu_relax();
		line = readl(vop->regs + VOP_DDR_SYNC_STATUS) &
		       VOP_DDR_SYNC_LINE;
	}
	return line;
}

static ktime_t vop_ddr_switch_sync(void *data, int last_wait_us)
{
	struct vop *vop = data;
	struct drm_crtc *crtc = &vop->crtc;
	unsigned int lead_us = READ_ONCE(vop_ddr_sync_lead_us);
	s64 margin_ns = (s64)READ_ONCE(vop_ddr_sync_margin_us) * NSEC_PER_USEC;
	int cpu_latency_us = READ_ONCE(vop_ddr_sync_cpu_latency_us);
	unsigned int scan_us = READ_ONCE(vop_ddr_sync_scan_us);
	unsigned int stop_lines = READ_ONCE(vop_ddr_sync_stop_lines);
	bool stop_frac = READ_ONCE(vop_ddr_sync_stop_frac);
	struct pm_qos_request cpu_qos = {};
	struct drm_vblank_crtc *vblank;
	const struct drm_display_mode *mode;
	bool late_resleep = READ_ONCE(vop_ddr_sync_late_resleep);
	ktime_t frame_start, target, earliest, woke, deadline = 0;
	s64 frame_ns, line_ns, early_ns, frac_ns = 0;
	u32 line = 0, first_line = 0, target_line = 0, frame_lines, resleeps = 0;
	u32 stop = 0;
	u64 count;

	/* an error is a CRTC whose vblank is off: nothing to time against */
	if (!lead_us || drm_crtc_vblank_get(crtc))
		return 0;
	if (cpu_latency_us >= 0)
		cpu_latency_qos_add_request(&cpu_qos, cpu_latency_us);

	/*
	 * The interrupt may have been off until the get above, so wait for a
	 * fresh frame-start timestamp. A frame takes at most tens of ms; a
	 * CRTC that stops meanwhile just ends the wait.
	 */
	count = drm_crtc_vblank_count(crtc);
	if (!wait_event_timeout(*drm_crtc_vblank_waitqueue(crtc),
				drm_crtc_vblank_count(crtc) != count,
				msecs_to_jiffies(100)))
		goto out;
	drm_crtc_vblank_count_and_time(crtc, &frame_start);

	vblank = drm_crtc_vblank_crtc(crtc);
	mode = &vblank->hwmode;
	frame_ns = vblank->framedur_ns;
	line_ns = vblank->linedur_ns;
	if (frame_ns <= 0 || line_ns <= 0)
		goto out;

	/* a new mode or a new lead starts the loop again */
	if (frame_ns != vop->ddr_sync_frame_ns ||
	    lead_us != vop->ddr_sync_lead_us) {
		vop->ddr_sync_frame_ns = frame_ns;
		vop->ddr_sync_lead_us = lead_us;
		vop->ddr_sync_adj_ns = 0;
	} else if (last_wait_us == ROCKCHIP_DDRCLK_SYNC_LATE) {
		/* refused as late, by an unknown amount: a margin earlier */
		vop->ddr_sync_adj_ns = max(vop->ddr_sync_adj_ns - margin_ns,
					   -frame_ns / 2);
	} else if (last_wait_us >= 0) {
		/* a wait past half a frame is an arrival after the flag */
		early_ns = (s64)last_wait_us * NSEC_PER_USEC;
		if (early_ns > frame_ns / 2)
			early_ns -= frame_ns;
		vop->ddr_sync_adj_ns = clamp(vop->ddr_sync_adj_ns +
					     (early_ns - margin_ns) / 2,
					     -frame_ns / 2, frame_ns / 2);
	}

	/* frame start is the vsync edge; dsp_vact_end is counted from it */
	target = ktime_add_ns(frame_start,
			      (s64)(mode->vtotal - mode->vsync_start +
				    mode->vdisplay) * line_ns -
			      (s64)lead_us * NSEC_PER_USEC +
			      vop->ddr_sync_adj_ns);
	earliest = ktime_add_us(ktime_get(), 50 + scan_us);
	while (ktime_before(target, earliest))
		target = ktime_add_ns(target, frame_ns);
	if (scan_us) {
		/* the target's scan line, counted from the vsync edge */
		s64 in_frame = ktime_to_ns(ktime_sub(target, frame_start));
		s32 rem;

		div_s64_rem(in_frame, (s32)frame_ns, &rem);
		target_line = div_s64(rem, line_ns);
		target = ktime_sub_us(target, scan_us);
		/* spin to the stop's line; the target is handed on below */
		if (stop_lines < target_line) {
			stop = stop_lines;
			if (stop_frac)
				frac_ns = rem - (s64)target_line * line_ns;
		}
		target_line -= stop;
	}

	set_current_state(TASK_UNINTERRUPTIBLE);
	schedule_hrtimeout_range(&target, 20 * NSEC_PER_USEC, HRTIMER_MODE_ABS);
	woke = ktime_get();
	if (scan_us) {
		first_line = readl(vop->regs + VOP_DDR_SYNC_STATUS) &
			     VOP_DDR_SYNC_LINE;
		/*
		 * The timestamp can be a frame off, and then the wake lands
		 * early in a frame, far below the target line: sleep again to
		 * that line in this frame rather than spin out the window.
		 */
		if (first_line < target_line &&
		    (s64)(target_line - first_line) * line_ns >
		    2 * (s64)scan_us * NSEC_PER_USEC) {
			ktime_t again = ktime_add_ns(woke,
					(s64)(target_line - first_line) * line_ns -
					(s64)scan_us * NSEC_PER_USEC);

			set_current_state(TASK_UNINTERRUPTIBLE);
			schedule_hrtimeout_range(&again, 20 * NSEC_PER_USEC,
						 HRTIMER_MODE_ABS);
			woke = ktime_get();
			first_line = readl(vop->regs + VOP_DDR_SYNC_STATUS) &
				     VOP_DDR_SYNC_LINE;
		}
		line = vop_ddr_sync_spin(vop, first_line, target_line, woke,
					 scan_us);
		/*
		 * Past the target by more than half the margin: the next
		 * frame's target line, timed from the scan line just read
		 * (the frame-start stamp is what put this wake late).
		 */
		frame_lines = div_s64(frame_ns, line_ns);
		while (late_resleep && resleeps < 2 && line > target_line &&
		       line < frame_lines &&
		       (s64)(line - target_line) * line_ns > margin_ns / 2) {
			ktime_t again = ktime_add_ns(ktime_get(),
					(s64)(frame_lines - line + target_line) *
					line_ns - (s64)scan_us * NSEC_PER_USEC);

			resleeps++;
			set_current_state(TASK_UNINTERRUPTIBLE);
			schedule_hrtimeout_range(&again, 20 * NSEC_PER_USEC,
						 HRTIMER_MODE_ABS);
			woke = ktime_get();
			first_line = readl(vop->regs + VOP_DDR_SYNC_STATUS) &
				     VOP_DDR_SYNC_LINE;
			line = vop_ddr_sync_spin(vop, first_line, target_line,
						 woke, scan_us);
		}
		/*
		 * The target's time from the line just read: at the stop's
		 * line edge, exactly stop lines on; read past it, what is
		 * left to the target; with ddr_sync_stop_frac, plus the
		 * target's place within its line. At or past the target, none.
		 */
		if (stop && line >= target_line && line < target_line + stop)
			deadline = ktime_add_ns(ktime_get(),
					(s64)(target_line + stop - line) *
					line_ns + frac_ns);
	}
	dev_dbg(vop->dev, "ddr sync: last wait %d us, adjust %lld us, slept to %lld us after frame start, woke %lld us late (frame %lld ns, line %lld ns, vact_end line %d), scan line %u to %u for %u, spun %lld us, re-slept %u, stop %u lines early %lld us to the deadline\n",
		last_wait_us, div_s64(vop->ddr_sync_adj_ns, NSEC_PER_USEC),
		ktime_us_delta(target, frame_start),
		ktime_us_delta(woke, target),
		frame_ns, line_ns,
		mode->vtotal - mode->vsync_start + mode->vdisplay,
		first_line, line, target_line,
		ktime_us_delta(ktime_get(), woke), resleeps, stop,
		deadline ? ktime_us_delta(deadline, ktime_get()) : 0);
out:
	if (cpu_latency_qos_request_active(&cpu_qos))
		cpu_latency_qos_remove_request(&cpu_qos);
	drm_crtc_vblank_put(crtc);
	return deadline;
}

static void vop_ddr_floor_set(struct vop *vop, bool on)
{
	struct devfreq *df;

	if (!vop->data->ddr_floor_khz)
		return;

	mutex_lock(&vop_ddr_lock);
	if (!vop->ddr_dev) {
		if (!on)
			goto out;
		df = devfreq_get_devfreq_by_phandle(vop->dev,
						    "rockchip,dmc-devfreq", 0);
		if (IS_ERR(df))
			goto out;
		vop->ddr_dev = get_device(df->dev.parent);
		if (dev_pm_qos_add_request(vop->ddr_dev, &vop->ddr_floor,
					   DEV_PM_QOS_MIN_FREQUENCY,
					   PM_QOS_MIN_FREQUENCY_DEFAULT_VALUE) < 0) {
			put_device(vop->ddr_dev);
			vop->ddr_dev = NULL;
			goto out;
		}
		list_add(&vop->ddr_node, &vop_ddr_list);
		/* the DDR's top rate, from the OPP table its driver owns */
		{
			unsigned long f = ULONG_MAX;
			struct dev_pm_opp *opp;

			opp = dev_pm_opp_find_freq_floor(vop->ddr_dev, &f);
			if (!IS_ERR(opp)) {
				dev_pm_opp_put(opp);
				vop->ddr_top_khz = f / HZ_PER_KHZ;
			}
		}
	}

	vop->ddr_on = on;
	dev_pm_qos_update_request(&vop->ddr_floor, vop_ddr_floor_value(vop));
out:
	mutex_unlock(&vop_ddr_lock);
}

static void vop_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct vop *vop = to_vop(crtc);

	WARN_ON(vop->event);

	/* before vblank_off and the IOMMU detach: a capture must not outlive them */
	vop_wb_abort(vop);

	if (crtc->state->self_refresh_active) {
		rockchip_drm_set_win_enabled(crtc, false);
		goto out;
	}

	mutex_lock(&vop->vop_lock);

	drm_crtc_vblank_off(crtc);

	/*
	 * Vop standby will take effect at end of current frame,
	 * if dsp hold valid irq happen, it means standby complete.
	 *
	 * we must wait standby complete when we want to disable aclk,
	 * if not, memory bus maybe dead.
	 */
	reinit_completion(&vop->dsp_hold_completion);
	vop_dsp_hold_valid_irq_enable(vop);

	spin_lock(&vop->reg_lock);

	VOP_REG_SET(vop, common, standby, 1);

	spin_unlock(&vop->reg_lock);

	if (!wait_for_completion_timeout(&vop->dsp_hold_completion,
					 msecs_to_jiffies(200)))
		WARN(1, "%s: timed out waiting for DSP hold", crtc->name);

	vop_dsp_hold_valid_irq_disable(vop);

	vop->is_enabled = false;

	/*
	 * vop standby complete, so iommu detach is safe.
	 */
	rockchip_drm_dma_detach_device(vop->drm_dev, vop->dev);

	clk_disable(vop->dclk);
	vop_core_clks_disable(vop);
	pm_runtime_put(vop->dev);

	vop_ddr_floor_set(vop, false);

	mutex_unlock(&vop->vop_lock);
	vop_wb_ext_notify(vop, false);

out:
	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		spin_unlock_irq(&crtc->dev->event_lock);

		crtc->state->event = NULL;
	}
}

static inline bool rockchip_afbc(u64 modifier)
{
	return modifier == ROCKCHIP_AFBC_MOD;
}

static bool rockchip_mod_supported(struct drm_plane *plane,
				   u32 format, u64 modifier)
{
	if (modifier == DRM_FORMAT_MOD_LINEAR)
		return true;

	if (!rockchip_afbc(modifier)) {
		DRM_DEBUG_KMS("Unsupported format modifier 0x%llx\n", modifier);

		return false;
	}

	return vop_convert_afbc_format(format) >= 0;
}

/* A window whose YUV to RGB matrix can be chosen, by select field or by coefficients. */
static bool vop_win_has_csc(const struct vop_win *vop_win)
{
	const struct vop_win_yuv2yuv_data *win_yuv2yuv = vop_win->yuv2yuv_data;

	return VOP_WIN_HAS_REG(vop_win->data, csc_mode) ||
	       (win_yuv2yuv && win_yuv2yuv->phy->y2r_coefficients[0].mask);
}

/* The hardware's matrix for a YUV plane state, or -EINVAL if it has none. */
static int vop_plane_csc_mode(const struct drm_plane_state *state)
{
	if (state->color_range == DRM_COLOR_YCBCR_FULL_RANGE)
		return state->color_encoding == DRM_COLOR_YCBCR_BT601 ?
		       VOP_CSC_BT601F : -EINVAL;

	switch (state->color_encoding) {
	case DRM_COLOR_YCBCR_BT601:
		return VOP_CSC_BT601L;
	case DRM_COLOR_YCBCR_BT709:
		return VOP_CSC_BT709L;
	case DRM_COLOR_YCBCR_BT2020:
		return VOP_CSC_BT2020L;
	default:
		return -EINVAL;
	}
}

static int vop_plane_atomic_check(struct drm_plane *plane,
			   struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_plane_state = drm_atomic_get_new_plane_state(state,
										 plane);
	struct drm_crtc *crtc = new_plane_state->crtc;
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb = new_plane_state->fb;
	struct vop_win *vop_win = to_vop_win(plane);
	const struct vop_win_data *win = vop_win->data;
	int ret;
	int min_scale = win->phy->scl ? FRAC_16_16(1, 8) :
					DRM_PLANE_NO_SCALING;
	int max_scale = win->phy->scl ? FRAC_16_16(8, 1) :
					DRM_PLANE_NO_SCALING;

	if (!crtc || WARN_ON(!fb))
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(new_plane_state, crtc_state,
						  min_scale, max_scale,
						  true, true);
	if (ret)
		return ret;

	if (!new_plane_state->visible)
		return 0;

	ret = vop_convert_format(fb->format->format);
	if (ret < 0)
		return ret;

	/*
	 * Src.x1 can be odd when do clip, but yuv plane start point
	 * need align with 2 pixel.
	 */
	if (fb->format->is_yuv && ((new_plane_state->src.x1 >> 16) % 2)) {
		DRM_DEBUG_KMS("Invalid Source: Yuv format not support odd xpos\n");
		return -EINVAL;
	}

	if (fb->format->is_yuv && new_plane_state->rotation & DRM_MODE_REFLECT_Y) {
		DRM_DEBUG_KMS("Invalid Source: Yuv format does not support this rotation\n");
		return -EINVAL;
	}

	if (fb->format->is_yuv && vop_win_has_csc(vop_win) &&
	    vop_plane_csc_mode(new_plane_state) < 0) {
		DRM_DEBUG_KMS("No matrix for YUV encoding %d range %d\n",
			      new_plane_state->color_encoding, new_plane_state->color_range);
		return -EINVAL;
	}

	if (rockchip_afbc(fb->modifier)) {
		struct vop *vop = to_vop(crtc);

		if (!vop->data->afbc) {
			DRM_DEBUG_KMS("vop does not support AFBC\n");
			return -EINVAL;
		}

		ret = vop_convert_afbc_format(fb->format->format);
		if (ret < 0)
			return ret;

		/*
		 * Past the decoder's width the scanout is noise, and it corrupts
		 * the writeback the same way: a 3440 wide AFBC plane on the
		 * RK3399 was noise from source pixel 2560 on.
		 */
		if (vop->data->afbc->max_width &&
		    drm_rect_width(&new_plane_state->src) >> 16 >
		    vop->data->afbc->max_width) {
			DRM_DEBUG_KMS("AFBC source width %d > %u\n",
				      drm_rect_width(&new_plane_state->src) >> 16,
				      vop->data->afbc->max_width);
			return -EINVAL;
		}

		if (new_plane_state->src.x1 || new_plane_state->src.y1) {
			DRM_DEBUG_KMS("AFBC does not support offset display, " \
				      "xpos=%d, ypos=%d, offset=%d\n",
				      new_plane_state->src.x1, new_plane_state->src.y1,
				      fb->offsets[0]);
			return -EINVAL;
		}

		if (new_plane_state->rotation && new_plane_state->rotation != DRM_MODE_ROTATE_0) {
			DRM_DEBUG_KMS("No rotation support in AFBC, rotation=%d\n",
				      new_plane_state->rotation);
			return -EINVAL;
		}
	}

	return 0;
}

static void vop_plane_atomic_disable(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *old_state = drm_atomic_get_old_plane_state(state,
									   plane);
	struct vop_win *vop_win = to_vop_win(plane);
	struct vop *vop = to_vop(old_state->crtc);

	if (!old_state->crtc)
		return;

	spin_lock(&vop->reg_lock);

	vop_win_disable(vop, vop_win);

	spin_unlock(&vop->reg_lock);
}

static void vop_plane_atomic_update(struct drm_plane *plane,
		struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state,
									   plane);
	struct drm_crtc *crtc = new_state->crtc;
	struct vop_win *vop_win = to_vop_win(plane);
	const struct vop_win_data *win = vop_win->data;
	const struct vop_win_yuv2yuv_data *win_yuv2yuv = vop_win->yuv2yuv_data;
	struct vop *vop = to_vop(new_state->crtc);
	struct drm_framebuffer *fb = new_state->fb;
	unsigned int actual_w, actual_h;
	unsigned int dsp_stx, dsp_sty;
	uint32_t act_info, dsp_info, dsp_st;
	struct drm_rect *src = &new_state->src;
	struct drm_rect *dest = &new_state->dst;
	struct drm_gem_object *obj, *uv_obj;
	struct rockchip_gem_object *rk_obj, *rk_uv_obj;
	unsigned long offset;
	dma_addr_t dma_addr;
	int csc = VOP_CSC_BT601L;
	uint32_t val;
	bool rb_swap, uv_swap;
	int win_index = VOP_WIN_TO_INDEX(vop_win);
	int format;
	int is_yuv = fb->format->is_yuv;
	int i;

	/*
	 * can't update plane when vop is disabled.
	 */
	if (WARN_ON(!crtc))
		return;

	if (WARN_ON(!vop->is_enabled))
		return;

	if (!new_state->visible) {
		vop_plane_atomic_disable(plane, state);
		return;
	}

	obj = fb->obj[0];
	rk_obj = to_rockchip_obj(obj);

	actual_w = drm_rect_width(src) >> 16;
	actual_h = drm_rect_height(src) >> 16;
	act_info = (actual_h - 1) << 16 | ((actual_w - 1) & 0xffff);

	dsp_info = (drm_rect_height(dest) - 1) << 16;
	dsp_info |= (drm_rect_width(dest) - 1) & 0xffff;

	dsp_stx = dest->x1 + crtc->mode.htotal - crtc->mode.hsync_start;
	dsp_sty = dest->y1 + crtc->mode.vtotal - crtc->mode.vsync_start;
	dsp_st = dsp_sty << 16 | (dsp_stx & 0xffff);

	if (fb->format->char_per_block[0])
		offset = drm_format_info_min_pitch(fb->format, 0,
						   src->x1 >> 16);
	else
		offset = (src->x1 >> 16) * fb->format->cpp[0];

	offset += (src->y1 >> 16) * fb->pitches[0];
	dma_addr = rk_obj->dma_addr + offset + fb->offsets[0];

	/*
	 * For y-mirroring we need to move address
	 * to the beginning of the last line.
	 */
	if (new_state->rotation & DRM_MODE_REFLECT_Y)
		dma_addr += (actual_h - 1) * fb->pitches[0];

	format = vop_convert_format(fb->format->format);

	spin_lock(&vop->reg_lock);

	if (rockchip_afbc(fb->modifier)) {
		int afbc_format = vop_convert_afbc_format(fb->format->format);

		VOP_AFBC_SET(vop, format, afbc_format | AFBC_TILE_16x16);
		VOP_AFBC_SET(vop, hreg_block_split, 0);
		VOP_AFBC_SET(vop, win_sel, VOP_WIN_TO_INDEX(vop_win));
		VOP_AFBC_SET(vop, hdr_ptr, dma_addr);
		VOP_AFBC_SET(vop, pic_size, act_info);
	}

	VOP_WIN_SET(vop, win, format, format);
	VOP_WIN_SET(vop, win, fmt_10, is_fmt_10(fb->format->format));
	VOP_WIN_SET(vop, win, yrgb_vir, DIV_ROUND_UP(fb->pitches[0], 4));
	VOP_WIN_SET(vop, win, yrgb_mst, dma_addr);
	VOP_WIN_YUV2YUV_SET(vop, win_yuv2yuv, y2r_en, is_yuv);
	VOP_WIN_SET(vop, win, y_mir_en,
		    (new_state->rotation & DRM_MODE_REFLECT_Y) ? 1 : 0);
	VOP_WIN_SET(vop, win, x_mir_en,
		    (new_state->rotation & DRM_MODE_REFLECT_X) ? 1 : 0);

	if (is_yuv) {
		uv_obj = fb->obj[1];
		rk_uv_obj = to_rockchip_obj(uv_obj);

		if (fb->format->char_per_block[1])
			offset = drm_format_info_min_pitch(fb->format, 1,
							   src->x1 >> 16);
		else
			offset = (src->x1 >> 16) * fb->format->cpp[1];
		offset /= fb->format->hsub;
		offset += (src->y1 >> 16) * fb->pitches[1] / fb->format->vsub;

		dma_addr = rk_uv_obj->dma_addr + offset + fb->offsets[1];
		VOP_WIN_SET(vop, win, uv_vir, DIV_ROUND_UP(fb->pitches[1], 4));
		VOP_WIN_SET(vop, win, uv_mst, dma_addr);

		if (vop_win_has_csc(vop_win))
			csc = vop_plane_csc_mode(new_state);

		for (i = 0; i < NUM_YUV2YUV_COEFFICIENTS; i++) {
			VOP_WIN_YUV2YUV_COEFFICIENT_SET(vop,
							win_yuv2yuv,
							y2r_coefficients[i],
							vop_yuv2rgb[csc][i]);
		}

		uv_swap = has_uv_swapped(fb->format->format);
		VOP_WIN_SET(vop, win, uv_swap, uv_swap);

		if (VOP_WIN_HAS_REG(win, csc_mode))
			VOP_WIN_SET(vop, win, csc_mode, csc);
	}

	if (win->phy->scl)
		scl_vop_cal_scl_fac(vop, win, actual_w, actual_h,
				    drm_rect_width(dest), drm_rect_height(dest),
				    fb->format);

	VOP_WIN_SET(vop, win, act_info, act_info);
	VOP_WIN_SET(vop, win, dsp_info, dsp_info);
	VOP_WIN_SET(vop, win, dsp_st, dsp_st);

	rb_swap = has_rb_swapped(vop->data->version, fb->format->format);
	VOP_WIN_SET(vop, win, rb_swap, rb_swap);

	/*
	 * Blending win0 with the background color doesn't seem to work
	 * correctly. We only get the background color, no matter the contents
	 * of the win0 framebuffer.  However, blending pre-multiplied color
	 * with the default opaque black default background color is a no-op,
	 * so we can just disable blending to get the correct result.
	 */
	if (fb->format->has_alpha && win_index > 0) {
		VOP_WIN_SET(vop, win, dst_alpha_ctl,
			    DST_FACTOR_M0(ALPHA_SRC_INVERSE));
		val = SRC_ALPHA_EN(1) | SRC_COLOR_M0(ALPHA_SRC_PRE_MUL) |
			SRC_ALPHA_M0(ALPHA_STRAIGHT) |
			SRC_BLEND_M0(ALPHA_PER_PIX) |
			SRC_ALPHA_CAL_M0(ALPHA_NO_SATURATION) |
			SRC_FACTOR_M0(ALPHA_ONE);
		VOP_WIN_SET(vop, win, src_alpha_ctl, val);

		VOP_WIN_SET(vop, win, alpha_pre_mul, ALPHA_SRC_PRE_MUL);
		VOP_WIN_SET(vop, win, alpha_mode, ALPHA_PER_PIX);
		VOP_WIN_SET(vop, win, alpha_en, 1);
	} else {
		VOP_WIN_SET(vop, win, src_alpha_ctl, SRC_ALPHA_EN(0));
		VOP_WIN_SET(vop, win, alpha_en, 0);
	}

	VOP_WIN_SET(vop, win, enable, 1);
	vop->win_enabled |= BIT(win_index);
	spin_unlock(&vop->reg_lock);
}

static int vop_plane_atomic_async_check(struct drm_plane *plane,
					struct drm_atomic_commit *state, bool flip)
{
	struct drm_plane_state *new_plane_state = drm_atomic_get_new_plane_state(state,
										 plane);
	struct vop_win *vop_win = to_vop_win(plane);
	const struct vop_win_data *win = vop_win->data;
	int min_scale = win->phy->scl ? FRAC_16_16(1, 8) :
					DRM_PLANE_NO_SCALING;
	int max_scale = win->phy->scl ? FRAC_16_16(8, 1) :
					DRM_PLANE_NO_SCALING;
	struct drm_crtc_state *crtc_state;

	if (plane != new_plane_state->crtc->cursor)
		return -EINVAL;

	if (!plane->state)
		return -EINVAL;

	if (!plane->state->fb)
		return -EINVAL;

	crtc_state = drm_atomic_get_new_crtc_state(state,
						   new_plane_state->crtc);

	/* Special case for asynchronous cursor updates. */
	if (!crtc_state)
		crtc_state = plane->crtc->state;

	return drm_atomic_helper_check_plane_state(plane->state, crtc_state,
						   min_scale, max_scale,
						   true, true);
}

static void vop_plane_atomic_async_update(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state,
									   plane);
	struct vop *vop = to_vop(plane->state->crtc);
	struct drm_framebuffer *old_fb = plane->state->fb;

	plane->state->crtc_x = new_state->crtc_x;
	plane->state->crtc_y = new_state->crtc_y;
	plane->state->crtc_h = new_state->crtc_h;
	plane->state->crtc_w = new_state->crtc_w;
	plane->state->src_x = new_state->src_x;
	plane->state->src_y = new_state->src_y;
	plane->state->src_h = new_state->src_h;
	plane->state->src_w = new_state->src_w;
	swap(plane->state->fb, new_state->fb);

	if (vop->is_enabled) {
		vop_plane_atomic_update(plane, state);
		spin_lock(&vop->reg_lock);
		vop_cfg_done(vop);
		spin_unlock(&vop->reg_lock);

		/*
		 * A scanout can still be occurring, so we can't drop the
		 * reference to the old framebuffer. To solve this we get a
		 * reference to old_fb and set a worker to release it later.
		 * FIXME: if we perform 500 async_update calls before the
		 * vblank, then we can have 500 different framebuffers waiting
		 * to be released.
		 */
		if (old_fb && plane->state->fb != old_fb) {
			drm_framebuffer_get(old_fb);
			WARN_ON(drm_crtc_vblank_get(plane->state->crtc) != 0);
			drm_flip_work_queue(&vop->fb_unref_work, old_fb);
			set_bit(VOP_PENDING_FB_UNREF, &vop->pending);
		}
	}
}

static const struct drm_plane_helper_funcs plane_helper_funcs = {
	.atomic_check = vop_plane_atomic_check,
	.atomic_update = vop_plane_atomic_update,
	.atomic_disable = vop_plane_atomic_disable,
	.atomic_async_check = vop_plane_atomic_async_check,
	.atomic_async_update = vop_plane_atomic_async_update,
};

static const struct drm_plane_funcs vop_plane_funcs = {
	.update_plane	= drm_atomic_helper_update_plane,
	.disable_plane	= drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.atomic_create_state = drm_atomic_helper_plane_create_state,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
	.format_mod_supported = rockchip_mod_supported,
};

static int vop_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct vop *vop = to_vop(crtc);
	unsigned long flags;

	if (WARN_ON(!vop->is_enabled))
		return -EPERM;

	spin_lock_irqsave(&vop->irq_lock, flags);

	VOP_INTR_SET_TYPE(vop, clear, FS_INTR, 1);
	VOP_INTR_SET_TYPE(vop, enable, FS_INTR, 1);

	spin_unlock_irqrestore(&vop->irq_lock, flags);

	return 0;
}

static void vop_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct vop *vop = to_vop(crtc);
	unsigned long flags;

	if (WARN_ON(!vop->is_enabled))
		return;

	spin_lock_irqsave(&vop->irq_lock, flags);

	VOP_INTR_SET_TYPE(vop, enable, FS_INTR, 0);

	spin_unlock_irqrestore(&vop->irq_lock, flags);
}

static enum drm_mode_status vop_crtc_mode_valid(struct drm_crtc *crtc,
						const struct drm_display_mode *mode)
{
	struct vop *vop = to_vop(crtc);

	if (vop->data->max_output.width && mode->hdisplay > vop->data->max_output.width)
		return MODE_BAD_HVALUE;

	/* the tolerance dw_hdmi_rockchip_mode_valid() holds its reference clock to */
	if (vop->data->feature & VOP_FEATURE_FIXED_DCLK) {
		long want = mode->clock * 1000L;
		long rate = clk_round_rate(vop->dclk, want);

		if (rate <= 0 || abs(rate - want) > want / 1000)
			return MODE_NOCLOCK;
	}

	return MODE_OK;
}

static bool vop_crtc_mode_fixup(struct drm_crtc *crtc,
				const struct drm_display_mode *mode,
				struct drm_display_mode *adjusted_mode)
{
	struct vop *vop = to_vop(crtc);
	unsigned long rate;

	/*
	 * Clock craziness.
	 *
	 * Key points:
	 *
	 * - DRM works in kHz.
	 * - Clock framework works in Hz.
	 * - Rockchip's clock driver picks the clock rate that is the
	 *   same _OR LOWER_ than the one requested.
	 *
	 * Action plan:
	 *
	 * 1. Try to set the exact rate first, and confirm the clock framework
	 *    can provide it.
	 *
	 * 2. If the clock framework cannot provide the exact rate, we should
	 *    add 999 Hz to the requested rate.  That way if the clock we need
	 *    is 60000001 Hz (~60 MHz) and DRM tells us to make 60000 kHz then
	 *    the clock framework will actually give us the right clock.
	 *
	 * 3. Get the clock framework to round the rate for us to tell us
	 *    what it will actually make.
	 *
	 * 4. Store the rounded up rate so that we don't need to worry about
	 *    this in the actual clk_set_rate().
	 */
	rate = clk_round_rate(vop->dclk, adjusted_mode->clock * 1000UL);
	if (rate / 1000 != adjusted_mode->clock)
		rate = clk_round_rate(vop->dclk,
				      adjusted_mode->clock * 1000UL + 999);
	adjusted_mode->clock = DIV_ROUND_UP(rate, 1000);

	return true;
}

static bool vop_dsp_lut_is_enabled(struct vop *vop)
{
	return vop_read_reg(vop, 0, &vop->data->common->dsp_lut_en);
}

static u32 vop_lut_buffer_index(struct vop *vop)
{
	return vop_read_reg(vop, 0, &vop->data->common->lut_buffer_index);
}

static void vop_crtc_write_gamma_lut(struct vop *vop, struct drm_crtc *crtc)
{
	struct drm_color_lut *lut = crtc->state->gamma_lut->data;
	unsigned int i, bpc = ilog2(vop->data->lut_size);

	for (i = 0; i < crtc->gamma_size; i++) {
		u32 word;

		word = (drm_color_lut_extract(lut[i].red, bpc) << (2 * bpc)) |
		       (drm_color_lut_extract(lut[i].green, bpc) << bpc) |
			drm_color_lut_extract(lut[i].blue, bpc);
		writel(word, vop->lut_regs + i * 4);
	}
}

static void vop_crtc_gamma_set(struct vop *vop, struct drm_crtc *crtc,
			       struct drm_crtc_state *old_state)
{
	struct drm_crtc_state *state = crtc->state;
	unsigned int idle;
	u32 lut_idx, old_idx;
	int ret;

	if (!vop->lut_regs)
		return;

	if (!state->gamma_lut || !VOP_HAS_REG(vop, common, update_gamma_lut)) {
		/*
		 * To disable gamma (gamma_lut is null) or to write
		 * an update to the LUT, clear dsp_lut_en.
		 */
		spin_lock(&vop->reg_lock);
		VOP_REG_SET(vop, common, dsp_lut_en, 0);
		vop_cfg_done(vop);
		spin_unlock(&vop->reg_lock);

		/*
		 * In order to write the LUT to the internal memory,
		 * we need to first make sure the dsp_lut_en bit is cleared.
		 */
		ret = readx_poll_timeout(vop_dsp_lut_is_enabled, vop,
					 idle, !idle, 5, 30 * 1000);
		if (ret) {
			DRM_DEV_ERROR(vop->dev, "display LUT RAM enable timeout!\n");
			return;
		}

		if (!state->gamma_lut)
			return;
	} else {
		/*
		 * On RK3399 the gamma LUT can updated without clearing dsp_lut_en,
		 * by setting update_gamma_lut then waiting for lut_buffer_index change
		 */
		old_idx = vop_lut_buffer_index(vop);
	}

	spin_lock(&vop->reg_lock);
	vop_crtc_write_gamma_lut(vop, crtc);
	VOP_REG_SET(vop, common, dsp_lut_en, 1);
	VOP_REG_SET(vop, common, update_gamma_lut, 1);
	vop_cfg_done(vop);
	spin_unlock(&vop->reg_lock);

	if (VOP_HAS_REG(vop, common, update_gamma_lut)) {
		ret = readx_poll_timeout(vop_lut_buffer_index, vop,
					 lut_idx, lut_idx != old_idx, 5, 30 * 1000);
		if (ret) {
			DRM_DEV_ERROR(vop->dev, "gamma LUT update timeout!\n");
			return;
		}

		/*
		 * update_gamma_lut is auto cleared by HW, but write 0 to clear the bit
		 * in our backup of the regs.
		 */
		spin_lock(&vop->reg_lock);
		VOP_REG_SET(vop, common, update_gamma_lut, 0);
		spin_unlock(&vop->reg_lock);
	}
}

static void vop_crtc_atomic_begin(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state,
									  crtc);
	struct drm_crtc_state *old_crtc_state = drm_atomic_get_old_crtc_state(state,
									      crtc);
	struct vop *vop = to_vop(crtc);

	/*
	 * Only update GAMMA if the 'active' flag is not changed,
	 * otherwise it's updated by .atomic_enable.
	 */
	if (crtc_state->color_mgmt_changed &&
	    !crtc_state->active_changed)
		vop_crtc_gamma_set(vop, crtc, old_crtc_state);
}

static void vop_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct drm_crtc_state *old_state = drm_atomic_get_old_crtc_state(state,
									 crtc);
	struct vop *vop = to_vop(crtc);
	const struct vop_data *vop_data = vop->data;
	struct rockchip_crtc_state *s = to_rockchip_crtc_state(crtc->state);
	struct drm_display_mode *adjusted_mode = &crtc->state->adjusted_mode;
	u16 hsync_len = adjusted_mode->hsync_end - adjusted_mode->hsync_start;
	u16 hdisplay = adjusted_mode->hdisplay;
	u16 htotal = adjusted_mode->htotal;
	u16 hact_st = adjusted_mode->htotal - adjusted_mode->hsync_start;
	u16 hact_end = hact_st + hdisplay;
	u16 vdisplay = adjusted_mode->vdisplay;
	u16 vtotal = adjusted_mode->vtotal;
	u16 vsync_len = adjusted_mode->vsync_end - adjusted_mode->vsync_start;
	u16 vact_st = adjusted_mode->vtotal - adjusted_mode->vsync_start;
	u16 vact_end = vact_st + vdisplay;
	uint32_t pin_pol, val;
	int dither_bpc = s->output_bpc ? s->output_bpc : 10;
	int ret;

	if (old_state && old_state->self_refresh_active) {
		drm_crtc_vblank_on(crtc);
		vop_wb_up(vop);
		rockchip_drm_set_win_enabled(crtc, true);
		return;
	}

	mutex_lock(&vop->vop_lock);

	WARN_ON(vop->event);

	/* before scan-out starts, so the DDR is up for the first frame */
	vop_ddr_floor_set(vop, true);

	ret = vop_enable(crtc, old_state);
	if (ret) {
		vop_ddr_floor_set(vop, false);
		mutex_unlock(&vop->vop_lock);
		DRM_DEV_ERROR(vop->dev, "Failed to enable vop (%d)\n", ret);
		return;
	}
	pin_pol = (adjusted_mode->flags & DRM_MODE_FLAG_PHSYNC) ?
		   BIT(HSYNC_POSITIVE) : 0;
	pin_pol |= (adjusted_mode->flags & DRM_MODE_FLAG_PVSYNC) ?
		   BIT(VSYNC_POSITIVE) : 0;
	VOP_REG_SET(vop, output, pin_pol, pin_pol);
	VOP_REG_SET(vop, output, mipi_dual_channel_en, 0);

	switch (s->output_type) {
	case DRM_MODE_CONNECTOR_LVDS:
		VOP_REG_SET(vop, output, rgb_dclk_pol, 1);
		VOP_REG_SET(vop, output, rgb_pin_pol, pin_pol);
		VOP_REG_SET(vop, output, rgb_en, 1);
		break;
	case DRM_MODE_CONNECTOR_eDP:
		VOP_REG_SET(vop, output, edp_dclk_pol, 1);
		VOP_REG_SET(vop, output, edp_pin_pol, pin_pol);
		VOP_REG_SET(vop, output, edp_en, 1);
		break;
	case DRM_MODE_CONNECTOR_HDMIA:
		VOP_REG_SET(vop, output, hdmi_dclk_pol, 1);
		VOP_REG_SET(vop, output, hdmi_pin_pol, pin_pol);
		VOP_REG_SET(vop, output, hdmi_en, 1);
		break;
	case DRM_MODE_CONNECTOR_DSI:
		VOP_REG_SET(vop, output, mipi_dclk_pol, 1);
		VOP_REG_SET(vop, output, mipi_pin_pol, pin_pol);
		VOP_REG_SET(vop, output, mipi_en, 1);
		VOP_REG_SET(vop, output, mipi_dual_channel_en,
			    !!(s->output_flags & ROCKCHIP_OUTPUT_DSI_DUAL));
		break;
	case DRM_MODE_CONNECTOR_DisplayPort:
		VOP_REG_SET(vop, output, dp_dclk_pol, 0);
		VOP_REG_SET(vop, output, dp_pin_pol, pin_pol);
		VOP_REG_SET(vop, output, dp_en, 1);
		break;
	case DRM_MODE_CONNECTOR_TV:
	case DRM_MODE_CONNECTOR_Composite:
		/*
		 * The TVE (TV Encoder) on RK3328 sits at VOP + 0x3e00 and
		 * taps the VOP output data internally. Enable the RGB output
		 * path to feed data to the TVE block.
		 */
		VOP_REG_SET(vop, output, rgb_dclk_pol, 1);
		VOP_REG_SET(vop, output, rgb_pin_pol, pin_pol);
		VOP_REG_SET(vop, output, rgb_en, 1);
		break;
	default:
		DRM_DEV_ERROR(vop->dev, "unsupported connector_type [%d]\n",
			      s->output_type);
	}

	/*
	 * if vop is not support RGB10 output, need force RGB10 to RGB888.
	 */
	if (s->output_mode == ROCKCHIP_OUT_MODE_AAAA &&
	    !(vop_data->feature & VOP_FEATURE_OUTPUT_RGB10))
		s->output_mode = ROCKCHIP_OUT_MODE_P888;

	if (s->output_mode == ROCKCHIP_OUT_MODE_AAAA && dither_bpc <= 8)
		VOP_REG_SET(vop, common, pre_dither_down, 1);
	else
		VOP_REG_SET(vop, common, pre_dither_down, 0);

	if (dither_bpc == 6) {
		VOP_REG_SET(vop, common, dither_down_sel, DITHER_DOWN_ALLEGRO);
		VOP_REG_SET(vop, common, dither_down_mode, RGB888_TO_RGB666);
		VOP_REG_SET(vop, common, dither_down_en, 1);
	} else {
		VOP_REG_SET(vop, common, dither_down_en, 0);
	}

	VOP_REG_SET(vop, common, out_mode, s->output_mode);

	VOP_REG_SET(vop, modeset, htotal_pw, (htotal << 16) | hsync_len);
	val = hact_st << 16;
	val |= hact_end;
	VOP_REG_SET(vop, modeset, hact_st_end, val);
	VOP_REG_SET(vop, modeset, hpost_st_end, val);

	VOP_REG_SET(vop, modeset, vtotal_pw, (vtotal << 16) | vsync_len);
	val = vact_st << 16;
	val |= vact_end;
	VOP_REG_SET(vop, modeset, vact_st_end, val);
	VOP_REG_SET(vop, modeset, vpost_st_end, val);

	VOP_REG_SET(vop, intr, line_flag_num[0], vact_end);

	clk_set_rate(vop->dclk, adjusted_mode->clock * 1000UL);

	VOP_REG_SET(vop, common, standby, 0);
	/* the flags latched while the mode was being set are not a glitch */
	vop->underrun_armed = false;
	mutex_unlock(&vop->vop_lock);

	/*
	 * If we have a GAMMA LUT in the state, then let's make sure
	 * it's updated. We might be coming out of suspend,
	 * which means the LUT internal memory needs to be re-written.
	 */
	if (crtc->state->gamma_lut)
		vop_crtc_gamma_set(vop, crtc, old_state);
}

static bool vop_fs_irq_is_pending(struct vop *vop)
{
	return VOP_INTR_GET_TYPE(vop, status, FS_INTR);
}

static void vop_wait_for_irq_handler(struct vop *vop)
{
	bool pending;
	int ret;

	/*
	 * Spin until frame start interrupt status bit goes low, which means
	 * that interrupt handler was invoked and cleared it. The timeout of
	 * 10 msecs is really too long, but it is just a safety measure if
	 * something goes really wrong. The wait will only happen in the very
	 * unlikely case of a vblank happening exactly at the same time and
	 * shouldn't exceed microseconds range.
	 */
	ret = readx_poll_timeout_atomic(vop_fs_irq_is_pending, vop, pending,
					!pending, 0, 10 * 1000);
	if (ret)
		DRM_DEV_ERROR(vop->dev, "VOP vblank IRQ stuck for 10 ms\n");

	synchronize_irq(vop->irq);
}

static int vop_crtc_atomic_check(struct drm_crtc *crtc,
				 struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state,
									  crtc);
	struct vop *vop = to_vop(crtc);
	struct drm_plane *plane;
	struct drm_plane_state *plane_state;
	struct rockchip_crtc_state *s;
	int afbc_planes = 0;

	if (vop->lut_regs && crtc_state->color_mgmt_changed &&
	    crtc_state->gamma_lut) {
		unsigned int len;

		len = drm_color_lut_size(crtc_state->gamma_lut);
		if (len != crtc->gamma_size) {
			DRM_DEBUG_KMS("Invalid LUT size; got %d, expected %d\n",
				      len, crtc->gamma_size);
			return -EINVAL;
		}
	}

	drm_atomic_crtc_state_for_each_plane(plane, crtc_state) {
		plane_state =
			drm_atomic_get_plane_state(crtc_state->state, plane);
		if (IS_ERR(plane_state)) {
			DRM_DEBUG_KMS("Cannot get plane state for plane %s\n",
				      plane->name);
			return PTR_ERR(plane_state);
		}

		if (drm_is_afbc(plane_state->fb->modifier))
			++afbc_planes;
	}

	if (afbc_planes > 1) {
		DRM_DEBUG_KMS("Invalid number of AFBC planes; got %d, expected at most 1\n", afbc_planes);
		return -EINVAL;
	}

	s = to_rockchip_crtc_state(crtc_state);
	s->enable_afbc = afbc_planes > 0;

	return 0;
}

static void vop_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct drm_crtc_state *old_crtc_state = drm_atomic_get_old_crtc_state(state,
									      crtc);
	struct drm_atomic_commit *old_state = old_crtc_state->state;
	struct drm_plane_state *old_plane_state, *new_plane_state;
	struct vop *vop = to_vop(crtc);
	struct drm_plane *plane;
	struct rockchip_crtc_state *s;
	int i;

	if (WARN_ON(!vop->is_enabled))
		return;

	spin_lock(&vop->reg_lock);

	/* Enable AFBC if there is some AFBC window, disable otherwise. */
	s = to_rockchip_crtc_state(crtc->state);
	VOP_AFBC_SET(vop, enable, s->enable_afbc);
	vop_cfg_done(vop);

	/* a writeback job programmed by this commit is latched by that cfg_done */
	if (vop->wb_inited) {
		unsigned long flags;

		spin_lock_irqsave(&vop->irq_lock, flags);
		if (vop->wb_state == VOP_WB_QUEUED)
			vop->wb_state = VOP_WB_ARMED;
		spin_unlock_irqrestore(&vop->irq_lock, flags);
	}

	/* Ack the DMA transfer of the previous frame (RK3066). */
	if (VOP_HAS_REG(vop, common, dma_stop))
		VOP_REG_SET(vop, common, dma_stop, 0);

	spin_unlock(&vop->reg_lock);

	/*
	 * There is a (rather unlikely) possiblity that a vblank interrupt
	 * fired before we set the cfg_done bit. To avoid spuriously
	 * signalling flip completion we need to wait for it to finish.
	 */
	vop_wait_for_irq_handler(vop);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event) {
		WARN_ON(drm_crtc_vblank_get(crtc) != 0);
		WARN_ON(vop->event);

		vop->event = crtc->state->event;
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);

	for_each_oldnew_plane_in_state(old_state, plane, old_plane_state,
				       new_plane_state, i) {
		if (!old_plane_state->fb)
			continue;

		if (old_plane_state->fb == new_plane_state->fb)
			continue;

		drm_framebuffer_get(old_plane_state->fb);
		WARN_ON(drm_crtc_vblank_get(crtc) != 0);
		drm_flip_work_queue(&vop->fb_unref_work, old_plane_state->fb);
		set_bit(VOP_PENDING_FB_UNREF, &vop->pending);
	}
}

static const struct drm_crtc_helper_funcs vop_crtc_helper_funcs = {
	.mode_valid = vop_crtc_mode_valid,
	.mode_fixup = vop_crtc_mode_fixup,
	.atomic_check = vop_crtc_atomic_check,
	.atomic_begin = vop_crtc_atomic_begin,
	.atomic_flush = vop_crtc_atomic_flush,
	.atomic_enable = vop_crtc_atomic_enable,
	.atomic_disable = vop_crtc_atomic_disable,
};

static struct drm_crtc_state *vop_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct rockchip_crtc_state *rockchip_state;

	if (WARN_ON(!crtc->state))
		return NULL;

	rockchip_state = kmemdup(to_rockchip_crtc_state(crtc->state),
				 sizeof(*rockchip_state), GFP_KERNEL);
	if (!rockchip_state)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &rockchip_state->base);
	return &rockchip_state->base;
}

static void vop_crtc_destroy_state(struct drm_crtc *crtc,
				   struct drm_crtc_state *state)
{
	struct rockchip_crtc_state *s = to_rockchip_crtc_state(state);

	__drm_atomic_helper_crtc_destroy_state(&s->base);
	kfree(s);
}

static struct drm_crtc_state *vop_crtc_create_state(struct drm_crtc *crtc)
{
	struct rockchip_crtc_state *crtc_state;

	crtc_state = kzalloc_obj(*crtc_state);
	if (!crtc_state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_crtc_state_init(&crtc_state->base, crtc);

	return &crtc_state->base;
}

#ifdef CONFIG_DRM_ANALOGIX_DP
static struct drm_connector *vop_get_edp_connector(struct vop *vop)
{
	struct drm_connector *connector;
	struct drm_connector_list_iter conn_iter;

	drm_connector_list_iter_begin(vop->drm_dev, &conn_iter);
	drm_for_each_connector_iter(connector, &conn_iter) {
		if (connector->connector_type == DRM_MODE_CONNECTOR_eDP) {
			drm_connector_list_iter_end(&conn_iter);
			return connector;
		}
	}
	drm_connector_list_iter_end(&conn_iter);

	return NULL;
}

static int vop_crtc_set_crc_source(struct drm_crtc *crtc,
				   const char *source_name)
{
	struct vop *vop = to_vop(crtc);
	struct drm_connector *connector;
	int ret;

	connector = vop_get_edp_connector(vop);
	if (!connector)
		return -EINVAL;

	if (source_name && strcmp(source_name, "auto") == 0)
		ret = analogix_dp_start_crc(connector);
	else if (!source_name)
		ret = analogix_dp_stop_crc(connector);
	else
		ret = -EINVAL;

	return ret;
}

static int
vop_crtc_verify_crc_source(struct drm_crtc *crtc, const char *source_name,
			   size_t *values_cnt)
{
	if (source_name && strcmp(source_name, "auto") != 0)
		return -EINVAL;

	*values_cnt = 3;
	return 0;
}

#else
static int vop_crtc_set_crc_source(struct drm_crtc *crtc,
				   const char *source_name)
{
	return -ENODEV;
}

static int
vop_crtc_verify_crc_source(struct drm_crtc *crtc, const char *source_name,
			   size_t *values_cnt)
{
	return -ENODEV;
}
#endif

static int vop_crtc_late_register(struct drm_crtc *crtc);

static const struct drm_crtc_funcs vop_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.destroy = drm_crtc_cleanup,
	.atomic_create_state = vop_crtc_create_state,
	.atomic_duplicate_state = vop_crtc_duplicate_state,
	.atomic_destroy_state = vop_crtc_destroy_state,
	.enable_vblank = vop_crtc_enable_vblank,
	.disable_vblank = vop_crtc_disable_vblank,
	.set_crc_source = vop_crtc_set_crc_source,
	.verify_crc_source = vop_crtc_verify_crc_source,
	.late_register = vop_crtc_late_register,
};

static void vop_fb_unref_worker(struct drm_flip_work *work, void *val)
{
	struct vop *vop = container_of(work, struct vop, fb_unref_work);
	struct drm_framebuffer *fb = val;

	drm_crtc_vblank_put(&vop->crtc);
	drm_framebuffer_put(fb);
}

static void vop_handle_vblank(struct vop *vop)
{
	struct drm_device *drm = vop->drm_dev;
	struct drm_crtc *crtc = &vop->crtc;

	spin_lock(&drm->event_lock);
	if (vop->event) {
		drm_crtc_send_vblank_event(crtc, vop->event);
		drm_crtc_vblank_put(crtc);
		vop->event = NULL;
	}
	spin_unlock(&drm->event_lock);

	if (test_and_clear_bit(VOP_PENDING_FB_UNREF, &vop->pending))
		drm_flip_work_commit(&vop->fb_unref_work, system_dfl_wq);
}

static const char * const vop_underrun_names[VOP_UNDERRUN_NUM] = {
	"win0", "win1", "win2", "win3", "hwc", "post_buf",
};

/*
 * Once a frame, read and clear the latched FIFO underrun flags. An
 * underrun is a visible glitch (flicker, a torn or blank line), so it is
 * logged and counted rather than ignored; the counts are in debugfs.
 */
static void vop_check_underrun(struct vop *vop)
{
	uint32_t raw;
	int i;

	if (!VOP_HAS_REG(vop, intr, raw_status))
		return;

	spin_lock(&vop->irq_lock);
	raw = VOP_INTR_GET_TYPE(vop, raw_status, UNDERRUN_INTR_MASK);
	if (raw)
		VOP_INTR_SET_TYPE(vop, clear, raw, 1);
	spin_unlock(&vop->irq_lock);

	if (!vop->underrun_armed) {
		vop->underrun_armed = true;
		return;
	}
	if (!raw)
		return;

	for (i = 0; i < VOP_UNDERRUN_NUM; i++)
		if (raw & (WIN0_EMPTY_INTR << i))
			vop->underrun_frames[i]++;

	dev_warn_ratelimited(vop->dev, "FIFO underrun (flags %#x, post_buf frames %u)\n",
			     raw, vop->underrun_frames[VOP_UNDERRUN_NUM - 1]);
}

static int vop_underrun_show(struct seq_file *s, void *data)
{
	struct vop *vop = s->private;
	int i;

	for (i = 0; i < VOP_UNDERRUN_NUM; i++)
		seq_printf(s, "%s %u\n", vop_underrun_names[i],
			   vop->underrun_frames[i]);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(vop_underrun);

static int vop_crtc_late_register(struct drm_crtc *crtc)
{
	struct vop *vop = to_vop(crtc);

	if (VOP_HAS_REG(vop, intr, raw_status))
		debugfs_create_file("underrun", 0444, crtc->debugfs_entry, vop,
				    &vop_underrun_fops);

	return 0;
}

/* Advance the writeback job at a frame start (see enum vop_wb_state). */
static void vop_wb_frame_start(struct vop *vop)
{
	struct rockchip_vop_wb_job *ext;
	bool put_ext = false;
	uint32_t raw;
	int status;

	if (!vop->wb_inited)
		return;

	spin_lock(&vop->irq_lock);
	switch (vop->wb_state) {
	case VOP_WB_ARMED:
		/*
		 * This frame is the captured one. For a DRM job, or an external
		 * capture with none queued behind it, latch WB_EN off for the
		 * next; else latch the next capture (vop_wb_ext_chain()).
		 */
		if (vop->wb_ext_cur) {
			vop_wb_ext_chain(vop);
		} else {
			VOP_WB_SET(vop, enable, 0);
			vop_cfg_done(vop);
		}
		vop->wb_state = VOP_WB_RUNNING;
		spin_unlock(&vop->irq_lock);
		return;
	case VOP_WB_RUNNING:
		raw = vop_read_reg(vop, 0, &vop->data->wb->intr_raw);
		VOP_WB_SET(vop, intr_clear, VOP_WB_INTR_MASK);
		vop->wb_state = VOP_WB_IDLE;
		/*
		 * An external capture: one latched at the last frame start is
		 * capturing this frame, and the one after it is latched now;
		 * with none latched, the next queued one starts now (this frame
		 * start latches nothing more, so it captures the frame after);
		 * with none queued, the vblank reference goes.
		 */
		ext = vop->wb_ext_cur;
		vop->wb_ext_cur = NULL;
		if (ext) {
			if (raw & VOP_WB_DMA_FINISH) {
				vop->wb_fail_run = 0;
			} else if (++vop->wb_fail_run >= VOP_WB_STUCK_RUN &&
				   !vop->wb_recover_pending) {
				vop->wb_recover_pending = true;
				schedule_work(&vop->wb_recover_work);
			}
			if (vop->wb_ext_next) {
				vop->wb_ext_cur = vop->wb_ext_next;
				vop->wb_ext_next = NULL;
				vop_wb_ext_chain(vop);
				vop->wb_state = VOP_WB_RUNNING;
			} else {
				vop_wb_ext_start(vop);
			}
			if (!vop->wb_ext_cur && vop->wb_ext_vblank) {
				vop->wb_ext_vblank = false;
				put_ext = true;
			}
		}
		break;
	case VOP_WB_IDLE:
		/* a capture queued while the CRTC settled starts now */
		if (!vop->wb_ext_cur && vop_wb_settled(vop))
			vop_wb_ext_start(vop);
		spin_unlock(&vop->irq_lock);
		return;
	default:
		spin_unlock(&vop->irq_lock);
		return;
	}
	spin_unlock(&vop->irq_lock);

	if (raw & (VOP_WB_YRGB_FIFO_FULL | VOP_WB_UV_FIFO_FULL))
		dev_warn_ratelimited(vop->dev, "writeback FIFO full (%#x)\n", raw);
	status = raw & VOP_WB_DMA_FINISH ? 0 : -ETIMEDOUT;

	if (ext) {
		ext->done(ext->ctx, status);
		if (put_ext)
			drm_crtc_vblank_put(&vop->crtc);
		wake_up_all(&vop->wb_ext_wq);
		return;
	}

	drm_writeback_signal_completion(&vop->wb_conn, status);
	drm_crtc_vblank_put(&vop->crtc);
}

static const u32 vop_wb_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_NV12,
};

static int vop_wb_hw_format(u32 format)
{
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return VOP_WB_FMT_ARGB8888;
	case DRM_FORMAT_RGB565:
		return VOP_WB_FMT_RGB565;
	case DRM_FORMAT_NV12:
		return VOP_WB_FMT_YUV420SP;
	default:
		return -EINVAL;
	}
}

/*
 * The block writes each plane's rows back to back: a plane's pitch must be its
 * row exactly (NV12: width bytes for luma, and for the half-height chroma).
 */
static bool vop_wb_fb_packed(const struct drm_framebuffer *fb)
{
	int i;

	for (i = 0; i < fb->format->num_planes; i++) {
		unsigned int w = drm_format_info_plane_width(fb->format, fb->width, i);

		if (fb->pitches[i] != drm_format_info_min_pitch(fb->format, i, w))
			return false;
	}
	return true;
}

static inline struct vop *wb_conn_to_vop(struct drm_connector *connector)
{
	return container_of(drm_connector_to_writeback(connector), struct vop,
			    wb_conn);
}

/*
 * The output size the block writes as asked. Width: the mode's, or a
 * downscale by the horizontal bilinear scaler to a multiple of 16 with a
 * factor that fits its 14-bit field (under 4:1): of 3440, it wrote 1600
 * and 1712 as asked and rounded 1704 and 1720 down to 1696 and 1712.
 * Height: the mode's, or half of it by keeping the even rows; NV12 then
 * writes a chroma plane of half that (360 rows for 720), as NV12 wants.
 */
static bool vop_wb_out_ok(u32 width, u32 height, u32 src_w, u32 src_h)
{
	bool hscale = width != src_w;
	bool vhalf = height != src_h;

	if (!width || !height)
		return false;
	if (hscale && (width > src_w || width % 16 ||
		       (src_w << 12) / width > 0x3fff))
		return false;
	if (vhalf && (src_h & 1 || height != src_h / 2))
		return false;
	return true;
}

static bool vop_wb_size_ok(const struct drm_framebuffer *fb,
			   const struct drm_display_mode *mode)
{
	return vop_wb_out_ok(fb->width, fb->height, mode->hdisplay,
			     mode->vdisplay);
}

static int vop_wb_atomic_check(struct drm_connector *connector,
			       struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct vop *vop = wb_conn_to_vop(connector);
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb;

	if (!conn_state->writeback_job || !conn_state->writeback_job->fb)
		return 0;

	if (!conn_state->crtc)
		return -EINVAL;
	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (!crtc_state || !crtc_state->active)
		return -EINVAL;

	/*
	 * The block writes its output rows back to back to an IOVA with no
	 * bounds check; a write past the buffer faults the IOMMU and leaves the
	 * VOP underrunning until a power cycle. So the buffer must be exactly
	 * the output, linear, with no row padding, and the output only a size
	 * the scaler was measured to write as asked (vop_wb_size_ok()).
	 */
	fb = conn_state->writeback_job->fb;
	if (vop_wb_hw_format(fb->format->format) < 0 ||
	    fb->modifier != DRM_FORMAT_MOD_LINEAR ||
	    !vop_wb_size_ok(fb, &crtc_state->mode) ||
	    fb->width > vop->data->wb->max_width ||
	    (fb->format->is_yuv && (fb->width & 1 || fb->height & 1)) ||
	    !vop_wb_fb_packed(fb)) {
		DRM_DEV_DEBUG_KMS(vop->dev, "writeback fb %ux%u %p4cc pitch %u refused\n",
				  fb->width, fb->height, &fb->format->format,
				  fb->pitches[0]);
		return -EINVAL;
	}

	/*
	 * One capture at a time: wait for the previous job's fence. A capture
	 * node outside DRM holding the block (queued or running) refuses it too.
	 */
	if (READ_ONCE(vop->wb_state) != VOP_WB_IDLE ||
	    READ_ONCE(vop->wb_ext_cur) || !list_empty_careful(&vop->wb_ext_jobs))
		return -EBUSY;

	return drm_atomic_helper_check_wb_connector_state(connector, state);
}

static void vop_wb_atomic_commit(struct drm_connector *connector,
				 struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct vop *vop = wb_conn_to_vop(connector);
	const struct drm_display_mode *mode;
	struct drm_framebuffer *fb;
	unsigned long flags;
	dma_addr_t addr, uv_addr;
	bool yuv;

	if (!conn_state->writeback_job || !conn_state->writeback_job->fb)
		return;

	fb = conn_state->writeback_job->fb;
	mode = &drm_atomic_get_new_crtc_state(state, conn_state->crtc)->mode;
	yuv = fb->format->is_yuv;
	addr = to_rockchip_obj(fb->obj[0])->dma_addr + fb->offsets[0];
	uv_addr = yuv ? to_rockchip_obj(fb->obj[1])->dma_addr + fb->offsets[1] : addr;

	/* the frame-start interrupt drives the job */
	WARN_ON(drm_crtc_vblank_get(&vop->crtc));

	drm_writeback_queue_job(&vop->wb_conn, conn_state);

	spin_lock(&vop->reg_lock);
	spin_lock_irqsave(&vop->irq_lock, flags);
	if (vop->wb_state != VOP_WB_IDLE || vop->wb_ext_cur) {
		/* a capture node outside DRM took the block after the check */
		spin_unlock_irqrestore(&vop->irq_lock, flags);
		spin_unlock(&vop->reg_lock);
		drm_writeback_signal_completion(&vop->wb_conn, -EBUSY);
		drm_crtc_vblank_put(&vop->crtc);
		return;
	}
	vop_wb_program(vop, vop_wb_hw_format(fb->format->format), yuv,
		       conn_state->colorspace == DRM_MODE_COLORIMETRY_BT709_YCC,
		       mode->hdisplay, mode->vdisplay, fb->width, fb->height,
		       addr, uv_addr);
	vop->wb_state = VOP_WB_QUEUED;
	spin_unlock_irqrestore(&vop->irq_lock, flags);
	spin_unlock(&vop->reg_lock);
}

static int vop_wb_get_modes(struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;

	return drm_add_modes_noedid(connector, dev->mode_config.max_width,
				    dev->mode_config.max_height);
}

static const struct drm_connector_helper_funcs vop_wb_conn_helper_funcs = {
	.get_modes = vop_wb_get_modes,
	.atomic_check = vop_wb_atomic_check,
	.atomic_commit = vop_wb_atomic_commit,
};

static const struct drm_connector_funcs vop_wb_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_create_state = drm_atomic_helper_connector_create_state,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/*
 * Clear a stuck writeback the one way known to work: a modeset of the CRTC
 * at its current mode (its clocks, power domain, IOMMU and registers go
 * down and come back). The CRTC off aborts the stuck captures; the node's
 * consumer takes up the new generation at its next queue.
 */
static void vop_wb_recover_work(struct work_struct *work)
{
	struct vop *vop = container_of(work, struct vop, wb_recover_work);
	struct drm_modeset_acquire_ctx ctx;
	struct drm_atomic_commit *state;
	struct drm_crtc_state *crtc_state;
	unsigned long flags;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(vop->drm_dev, ctx, 0, ret);
	state = drm_atomic_commit_alloc(vop->drm_dev);
	if (!state) {
		ret = -ENOMEM;
		goto unlock;
	}
	state->acquire_ctx = &ctx;
	crtc_state = drm_atomic_get_crtc_state(state, &vop->crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto put;
	}
	if (!crtc_state->active)
		goto put;	/* already off: the next enable starts clean */
	crtc_state->mode_changed = true;
	ret = drm_atomic_commit(state);
put:
	drm_atomic_commit_put(state);
unlock:
	DRM_MODESET_LOCK_ALL_END(vop->drm_dev, ctx, ret);

	spin_lock_irqsave(&vop->irq_lock, flags);
	vop->wb_fail_run = 0;
	vop->wb_recover_pending = false;
	if (!ret)
		vop->wb_modeset_recovers++;
	spin_unlock_irqrestore(&vop->irq_lock, flags);
	if (ret)
		dev_warn(vop->dev, "writeback stuck; the CRTC modeset to clear it failed: %d\n", ret);
	else
		dev_warn(vop->dev, "writeback stuck (%u captures without DMA finish); cleared by a modeset\n",
			 VOP_WB_STUCK_RUN);
}

static int vop_wb_init(struct vop *vop)
{
	int ret;

	drm_connector_helper_add(&vop->wb_conn.base, &vop_wb_conn_helper_funcs);
	ret = drm_writeback_connector_init(vop->drm_dev, &vop->wb_conn,
					   &vop_wb_connector_funcs, NULL,
					   vop_wb_formats,
					   ARRAY_SIZE(vop_wb_formats),
					   drm_crtc_mask(&vop->crtc));
	if (ret)
		return ret;

	/*
	 * The standard Colorspace property picks the RGB-to-YCbCr matrix of
	 * NV12 output (wb_rgb2yuv_mode: 0 BT.601, 1 BT.709, both measured
	 * limited range): Default and SMPTE_170M_YCC are BT.601, BT709_YCC is
	 * BT.709. RGB output ignores it.
	 */
	ret = drm_mode_create_hdmi_colorspace_property(&vop->wb_conn.base,
				BIT(DRM_MODE_COLORIMETRY_SMPTE_170M_YCC) |
				BIT(DRM_MODE_COLORIMETRY_BT709_YCC));
	if (!ret)
		drm_connector_attach_colorspace_property(&vop->wb_conn.base);

	vop->wb_state = VOP_WB_IDLE;
	INIT_LIST_HEAD(&vop->wb_ext_jobs);
	init_waitqueue_head(&vop->wb_ext_wq);
	INIT_WORK(&vop->wb_recover_work, vop_wb_recover_work);
	vop->wb_inited = true;

	mutex_lock(&vop_wb_ext_lock);
	if (!vop_wb_ext_vop)
		vop_wb_ext_vop = vop;
	mutex_unlock(&vop_wb_ext_lock);
	return 0;
}

/* The writeback block for a capture node outside DRM (rockchip_vop_wb_v4l2.c) */
struct vop *rockchip_vop_wb_get(void)
{
	struct vop *vop;

	mutex_lock(&vop_wb_ext_lock);
	vop = vop_wb_ext_vop;
	mutex_unlock(&vop_wb_ext_lock);
	return vop;
}
EXPORT_SYMBOL_GPL(rockchip_vop_wb_get);

struct drm_device *rockchip_vop_wb_drm(struct vop *vop)
{
	return vop->drm_dev;
}
EXPORT_SYMBOL_GPL(rockchip_vop_wb_drm);

/*
 * The CRTC's active size and its mode's generation; -ENOLINK while it is off.
 * Process context: it first waits for the CRTC's last commit to be done. A
 * blocking commit holds the CRTC lock until then, but a nonblocking one runs
 * its disable and enable without it, and its new state already reads active:
 * a capture node asking for the generation after the commit's abort would
 * get the new one and queue a capture between the abort and the enable, which
 * arms the block while the CRTC goes down and skips the settle the enable
 * sets (VOP_WB_SETTLE_MS). Waiting puts the answer after the enable.
 */
int rockchip_vop_wb_mode(struct vop *vop, u32 *width, u32 *height, u32 *gen)
{
	struct drm_crtc *crtc = &vop->crtc;
	struct drm_crtc_commit *commit = NULL;
	unsigned long flags;
	int ret = 0;

	drm_modeset_lock(&crtc->mutex, NULL);
	if (crtc->state && crtc->state->commit)
		commit = drm_crtc_commit_get(crtc->state->commit);
	drm_modeset_unlock(&crtc->mutex);
	if (commit) {
		drm_crtc_commit_wait(commit);
		drm_crtc_commit_put(commit);
	}

	drm_modeset_lock(&crtc->mutex, NULL);
	if (!crtc->state || !crtc->state->active) {
		ret = -ENOLINK;
	} else {
		*width = crtc->state->mode.hdisplay;
		*height = crtc->state->mode.vdisplay;
		spin_lock_irqsave(&vop->irq_lock, flags);
		*gen = vop->wb_ext_gen;
		spin_unlock_irqrestore(&vop->irq_lock, flags);
	}
	drm_modeset_unlock(&crtc->mutex);
	return ret;
}
EXPORT_SYMBOL_GPL(rockchip_vop_wb_mode);

/* Whether the block writes @width x @height of a @src_width x @src_height mode as asked */
bool rockchip_vop_wb_size_ok(struct vop *vop, u32 width, u32 height,
			     u32 src_width, u32 src_height)
{
	return vop_wb_out_ok(width, height, src_width, src_height) &&
	       width <= vop->data->wb->max_width && !(width & 1) && !(height & 1);
}
EXPORT_SYMBOL_GPL(rockchip_vop_wb_size_ok);

/*
 * Queue one capture. It starts when the block is free; one queued while
 * another is capturing takes the next frame (vop_wb_ext_chain()), and one
 * queued with the block idle is armed at a frame start and takes the frame
 * after it. -EBUSY while a DRM writeback
 * job holds the block, -ENOLINK with the CRTC off or between a disable's
 * abort and its enable, -ESTALE for a job sized for an earlier mode.
 */
int rockchip_vop_wb_queue(struct vop *vop, struct rockchip_vop_wb_job *job)
{
	bool get = false, put = false;
	unsigned long flags;
	int ret = 0;

	if (!rockchip_vop_wb_size_ok(vop, job->width, job->height,
				     job->src_width, job->src_height))
		return -EINVAL;

	spin_lock_irqsave(&vop->irq_lock, flags);
	if (!vop->is_enabled || vop->wb_ext_down)
		ret = -ENOLINK;	/* off, or between a disable's abort and its enable */
	else if (job->gen != vop->wb_ext_gen)
		ret = -ESTALE;
	else if (vop->wb_state != VOP_WB_IDLE && !vop->wb_ext_cur)
		ret = -EBUSY;
	else
		get = !vop->wb_ext_vblank;
	spin_unlock_irqrestore(&vop->irq_lock, flags);
	if (ret)
		return ret;

	/* the frame-start interrupt drives the captures; it is on only with a reference */
	if (get) {
		ret = drm_crtc_vblank_get(&vop->crtc);
		if (ret)
			return ret;
	}

	spin_lock(&vop->reg_lock);
	spin_lock_irqsave(&vop->irq_lock, flags);
	if (!vop->is_enabled || vop->wb_ext_down) {
		ret = -ENOLINK;	/* a disable began in between */
		put = get;
	} else if (job->gen != vop->wb_ext_gen ||
		   (vop->wb_state != VOP_WB_IDLE && !vop->wb_ext_cur)) {
		ret = -EAGAIN;	/* the CRTC or a DRM job moved in between */
		put = get;
	} else {
		if (get) {
			if (vop->wb_ext_vblank)
				put = true;	/* another queue call took it first */
			vop->wb_ext_vblank = true;
		}
		list_add_tail(&job->list, &vop->wb_ext_jobs);
		if (!vop->wb_ext_cur && vop->wb_state == VOP_WB_IDLE &&
		    vop_wb_settled(vop))
			vop_wb_ext_start(vop);
	}
	spin_unlock_irqrestore(&vop->irq_lock, flags);
	spin_unlock(&vop->reg_lock);

	if (put)
		drm_crtc_vblank_put(&vop->crtc);
	return ret;
}
EXPORT_SYMBOL_GPL(rockchip_vop_wb_queue);

/*
 * Cancel every external capture. The queued ones fail at once; the one the
 * block is on is let finish, since WB_EN off takes effect only at a frame
 * start and the block writes its buffer until then, and fails only if no
 * frame start comes (the CRTC stopped). Each job's done has run on return,
 * so its buffer may be freed.
 */
void rockchip_vop_wb_cancel(struct vop *vop)
{
	struct rockchip_vop_wb_job *cur, *next;
	unsigned long flags;
	bool put = false;
	LIST_HEAD(failed);

	spin_lock_irqsave(&vop->irq_lock, flags);
	list_splice_tail_init(&vop->wb_ext_jobs, &failed);
	spin_unlock_irqrestore(&vop->irq_lock, flags);
	vop_wb_ext_complete(&failed, -ECANCELED);

	/* a capture already latched behind the running one runs too */
	if (!wait_event_timeout(vop->wb_ext_wq, !READ_ONCE(vop->wb_ext_cur),
				msecs_to_jiffies(500))) {
		spin_lock_irqsave(&vop->irq_lock, flags);
		cur = vop->wb_ext_cur;
		next = vop->wb_ext_next;
		vop->wb_ext_cur = NULL;
		vop->wb_ext_next = NULL;
		if (cur) {
			VOP_WB_SET(vop, enable, 0);
			vop->wb_state = VOP_WB_IDLE;
		}
		spin_unlock_irqrestore(&vop->irq_lock, flags);
		if (cur)
			cur->done(cur->ctx, -ETIMEDOUT);
		if (next)
			next->done(next->ctx, -ETIMEDOUT);
	}

	spin_lock_irqsave(&vop->irq_lock, flags);
	if (vop->wb_ext_vblank && !vop->wb_ext_cur &&
	    list_empty(&vop->wb_ext_jobs)) {
		vop->wb_ext_vblank = false;
		put = true;
	}
	spin_unlock_irqrestore(&vop->irq_lock, flags);
	if (put)
		drm_crtc_vblank_put(&vop->crtc);
}
EXPORT_SYMBOL_GPL(rockchip_vop_wb_cancel);

/* @gone runs when the VOP unbinds, before its writeback goes away */
void rockchip_vop_wb_set_gone(struct vop *vop, void (*gone)(void *ctx), void *ctx)
{
	mutex_lock(&vop_wb_ext_lock);
	vop->wb_ext_gone = gone;
	vop->wb_ext_gone_ctx = ctx;
	mutex_unlock(&vop_wb_ext_lock);
}
EXPORT_SYMBOL_GPL(rockchip_vop_wb_set_gone);

/*
 * @changed runs at each enable of the CRTC (@on, with its mode's size) and
 * each disable, in process context, under no DRM lock it may take.
 */
void rockchip_vop_wb_set_changed(struct vop *vop,
				 void (*changed)(void *ctx, bool on, u32 width, u32 height),
				 void *ctx)
{
	mutex_lock(&vop_wb_ext_lock);
	vop->wb_ext_changed = changed;
	vop->wb_ext_changed_ctx = ctx;
	mutex_unlock(&vop_wb_ext_lock);
}
EXPORT_SYMBOL_GPL(rockchip_vop_wb_set_changed);

static irqreturn_t vop_isr(int irq, void *data)
{
	struct vop *vop = data;
	struct drm_crtc *crtc = &vop->crtc;
	uint32_t active_irqs;
	int ret = IRQ_NONE;

	/*
	 * The irq is shared with the iommu. If the runtime-pm state of the
	 * vop-device is disabled the irq has to be targeted at the iommu.
	 */
	if (!pm_runtime_get_if_in_use(vop->dev))
		return IRQ_NONE;

	if (vop_core_clks_enable(vop)) {
		DRM_DEV_ERROR_RATELIMITED(vop->dev, "couldn't enable clocks\n");
		goto out;
	}

	/*
	 * interrupt register has interrupt status, enable and clear bits, we
	 * must hold irq_lock to avoid a race with enable/disable_vblank().
	*/
	spin_lock(&vop->irq_lock);

	active_irqs = VOP_INTR_GET_TYPE(vop, status, INTR_MASK);
	/* Clear all active interrupt sources */
	if (active_irqs)
		VOP_INTR_SET_TYPE(vop, clear, active_irqs, 1);

	spin_unlock(&vop->irq_lock);

	/* This is expected for vop iommu irqs, since the irq is shared */
	if (!active_irqs)
		goto out_disable;

	if (active_irqs & DSP_HOLD_VALID_INTR) {
		complete(&vop->dsp_hold_completion);
		active_irqs &= ~DSP_HOLD_VALID_INTR;
		ret = IRQ_HANDLED;
	}

	if (active_irqs & LINE_FLAG_INTR) {
		complete(&vop->line_flag_completion);
		active_irqs &= ~LINE_FLAG_INTR;
		ret = IRQ_HANDLED;
	}

	if (active_irqs & FS_INTR) {
		/* before the flip event: its cfg_done must not race a new commit */
		vop_wb_frame_start(vop);
		drm_crtc_handle_vblank(crtc);
		vop_handle_vblank(vop);
		vop_check_underrun(vop);
		active_irqs &= ~FS_INTR;
		ret = IRQ_HANDLED;
	}

	/* Unhandled irqs are spurious. */
	if (active_irqs)
		DRM_DEV_ERROR(vop->dev, "Unknown VOP IRQs: %#02x\n",
			      active_irqs);

out_disable:
	vop_core_clks_disable(vop);
out:
	pm_runtime_put(vop->dev);
	return ret;
}

static void vop_plane_add_properties(struct drm_plane *plane,
				     const struct vop_win *vop_win)
{
	const struct vop_win_data *win_data = vop_win->data;
	unsigned int flags = 0;

	flags |= VOP_WIN_HAS_REG(win_data, x_mir_en) ? DRM_MODE_REFLECT_X : 0;
	flags |= VOP_WIN_HAS_REG(win_data, y_mir_en) ? DRM_MODE_REFLECT_Y : 0;
	if (flags)
		drm_plane_create_rotation_property(plane, DRM_MODE_ROTATE_0,
						   DRM_MODE_ROTATE_0 | flags);

	if (vop_win_has_csc(vop_win))
		drm_plane_create_color_properties(plane,
						  BIT(DRM_COLOR_YCBCR_BT601) |
						  BIT(DRM_COLOR_YCBCR_BT709) |
						  BIT(DRM_COLOR_YCBCR_BT2020),
						  BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
						  BIT(DRM_COLOR_YCBCR_FULL_RANGE),
						  DRM_COLOR_YCBCR_BT601,
						  DRM_COLOR_YCBCR_LIMITED_RANGE);
}

static int vop_create_crtc(struct vop *vop)
{
	const struct vop_data *vop_data = vop->data;
	struct device *dev = vop->dev;
	struct drm_device *drm_dev = vop->drm_dev;
	struct drm_plane *primary = NULL, *cursor = NULL, *plane, *tmp;
	struct drm_crtc *crtc = &vop->crtc;
	struct device_node *port;
	int ret;
	int i;

	/*
	 * Create drm_plane for primary and cursor planes first, since we need
	 * to pass them to drm_crtc_init_with_planes, which sets the
	 * "possible_crtcs" to the newly initialized crtc.
	 */
	for (i = 0; i < vop_data->win_size; i++) {
		struct vop_win *vop_win = &vop->win[i];
		const struct vop_win_data *win_data = vop_win->data;

		if (win_data->type != DRM_PLANE_TYPE_PRIMARY &&
		    win_data->type != DRM_PLANE_TYPE_CURSOR)
			continue;

		ret = drm_universal_plane_init(vop->drm_dev, &vop_win->base,
					       0, &vop_plane_funcs,
					       win_data->phy->data_formats,
					       win_data->phy->nformats,
					       win_data->phy->format_modifiers,
					       win_data->type, NULL);
		if (ret) {
			DRM_DEV_ERROR(vop->dev, "failed to init plane %d\n",
				      ret);
			goto err_cleanup_planes;
		}

		plane = &vop_win->base;
		drm_plane_helper_add(plane, &plane_helper_funcs);
		vop_plane_add_properties(plane, vop_win);
		if (plane->type == DRM_PLANE_TYPE_PRIMARY)
			primary = plane;
		else if (plane->type == DRM_PLANE_TYPE_CURSOR)
			cursor = plane;
	}

	ret = drm_crtc_init_with_planes(drm_dev, crtc, primary, cursor,
					&vop_crtc_funcs, NULL);
	if (ret)
		goto err_cleanup_planes;

	drm_crtc_helper_add(crtc, &vop_crtc_helper_funcs);
	if (vop->lut_regs) {
		drm_mode_crtc_set_gamma_size(crtc, vop_data->lut_size);
		drm_crtc_enable_color_mgmt(crtc, 0, false, vop_data->lut_size);
	}

	/*
	 * Create drm_planes for overlay windows with possible_crtcs restricted
	 * to the newly created crtc.
	 */
	for (i = 0; i < vop_data->win_size; i++) {
		struct vop_win *vop_win = &vop->win[i];
		const struct vop_win_data *win_data = vop_win->data;
		unsigned long possible_crtcs = drm_crtc_mask(crtc);

		if (win_data->type != DRM_PLANE_TYPE_OVERLAY)
			continue;

		ret = drm_universal_plane_init(vop->drm_dev, &vop_win->base,
					       possible_crtcs,
					       &vop_plane_funcs,
					       win_data->phy->data_formats,
					       win_data->phy->nformats,
					       win_data->phy->format_modifiers,
					       win_data->type, NULL);
		if (ret) {
			DRM_DEV_ERROR(vop->dev, "failed to init overlay %d\n",
				      ret);
			goto err_cleanup_crtc;
		}
		drm_plane_helper_add(&vop_win->base, &plane_helper_funcs);
		vop_plane_add_properties(&vop_win->base, vop_win);
	}

	port = of_get_child_by_name(dev->of_node, "port");
	if (!port) {
		DRM_DEV_ERROR(vop->dev, "no port node found in %pOF\n",
			      dev->of_node);
		ret = -ENOENT;
		goto err_cleanup_crtc;
	}

	if (vop_data->wb) {
		ret = vop_wb_init(vop);
		if (ret)
			DRM_DEV_ERROR(vop->dev,
				      "writeback connector failed (%d), continuing without\n",
				      ret);
	}

	drm_flip_work_init(&vop->fb_unref_work, "fb_unref",
			   vop_fb_unref_worker);

	init_completion(&vop->dsp_hold_completion);
	init_completion(&vop->line_flag_completion);
	crtc->port = port;

	ret = drm_self_refresh_helper_init(crtc);
	if (ret)
		DRM_DEV_DEBUG_KMS(vop->dev,
			"Failed to init %s with SR helpers %d, ignoring\n",
			crtc->name, ret);

	return 0;

err_cleanup_crtc:
	drm_crtc_cleanup(crtc);
err_cleanup_planes:
	list_for_each_entry_safe(plane, tmp, &drm_dev->mode_config.plane_list,
				 head)
		drm_plane_cleanup(plane);
	return ret;
}

static void vop_destroy_crtc(struct vop *vop)
{
	struct drm_crtc *crtc = &vop->crtc;
	struct drm_device *drm_dev = vop->drm_dev;
	struct drm_plane *plane, *tmp;

	drm_self_refresh_helper_cleanup(crtc);

	of_node_put(crtc->port);

	/*
	 * We need to cleanup the planes now.  Why?
	 *
	 * The planes are "&vop->win[i].base".  That means the memory is
	 * all part of the big "struct vop" chunk of memory.  That memory
	 * was devm allocated and associated with this component.  We need to
	 * free it ourselves before vop_unbind() finishes.
	 */
	list_for_each_entry_safe(plane, tmp, &drm_dev->mode_config.plane_list,
				 head)
		drm_plane_cleanup(plane);

	/* the writeback connector and its encoder live in "struct vop" too */
	if (vop->wb_inited) {
		void (*gone)(void *ctx);
		void *gone_ctx;

		/* a capture node outside DRM lets go first */
		mutex_lock(&vop_wb_ext_lock);
		gone = vop->wb_ext_gone;
		gone_ctx = vop->wb_ext_gone_ctx;
		vop->wb_ext_gone = NULL;
		vop->wb_ext_changed = NULL;
		if (vop_wb_ext_vop == vop)
			vop_wb_ext_vop = NULL;
		mutex_unlock(&vop_wb_ext_lock);
		if (gone)
			gone(gone_ctx);

		drm_connector_cleanup(&vop->wb_conn.base);
		drm_encoder_cleanup(&vop->wb_conn.encoder);
		vop->wb_inited = false;
	}

	/*
	 * Destroy CRTC after vop_plane_destroy() since vop_disable_plane()
	 * references the CRTC.
	 */
	drm_crtc_cleanup(crtc);
	drm_flip_work_cleanup(&vop->fb_unref_work);
}

static int vop_initial(struct vop *vop)
{
	struct reset_control *ahb_rst;
	int i, ret;

	vop->hclk = devm_clk_get(vop->dev, "hclk_vop");
	if (IS_ERR(vop->hclk)) {
		DRM_DEV_ERROR(vop->dev, "failed to get hclk source\n");
		return PTR_ERR(vop->hclk);
	}
	vop->aclk = devm_clk_get(vop->dev, "aclk_vop");
	if (IS_ERR(vop->aclk)) {
		DRM_DEV_ERROR(vop->dev, "failed to get aclk source\n");
		return PTR_ERR(vop->aclk);
	}
	vop->dclk = devm_clk_get(vop->dev, "dclk_vop");
	if (IS_ERR(vop->dclk)) {
		DRM_DEV_ERROR(vop->dev, "failed to get dclk source\n");
		return PTR_ERR(vop->dclk);
	}

	for (i = 0; i < ARRAY_SIZE(vop->qos); i++) {
		struct device_node *qos_np;
		struct regmap *rm;

		qos_np = of_parse_phandle(vop->dev->of_node, "rockchip,qos", i);
		if (!qos_np)
			break;
		rm = syscon_node_to_regmap(qos_np);
		of_node_put(qos_np);
		if (!IS_ERR(rm))
			vop->qos[vop->nr_qos++] = rm;
	}

	ret = pm_runtime_resume_and_get(vop->dev);
	if (ret < 0) {
		DRM_DEV_ERROR(vop->dev, "failed to get pm runtime: %d\n", ret);
		return ret;
	}

	vop_qos_apply(vop);

	ret = clk_prepare(vop->dclk);
	if (ret < 0) {
		DRM_DEV_ERROR(vop->dev, "failed to prepare dclk\n");
		goto err_put_pm_runtime;
	}

	/* Enable both the hclk and aclk to setup the vop */
	ret = clk_prepare_enable(vop->hclk);
	if (ret < 0) {
		DRM_DEV_ERROR(vop->dev, "failed to prepare/enable hclk\n");
		goto err_unprepare_dclk;
	}

	ret = clk_prepare_enable(vop->aclk);
	if (ret < 0) {
		DRM_DEV_ERROR(vop->dev, "failed to prepare/enable aclk\n");
		goto err_disable_hclk;
	}

	/*
	 * do hclk_reset, reset all vop registers.
	 */
	ahb_rst = devm_reset_control_get(vop->dev, "ahb");
	if (IS_ERR(ahb_rst)) {
		DRM_DEV_ERROR(vop->dev, "failed to get ahb reset\n");
		ret = PTR_ERR(ahb_rst);
		goto err_disable_aclk;
	}
	reset_control_assert(ahb_rst);
	usleep_range(10, 20);
	reset_control_deassert(ahb_rst);

	VOP_INTR_SET_TYPE(vop, clear, INTR_MASK, 1);
	VOP_INTR_SET_TYPE(vop, enable, INTR_MASK, 0);

	for (i = 0; i < vop->len; i += sizeof(u32))
		vop->regsbak[i / 4] = readl_relaxed(vop->regs + i);

	VOP_REG_SET(vop, misc, global_regdone_en, 1);
	VOP_REG_SET(vop, common, dsp_blank, 0);

	for (i = 0; i < vop->data->win_size; i++) {
		struct vop_win *vop_win = &vop->win[i];
		const struct vop_win_data *win = vop_win->data;
		int channel = i * 2 + 1;

		VOP_WIN_SET(vop, win, channel, (channel + 1) << 4 | channel);
		vop_win_disable(vop, vop_win);
		VOP_WIN_SET(vop, win, gate, 1);
	}

	vop_cfg_done(vop);

	/*
	 * do dclk_reset, let all config take affect.
	 */
	vop->dclk_rst = devm_reset_control_get(vop->dev, "dclk");
	if (IS_ERR(vop->dclk_rst)) {
		DRM_DEV_ERROR(vop->dev, "failed to get dclk reset\n");
		ret = PTR_ERR(vop->dclk_rst);
		goto err_disable_aclk;
	}
	reset_control_assert(vop->dclk_rst);
	usleep_range(10, 20);
	reset_control_deassert(vop->dclk_rst);

	clk_disable(vop->hclk);
	clk_disable(vop->aclk);

	vop->is_enabled = false;

	pm_runtime_put_sync(vop->dev);

	return 0;

err_disable_aclk:
	clk_disable_unprepare(vop->aclk);
err_disable_hclk:
	clk_disable_unprepare(vop->hclk);
err_unprepare_dclk:
	clk_unprepare(vop->dclk);
err_put_pm_runtime:
	pm_runtime_put_sync(vop->dev);
	return ret;
}

/*
 * Initialize the vop->win array elements.
 */
static void vop_win_init(struct vop *vop)
{
	const struct vop_data *vop_data = vop->data;
	unsigned int i;

	for (i = 0; i < vop_data->win_size; i++) {
		struct vop_win *vop_win = &vop->win[i];
		const struct vop_win_data *win_data = &vop_data->win[i];

		vop_win->data = win_data;
		vop_win->vop = vop;

		if (vop_data->win_yuv2yuv)
			vop_win->yuv2yuv_data = &vop_data->win_yuv2yuv[i];
	}
}

/**
 * rockchip_drm_wait_vact_end
 * @crtc: CRTC to enable line flag
 * @mstimeout: millisecond for timeout
 *
 * Wait for vact_end line flag irq or timeout.
 *
 * Returns:
 * Zero on success, negative errno on failure.
 */
int rockchip_drm_wait_vact_end(struct drm_crtc *crtc, unsigned int mstimeout)
{
	struct vop *vop = to_vop(crtc);
	unsigned long jiffies_left;
	int ret = 0;

	if (!crtc || !vop->is_enabled)
		return -ENODEV;

	mutex_lock(&vop->vop_lock);
	if (mstimeout <= 0) {
		ret = -EINVAL;
		goto out;
	}

	if (vop_line_flag_irq_is_enabled(vop)) {
		ret = -EBUSY;
		goto out;
	}

	reinit_completion(&vop->line_flag_completion);
	vop_line_flag_irq_enable(vop);

	jiffies_left = wait_for_completion_timeout(&vop->line_flag_completion,
						   msecs_to_jiffies(mstimeout));
	vop_line_flag_irq_disable(vop);

	if (jiffies_left == 0) {
		DRM_DEV_ERROR(vop->dev, "Timeout waiting for IRQ\n");
		ret = -ETIMEDOUT;
		goto out;
	}

out:
	mutex_unlock(&vop->vop_lock);
	return ret;
}
EXPORT_SYMBOL(rockchip_drm_wait_vact_end);

static int vop_bind(struct device *dev, struct device *master, void *data)
{
	struct platform_device *pdev = to_platform_device(dev);
	const struct vop_data *vop_data;
	struct drm_device *drm_dev = data;
	struct vop *vop;
	struct resource *res;
	int ret, irq;

	vop_data = of_device_get_match_data(dev);
	if (!vop_data)
		return -ENODEV;

	/* Allocate vop struct and its vop_win array */
	vop = devm_kzalloc_flex(dev, *vop, win, vop_data->win_size);
	if (!vop)
		return -ENOMEM;

	vop->dev = dev;
	vop->data = vop_data;
	vop->drm_dev = drm_dev;
	dev_set_drvdata(dev, vop);

	vop_win_init(vop);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	vop->regs = devm_ioremap_resource(dev, res);
	if (IS_ERR(vop->regs))
		return PTR_ERR(vop->regs);
	vop->len = resource_size(res);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		if (vop_data->lut_size != 1024 && vop_data->lut_size != 256) {
			DRM_DEV_ERROR(dev, "unsupported gamma LUT size %d\n", vop_data->lut_size);
			return -EINVAL;
		}
		vop->lut_regs = devm_ioremap_resource(dev, res);
		if (IS_ERR(vop->lut_regs))
			return PTR_ERR(vop->lut_regs);
	}

	vop->regsbak = devm_kzalloc(dev, vop->len, GFP_KERNEL);
	if (!vop->regsbak)
		return -ENOMEM;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		DRM_DEV_ERROR(dev, "cannot find irq for vop\n");
		return irq;
	}
	vop->irq = (unsigned int)irq;

	spin_lock_init(&vop->reg_lock);
	spin_lock_init(&vop->irq_lock);
	mutex_init(&vop->vop_lock);

	ret = vop_create_crtc(vop);
	if (ret)
		return ret;

	pm_runtime_enable(&pdev->dev);

	ret = vop_initial(vop);
	if (ret < 0) {
		DRM_DEV_ERROR(&pdev->dev,
			      "cannot initial vop dev - err %d\n", ret);
		goto err_disable_pm_runtime;
	}

	ret = devm_request_irq(dev, vop->irq, vop_isr,
			       IRQF_SHARED, dev_name(dev), vop);
	if (ret)
		goto err_disable_pm_runtime;

	if (vop->data->feature & VOP_FEATURE_INTERNAL_RGB) {
		vop->rgb = rockchip_rgb_init(dev, &vop->crtc, vop->drm_dev, 0);
		if (IS_ERR(vop->rgb)) {
			ret = PTR_ERR(vop->rgb);
			goto err_disable_pm_runtime;
		}
	}

	rockchip_drm_dma_init_device(drm_dev, dev);

	if (vop->data->ddr_switch_sync &&
	    rockchip_ddrclk_set_sync(vop_ddr_switch_sync, vop))
		DRM_DEV_INFO(dev, "DDR switches are not synced to this VOP\n");

	return 0;

err_disable_pm_runtime:
	pm_runtime_disable(&pdev->dev);
	vop_destroy_crtc(vop);
	return ret;
}

static void vop_unbind(struct device *dev, struct device *master, void *data)
{
	struct vop *vop = dev_get_drvdata(dev);

	if (vop->rgb)
		rockchip_rgb_fini(vop->rgb);

	if (vop->wb_inited)
		cancel_work_sync(&vop->wb_recover_work);
	/* waits out a switch in progress, which may be using the CRTC */
	rockchip_ddrclk_clear_sync(vop);
	pm_runtime_disable(dev);
	vop_destroy_crtc(vop);

	mutex_lock(&vop_ddr_lock);
	if (vop->ddr_dev) {
		list_del(&vop->ddr_node);
		dev_pm_qos_remove_request(&vop->ddr_floor);
		put_device(vop->ddr_dev);
		vop->ddr_dev = NULL;
	}
	mutex_unlock(&vop_ddr_lock);

	clk_unprepare(vop->aclk);
	clk_unprepare(vop->hclk);
	clk_unprepare(vop->dclk);
}

const struct component_ops vop_component_ops = {
	.bind = vop_bind,
	.unbind = vop_unbind,
};
EXPORT_SYMBOL_GPL(vop_component_ops);
