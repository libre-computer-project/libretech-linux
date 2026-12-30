// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2026 Libre Computer
 *
 * Allwinner DE2 Display Engine Writeback connector
 *
 * Captures the blended mixer output and writes it to a DMA-backed GEM
 * framebuffer.  The writeback hardware sits at DE_BASE + 0x010000 and
 * can capture from any mixer pipeline (selected via in_port_sel).
 *
 * Register programming based on the Allwinner BSP lowlevel_v2x/de_wb.c
 * (GPLv2, Allwinner, 2014-2016).
 *
 * The writeback is a one-shot operation: we program the destination
 * buffer address, set format and size, then trigger a capture.  On the
 * next vblank the hardware captures one frame and raises the finish
 * interrupt, at which point we signal the DRM writeback fence.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/dma-mapping.h>
#include <linux/list.h>
#include <linux/spinlock.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_writeback.h>

#include "sun4i_crtc.h"
#include "sun8i_mixer.h"
#include "sun8i_wb.h"

/* Supported writeback output formats */
static const u32 sun8i_wb_formats[] = {
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGRA8888,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_BGR888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_YUV420,
};

/*
 * Fine-scaler coefficient tables, 16 phases (BSP de_wb.c): Lanczos-2 for a
 * 1:1 channel, and its downscaling variant for the halved 4:2:0 chroma.
 */
static const u32 sun8i_wb_lan2_coeff[16] = {
	0x00004000, 0x00033ffe, 0x00063efc, 0x000a3bfb,
	0xff0f37fb, 0xfe1433fb, 0xfd192ffb, 0xfd1f29fb,
	0xfc2424fc, 0xfb291ffd, 0xfb2f19fd, 0xfb3314fe,
	0xfb370fff, 0xfb3b0a00, 0xfc3e0600, 0xfe3f0300,
};

static const u32 sun8i_wb_lan2_coeff_down[16] = {
	0x000e240e, 0x0010240c, 0x0013230a, 0x00142309,
	0x00162208, 0x01182106, 0x011a2005, 0x021b1f04,
	0x031d1d03, 0x041e1c02, 0x05201a01, 0x06211801,
	0x07221601, 0x09231400, 0x0a231300, 0x0c231100,
};

/* 4:2:0 output goes through the fine scaler's line buffer (BSP LINE_BUF_LEN) */
#define SUN8I_WB_YUV420_MAX_WIDTH	2048

/* --- Register helpers -------------------------------------------------- */

static inline u32 sun8i_wb_read(struct sun8i_wb *wb, u32 reg)
{
	return readl(wb->regs + reg);
}

static inline void sun8i_wb_write(struct sun8i_wb *wb, u32 reg, u32 val)
{
	writel(val, wb->regs + reg);
}

static inline struct sun8i_wb *
wb_conn_to_sun8i_wb(struct drm_writeback_connector *wb_conn)
{
	return container_of(wb_conn, struct sun8i_wb, wb_connector);
}

/* --- Format conversion ------------------------------------------------- */

static int sun8i_wb_drm_fmt_to_hw(u32 drm_fmt, u32 *hw_fmt)
{
	switch (drm_fmt) {
	case DRM_FORMAT_ARGB8888:
		*hw_fmt = SUN8I_WB_FMT_ARGB8888;
		return 0;
	case DRM_FORMAT_ABGR8888:
		*hw_fmt = SUN8I_WB_FMT_ABGR8888;
		return 0;
	case DRM_FORMAT_RGBA8888:
		*hw_fmt = SUN8I_WB_FMT_RGBA8888;
		return 0;
	case DRM_FORMAT_BGRA8888:
		*hw_fmt = SUN8I_WB_FMT_BGRA8888;
		return 0;
	case DRM_FORMAT_RGB888:
		*hw_fmt = SUN8I_WB_FMT_RGB888;
		return 0;
	case DRM_FORMAT_BGR888:
		*hw_fmt = SUN8I_WB_FMT_BGR888;
		return 0;
	case DRM_FORMAT_NV12:
		*hw_fmt = SUN8I_WB_FMT_YUV420_SP_UVUV;
		return 0;
	case DRM_FORMAT_NV21:
		*hw_fmt = SUN8I_WB_FMT_YUV420_SP_VUVU;
		return 0;
	case DRM_FORMAT_YUV420:
		*hw_fmt = SUN8I_WB_FMT_YUV420_P;
		return 0;
	default:
		return -EINVAL;
	}
}

static bool sun8i_wb_fmt_is_yuv(u32 drm_fmt)
{
	switch (drm_fmt) {
	case DRM_FORMAT_NV12:
	case DRM_FORMAT_NV21:
	case DRM_FORMAT_YUV420:
		return true;
	default:
		return false;
	}
}

/* --- Hardware programming ---------------------------------------------- */

/* The fine scaler's step: the 18-bit fraction at [19:2], the integer from bit 20 */
#define SUN8I_WB_FS_FRAC_BITS		18

static u32 sun8i_wb_fs_step(u32 in, u32 out)
{
	u32 step = div_u64((u64)in << SUN8I_WB_FS_FRAC_BITS, out);

	return ((step & (BIT(SUN8I_WB_FS_FRAC_BITS) - 1)) << 2) |
	       ((step >> SUN8I_WB_FS_FRAC_BITS) << 20);
}

/*
 * One capture of the mixer's @src_w x @src_h output at @width x @height in
 * hardware format @hw_fmt (@yuv: through the CSC and fine scaler), planes at
 * @addr0..2 with pitches @pitch0 (Y or RGB) and @pitch1 (chroma); started at
 * once, written at the next frame, finished at the vblank after. A smaller
 * output goes through the scalers as the BSP's de_wb.c sets them: the coarse
 * scaler takes a direction over 2:1 down to twice the output, and the fine
 * scaler does the rest.
 */
static void sun8i_wb_hw_start_raw(struct sun8i_wb *wb, u32 hw_fmt, bool yuv,
				  u32 src_w, u32 src_h,
				  u32 crop_x, u32 crop_y, u32 crop_w, u32 crop_h,
				  u32 width, u32 height,
				  dma_addr_t addr0, u32 pitch0,
				  dma_addr_t addr1, u32 pitch1,
				  dma_addr_t addr2)
{
	u32 in_w = crop_w ? crop_w : src_w;
	u32 in_h = crop_h ? crop_h : src_h;
	u32 bypass, cs_w = in_w, cs_h = in_h;
	int mixer_id;

	mixer_id = wb->mixer->engine.id;
	if (mixer_id < 0)
		mixer_id = 0;

	/* Global control: clock gate, auto gate, input port select */
	sun8i_wb_write(wb, SUN8I_WB_GCTRL_REG,
		       SUN8I_WB_GCTRL_CLK_GATE |
		       SUN8I_WB_GCTRL_AUTO_GATE |
		       SUN8I_WB_GCTRL_IN_PORT_SEL(mixer_id));

	/* Input size = display mode size */
	sun8i_wb_write(wb, SUN8I_WB_SIZE_REG,
		       (src_w - 1) | ((src_h - 1) << 16));

	/* Crop window (default full frame when crop_w/crop_h == 0) */
	sun8i_wb_write(wb, SUN8I_WB_CROP_COORD_REG,
		       (crop_x & 0xfff) | ((crop_y & 0xfff) << 16));
	sun8i_wb_write(wb, SUN8I_WB_CROP_SIZE_REG,
		       (in_w - 1) | ((in_h - 1) << 16));

	/* Output format */
	sun8i_wb_write(wb, SUN8I_WB_FMT_REG, hw_fmt);

	/* Destination addresses (0 for a plane the format has not) */
	sun8i_wb_write(wb, SUN8I_WB_ADDR_A0_REG, lower_32_bits(addr0));
	sun8i_wb_write(wb, SUN8I_WB_PITCH0_REG, pitch0);
	if (addr1) {
		sun8i_wb_write(wb, SUN8I_WB_ADDR_A1_REG, lower_32_bits(addr1));
		sun8i_wb_write(wb, SUN8I_WB_PITCH1_REG, pitch1);
	}
	if (addr2)
		sun8i_wb_write(wb, SUN8I_WB_ADDR_A2_REG, lower_32_bits(addr2));

	/*
	 * Bypass control. YUV output: the CSC, and the fine scaler, which is
	 * what halves the chroma for 4:2:0 even when luma stays 1:1 (bypassed,
	 * the block wrote full-resolution chroma into the half-size plane, so
	 * only the picture's top-left quarter landed). The BSP loads a pass-
	 * through Lanczos table for luma and a downscaling one for chroma.
	 */
	bypass = 0;

	/*
	 * Coarse scaler: a direction more than 2:1 down is taken to twice the
	 * output first (each register: the input size, and the output at
	 * [31:17]), so the fine scaler never steps more than 2:1.
	 */
	sun8i_wb_write(wb, SUN8I_WB_CS_HORZ_REG, 0);
	sun8i_wb_write(wb, SUN8I_WB_CS_VERT_REG, 0);
	if (in_w > 2 * width) {
		sun8i_wb_write(wb, SUN8I_WB_CS_HORZ_REG, in_w | (width << 17));
		cs_w = 2 * width;
	}
	if (in_h > 2 * height) {
		sun8i_wb_write(wb, SUN8I_WB_CS_VERT_REG, in_h | (height << 17));
		cs_h = 2 * height;
	}
	if (cs_w != in_w || cs_h != in_h)
		bypass |= SUN8I_WB_BYPASS_CS_EN;

	/*
	 * Fine scaler: the rest of the way, and 4:2:0's half-size chroma. Luma
	 * takes the pass-through table at 1:1 and the downscaling one below;
	 * chroma always the downscaling one.
	 */
	if (yuv || cs_w != width || cs_h != height) {
		int i;

		bypass |= SUN8I_WB_BYPASS_FS_EN;
		for (i = 0; i < ARRAY_SIZE(sun8i_wb_lan2_coeff); i++) {
			sun8i_wb_write(wb, SUN8I_WB_Y_HCOEFF(i),
				       cs_w > width ? sun8i_wb_lan2_coeff_down[i] :
						      sun8i_wb_lan2_coeff[i]);
			sun8i_wb_write(wb, SUN8I_WB_C_HCOEFF(i),
				       yuv || cs_w > width ?
				       sun8i_wb_lan2_coeff_down[i] :
				       sun8i_wb_lan2_coeff[i]);
		}
	}
	if (yuv)
		bypass |= SUN8I_WB_BYPASS_CSC_EN;
	sun8i_wb_write(wb, SUN8I_WB_BYPASS_REG, bypass);

	sun8i_wb_write(wb, SUN8I_WB_FS_HSTEP_REG, sun8i_wb_fs_step(cs_w, width));
	sun8i_wb_write(wb, SUN8I_WB_FS_VSTEP_REG, sun8i_wb_fs_step(cs_h, height));
	sun8i_wb_write(wb, SUN8I_WB_FS_INSIZE_REG,
		       (cs_w - 1) | ((cs_h - 1) << 16));
	sun8i_wb_write(wb, SUN8I_WB_FS_OUTSIZE_REG,
		       (width - 1) | ((height - 1) << 16));

	/* If YUV output, set the RGB -> Y'CbCr matrix */
	if (yuv) {
		/*
		 * The BSP's "rgb2yuv601" table; on the H5 it produces BT.709
		 * limited range (Y within 1 code of BT.709, 28 off BT.601).
		 */
		static const u16 csc[3][3] = {
			{ 0x00bb, 0x0274, 0x003f },
			{ 0x1f98, 0x1ea5, 0x01c1 },
			{ 0x01c1, 0x1e67, 0x1fd7 },
		};
		static const u32 csc_const[3] = {
			0x04200, 0x20200, 0x20200,
		};
		int r, c;

		for (r = 0; r < 3; r++) {
			for (c = 0; c < 3; c++)
				sun8i_wb_write(wb,
					       SUN8I_WB_CSC_COEFF(r, c),
					       csc[r][c]);
			sun8i_wb_write(wb, SUN8I_WB_CSC_CONST(r),
				       csc_const[r]);
		}
	}

	/* Enable writeback interrupt */
	sun8i_wb_write(wb, SUN8I_WB_INT_REG, SUN8I_WB_INT_EN);

	/* Clear any pending status */
	sun8i_wb_write(wb, SUN8I_WB_STATUS_REG, SUN8I_WB_STATUS_CLEAR);

	/* Trigger writeback: set start bit */
	sun8i_wb_write(wb, SUN8I_WB_GCTRL_REG,
		       sun8i_wb_read(wb, SUN8I_WB_GCTRL_REG) |
		       SUN8I_WB_GCTRL_START);
}

/* A DRM writeback job's capture into @fb at the CRTC's mode */
static void sun8i_wb_hw_start(struct sun8i_wb *wb,
			      struct drm_framebuffer *fb,
			      struct drm_crtc_state *crtc_state)
{
	dma_addr_t addr[3] = { 0 };
	u32 hw_fmt;
	int i;

	sun8i_wb_drm_fmt_to_hw(fb->format->format, &hw_fmt);
	for (i = 0; i < fb->format->num_planes && i < 3; i++)
		addr[i] = drm_fb_dma_get_gem_obj(fb, i)->dma_addr + fb->offsets[i];
	atomic_set(&wb->active, 1);
	sun8i_wb_hw_start_raw(wb, hw_fmt, sun8i_wb_fmt_is_yuv(fb->format->format),
			      crtc_state->mode.hdisplay, crtc_state->mode.vdisplay,
			      0, 0, 0, 0,
			      crtc_state->mode.hdisplay, crtc_state->mode.vdisplay,
			      addr[0], fb->pitches[0],
			      addr[1], fb->format->num_planes >= 2 ? fb->pitches[1] : 0,
			      addr[2]);
}

/* The external job @job's capture: NV12, chroma pitch the luma's */
static void sun8i_wb_ext_start(struct sun8i_wb *wb, struct sun8i_wb_ext_job *job)
{
	wb->ext_cur = job;
	sun8i_wb_hw_start_raw(wb, SUN8I_WB_FMT_YUV420_SP_UVUV, true,
			      job->src_width, job->src_height,
			      job->crop_x, job->crop_y, job->crop_w, job->crop_h,
			      job->width, job->height,
			      job->y, job->pitch, job->uv, job->pitch, 0);
}

static void sun8i_wb_hw_stop(struct sun8i_wb *wb)
{
	/* Disable interrupt */
	sun8i_wb_write(wb, SUN8I_WB_INT_REG, 0);

	/* Clear status */
	sun8i_wb_write(wb, SUN8I_WB_STATUS_REG, SUN8I_WB_STATUS_CLEAR);

	/* Disable writeback */
	sun8i_wb_write(wb, SUN8I_WB_GCTRL_REG, 0);
}

/* --- DRM connector callbacks ------------------------------------------- */

static const struct drm_connector_funcs sun8i_wb_connector_funcs = {
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.destroy		= drm_connector_cleanup,
	.atomic_create_state	= drm_atomic_helper_connector_create_state,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

static int sun8i_wb_atomic_check(struct drm_connector *connector,
				 struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb;
	u32 hw_fmt;
	int ret;

	if (!conn_state->writeback_job || !conn_state->writeback_job->fb)
		return 0;

	if (!conn_state->crtc)
		return 0;

	/* the block is a capture node's while it streams (sun8i_wb_ext_queue()) */
	{
		struct sun8i_wb *wb = wb_conn_to_sun8i_wb(drm_connector_to_writeback(connector));
		unsigned long flags;
		bool busy;

		spin_lock_irqsave(&wb->ext_lock, flags);
		busy = wb->ext_cur || !list_empty(&wb->ext_jobs);
		spin_unlock_irqrestore(&wb->ext_lock, flags);
		if (busy)
			return -EBUSY;
	}

	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	fb = conn_state->writeback_job->fb;

	/* Writeback FB must match display mode dimensions */
	if (fb->width != crtc_state->mode.hdisplay ||
	    fb->height != crtc_state->mode.vdisplay)
		return -EINVAL;

	/* Verify dimensions within WB limits */
	if (fb->width < SUN8I_WB_MIN_WIDTH ||
	    fb->width > SUN8I_WB_MAX_WIDTH ||
	    fb->height < SUN8I_WB_MIN_HEIGHT ||
	    fb->height > SUN8I_WB_MAX_HEIGHT)
		return -EINVAL;

	if (sun8i_wb_fmt_is_yuv(fb->format->format) &&
	    fb->width > SUN8I_WB_YUV420_MAX_WIDTH)
		return -EINVAL;

	/* Verify format is supported */
	if (sun8i_wb_drm_fmt_to_hw(fb->format->format, &hw_fmt))
		return -EINVAL;

	ret = drm_atomic_helper_check_wb_connector_state(connector, state);
	if (ret < 0)
		return ret;

	return 0;
}

static int sun8i_wb_get_modes(struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;

	return drm_add_modes_noedid(connector, dev->mode_config.max_width,
				    dev->mode_config.max_height);
}

/*
 * No prepare/cleanup_writeback_job hooks: a DMA framebuffer needs no per-job
 * mapping, and the core's drm_writeback_prepare_job() is what CALLS those
 * hooks -- a hook that calls it back recurses until the stack overflows.
 */
static void sun8i_wb_atomic_commit(struct drm_connector *connector,
				   struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct drm_writeback_connector *wb_conn =
		container_of(connector, struct drm_writeback_connector, base);
	struct sun8i_wb *wb = wb_conn_to_sun8i_wb(wb_conn);
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb;
	unsigned long flags;

	if (!conn_state->writeback_job || !conn_state->writeback_job->fb) {
		/*
		 * a capture still in flight completes (and signals) at vblank;
		 * an external one is its node's to stop
		 */
		spin_lock_irqsave(&wb->ext_lock, flags);
		if (!atomic_read(&wb->active) && !wb->ext_cur)
			sun8i_wb_hw_stop(wb);
		spin_unlock_irqrestore(&wb->ext_lock, flags);
		return;
	}

	fb = conn_state->writeback_job->fb;
	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);

	drm_writeback_queue_job(wb_conn, conn_state);

	/*
	 * Decide under ext_lock: sun8i_wb_atomic_check() saw the block free,
	 * but a capture node may have queued a job since. sun8i_wb_ext_queue()
	 * reads wb->active under the same lock, so once the job is started here
	 * no node job can start over it, and a node job already queued fails
	 * this one instead of having its registers overwritten.
	 */
	spin_lock_irqsave(&wb->ext_lock, flags);
	if (wb->ext_cur || !list_empty(&wb->ext_jobs)) {
		spin_unlock_irqrestore(&wb->ext_lock, flags);
		drm_writeback_signal_completion(wb_conn, -EBUSY);
		return;
	}
	sun8i_wb_hw_start(wb, fb, crtc_state);
	spin_unlock_irqrestore(&wb->ext_lock, flags);
}

static const struct drm_connector_helper_funcs sun8i_wb_conn_helper_funcs = {
	.get_modes		= sun8i_wb_get_modes,
	.atomic_commit		= sun8i_wb_atomic_commit,
	.atomic_check		= sun8i_wb_atomic_check,
};

/* --- Completion (called from vblank/irq context) ----------------------- */

static bool sun8i_wb_ext_idle(struct sun8i_wb *wb);

void sun8i_wb_finish(struct sun8i_wb *wb)
{
	u32 status;
	int ret = 0;

	status = sun8i_wb_read(wb, SUN8I_WB_STATUS_REG);

	/* Clear all status bits */
	sun8i_wb_write(wb, SUN8I_WB_STATUS_REG, SUN8I_WB_STATUS_CLEAR);

	if (!(status & SUN8I_WB_STATUS_FINISH)) {
		/* No writeback in progress or not yet complete */
		return;
	}

	if (status & (SUN8I_WB_STATUS_OVERFLOW | SUN8I_WB_STATUS_TIMEOUT))
		ret = -EIO;

	/*
	 * An external capture: complete it, and start the next queued one at
	 * once, so buffers queued ahead capture consecutive frames.
	 */
	spin_lock(&wb->ext_lock);
	if (wb->ext_cur) {
		struct sun8i_wb_ext_job *job = wb->ext_cur, *next;
		bool put;

		wb->ext_cur = NULL;
		sun8i_wb_hw_stop(wb);
		next = list_first_entry_or_null(&wb->ext_jobs,
						struct sun8i_wb_ext_job, list);
		if (next) {
			list_del(&next->list);
			sun8i_wb_ext_start(wb, next);
		}
		put = sun8i_wb_ext_idle(wb);
		spin_unlock(&wb->ext_lock);
		job->done(job->ctx, ret);
		if (put)
			drm_crtc_vblank_put(wb->ext_crtc);
		return;
	}

	/*
	 * Only a capture this driver started has a job to complete: the FINISH
	 * bit can read set with none queued, and signalling then trips
	 * drm_writeback_signal_completion()'s empty-queue WARN. The job is
	 * signalled before the block reads free, both under ext_lock, so a
	 * node job queued once it is free cannot make a following commit
	 * signal -EBUSY ahead of this job's status.
	 */
	if (!atomic_read(&wb->active)) {
		spin_unlock(&wb->ext_lock);
		return;
	}

	/* Stop the writeback hardware (one-shot) */
	sun8i_wb_hw_stop(wb);

	drm_writeback_signal_completion(&wb->wb_connector, ret);
	atomic_set(&wb->active, 0);
	spin_unlock(&wb->ext_lock);
}

/* --- Captures outside DRM (sun8i_wb_v4l2.c) ------------------------------ */

/* The one DE2 writeback block (the H3/H5 have one mixer with it) */
static struct sun8i_wb *sun8i_wb_ext;

struct sun8i_wb *sun8i_wb_ext_get(void)
{
	return sun8i_wb_ext;
}
EXPORT_SYMBOL_GPL(sun8i_wb_ext_get);

struct device *sun8i_wb_ext_device(struct sun8i_wb *wb)
{
	return wb->wb_connector.base.dev->dev;
}
EXPORT_SYMBOL_GPL(sun8i_wb_ext_device);

/*
 * The active size of the CRTC the mixer feeds; -ENODEV while that CRTC is off
 * (nothing reaches the writeback then). Process context.
 */
int sun8i_wb_ext_mode(struct sun8i_wb *wb, u32 *width, u32 *height)
{
	struct drm_device *drm = wb->wb_connector.base.dev;
	struct drm_crtc *crtc;
	int ret = -ENODEV;

	drm_for_each_crtc(crtc, drm) {
		if (drm_crtc_to_sun4i_crtc(crtc)->engine != &wb->mixer->engine)
			continue;
		drm_modeset_lock(&crtc->mutex, NULL);
		if (crtc->state && crtc->state->active) {
			*width = crtc->state->mode.hdisplay;
			*height = crtc->state->mode.vdisplay;
			ret = 0;
		}
		drm_modeset_unlock(&crtc->mutex);
		wb->ext_crtc = crtc;
		break;
	}
	return ret;
}
EXPORT_SYMBOL_GPL(sun8i_wb_ext_mode);

/*
 * Queue @job: started now when the block is idle, else after the captures
 * ahead of it (from the vblank interrupt). -EBUSY while a DRM writeback job
 * holds the block. @job->done runs from the vblank interrupt.
 */
int sun8i_wb_ext_queue(struct sun8i_wb *wb, struct sun8i_wb_ext_job *job)
{
	unsigned long flags;

	bool get_vblank = false;

	if (job->width < SUN8I_WB_MIN_WIDTH || job->width > SUN8I_WB_YUV420_MAX_WIDTH ||
	    job->height < SUN8I_WB_MIN_HEIGHT || job->height > SUN8I_WB_MAX_HEIGHT ||
	    job->src_width > SUN8I_WB_MAX_WIDTH || job->src_height > SUN8I_WB_MAX_HEIGHT ||
	    job->width > job->src_width || job->height > job->src_height)
		return -EINVAL;
	if (!wb->ext_crtc)
		return -ENODEV;	/* sun8i_wb_ext_mode() found no CRTC */
	spin_lock_irqsave(&wb->ext_lock, flags);
	if (atomic_read(&wb->active)) {
		spin_unlock_irqrestore(&wb->ext_lock, flags);
		return -EBUSY;
	}
	if (!wb->ext_vblank) {
		wb->ext_vblank = true;
		get_vblank = true;
	}
	spin_unlock_irqrestore(&wb->ext_lock, flags);
	/* completion is the vblank interrupt's: keep it on while captures are pending */
	if (get_vblank && drm_crtc_vblank_get(wb->ext_crtc)) {
		spin_lock_irqsave(&wb->ext_lock, flags);
		wb->ext_vblank = false;
		spin_unlock_irqrestore(&wb->ext_lock, flags);
		return -EIO;	/* the CRTC is off */
	}
	spin_lock_irqsave(&wb->ext_lock, flags);
	/* a DRM writeback job may have started while the lock was dropped */
	if (atomic_read(&wb->active)) {
		bool put = sun8i_wb_ext_idle(wb);

		spin_unlock_irqrestore(&wb->ext_lock, flags);
		if (put)
			drm_crtc_vblank_put(wb->ext_crtc);
		return -EBUSY;
	}
	if (wb->ext_cur) {
		list_add_tail(&job->list, &wb->ext_jobs);
	} else {
		INIT_LIST_HEAD(&job->list);
		sun8i_wb_ext_start(wb, job);
	}
	spin_unlock_irqrestore(&wb->ext_lock, flags);
	return 0;
}

/* Called with ext_lock held: drop the vblank reference once nothing is pending */
static bool sun8i_wb_ext_idle(struct sun8i_wb *wb)
{
	if (wb->ext_cur || !list_empty(&wb->ext_jobs) || !wb->ext_vblank)
		return false;
	wb->ext_vblank = false;
	return true;
}
EXPORT_SYMBOL_GPL(sun8i_wb_ext_queue);

/*
 * Every job whose completion is @done: the queued ones and the one the block
 * is writing, which is stopped first. Each is completed with -ECANCELED before
 * this returns, so its buffer is the caller's again. The block's DMA stops
 * with its control register; a frame time later nothing of it is in flight.
 * Returns how many were cancelled. Process context.
 */
int sun8i_wb_ext_cancel(struct sun8i_wb *wb, void (*done)(void *ctx, int status))
{
	struct sun8i_wb_ext_job *job, *tmp, *cur = NULL;
	unsigned long flags;
	LIST_HEAD(gone);
	bool put;
	int n = 0;

	spin_lock_irqsave(&wb->ext_lock, flags);
	list_for_each_entry_safe(job, tmp, &wb->ext_jobs, list) {
		if (job->done == done)
			list_move_tail(&job->list, &gone);
	}
	if (wb->ext_cur && wb->ext_cur->done == done) {
		cur = wb->ext_cur;
		wb->ext_cur = NULL;
		sun8i_wb_hw_stop(wb);
	}
	put = sun8i_wb_ext_idle(wb);
	spin_unlock_irqrestore(&wb->ext_lock, flags);
	if (put)
		drm_crtc_vblank_put(wb->ext_crtc);

	if (cur) {
		msleep(50);	/* past the frame it may have been writing */
		cur->done(cur->ctx, -ECANCELED);
		n++;
	}
	list_for_each_entry_safe(job, tmp, &gone, list) {
		list_del(&job->list);
		job->done(job->ctx, -ECANCELED);
		n++;
	}
	return n;
}
EXPORT_SYMBOL_GPL(sun8i_wb_ext_cancel);

/* @gone runs when the display driver unbinds, before the block is freed */
void sun8i_wb_ext_set_gone(struct sun8i_wb *wb, void (*gone)(void *ctx), void *ctx)
{
	wb->ext_gone = gone;
	wb->ext_gone_ctx = ctx;
}
EXPORT_SYMBOL_GPL(sun8i_wb_ext_set_gone);

/*
 * @changed(@ctx, on, width, height) runs at each enable of the CRTC the mixer
 * feeds (@on, with its size) and each disable, in process context from the
 * commit; it must take no DRM lock. NULL unsets it.
 */
void sun8i_wb_ext_set_changed(struct sun8i_wb *wb,
			      void (*changed)(void *ctx, bool on, u32 width, u32 height),
			      void *ctx)
{
	mutex_lock(&wb->ext_changed_lock);
	wb->ext_changed = changed;
	wb->ext_changed_ctx = ctx;
	mutex_unlock(&wb->ext_changed_lock);
}
EXPORT_SYMBOL_GPL(sun8i_wb_ext_set_changed);

void sun8i_wb_crtc_changed(struct sun8i_wb *wb, bool on, u32 width, u32 height)
{
	mutex_lock(&wb->ext_changed_lock);
	if (wb->ext_changed)
		wb->ext_changed(wb->ext_changed_ctx, on, width, height);
	mutex_unlock(&wb->ext_changed_lock);
}

static void sun8i_wb_ext_release(void *data)
{
	struct sun8i_wb *wb = data;

	if (wb->ext_gone)
		wb->ext_gone(wb->ext_gone_ctx);
	mutex_lock(&wb->ext_changed_lock);
	wb->ext_changed = NULL;
	mutex_unlock(&wb->ext_changed_lock);
	sun8i_wb_ext = NULL;
}

/* --- Initialization ---------------------------------------------------- */

int sun8i_wb_init(struct drm_device *drm, struct sun8i_mixer *mixer,
		  void __iomem *wb_regs)
{
	struct sun8i_wb *wb;
	int ret;

	wb = devm_kzalloc(drm->dev, sizeof(*wb), GFP_KERNEL);
	if (!wb)
		return -ENOMEM;

	wb->mixer = mixer;
	wb->regs = wb_regs;
	spin_lock_init(&wb->ext_lock);
	INIT_LIST_HEAD(&wb->ext_jobs);
	mutex_init(&wb->ext_changed_lock);

	drm_connector_helper_add(&wb->wb_connector.base,
				 &sun8i_wb_conn_helper_funcs);

	ret = drm_writeback_connector_init(drm, &wb->wb_connector,
					   &sun8i_wb_connector_funcs,
					   NULL,
					   sun8i_wb_formats,
					   ARRAY_SIZE(sun8i_wb_formats),
					   BIT(0));  /* possible_crtcs */
	if (ret)
		return ret;

	mixer->wb = wb;

	/* a capture node outside DRM finds the block here until it unbinds */
	sun8i_wb_ext = wb;
	return devm_add_action_or_reset(drm->dev, sun8i_wb_ext_release, wb);
}
