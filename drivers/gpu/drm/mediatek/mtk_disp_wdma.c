// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 * Copyright (c) 2025 Collabora Ltd
 *                    AngeloGioacchino Del Regno <angelogioacchino.delregno@collabora.com>
 *
 * Ported to linux-6.18.y-lc and extended for MediaTek MT8195 (vdosys0) writeback
 * capture (DISP-007). Local changes vs the upstream Collabora leaf (c0450b2):
 *   - hardware frame-done IRQ is OPTIONAL (mt8195 has no sourced GIC-SPI line;
 *     completion is driven off the WDMA0_FRAME_DONE GCE event via CMDQ instead);
 *   - added the mt8195 compatible + driver-data (34-bit DST_ADDR-MSB variant).
 */

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_writeback.h>

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/wordpart.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mtk_gem.h"

#define DISP_REG_WDMA_INT_ENABLE		0x000
 #define WDMA_FRAME_COMPLETE_INT		BIT(0)
#define DISP_REG_WDMA_INT_STATUS		0x004
#define DISP_REG_WDMA_EN			0x008
 #define WDMA_ENGINE_EN				BIT(0)
#define DISP_REG_WDMA_CFG			0x014
 #define WDMA_CFG_OUT_FMT			GENMASK(7, 4)
  #define WDMA_OUT_FMT_RGB565			0
  #define WDMA_OUT_FMT_RGB888			1
  #define WDMA_OUT_FMT_RGBA8888			2
  #define WDMA_OUT_FMT_ARGB8888			3
  #define WDMA_OUT_FMT_UYVY			4
  #define WDMA_OUT_FMT_YUY2			5
  #define WDMA_OUT_FMT_P010			6
  #define WDMA_OUT_FMT_Y_ONLY			7
  #define WDMA_OUT_FMT_I420			8
  #define WDMA_OUT_FMT_ARGB2101010		11
  #define WDMA_OUT_FMT_NV12			12
 #define WDMA_CT_EN				BIT(11)
 #define WDMA_CFG_SWAP				BIT(16)
 #define WDMA_UFO_DCP_ENABLE			BIT(17)
 #define WDMA_INT_MTX_SEL			GENMASK(27, 23)
  #define WDMA_CT_COEF_RGB_TO_JPEG		0
  #define WDMA_CT_COEF_JPEG_TO_RGB		4
#define DISP_REG_WDMA_SRC_SIZE			0x018
#define DISP_REG_WDMA_CLIP_SIZE			0x01c
 #define WDMA_HEIGHT_PX				GENMASK(29, 16)
 #define WDMA_WIDTH_PX				GENMASK(13, 0)
#define DISP_REG_WDMA_CLIP_COORD		0x020
 #define WDMA_CLIP_Y_COORD			GENMASK(29, 16)
 #define WDMA_CLIP_X_COORD			GENMASK(13, 0)
#define DISP_REG_WDMA_SHADOW_CTRL		0x024
 #define WDMA_FORCE_COMMIT			BIT(0)
 #define WDMA_BYPASS_SHADOW			BIT(1)
#define DISP_REG_WDMA_DST_W_IN_BYTE		0x028
#define DISP_REG_WDMA_DST_UV_PITCH		0x078
 #define WDMA_UV_DST_W_IN_BYTE			GENMASK(15, 0)
#define DISP_REG_WDMA_DST_ADDR_LSB		0xf00
#define DISP_REG_WDMA_DST_ADDR_MSB_MT6893	0xf20
#define DISP_REG_WDMA_DST_ADDRX(r, x)		(r + (x * 0x4))

/* Packed RGB only: the YUV outputs need the colour-transform setup too. */
static const u32 mtk_wdma_wb_output_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_BGR888,
	DRM_FORMAT_RGB565,
};

static const u32 mt6893_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_BGRA8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_BGR888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_YUV420,
	DRM_FORMAT_YVU420,
	DRM_FORMAT_UYVY,
	DRM_FORMAT_YUYV,
};

struct mtk_disp_wdma_data {
	u32 reg_wdma_dst_addr0_msb;
	const u32 *formats;
	size_t num_formats;
	/* SHADOW_CTRL at 0x024; mt8183's WDMA map has no register there */
	bool has_shadow;
};

struct mtk_disp_wdma {
	struct device			*dev;
	struct clk			*clk;
	void __iomem			*regs;
	struct cmdq_client_reg		cmdq_reg;
	const struct mtk_disp_wdma_data	*data;
	void				(*vblank_cb)(void *data);
	void				*vblank_cb_data;
	int				irq;
	struct drm_writeback_connector	wb_connector;
	/* the writeback connector exists: a CRTC on this board carries the tap */
	bool				wb_bound;

	/*
	 * One writeback job at a time. The connector's atomic_commit fills
	 * wb_job and sets wb_queued; the CRTC's vblank IRQ arms the engine
	 * (mtk_wdma_wb_arm) and, a frame later, finishes it
	 * (mtk_wdma_wb_finish). wb_lock orders the two contexts.
	 */
	spinlock_t			wb_lock;
	bool				wb_queued;
	bool				wb_running;
	/*
	 * INT_STATUS bits the IRQ handler cleared while a job ran: where the
	 * DT gives WDMA an interrupt (mt8188), the handler zeroes INT_STATUS
	 * and would otherwise take frame-complete from mtk_wdma_wb_frame_done().
	 */
	u32				wb_sta;
	struct drm_crtc			*wb_crtc;
	struct {
		dma_addr_t		addr;
		u32			pitch;
		u32			format;
		u32			width;
		u32			height;
	} wb_job;
};

static inline struct mtk_disp_wdma *connector_to_wdma(struct drm_connector *connector)
{
	return container_of(connector, struct mtk_disp_wdma, wb_connector.base);
}

static irqreturn_t mtk_disp_wdma_irq_handler(int irq, void *dev_id)
{
	struct mtk_disp_wdma *wdma = dev_id;
	u32 sta;

	/* A running writeback job keeps what this clear would take from it */
	spin_lock(&wdma->wb_lock);
	sta = readl(wdma->regs + DISP_REG_WDMA_INT_STATUS);
	if (wdma->wb_running)
		wdma->wb_sta |= sta;
	/* Clear frame completion interrupt */
	writel(0x0, wdma->regs + DISP_REG_WDMA_INT_STATUS);
	spin_unlock(&wdma->wb_lock);

	if (!wdma->vblank_cb)
		return IRQ_NONE;

	wdma->vblank_cb(wdma->vblank_cb_data);

	/* Writeback completion is signalled by mtk_wdma_wb_finish(). */
	return IRQ_HANDLED;
}

static void wdma_update_bits(struct device *dev, unsigned int reg,
			     unsigned int mask, unsigned int val)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	unsigned int tmp = readl(wdma->regs + reg);

	tmp = (tmp & ~mask) | (val & mask);
	writel(tmp, wdma->regs + reg);
}

void mtk_wdma_register_vblank_cb(struct device *dev,
				 void (*vblank_cb)(void *),
				 void *vblank_cb_data)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	wdma->vblank_cb = vblank_cb;
	wdma->vblank_cb_data = vblank_cb_data;
}

void mtk_wdma_unregister_vblank_cb(struct device *dev)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	wdma->vblank_cb = NULL;
	wdma->vblank_cb_data = NULL;
}

void mtk_wdma_enable_vblank(struct device *dev)
{
	wdma_update_bits(dev, DISP_REG_WDMA_INT_ENABLE, WDMA_FRAME_COMPLETE_INT,
			 WDMA_FRAME_COMPLETE_INT);
}

void mtk_wdma_disable_vblank(struct device *dev)
{
	wdma_update_bits(dev, DISP_REG_WDMA_INT_ENABLE, WDMA_FRAME_COMPLETE_INT, 0);
}

const u32 *mtk_wdma_get_formats(struct device *dev)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	return wdma->data->formats;
}

size_t mtk_wdma_get_num_formats(struct device *dev)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	return wdma->data->num_formats;
}

int mtk_wdma_clk_enable(struct device *dev)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	return clk_prepare_enable(wdma->clk);
}

void mtk_wdma_clk_disable(struct device *dev)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	clk_disable_unprepare(wdma->clk);
}

void mtk_wdma_start(struct device *dev)
{
	wdma_update_bits(dev, DISP_REG_WDMA_EN, WDMA_ENGINE_EN,
			 WDMA_ENGINE_EN);
}

void mtk_wdma_stop(struct device *dev)
{
	wdma_update_bits(dev, DISP_REG_WDMA_EN, WDMA_ENGINE_EN, 0);
}

void mtk_wdma_config(struct device *dev, unsigned int width,
		     unsigned int height, unsigned int vrefresh,
		     unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	if (wdma->data->has_shadow)
		writel(WDMA_FORCE_COMMIT | WDMA_BYPASS_SHADOW,
		       wdma->regs + DISP_REG_WDMA_SHADOW_CTRL);
}

static u32 wdma_fmt_convert(unsigned int fmt)
{
	switch (fmt) {
	default:
	case DRM_FORMAT_RGB565:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_RGB565);
	case DRM_FORMAT_BGR565:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_RGB565) | WDMA_CFG_SWAP;
	case DRM_FORMAT_RGB888:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_RGB888);
	case DRM_FORMAT_BGR888:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_RGB888) | WDMA_CFG_SWAP;
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_RGBA8888:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_RGBA8888);
	case DRM_FORMAT_BGRX8888:
	case DRM_FORMAT_BGRA8888:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_RGBA8888) | WDMA_CFG_SWAP;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_ARGB8888);
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_ARGB8888) | WDMA_CFG_SWAP;
	case DRM_FORMAT_UYVY:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_UYVY);
	case DRM_FORMAT_YUYV:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_YUY2);
	case DRM_FORMAT_YUV420:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_I420);
	case DRM_FORMAT_YVU420:
		return FIELD_PREP(WDMA_CFG_OUT_FMT, WDMA_OUT_FMT_I420) | WDMA_CFG_SWAP;
	}
}

unsigned int mtk_wdma_layer_nr(struct device *dev)
{
	return 1;
}

static void mtk_wdma_ddp_write_dst_addr(struct cmdq_pkt *cmdq_pkt, u64 val,
					u8 reg_id, struct mtk_disp_wdma *wdma)
{
	mtk_ddp_write(cmdq_pkt, lower_32_bits(val), &wdma->cmdq_reg, wdma->regs,
		      DISP_REG_WDMA_DST_ADDRX(DISP_REG_WDMA_DST_ADDR_LSB, reg_id));

	if (wdma->data->reg_wdma_dst_addr0_msb == 0)
		return;

	mtk_ddp_write(cmdq_pkt, upper_32_bits(val), &wdma->cmdq_reg, wdma->regs,
		      DISP_REG_WDMA_DST_ADDRX(wdma->data->reg_wdma_dst_addr0_msb,
					      reg_id));
}

static void mtk_wdma_format_config(struct mtk_disp_wdma *wdma,
				   struct mtk_plane_pending_state *pending,
				   const struct drm_format_info *fmt_info,
				   struct cmdq_pkt *cmdq_pkt)
{
	unsigned int u_off, u_stride, u_size, v_off;
	u32 val;

	/*
	 * For RGB formats, this sets the image destionation address;
	 * For YUV formats, this sets the Y component destination address.
	 */
	mtk_wdma_ddp_write_dst_addr(cmdq_pkt, pending->addr, 0, wdma);

	if (!fmt_info->is_yuv) {
		/* Disable color transform matrix and data compression */
		mtk_ddp_write_mask(cmdq_pkt, 0, &wdma->cmdq_reg, wdma->regs,
				   DISP_REG_WDMA_CFG,
				   WDMA_UFO_DCP_ENABLE | WDMA_CT_EN);
		return;
	}

	/* Additional format config required only for 420 sampling */
	if (!drm_format_info_is_yuv_sampling_420(fmt_info))
		return;

	u_off = pending->pitch * pending->height;
	u_stride = pending->pitch / 2;

	if (drm_format_info_is_yuv_planar(fmt_info)) {
		/* YUV420 or YVU420 */
		u_stride = ALIGN(u_stride, 16);
		u_size = u_stride * pending->height / 2;
		v_off = u_off + u_size;
	} else {
		/* NV12 or NV21 */
		u_size = u_stride * pending->height / 2;
		v_off = 0;
	}

	/* Set U and V components destination addresses */
	mtk_wdma_ddp_write_dst_addr(cmdq_pkt, pending->addr + u_off, 1, wdma);
	mtk_wdma_ddp_write_dst_addr(cmdq_pkt, pending->addr + v_off, 2, wdma);

	mtk_ddp_write(cmdq_pkt, FIELD_PREP(WDMA_UV_DST_W_IN_BYTE, u_stride),
		      &wdma->cmdq_reg, wdma->regs, DISP_REG_WDMA_DST_UV_PITCH);

	/* Color transform coefficient selection */
	val = FIELD_PREP_CONST(WDMA_INT_MTX_SEL, WDMA_CT_COEF_JPEG_TO_RGB);
	mtk_ddp_write_mask(cmdq_pkt, val, &wdma->cmdq_reg, wdma->regs,
			   DISP_REG_WDMA_CFG, WDMA_INT_MTX_SEL);

	/* Enable color transform matrix, disable data compression */
	mtk_ddp_write_mask(cmdq_pkt, WDMA_CT_EN, &wdma->cmdq_reg, wdma->regs,
			   DISP_REG_WDMA_CFG, WDMA_UFO_DCP_ENABLE | WDMA_CT_EN);
}

void mtk_wdma_layer_config(struct device *dev, unsigned int idx,
			   struct mtk_plane_state *state,
			   struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	struct mtk_plane_pending_state *pending = &state->pending;
	unsigned int pitch = pending->pitch & 0xffff;
	unsigned int fmt = pending->format;
	unsigned int con = wdma_fmt_convert(fmt);
	const struct drm_format_info *fmt_info = drm_format_info(fmt);
	u16 clip_sz_h = pending->height;
	u16 clip_sz_w = pending->width;
	u32 val;

	val = FIELD_PREP(WDMA_HEIGHT_PX, pending->height);
	val |= FIELD_PREP(WDMA_WIDTH_PX, pending->width);
	mtk_ddp_write(cmdq_pkt, val, &wdma->cmdq_reg, wdma->regs,
		      DISP_REG_WDMA_SRC_SIZE);

	val = FIELD_PREP(WDMA_HEIGHT_PX, pending->y);
	val |= FIELD_PREP(WDMA_WIDTH_PX, pending->x);
	mtk_ddp_write(cmdq_pkt, val, &wdma->cmdq_reg, wdma->regs,
		      DISP_REG_WDMA_CLIP_COORD);

	if (fmt_info->is_yuv) {
		if ((pending->y + pending->height) % 2)
			clip_sz_h--;

		if ((pending->x + pending->width) % 2)
			clip_sz_w--;
	}
	val = FIELD_PREP(WDMA_HEIGHT_PX, clip_sz_h);
	val |= FIELD_PREP(WDMA_WIDTH_PX, clip_sz_w);
	mtk_ddp_write(cmdq_pkt, val, &wdma->cmdq_reg, wdma->regs,
		      DISP_REG_WDMA_CLIP_SIZE);

	mtk_ddp_write(cmdq_pkt, con, &wdma->cmdq_reg, wdma->regs,
		      DISP_REG_WDMA_CFG);
	mtk_ddp_write(cmdq_pkt, pitch, &wdma->cmdq_reg, wdma->regs,
		      DISP_REG_WDMA_DST_W_IN_BYTE);

	mtk_wdma_format_config(wdma, pending, fmt_info, cmdq_pkt);
}

/*
 * Writeback run, driven from the CRTC's vblank IRQ (mtk_crtc_wb_vblank):
 *
 *   vblank N    mtk_wdma_wb_arm(): program the engine and enable it; the
 *               CRTC then adds WDMA to its mutex and sets the OVL->WDMA MOUT
 *               bit, so frame N+1 fans out to both RDMA and WDMA.
 *   vblank N+1  mtk_wdma_wb_frame_done() polls the frame-complete status
 *               briefly (WDMA trails OVL by a few lines); the CRTC clears the
 *               MOUT bit and the mutex bit, then mtk_wdma_wb_finish() stops
 *               the engine and signals the job.
 *
 * Everything is a CPU write inside vblank, the same window mtk_crtc already
 * uses for its non-CMDQ configs. No GCE thread waits on a WDMA event, so a
 * WDMA that never completes cannot stall the display's own updates: the CRTC
 * gives up after a few vblanks and signals -ETIMEDOUT.
 *
 * INT_ENABLE is set while the job runs. No handler is registered on mt8195,
 * but the GIC still latches the line as pending, which is how its SPI number
 * is read.
 */
bool mtk_wdma_wb_arm(struct device *dev, struct drm_crtc *crtc)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	const struct drm_format_info *fmt_info;
	unsigned long flags;
	u32 size;

	spin_lock_irqsave(&wdma->wb_lock, flags);
	/*
	 * More than one CRTC may carry the tap (MT8183: the main and the ext
	 * path); only the one the job was committed on arms it.
	 */
	if (!wdma->wb_queued || wdma->wb_running || wdma->wb_crtc != crtc) {
		spin_unlock_irqrestore(&wdma->wb_lock, flags);
		return false;
	}

	if (clk_enable(wdma->clk)) {
		spin_unlock_irqrestore(&wdma->wb_lock, flags);
		return false;
	}

	fmt_info = drm_format_info(wdma->wb_job.format);
	size = FIELD_PREP(WDMA_HEIGHT_PX, wdma->wb_job.height) |
	       FIELD_PREP(WDMA_WIDTH_PX, wdma->wb_job.width);

	writel(0, wdma->regs + DISP_REG_WDMA_EN);
	if (wdma->data->has_shadow)
		writel(WDMA_FORCE_COMMIT | WDMA_BYPASS_SHADOW,
		       wdma->regs + DISP_REG_WDMA_SHADOW_CTRL);
	writel(0, wdma->regs + DISP_REG_WDMA_INT_STATUS);
	writel(WDMA_FRAME_COMPLETE_INT, wdma->regs + DISP_REG_WDMA_INT_ENABLE);
	writel(size, wdma->regs + DISP_REG_WDMA_SRC_SIZE);
	writel(0, wdma->regs + DISP_REG_WDMA_CLIP_COORD);
	writel(size, wdma->regs + DISP_REG_WDMA_CLIP_SIZE);
	/* A whole write: output format, no colour transform, no compression */
	writel(wdma_fmt_convert(wdma->wb_job.format),
	       wdma->regs + DISP_REG_WDMA_CFG);
	writel(wdma->wb_job.pitch & 0xffff,
	       wdma->regs + DISP_REG_WDMA_DST_W_IN_BYTE);
	mtk_wdma_ddp_write_dst_addr(NULL, wdma->wb_job.addr, 0, wdma);
	writel(WDMA_ENGINE_EN, wdma->regs + DISP_REG_WDMA_EN);

	wdma->wb_queued = false;
	wdma->wb_sta = 0;
	wdma->wb_running = true;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);

	dev_dbg(dev, "writeback armed: %ux%u %p4cc pitch %u addr %pad (%u bpp)\n",
		wdma->wb_job.width, wdma->wb_job.height, &wdma->wb_job.format,
		wdma->wb_job.pitch, &wdma->wb_job.addr, fmt_info->cpp[0] * 8);
	return true;
}

/* The job's status: the register, plus what the IRQ handler cleared */
static u32 mtk_wdma_wb_status(struct mtk_disp_wdma *wdma)
{
	unsigned long flags;
	u32 sta;

	spin_lock_irqsave(&wdma->wb_lock, flags);
	sta = readl(wdma->regs + DISP_REG_WDMA_INT_STATUS) | wdma->wb_sta;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);
	return sta;
}

bool mtk_wdma_wb_frame_done(struct device *dev)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	u32 sta;

	return !read_poll_timeout_atomic(mtk_wdma_wb_status, sta,
					 sta & WDMA_FRAME_COMPLETE_INT, 5, 1000,
					 false, wdma);
}

/* Let the running engine write the next frame over the one just done */
void mtk_wdma_wb_clear_done(struct device *dev)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&wdma->wb_lock, flags);
	writel(0, wdma->regs + DISP_REG_WDMA_INT_STATUS);
	wdma->wb_sta = 0;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);
}

static void mtk_wdma_wb_signal(struct mtk_disp_wdma *wdma, int status)
{
	struct drm_crtc *crtc = wdma->wb_crtc;

	wdma->wb_crtc = NULL;
	drm_writeback_signal_completion(&wdma->wb_connector, status);
	if (crtc)
		drm_crtc_vblank_put(crtc);
	pm_runtime_put(wdma->dev);
}

void mtk_wdma_wb_finish(struct device *dev, int status)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	unsigned long flags;
	u32 sta;

	spin_lock_irqsave(&wdma->wb_lock, flags);
	if (!wdma->wb_running) {
		spin_unlock_irqrestore(&wdma->wb_lock, flags);
		return;
	}

	sta = readl(wdma->regs + DISP_REG_WDMA_INT_STATUS) | wdma->wb_sta;
	wdma->wb_sta = 0;
	writel(0, wdma->regs + DISP_REG_WDMA_EN);
	writel(0, wdma->regs + DISP_REG_WDMA_INT_ENABLE);
	writel(0, wdma->regs + DISP_REG_WDMA_INT_STATUS);
	clk_disable(wdma->clk);
	wdma->wb_running = false;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);

	if (status)
		dev_warn_ratelimited(dev, "writeback job failed (%d), INT_STATUS %#x\n",
				     status, sta);
	mtk_wdma_wb_signal(wdma, status);
}

/*
 * CRTC going down: fail a job that was queued but never armed. Only that
 * CRTC's job: another CRTC carrying the tap keeps its own.
 */
void mtk_wdma_wb_cancel(struct device *dev, struct drm_crtc *crtc)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	unsigned long flags;
	bool queued, mine;

	spin_lock_irqsave(&wdma->wb_lock, flags);
	mine = wdma->wb_crtc == crtc;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);
	if (!mine)
		return;

	mtk_wdma_wb_finish(dev, -ECANCELED);

	spin_lock_irqsave(&wdma->wb_lock, flags);
	queued = wdma->wb_queued;
	wdma->wb_queued = false;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);

	if (queued)
		mtk_wdma_wb_signal(wdma, -ECANCELED);
}

static enum drm_connector_status
mtk_wdma_wb_connector_detect(struct drm_connector *connector, bool force)
{
	return connector_status_connected;
}

static const struct drm_connector_funcs mtk_wdma_wb_connector_funcs = {
	.detect = mtk_wdma_wb_connector_detect,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static int mtk_wdma_wb_atomic_check(struct drm_encoder *encoder,
				    struct drm_crtc_state *crtc_state,
				    struct drm_connector_state *conn_state)
{
	const struct drm_display_mode *mode = &crtc_state->mode;
	struct mtk_disp_wdma *wdma =
		connector_to_wdma(conn_state->connector);
	struct drm_framebuffer *fb;
	int i;

	if (!conn_state->writeback_job || !conn_state->writeback_job->fb)
		return 0;

	/* The engine runs one job at a time (see mtk_wdma_wb_arm) */
	if (READ_ONCE(wdma->wb_queued) || READ_ONCE(wdma->wb_running))
		return -EBUSY;

	fb = conn_state->writeback_job->fb;
	if (fb->width != mode->hdisplay || fb->height != mode->vdisplay)
		return -EINVAL;
	if (fb->pitches[0] > 0xffff)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(mtk_wdma_wb_output_formats); i++) {
		if (fb->format->format == mtk_wdma_wb_output_formats[i])
			return 0;
	}

	return -EINVAL;
}

static const struct drm_encoder_helper_funcs mtk_wdma_wb_encoder_helper_funcs = {
	.atomic_check = mtk_wdma_wb_atomic_check,
};

static int mtk_wdma_wb_connector_get_modes(struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;

	return drm_add_modes_noedid(connector, dev->mode_config.max_width,
				    dev->mode_config.max_height);
}

static enum drm_mode_status
mtk_wdma_wb_connector_mode_valid(struct drm_connector *connector,
				 const struct drm_display_mode *mode)
{
	struct drm_device *dev = connector->dev;
	struct drm_mode_config *mode_config = &dev->mode_config;
	int w = mode->hdisplay, h = mode->vdisplay;

	if (w < mode_config->min_width || w > mode_config->max_width)
		return MODE_BAD_HVALUE;

	if (h < mode_config->min_height || h > mode_config->max_height)
		return MODE_BAD_VVALUE;

	return MODE_OK;
}

static void mtk_wdma_wb_connector_atomic_commit(struct drm_connector *connector,
						struct drm_atomic_state *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct mtk_disp_wdma *wdma = connector_to_wdma(connector);
	struct drm_crtc *crtc = conn_state->crtc;
	struct drm_framebuffer *fb;
	struct mtk_gem_obj *mtk_gem;
	unsigned long flags;
	int ret;

	if (WARN_ON(!conn_state->writeback_job || !crtc))
		return;

	fb = conn_state->writeback_job->fb;
	mtk_gem = to_mtk_gem_obj(fb->obj[0]);

	drm_writeback_queue_job(&wdma->wb_connector, conn_state);

	ret = pm_runtime_resume_and_get(wdma->dev);
	if (ret) {
		drm_writeback_signal_completion(&wdma->wb_connector, ret);
		return;
	}

	/* Keep the vblank IRQ that runs the job alive until it is signalled */
	ret = drm_crtc_vblank_get(crtc);
	if (ret) {
		pm_runtime_put(wdma->dev);
		drm_writeback_signal_completion(&wdma->wb_connector, ret);
		return;
	}

	spin_lock_irqsave(&wdma->wb_lock, flags);
	wdma->wb_job.addr = mtk_gem->dma_addr + fb->offsets[0];
	wdma->wb_job.pitch = fb->pitches[0];
	wdma->wb_job.format = fb->format->format;
	wdma->wb_job.width = fb->width;
	wdma->wb_job.height = fb->height;
	wdma->wb_crtc = crtc;
	wdma->wb_queued = true;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);
}

static const struct drm_connector_helper_funcs mtk_wdma_wb_connector_helper_funcs = {
	.get_modes = mtk_wdma_wb_connector_get_modes,
	.mode_valid = mtk_wdma_wb_connector_mode_valid,
	.atomic_commit = mtk_wdma_wb_connector_atomic_commit,
};

static int mtk_disp_wdma_bind(struct device *dev, struct device *master,
			      void *data)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	struct drm_device *drm_dev = data;
	int crtcs, ret;

	/*
	 * The tap rides one CRTC's path (the SoC data's wb_path), and that path
	 * exists only where the board enables every component on it: an MT8183
	 * board with no DSI panel (MED-MT83-ACE: DPI to an HDMI bridge) has no
	 * main CRTC. No CRTC means no writeback on this board, not a failed
	 * display: failing here fails the whole DRM bind.
	 */
	crtcs = mtk_find_possible_crtcs(drm_dev, wdma->dev);
	if (crtcs <= 0) {
		dev_info(dev, "no CRTC carries this writeback tap on this board; writeback off\n");
		return 0;
	}

	drm_connector_helper_add(&wdma->wb_connector.base,
				 &mtk_wdma_wb_connector_helper_funcs);

	ret = drm_writeback_connector_init(drm_dev, &wdma->wb_connector,
					   &mtk_wdma_wb_connector_funcs,
					   &mtk_wdma_wb_encoder_helper_funcs,
					   mtk_wdma_wb_output_formats,
					   ARRAY_SIZE(mtk_wdma_wb_output_formats),
					   crtcs);
	if (ret)
		return ret;

	/* Prepared once so the vblank IRQ can clk_enable() per job */
	ret = clk_prepare(wdma->clk);
	if (ret)
		return ret;

	/*
	 * Disable and clear pending interrupts -- only when a hardware IRQ is
	 * wired. On mt8195 there is no IRQ (completion is polled from the CRTC
	 * vblank) and the WDMA block may be clock-gated at bind time, so
	 * touching its MMIO here would be unsafe; skip it.
	 */
	if (wdma->irq >= 0) {
		writel(0x0, wdma->regs + DISP_REG_WDMA_INT_ENABLE);
		writel(0x0, wdma->regs + DISP_REG_WDMA_INT_STATUS);
		enable_irq(wdma->irq);
	}
	wdma->wb_bound = true;
	return 0;
}

static void mtk_disp_wdma_unbind(struct device *dev, struct device *master,
				 void *data)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	if (!wdma->wb_bound)
		return;
	if (wdma->irq >= 0)
		disable_irq(wdma->irq);
	clk_unprepare(wdma->clk);
	wdma->wb_bound = false;
}

static const struct component_ops mtk_disp_wdma_component_ops = {
	.bind	= mtk_disp_wdma_bind,
	.unbind = mtk_disp_wdma_unbind,
};

static int mtk_disp_wdma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_wdma *priv;
	struct resource *res;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	spin_lock_init(&priv->wb_lock);

	/*
	 * The hardware frame-done GIC-SPI line is not documented for every SoC
	 * (mt8195 has no sourced IRQ). Treat it as optional: when absent, the
	 * writeback completion is signalled off the WDMA*_FRAME_DONE GCE event
	 * through CMDQ instead of this IRQ.
	 */
	priv->irq = platform_get_irq_optional(pdev, 0);
	if (priv->irq == -EPROBE_DEFER)
		return priv->irq;

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get wdma clk\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	priv->regs = devm_ioremap_resource(dev, res);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to ioremap wdma\n");
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret)
		dev_dbg(dev, "get mediatek,gce-client-reg fail!\n");
#endif

	if (priv->irq >= 0) {
		ret = devm_request_irq(dev, priv->irq, mtk_disp_wdma_irq_handler,
				       IRQF_NO_AUTOEN, dev_name(dev), priv);
		if (ret < 0)
			return dev_err_probe(dev, ret, "Failed to request irq\n");
	}

	priv->data = of_device_get_match_data(dev);

	platform_set_drvdata(pdev, priv);

	pm_runtime_enable(dev);

	ret = component_add(dev, &mtk_disp_wdma_component_ops);
	if (ret) {
		pm_runtime_disable(dev);
		return dev_err_probe(dev, ret, "Failed to add component\n");
	}

	return 0;
}

static void mtk_disp_wdma_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_disp_wdma_component_ops);

	pm_runtime_disable(&pdev->dev);
}

static const struct mtk_disp_wdma_data mt6893_wdma_driver_data = {
	.reg_wdma_dst_addr0_msb = DISP_REG_WDMA_DST_ADDR_MSB_MT6893,
	.formats = mt6893_formats,
	.num_formats = ARRAY_SIZE(mt6893_formats),
	.has_shadow = true,
};

static const struct mtk_disp_wdma_data mt8173_wdma_driver_data = {
	.formats = mt6893_formats,
	.num_formats = ARRAY_SIZE(mt6893_formats),
	.has_shadow = true,
};

/*
 * mt8183 DISP_WDMA0 (0x1400d000): same register map as the MDP WDMA beside it
 * (INTEN 0x0 .. DST_W_IN_BYTE 0x28, DST_ADDR 0xf00), with no SHADOW_CTRL and
 * a 32-bit address behind the M4U.
 */
static const struct mtk_disp_wdma_data mt8183_wdma_driver_data = {
	.formats = mt6893_formats,
	.num_formats = ARRAY_SIZE(mt6893_formats),
};

/*
 * mt8195 vdosys0 DISP_WDMA0 is a >32-bit (34-bit) DMA master, so it needs the
 * DST_ADDR MSB register just like mt6893.  DISP_WDMA0 is the only WDMA with an
 * M4U (IOMMU) port on this SoC (DISP_WDMA1 has none).
 */
static const struct mtk_disp_wdma_data mt8195_wdma_driver_data = {
	.reg_wdma_dst_addr0_msb = DISP_REG_WDMA_DST_ADDR_MSB_MT6893,
	.formats = mt6893_formats,
	.num_formats = ARRAY_SIZE(mt6893_formats),
	.has_shadow = true,
};

static const struct of_device_id mtk_disp_wdma_driver_dt_match[] = {
	{ .compatible = "mediatek,mt6893-disp-wdma", .data = &mt6893_wdma_driver_data },
	{ .compatible = "mediatek,mt8173-disp-wdma", .data = &mt8173_wdma_driver_data },
	{ .compatible = "mediatek,mt8183-disp-wdma", .data = &mt8183_wdma_driver_data },
	{ .compatible = "mediatek,mt8195-disp-wdma", .data = &mt8195_wdma_driver_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_disp_wdma_driver_dt_match);

struct platform_driver mtk_disp_wdma_driver = {
	.probe		= mtk_disp_wdma_probe,
	.remove		= mtk_disp_wdma_remove,
	.driver		= {
		.name	= "mediatek-disp-wdma",
		.of_match_table = mtk_disp_wdma_driver_dt_match,
	},
};
