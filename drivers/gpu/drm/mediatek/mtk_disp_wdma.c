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
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_writeback.h>
#include <drm/drm_modeset_lock.h>

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/iopoll.h>
#include <linux/iosys-map.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/wordpart.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_wdma_wb.h"
#include "mtk_drm_drv.h"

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

/*
 * A cross-system stream (MT8188: vdosys1's HDMI picture over the link into
 * WDMA0). Each WDMA frame starts with the previous picture's last @skew
 * pixels, so a job's frame is written @skew pixels early into a framebuffer
 * with this much headroom in front of the picture, and the picture's own
 * tail is taken from the head of the frame after it.
 */
#define MTK_WDMA_WB_HEADROOM			4096
/* Frames the link takes to settle after the route opens, dropped */
#define MTK_WDMA_WB_STREAM_SETTLE		60
/* Vblanks a queued stream job may wait before it is failed */
#define MTK_WDMA_WB_STREAM_MAX_VBLANKS		(MTK_WDMA_WB_STREAM_SETTLE + 30)
/*
 * Where in a frame the stream programs the frame after next: past the frame
 * start, where the engine takes the shadowed destination, and past the head
 * (~788 us after frame-complete at 1024x768@60) that carries the previous
 * picture's tail, long before the next frame-complete.
 */
#define MTK_WDMA_WB_STREAM_MID_US		4000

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
		/* the framebuffer's CPU view, for a stream job's tail */
		struct iosys_map	map;
	} wb_job;

	/*
	 * The cross-system stream (mtk_wdma_wb_stream_*): while the far CRTC's
	 * route is open the engine writes every frame, into the scratch
	 * buffer, or into a job's framebuffer when a settled frame is due.
	 * Run from the engine's own frame-complete IRQ; wb_lock covers it.
	 */
	bool				st_live;
	struct drm_crtc			*st_crtc;
	void				*st_buf;
	dma_addr_t			st_dma;
	size_t				st_size;
	u32				st_head;	/* skew, in bytes */
	u32				st_frames;
	unsigned int			st_vblanks;
	/* what the running frame is, what the next one was programmed as */
	bool				st_cur_job;
	bool				st_next_job;
	/* the frame just completed was the job's: its tail is in scratch */
	bool				st_tail_due;
	/* the mid-frame timer is owed for the running frame */
	bool				st_mid_due;
	/* why the due tail is lost, 0 when it is in place */
	int				st_tail_status;
	struct hrtimer			st_mid;

	/*
	 * A client's jobs (mtk_wdma_wb_client_queue()), any number queued:
	 * the next frame's, the running frame's and the one whose frame just
	 * completed, its tail at the head of the running frame. Consecutive
	 * frames go to consecutive jobs. wb_lock covers them.
	 */
	struct list_head		cl_queue;
	struct mtk_wdma_wb_client_job	*cl_next;
	struct mtk_wdma_wb_client_job	*cl_cur;
	struct mtk_wdma_wb_client_job	*cl_tail;
	unsigned int			cl_jobs;	/* not yet done */
	unsigned int			cl_vblanks;	/* since one was */
};

static inline struct mtk_disp_wdma *connector_to_wdma(struct drm_connector *connector)
{
	return container_of(connector, struct mtk_disp_wdma, wb_connector.base);
}

static void mtk_wdma_wb_stream_frame(struct mtk_disp_wdma *wdma);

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

	if (wdma->st_live && (sta & WDMA_FRAME_COMPLETE_INT)) {
		mtk_wdma_wb_stream_frame(wdma);
		return IRQ_HANDLED;
	}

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
	if (!wdma->wb_queued || wdma->wb_running || wdma->wb_crtc != crtc ||
	    wdma->st_live) {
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

/* End a client's job (no lock held); @job is the client's again after this */
static void mtk_wdma_wb_client_done(struct drm_crtc *crtc,
				    struct mtk_wdma_wb_client_job *job,
				    int status)
{
	job->done(job->ctx, status);
	drm_crtc_vblank_put(crtc);
}

/* Take every client job off the stream, oldest first (wb_lock held) */
static void mtk_wdma_wb_client_take_all(struct mtk_disp_wdma *wdma,
					struct list_head *jobs)
{
	lockdep_assert_held(&wdma->wb_lock);
	if (wdma->cl_tail)
		list_add_tail(&wdma->cl_tail->link, jobs);
	if (wdma->cl_cur)
		list_add_tail(&wdma->cl_cur->link, jobs);
	if (wdma->cl_next)
		list_add_tail(&wdma->cl_next->link, jobs);
	list_splice_tail_init(&wdma->cl_queue, jobs);
	wdma->cl_tail = NULL;
	wdma->cl_cur = NULL;
	wdma->cl_next = NULL;
	wdma->cl_jobs = 0;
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

/* Clean what the CPU wrote at @addr to DRAM, a page at a time (any context) */
static void mtk_wdma_wb_sync_out(struct device *dev, dma_addr_t addr, size_t len)
{
	size_t n;

	while (len) {
		n = min_t(size_t, len, PAGE_SIZE - (addr & (PAGE_SIZE - 1)));
		dma_sync_single_for_device(dev, addr, n, DMA_BIDIRECTIONAL);
		addr += n;
		len -= n;
	}
}

/*
 * Before the CPU writes a picture's tail at @addr: drop the cache line the
 * tail shares with pixels the engine has just written. The CPU may hold that
 * line from before the capture, and the tail's clean would put it back over
 * them.
 */
static void mtk_wdma_wb_sync_in(struct device *dev, dma_addr_t addr)
{
	dma_addr_t line = ALIGN_DOWN(addr, dma_get_cache_alignment());

	if (line != addr)
		dma_sync_single_for_cpu(dev, line, dma_get_cache_alignment(),
					DMA_BIDIRECTIONAL);
}

static dma_addr_t mtk_wdma_wb_stream_scratch(struct mtk_disp_wdma *wdma)
{
	return wdma->st_dma + MTK_WDMA_WB_HEADROOM - wdma->st_head;
}

/*
 * Put the tail of the client job whose frame just completed in place. It is
 * at the head of the running frame: in front of the next client job's
 * picture, or in scratch.
 */
static void mtk_wdma_wb_client_tail(struct mtk_disp_wdma *wdma,
				    struct mtk_wdma_wb_client_job *job)
{
	u32 tail = job->width * 4 * job->height - wdma->st_head;
	void *head = wdma->st_buf + MTK_WDMA_WB_HEADROOM - wdma->st_head;

	if (wdma->cl_cur) {
		dma_addr_t addr = wdma->cl_cur->addr - wdma->st_head;
		dma_addr_t line = ALIGN_DOWN(addr, dma_get_cache_alignment());

		dma_sync_single_for_cpu(wdma->dev, line,
					wdma->cl_cur->addr - line,
					DMA_BIDIRECTIONAL);
		head = wdma->cl_cur->vhead;
	}
	mtk_wdma_wb_sync_in(wdma->dev, job->addr + tail);
	memcpy(job->vaddr + tail, head, wdma->st_head);
	mtk_wdma_wb_sync_out(wdma->dev, job->addr + tail, wdma->st_head);
}

/*
 * Mid-frame of frame k+1 (hrtimer). The engine has taken frame k+1's
 * destination; whatever is written now (shadowed) is frame k+2's. When frame
 * k was a job's, its last @skew pixels started frame k+1 and are in place by
 * now: copy them over the picture's tail and complete it.
 */
static enum hrtimer_restart mtk_wdma_wb_stream_mid(struct hrtimer *t)
{
	struct mtk_disp_wdma *wdma = container_of(t, struct mtk_disp_wdma,
						  st_mid);
	struct mtk_wdma_wb_client_job *done = NULL;
	bool signal = false, drm_waits, settled;
	struct drm_crtc *crtc;
	unsigned long flags;
	dma_addr_t dst;
	int status;

	spin_lock_irqsave(&wdma->wb_lock, flags);
	crtc = wdma->st_crtc;
	status = wdma->st_tail_status;
	/* started again while this waited: a frame ended, that run is its own */
	if (!wdma->st_live || hrtimer_is_queued(t))
		goto out;
	wdma->st_mid_due = false;
	wdma->st_tail_status = 0;

	if (wdma->cl_tail) {
		done = wdma->cl_tail;
		wdma->cl_tail = NULL;
		wdma->cl_jobs--;
		wdma->cl_vblanks = 0;
		if (!status)
			mtk_wdma_wb_client_tail(wdma, done);
	}

	if (wdma->st_tail_due) {
		u32 tail = wdma->wb_job.pitch * wdma->wb_job.height - wdma->st_head;

		iosys_map_memcpy_to(&wdma->wb_job.map, tail,
				    wdma->st_buf + MTK_WDMA_WB_HEADROOM - wdma->st_head,
				    wdma->st_head);
		wdma->st_tail_due = false;
		wdma->wb_running = false;
		signal = true;
	}

	/*
	 * A DRM job takes the frame after a scratch frame, settled, so that
	 * the frame after it (scratch again) carries its tail. While one waits
	 * no client job starts, so it gets that scratch frame.
	 */
	settled = wdma->st_frames >= MTK_WDMA_WB_STREAM_SETTLE;
	drm_waits = wdma->wb_queued && wdma->wb_crtc == wdma->st_crtc;
	if (settled && drm_waits && !wdma->st_cur_job && !wdma->wb_running &&
	    !wdma->cl_cur) {
		dst = wdma->wb_job.addr - wdma->st_head;
		writel(wdma_fmt_convert(wdma->wb_job.format),
		       wdma->regs + DISP_REG_WDMA_CFG);
		wdma->wb_queued = false;
		wdma->wb_sta = 0;
		wdma->wb_running = true;
		wdma->st_next_job = true;
	} else if (settled && !drm_waits && !wdma->wb_running &&
		   !list_empty(&wdma->cl_queue)) {
		wdma->cl_next = list_first_entry(&wdma->cl_queue,
						 struct mtk_wdma_wb_client_job,
						 link);
		list_del(&wdma->cl_next->link);
		dst = wdma->cl_next->addr - wdma->st_head;
		writel(wdma_fmt_convert(DRM_FORMAT_XRGB8888),
		       wdma->regs + DISP_REG_WDMA_CFG);
		wdma->st_next_job = false;
	} else {
		dst = mtk_wdma_wb_stream_scratch(wdma);
		writel(wdma_fmt_convert(DRM_FORMAT_XRGB8888),
		       wdma->regs + DISP_REG_WDMA_CFG);
		wdma->st_next_job = false;
	}
	mtk_wdma_ddp_write_dst_addr(NULL, dst, 0, wdma);
out:
	spin_unlock_irqrestore(&wdma->wb_lock, flags);

	if (signal)
		mtk_wdma_wb_signal(wdma, status);
	if (done)
		mtk_wdma_wb_client_done(crtc, done, status);
	if (signal || done)
		mtk_crtc_wb_idle(crtc);
	return HRTIMER_NORESTART;
}

/*
 * Frame-complete of frame k (IRQ). Frame k+1 is under way with what the
 * mid-frame timer programmed during frame k; program the one after it
 * mid-way through frame k+1, clear of the frame start whatever this
 * interrupt's latency. A timer that never ran in frame k left the engine its
 * destination: frame k+1 lands where frame k did, and a tail that was due is
 * lost.
 */
static void mtk_wdma_wb_stream_frame(struct mtk_disp_wdma *wdma)
{
	spin_lock(&wdma->wb_lock);
	if (wdma->st_live) {
		wdma->st_frames++;
		if (wdma->st_mid_due) {
			if (wdma->cl_tail || wdma->st_tail_due)
				wdma->st_tail_status = -EIO;
		} else {
			wdma->st_tail_due = wdma->st_cur_job;
			wdma->st_cur_job = wdma->st_next_job;
			wdma->st_next_job = false;
			wdma->cl_tail = wdma->cl_cur;
			wdma->cl_cur = wdma->cl_next;
			wdma->cl_next = NULL;
		}
		wdma->st_mid_due = true;
		hrtimer_start(&wdma->st_mid, us_to_ktime(MTK_WDMA_WB_STREAM_MID_US),
			      HRTIMER_MODE_REL);
	}
	spin_unlock(&wdma->wb_lock);
}

/*
 * Start writing every frame at @width x @height into a scratch buffer,
 * @skew pixels early (process context; before the link reaches the engine).
 */
int mtk_wdma_wb_stream_start(struct device *dev, struct drm_crtc *crtc,
			     unsigned int width, unsigned int height,
			     unsigned int skew)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	unsigned long flags;
	u32 size;
	int ret;

	if (wdma->irq < 0 || skew * 4 > MTK_WDMA_WB_HEADROOM)
		return -EINVAL;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;
	ret = clk_enable(wdma->clk);
	if (ret)
		goto err_pm;

	wdma->st_size = MTK_WDMA_WB_HEADROOM + width * height * 4;
	wdma->st_buf = dma_alloc_coherent(dev, wdma->st_size, &wdma->st_dma,
					  GFP_KERNEL);
	if (!wdma->st_buf) {
		ret = -ENOMEM;
		goto err_clk;
	}

	size = FIELD_PREP(WDMA_HEIGHT_PX, height) | FIELD_PREP(WDMA_WIDTH_PX, width);
	spin_lock_irqsave(&wdma->wb_lock, flags);
	writel(0, wdma->regs + DISP_REG_WDMA_EN);
	if (wdma->data->has_shadow)
		writel(WDMA_FORCE_COMMIT | WDMA_BYPASS_SHADOW,
		       wdma->regs + DISP_REG_WDMA_SHADOW_CTRL);
	writel(0, wdma->regs + DISP_REG_WDMA_INT_STATUS);
	writel(size, wdma->regs + DISP_REG_WDMA_SRC_SIZE);
	writel(0, wdma->regs + DISP_REG_WDMA_CLIP_COORD);
	writel(size, wdma->regs + DISP_REG_WDMA_CLIP_SIZE);
	writel(wdma_fmt_convert(DRM_FORMAT_XRGB8888),
	       wdma->regs + DISP_REG_WDMA_CFG);
	writel(width * 4, wdma->regs + DISP_REG_WDMA_DST_W_IN_BYTE);
	wdma->st_head = skew * 4;
	mtk_wdma_ddp_write_dst_addr(NULL, mtk_wdma_wb_stream_scratch(wdma), 0, wdma);
	/* From here on a write takes effect at the next frame start */
	if (wdma->data->has_shadow)
		writel(0, wdma->regs + DISP_REG_WDMA_SHADOW_CTRL);
	wdma->st_crtc = crtc;
	wdma->st_frames = 0;
	wdma->st_vblanks = 0;
	wdma->st_cur_job = false;
	wdma->st_next_job = false;
	wdma->st_tail_due = false;
	wdma->st_mid_due = false;
	wdma->st_tail_status = 0;
	wdma->cl_vblanks = 0;
	wdma->st_live = true;
	writel(WDMA_FRAME_COMPLETE_INT, wdma->regs + DISP_REG_WDMA_INT_ENABLE);
	writel(WDMA_ENGINE_EN, wdma->regs + DISP_REG_WDMA_EN);
	spin_unlock_irqrestore(&wdma->wb_lock, flags);
	return 0;

err_clk:
	clk_disable(wdma->clk);
err_pm:
	pm_runtime_put(dev);
	return ret;
}

/* Stop the stream (process context, the link already closed) */
void mtk_wdma_wb_stream_stop(struct device *dev)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	struct mtk_wdma_wb_client_job *client, *tmp;
	struct drm_crtc *crtc;
	unsigned long flags;
	bool job, queued;
	LIST_HEAD(clients);

	spin_lock_irqsave(&wdma->wb_lock, flags);
	if (!wdma->st_live) {
		spin_unlock_irqrestore(&wdma->wb_lock, flags);
		return;
	}
	wdma->st_live = false;
	writel(0, wdma->regs + DISP_REG_WDMA_EN);
	writel(0, wdma->regs + DISP_REG_WDMA_INT_ENABLE);
	writel(0, wdma->regs + DISP_REG_WDMA_INT_STATUS);
	if (wdma->data->has_shadow)
		writel(WDMA_FORCE_COMMIT | WDMA_BYPASS_SHADOW,
		       wdma->regs + DISP_REG_WDMA_SHADOW_CTRL);
	job = wdma->wb_running && wdma->wb_crtc == wdma->st_crtc;
	queued = wdma->wb_queued && wdma->wb_crtc == wdma->st_crtc;
	wdma->st_cur_job = wdma->st_next_job = wdma->st_tail_due = false;
	wdma->wb_running = false;
	if (queued)
		wdma->wb_queued = false;
	crtc = wdma->st_crtc;
	mtk_wdma_wb_client_take_all(wdma, &clients);
	spin_unlock_irqrestore(&wdma->wb_lock, flags);

	hrtimer_cancel(&wdma->st_mid);
	synchronize_irq(wdma->irq);
	if (job || queued)
		mtk_wdma_wb_signal(wdma, -ECANCELED);
	list_for_each_entry_safe(client, tmp, &clients, link) {
		list_del(&client->link);
		mtk_wdma_wb_client_done(crtc, client, -ECANCELED);
	}

	dma_free_coherent(dev, wdma->st_size, wdma->st_buf, wdma->st_dma);
	wdma->st_buf = NULL;
	clk_disable(wdma->clk);
	pm_runtime_put(dev);
}

/* The far CRTC's vblank: fail a stream job the link never delivers */
void mtk_wdma_wb_stream_tick(struct device *dev, struct drm_crtc *crtc)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	unsigned long flags;
	bool fail = false, stuck;

	spin_lock_irqsave(&wdma->wb_lock, flags);
	if (wdma->wb_crtc == crtc && (wdma->wb_queued || wdma->wb_running)) {
		if (++wdma->st_vblanks > MTK_WDMA_WB_STREAM_MAX_VBLANKS) {
			/* the link stopped delivering: nothing writes the job now */
			fail = true;
			wdma->wb_queued = false;
			wdma->wb_running = false;
			wdma->st_tail_due = false;
			if (wdma->st_live && wdma->st_next_job) {
				wdma->st_next_job = false;
				mtk_wdma_ddp_write_dst_addr(NULL,
					mtk_wdma_wb_stream_scratch(wdma), 0, wdma);
			}
		}
	} else {
		wdma->st_vblanks = 0;
	}
	stuck = wdma->st_live && wdma->st_crtc == crtc && wdma->cl_jobs &&
		++wdma->cl_vblanks > MTK_WDMA_WB_STREAM_MAX_VBLANKS;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);

	/*
	 * The engine may still hold a client's buffer: its jobs fail once the
	 * tap is closed and the engine stopped.
	 */
	if (stuck) {
		dev_warn_ratelimited(dev, "writeback stream stopped (%u frames), closing the tap\n",
				     wdma->st_frames);
		mtk_crtc_wb_close_soon(crtc);
	}

	if (fail) {
		dev_warn_ratelimited(dev, "writeback stream job timed out (%u frames)\n",
				     wdma->st_frames);
		mtk_wdma_wb_signal(wdma, -ETIMEDOUT);
		mtk_crtc_wb_idle(crtc);
	}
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

/*
 * ---- the tap for a client outside DRM (mtk_wdma_wb_v4l2.c) ----
 * The WDMA whose writeback rides a cross-system CRTC: its jobs need no DRM
 * master and no commit, only the CRTC lit.
 */
static struct mtk_disp_wdma *mtk_wdma_wb_client_wdma;

static struct drm_crtc *mtk_wdma_wb_client_crtc(struct mtk_disp_wdma *wdma)
{
	struct drm_crtc *crtc;

	drm_for_each_crtc(crtc, wdma->wb_connector.base.dev)
		if (mtk_crtc_wb_skew(crtc))
			return crtc;
	return NULL;
}

/* The tap and the CRTC it rides, or NULL when no CRTC carries a stream tap */
struct device *mtk_wdma_wb_client_get(struct drm_crtc **crtc)
{
	struct mtk_disp_wdma *wdma = READ_ONCE(mtk_wdma_wb_client_wdma);

	if (!wdma)
		return NULL;
	*crtc = mtk_wdma_wb_client_crtc(wdma);
	return *crtc ? wdma->dev : NULL;
}
EXPORT_SYMBOL_GPL(mtk_wdma_wb_client_get);

/* The DRM device's own device, for the client's V4L2 device */
struct device *mtk_wdma_wb_client_drm_dev(struct drm_crtc *crtc)
{
	return crtc->dev->dev;
}
EXPORT_SYMBOL_GPL(mtk_wdma_wb_client_drm_dev);

/* The CRTC's mode size; -ENOLINK while it is off (process context) */
int mtk_wdma_wb_client_mode(struct drm_crtc *crtc, u32 *width, u32 *height)
{
	int ret = 0;

	drm_modeset_lock(&crtc->mutex, NULL);
	if (!crtc->state->active) {
		ret = -ENOLINK;
	} else {
		*width = crtc->state->mode.hdisplay;
		*height = crtc->state->mode.vdisplay;
	}
	drm_modeset_unlock(&crtc->mutex);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_wdma_wb_client_mode);

/* Bytes the engine writes in front of a client's picture (its skew) */
unsigned int mtk_wdma_wb_client_head(struct drm_crtc *crtc)
{
	return mtk_crtc_wb_skew(crtc) * 4;
}
EXPORT_SYMBOL_GPL(mtk_wdma_wb_client_head);

/*
 * Queue one XRGB8888 capture into @job (process context), of the frame after
 * the last queued job's, or of the CRTC's next settled one. Jobs queued ahead
 * take consecutive frames. -ENOLINK: the CRTC is off; -ESTALE: its mode is
 * not @job's size; -EBUSY: a DRM job is queued or running. On 0, @job->done
 * runs once, from any context.
 */
int mtk_wdma_wb_client_queue(struct device *dev, struct drm_crtc *crtc,
			     struct mtk_wdma_wb_client_job *job)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	unsigned long flags;
	u32 w, h;
	int ret;

	if (!mtk_crtc_wb_skew(crtc) || mtk_wdma_wb_client_head(crtc) > PAGE_SIZE)
		return -EOPNOTSUPP;
	ret = mtk_wdma_wb_client_mode(crtc, &w, &h);
	if (ret)
		return ret;
	if (w != job->width || h != job->height)
		return -ESTALE;
	ret = mtk_crtc_wb_open(crtc, w, h);
	if (ret)
		return ret;
	/* the vblank is the stream's watchdog */
	if (drm_crtc_vblank_get(crtc)) {
		ret = -ENOLINK;
		goto idle;
	}

	spin_lock_irqsave(&wdma->wb_lock, flags);
	if (!wdma->st_live || wdma->st_crtc != crtc) {
		ret = -ENOLINK;		/* a modeset closed it again */
	} else if (wdma->wb_queued || wdma->wb_running) {
		ret = -EBUSY;
	} else {
		if (!wdma->cl_jobs++)
			wdma->cl_vblanks = 0;
		list_add_tail(&job->link, &wdma->cl_queue);
	}
	spin_unlock_irqrestore(&wdma->wb_lock, flags);
	if (!ret)
		return 0;

	drm_crtc_vblank_put(crtc);
idle:
	mtk_crtc_wb_idle(crtc);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_wdma_wb_client_queue);

/*
 * End a client's queued and running jobs (process context): closing the tap
 * fails them with -ECANCELED, each done run before this returns.
 */
void mtk_wdma_wb_client_cancel(struct device *dev, struct drm_crtc *crtc)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);
	unsigned long flags;
	bool mine;

	spin_lock_irqsave(&wdma->wb_lock, flags);
	mine = !!wdma->cl_jobs;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);
	if (mine)
		mtk_crtc_wb_close(crtc);
}
EXPORT_SYMBOL_GPL(mtk_wdma_wb_client_cancel);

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
	unsigned int skew;
	int i;

	if (!conn_state->writeback_job || !conn_state->writeback_job->fb)
		return 0;

	/* The engine runs one job at a time (see mtk_wdma_wb_arm) */
	if (READ_ONCE(wdma->wb_queued) || READ_ONCE(wdma->wb_running) ||
	    READ_ONCE(wdma->cl_jobs))
		return -EBUSY;

	fb = conn_state->writeback_job->fb;
	if (fb->width != mode->hdisplay || fb->height != mode->vdisplay)
		return -EINVAL;
	if (fb->pitches[0] > 0xffff)
		return -EINVAL;

	/*
	 * A skewed (cross-system) tap writes each frame skew pixels early, so
	 * the framebuffer needs headroom in front of the picture and rows that
	 * run on with no gap: 4-byte pixels, pitch = width * 4.
	 */
	skew = mtk_crtc_wb_skew(crtc_state->crtc);
	if (skew && (fb->format->cpp[0] != 4 ||
		     fb->pitches[0] != fb->width * 4 ||
		     fb->offsets[0] < MTK_WDMA_WB_HEADROOM ||
		     skew > fb->width))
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
						struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct mtk_disp_wdma *wdma = connector_to_wdma(connector);
	struct drm_crtc *crtc = conn_state->crtc;
	struct drm_writeback_job *job = conn_state->writeback_job;
	struct drm_framebuffer *fb;
	struct drm_gem_dma_object *dma_obj;
	unsigned long flags;
	int ret;

	if (WARN_ON(!job || !crtc))
		return;

	/* Queueing moves the job off the state: read it through job only */
	fb = job->fb;
	dma_obj = to_drm_gem_dma_obj(fb->obj[0]);

	/* A cross-system tap opens (or keeps) its route before the job queues */
	ret = mtk_crtc_wb_open(crtc, fb->width, fb->height);

	drm_writeback_queue_job(&wdma->wb_connector, conn_state);
	if (ret) {
		drm_writeback_signal_completion(&wdma->wb_connector, ret);
		return;
	}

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
	wdma->wb_job.addr = dma_obj->dma_addr + fb->offsets[0];
	wdma->wb_job.pitch = fb->pitches[0];
	wdma->wb_job.format = fb->format->format;
	wdma->wb_job.width = fb->width;
	wdma->wb_job.height = fb->height;
	if (job->priv)
		wdma->wb_job.map = ((struct iosys_map *)job->priv)[DRM_FORMAT_MAX_PLANES];
	else
		iosys_map_clear(&wdma->wb_job.map);
	wdma->st_vblanks = 0;
	wdma->wb_crtc = crtc;
	wdma->wb_queued = true;
	spin_unlock_irqrestore(&wdma->wb_lock, flags);
}

/* A skewed tap's job puts the picture's tail in place with the CPU */
static int mtk_wdma_wb_prepare_job(struct drm_writeback_connector *connector,
				   struct drm_writeback_job *job)
{
	struct iosys_map *map;
	int ret;

	if (!job->fb)
		return 0;
	/* the mappings, then each plane's data (offsets applied) */
	map = kcalloc(2 * DRM_FORMAT_MAX_PLANES, sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;
	ret = drm_gem_fb_vmap(job->fb, map, map + DRM_FORMAT_MAX_PLANES);
	if (ret) {
		kfree(map);
		return ret;
	}
	job->priv = map;
	return 0;
}

static void mtk_wdma_wb_cleanup_job(struct drm_writeback_connector *connector,
				    struct drm_writeback_job *job)
{
	if (!job->priv)
		return;
	drm_gem_fb_vunmap(job->fb, job->priv);
	kfree(job->priv);
	job->priv = NULL;
}

static const struct drm_connector_helper_funcs mtk_wdma_wb_connector_helper_funcs = {
	.get_modes = mtk_wdma_wb_connector_get_modes,
	.mode_valid = mtk_wdma_wb_connector_mode_valid,
	.atomic_commit = mtk_wdma_wb_connector_atomic_commit,
	.prepare_writeback_job = mtk_wdma_wb_prepare_job,
	.cleanup_writeback_job = mtk_wdma_wb_cleanup_job,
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
	if (wdma->irq >= 0 && !mtk_wdma_wb_client_wdma)
		WRITE_ONCE(mtk_wdma_wb_client_wdma, wdma);
	return 0;
}

static void mtk_disp_wdma_unbind(struct device *dev, struct device *master,
				 void *data)
{
	struct mtk_disp_wdma *wdma = dev_get_drvdata(dev);

	if (!wdma->wb_bound)
		return;
	if (mtk_wdma_wb_client_wdma == wdma)
		WRITE_ONCE(mtk_wdma_wb_client_wdma, NULL);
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
	INIT_LIST_HEAD(&priv->cl_queue);
	hrtimer_setup(&priv->st_mid, mtk_wdma_wb_stream_mid, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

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
