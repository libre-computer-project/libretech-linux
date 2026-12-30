/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2025 Libre Computer
 */

#ifndef __MESON_WRITEBACK_H
#define __MESON_WRITEBACK_H

struct meson_drm;

int meson_writeback_create(struct meson_drm *priv);

/*
 * From meson_drv_unbind(), while the DRM device is still whole: tells the
 * external capture user it is going (meson_writeback_ext_set_gone()), fails
 * its queued jobs and lets the work finish them (meson_writeback_stop() stops
 * the work and timer once the vsync interrupt is gone).
 */
void meson_writeback_destroy(struct meson_drm *priv);
/* From meson_drv_unbind(), after free_irq(): stops the job timer and work */
void meson_writeback_stop(struct meson_drm *priv);

/*
 * #23 fix: called from meson_crtc_irq() (hard IRQ) right after it latches
 * priv->viu.osd1_addr into the live OSD1 canvas -- see the definition in
 * meson_writeback.c for the full deferred-capture rationale.
 */
void meson_writeback_vsync_latched(struct meson_drm *priv);

/*
 * From meson_crtc_atomic_flush(), once a commit's planes are programmed: the
 * VDIN jobs of commits so far may start their write at the next vsync.
 */
void meson_writeback_crtc_flushed(struct meson_drm *priv);

/* From the CRTC's atomic enable (@on) and disable: tells the external user */
void meson_writeback_crtc_changed(struct meson_drm *priv, bool on);

/*
 * External captures without DRM master: the V4L2 capture node
 * (meson_wb_v4l2.c) queues them on the writeback connector's VDIN job queue.
 * NULL from meson_writeback_ext_get() where the backend is not VDIN.
 * A queued job is bounded by the buffer length it is given (@size in
 * meson_writeback_ext_queue()): the caller owns the memory, the queue owns
 * the write into it.
 */
#include <linux/types.h>
struct device;
struct meson_wb_connector;

struct meson_wb_connector *meson_writeback_ext_get(void);
struct device *meson_writeback_ext_device(struct meson_wb_connector *mwb);
int meson_writeback_ext_mode(struct meson_wb_connector *mwb, u32 *width, u32 *height,
			     bool *interlaced);
int meson_writeback_ext_queue(struct meson_wb_connector *mwb, dma_addr_t y, dma_addr_t uv,
			      u32 width, u32 height, u32 stride, u64 size,
			      void (*done)(void *ctx, int status), void *ctx);
int meson_writeback_ext_cancel(struct meson_wb_connector *mwb, void (*done)(void *ctx, int status));
int meson_writeback_ext_detach(struct meson_wb_connector *mwb, void (*done)(void *ctx, int status));
void meson_writeback_ext_set_gone(struct meson_wb_connector *mwb, void (*gone)(void *ctx), void *ctx);
void meson_writeback_ext_set_changed(struct meson_wb_connector *mwb,
				     void (*changed)(void *ctx, bool on, u32 width, u32 height),
				     void *ctx);
bool meson_writeback_ext_has_crc(struct meson_wb_connector *mwb);
int meson_writeback_ext_set_skip_unchanged(struct meson_wb_connector *mwb, bool on);

#endif
