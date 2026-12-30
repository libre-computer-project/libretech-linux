// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/mailbox_controller.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/soc/mediatek/mtk-mmsys.h>
#include <linux/soc/mediatek/mtk-mutex.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#include <asm/barrier.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mtk_plane.h"

/* MTK_SIP_KERNEL_DISP_CONTROL sub-command: display master clears secure mode */
#define MTK_DISP_ATF_CMD_CONFIG_DISP_CONFIG	0

/*
 * struct mtk_crtc - MediaTek specific crtc structure.
 * @base: crtc object.
 * @enabled: records whether crtc_enable succeeded
 * @planes: array of 4 drm_plane structures, one for each overlay plane
 * @pending_planes: whether any plane has pending changes to be applied
 * @mmsys_dev: pointer to the mmsys device for configuration registers
 * @mutex: handle to one of the ten disp_mutex streams
 * @ddp_comp_nr: number of components in ddp_comp
 * @ddp_comp: array of pointers the mtk_ddp_comp structures used by this crtc
 *
 * TODO: Needs update: this header is missing a bunch of member descriptions.
 */
struct mtk_crtc {
	struct drm_crtc			base;
	bool				enabled;

	bool				pending_needs_vblank;
	struct drm_pending_vblank_event	*event;

	struct drm_plane		*planes;
	unsigned int			layer_nr;
	bool				pending_planes;
	bool				pending_async_planes;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct cmdq_client		cmdq_client;
	struct cmdq_pkt			cmdq_handle;
	u32				cmdq_event;
	u32				cmdq_vblank_cnt;
	/*
	 * Set when a config packet completed (ddp_cmdq_cb with sta >= 0),
	 * cleared when one is armed. cmdq_vblank_cnt also reaches 0 when
	 * mtk_crtc_ddp_irq gives up after three vblanks, so only this says
	 * the packet ran.
	 */
	bool				cmdq_done;
	wait_queue_head_t		cb_blocking_queue;
#endif

	struct device			*mmsys_dev;
	struct mtk_drm_private		*mmsys_priv;
	struct device			*dma_dev;
	struct mtk_mutex		*mutex;
	/*
	 * A joined path (MT8196) spans several mmsys, each with its own mutex
	 * block. sys_mmsys[0]/sys_mutex[0] are mmsys_dev/mutex; comp_sys[i]
	 * is the sys index of ddp_comp[i]. num_sys is 1 for a single mmsys,
	 * where comp_sys is NULL.
	 */
	unsigned int			num_sys;
	struct device			*sys_mmsys[MAX_CRTC];
	struct mtk_mutex		*sys_mutex[MAX_CRTC];
	u8				*comp_sys;
	unsigned int			ddp_comp_nr;
	unsigned int			num_conn_routes;
	const struct mtk_drm_route	*conn_routes;

	/*
	 * Writeback tap (WDMA) fanned out from wb_src (the last blender) for
	 * one frame per job; run from the vblank IRQ by mtk_crtc_wb_vblank().
	 */
	struct mtk_ddp_comp		*wb_comp;
	unsigned int			wb_src;
	bool				wb_running;
	bool				wb_discard;
	unsigned int			wb_vblanks;
	/*
	 * A cross-system tap (wb_cross): the WDMA, its merge and a second
	 * mutex belong to another mmsys (MT8188 vdosys0), reached over the
	 * link from wb_src. The route opens with the first job and closes
	 * MTK_CRTC_WB_X_IDLE_MS after the last one; while it is open the WDMA
	 * writes every frame (mtk_wdma_wb_stream_*), so the link always has a
	 * reader.
	 */
	bool				wb_cross;
	struct device			*wb_x_mmsys;
	struct mtk_ddp_comp		*wb_x_merge;
	struct mtk_mutex		*wb_x_mutex;
	unsigned int			wb_x_sof;
	unsigned int			wb_x_skew;
	unsigned int			wb_x_width;
	unsigned int			wb_x_height;
	bool				wb_x_open;
	struct mutex			wb_x_lock;
	struct delayed_work		wb_x_close;

	/* lock for display hardware access */
	struct mutex			hw_lock;
	bool				config_updating;
	/* lock for config_updating to cmd buffer */
	spinlock_t			config_lock;

	struct mtk_ddp_comp		*ddp_comp[];
};

struct mtk_crtc_state {
	struct drm_crtc_state		base;

	bool				pending_config;
	unsigned int			pending_width;
	unsigned int			pending_height;
	unsigned int			pending_vrefresh;
};

static inline struct mtk_crtc *to_mtk_crtc(struct drm_crtc *c)
{
	return container_of(c, struct mtk_crtc, base);
}

static inline struct mtk_crtc_state *to_mtk_crtc_state(struct drm_crtc_state *s)
{
	return container_of(s, struct mtk_crtc_state, base);
}

static unsigned int mtk_crtc_comp_sys(struct mtk_crtc *mtk_crtc, unsigned int i)
{
	return mtk_crtc->comp_sys ? mtk_crtc->comp_sys[i] : 0;
}

/* The mmsys and the mutex block that ddp_comp[i] belongs to */
static struct device *mtk_crtc_comp_mmsys(struct mtk_crtc *mtk_crtc, unsigned int i)
{
	return mtk_crtc->sys_mmsys[mtk_crtc_comp_sys(mtk_crtc, i)];
}

static struct mtk_mutex *mtk_crtc_comp_mutex(struct mtk_crtc *mtk_crtc, unsigned int i)
{
	return mtk_crtc->sys_mutex[mtk_crtc_comp_sys(mtk_crtc, i)];
}

/* An async relay of a joined path: its comp->dev is its mmsys */
static bool mtk_crtc_comp_is_relay(struct mtk_ddp_comp *comp)
{
	return mtk_ddp_comp_is_virtual(comp->id);
}

static void mtk_crtc_finish_page_flip(struct mtk_crtc *mtk_crtc)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	unsigned long flags;

	if (mtk_crtc->event) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, mtk_crtc->event);
		drm_crtc_vblank_put(crtc);
		mtk_crtc->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static void mtk_drm_finish_page_flip(struct mtk_crtc *mtk_crtc)
{
	unsigned long flags;

	drm_crtc_handle_vblank(&mtk_crtc->base);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_client.chan)
		return;
#endif

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	if (!mtk_crtc->config_updating && mtk_crtc->pending_needs_vblank) {
		mtk_crtc_finish_page_flip(mtk_crtc);
		mtk_crtc->pending_needs_vblank = false;
	}
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
}

static void mtk_crtc_destroy(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	int i;

	if (mtk_crtc->wb_cross) {
		cancel_delayed_work_sync(&mtk_crtc->wb_x_close);
		mtk_mutex_put(mtk_crtc->wb_x_mutex);
	}
	for (i = 1; i < mtk_crtc->num_sys; i++)
		mtk_mutex_put(mtk_crtc->sys_mutex[i]);
	mtk_mutex_put(mtk_crtc->mutex);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_client.chan) {
		cmdq_pkt_destroy(&mtk_crtc->cmdq_client, &mtk_crtc->cmdq_handle);
		mbox_free_channel(mtk_crtc->cmdq_client.chan);
		mtk_crtc->cmdq_client.chan = NULL;
	}
#endif

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp;

		comp = mtk_crtc->ddp_comp[i];
		/* The connector route slot is empty until the first enable */
		if (!comp)
			continue;

		mtk_ddp_comp_unregister_vblank_cb(comp);
	}

	drm_crtc_cleanup(crtc);
}

static struct drm_crtc_state *mtk_crtc_create_state(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_crtc_state_init(&state->base, crtc);

	return &state->base;
}

static struct drm_crtc_state *mtk_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state;

	state = kmalloc_obj(*state);
	if (!state)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &state->base);

	WARN_ON(state->base.crtc != crtc);
	state->base.crtc = crtc;
	state->pending_config = false;

	return &state->base;
}

static void mtk_crtc_destroy_state(struct drm_crtc *crtc,
				   struct drm_crtc_state *state)
{
	__drm_atomic_helper_crtc_destroy_state(state);
	kfree(to_mtk_crtc_state(state));
}

static enum drm_mode_status
mtk_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	enum drm_mode_status status = MODE_OK;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		status = mtk_ddp_comp_mode_valid(mtk_crtc->ddp_comp[i], mode);
		if (status != MODE_OK)
			break;
	}
	return status;
}

static bool mtk_crtc_mode_fixup(struct drm_crtc *crtc,
				const struct drm_display_mode *mode,
				struct drm_display_mode *adjusted_mode)
{
	/* Nothing to do here, but this callback is mandatory. */
	return true;
}

static void mtk_crtc_mode_set_nofb(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state = to_mtk_crtc_state(crtc->state);

	state->pending_width = crtc->mode.hdisplay;
	state->pending_height = crtc->mode.vdisplay;
	state->pending_vrefresh = drm_mode_vrefresh(&crtc->mode);
	wmb();	/* Make sure the above parameters are set before update */
	state->pending_config = true;
}

static int mtk_crtc_comp_clk_enable(struct mtk_ddp_comp *comp)
{
	if (mtk_crtc_comp_is_relay(comp))
		return mtk_mmsys_async_clk_enable(comp->dev, comp->id);

	return mtk_ddp_comp_clk_enable(comp);
}

static void mtk_crtc_comp_clk_disable(struct mtk_ddp_comp *comp)
{
	if (mtk_crtc_comp_is_relay(comp))
		mtk_mmsys_async_clk_disable(comp->dev, comp->id);
	else
		mtk_ddp_comp_clk_disable(comp);
}

static int mtk_crtc_ddp_clk_enable(struct mtk_crtc *mtk_crtc)
{
	struct drm_device *dev = mtk_crtc->base.dev;
	int ret;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_crtc_comp_clk_enable(mtk_crtc->ddp_comp[i]);
		if (ret) {
			drm_err(dev, "Failed to enable clock %d: %d\n", i, ret);
			goto err;
		}
	}

	return 0;
err:
	while (--i >= 0)
		mtk_crtc_comp_clk_disable(mtk_crtc->ddp_comp[i]);
	return ret;
}

static void mtk_crtc_ddp_clk_disable(struct mtk_crtc *mtk_crtc)
{
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		mtk_crtc_comp_clk_disable(mtk_crtc->ddp_comp[i]);
}

static
struct mtk_ddp_comp *mtk_ddp_comp_for_plane(struct drm_crtc *crtc,
					    struct drm_plane *plane,
					    unsigned int *local_layer)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp;
	int i, count = 0;
	unsigned int local_index = plane - mtk_crtc->planes;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		comp = mtk_crtc->ddp_comp[i];
		if (local_index < (count + mtk_ddp_comp_layer_nr(comp))) {
			*local_layer = local_index - count;
			return comp;
		}
		count += mtk_ddp_comp_layer_nr(comp);
	}

	WARN(1, "Failed to find component for plane %d\n", plane->index);
	return NULL;
}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
static void ddp_cmdq_cb(struct mbox_client *cl, void *mssg)
{
	struct cmdq_cb_data *data = mssg;
	struct cmdq_client *cmdq_cl = container_of(cl, struct cmdq_client, client);
	struct mtk_crtc *mtk_crtc = container_of(cmdq_cl, struct mtk_crtc, cmdq_client);
	struct mtk_crtc_state *state;
	unsigned int i;
	unsigned long flags;

	/* release GCE HW usage and start autosuspend */
	pm_runtime_mark_last_busy(cmdq_cl->chan->mbox->dev);
	pm_runtime_put_autosuspend(cmdq_cl->chan->mbox->dev);

	if (data->sta < 0) {
		dev_warn_ratelimited(mtk_crtc->base.dev->dev,
				     "crtc %d: CMDQ config packet failed (%d)\n",
				     drm_crtc_index(&mtk_crtc->base), data->sta);
		return;
	}

	state = to_mtk_crtc_state(mtk_crtc->base.state);

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	if (mtk_crtc->config_updating)
		goto ddp_cmdq_cb_out;

	state->pending_config = false;

	if (mtk_crtc->pending_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			plane_state->pending.config = false;
		}
		mtk_crtc->pending_planes = false;
	}

	if (mtk_crtc->pending_async_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			plane_state->pending.async_config = false;
		}
		mtk_crtc->pending_async_planes = false;
	}

ddp_cmdq_cb_out:

	if (mtk_crtc->pending_needs_vblank) {
		mtk_crtc_finish_page_flip(mtk_crtc);
		mtk_crtc->pending_needs_vblank = false;
	}

	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

	WRITE_ONCE(mtk_crtc->cmdq_done, true);
	mtk_crtc->cmdq_vblank_cnt = 0;
	wake_up(&mtk_crtc->cb_blocking_queue);
}

/*
 * After waiting for a layer-off packet: say so when it is not known to have
 * run. cmdq_vblank_cnt == 0 alone does not mean it ran (see cmdq_done), so the
 * caller may go on to free a buffer the OVL is still reading.
 */
static void mtk_crtc_check_cmdq_done(struct mtk_crtc *mtk_crtc, long waited,
				     const char *what, int plane)
{
	if (READ_ONCE(mtk_crtc->cmdq_done))
		return;
	dev_warn_ratelimited(mtk_crtc->base.dev->dev,
			     "crtc %d: %s (plane %d) returned without the CMDQ packet running (%s)\n",
			     drm_crtc_index(&mtk_crtc->base), what, plane,
			     waited ? "count zeroed by vblank timeout" : "500 ms wait timed out");
}
#endif

static int mtk_crtc_ddp_hw_init(struct mtk_crtc *mtk_crtc)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct drm_connector *connector;
	struct drm_encoder *encoder;
	struct drm_connector_list_iter conn_iter;
	struct drm_device *dev = mtk_crtc->base.dev;
	unsigned int width, height, vrefresh, bpc = MTK_MAX_BPC;
	unsigned int s, t = 0;
	int ret;
	int i;

	if (WARN_ON(!crtc->state))
		return -EINVAL;

	width = crtc->state->adjusted_mode.hdisplay;
	height = crtc->state->adjusted_mode.vdisplay;
	vrefresh = drm_mode_vrefresh(&crtc->state->adjusted_mode);

	drm_for_each_encoder(encoder, crtc->dev) {
		if (encoder->crtc != crtc)
			continue;

		drm_connector_list_iter_begin(crtc->dev, &conn_iter);
		drm_for_each_connector_iter(connector, &conn_iter) {
			if (connector->encoder != encoder)
				continue;
			if (connector->display_info.bpc != 0 &&
			    bpc > connector->display_info.bpc)
				bpc = connector->display_info.bpc;
		}
		drm_connector_list_iter_end(&conn_iter);
	}

	ret = pm_runtime_resume_and_get(crtc->dev->dev);
	if (ret < 0) {
		drm_err(dev, "Failed to enable power domain: %d\n", ret);
		return ret;
	}

	for (s = 0; s < mtk_crtc->num_sys; s++) {
		ret = mtk_mutex_prepare(mtk_crtc->sys_mutex[s]);
		if (ret < 0) {
			drm_err(dev, "Failed to enable mutex clock: %d\n", ret);
			goto err_mutex_unprepare;
		}
	}

	/* A joined path also clocks the config registers of every mmsys */
	for (t = 0; t < mtk_crtc->num_sys && mtk_crtc->num_sys > 1; t++) {
		ret = mtk_mmsys_top_clk_enable(mtk_crtc->sys_mmsys[t]);
		if (ret < 0) {
			drm_err(dev, "Failed to enable mmsys %u clocks: %d\n", t, ret);
			goto err_top_clk_disable;
		}
	}

	ret = mtk_crtc_ddp_clk_enable(mtk_crtc);
	if (ret < 0) {
		drm_err(dev, "Failed to enable component clocks: %d\n", ret);
		goto err_top_clk_disable;
	}

	/*
	 * The defaults are written by the first path to start in each mmsys;
	 * the settings of this path alone (keyed by its output) every time.
	 */
	for (s = 0; s < mtk_crtc->num_sys && mtk_crtc->num_sys > 1; s++) {
		mtk_mmsys_default_config(mtk_crtc->sys_mmsys[s]);
		mtk_mmsys_path_config(mtk_crtc->sys_mmsys[s],
				      mtk_crtc->ddp_comp[mtk_crtc->ddp_comp_nr - 1]->id);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++) {
		struct device *mmsys_dev = mtk_crtc_comp_mmsys(mtk_crtc, i);
		struct mtk_mutex *mutex = mtk_crtc_comp_mutex(mtk_crtc, i);

		/* the async relay pair between two mmsys is hard-wired */
		if (mtk_crtc_comp_sys(mtk_crtc, i) == mtk_crtc_comp_sys(mtk_crtc, i + 1) &&
		    !mtk_ddp_comp_connect(mtk_crtc->ddp_comp[i], mmsys_dev,
					  mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_connect(mmsys_dev,
					      mtk_crtc->ddp_comp[i]->id,
					      mtk_crtc->ddp_comp[i + 1]->id);
		if (!mtk_ddp_comp_add(mtk_crtc->ddp_comp[i], mutex))
			mtk_mutex_add_comp(mutex, mtk_crtc->ddp_comp[i]->id);
	}
	if (!mtk_ddp_comp_add(mtk_crtc->ddp_comp[i], mtk_crtc_comp_mutex(mtk_crtc, i)))
		mtk_mutex_add_comp(mtk_crtc_comp_mutex(mtk_crtc, i), mtk_crtc->ddp_comp[i]->id);

	/* every mutex block of a joined path starts on the output's SOF */
	for (s = 0; s < mtk_crtc->num_sys; s++)
		if (s != mtk_crtc_comp_sys(mtk_crtc, i))
			mtk_mutex_write_comp_sof(mtk_crtc->sys_mutex[s],
						 mtk_crtc->ddp_comp[i]->id);

	for (s = 0; s < mtk_crtc->num_sys; s++)
		mtk_mutex_enable(mtk_crtc->sys_mutex[s]);

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		if (i == 1)
			mtk_ddp_comp_bgclr_in_on(comp);

		if (mtk_crtc_comp_is_relay(comp))
			mtk_mmsys_async_config(comp->dev, comp->id, width, height, NULL);
		else
			mtk_ddp_comp_config(comp, width, height, vrefresh, bpc, NULL);
		mtk_ddp_comp_start(comp);
	}

	/* Initially configure all planes */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;
		struct mtk_ddp_comp *comp;
		unsigned int local_layer;

		plane_state = to_mtk_plane_state(plane->state);

		/* should not enable layer before crtc enabled */
		plane_state->pending.enable = false;
		comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
		if (comp)
			mtk_ddp_comp_layer_config(comp, local_layer,
						  plane_state, NULL);
	}

	return 0;

err_top_clk_disable:
	while (t--)
		mtk_mmsys_top_clk_disable(mtk_crtc->sys_mmsys[t]);
	s = mtk_crtc->num_sys;
err_mutex_unprepare:
	while (s--)
		mtk_mutex_unprepare(mtk_crtc->sys_mutex[s]);
	pm_runtime_put(crtc->dev->dev);
	return ret;
}

static void mtk_crtc_ddp_hw_fini(struct mtk_crtc *mtk_crtc)
{
	struct drm_device *drm = mtk_crtc->base.dev;
	struct drm_crtc *crtc = &mtk_crtc->base;
	unsigned long flags;
	unsigned int s;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		mtk_ddp_comp_stop(mtk_crtc->ddp_comp[i]);
		if (i == 1)
			mtk_ddp_comp_bgclr_in_off(mtk_crtc->ddp_comp[i]);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc_comp_mutex(mtk_crtc, i)))
			mtk_mutex_remove_comp(mtk_crtc_comp_mutex(mtk_crtc, i),
					      mtk_crtc->ddp_comp[i]->id);
	/* back to single mode: the mutex blocks upstream of the output */
	for (s = 0; s < mtk_crtc->num_sys; s++)
		if (s != mtk_crtc_comp_sys(mtk_crtc, mtk_crtc->ddp_comp_nr - 1))
			mtk_mutex_write_comp_sof(mtk_crtc->sys_mutex[s], DDP_COMPONENT_ID_MAX);
	for (s = 0; s < mtk_crtc->num_sys; s++)
		mtk_mutex_disable(mtk_crtc->sys_mutex[s]);
	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++) {
		struct device *mmsys_dev = mtk_crtc_comp_mmsys(mtk_crtc, i);
		struct mtk_mutex *mutex = mtk_crtc_comp_mutex(mtk_crtc, i);

		if (mtk_crtc_comp_sys(mtk_crtc, i) == mtk_crtc_comp_sys(mtk_crtc, i + 1) &&
		    !mtk_ddp_comp_disconnect(mtk_crtc->ddp_comp[i], mmsys_dev,
					     mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_disconnect(mmsys_dev,
						 mtk_crtc->ddp_comp[i]->id,
						 mtk_crtc->ddp_comp[i + 1]->id);
		if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mutex))
			mtk_mutex_remove_comp(mutex, mtk_crtc->ddp_comp[i]->id);
	}
	if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc_comp_mutex(mtk_crtc, i)))
		mtk_mutex_remove_comp(mtk_crtc_comp_mutex(mtk_crtc, i), mtk_crtc->ddp_comp[i]->id);
	mtk_crtc_ddp_clk_disable(mtk_crtc);
	for (s = 0; s < mtk_crtc->num_sys && mtk_crtc->num_sys > 1; s++)
		mtk_mmsys_top_clk_disable(mtk_crtc->sys_mmsys[s]);
	for (s = 0; s < mtk_crtc->num_sys; s++)
		mtk_mutex_unprepare(mtk_crtc->sys_mutex[s]);

	pm_runtime_put(drm->dev);

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static void mtk_crtc_ddp_config(struct drm_crtc *crtc,
				struct cmdq_pkt *cmdq_handle)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_crtc_state *state = to_mtk_crtc_state(mtk_crtc->base.state);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	unsigned int i;
	unsigned int local_layer;

	/*
	 * TODO: instead of updating the registers here, we should prepare
	 * working registers in atomic_commit and let the hardware command
	 * queue update module registers on vblank.
	 */
	if (state->pending_config) {
		mtk_ddp_comp_config(comp, state->pending_width,
				    state->pending_height,
				    state->pending_vrefresh, 0,
				    cmdq_handle);

		if (!cmdq_handle)
			state->pending_config = false;
	}

	if (mtk_crtc->pending_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			if (!plane_state->pending.config)
				continue;

			comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);

			if (comp)
				mtk_ddp_comp_layer_config(comp, local_layer,
							  plane_state,
							  cmdq_handle);
			if (!cmdq_handle)
				plane_state->pending.config = false;
		}

		if (!cmdq_handle)
			mtk_crtc->pending_planes = false;
	}

	if (mtk_crtc->pending_async_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			if (!plane_state->pending.async_config)
				continue;

			comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);

			if (comp)
				mtk_ddp_comp_layer_config(comp, local_layer,
							  plane_state,
							  cmdq_handle);
			if (!cmdq_handle)
				plane_state->pending.async_config = false;
		}

		if (!cmdq_handle)
			mtk_crtc->pending_async_planes = false;
	}
}

static void mtk_crtc_update_config(struct mtk_crtc *mtk_crtc, bool needs_vblank)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct cmdq_pkt *cmdq_handle = &mtk_crtc->cmdq_handle;
#endif
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct mtk_drm_private *priv = crtc->dev->dev_private;
	unsigned int pending_planes = 0, pending_async_planes = 0;
	int i;
	unsigned long flags;

	mutex_lock(&mtk_crtc->hw_lock);

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->config_updating = true;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

	if (needs_vblank)
		mtk_crtc->pending_needs_vblank = true;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;

		plane_state = to_mtk_plane_state(plane->state);
		if (plane_state->pending.dirty) {
			plane_state->pending.config = true;
			plane_state->pending.dirty = false;
			pending_planes |= BIT(i);
		} else if (plane_state->pending.async_dirty) {
			plane_state->pending.async_config = true;
			plane_state->pending.async_dirty = false;
			pending_async_planes |= BIT(i);
		}
	}
	if (pending_planes)
		mtk_crtc->pending_planes = true;
	if (pending_async_planes)
		mtk_crtc->pending_async_planes = true;

	if (priv->data->shadow_register) {
		mtk_mutex_acquire(mtk_crtc->mutex);
		mtk_crtc_ddp_config(crtc, NULL);
		mtk_mutex_release(mtk_crtc->mutex);
	}
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_client.chan) {
		mbox_flush(mtk_crtc->cmdq_client.chan, 2000);
		cmdq_handle->cmd_buf_size = 0;
		cmdq_pkt_clear_event(cmdq_handle, mtk_crtc->cmdq_event);
		cmdq_pkt_wfe(cmdq_handle, mtk_crtc->cmdq_event, false);
		mtk_crtc_ddp_config(crtc, cmdq_handle);
		cmdq_pkt_eoc(cmdq_handle);
		dma_sync_single_for_device(mtk_crtc->cmdq_client.chan->mbox->dev,
					   cmdq_handle->pa_base,
					   cmdq_handle->cmd_buf_size,
					   DMA_TO_DEVICE);
		/*
		 * CMDQ command should execute in next 3 vblank.
		 * One vblank interrupt before send message (occasionally)
		 * and one vblank interrupt after cmdq done,
		 * so it's timeout after 3 vblank interrupt.
		 * If it fail to execute in next 3 vblank, timeout happen.
		 */
		WRITE_ONCE(mtk_crtc->cmdq_done, false);
		mtk_crtc->cmdq_vblank_cnt = 3;

		spin_lock_irqsave(&mtk_crtc->config_lock, flags);
		mtk_crtc->config_updating = false;
		spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

		if (pm_runtime_resume_and_get(mtk_crtc->cmdq_client.chan->mbox->dev) < 0)
			goto update_config_out;

		mbox_send_message(mtk_crtc->cmdq_client.chan, cmdq_handle);
		mbox_client_txdone(mtk_crtc->cmdq_client.chan, 0);
		goto update_config_out;
	}
#endif
	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->config_updating = false;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
update_config_out:
#endif
	mutex_unlock(&mtk_crtc->hw_lock);
}

/* Vblanks a writeback run may span before it is failed */
#define MTK_CRTC_WB_MAX_VBLANKS	3

/* A cross-system tap's route stays open this long after its last job */
#define MTK_CRTC_WB_X_IDLE_MS	3000

/*
 * Close a cross-system tap: the link first, so the far CRTC never waits on
 * the tap, then the tap's mutex, routes, merge and WDMA, then the clocks.
 */
static void mtk_crtc_wb_x_close_locked(struct mtk_crtc *mtk_crtc)
{
	struct mtk_ddp_comp *wb = mtk_crtc->wb_comp;
	struct mtk_ddp_comp *merge = mtk_crtc->wb_x_merge;

	lockdep_assert_held(&mtk_crtc->wb_x_lock);
	if (!mtk_crtc->wb_x_open)
		return;

	mtk_mmsys_ddp_disconnect(mtk_crtc->mmsys_dev, mtk_crtc->wb_src, wb->id);
	mtk_mutex_remove_cross_sys(mtk_crtc->mutex);

	mtk_mutex_disable(mtk_crtc->wb_x_mutex);
	mtk_mutex_remove_cross_sys(mtk_crtc->wb_x_mutex);
	mtk_mutex_remove_comp(mtk_crtc->wb_x_mutex, mtk_crtc->wb_x_sof);
	mtk_mutex_remove_comp(mtk_crtc->wb_x_mutex, merge->id);
	mtk_mutex_remove_comp(mtk_crtc->wb_x_mutex, wb->id);
	mtk_mmsys_ddp_disconnect(mtk_crtc->wb_x_mmsys, merge->id, wb->id);
	mtk_mmsys_ddp_disconnect(mtk_crtc->wb_x_mmsys, mtk_crtc->wb_src,
				 merge->id);
	mtk_ddp_comp_stop(merge);

	mtk_mmsys_cross_sys_clk_disable(mtk_crtc->mmsys_dev,
					mtk_crtc->wb_x_mmsys);
	mtk_ddp_comp_clk_disable(merge);
	mtk_mutex_unprepare(mtk_crtc->wb_x_mutex);
	/* last: it powers the tap's mmsys down */
	mtk_wdma_wb_stream_stop(wb->dev);
	mtk_crtc->wb_x_open = false;
}

static void mtk_crtc_wb_x_close_work(struct work_struct *work)
{
	struct mtk_crtc *mtk_crtc = container_of(to_delayed_work(work),
						 struct mtk_crtc, wb_x_close);

	mutex_lock(&mtk_crtc->wb_x_lock);
	mtk_crtc_wb_x_close_locked(mtk_crtc);
	mutex_unlock(&mtk_crtc->wb_x_lock);
}

/*
 * Open a cross-system tap for a job at @width x @height (the far CRTC's
 * mode), or keep it open. The WDMA is writing (into its scratch buffer)
 * before the link reaches it, and the link opens last: with the route
 * open and no reader, the link fills within a frame and wedges.
 */
static int mtk_crtc_wb_x_open(struct mtk_crtc *mtk_crtc, unsigned int width,
			      unsigned int height)
{
	struct mtk_ddp_comp *wb = mtk_crtc->wb_comp;
	struct mtk_ddp_comp *merge = mtk_crtc->wb_x_merge;
	struct mtk_mutex *x_mutex = mtk_crtc->wb_x_mutex;
	int ret;

	cancel_delayed_work_sync(&mtk_crtc->wb_x_close);
	mutex_lock(&mtk_crtc->wb_x_lock);
	if (mtk_crtc->wb_x_open && (mtk_crtc->wb_x_width != width ||
				    mtk_crtc->wb_x_height != height))
		mtk_crtc_wb_x_close_locked(mtk_crtc);
	if (mtk_crtc->wb_x_open) {
		mutex_unlock(&mtk_crtc->wb_x_lock);
		return 0;
	}

	/* The WDMA first: it powers the tap's mmsys, which the rest needs */
	ret = mtk_wdma_wb_stream_start(wb->dev, &mtk_crtc->base, width, height,
				       mtk_crtc->wb_x_skew);
	if (ret)
		goto out;
	ret = mtk_mutex_prepare(x_mutex);
	if (ret)
		goto err_stream;
	ret = mtk_ddp_comp_clk_enable(merge);
	if (ret)
		goto err_mutex;
	ret = mtk_mmsys_cross_sys_clk_enable(mtk_crtc->mmsys_dev,
					     mtk_crtc->wb_x_mmsys);
	if (ret)
		goto err_merge;

	/*
	 * From the same link state every time: without it the link keeps what
	 * it held at the last close, and runs at its skew or with none.
	 */
	mtk_mmsys_cross_sys_link_reset(mtk_crtc->mmsys_dev, mtk_crtc->wb_x_mmsys);
	mtk_merge_link_config(merge->dev, width, height, NULL);
	mtk_ddp_comp_start(merge);
	mtk_mmsys_cross_sys_config(mtk_crtc->mmsys_dev, mtk_crtc->wb_x_mmsys,
				   width, height, NULL);
	mtk_mmsys_ddp_connect(mtk_crtc->wb_x_mmsys, mtk_crtc->wb_src, merge->id);
	mtk_mmsys_ddp_connect(mtk_crtc->wb_x_mmsys, merge->id, wb->id);

	/* The tap's own mutex, started with the far CRTC's frames */
	mtk_mutex_add_comp(x_mutex, wb->id);
	mtk_mutex_add_comp(x_mutex, merge->id);
	mtk_mutex_add_cross_sys(x_mutex);
	mtk_mutex_add_comp(x_mutex, mtk_crtc->wb_x_sof);
	mtk_mutex_enable(x_mutex);
	/* ... and the relay on the far side, in that CRTC's mutex */
	mtk_mutex_add_cross_sys(mtk_crtc->mutex);

	mtk_mmsys_ddp_connect(mtk_crtc->mmsys_dev, mtk_crtc->wb_src, wb->id);

	mtk_crtc->wb_x_width = width;
	mtk_crtc->wb_x_height = height;
	mtk_crtc->wb_x_open = true;
	mutex_unlock(&mtk_crtc->wb_x_lock);
	return 0;

err_merge:
	mtk_ddp_comp_clk_disable(merge);
err_mutex:
	mtk_mutex_unprepare(x_mutex);
err_stream:
	mtk_wdma_wb_stream_stop(wb->dev);
out:
	mutex_unlock(&mtk_crtc->wb_x_lock);
	return ret;
}

/*
 * Ready the tap for a writeback job on @crtc (process context, before the
 * job is queued): a cross-system tap opens its route. Nothing to do for a
 * tap in the CRTC's own mmsys, which the vblank IRQ arms per job.
 */
int mtk_crtc_wb_open(struct drm_crtc *crtc, unsigned int width,
		     unsigned int height)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	if (!mtk_crtc->wb_cross)
		return 0;
	return mtk_crtc_wb_x_open(mtk_crtc, width, height);
}

/* The last job is done: close a cross-system tap if no other comes (any context) */
void mtk_crtc_wb_idle(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	if (mtk_crtc->wb_cross)
		mod_delayed_work(system_dfl_wq, &mtk_crtc->wb_x_close,
				 msecs_to_jiffies(MTK_CRTC_WB_X_IDLE_MS));
}

/* Close a cross-system tap from a work item at once (any context) */
void mtk_crtc_wb_close_soon(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	if (mtk_crtc->wb_cross)
		mod_delayed_work(system_dfl_wq, &mtk_crtc->wb_x_close, 0);
}

/* Close a cross-system tap now, failing its queued and running jobs */
void mtk_crtc_wb_close(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	if (!mtk_crtc->wb_cross)
		return;
	cancel_delayed_work_sync(&mtk_crtc->wb_x_close);
	mutex_lock(&mtk_crtc->wb_x_lock);
	mtk_crtc_wb_x_close_locked(mtk_crtc);
	mutex_unlock(&mtk_crtc->wb_x_lock);
}

/* Pixels the tap's frame leads the picture by on @crtc (0: none) */
unsigned int mtk_crtc_wb_skew(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	return mtk_crtc->wb_cross ? mtk_crtc->wb_x_skew : 0;
}

static void mtk_crtc_wb_stop(struct mtk_crtc *mtk_crtc, int status)
{
	struct mtk_ddp_comp *wb = mtk_crtc->wb_comp;

	/* Cut the fan-out before the engine stops, so OVL never stalls */
	mtk_mmsys_ddp_disconnect(mtk_crtc->mmsys_dev, mtk_crtc->wb_src, wb->id);
	mtk_mutex_remove_comp(mtk_crtc->mutex, wb->id);
	mtk_wdma_wb_finish(wb->dev, status);
	mtk_crtc->wb_running = false;
}

/*
 * Called at every vblank (OVL frame done). Arms a queued writeback job for
 * the next frame, or ends the running one. The engine is enabled and in the
 * mutex before the MOUT bit routes OVL into it, and the MOUT bit is cleared
 * first on the way out.
 *
 * The first frame after arming is discarded: by the time this IRQ sets the
 * MOUT bit, OVL is already pushing the next frame ahead of RDMA's FIFO, so
 * WDMA joins it mid-stream and that capture is shifted (measured on MT8183:
 * 8 of 10 jobs off from x=1870 on row 0). The engine keeps running and the
 * frame after that, which starts with the route live, is the one kept.
 */
static void mtk_crtc_wb_vblank(struct mtk_crtc *mtk_crtc)
{
	struct mtk_ddp_comp *wb = mtk_crtc->wb_comp;

	if (!wb)
		return;

	/* A cross-system tap runs off the WDMA's own frames; this only watches */
	if (mtk_crtc->wb_cross) {
		mtk_wdma_wb_stream_tick(wb->dev, &mtk_crtc->base);
		return;
	}

	if (!mtk_crtc->wb_running) {
		if (!mtk_wdma_wb_arm(wb->dev, &mtk_crtc->base))
			return;
		mtk_mutex_add_comp(mtk_crtc->mutex, wb->id);
		mtk_mmsys_ddp_connect(mtk_crtc->mmsys_dev, mtk_crtc->wb_src,
				      wb->id);
		mtk_crtc->wb_running = true;
		mtk_crtc->wb_discard = true;
		mtk_crtc->wb_vblanks = 0;
		return;
	}

	if (mtk_wdma_wb_frame_done(wb->dev)) {
		if (mtk_crtc->wb_discard) {
			mtk_wdma_wb_clear_done(wb->dev);
			mtk_crtc->wb_discard = false;
			mtk_crtc->wb_vblanks = 0;
			return;
		}
		mtk_crtc_wb_stop(mtk_crtc, 0);
	}
	else if (++mtk_crtc->wb_vblanks >= MTK_CRTC_WB_MAX_VBLANKS)
		mtk_crtc_wb_stop(mtk_crtc, -ETIMEDOUT);
}

static void mtk_crtc_ddp_irq(void *data)
{
	struct drm_crtc *crtc = data;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_private *priv = crtc->dev->dev_private;

	mtk_crtc_wb_vblank(mtk_crtc);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct drm_device *dev = mtk_crtc->base.dev;
	if (!priv->data->shadow_register && !mtk_crtc->cmdq_client.chan)
		mtk_crtc_ddp_config(crtc, NULL);
	else if (mtk_crtc->cmdq_vblank_cnt > 0 && --mtk_crtc->cmdq_vblank_cnt == 0)
		drm_err(dev, "mtk_crtc %d CMDQ execute command timeout!\n",
			drm_crtc_index(&mtk_crtc->base));
#else
	if (!priv->data->shadow_register)
		mtk_crtc_ddp_config(crtc, NULL);
#endif
	mtk_drm_finish_page_flip(mtk_crtc);
}

static int mtk_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];

	mtk_ddp_comp_enable_vblank(comp);

	return 0;
}

static void mtk_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];

	mtk_ddp_comp_disable_vblank(comp);
}

static void mtk_crtc_update_output(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	int crtc_index = drm_crtc_index(crtc);
	int i;
	struct device *dev;
	struct drm_crtc_state *crtc_state = state->crtcs[crtc_index].new_state;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_private *priv;
	unsigned int encoder_mask = crtc_state->encoder_mask;

	if (!mtk_crtc->num_conn_routes)
		return;

	priv = mtk_crtc->mmsys_priv;
	dev = priv->dev;

	for (i = 0; i < mtk_crtc->num_conn_routes; i++) {
		unsigned int comp_id = mtk_crtc->conn_routes[i].route_ddp;
		struct mtk_ddp_comp *comp = &priv->ddp_comp[comp_id];

		if (comp->encoder_index >= 0 &&
		    (encoder_mask & BIT(comp->encoder_index))) {
			mtk_crtc->ddp_comp[mtk_crtc->ddp_comp_nr - 1] = comp;
			dev_dbg(dev, "Add comp_id: %d at path index %d\n",
				comp->id, mtk_crtc->ddp_comp_nr - 1);
			break;
		}
	}
}

int mtk_crtc_plane_check(struct drm_crtc *crtc, struct drm_plane *plane,
			 struct mtk_plane_state *state)
{
	unsigned int local_layer;
	struct mtk_ddp_comp *comp;

	comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
	if (comp)
		return mtk_ddp_comp_layer_check(comp, local_layer, state);
	return 0;
}

static bool mtk_plane_state_afbc_needs_split(const struct drm_plane_state *s)
{
	if (!s->fb || !s->visible)
		return false;
	return mtk_plane_afbc_needs_split(s->fb->modifier,
					  (s->src.x1 >> 16) % AFBC_DATA_BLOCK_WIDTH,
					  drm_rect_width(&s->dst));
}

/*
 * An AFBC plane wider than the OVL decodes is shown on its own layer plus the
 * next one (mtk_ovl_layer_config). Called after the plane state is clipped:
 * refuse a split the hardware cannot take -- no next layer on the same OVL, the
 * next plane in use, a rotated or reflected layer, or a right part still too
 * wide -- and refuse a plane on a layer the previous plane's split borrows, so
 * the client falls back to a linear buffer for that configuration.
 */
int mtk_crtc_plane_afbc_split_check(struct drm_crtc *crtc, struct drm_plane *plane,
				    struct drm_plane_state *new_state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	unsigned int idx = plane - mtk_crtc->planes;
	struct drm_plane_state *other;
	struct mtk_ddp_comp *comp;
	unsigned int local_layer;

	comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
	if (!comp || !mtk_ddp_comp_is_afbc_supported(comp))
		return 0;

	if (mtk_plane_state_afbc_needs_split(new_state)) {
		unsigned int x = (new_state->src.x1 >> 16) % AFBC_DATA_BLOCK_WIDTH;
		unsigned int w = drm_rect_width(&new_state->dst);
		unsigned int lw = (x + w / 2) / AFBC_DATA_BLOCK_WIDTH *
				  AFBC_DATA_BLOCK_WIDTH - x;

		if (new_state->rotation != DRM_MODE_ROTATE_0 ||
		    local_layer + 1 >= mtk_ddp_comp_layer_nr(comp) ||
		    ALIGN(w - lw, AFBC_DATA_BLOCK_WIDTH) > MTK_OVL_AFBC_MAX_WIDTH)
			return -EINVAL;

		other = drm_atomic_get_plane_state(new_state->state,
						   &mtk_crtc->planes[idx + 1]);
		if (IS_ERR(other))
			return PTR_ERR(other);
		if (other->fb)
			return -EINVAL;
	}

	if (local_layer) {
		other = drm_atomic_get_plane_state(new_state->state,
						   &mtk_crtc->planes[idx - 1]);
		if (IS_ERR(other))
			return PTR_ERR(other);
		if (other->crtc == crtc && mtk_plane_state_afbc_needs_split(other))
			return -EINVAL;
	}

	return 0;
}

void mtk_crtc_plane_disable(struct drm_crtc *crtc, struct drm_plane *plane)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_plane_state *plane_state = to_mtk_plane_state(plane->state);
	long waited;
	int i;

	/* no need to wait for disabling the plane by CPU */
	if (!mtk_crtc->cmdq_client.chan)
		return;

	if (!mtk_crtc->enabled)
		return;

	/* set pending plane state to disabled */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *mtk_plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *mtk_plane_state = to_mtk_plane_state(mtk_plane->state);

		if (mtk_plane->index == plane->index) {
			memcpy(mtk_plane_state, plane_state, sizeof(*plane_state));
			break;
		}
	}
	mtk_crtc_update_config(mtk_crtc, false);

	/* wait for planes to be disabled by CMDQ */
	waited = wait_event_timeout(mtk_crtc->cb_blocking_queue,
				    mtk_crtc->cmdq_vblank_cnt == 0,
				    msecs_to_jiffies(500));
	mtk_crtc_check_cmdq_done(mtk_crtc, waited, "plane disable", plane->index);
#endif
}

void mtk_crtc_async_update(struct drm_crtc *crtc, struct drm_plane *plane,
			   struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	if (!mtk_crtc->enabled)
		return;

	mtk_crtc_update_config(mtk_crtc, false);
}

static void mtk_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	struct drm_device *dev = mtk_crtc->base.dev;
	struct mtk_drm_private *priv = crtc->dev->dev_private;
	struct arm_smccc_res res;
	int ret;

	drm_dbg_driver(dev, "%s %d\n", __func__, crtc->base.id);

	/*
	 * On some SoCs (MT8189) the display registers come out of reset in
	 * secure mode, and their DMA cannot go through the normal-world
	 * IOMMU until TF-A clears it.
	 */
	if (priv->data->default_sec_mode) {
		arm_smccc_smc(MTK_SIP_KERNEL_DISP_CONTROL, MTK_DISP_ATF_CMD_CONFIG_DISP_CONFIG,
			      0, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			DRM_DEV_ERROR(comp->dev, "Failed to clear display secure mode: %ld\n",
				      res.a0);
			return;
		}
	}

	ret = mtk_ddp_comp_power_on(comp);
	if (ret < 0) {
		DRM_DEV_ERROR(comp->dev, "Failed to enable power domain: %d\n", ret);
		return;
	}

	mtk_crtc_update_output(crtc, state);

	ret = mtk_crtc_ddp_hw_init(mtk_crtc);
	if (ret) {
		mtk_ddp_comp_power_off(comp);
		return;
	}

	drm_crtc_vblank_on(crtc);
	mtk_crtc->enabled = true;
}

static void mtk_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	struct drm_device *dev = mtk_crtc->base.dev;
	int i;

	drm_dbg_driver(dev, "%s %d\n", __func__, crtc->base.id);
	if (!mtk_crtc->enabled)
		return;

	/* Set all pending plane state to disabled */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;

		plane_state = to_mtk_plane_state(plane->state);
		plane_state->pending.enable = false;
		plane_state->pending.config = true;
	}
	mtk_crtc->pending_planes = true;

	mtk_crtc_update_config(mtk_crtc, false);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	/* Wait for planes to be disabled by cmdq */
	if (mtk_crtc->cmdq_client.chan) {
		long waited = wait_event_timeout(mtk_crtc->cb_blocking_queue,
						 mtk_crtc->cmdq_vblank_cnt == 0,
						 msecs_to_jiffies(500));

		mtk_crtc_check_cmdq_done(mtk_crtc, waited, "crtc disable", -1);
	} else
#endif
		/* Wait for planes to be disabled */
		drm_crtc_wait_one_vblank(crtc);

	drm_crtc_vblank_off(crtc);
	if (mtk_crtc->wb_cross) {
		cancel_delayed_work_sync(&mtk_crtc->wb_x_close);
		mutex_lock(&mtk_crtc->wb_x_lock);
		mtk_crtc_wb_x_close_locked(mtk_crtc);
		mutex_unlock(&mtk_crtc->wb_x_lock);
	}
	if (mtk_crtc->wb_comp) {
		if (mtk_crtc->wb_running)
			mtk_crtc_wb_stop(mtk_crtc, -ECANCELED);
		mtk_wdma_wb_cancel(mtk_crtc->wb_comp->dev, crtc);
	}
	mtk_crtc_ddp_hw_fini(mtk_crtc);
	mtk_ddp_comp_power_off(comp);

	mtk_crtc->enabled = false;
}

static int mtk_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_property_blob *gamma_lut = crtc_state->gamma_lut;

	if (gamma_lut && drm_color_lut_size(gamma_lut) != crtc->gamma_size)
		return -EINVAL;

	return 0;
}

static void mtk_crtc_atomic_begin(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state,
									  crtc);
	struct mtk_crtc_state *mtk_crtc_state = to_mtk_crtc_state(crtc_state);
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct drm_device *dev = mtk_crtc->base.dev;
	unsigned long flags;

	if (mtk_crtc->event && mtk_crtc_state->base.event)
		drm_err(dev, "new event while there is still a pending event\n");

	if (mtk_crtc_state->base.event) {
		mtk_crtc_state->base.event->pipe = drm_crtc_index(crtc);
		WARN_ON(drm_crtc_vblank_get(crtc) != 0);

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		mtk_crtc->event = mtk_crtc_state->base.event;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

		mtk_crtc_state->base.event = NULL;
	}
}

static void mtk_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	bool ctm_done = false;
	int i;

	if (crtc->state->color_mgmt_changed)
		for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
			struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

			mtk_ddp_gamma_set(comp, crtc->state);
			/*
			 * A path can run more than one colour-correction block
			 * (MT8189: CCORR0 then CCORR2). Apply the CTM once, in
			 * the first one; the others keep their reset matrix.
			 */
			if (!ctm_done && comp->funcs && comp->funcs->ctm_set) {
				mtk_ddp_ctm_set(comp, crtc->state);
				ctm_done = true;
			}
		}
	mtk_crtc_update_config(mtk_crtc, !!mtk_crtc->event);
}

static const struct drm_crtc_funcs mtk_crtc_funcs = {
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= drm_atomic_helper_page_flip,
	.destroy		= mtk_crtc_destroy,
	.atomic_create_state	= mtk_crtc_create_state,
	.atomic_duplicate_state	= mtk_crtc_duplicate_state,
	.atomic_destroy_state	= mtk_crtc_destroy_state,
	.enable_vblank		= mtk_crtc_enable_vblank,
	.disable_vblank		= mtk_crtc_disable_vblank,
};

static const struct drm_crtc_helper_funcs mtk_crtc_helper_funcs = {
	.mode_fixup	= mtk_crtc_mode_fixup,
	.mode_set_nofb	= mtk_crtc_mode_set_nofb,
	.mode_valid	= mtk_crtc_mode_valid,
	.atomic_check	= mtk_crtc_atomic_check,
	.atomic_begin	= mtk_crtc_atomic_begin,
	.atomic_flush	= mtk_crtc_atomic_flush,
	.atomic_enable	= mtk_crtc_atomic_enable,
	.atomic_disable	= mtk_crtc_atomic_disable,
};

static int mtk_crtc_init(struct drm_device *drm, struct mtk_crtc *mtk_crtc,
			 unsigned int pipe)
{
	struct drm_plane *primary = NULL;
	struct drm_plane *cursor = NULL;
	int i, ret;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		if (mtk_crtc->planes[i].type == DRM_PLANE_TYPE_PRIMARY)
			primary = &mtk_crtc->planes[i];
		else if (mtk_crtc->planes[i].type == DRM_PLANE_TYPE_CURSOR)
			cursor = &mtk_crtc->planes[i];
	}

	ret = drm_crtc_init_with_planes(drm, &mtk_crtc->base, primary, cursor,
					&mtk_crtc_funcs, NULL);
	if (ret)
		goto err_cleanup_crtc;

	drm_crtc_helper_add(&mtk_crtc->base, &mtk_crtc_helper_funcs);

	return 0;

err_cleanup_crtc:
	drm_crtc_cleanup(&mtk_crtc->base);
	return ret;
}

static int mtk_crtc_num_comp_planes(struct mtk_crtc *mtk_crtc, int comp_idx)
{
	struct mtk_ddp_comp *comp;

	if (comp_idx > 1)
		return 0;

	comp = mtk_crtc->ddp_comp[comp_idx];
	if (!comp->funcs)
		return 0;

	if (comp_idx == 1 && !comp->funcs->bgclr_in_on)
		return 0;

	return mtk_ddp_comp_layer_nr(comp);
}

static inline
enum drm_plane_type mtk_crtc_plane_type(unsigned int plane_idx,
					unsigned int num_planes)
{
	if (plane_idx == 0)
		return DRM_PLANE_TYPE_PRIMARY;
	else if (plane_idx == (num_planes - 1))
		return DRM_PLANE_TYPE_CURSOR;
	else
		return DRM_PLANE_TYPE_OVERLAY;

}

static int mtk_crtc_init_comp_planes(struct drm_device *drm_dev,
				     struct mtk_crtc *mtk_crtc,
				     int comp_idx, int pipe)
{
	int num_planes = mtk_crtc_num_comp_planes(mtk_crtc, comp_idx);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[comp_idx];
	int i, ret;

	for (i = 0; i < num_planes; i++) {
		ret = mtk_plane_init(drm_dev,
				&mtk_crtc->planes[mtk_crtc->layer_nr],
				BIT(pipe),
				mtk_crtc_plane_type(mtk_crtc->layer_nr, num_planes),
				mtk_ddp_comp_supported_rotations(comp),
				mtk_ddp_comp_get_blend_modes(comp),
				mtk_ddp_comp_get_formats(comp),
				mtk_ddp_comp_get_num_formats(comp),
				mtk_ddp_comp_is_afbc_supported(comp), i);
		if (ret)
			return ret;

		mtk_crtc->layer_nr++;
	}
	return 0;
}

struct device *mtk_crtc_dma_dev_get(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = NULL;

	if (!crtc)
		return NULL;

	mtk_crtc = to_mtk_crtc(crtc);
	if (!mtk_crtc)
		return NULL;

	return mtk_crtc->dma_dev;
}

bool mtk_crtc_has_cmdq(struct drm_crtc *crtc)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	return !!mtk_crtc->cmdq_client.chan;
#else
	return false;
#endif
}

/*
 * @path_priv: for a joined path (MT8196), the all_drm_private[] index of
 * each component's mmsys; NULL when the whole path is in @priv_data_index.
 */
static int __mtk_crtc_create(struct drm_device *drm_dev, const unsigned int *path,
			     const unsigned int *path_priv, unsigned int path_len,
			     int priv_data_index,
			     const struct mtk_drm_route *conn_routes,
			     unsigned int num_conn_routes)
{
	struct mtk_drm_private *priv = drm_dev->dev_private;
	struct mtk_drm_private *priv0 = priv;
	struct mtk_drm_private *all_priv = priv;
	struct device *dev = drm_dev->dev;
	struct mtk_crtc *mtk_crtc;
	unsigned int num_comp_planes = 0;
	unsigned int sys_priv[MAX_CRTC];
	int ret;
	int i, s;
	bool has_ctm = false;
	uint gamma_lut_size = 0;
	struct drm_crtc *tmp;
	int crtc_i = 0;

	if (!path || !path_len)
		return 0;

	if (path_priv)
		priv_data_index = path_priv[0];

#define PATH_PRIV(i) (all_priv->all_drm_private[path_priv ? path_priv[i] : priv_data_index])

	priv = PATH_PRIV(0);

	drm_for_each_crtc(tmp, drm_dev)
		crtc_i++;

	for (i = 0; i < path_len; i++) {
		enum mtk_ddp_comp_id comp_id = path[i];
		struct device_node *node;
		struct mtk_ddp_comp *comp;

		node = PATH_PRIV(i)->comp_node[comp_id];
		comp = &PATH_PRIV(i)->ddp_comp[comp_id];

		/*
		 * Not all drm components have a DTS device node, such as the
		 * ovl_adaptor bring up sub drivers and the async relays.
		 */
		if (!node && mtk_ddp_comp_has_node(comp_id)) {
			dev_info(dev,
				"Not creating crtc %d because component %d is disabled or missing\n",
				crtc_i, comp_id);
			return 0;
		}

		if (!comp->dev) {
			dev_err(dev, "Component %pOF not initialized\n", node);
			return -ENODEV;
		}
	}

	mtk_crtc = devm_kzalloc_flex(dev, *mtk_crtc, ddp_comp,
				     path_len + (conn_routes ? 1 : 0));
	if (!mtk_crtc)
		return -ENOMEM;

	mtk_crtc->ddp_comp_nr = path_len;
	mtk_crtc->mmsys_dev = priv->mmsys_dev;
	mtk_crtc->mmsys_priv = priv;

	/*
	 * The CMDQ path below waits on gce-events[n] of this mmsys's mutex
	 * node, the STREAM_DONE event of mutex n, where n is the crtc's index
	 * within its mmsys (priv->mbox_index, which that path then takes), so
	 * the crtc has to hold mutex n of that mutex. First-free allocation
	 * broke that whenever another mutex user (MDP3) probed first: the
	 * UMIDIGI F3's display ran on mutex 4 while its packets waited for
	 * mutex 0's event, which only U-Boot's leftover mutex 0 supplied --
	 * until a suspend reset it and every packet timed out. n is not the
	 * global crtc index: on MT8188 the HDMI crtc is crtc 1 but the first
	 * on vdosys1, whose mutex lists one event, STREAM_DONE_ENG_0.
	 */
	mtk_crtc->mutex = mtk_mutex_get_id(priv->mutex_dev, priv->mbox_index);
	if (IS_ERR(mtk_crtc->mutex)) {
		dev_warn(dev, "mutex %u busy, crtc %d takes any free one\n",
			 priv->mbox_index, crtc_i);
		mtk_crtc->mutex = mtk_mutex_get(priv->mutex_dev);
	}
	if (IS_ERR(mtk_crtc->mutex)) {
		ret = PTR_ERR(mtk_crtc->mutex);
		dev_err(dev, "Failed to get mutex: %d\n", ret);
		return ret;
	}

	mtk_crtc->num_sys = 1;
	mtk_crtc->sys_mmsys[0] = mtk_crtc->mmsys_dev;
	mtk_crtc->sys_mutex[0] = mtk_crtc->mutex;
	sys_priv[0] = priv_data_index;

	/* A joined path: one sys per mmsys, in path order, each with its mutex */
	if (path_priv) {
		mtk_crtc->comp_sys = devm_kcalloc(dev, path_len + (conn_routes ? 1 : 0),
						  sizeof(*mtk_crtc->comp_sys), GFP_KERNEL);
		if (!mtk_crtc->comp_sys)
			return -ENOMEM;

		for (i = 0; i < path_len; i++) {
			for (s = 0; s < mtk_crtc->num_sys; s++)
				if (sys_priv[s] == path_priv[i])
					break;

			if (s == mtk_crtc->num_sys) {
				struct mtk_drm_private *sys = PATH_PRIV(i);
				struct mtk_mutex *mutex;

				if (s == ARRAY_SIZE(sys_priv))
					return -E2BIG;

				mutex = mtk_mutex_get(sys->mutex_dev);
				if (IS_ERR(mutex)) {
					dev_err(dev, "Failed to get mmsys %u mutex: %ld\n",
						sys->data->mmsys_id, PTR_ERR(mutex));
					return PTR_ERR(mutex);
				}

				sys_priv[s] = path_priv[i];
				mtk_crtc->sys_mmsys[s] = sys->mmsys_dev;
				mtk_crtc->sys_mutex[s] = mutex;
				mtk_crtc->num_sys++;
			}

			mtk_crtc->comp_sys[i] = s;
		}
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		unsigned int comp_id = path[i];
		struct mtk_ddp_comp *comp;

		comp = &PATH_PRIV(i)->ddp_comp[comp_id];
		mtk_crtc->ddp_comp[i] = comp;

		if (comp->funcs) {
			if (comp->funcs->gamma_set && comp->funcs->gamma_get_lut_size) {
				unsigned int lut_sz = mtk_ddp_gamma_get_lut_size(comp);

				if (lut_sz)
					gamma_lut_size = lut_sz;
			}

			if (comp->funcs->ctm_set)
				has_ctm = true;
		}

		mtk_ddp_comp_register_vblank_cb(comp, mtk_crtc_ddp_irq,
						&mtk_crtc->base);
	}

	/*
	 * The writeback tap, when this mmsys has one bound: on the main path
	 * from wb_src, and on the ext path from wb_src_ext where the SoC can
	 * route it there (wb_on_ext). A board without a main path (MT8183
	 * MED-MT83-ACE, DPI only) still gets writeback on its ext CRTC.
	 */
	if (priv->data->wb_len &&
	    (path == priv->data->main_path ||
	     (path == priv->data->ext_path && priv->data->wb_on_ext))) {
		unsigned int wb_id = priv->data->wb_path[0];

		if (priv->comp_node[wb_id] && priv->ddp_comp[wb_id].dev) {
			mtk_crtc->wb_comp = &priv->ddp_comp[wb_id];
			mtk_crtc->wb_src = path == priv->data->main_path ?
					   priv->data->wb_src :
					   priv->data->wb_src_ext;
		}
	}

	/*
	 * Or another mmsys' tap, over the cross-system link, when this path
	 * carries the component the link leaves from.
	 */
	for (i = 0; !mtk_crtc->wb_comp &&
	     i < priv0->data->mmsys_dev_num; i++) {
		struct mtk_drm_private *priv_x = priv0->all_drm_private[i];
		const struct mtk_mmsys_driver_data *xd = priv_x->data;
		unsigned int j, wb_id, merge_id;

		if (priv_x == priv || !xd->wb_cross || !xd->wb_len)
			continue;
		for (j = 0; j < path_len && path[j] != xd->wb_cross_src; j++)
			;
		wb_id = xd->wb_path[0];
		merge_id = xd->wb_cross_merge;
		if (j == path_len || !priv_x->ddp_comp[wb_id].dev ||
		    !priv_x->ddp_comp[merge_id].dev)
			continue;

		mtk_crtc->wb_x_mutex = mtk_mutex_get(priv_x->mutex_dev);
		if (IS_ERR(mtk_crtc->wb_x_mutex)) {
			dev_warn(dev, "no mutex for the cross-system writeback tap: %ld\n",
				 PTR_ERR(mtk_crtc->wb_x_mutex));
			mtk_crtc->wb_x_mutex = NULL;
			break;
		}
		mtk_crtc->wb_comp = &priv_x->ddp_comp[wb_id];
		mtk_crtc->wb_src = xd->wb_cross_src;
		mtk_crtc->wb_cross = true;
		mtk_crtc->wb_x_mmsys = priv_x->mmsys_dev;
		mtk_crtc->wb_x_merge = &priv_x->ddp_comp[merge_id];
		mtk_crtc->wb_x_sof = path[path_len - 1];
		mtk_crtc->wb_x_skew = xd->wb_cross_skew;
		mutex_init(&mtk_crtc->wb_x_lock);
		INIT_DELAYED_WORK(&mtk_crtc->wb_x_close, mtk_crtc_wb_x_close_work);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		num_comp_planes += mtk_crtc_num_comp_planes(mtk_crtc, i);

	mtk_crtc->planes = devm_kzalloc_objs(dev, struct drm_plane,
					     num_comp_planes);
	if (!mtk_crtc->planes)
		return -ENOMEM;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_crtc_init_comp_planes(drm_dev, mtk_crtc, i, crtc_i);
		if (ret)
			return ret;
	}

	/*
	 * Default to use the first component as the dma dev.
	 * In the case of ovl_adaptor sub driver, it needs to use the
	 * dma_dev_get function to get representative dma dev.
	 */
	mtk_crtc->dma_dev = mtk_ddp_comp_dma_dev_get(&priv->ddp_comp[path[0]]);

	ret = mtk_crtc_init(drm_dev, mtk_crtc, crtc_i);
	if (ret < 0)
		return ret;

	if (gamma_lut_size)
		drm_mode_crtc_set_gamma_size(&mtk_crtc->base, gamma_lut_size);
	drm_crtc_enable_color_mgmt(&mtk_crtc->base, 0, has_ctm, gamma_lut_size);
	mutex_init(&mtk_crtc->hw_lock);
	spin_lock_init(&mtk_crtc->config_lock);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	i = priv->mbox_index++;
	mtk_crtc->cmdq_client.client.dev = mtk_crtc->mmsys_dev;
	mtk_crtc->cmdq_client.client.tx_block = false;
	mtk_crtc->cmdq_client.client.knows_txdone = true;
	mtk_crtc->cmdq_client.client.rx_callback = ddp_cmdq_cb;
	mtk_crtc->cmdq_client.chan =
			mbox_request_channel(&mtk_crtc->cmdq_client.client, i);
	if (IS_ERR(mtk_crtc->cmdq_client.chan)) {
		dev_dbg(dev, "mtk_crtc %d failed to create mailbox client, writing register by CPU now\n",
			drm_crtc_index(&mtk_crtc->base));
		mtk_crtc->cmdq_client.chan = NULL;
	}

	if (mtk_crtc->cmdq_client.chan) {
		ret = of_property_read_u32_index(priv->mutex_node,
						 "mediatek,gce-events",
						 i,
						 &mtk_crtc->cmdq_event);
		if (ret) {
			dev_dbg(dev, "mtk_crtc %d failed to get mediatek,gce-events property\n",
				drm_crtc_index(&mtk_crtc->base));
			mbox_free_channel(mtk_crtc->cmdq_client.chan);
			mtk_crtc->cmdq_client.chan = NULL;
		} else {
			ret = cmdq_pkt_create(&mtk_crtc->cmdq_client,
					      &mtk_crtc->cmdq_handle,
					      PAGE_SIZE);
			if (ret) {
				dev_dbg(dev, "mtk_crtc %d failed to create cmdq packet\n",
					drm_crtc_index(&mtk_crtc->base));
				mbox_free_channel(mtk_crtc->cmdq_client.chan);
				mtk_crtc->cmdq_client.chan = NULL;
			}
		}

		/* for sending blocking cmd in crtc disable */
		init_waitqueue_head(&mtk_crtc->cb_blocking_queue);
	}
#endif

	if (conn_routes) {
		for (i = 0; i < num_conn_routes; i++) {
			unsigned int comp_id = conn_routes[i].route_ddp;
			struct device_node *node = priv->comp_node[comp_id];
			struct mtk_ddp_comp *comp = &priv->ddp_comp[comp_id];

			if (!comp->dev) {
				dev_dbg(dev, "comp_id:%d, Component %pOF not initialized\n",
					comp_id, node);
				/* mark encoder_index to -1, if route comp device is not enabled */
				comp->encoder_index = -1;
				continue;
			}

			mtk_ddp_comp_encoder_index_set(&priv->ddp_comp[comp_id]);
		}

		mtk_crtc->num_conn_routes = num_conn_routes;
		mtk_crtc->conn_routes = conn_routes;

		/* increase ddp_comp_nr at the end of mtk_crtc_create */
		mtk_crtc->ddp_comp_nr++;
	}

	return 0;
#undef PATH_PRIV
}

int mtk_crtc_create(struct drm_device *drm_dev, const unsigned int *path,
		    unsigned int path_len, int priv_data_index,
		    const struct mtk_drm_route *conn_routes,
		    unsigned int num_conn_routes)
{
	return __mtk_crtc_create(drm_dev, path, NULL, path_len, priv_data_index,
				 conn_routes, num_conn_routes);
}

/* One crtc on a path that spans several mmsys (MT8196) */
int mtk_crtc_create_joined(struct drm_device *drm_dev, const unsigned int *path,
			   const unsigned int *path_priv, unsigned int path_len)
{
	return __mtk_crtc_create(drm_dev, path, path_priv, path_len, 0, NULL, 0);
}
