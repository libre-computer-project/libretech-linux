// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2015 Free Electrons
 * Copyright (C) 2015 NextThing Co
 *
 * Maxime Ripard <maxime.ripard@free-electrons.com>
 */

#include <linux/clk-provider.h>
#include <linux/debugfs.h>
#include <linux/ioport.h>
#include <linux/of_address.h>
#include <linux/of_graph.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include <video/videomode.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_crtc.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "sun4i_backend.h"
#include "sun4i_crtc.h"
#include "sun4i_drv.h"
#include "sunxi_engine.h"
#include "sun4i_tcon.h"

/*
 * While this isn't really working in the DRM theory, in practice we
 * can only ever have one encoder per TCON since we have a mux in our
 * TCON.
 */
static struct drm_encoder *sun4i_crtc_get_encoder(struct drm_crtc *crtc)
{
	struct drm_encoder *encoder;

	/*
	 * The encoder the TCON drives. A writeback connector's virtual encoder
	 * shares the CRTC while it captures and has no TCON channel; picking it
	 * (it is created first) left the TCON unprogrammed and stopped vblanks.
	 */
	drm_for_each_encoder(encoder, crtc->dev)
		if (encoder->crtc == crtc &&
		    encoder->encoder_type != DRM_MODE_ENCODER_VIRTUAL)
			return encoder;

	return NULL;
}

static int sun4i_crtc_atomic_check(struct drm_crtc *crtc,
				    struct drm_atomic_state *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state,
									  crtc);
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);
	struct sunxi_engine *engine = scrtc->engine;
	int ret = 0;

	if (crtc_state->color_mgmt_changed && crtc_state->gamma_lut) {
		unsigned int len = drm_color_lut_size(crtc_state->gamma_lut);

		if (len != SUN4I_TCON_GAMMA_TABLE_SIZE)
			return -EINVAL;
	}

	if (engine && engine->ops && engine->ops->atomic_check)
		ret = engine->ops->atomic_check(engine, crtc_state);

	return ret;
}

static void sun4i_crtc_atomic_begin(struct drm_crtc *crtc,
				    struct drm_atomic_state *state)
{
	struct drm_crtc_state *old_state = drm_atomic_get_old_crtc_state(state,
									 crtc);
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);
	struct drm_device *dev = crtc->dev;
	struct sunxi_engine *engine = scrtc->engine;
	unsigned long flags;

	if (crtc->state->event) {
		WARN_ON(drm_crtc_vblank_get(crtc) != 0);

		spin_lock_irqsave(&dev->event_lock, flags);
		scrtc->event = crtc->state->event;
		spin_unlock_irqrestore(&dev->event_lock, flags);
		crtc->state->event = NULL;
	}

	if (engine->ops->atomic_begin)
		engine->ops->atomic_begin(engine, old_state);
}

static void sun4i_crtc_atomic_flush(struct drm_crtc *crtc,
				    struct drm_atomic_state *state)
{
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);
	struct drm_pending_vblank_event *event = crtc->state->event;
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state,
									   crtc);

	DRM_DEBUG_DRIVER("Committing plane changes\n");

	if (crtc_state->color_mgmt_changed) {
		struct drm_color_lut *lut = NULL;

		if (crtc_state->gamma_lut)
			lut = (struct drm_color_lut *)crtc_state->gamma_lut->data;

		sun4i_tcon_set_gamma(scrtc->tcon, lut);
	}

	sunxi_engine_commit(scrtc->engine, crtc, state);

	if (event) {
		crtc->state->event = NULL;

		spin_lock_irq(&crtc->dev->event_lock);
		if (drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, event);
		else
			drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irq(&crtc->dev->event_lock);
	}
}

static void sun4i_crtc_atomic_disable(struct drm_crtc *crtc,
				      struct drm_atomic_state *state)
{
	struct drm_encoder *encoder = sun4i_crtc_get_encoder(crtc);
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);

	DRM_DEBUG_DRIVER("Disabling the CRTC\n");

	drm_crtc_vblank_off(crtc);

	sun4i_tcon_set_status(scrtc->tcon, encoder, false);

	if (scrtc->engine->ops->crtc_changed)
		scrtc->engine->ops->crtc_changed(scrtc->engine, false, NULL);

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		spin_unlock_irq(&crtc->dev->event_lock);

		crtc->state->event = NULL;
	}
}

static void sun4i_crtc_atomic_enable(struct drm_crtc *crtc,
				     struct drm_atomic_state *state)
{
	struct drm_encoder *encoder = sun4i_crtc_get_encoder(crtc);
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);

	DRM_DEBUG_DRIVER("Enabling the CRTC\n");

	sun4i_tcon_set_status(scrtc->tcon, encoder, true);

	drm_crtc_vblank_on(crtc);

	if (scrtc->engine->ops->crtc_changed)
		scrtc->engine->ops->crtc_changed(scrtc->engine, true,
						 &crtc->state->mode);
}

static void sun4i_crtc_mode_set_nofb(struct drm_crtc *crtc)
{
	struct drm_display_mode *mode = &crtc->state->adjusted_mode;
	struct drm_encoder *encoder = sun4i_crtc_get_encoder(crtc);
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);

	sun4i_tcon_mode_set(scrtc->tcon, encoder, mode);
	sunxi_engine_mode_set(scrtc->engine, mode);
}

static const struct drm_crtc_helper_funcs sun4i_crtc_helper_funcs = {
	.atomic_check	= sun4i_crtc_atomic_check,
	.atomic_begin	= sun4i_crtc_atomic_begin,
	.atomic_flush	= sun4i_crtc_atomic_flush,
	.atomic_enable	= sun4i_crtc_atomic_enable,
	.atomic_disable	= sun4i_crtc_atomic_disable,
	.mode_set_nofb	= sun4i_crtc_mode_set_nofb,
};

static int sun4i_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);

	DRM_DEBUG_DRIVER("Enabling VBLANK on crtc %p\n", crtc);

	sun4i_tcon_enable_vblank(scrtc->tcon, true);

	return 0;
}

static void sun4i_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);

	DRM_DEBUG_DRIVER("Disabling VBLANK on crtc %p\n", crtc);

	sun4i_tcon_enable_vblank(scrtc->tcon, false);
}

/* <debugfs>/dri/<n>/<crtc>/underrun: FIFO underruns per TCON channel */
static int sun4i_crtc_underrun_show(struct seq_file *s, void *data)
{
	struct sun4i_tcon *tcon = s->private;
	unsigned int ch;

	for (ch = 0; ch < SUN4I_TCON_MAX_CHANNELS; ch++)
		seq_printf(s, "channel%u_fifo %d\n", ch,
			   atomic_read(&tcon->underruns[ch]));

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sun4i_crtc_underrun);

static int sun4i_crtc_late_register(struct drm_crtc *crtc)
{
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);

	if (IS_ENABLED(CONFIG_DEBUG_FS) &&
	    scrtc->tcon->quirks->has_fifo_underflow)
		debugfs_create_file("underrun", 0444, crtc->debugfs_entry,
				    scrtc->tcon, &sun4i_crtc_underrun_fops);

	return 0;
}

static void sun4i_crtc_reset(struct drm_crtc *crtc)
{
	struct sun4i_crtc_state *state = kzalloc(sizeof(*state), GFP_KERNEL);

	if (crtc->state)
		crtc->funcs->atomic_destroy_state(crtc, crtc->state);
	if (state)
		__drm_atomic_helper_crtc_reset(crtc, &state->base);
	else
		__drm_atomic_helper_crtc_reset(crtc, NULL);
}

static struct drm_crtc_state *
sun4i_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct sun4i_crtc_state *state;

	if (WARN_ON(!crtc->state))
		return NULL;

	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &state->base);
	state->saturation = to_sun4i_crtc_state(crtc->state)->saturation;
	state->auto_contrast = to_sun4i_crtc_state(crtc->state)->auto_contrast;
	state->bw_stretch = to_sun4i_crtc_state(crtc->state)->bw_stretch;
	state->peaking = to_sun4i_crtc_state(crtc->state)->peaking;
	memcpy(state->fancy_color, to_sun4i_crtc_state(crtc->state)->fancy_color,
	       sizeof(state->fancy_color));

	return &state->base;
}

static void sun4i_crtc_destroy_state(struct drm_crtc *crtc,
				     struct drm_crtc_state *state)
{
	__drm_atomic_helper_crtc_destroy_state(state);
	kfree(to_sun4i_crtc_state(state));
}

static int sun4i_crtc_atomic_set_property(struct drm_crtc *crtc,
					  struct drm_crtc_state *state,
					  struct drm_property *property,
					  u64 val)
{
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);
	int i;

	if (property && property == scrtc->saturation_prop) {
		to_sun4i_crtc_state(state)->saturation = val;
		return 0;
	}
	if (property && property == scrtc->auto_contrast_prop) {
		to_sun4i_crtc_state(state)->auto_contrast = val;
		return 0;
	}
	if (property && property == scrtc->bw_stretch_prop) {
		to_sun4i_crtc_state(state)->bw_stretch = val;
		return 0;
	}
	if (property && property == scrtc->peaking_prop) {
		to_sun4i_crtc_state(state)->peaking = val;
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(scrtc->fancy_color_prop); i++) {
		if (property && property == scrtc->fancy_color_prop[i]) {
			to_sun4i_crtc_state(state)->fancy_color[i] = val;
			return 0;
		}
	}

	return -EINVAL;
}

static int sun4i_crtc_atomic_get_property(struct drm_crtc *crtc,
					  const struct drm_crtc_state *state,
					  struct drm_property *property,
					  u64 *val)
{
	struct sun4i_crtc *scrtc = drm_crtc_to_sun4i_crtc(crtc);
	int i;

	if (property && property == scrtc->saturation_prop) {
		*val = to_sun4i_crtc_state(state)->saturation;
		return 0;
	}
	if (property && property == scrtc->auto_contrast_prop) {
		*val = to_sun4i_crtc_state(state)->auto_contrast;
		return 0;
	}
	if (property && property == scrtc->bw_stretch_prop) {
		*val = to_sun4i_crtc_state(state)->bw_stretch;
		return 0;
	}
	if (property && property == scrtc->peaking_prop) {
		*val = to_sun4i_crtc_state(state)->peaking;
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(scrtc->fancy_color_prop); i++) {
		if (property && property == scrtc->fancy_color_prop[i]) {
			*val = to_sun4i_crtc_state(state)->fancy_color[i];
			return 0;
		}
	}

	return -EINVAL;
}

static const struct drm_crtc_funcs sun4i_crtc_funcs = {
	.late_register		= sun4i_crtc_late_register,
	.atomic_destroy_state	= sun4i_crtc_destroy_state,
	.atomic_duplicate_state	= sun4i_crtc_duplicate_state,
	.atomic_set_property	= sun4i_crtc_atomic_set_property,
	.atomic_get_property	= sun4i_crtc_atomic_get_property,
	.destroy		= drm_crtc_cleanup,
	.page_flip		= drm_atomic_helper_page_flip,
	.reset			= sun4i_crtc_reset,
	.set_config		= drm_atomic_helper_set_config,
	.enable_vblank		= sun4i_crtc_enable_vblank,
	.disable_vblank		= sun4i_crtc_disable_vblank,
};

struct sun4i_crtc *sun4i_crtc_init(struct drm_device *drm,
				   struct sunxi_engine *engine,
				   struct sun4i_tcon *tcon)
{
	struct sun4i_crtc *scrtc;
	struct drm_plane **planes;
	struct drm_plane *primary = NULL, *cursor = NULL;
	int ret, i;

	scrtc = devm_kzalloc(drm->dev, sizeof(*scrtc), GFP_KERNEL);
	if (!scrtc)
		return ERR_PTR(-ENOMEM);
	scrtc->engine = engine;
	scrtc->tcon = tcon;

	/* Create our layers */
	planes = sunxi_engine_layers_init(drm, engine);
	if (IS_ERR(planes)) {
		dev_err(drm->dev, "Couldn't create the planes\n");
		return ERR_CAST(planes);
	}

	/* find primary and cursor planes for drm_crtc_init_with_planes */
	for (i = 0; planes[i]; i++) {
		struct drm_plane *plane = planes[i];

		switch (plane->type) {
		case DRM_PLANE_TYPE_PRIMARY:
			primary = plane;
			break;
		case DRM_PLANE_TYPE_CURSOR:
			cursor = plane;
			break;
		default:
			break;
		}
	}

	ret = drm_crtc_init_with_planes(drm, &scrtc->crtc,
					primary,
					cursor,
					&sun4i_crtc_funcs,
					NULL);
	if (ret) {
		dev_err(drm->dev, "Couldn't init DRM CRTC\n");
		return ERR_PTR(ret);
	}

	drm_crtc_helper_add(&scrtc->crtc, &sun4i_crtc_helper_funcs);

	if (engine->has_ctm || tcon->quirks->has_gamma)
		drm_crtc_enable_color_mgmt(&scrtc->crtc, 0, engine->has_ctm,
					   tcon->quirks->has_gamma ?
					   SUN4I_TCON_GAMMA_TABLE_SIZE : 0);
	if (engine->has_sharpness) {
		ret = drm_crtc_create_sharpness_strength_property(&scrtc->crtc);
		if (ret)
			return ERR_PTR(ret);
	}
	if (engine->has_saturation) {
		scrtc->saturation_prop =
			drm_property_create_range(drm, 0, "SATURATION_BOOST", 0,
						  SUN4I_CRTC_SATURATION_MAX);
		if (!scrtc->saturation_prop)
			return ERR_PTR(-ENOMEM);
		drm_object_attach_property(&scrtc->crtc.base,
					   scrtc->saturation_prop, 0);
	}
	if (engine->has_auto_contrast) {
		static const struct drm_prop_enum_list modes[] = {
			{ SUN4I_CRTC_AUTO_CONTRAST_OFF, "Off" },
			{ SUN4I_CRTC_AUTO_CONTRAST_STRONG, "Strong" },
			{ SUN4I_CRTC_AUTO_CONTRAST_MILD, "Mild" },
		};

		scrtc->auto_contrast_prop =
			drm_property_create_enum(drm, 0, "AUTO_CONTRAST", modes,
						 ARRAY_SIZE(modes));
		if (!scrtc->auto_contrast_prop)
			return ERR_PTR(-ENOMEM);
		drm_object_attach_property(&scrtc->crtc.base,
					   scrtc->auto_contrast_prop,
					   SUN4I_CRTC_AUTO_CONTRAST_OFF);
	}
	if (engine->has_bw_stretch) {
		static const struct drm_prop_enum_list modes[] = {
			{ SUN4I_CRTC_BW_STRETCH_OFF, "Off" },
			{ SUN4I_CRTC_BW_STRETCH_ON, "On" },
		};

		scrtc->bw_stretch_prop =
			drm_property_create_enum(drm, 0, "BLACK_WHITE_STRETCH",
						 modes, ARRAY_SIZE(modes));
		if (!scrtc->bw_stretch_prop)
			return ERR_PTR(-ENOMEM);
		drm_object_attach_property(&scrtc->crtc.base,
					   scrtc->bw_stretch_prop,
					   SUN4I_CRTC_BW_STRETCH_OFF);
	}
	if (engine->has_peaking) {
		static const struct drm_prop_enum_list modes[] = {
			{ SUN4I_CRTC_PEAKING_OFF, "Off" },
			{ SUN4I_CRTC_PEAKING_MILD, "Mild" },
			{ SUN4I_CRTC_PEAKING_STRONG, "Strong" },
		};

		scrtc->peaking_prop =
			drm_property_create_enum(drm, 0, "PEAKING", modes,
						 ARRAY_SIZE(modes));
		if (!scrtc->peaking_prop)
			return ERR_PTR(-ENOMEM);
		drm_object_attach_property(&scrtc->crtc.base,
					   scrtc->peaking_prop,
					   SUN4I_CRTC_PEAKING_OFF);
	}
	if (engine->has_fancy_color) {
		static const struct drm_prop_enum_list modes[] = {
			{ SUN4I_CRTC_FANCY_COLOR_OFF, "Off" },
			{ SUN4I_CRTC_FANCY_COLOR_MILD, "Mild" },
			{ SUN4I_CRTC_FANCY_COLOR_STRONG, "Strong" },
		};
		static const char * const names[] = {
			"FANCY_COLOR_RED", "FANCY_COLOR_GREEN", "FANCY_COLOR_BLUE",
		};

		for (i = 0; i < ARRAY_SIZE(names); i++) {
			scrtc->fancy_color_prop[i] =
				drm_property_create_enum(drm, 0, names[i], modes,
							 ARRAY_SIZE(modes));
			if (!scrtc->fancy_color_prop[i])
				return ERR_PTR(-ENOMEM);
			drm_object_attach_property(&scrtc->crtc.base,
						   scrtc->fancy_color_prop[i],
						   SUN4I_CRTC_FANCY_COLOR_OFF);
		}
	}

	/* the legacy gamma ioctl reaches GAMMA_LUT only with gamma_size set */
	if (tcon->quirks->has_gamma)
		drm_mode_crtc_set_gamma_size(&scrtc->crtc,
					     SUN4I_TCON_GAMMA_TABLE_SIZE);

	/* Set crtc.port to output port node of the tcon */
	scrtc->crtc.port = of_graph_get_port_by_id(scrtc->tcon->dev->of_node,
						   1);

	/* Set possible_crtcs to this crtc for overlay planes */
	for (i = 0; planes[i]; i++) {
		uint32_t possible_crtcs = drm_crtc_mask(&scrtc->crtc);
		struct drm_plane *plane = planes[i];

		if (plane->type == DRM_PLANE_TYPE_OVERLAY)
			plane->possible_crtcs = possible_crtcs;
	}

	return scrtc;
}
