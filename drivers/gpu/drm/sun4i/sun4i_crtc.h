/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2015 Free Electrons
 * Copyright (C) 2015 NextThing Co
 *
 * Maxime Ripard <maxime.ripard@free-electrons.com>
 */

#ifndef _SUN4I_CRTC_H_
#define _SUN4I_CRTC_H_

#include <linux/types.h>
#include <drm/drm_crtc.h>

struct sun4i_crtc {
	struct drm_crtc			crtc;
	struct drm_pending_vblank_event	*event;

	struct sunxi_engine		*engine;
	struct sun4i_tcon		*tcon;

	/* driver-private SATURATION_BOOST, NULL when the engine has none */
	struct drm_property		*saturation_prop;

	/* driver-private AUTO_CONTRAST, NULL when the engine has none */
	struct drm_property		*auto_contrast_prop;

	/* driver-private BLACK_WHITE_STRETCH, NULL when the engine has none */
	struct drm_property		*bw_stretch_prop;

	/* driver-private PEAKING, NULL when the engine has none */
	struct drm_property		*peaking_prop;

	/* driver-private FANCY_COLOR_RED/GREEN/BLUE, NULL when the engine has none */
	struct drm_property		*fancy_color_prop[3];
};

/*
 * @saturation: SATURATION_BOOST, 0 (off) to SUN4I_CRTC_SATURATION_MAX; the
 *	engine applies it to video (VI) planes only.
 * @auto_contrast: AUTO_CONTRAST, SUN4I_CRTC_AUTO_CONTRAST_*; video planes only.
 * @bw_stretch: BLACK_WHITE_STRETCH, SUN4I_CRTC_BW_STRETCH_*; video planes only.
 * @peaking: PEAKING, SUN4I_CRTC_PEAKING_*; video planes only.
 * @fancy_color: FANCY_COLOR_RED, _GREEN, _BLUE, each SUN4I_CRTC_FANCY_COLOR_*;
 *	video planes only.
 */
struct sun4i_crtc_state {
	struct drm_crtc_state		base;
	u8				saturation;
	u8				auto_contrast;
	u8				bw_stretch;
	u8				peaking;
	u8				fancy_color[3];
};

#define SUN4I_CRTC_AUTO_CONTRAST_OFF	0
#define SUN4I_CRTC_AUTO_CONTRAST_STRONG	1
#define SUN4I_CRTC_AUTO_CONTRAST_MILD	2

#define SUN4I_CRTC_BW_STRETCH_OFF	0
#define SUN4I_CRTC_BW_STRETCH_ON	1

#define SUN4I_CRTC_PEAKING_OFF		0
#define SUN4I_CRTC_PEAKING_MILD		1
#define SUN4I_CRTC_PEAKING_STRONG	2

#define SUN4I_CRTC_FANCY_COLOR_OFF	0
#define SUN4I_CRTC_FANCY_COLOR_MILD	1
#define SUN4I_CRTC_FANCY_COLOR_STRONG	2

#define SUN4I_CRTC_SATURATION_MAX	31

static inline struct sun4i_crtc *drm_crtc_to_sun4i_crtc(struct drm_crtc *crtc)
{
	return container_of(crtc, struct sun4i_crtc, crtc);
}

static inline struct sun4i_crtc_state *
to_sun4i_crtc_state(const struct drm_crtc_state *state)
{
	return container_of(state, struct sun4i_crtc_state, base);
}

struct sun4i_crtc *sun4i_crtc_init(struct drm_device *drm,
				   struct sunxi_engine *engine,
				   struct sun4i_tcon *tcon);

#endif /* _SUN4I_CRTC_H_ */
