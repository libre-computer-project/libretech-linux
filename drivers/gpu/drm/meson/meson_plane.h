/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2014 Endless Mobile
 *
 * Written by:
 *     Jasper St. Pierre <jstpierre@mecheye.net>
 */

#ifndef __MESON_PLANE_H
#define __MESON_PLANE_H

#include "meson_drv.h"

struct drm_atomic_commit;
struct drm_plane_state;

int meson_plane_create(struct meson_drm *priv);

int meson_a9_osd_atomic_check(struct drm_plane *plane,
			      struct drm_atomic_commit *state, bool can_position);
void meson_a9_osd_prepare(const struct drm_plane_state *state,
			  struct meson_a9_osd *osd);

#endif /* __MESON_PLANE_H */
