/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 */

#ifndef __MESON_PLANE2_H
#define __MESON_PLANE2_H

#include "meson_drv.h"

int meson_plane2_create(struct meson_drm *priv);
int meson_a9_plane2_create(struct meson_drm *priv);

#endif /* __MESON_PLANE2_H */
