/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * What the A9 display driver does for the capture engine VDIN0, whose device is
 * a child of the VPU. The display owns the register window, the shared reset
 * register and the secure call.
 */
#ifndef __MESON_A9_VPU_H
#define __MESON_A9_VPU_H

struct device;

int meson_a9_vpu_reset_vdin0(struct device *vdin);
int meson_a9_vpu_open_vdin0(struct device *vdin);

#endif /* __MESON_A9_VPU_H */
