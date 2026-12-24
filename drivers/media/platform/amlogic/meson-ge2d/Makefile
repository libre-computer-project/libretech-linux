# SPDX-License-Identifier: GPL-2.0-only

# ge2d: the GE2D backend (platform driver), whose engine in-kernel clients
# (the DRM writeback) reach through the twod core;
# ge2d-v4l2: the V4L2 m2m device, an auxiliary driver on the engine's client
obj-$(CONFIG_VIDEO_MESON_GE2D) += ge2d.o ge2d-v4l2.o
ge2d-y := ge2d-hw.o
