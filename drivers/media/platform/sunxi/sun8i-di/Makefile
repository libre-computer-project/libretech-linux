# SPDX-License-Identifier: GPL-2.0

# sun8i-di: the DI v1 block, an engine of the 2D core --
# sun8i-di-hw.c is the platform driver: it owns the block's clocks, reset and
# interrupt, creates the engine, and adds the client device;
# sun8i-di-v4l2.c is the V4L2 mem2mem device the user opens, an auxiliary driver
# bound to that client device, as meson-ge2d's V4L2 half is.
obj-$(CONFIG_VIDEO_SUN8I_DEINTERLACE) += sun8i-di.o sun8i-di-v4l2.o
sun8i-di-y := sun8i-di-hw.o
