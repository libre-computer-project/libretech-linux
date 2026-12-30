/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Amlogic A9 capture engine VDIN0, as the HDMI receiver uses it
 *
 * Copyright (C) 2026 Da Xue <da@libre.computer>
 */
#ifndef __A9_VDIN_H
#define __A9_VDIN_H

#include <linux/list.h>
#include <linux/types.h>

#include <media/videobuf2-v4l2.h>

struct a9_vdin;
struct device;
struct v4l2_device;

/* The only format: NV12 in two planes, both with this many bytes per line */
#define A9_VDIN_WIDTH		1920
#define A9_VDIN_HEIGHT		1080
#define A9_VDIN_LUMA_SIZE	(A9_VDIN_WIDTH * A9_VDIN_HEIGHT)
#define A9_VDIN_CHROMA_SIZE	(A9_VDIN_LUMA_SIZE / 2)

/* What the source sends. RGB is converted to BT.709 YCbCr, limited range. */
enum a9_vdin_input {
	A9_VDIN_YCBCR,
	A9_VDIN_RGB_FULL,
	A9_VDIN_RGB_LIMITED,
};

struct a9_vdin_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

/*
 * The engine is a component of the receiver, which gets it by calling
 * component_bind_all() with the address of its pointer to a struct a9_vdin.
 */
struct device *a9_vdin_dma_dev(struct a9_vdin *vdin);
int a9_vdin_check_buffer(struct a9_vdin *vdin, struct vb2_buffer *vb);
void a9_vdin_queue_buffer(struct a9_vdin *vdin, struct a9_vdin_buffer *buf);
void a9_vdin_return_buffers(struct a9_vdin *vdin, enum vb2_buffer_state state);
int a9_vdin_start(struct a9_vdin *vdin, enum a9_vdin_input input);
void a9_vdin_stop(struct a9_vdin *vdin);
void a9_vdin_log_status(struct a9_vdin *vdin, struct v4l2_device *v4l2_dev);

#endif /* __A9_VDIN_H */
