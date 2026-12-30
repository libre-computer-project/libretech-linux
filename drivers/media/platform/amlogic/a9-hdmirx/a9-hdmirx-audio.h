/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Amlogic A9 HDMI receiver: sound
 *
 * Copyright (C) 2026 Da Xue <da@libre.computer>
 */
#ifndef __A9_HDMIRX_AUDIO_H
#define __A9_HDMIRX_AUDIO_H

#include <linux/types.h>

struct a9_hdmirx_audio;
struct device;
struct v4l2_device;

struct a9_hdmirx_audio *a9_hdmirx_audio_create(struct device *dev,
					       void __iomem *regs);

/*
 * The functions below do nothing without sound, when audio is NULL. The
 * receiver serialises the first five.
 */
void a9_hdmirx_audio_init(struct a9_hdmirx_audio *audio);
void a9_hdmirx_audio_exit(struct a9_hdmirx_audio *audio);
void a9_hdmirx_audio_poll(struct a9_hdmirx_audio *audio, u32 tmds_clk);
void a9_hdmirx_audio_stop(struct a9_hdmirx_audio *audio);
void a9_hdmirx_audio_log_status(struct a9_hdmirx_audio *audio,
				struct v4l2_device *v4l2_dev);
void a9_hdmirx_audio_register(struct a9_hdmirx_audio *audio);
void a9_hdmirx_audio_unregister(struct a9_hdmirx_audio *audio);

#endif /* __A9_HDMIRX_AUDIO_H */
