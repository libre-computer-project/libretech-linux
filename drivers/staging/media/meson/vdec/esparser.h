/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 */

#ifndef __MESON_VDEC_ESPARSER_H_
#define __MESON_VDEC_ESPARSER_H_

#include <linux/platform_device.h>

#include "vdec.h"

int esparser_init(struct platform_device *pdev, struct amvdec_core *core);
int esparser_power_up(struct amvdec_session *sess);

/**
 * esparser_queue_eos() - write End Of Stream sequence to the ESPARSER
 *
 * @core: vdec core struct
 * @data: EOS sequence
 * @len: length of EOS sequence
 */
int esparser_queue_eos(struct amvdec_core *core, const u8 *data, u32 len);

/**
 * struct esparser_vififo_copy - the VIFIFO input since the firmware started
 *
 * @vaddr: coherent copy, followed by the parser's search pattern
 * @paddr: its DMA address
 * @len: bytes of input
 */
struct esparser_vififo_copy {
	void *vaddr;
	dma_addr_t paddr;
	u32 len;
};

int esparser_vififo_save(struct amvdec_session *sess, u32 max,
			 struct esparser_vififo_copy *copy);
int esparser_vififo_restore(struct amvdec_session *sess,
			    struct esparser_vififo_copy *copy, bool write);

/**
 * esparser_queue() - queue a single source buffer to the ESPARSER
 *
 * @sess: decoder session
 * @vbuf: source buffer to queue
 *
 * Returns 0 on success, -EAGAIN if VIFIFO is full, or error code.
 */
int esparser_queue(struct amvdec_session *sess, struct vb2_v4l2_buffer *vbuf);

/**
 * esparser_queue_all_src() - work handler that writes as many src buffers
 * as possible to the ESPARSER
 *
 * @work: work struct
 */
void esparser_queue_all_src(struct work_struct *work);

#define ESPARSER_MIN_PACKET_SIZE SZ_4K

#endif
