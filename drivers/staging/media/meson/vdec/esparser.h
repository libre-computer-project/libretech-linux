/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 */

#ifndef __MESON_VDEC_ESPARSER_H_
#define __MESON_VDEC_ESPARSER_H_

#include <linux/platform_device.h>

#include "vdec.h"

/* room for the search pattern behind each packet */
#define ESPARSER_SEARCH_PATTERN_LEN	512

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
 * esparser_forget_input() - Decode nothing again of the input up to now
 *
 * @sess: decoder session
 */
void esparser_forget_input(struct amvdec_session *sess);

/**
 * esparser_replay_save() - Copy what the queued input needs of the old one
 *
 * Before the engine goes off after a drain.
 *
 * @sess: decoder session
 * @replay: for esparser_replay_start()
 *
 * Returns false if there is nothing to decode again, or it cannot be.
 */
bool esparser_replay_save(struct amvdec_session *sess,
			  struct amvdec_es_replay *replay);

/**
 * esparser_replay_start() - Feed the copy before all other input
 *
 * @sess: decoder session
 * @replay: from esparser_replay_save()
 * @running: the firmware runs again; if not, the copy is only freed
 */
void esparser_replay_start(struct amvdec_session *sess,
			   struct amvdec_es_replay *replay, bool running);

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
