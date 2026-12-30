/* SPDX-License-Identifier: GPL-2.0+ */
/* The engines' clocks while they run, and the cooling device */

#ifndef __MESON_VDEC_CLOCK_H_
#define __MESON_VDEC_CLOCK_H_

#include "vdec.h"

/* The clocks of the engines, each with a second one beside it */
enum vdec_clk_id {
	VDEC_CLK_1,
	VDEC_CLK_HCODEC,
	VDEC_CLK_HEVCF,
	VDEC_CLK_HEVC,
};

/* Bits of core->clk_pending */
#define VDEC_CLK_DECODER	0	/* VDEC_1 and the HEVC core */
#define VDEC_CLK_ENCODER	1	/* HCODEC */

void amvdec_clk_switch(struct amvdec_core *core, struct clk *clk,
		       enum vdec_clk_id id, unsigned long rate);
void amvdec_encoder_clock_point(struct amvdec_core *core);
void vdec_cooling_init(struct amvdec_core *core);
void vdec_cooling_exit(struct amvdec_core *core);

#endif
