/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * H.263 host VLD for gxl_h263.bin (KI-065).
 */

#ifndef __MESON_VDEC_CODEC_H263_VLD_H_
#define __MESON_VDEC_CODEC_H263_VLD_H_

#include "vdec.h"

struct h263_vld;

void h263_vld_init(void);
struct h263_vld *h263_vld_create(struct amvdec_session *sess);
void h263_vld_destroy(struct amvdec_session *sess, struct h263_vld *vld);
int h263_vld_transcode(struct amvdec_session *sess, struct h263_vld *vld,
		       const u8 *in, u32 in_len,
		       struct amvdec_transcoded *out);

/* Picture-start word plus enough padding to release the last picture. */
extern const u8 h263_vld_eos_sequence[SZ_4K];

#endif
