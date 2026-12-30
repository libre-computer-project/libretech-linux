/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Internal header shared by etnaviv_buffer.c and the per-chip files
 * etnaviv_buffer_v8_qi.c (A311D customer 0x88, VIPNano-QI v8) and
 * etnaviv_buffer_v8_pico.c (S905D3 customer 0x99, VIPPico v3).
 *
 * Phase A of the per-chip code-path split. Helpers shared by all three TUs:
 * - CMD_* / OUT inline command builders: upstream's etnaviv_buffer.h
 *   (included below; each TU gets its own copy via static inline)
 * - etnaviv_buffer_reserve / etnaviv_cmd_select_pipe /
 *   etnaviv_buffer_replace_wait / etnaviv_buffer_dump (definitions live
 *   in etnaviv_buffer.c, declarations exposed here for the chip files)
 *
 * Per-chip entry points:
 * - etnaviv_buffer_queue_v8_qi -- A311D NPU prelude/submit/postlude
 * - etnaviv_buffer_queue_v8_pico -- S905D3 NPU prelude/submit/postlude
 *
 * etnaviv_buffer_queue (in etnaviv_buffer.c) dispatches to one of the
 * above based on customer_id.
 */
#ifndef __ETNAVIV_BUFFER_INTERNAL_H__
#define __ETNAVIV_BUFFER_INTERNAL_H__

#include <linux/align.h>
#include <linux/bug.h>
#include <linux/types.h>

#include "cmdstream.xml.h"
#include "etnaviv_cmdbuf.h"
#include "state.xml.h"

/* Inline command builders (OUT, CMD_*): upstream's header since 7.3. */
#include "etnaviv_buffer.h"

struct etnaviv_gpu;
struct etnaviv_iommu_context;

/* --- Larger helpers (defined in etnaviv_buffer.c). --- */

void etnaviv_cmd_select_pipe(struct etnaviv_gpu *gpu,
	struct etnaviv_cmdbuf *buffer, u8 pipe);

void etnaviv_buffer_dump(struct etnaviv_gpu *gpu,
	struct etnaviv_cmdbuf *buf, u32 off, u32 len);

void etnaviv_buffer_replace_wait(struct etnaviv_cmdbuf *buffer,
	unsigned int wl_offset, u32 cmd, u32 arg);

u32 etnaviv_buffer_reserve(struct etnaviv_gpu *gpu,
	struct etnaviv_cmdbuf *buffer, unsigned int cmd_dwords);

/* --- Per-chip entry points. --- */

void etnaviv_buffer_queue_v8_qi(struct etnaviv_gpu *gpu, u32 exec_state,
	struct etnaviv_iommu_context *mmu_context, unsigned int event,
	struct etnaviv_cmdbuf *cmdbuf);

void etnaviv_buffer_queue_v8_pico(struct etnaviv_gpu *gpu, u32 exec_state,
	struct etnaviv_iommu_context *mmu_context, unsigned int event,
	struct etnaviv_cmdbuf *cmdbuf);

/* Resident-NBG per-batch drain (A311D 0x88); defined in etnaviv_buffer_v8_qi.c,
 * called from the submit path (etnaviv_gem_submit.c). See that file's block
 * comment. */
u32 etnaviv_npu_resident_plan(struct etnaviv_gpu *gpu, const void *stream,
	u32 stream_bytes, u32 *content_bytes);
u32 etnaviv_npu_resident_build(struct etnaviv_gpu *gpu, void *dst,
	const void *stream, u32 stream_bytes);

#endif /* __ETNAVIV_BUFFER_INTERNAL_H__ */
