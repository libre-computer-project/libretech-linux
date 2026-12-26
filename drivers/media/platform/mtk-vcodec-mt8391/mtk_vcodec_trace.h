/* SPDX-License-Identifier: GPL-2.0 */
/*
* Copyright (c) 2026 MediaTek Inc.
* Author: Hongxin Gao <ot_hongxin.gao@mediatek.com>
*/

#if !defined(__MTK_VCODEC_TRACE_H__) || defined(TRACE_HEADER_MULTI_READ)
#define __MTK_VCODEC_TRACE_H__

#include <linux/kernel.h>
#include <linux/trace_events.h>
#include <linux/tracepoint.h>
#undef TRACE_SYSTEM
#define TRACE_SYSTEM mtk_vcodec

extern bool mtk_vdec_trace_enable;

#define VCODEC_TRACE 1
#if VCODEC_TRACE

void vcodec_trace(const char *fmt, ...);

#define vcodec_trace_begin(fmt, args...) do { \
			if (mtk_vdec_trace_enable) { \
				vcodec_trace("B|%d|"fmt"\n", current->tgid, ##args); \
			} \
		} while (0)

#define vcodec_trace_begin_func() vcodec_trace_begin("%s", __func__)

#define vcodec_trace_end() do { \
			if (mtk_vdec_trace_enable) { \
				vcodec_trace("E\n"); \
			} \
		} while (0)

#define vcodec_trace_count(name, count) do { \
			if (mtk_vdec_trace_enable) { \
				vcodec_trace("C|%d|%s|%d\n", current->tgid, name, count); \
			} \
		} while (0)


TRACE_EVENT(mtk_vcodec_trace_printk,
	TP_PROTO(const char *buf),
	TP_ARGS(buf),
	TP_STRUCT__entry(
		__string(buf, buf)
	),
	TP_fast_assign(
		__assign_str(buf);
	),
	TP_printk("%s", __get_str(buf))
);
#undef TRACE_INCLUDE_PATH
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_PATH .
#define TRACE_INCLUDE_FILE mtk_vcodec_trace
/* This part must be outside protection */
#include <trace/define_trace.h>

#else
#define vcodec_trace_begin(fmt, args...)
#define vcodec_trace_end()
#define vcodec_trace_count(name, count)
#endif

#endif
