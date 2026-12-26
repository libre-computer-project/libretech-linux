/* SPDX-License-Identifier: GPL-2.0 */
/*
* Copyright (c) 2026 MediaTek Inc.
* Author: Hongxin Gao <ot_hongxin.gao@mediatek.com>
*/

#define CREATE_TRACE_POINTS
#include "mtk_vcodec_trace.h"

/* VCODEC FTRACE */
#if VCODEC_TRACE
void vcodec_trace(const char *fmt, ...)
{
	char buf[256] = {0};
	va_list args;
	int len;

	va_start(args, fmt);
	len = vsnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);

	if (unlikely(len < 0))
		return;
	else if (unlikely(len == 256))
		buf[255] = '\0';

    trace_mtk_vcodec_trace_printk(buf);
}
EXPORT_SYMBOL(vcodec_trace);
#endif
