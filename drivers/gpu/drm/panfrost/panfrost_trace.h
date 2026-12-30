/* SPDX-License-Identifier: GPL-2.0 */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM panfrost

#if !defined(__PANFROST_TRACE_H__) || defined(TRACE_HEADER_MULTI_READ)
#define __PANFROST_TRACE_H__

#include <linux/tracepoint.h>
#include <linux/types.h>

/*
 * Jobs are named by their scheduler fence, as in the gpu_scheduler events.
 * prio: 0 is high, 1 medium, 2 low.
 */

/**
 * panfrost_job_start - a job was written to the NEXT registers of a slot
 * @fence: the job's finished fence
 * @js: job slot
 * @prio: the job's priority
 * @held_us: time since it was stopped, 0 if it was not
 */
TRACE_EVENT(panfrost_job_start,
	TP_PROTO(const struct dma_fence *fence, int js, int prio, u64 held_us),
	TP_ARGS(fence, js, prio, held_us),
	TP_STRUCT__entry(
		__field(u64, context)
		__field(u64, seqno)
		__field(int, js)
		__field(int, prio)
		__field(u64, held_us)
	),
	TP_fast_assign(
		__entry->context	= fence->context;
		__entry->seqno		= fence->seqno;
		__entry->js		= js;
		__entry->prio		= prio;
		__entry->held_us	= held_us;
	),
	TP_printk("fence=%llu:%llu js=%d prio=%d held_us=%llu",
		  __entry->context, __entry->seqno, __entry->js, __entry->prio,
		  __entry->held_us)
);

/**
 * panfrost_job_stop - a running job was told to stop for another one
 * @fence: the job's finished fence
 * @js: job slot
 * @prio: the job's priority
 */
TRACE_EVENT(panfrost_job_stop,
	TP_PROTO(const struct dma_fence *fence, int js, int prio),
	TP_ARGS(fence, js, prio),
	TP_STRUCT__entry(
		__field(u64, context)
		__field(u64, seqno)
		__field(int, js)
		__field(int, prio)
	),
	TP_fast_assign(
		__entry->context	= fence->context;
		__entry->seqno		= fence->seqno;
		__entry->js		= js;
		__entry->prio		= prio;
	),
	TP_printk("fence=%llu:%llu js=%d prio=%d",
		  __entry->context, __entry->seqno, __entry->js, __entry->prio)
);

/**
 * panfrost_job_stopped - the job has stopped and waits to be resumed
 * @fence: the job's finished fence
 * @js: job slot
 * @prio: the job's priority
 * @stop_us: time since it was told to stop
 */
TRACE_EVENT(panfrost_job_stopped,
	TP_PROTO(const struct dma_fence *fence, int js, int prio, u64 stop_us),
	TP_ARGS(fence, js, prio, stop_us),
	TP_STRUCT__entry(
		__field(u64, context)
		__field(u64, seqno)
		__field(int, js)
		__field(int, prio)
		__field(u64, stop_us)
	),
	TP_fast_assign(
		__entry->context	= fence->context;
		__entry->seqno		= fence->seqno;
		__entry->js		= js;
		__entry->prio		= prio;
		__entry->stop_us	= stop_us;
	),
	TP_printk("fence=%llu:%llu js=%d prio=%d stop_us=%llu",
		  __entry->context, __entry->seqno, __entry->js, __entry->prio,
		  __entry->stop_us)
);

#endif /* __PANFROST_TRACE_H__ */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE panfrost_trace

#include <trace/define_trace.h>
