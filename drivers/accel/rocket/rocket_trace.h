/* SPDX-License-Identifier: GPL-2.0-only */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM rocket

#if !defined(__ROCKET_TRACE_H__) || defined(TRACE_HEADER_MULTI_READ)
#define __ROCKET_TRACE_H__

#include <linux/device.h>
#include <linux/dma-fence.h>
#include <linux/tracepoint.h>
#include <linux/types.h>

/**
 * rocket_job_done - a job has left the NPU, finished or not
 * @dev: the core that ran it
 * @fence: the job's finished fence, as in the gpu_scheduler events
 * @started: number of its tasks that the NPU was given. Of linked tasks it may
 *           not have reached all.
 * @tasks: number of its tasks
 * @duration_ns: from the start of the first task to the interrupt of the last,
 *               or to the reset for a job that timed out
 * @result: 0, or the error the job reports
 * @counted: the three counters are valid
 * @dt_wr: data written
 * @dt_rd: data read
 * @wt_rd: weights read
 *
 * The counters are the raw register values. Their unit is not documented.
 */
TRACE_EVENT(rocket_job_done,
	TP_PROTO(const struct device *dev, const struct dma_fence *fence,
		 u32 started, u32 tasks, u64 duration_ns, int result,
		 bool counted, u32 dt_wr, u32 dt_rd, u32 wt_rd),
	TP_ARGS(dev, fence, started, tasks, duration_ns, result, counted,
		dt_wr, dt_rd, wt_rd),
	TP_STRUCT__entry(
		__string(dev_name, dev_name(dev))
		__field(u64, context)
		__field(u64, seqno)
		__field(u64, duration_ns)
		__field(u32, started)
		__field(u32, tasks)
		__field(int, result)
		__field(bool, counted)
		__field(u32, dt_wr)
		__field(u32, dt_rd)
		__field(u32, wt_rd)
	),
	TP_fast_assign(
		__assign_str(dev_name);
		__entry->context	= fence->context;
		__entry->seqno		= fence->seqno;
		__entry->duration_ns	= duration_ns;
		__entry->started	= started;
		__entry->tasks		= tasks;
		__entry->result		= result;
		__entry->counted	= counted;
		__entry->dt_wr		= dt_wr;
		__entry->dt_rd		= dt_rd;
		__entry->wt_rd		= wt_rd;
	),
	TP_printk("%s: fence=%llu:%llu started=%u/%u duration_ns=%llu result=%d counted=%d dt_wr=%u dt_rd=%u wt_rd=%u",
		  __get_str(dev_name), __entry->context, __entry->seqno,
		  __entry->started, __entry->tasks, __entry->duration_ns,
		  __entry->result, __entry->counted, __entry->dt_wr,
		  __entry->dt_rd, __entry->wt_rd)
);

#endif /* __ROCKET_TRACE_H__ */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE rocket_trace

#include <trace/define_trace.h>
