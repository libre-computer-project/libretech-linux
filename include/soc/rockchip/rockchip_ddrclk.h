/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_ROCKCHIP_DDRCLK_H
#define __SOC_ROCKCHIP_DDRCLK_H

#include <linux/errno.h>
#include <linux/ktime.h>

/*
 * A display registers a hook that the DDR clock calls, and may sleep in,
 * before it stops the machine for a DDR rate switch, so the stop lands just
 * ahead of the display's blanking. One hook at a time: -EBUSY if one is set.
 *
 * last_wait_us is how long BL31 waited for the display's line flag in the
 * previous switch, with every CPU stopped, or -1 if BL31 did not report a
 * synced wait: the hook's feedback on where its last sleep ended.
 * ROCKCHIP_DDRCLK_SYNC_LATE says BL31 refused the switch because it arrived
 * after the flag; the call is a retry, and the hook should aim earlier.
 *
 * The hook returns 0, or a deadline: it returned that much early so the
 * machine can stop meanwhile, and the switching CPU spins to the deadline
 * inside the stop before it enters BL31, so the stop's own launch time does
 * not move the arrival.
 */
#define ROCKCHIP_DDRCLK_SYNC_LATE	(-2)
typedef ktime_t (*rockchip_ddrclk_sync_fn)(void *data, int last_wait_us);

#if IS_ENABLED(CONFIG_COMMON_CLK_ROCKCHIP)
int rockchip_ddrclk_set_sync(rockchip_ddrclk_sync_fn sync, void *data);
void rockchip_ddrclk_clear_sync(void *data);
#else
static inline int rockchip_ddrclk_set_sync(rockchip_ddrclk_sync_fn sync,
					   void *data)
{
	return -EOPNOTSUPP;
}

static inline void rockchip_ddrclk_clear_sync(void *data)
{
}
#endif

#endif
