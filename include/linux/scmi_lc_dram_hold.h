/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Libre Computer SCMI vendor protocol 0x86 "lc-dram-hold": a driver whose
 * DMA cannot survive a DRAM stop holds the SC off its own stops (the refresh
 * governor's MR4 read and parks) while that DMA may run. Counted: the SC is
 * told at the first get and the last put. lc_dram_hold_get() sleeps until
 * the SC's own park to 2x is done (it waits for a display blanking window,
 * up to about 3 s with no window), so call it from a sleepable step just
 * before the DMA starts. Without the driver, or where the SC does not list
 * the protocol, both are no-ops.
 */

#ifndef _LINUX_SCMI_LC_DRAM_HOLD_H
#define _LINUX_SCMI_LC_DRAM_HOLD_H

#if IS_ENABLED(CONFIG_LC_SCMI_DRAM_HOLD)
void lc_dram_hold_get(void);
void lc_dram_hold_put(void);
#else
static inline void lc_dram_hold_get(void)
{
}

static inline void lc_dram_hold_put(void)
{
}
#endif

#endif /* _LINUX_SCMI_LC_DRAM_HOLD_H */
