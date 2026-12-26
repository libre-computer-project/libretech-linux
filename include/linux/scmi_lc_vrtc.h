/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SCMI vendor protocol 0x84 "lc-vrtc" (Libre Computer): where the vRTC's
 * kept time is.
 *
 * The Amlogic open SCs report the physical address and size of the kept-time
 * record (four words: magic, seconds low, seconds high, check) in a
 * window they keep readable for the whole boot, and they are its only writer:
 * the vRTC reads its kept time only there, never at an address a DT names, and
 * sends a clock set rather than storing one. An SC that does not keep the
 * record itself answers a version the kernel refuses, and is not served at all
 * (lc-vrtc.c). Contract: the design notes.
 */

#ifndef _LINUX_SCMI_LC_VRTC_H
#define _LINUX_SCMI_LC_VRTC_H

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/scmi_lc.h>
#include <linux/time64.h>
#include <linux/types.h>

#define SCMI_PROTOCOL_LC_VRTC	0x84

/* The two protocol words' shapes that decide whether this kernel is served. */
#define LC_VRTC_VERSION_SC_KEEPS	0x10001	/* the first version that keeps */
#define LC_VRTC_ATTR_SC_KEEPS		BIT(0)	/* the SC keeps the record */
#define LC_VRTC_ATTR_SC_WAKES		BIT(1)	/* the SC wakes at a poweroff alarm */
#define LC_VRTC_ATTR_SC_SYNC		BIT(2)	/* the SC keeps "known good": MOVE_TIME */

/*
 * The record's magic says whether it is kept, and with bit 2 whether it is
 * known good: "VRTK" kept and known good, "VRTN" kept and not known good. An
 * SC with bit 2 clear writes only "VRTK", and a "VRTN" there is no record.
 */
#define LC_VRTC_MAGIC_GOOD		0x4b545256	/* "VRTK" */
#define LC_VRTC_MAGIC_NOT_GOOD		0x4e545256	/* "VRTN" */

/*
 * The kernel has no writer for the record, so it is served only by an SC that
 * keeps it: a version at least 1.1 that claims PROTOCOL_ATTRIBUTES bit 0. The
 * version is a floor, not an equality -- a later 1.2 is served on its bit 0, so
 * a new SC is not refused for being new. A 1.0 answer, or a 1.1 with the bit
 * clear, is refused by lc-vrtc.c and reaches the vRTC as an SC that lists no
 * 0x84: system clock and wake word, no kept time.
 */
static inline bool lc_vrtc_keeps_record(u32 version, u32 attr)
{
	return version >= LC_VRTC_VERSION_SC_KEEPS && (attr & LC_VRTC_ATTR_SC_KEEPS);
}

/*
 * @sc_wakes: the SC starts the system at the alarm the OS hands it at power-off
 * (PROTOCOL_ATTRIBUTES bit 1, defined within 1.1: an SC from before it answers
 * 0). Read only where the family's SC may lack the wake (GXL).
 * @sc_sync: the SC keeps whether the record is known good (bit 2, defined
 * within 1.1: an SC from before it answers 0). SET_TIME, an RTC write, makes it
 * known good; MOVE_TIME, a clock step, moves the time and keeps the state, and
 * over an invalid record writes it not known good. Without the bit, every send
 * is a SET_TIME, as before, and only "VRTK" is a record.
 */
struct lc_scmi_vrtc_kept {
	phys_addr_t addr;
	u32 size;
	bool sc_wakes;
	bool sc_sync;
};

/*
 * Called once, in process context, when the SC's answer is known: at once
 * from lc_scmi_vrtc_kept_watch() if the SC answered already, else when the
 * lc-vrtc device binds. Never called on an SC that does not list 0x84.
 */
typedef void (*lc_scmi_vrtc_kept_fn)(void *ctx, const struct lc_scmi_vrtc_kept *kept);

#if IS_ENABLED(CONFIG_LC_SCMI_VRTC)
int lc_scmi_vrtc_kept_watch(lc_scmi_vrtc_kept_fn fn, void *ctx);
void lc_scmi_vrtc_kept_unwatch(void *ctx);
/* Process context (it sleeps); -ENODEV unless an SC that keeps the record answered. */
int lc_scmi_vrtc_set_time(time64_t t);
/* The same, for a clock step: -EOPNOTSUPP unless the SC claims bit 2. */
int lc_scmi_vrtc_move_time(time64_t t);
/* Process context: ask the SC again after a hibernate restore. */
int lc_scmi_vrtc_refresh(struct lc_scmi_vrtc_kept *kept);
#else
static inline int lc_scmi_vrtc_kept_watch(lc_scmi_vrtc_kept_fn fn, void *ctx)
{
	return -ENODEV;
}

static inline void lc_scmi_vrtc_kept_unwatch(void *ctx)
{
}

static inline int lc_scmi_vrtc_set_time(time64_t t)
{
	return -ENODEV;
}

static inline int lc_scmi_vrtc_move_time(time64_t t)
{
	return -ENODEV;
}

static inline int lc_scmi_vrtc_refresh(struct lc_scmi_vrtc_kept *kept)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_SCMI_LC_VRTC_H */
