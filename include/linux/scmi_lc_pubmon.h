/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SCMI vendor protocol 0x82 "lc-pubmon" (Libre Computer): where the GXL open
 * SC's PUB telemetry block is, and whether its sampler runs.
 *
 * The SC (scp-firmware mod_gxl_lc_pubmon.c, built with SCP_GXL_LC_PUBMON)
 * samples the DDR PHY (PUB) and publishes a 1 KiB block in share SRAM it has
 * opened to non-secure reads. PUBMON_GET_BLOCK answers, from this boot's SC,
 * whether the sampler is running and where the block is, so the PUB monitor
 * (meson-gxl-ddr-pub-mon) reads it only where this SC says so. An SC without
 * the sampler does not list 0x82. Contract: the design notes.
 *
 */

#ifndef _LINUX_SCMI_LC_PUBMON_H
#define _LINUX_SCMI_LC_PUBMON_H

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/scmi_lc.h>
#include <linux/types.h>

#define SCMI_PROTOCOL_LC_PUBMON		0x82

#define SCMI_LC_PUBMON_F_RUNNING	BIT(0)	/* permit read back, samples >= 1 */

struct lc_scmi_pubmon_block {
	u32 flags;		/* SCMI_LC_PUBMON_F_* */
	phys_addr_t addr;	/* the block's non-secure address */
	u32 size;		/* bytes */
	u32 version;		/* the block's own layout version word */
};

/*
 * Called once, in process context, when this boot's SC has answered: at once
 * from lc_scmi_pubmon_watch() if it answered already, else when the lc-pubmon
 * device binds. Never called on an SC that does not list 0x82.
 */
typedef void (*lc_scmi_pubmon_block_fn)(void *ctx, const struct lc_scmi_pubmon_block *blk);

#if IS_ENABLED(CONFIG_LC_SCMI_PUBMON)
int lc_scmi_pubmon_watch(lc_scmi_pubmon_block_fn fn, void *ctx);
void lc_scmi_pubmon_unwatch(void *ctx);
int lc_scmi_pubmon_requery(struct lc_scmi_pubmon_block *blk);
#else
static inline int lc_scmi_pubmon_watch(lc_scmi_pubmon_block_fn fn, void *ctx)
{
	return -ENODEV;
}

static inline void lc_scmi_pubmon_unwatch(void *ctx)
{
}

/* No protocol means no SC to ask twice; the caller falls back accordingly. */
static inline int lc_scmi_pubmon_requery(struct lc_scmi_pubmon_block *blk)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_SCMI_LC_PUBMON_H */
