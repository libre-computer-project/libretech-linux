/* SPDX-License-Identifier: GPL-2.0-only */
/*
 *  linux/drivers/mmc/core/host.h
 *
 *  Copyright (C) 2003 Russell King, All Rights Reserved.
 *  Copyright 2007 Pierre Ossman
 */
#ifndef _MMC_CORE_HOST_H
#define _MMC_CORE_HOST_H

#include <linux/mmc/host.h>

int mmc_register_host_class(void);
void mmc_unregister_host_class(void);

#ifdef CONFIG_DEBUG_FS
/* Platform-agnostic eye-scan facility (drivers/mmc/core/eye.c) */
void mmc_add_eye_debugfs(struct mmc_host *host, struct dentry *root);
#else
static inline void mmc_add_eye_debugfs(struct mmc_host *host,
				       struct dentry *root) { }
#endif

/*
 * A re-tune or card reset that starts with more than this many data-CRC errors
 * accrued at the current bus speed is treated as a persistent storm, driving
 * the ->crc_downgrade ladder.
 */
#define MMC_CRC_STORM_LIMIT	32

/*
 * A data phase that stalls at a tuned bus speed (no DTO, no CRC, the transfer
 * never finishes and the host times it out) is a worse symptom of the same
 * marginal link than a CRC error: the block layer cannot retry it in place, it
 * resets and re-initialises the card, after the third stall of a request at
 * the latest (measured on the RK3328: stalls at counts 9, 17, 25, then the
 * reset), and the count must cross MMC_CRC_STORM_LIMIT by then for
 * mmc_sd_hw_reset() to step the ladder. So each stall counts as just over half
 * the limit: the second one is enough.
 */
#define MMC_DATA_STALL_WEIGHT	(MMC_CRC_STORM_LIMIT / 2 + 1)

void mmc_retune_enable(struct mmc_host *host);
void mmc_retune_disable(struct mmc_host *host);
void mmc_retune_hold(struct mmc_host *host);
void mmc_retune_release(struct mmc_host *host);
int mmc_retune(struct mmc_host *host);
void mmc_retune_pause(struct mmc_host *host);
void mmc_retune_unpause(struct mmc_host *host);

static inline void mmc_retune_clear(struct mmc_host *host)
{
	host->retune_now = 0;
	host->need_retune = 0;
}

static inline void mmc_retune_hold_now(struct mmc_host *host)
{
	host->retune_now = 0;
	host->hold_retune += 1;
}

static inline void mmc_retune_recheck(struct mmc_host *host)
{
	if (host->hold_retune <= 1)
		host->retune_now = 1;
}

static inline int mmc_host_can_cmd23(struct mmc_host *host)
{
	return host->caps & MMC_CAP_CMD23;
}

static inline bool mmc_host_can_done_complete(struct mmc_host *host)
{
	return host->caps & MMC_CAP_DONE_COMPLETE;
}

static inline int mmc_host_can_access_boot(struct mmc_host *host)
{
	return !(host->caps2 & MMC_CAP2_BOOTPART_NOACC);
}

static inline int mmc_host_can_uhs(struct mmc_host *host)
{
	return !host->sd_uhs_disabled &&
	       host->caps &
		(MMC_CAP_UHS_SDR12 | MMC_CAP_UHS_SDR25 |
		 MMC_CAP_UHS_SDR50 | MMC_CAP_UHS_SDR104 |
		 MMC_CAP_UHS_DDR50) &&
	       host->caps & MMC_CAP_4_BIT_DATA;
}

static inline bool mmc_card_hs200(struct mmc_card *card)
{
	return card->host->ios.timing == MMC_TIMING_MMC_HS200;
}

static inline bool mmc_card_ddr52(struct mmc_card *card)
{
	return card->host->ios.timing == MMC_TIMING_MMC_DDR52;
}

static inline bool mmc_card_hs400(struct mmc_card *card)
{
	return card->host->ios.timing == MMC_TIMING_MMC_HS400;
}

static inline bool mmc_card_hs400es(struct mmc_card *card)
{
	return card->host->ios.enhanced_strobe;
}

static inline bool mmc_card_sd_express(struct mmc_host *host)
{
	return host->ios.timing == MMC_TIMING_SD_EXP ||
		host->ios.timing == MMC_TIMING_SD_EXP_1_2V;
}

#endif

