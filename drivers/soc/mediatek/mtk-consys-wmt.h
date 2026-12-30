/* SPDX-License-Identifier: GPL-2.0-only */
/* The CONSYS WMT run order over a polled BTIF window (mtk-consys-wmt.c) */
#ifndef __MTK_CONSYS_WMT_H
#define __MTK_CONSYS_WMT_H

#include <linux/types.h>
#include <linux/soc/mediatek/mtk-consys.h>

struct device;
struct clk;

/*
 * The STP link on the BTIF byte pipe. One per consys device: allocated before the
 * WMT run, kept afterwards, because the Bluetooth pump reads this same pipe after
 * probe (mtk_consys_bt_start()). Freed by mtk_consys_stp_free() at remove.
 */
struct stp;

struct stp *mtk_consys_stp_alloc(struct device *dev, void __iomem *btif, struct clk *clk);
void mtk_consys_stp_free(struct stp *s);

/*
 * Versions, STP full mode, DLM, MCU clock, both ROM patches. The return is
 * that patch stage. When @bt_ret is non-NULL, FUNC_ON(BT) is stored there
 * and does not affect the return: 0 if it was not run or it succeeded.
 */
int mtk_consys_wmt_m1(struct stp *s, int *bt_ret);

/*
 * The BT function and the HCI byte pipe on STP task 0, behind mtk_consys's
 * exported wrappers (include/linux/soc/mediatek/mtk-consys.h).
 */
int mtk_consys_bt_start(struct stp *s, mtk_consys_bt_rx rx, void *ctx);
void mtk_consys_bt_stop(struct stp *s);
int mtk_consys_bt_write(struct stp *s, const void *pkt, size_t len);
void mtk_consys_stp_stats(struct stp *s, struct mtk_consys_bt_stats *st);

#endif
