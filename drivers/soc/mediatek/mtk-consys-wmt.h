/* SPDX-License-Identifier: GPL-2.0-only */
/* The CONSYS WMT run order over a polled BTIF window (mtk-consys-wmt.c) */
#ifndef __MTK_CONSYS_WMT_H
#define __MTK_CONSYS_WMT_H

struct device;

/* versions, STP full mode, DLM, MCU clock, both ROM patches (firmware loader) */
int mtk_consys_wmt_m1(struct device *dev, void __iomem *btif);

#endif
