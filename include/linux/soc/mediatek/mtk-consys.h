/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek CONSYS (MT6771 / MT8183-family connectivity subsystem): the
 * interface the core driver (drivers/soc/mediatek/mtk-consys.c) gives its
 * Wi-Fi sub-driver. The core owns power, the WMT side and the Wi-Fi host
 * interface (HIF) registers; it adds an auxiliary device "mtk_consys.wifi"
 * when the Wi-Fi side is asked for, and the Wi-Fi driver binds to that.
 */
#ifndef __SOC_MEDIATEK_MTK_CONSYS_H
#define __SOC_MEDIATEK_MTK_CONSYS_H

#include <linux/types.h>

struct auxiliary_device;
struct device;
struct firmware;
struct mtk_consys;

/*
 * A CONSYS firmware file by its stock name (e.g. "WIFI_RAM_CODE_6759"):
 * firmware-libre-computer's mediatek/mt8183/<base>-libre-computer.bin first,
 * then the stock name. @direct: no user-helper fallback for the stock name
 * (request_firmware_direct()), for a file that may be absent.
 */
#define MTK_CONSYS_FW_PKG(base)	"mediatek/mt8183/" base "-libre-computer.bin"
int mtk_consys_request_firmware(const struct firmware **fw, const char *name,
				struct device *dev, bool direct);

/* the size of the buffer mtk_consys_wifi_rx() reads into */
#define MTK_CONSYS_WIFI_RX_BUF		4096

/* the RX packet types (gen3 include/nic/nic_rx.h) */
#define MTK_CONSYS_RX_PKT_SW_EVENT	0xe000
#define MTK_CONSYS_RX_PKT_SW_BITMAP	0xe00f
#define MTK_CONSYS_RX_PKT_SW_FRAME	0xe001

struct mtk_consys *mtk_consys_from_wifi(struct auxiliary_device *adev);

/*
 * Load the Wi-Fi RAM code and wait for its ready bit, then run the gen3
 * wlanAdapterStart() queries (NIC capability, basic config). Needs the WMT
 * power-on and ROM patches done over BTIF first.
 */
int mtk_consys_wifi_start(struct mtk_consys *cs);
int mtk_consys_wifi_init(struct mtk_consys *cs);

/*
 * Send one normal Wi-Fi command (WIFI_CMD_T + payload) out of the command
 * queue; returns its sequence number (>= 0) or a negative errno.
 */
int mtk_consys_wifi_cmd(struct mtk_consys *cs, u8 cid, bool set,
			const void *payload, u32 len);

/*
 * One TX packet (TX descriptor + frame, built by the caller) on traffic class
 * @tc, once its host-side credit allows (gen3 nicTxAcquireResource()); -EBUSY
 * if no credit came back in time. TC4 is the MCU queue (management, 802.1X).
 */
#define MTK_CONSYS_TC_DATA_BE	1
#define MTK_CONSYS_TC_MCU	4
int mtk_consys_wifi_tx(struct mtk_consys *cs, u32 tc, const void *buf, u32 len);

struct mtk_consys_tx_stats {
	u16 free[6];		/* pages free per TC */
	u32 done_ints, released, over, waits, timeouts;
};
void mtk_consys_wifi_tx_stats(struct mtk_consys *cs, struct mtk_consys_tx_stats *st);

/*
 * Poll the RX ports for up to @ms: returns the packet length (its first bytes
 * are the RX descriptor / event header) and the port it came from, 0 if none,
 * or a negative errno. @buf holds MTK_CONSYS_WIFI_RX_BUF bytes.
 */
int mtk_consys_wifi_rx(struct mtk_consys *cs, void *buf, u32 ms, u32 *port);

void mtk_consys_wifi_dump(struct mtk_consys *cs, const char *when);

/* the NIC capability reply's "5 GHz disabled by hardware" byte (after init) */
bool mtk_consys_wifi_hw_5g_disabled(struct mtk_consys *cs);

/*
 * The Wi-Fi HIF interrupt. start requests it and calls @notify once; each
 * interrupt masks the HIF and calls @notify (thread context, may sleep). The
 * caller drains the RX ports with mtk_consys_wifi_rx(..., 0, ...) and then
 * calls rearm, which returns -EAGAIN (still masked) if a packet is waiting,
 * else unmasks. start returns -ENXIO if the node has no Wi-Fi interrupt.
 */
int mtk_consys_wifi_irq_start(struct mtk_consys *cs, void (*notify)(void *ctx),
			      void *ctx);
int mtk_consys_wifi_irq_rearm(struct mtk_consys *cs);
void mtk_consys_wifi_irq_stop(struct mtk_consys *cs);

#endif /* __SOC_MEDIATEK_MTK_CONSYS_H */
