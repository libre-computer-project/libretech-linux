/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek CONSYS (MT6771 / MT8183-family connectivity subsystem): the
 * interface the core driver (drivers/soc/mediatek/mtk-consys-main.c) gives its
 * Wi-Fi sub-driver. The core owns power, the WMT side and the Wi-Fi host
 * interface (HIF) registers; it adds an auxiliary device "mtk_consys.wifi"
 * when the Wi-Fi side is asked for, and the Wi-Fi driver binds to that.
 */
#ifndef __SOC_MEDIATEK_MTK_CONSYS_H
#define __SOC_MEDIATEK_MTK_CONSYS_H

#include <linux/types.h>

struct auxiliary_device;
struct device_node;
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
 * The consys device's own device tree node (drivers/soc/mediatek/mtk-consys-main.c),
 * for a sub-driver that has to read a board property off it: the Wi-Fi side reads
 * its MAC there (drivers/net/wireless/mediatek/mt6771-wifi/main.c:3581) and the
 * Bluetooth side reads its public address (drivers/bluetooth/btmtkconsys.c).
 * NULL if the device has no node.
 */
struct device_node *mtk_consys_of_node(struct mtk_consys *cs);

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

/* ---- the Bluetooth sub-driver's interface (drivers/bluetooth/btmtkconsys.c) ---- */

/*
 * One HCI frame received on the STP BT task. @pkt is the H4 frame as the chip
 * sent it: its first byte is the HCI packet type, which the STP header does not
 * carry (the header routes on its task nibble, the vendor's core/stp_core.c:2691;
 * the type byte is payload -- btmtkuart.c prepends it on TX at :751 and the h4
 * table strips it on RX at :249-253). Called in task context, may sleep.
 */
typedef void (*mtk_consys_bt_rx)(void *ctx, const u8 *pkt, size_t len);

/*
 * Why a poll pass gave up on a frame. The BTIF pipe has no interrupt in this DT, so a
 * lost byte shows up as a header that does not parse, and there are six ways to fail to
 * parse one; which one fired is the difference between a FIFO overrun, a parser out of
 * step, and a corrupted payload. Indexed into mtk_consys_bt_stats::err.
 */
enum mtk_consys_bt_err {
	MTK_CONSYS_BT_ERR_LEN,	/* the header's 12-bit length exceeds the receive buffer */
	MTK_CONSYS_BT_ERR_MAND,	/* a mand frame whose first byte is not 0x80 */
	MTK_CONSYS_BT_ERR_HBITS,	/* a full-mode header whose bits 7:6 are not 10 */
	MTK_CONSYS_BT_ERR_HCK,	/* the header checksum byte disagrees */
	MTK_CONSYS_BT_ERR_CRC,	/* the frame's CRC16 disagrees with its payload */
	MTK_CONSYS_BT_ERR_LOG,	/* the firmware log channel carried assert/dump */
	MTK_CONSYS_BT_ERR_PART,	/* a frame that stopped arriving half-way */
	MTK_CONSYS_BT_ERR_MAX
};

struct mtk_consys_bt_stats {
	u32 tx;		/* HCI frames put on the BT task */
	u32 rx;		/* task-0 frames handed to the driver */
	u32 bad;	/* task-0 frames dropped for a bad type or length */
	u32 other;	/* frames read and dropped on the STP's other tasks */
	u32 asserted;	/* log frames in which the co-proc reported its own assert */
	u32 err[MTK_CONSYS_BT_ERR_MAX];	/* parse failures, by enum mtk_consys_bt_err */
};

struct mtk_consys *mtk_consys_from_bt(struct auxiliary_device *adev);

/*
 * Bring the BT function up and start receiving on STP task 0. The first call
 * sends WMT FUNC_ON(BT) if the WMT run has not already had it accepted -- the
 * chip drops a frame whose task's function is inactive ("function type = %d is
 * inactive, so no en-queue to rx", core/wmt_core.c). Like btmtkuart_open()
 * (drivers/bluetooth/btmtkuart.c:430), which brings its own function up when an
 * hci_dev opens, this is what hdev->open does; the core then drives HCI itself:
 * hci_dev_open_sync() calls hdev->open, then hci_dev_init_sync()
 * (net/bluetooth/hci_sync.c:5560) runs the init ladder, whose first stage
 * hci_init0_sync() sends HCI_Reset (:4029) and Read Local Version Information
 * (:3999) over hdev->send. No frame need be sent from here.
 *
 * BTIF has no interrupt in this DT (the consys node takes btif@1100c000 as a
 * register window and names no IRQ for it), so receive is a poll of the RX FIFO
 * on a work queue; the btif clock is held only while the function is open.
 */
int mtk_consys_bt_open(struct mtk_consys *cs, mtk_consys_bt_rx rx, void *ctx);
void mtk_consys_bt_close(struct mtk_consys *cs);

/* one HCI frame (type byte included) on the BT task; -E2BIG past the STP MTU */
int mtk_consys_bt_tx(struct mtk_consys *cs, const void *pkt, size_t len);
void mtk_consys_bt_stats(struct mtk_consys *cs, struct mtk_consys_bt_stats *st);

#endif /* __SOC_MEDIATEK_MTK_CONSYS_H */
