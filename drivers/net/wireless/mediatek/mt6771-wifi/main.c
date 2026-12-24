// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6771 / MT8183-family CONSYS Wi-Fi (MT6631 radio, gen3 firmware
 * WIFI_RAM_CODE_6759): a cfg80211 FullMAC station interface.
 *
 * The CONSYS core (drivers/soc/mediatek/mtk-consys.c) powers the block, owns
 * the Wi-Fi host interface and adds the auxiliary device "mtk_consys.wifi";
 * this driver binds to it. Its probe loads the RAM code and runs the gen3
 * start-up queries through the core, then registers a wiphy and a wlan netdev.
 *
 * What is here (milestones M3d-M3e of the MT6771 CONSYS plan):
 *
 * - The scan. The gen3 driver reaches its first scan with the AIS BSS
 *   activation, which is where the firmware first learns the station address
 *   (nicActivateNetwork(), nic/nic.c), then CMD_ID_SCAN_REQ_V2 carrying
 *   struct _CMD_SCAN_REQ_V3_T, version 4 (scnSendScanReqV3(),
 *   mgmt/scan_fsm.c); beacons and probe responses come back as RX frames,
 *   then EVENT_ID_SCAN_DONE. Each frame is handed to cfg80211 with
 *   cfg80211_inform_bss_frame(), as FullMAC drivers do (brcmfmac
 *   brcmf_inform_single_bss()).
 * - RX by interrupt. The core's HIF interrupt wakes an ordered work item that
 *   drains the RX ports and dispatches each packet, then rearms the
 *   interrupt (the gen3 HIF thread: HifAhbISR() -> wlanIST() ->
 *   nicEnableInterrupt()). With no interrupt (use_irq=0, or none in the DT)
 *   the work item polls every 10 ms while a scan runs.
 * - Both bands. 5 GHz is offered when the firmware does not report it
 *   disabled and the NVRAM record enables it (wlanLoadManufactureData():
 *   ucEnable5GBand && ucSupport5GBand && !ucHw5GBandDisabled).
 * - The station address: a "local-mac-address" / "mac-address" on the CONSYS
 *   node (set by a bootloader), else the NVRAM record's aucMacAddress, else a
 *   random locally administered address. The NVRAM record is the stock
 *   nvdata file APCFG/APRDEB/WIFI (WIFI_CFG_PARAM_STRUCT, 1024 bytes plus a
 *   2-byte tail), which stock userspace writes into the driver through
 *   /dev/wmtWifi ("WR-BUF:NVRAM", wlan/adaptor/wmt_cdev_wifi.c); here it is
 *   asked for through the firmware loader as NVRAM_NAME, as brcmfmac loads
 *   its board NVRAM. The address is never logged.
 *
 * Command ids and structure layouts are from the vendor GPL gen3 source
 * (android_kernel_modules_oppo_mt6771, wlan/core/gen3: include/nic_cmd_event.h,
 * include/mgmt/scan.h, include/nic/nic_rx.h, include/CFG_Wifi_File.h).
 *
 * Not here yet: association, the data path (TX/RX of data frames), power
 * save, and the rest of the NVRAM (TX power, country code).
 */

#include <linux/auxiliary_bus.h>
#include <linux/ctype.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/of_net.h>
#include <linux/rtnetlink.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <net/cfg80211.h>

static bool use_irq = true;
module_param(use_irq, bool, 0444);
MODULE_PARM_DESC(use_irq, "drive RX from the HIF interrupt (else poll during scans)");

/* include/nic_cmd_event.h (MT6631) */
#define CMD_ID_SCAN_REQ_V2		0x03
#define CMD_ID_BSS_ACTIVATE_CTRL	0x11
#define EVENT_ID_SCAN_DONE		0x0d
#define EVENT_ID_DEBUG_MSG		0x27

/* CMD_BSS_ACTIVATE_CTRL */
#define BSS_ACTIVATE_LEN		12

/*
 * struct _CMD_SCAN_REQ_V3_T, sent up to aucIE (OFFSET_OF(..., aucIE) + 0):
 * 8 header bytes, arSSID[CFG_SCAN_SSID_MAX_NUM = 10] of PARAM_SSID_T
 * {u32 len, u8 ssid[32]}, then the timing, BSSID, random MAC, function mask,
 * channel type and list (MAXIMUM_OPERATION_CHANNEL_LIST = 54), u2IELen.
 */
#define SCAN_REQ_LEN			502
#define SCAN_SEQ			0
#define SCAN_BSS_INDEX			1
#define SCAN_TYPE			2
#define SCAN_SSID_TYPE			3
#define SCAN_STRUCT_VERSION		7
#define SCAN_SSID(i)			(8 + 36 * (i))
#define SCAN_SSID_MAX			10
#define SCAN_MIN_DWELL			370
#define SCAN_DWELL			372
#define SCAN_BSSID			376
#define SCAN_CHANNEL_TYPE		389
#define SCAN_CHANNEL_NUM		390
#define SCAN_CHANNEL(i)			(391 + 2 * (i))
#define SCAN_CHANNEL_MAX		54

#define CMD_SCAN_REQ_VER_4		4
#define SCAN_TYPE_PASSIVE_SCAN		0	/* include/mgmt/scan.h */
#define SCAN_TYPE_ACTIVE_SCAN		1
#define SCAN_REQ_SSID_WILDCARD		BIT(0)
#define SCAN_REQ_SSID_SPECIFIED		BIT(2)
#define SCAN_CHANNEL_SPECIFIED		4
#define BAND_2G4			1	/* ENUM_BAND_T, include/nic/wlan_def.h */
#define BAND_5G				2

#define SCAN_DWELL_MS			120	/* above a 102.4 ms beacon interval */
#define SCAN_TIMEOUT_MS			15000

/* HW_MAC_RX_DESC_T (include/nic/nic_rx.h) */
#define RXD_LEN				16
#define RXD_GROUP_VLD(w)		(((w) >> 9) & 0xf)
#define RXD_CHANNEL			5	/* ucChanFreq */
#define RXD_STATUS			6
#define RXD_HEADER_OFFSET		BIT(6)
#define RX_STATUS_PKT_TYPE_RX_DATA	2
#define HW_CHNL_NUM_MAX_2G4		14	/* include/nic/hif_rx.h */

/* WIFI_CFG_PARAM_STRUCT (include/CFG_Wifi_File.h, CFG_SUPPORT_NVRAM_5G) */
#define NVRAM_NAME			"mt6771_wifi_nvram.bin"
#define NVRAM_LEN			1024	/* EXTEND_NVRAM_SIZE */
#define NVRAM_MAC			4	/* aucMacAddress[6] */
#define NVRAM_SUPPORT_5G		197	/* ucSupport5GBand */
#define NVRAM_ENABLE_5G			262	/* ucEnable5GBand */

/*
 * M3f-b/c: channel privilege and one management frame from the host
 * (include/nic_cmd_event.h CMD_CH_PRIVILEGE_T / EVENT_CH_PRIVILEGE_T /
 * EVENT_TX_DONE_T; mgmt/cnm.c cnmChMngrRequestPrivilege(); nic/nic_tx.c
 * nicTxComposeDesc() and include/nic/nic_tx.h HW_MAC_TX_DESC_T).
 */
#define CMD_ID_CH_PRIVILEGE		0x1c
#define EVENT_ID_TX_DONE		0x0f
#define EVENT_ID_CH_PRIVILEGE		0x10
#define CH_PRIV_LEN			16
#define CMD_CH_ACTION_REQ		0
#define CMD_CH_ACTION_ABORT		1
#define EVENT_CH_STATUS_GRANT		0
#define CH_REQ_TYPE_JOIN		0
#define AIS_JOIN_CH_REQUEST_INTERVAL	2000	/* ms, include/mgmt/ais_fsm.h */
#define TXD_LONG_LEN			28	/* NIC_TX_DESC_LONG_FORMAT_LENGTH */
#define TXD_PORT_MCU			BIT(7)
#define TXD_QUEUE(q)			((q) << 3)
#define MCU_Q1_INDEX			1
#define TXD_LONG_FORMAT			BIT(7)
#define TXD_HDR_FORMAT_802_11		(2 << 5)	/* HEADER_FORMAT_802_11_NORMAL_MODE */
#define TXD_NO_ACK			BIT(3)
#define TXD_BMC				BIT(2)
#define TXD_FIXED_RATE			BIT(7)
#define TXD_REMAINING_TX_COUNT(n)	((n) << 11)
#define TXD_TXS_TO_MCU			BIT(1)
#define RATE_CCK_1M_LONG		0x00	/* include/nic/wlan_def.h */
#define RATE_OFDM_6M			0x4b
#define OWN_MAC_INDEX			1	/* as mt6771_bss_activate() */
#define BMC_WLAN_INDEX			0
#define TXT_PID				0x21

/*
 * The join (the gen3 driver's
 * include/nic_cmd_event.h CMD_UPDATE_STA_RECORD_T, CMD_SET_BSS_INFO,
 * CMD_INDICATE_PM_BSS_CONNECTED_T; mgmt/cnm_mem.c, ais_fsm.c, saa_fsm.c,
 * auth.c, assoc.c, nic/nic.c) and the data path (nic/nic_tx.c, nic/nic_rx.c).
 */
#define CMD_ID_SET_BSS_INFO		0x12
#define CMD_ID_UPDATE_STA_RECORD	0x13
#define CMD_ID_REMOVE_STA_RECORD	0x14	/* CMD_REMOVE_STA_RECORD_T */
#define REMOVE_STA_REC_LEN		4	/* ucActionType, ucStaIndex, ucBssIndex, reserved */
#define CMD_ID_INDICATE_PM_BSS_CONNECTED 0x16
#define STA_REC_LEN			124
#define BSS_INFO_LEN			88
#define PM_BSS_CONNECTED_LEN		12
#define STA_TYPE_LEGACY_AP		0x41
#define STA_STATE_1			0
#define STA_STATE_3			2
#define AP_STA_INDEX			0
#define AP_WLAN_INDEX			1	/* first free WTBL entry after the BSS's BMC 0 */
#define AP_BMC_WLAN_INDEX		2
#define RTS_POLICY_LEGACY		3
#define PHY_TYPE_SET_HR_DSSS		0x01
#define PHY_TYPE_SET_ERP		0x02
#define PHY_TYPE_SET_OFDM		0x04
#define PHY_TYPE_ERP_INDEX		1
#define PHY_TYPE_OFDM_INDEX		2
#define MEDIA_STATE_CONNECTED		0
#define MEDIA_STATE_DISCONNECTED	1
#define AUTH_MODE_OPEN_M1		0	/* AUTH_MODE_OPEN 1, sent minus 1 */
#define AUTH_MODE_WPA2_PSK_M1		7	/* AUTH_MODE_WPA2_PSK 8, sent minus 1 */
#define ENC_DISABLED			1
#define ENC3_ENABLED			6	/* CCMP */
#define STA_REC_NONE			0xfe
#define TXD_ETHERNET_II			BIT(4)	/* with header format 0 (802.3) */
#define MAC_TXQ_AC1_INDEX		1
#define TXD_PROTECTED_FRAME		BIT(7)	/* byte 6, include/nic/nic_tx.h */
#define CMD_ID_ADD_REMOVE_KEY		0x07
#define KEY_CMD_LEN			64	/* CMD_802_11_KEY */
#define CIPHER_SUITE_CCMP		4	/* include/nic/nic_rx.h */
#define EAPOL_DONE_MS			1000
#define CONN_FRAME_MS			1000	/* auth / assoc response wait */
#define LISTEN_INTERVAL			10

#define RX_BUDGET			64	/* packets per work run */
#define RX_POLL_MS			10

struct mt6771_wifi {
	struct mtk_consys *cs;
	struct device *dev;
	struct wiphy *wiphy;
	struct wireless_dev wdev;
	struct net_device *ndev;
	struct ieee80211_supported_band band2;
	struct ieee80211_supported_band band5;
	struct ieee80211_channel channels2[14];
	struct ieee80211_channel channels5[25];
	u8 addr[ETH_ALEN];
	bool irq;

	struct workqueue_struct *wq;	/* ordered: one RX drain at a time */
	struct work_struct rx_work;
	struct delayed_work poll_work;
	u8 *rx;
	u32 notifies;			/* interrupt wakes */
	u32 rearms;
	u32 empty_wakes;		/* wakes that found no packet */

	struct mutex lock;		/* scan_req, bss_active */
	struct work_struct scan_work;
	struct cfg80211_scan_request *scan_req;
	bool scan_abort;
	bool bss_active;
	u8 scan_seq;

	/* the scan in flight: written by rx_work, read after scan_wq wakes */
	wait_queue_head_t scan_wq;
	bool scanning;
	bool scan_done;
	u8 done_channels;
	u32 done_beacons;
	u32 frames, informed, events, other, stray;
	u32 per_band[NUM_NL80211_BANDS];

	/* M3f-b/c test: channel grant, one probe request, its TX done; under tx_lock */
	struct mutex tx_lock;
	wait_queue_head_t tx_wq;
	bool txt_active;
	u8 ch_token;
	bool ch_got;
	u8 ch_status, ch_channel;
	u32 ch_grant_ms;
	u8 txt_pid;
	bool txd_got;
	u8 txd_status, txd_count, txd_wlan;
	u16 txd_rate;
	u32 txt_frames, txt_resp_to_us, txt_resp_other;

	/* M3f-d/e: the station link, under conn_lock (rx_work reads the flags) */
	struct mutex conn_lock;
	struct work_struct conn_work;
	wait_queue_head_t conn_wq;
	struct cfg80211_connect_params *sme;	/* copied for conn_work */
	u8 *sme_ie;
	size_t sme_ie_len;
	bool connecting, connected;
	u8 bssid[ETH_ALEN];
	u8 ssid[IEEE80211_MAX_SSID_LEN];
	u8 ssid_len;
	u8 chan;
	enum nl80211_band band;
	u16 op_rates, basic_rates, fixed_rate, beacon_int, cap;
	u8 dtim;
	bool privacy;
	u16 aid;
	/* frames from the AP while joining, set by rx_work */
	bool auth_got, assoc_got;
	u16 auth_status, assoc_status, assoc_aid;
	u8 *assoc_resp_ie;
	size_t assoc_resp_ie_len;
	u8 *assoc_req;		/* the assoc request body as sent (for connect_result) */
	size_t assoc_req_len;

	/* TX of data and 802.1X frames: queued by ndo_start_xmit, sent by tx_work */
	struct workqueue_struct *txq_wq;
	struct work_struct tx_work;
	struct sk_buff_head txq;
	u8 tx_pid;
	u32 rx_data, rx_data_raw, rx_eapol, tx_eapol, tx_data, tx_fail;

	/* M3f-f: keys; the PTK waits for the last 802.1X frame's TX done */
	u8 eapol_pid;
	bool eapol_done;
	bool ptk_installed, gtk_installed;
};

#define CHAN2G(n) {							\
	.band = NL80211_BAND_2GHZ,					\
	.center_freq = (n) == 14 ? 2484 : 2407 + 5 * (n),		\
	.hw_value = (n),						\
	.max_power = 20,						\
}

#define CHAN5G(n) {							\
	.band = NL80211_BAND_5GHZ,					\
	.center_freq = 5000 + 5 * (n),					\
	.hw_value = (n),						\
	.max_power = 20,						\
}

static const struct ieee80211_channel mt6771_channels_2ghz[14] = {
	CHAN2G(1), CHAN2G(2), CHAN2G(3), CHAN2G(4), CHAN2G(5), CHAN2G(6),
	CHAN2G(7), CHAN2G(8), CHAN2G(9), CHAN2G(10), CHAN2G(11), CHAN2G(12),
	CHAN2G(13), CHAN2G(14),
};

/* UNII-1, UNII-2, UNII-2e, UNII-3; cfg80211's regulatory rules gate their use */
static const struct ieee80211_channel mt6771_channels_5ghz[25] = {
	CHAN5G(36), CHAN5G(40), CHAN5G(44), CHAN5G(48),
	CHAN5G(52), CHAN5G(56), CHAN5G(60), CHAN5G(64),
	CHAN5G(100), CHAN5G(104), CHAN5G(108), CHAN5G(112), CHAN5G(116),
	CHAN5G(120), CHAN5G(124), CHAN5G(128), CHAN5G(132), CHAN5G(136),
	CHAN5G(140), CHAN5G(144),
	CHAN5G(149), CHAN5G(153), CHAN5G(157), CHAN5G(161), CHAN5G(165),
};

static struct ieee80211_rate mt6771_rates[] = {
	{ .bitrate = 10, .hw_value = 0 },
	{ .bitrate = 20, .hw_value = 1, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 55, .hw_value = 2, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 110, .hw_value = 3, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 60, .hw_value = 4 },
	{ .bitrate = 90, .hw_value = 5 },
	{ .bitrate = 120, .hw_value = 6 },
	{ .bitrate = 180, .hw_value = 7 },
	{ .bitrate = 240, .hw_value = 8 },
	{ .bitrate = 360, .hw_value = 9 },
	{ .bitrate = 480, .hw_value = 10 },
	{ .bitrate = 540, .hw_value = 11 },
};

#define RATES_OFDM	(mt6771_rates + 4)
#define N_RATES_OFDM	(ARRAY_SIZE(mt6771_rates) - 4)

/*
 * The firmware's debug text can carry the station address (its
 * bssActivateCtrl line echoes it): mask every xx:xx:xx:xx:xx:xx.
 */
static void mt6771_mask_addrs(char *s, int n)
{
	int i, j;

	for (i = 0; i + 17 <= n; i++) {
		for (j = 0; j < 17; j++)
			if (j % 3 == 2 ? s[i + j] != ':' : !isxdigit(s[i + j]))
				break;
		if (j < 17)
			continue;
		for (j = 0; j < 17; j++)
			if (j % 3 != 2)
				s[i + j] = 'x';
		i += 16;
	}
}

static void mt6771_log_event(struct mt6771_wifi *wf, const char *what,
			     const u8 *b, int len)
{
	char text[256];
	int n;

	if (b[4] == EVENT_ID_DEBUG_MSG && len >= 20) {
		n = min3((int)get_unaligned_le16(b + 16), len - 20,
			 (int)sizeof(text));
		memcpy(text, b + 20, n);
		mt6771_mask_addrs(text, n);
		dev_info(wf->dev, "%s: firmware debug msg id %u type %u value 0x%08x: %.*s\n",
			 what, get_unaligned_le16(b + 8), b[10],
			 get_unaligned_le32(b + 12), n, text);
	} else
		dev_dbg(wf->dev, "%s: event 0x%02x seq %u, %d B\n", what, b[4],
			b[5], len);
}

/*
 * nicActivateNetwork() / nicDeactivateNetwork(): BSS 0 (AIS), own-MAC index 1,
 * BMC WTBL index 0
 */
static int mt6771_bss_ctrl(struct mt6771_wifi *wf, bool active)
{
	u8 c[BSS_ACTIVATE_LEN] = { };
	int ret;

	c[0] = 0;	/* ucBssIndex */
	c[1] = active;	/* ucActive */
	c[2] = 0;	/* NETWORK_TYPE_AIS */
	c[3] = 1;	/* ucOwnMacAddrIndex */
	ether_addr_copy(c + 4, wf->addr);
	c[10] = 0;	/* ucBMCWlanIndex */
	ret = mtk_consys_wifi_cmd(wf->cs, CMD_ID_BSS_ACTIVATE_CTRL, true, c,
				  sizeof(c));
	if (ret < 0)
		return ret;
	dev_info(wf->dev, "BSS_ACTIVATE_CTRL %s sent (seq %d)\n",
		 active ? "active" : "inactive", ret);
	return 0;
}

static int mt6771_bss_activate(struct mt6771_wifi *wf)
{
	return mt6771_bss_ctrl(wf, true);
}

/*
 * One beacon / probe response as nicRxFillRFB() lays it out: the RX
 * descriptor, groups 4, 1, 2, 3 by their valid bits, 2 pad bytes if the
 * header-offset bit is set, then the 802.11 frame. Group 3 (RX vector)
 * carries the RCPI, dBm = RCPI / 2 - 110. The band follows the channel
 * number (HAL_RX_STATUS_GET_RF_BAND(): 2.4 GHz up to 14).
 */
static bool mt6771_inform(struct mt6771_wifi *wf, const u8 *b, u32 len)
{
	u32 grp = RXD_GROUP_VLD(get_unaligned_le16(b + 2)), off = RXD_LEN;
	u32 flen = min_t(u32, get_unaligned_le16(b), len);
	enum nl80211_band band;
	struct ieee80211_channel *chan;
	struct cfg80211_bss *bss;
	struct ieee80211_mgmt *mgmt;
	s32 signal = -100 * 100;
	u32 rcpi;

	if (grp & BIT(3))
		off += 16;
	if (grp & BIT(0))
		off += 16;
	if (grp & BIT(1))
		off += 8;
	if (grp & BIT(2)) {
		rcpi = (get_unaligned_le32(b + off + 8) >> 8) & 0xff;
		signal = (s32)rcpi * 50 - 11000;	/* mBm */
		off += 24;
	}
	if (b[RXD_STATUS] & RXD_HEADER_OFFSET)
		off += 2;
	if (off + offsetof(struct ieee80211_mgmt, u.beacon.variable) > flen)
		return false;
	mgmt = (struct ieee80211_mgmt *)(b + off);
	if (!ieee80211_is_beacon(mgmt->frame_control) &&
	    !ieee80211_is_probe_resp(mgmt->frame_control))
		return false;
	band = b[RXD_CHANNEL] <= HW_CHNL_NUM_MAX_2G4 ? NL80211_BAND_2GHZ :
						       NL80211_BAND_5GHZ;
	chan = ieee80211_get_channel(wf->wiphy,
				     ieee80211_channel_to_frequency(b[RXD_CHANNEL], band));
	if (!chan)
		return false;
	bss = cfg80211_inform_bss_frame(wf->wiphy, chan, mgmt, flen - off,
					signal, GFP_KERNEL);
	if (!bss)
		return false;
	cfg80211_put_bss(wf->wiphy, bss);
	wf->per_band[band]++;
	return true;
}

/* the 802.11 header's offset in an RX packet (nicRxFillRFB()), as mt6771_inform() */
static u32 mt6771_rx_hdr_off(const u8 *b)
{
	u32 grp = RXD_GROUP_VLD(get_unaligned_le16(b + 2)), off = RXD_LEN;

	if (grp & BIT(3))
		off += 16;
	if (grp & BIT(0))
		off += 16;
	if (grp & BIT(1))
		off += 8;
	if (grp & BIT(2))
		off += 24;
	if (b[RXD_STATUS] & RXD_HEADER_OFFSET)
		off += 2;
	return off;
}

/* the M3f-b/c test's events: the channel grant and the probe request's TX done */
static bool mt6771_txt_event(struct mt6771_wifi *wf, const u8 *b, u32 len)
{
	const u8 *e = b + 8;

	if (!READ_ONCE(wf->txt_active))
		return false;
	if (b[4] == EVENT_ID_CH_PRIVILEGE && len >= 8 + CH_PRIV_LEN) {
		dev_info(wf->dev, "txtest: CH_PRIVILEGE event: bss %u token %u status %u ch %u sco %u band %u width %u type %u grant %u ms\n",
			 e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[9],
			 get_unaligned_le32(e + 12));
		if (e[1] == wf->ch_token) {
			wf->ch_status = e[2];
			wf->ch_channel = e[3];
			wf->ch_grant_ms = get_unaligned_le32(e + 12);
			WRITE_ONCE(wf->ch_got, true);
			wake_up(&wf->tx_wq);
		}
		return true;
	}
	if (b[4] == EVENT_ID_TX_DONE && len >= 8 + 8) {
		dev_info(wf->dev, "txtest: TX_DONE event: pid 0x%02x status %u sn %u wlan %u count %u rate 0x%04x flag 0x%02x\n",
			 e[0], e[1], get_unaligned_le16(e + 2), e[4], e[5],
			 get_unaligned_le16(e + 6), len >= 8 + 9 ? e[8] : 0);
		if (e[0] == wf->txt_pid) {
			wf->txd_status = e[1];
			wf->txd_wlan = e[4];
			wf->txd_count = e[5];
			wf->txd_rate = get_unaligned_le16(e + 6);
			WRITE_ONCE(wf->txd_got, true);
			wake_up(&wf->tx_wq);
		}
		return true;
	}
	return false;
}

/* a frame outside a scan, while the test runs: count probe responses to us */
static bool mt6771_txt_frame(struct mt6771_wifi *wf, const u8 *b, u32 len)
{
	u32 flen = min_t(u32, get_unaligned_le16(b), len), off;
	const struct ieee80211_mgmt *m;

	if (!READ_ONCE(wf->txt_active))
		return false;
	wf->txt_frames++;
	off = mt6771_rx_hdr_off(b);
	if (off + 24 > flen)
		return true;
	m = (const struct ieee80211_mgmt *)(b + off);
	if (ieee80211_is_probe_resp(m->frame_control)) {
		if (ether_addr_equal(m->da, wf->addr))
			wf->txt_resp_to_us++;
		else
			wf->txt_resp_other++;
		mt6771_inform(wf, b, len);
	}
	return true;
}

static int mt6771_ch_privilege(struct mt6771_wifi *wf, u8 action, u8 ch,
			       enum nl80211_band band)
{
	u8 c[CH_PRIV_LEN] = { };

	c[0] = 0;			/* ucBssIndex: AIS */
	c[1] = wf->ch_token;
	c[2] = action;
	c[3] = ch;
	c[4] = 0;			/* CHNL_EXT_SCN */
	c[5] = band == NL80211_BAND_5GHZ ? BAND_5G : BAND_2G4;
	c[6] = 0;			/* CW_20_40MHZ */
	c[9] = CH_REQ_TYPE_JOIN;
	put_unaligned_le32(AIS_JOIN_CH_REQUEST_INTERVAL, c + 12);
	return mtk_consys_wifi_cmd(wf->cs, CMD_ID_CH_PRIVILEGE, true, c, sizeof(c));
}

/*
 * One broadcast probe request (wildcard SSID, the basic rates) on TC4, as
 * nicTxComposeDesc() lays out a BMC management frame: long format, 802.11
 * header of 12 words, MCU port queue 1, the BSS's BMC WTBL entry, no ACK,
 * fixed lowest rate in the descriptor (nicTxSetPktLowestFixedRate()), PID with
 * the TX status to the MCU so the firmware answers EVENT_ID_TX_DONE.
 */
static int mt6771_tx_probe_req(struct mt6771_wifi *wf, enum nl80211_band band)
{
	static const u8 rates2[] = { 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24 };
	static const u8 rates5[] = { 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c };
	u8 pkt[TXD_LONG_LEN + 24 + 2 + 2 + 8] = { };
	u8 *d = pkt, *h = pkt + TXD_LONG_LEN, *ie = h + 24;
	u16 rate = band == NL80211_BAND_5GHZ ? RATE_OFDM_6M : RATE_CCK_1M_LONG;
	struct ieee80211_hdr_3addr *hdr = (void *)h;

	hdr->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_PROBE_REQ);
	eth_broadcast_addr(hdr->addr1);
	ether_addr_copy(hdr->addr2, wf->addr);
	eth_broadcast_addr(hdr->addr3);
	ie[0] = WLAN_EID_SSID;
	ie[1] = 0;
	ie[2] = WLAN_EID_SUPP_RATES;
	ie[3] = 8;
	memcpy(ie + 4, band == NL80211_BAND_5GHZ ? rates5 : rates2, 8);

	put_unaligned_le16(sizeof(pkt), d);		/* TxByteCount */
	d[2] = (TXD_LONG_LEN + 24) >> 1;		/* ether-type offset, words */
	d[3] = TXD_PORT_MCU | TXD_QUEUE(MCU_Q1_INDEX);
	d[4] = BMC_WLAN_INDEX;
	d[5] = TXD_LONG_FORMAT | TXD_HDR_FORMAT_802_11 | (24 >> 1);
	d[6] = TXD_NO_ACK;
	d[7] = OWN_MAC_INDEX << 2;
	d[8] = (IEEE80211_FTYPE_MGMT >> 2) << 4 | (IEEE80211_STYPE_PROBE_REQ >> 4);
	d[9] = TXD_BMC;
	d[10] = 0;					/* no lifetime limit */
	d[11] = TXD_FIXED_RATE;
	put_unaligned_le16(TXD_REMAINING_TX_COUNT(30), d + 12);
	d[20] = wf->txt_pid;
	d[21] = TXD_TXS_TO_MCU;
	d[24] = 0;					/* fixed rate from the descriptor */
	put_unaligned_le16(rate << 2, d + 26);
	return mtk_consys_wifi_tx(wf->cs, MTK_CONSYS_TC_MCU, pkt, sizeof(pkt));
}

/*
 * echo <channel> > txtest: M3f-b (the channel granted for a join) then M3f-c
 * (one probe request, its TX done, probe responses to our address), then the
 * channel released. Logs counts only, never an address.
 */
static ssize_t txtest_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);
	enum nl80211_band band;
	struct mtk_consys_tx_stats st;
	unsigned int ch;
	long left;
	int ret;

	if (kstrtouint(buf, 0, &ch) || !ch || ch > 196)
		return -EINVAL;
	band = ch <= HW_CHNL_NUM_MAX_2G4 ? NL80211_BAND_2GHZ : NL80211_BAND_5GHZ;
	if (band == NL80211_BAND_2GHZ && ch > 11)
		return -EINVAL;		/* world domain: no IR on 12-14 */
	mutex_lock(&wf->lock);
	if (wf->scanning) {
		mutex_unlock(&wf->lock);
		return -EBUSY;
	}
	if (!wf->bss_active) {
		ret = mt6771_bss_activate(wf);
		if (ret) {
			mutex_unlock(&wf->lock);
			return ret;
		}
		wf->bss_active = true;
	}
	mutex_unlock(&wf->lock);

	mutex_lock(&wf->tx_lock);
	wf->ch_token++;
	wf->txt_pid = TXT_PID;
	WRITE_ONCE(wf->ch_got, false);
	WRITE_ONCE(wf->txd_got, false);
	wf->txt_frames = wf->txt_resp_to_us = wf->txt_resp_other = 0;
	WRITE_ONCE(wf->txt_active, true);

	ret = mt6771_ch_privilege(wf, CMD_CH_ACTION_REQ, ch, band);
	dev_info(dev, "txtest: CH_PRIVILEGE REQ ch %u token %u: %d\n", ch, wf->ch_token, ret);
	if (ret < 0)
		goto out;
	left = wait_event_timeout(wf->tx_wq, READ_ONCE(wf->ch_got), msecs_to_jiffies(3000));
	if (!left) {
		dev_err(dev, "txtest: no CH_PRIVILEGE event in 3 s\n");
		ret = -ETIMEDOUT;
		goto out;
	}
	if (wf->ch_status != EVENT_CH_STATUS_GRANT) {
		dev_err(dev, "txtest: channel not granted (status %u)\n", wf->ch_status);
		ret = -EIO;
		goto abort;
	}

	ret = mt6771_tx_probe_req(wf, band);
	dev_info(dev, "txtest: probe request written (pid 0x%02x): %d\n", wf->txt_pid, ret);
	if (ret)
		goto abort;
	left = wait_event_timeout(wf->tx_wq, READ_ONCE(wf->txd_got), msecs_to_jiffies(1000));
	msleep(200);	/* probe responses */
	mtk_consys_wifi_tx_stats(wf->cs, &st);
	dev_info(dev, "txtest: ch %u: granted %u ms; TX_DONE %s status %u count %u wlan %u rate 0x%04x; frames %u, probe responses to us %u, to others %u; TC4 free %u, TX done ints %u, timeouts %u\n",
		 ch, wf->ch_grant_ms, left ? "yes" : "NO", wf->txd_status,
		 wf->txd_count, wf->txd_wlan, wf->txd_rate, wf->txt_frames,
		 wf->txt_resp_to_us, wf->txt_resp_other, st.free[MTK_CONSYS_TC_MCU],
		 st.done_ints, st.timeouts);
	ret = left && !wf->txd_status ? 0 : -EIO;
abort:
	if (mt6771_ch_privilege(wf, CMD_CH_ACTION_ABORT, ch, band) < 0)
		dev_err(dev, "txtest: CH_PRIVILEGE ABORT not sent\n");
	msleep(50);
out:
	WRITE_ONCE(wf->txt_active, false);
	mutex_unlock(&wf->tx_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(txtest);

static struct attribute *mt6771_attrs[] = {
	&dev_attr_txtest.attr,
	NULL,
};
static const struct attribute_group mt6771_group = { .attrs = mt6771_attrs };

/* ---- M3f-d/e: the station link ---- */

/* gen3 rate-set bits (include/nic/wlan_def.h RATE_*_INDEX) for a rate in 500 kb/s */
static int mt6771_rate_bit(u8 r)
{
	static const u8 rates[] = { 2, 4, 11, 22, 0, 0, 12, 18, 24, 36, 48, 72, 96, 108 };
	int i;

	r &= 0x7f;
	for (i = 0; i < ARRAY_SIZE(rates); i++)
		if (rates[i] && rates[i] == r)
			return i;
	return -1;
}

static void mt6771_parse_rates(const u8 *ies, size_t len, u16 *op, u16 *basic)
{
	const struct element *e;
	int i, b;

	*op = *basic = 0;
	for_each_element(e, ies, len) {
		if (e->id != WLAN_EID_SUPP_RATES && e->id != WLAN_EID_EXT_SUPP_RATES)
			continue;
		for (i = 0; i < e->datalen; i++) {
			b = mt6771_rate_bit(e->data[i]);
			if (b < 0)
				continue;
			*op |= BIT(b);
			if (e->data[i] & 0x80)
				*basic |= BIT(b);
		}
	}
}

/* nicTxUpdateBssDefaultRate(): the lowest basic rate, long preamble */
static u16 mt6771_lowest_basic_code(u16 basic, enum nl80211_band band)
{
	static const u16 codes[] = { 0x00, 0x01, 0x02, 0x03, 0, 0,
				     0x4b, 0x4f, 0x4a, 0x4e, 0x49, 0x4d, 0x48, 0x4c };
	int i;

	for (i = 0; i < ARRAY_SIZE(codes); i++)
		if ((basic & BIT(i)) && (i < 4 || i >= 6))
			return codes[i];
	return band == NL80211_BAND_5GHZ ? RATE_OFDM_6M : RATE_CCK_1M_LONG;
}

/* cnmStaSendUpdateCmd(): the AP's StaRec, legacy rates, no QoS, no HT */
static int mt6771_sta_rec(struct mt6771_wifi *wf, u8 state)
{
	u8 c[STA_REC_LEN] = { };

	c[0] = AP_STA_INDEX;
	c[1] = STA_TYPE_LEGACY_AP;
	ether_addr_copy(c + 2, wf->bssid);
	if (state == STA_STATE_3) {
		put_unaligned_le16(wf->aid, c + 8);
		put_unaligned_le16(LISTEN_INTERVAL, c + 10);
	}
	c[12] = 0;	/* ucBssIndex */
	if (state != 0xff) {
		c[13] = wf->band == NL80211_BAND_5GHZ ? PHY_TYPE_SET_OFDM :
			PHY_TYPE_SET_HR_DSSS | PHY_TYPE_SET_ERP;
		put_unaligned_le16(wf->op_rates, c + 14);
		put_unaligned_le16(wf->basic_rates, c + 16);
	}
	c[20] = state == 0xff ? STA_STATE_1 : state;
	c[51] = state == STA_STATE_3;	/* ucNeedResp */
	c[54] = AP_WLAN_INDEX;
	c[55] = AP_BMC_WLAN_INDEX;
	c[68] = RTS_POLICY_LEGACY;
	put_unaligned_le16(wf->fixed_rate, c + 74);
	c[76] = 2;	/* ucTxAmpdu: feature opt-in, enabled */
	c[77] = 2;	/* ucRxAmpdu */
	c[92] = 64;	/* ucTxBaSize */
	c[93] = 64;	/* ucRxBaSize */
	return mtk_consys_wifi_cmd(wf->cs, CMD_ID_UPDATE_STA_RECORD, true, c, sizeof(c));
}

/* cnmStaSendRemoveCmd(): free the AP's StaRec (action 0: remove) */
static int mt6771_sta_rec_remove(struct mt6771_wifi *wf)
{
	u8 c[REMOVE_STA_REC_LEN] = { };

	c[0] = 0;		/* ucActionType */
	c[1] = AP_STA_INDEX;	/* ucStaIndex */
	c[2] = 0;		/* ucBssIndex */
	return mtk_consys_wifi_cmd(wf->cs, CMD_ID_REMOVE_STA_RECORD, true, c, sizeof(c));
}

/* nicUpdateBss() for the AIS BSS, with its RLM block (rlmFillSyncCmdParam()) */
static int mt6771_bss_info(struct mt6771_wifi *wf, bool connected)
{
	u8 c[BSS_INFO_LEN] = { };
	u8 *rlm = c + 68;

	c[0] = 0;
	c[1] = connected ? MEDIA_STATE_CONNECTED : MEDIA_STATE_DISCONNECTED;
	c[2] = 0;	/* OP_MODE_INFRASTRUCTURE */
	if (connected) {
		c[3] = wf->ssid_len;
		memcpy(c + 4, wf->ssid, wf->ssid_len);
		ether_addr_copy(c + 36, wf->bssid);
		put_unaligned_le16(wf->op_rates, c + 44);
		put_unaligned_le16(wf->basic_rates, c + 46);
		c[48] = AP_STA_INDEX;
		put_unaligned_le16(wf->fixed_rate, c + 50);
		c[52] = wf->band == NL80211_BAND_5GHZ ? PHY_TYPE_OFDM_INDEX : PHY_TYPE_ERP_INDEX;
		c[53] = wf->privacy ? AUTH_MODE_WPA2_PSK_M1 : AUTH_MODE_OPEN_M1;
		c[54] = wf->privacy ? ENC3_ENABLED : ENC_DISABLED;
		c[55] = wf->band == NL80211_BAND_5GHZ ? PHY_TYPE_SET_OFDM :
			PHY_TYPE_SET_HR_DSSS | PHY_TYPE_SET_ERP;
	} else {
		c[48] = STA_REC_NONE;
	}
	c[58] = BMC_WLAN_INDEX;
	rlm[0] = 0;
	rlm[1] = wf->band == NL80211_BAND_5GHZ ? BAND_5G : BAND_2G4;
	rlm[2] = wf->chan;
	rlm[13] = !!(wf->cap & WLAN_CAPABILITY_SHORT_PREAMBLE);
	rlm[14] = !!(wf->cap & WLAN_CAPABILITY_SHORT_SLOT_TIME);
	put_unaligned_le16(wf->basic_rates, rlm + 18);	/* as gen3 rlm.c:1994 */
	return mtk_consys_wifi_cmd(wf->cs, CMD_ID_SET_BSS_INFO, true, c, sizeof(c));
}

static int mt6771_pm_connected(struct mt6771_wifi *wf)
{
	u8 c[PM_BSS_CONNECTED_LEN] = { };

	c[0] = 0;
	c[1] = wf->dtim;
	put_unaligned_le16(wf->aid, c + 2);
	put_unaligned_le16(wf->beacon_int, c + 4);
	return mtk_consys_wifi_cmd(wf->cs, CMD_ID_INDICATE_PM_BSS_CONNECTED, true, c,
				   sizeof(c));
}

/* the long descriptor for a unicast frame to the AP (nicTxComposeDesc()) */
static void mt6771_desc(struct mt6771_wifi *wf, u8 *d, u32 total, bool mcu,
			bool is80211, u8 fc_type_sub, bool fixed, u8 pid, bool protect)
{
	memset(d, 0, TXD_LONG_LEN);
	put_unaligned_le16(total, d);
	if (is80211) {
		d[2] = (TXD_LONG_LEN + 24) >> 1;
		d[5] = TXD_LONG_FORMAT | TXD_HDR_FORMAT_802_11 | (24 >> 1);
		d[8] = fc_type_sub;
	} else {
		d[2] = (12 + TXD_LONG_LEN) >> 1;	/* the ether type, in words */
		d[5] = TXD_LONG_FORMAT | TXD_ETHERNET_II;
	}
	d[3] = mcu ? TXD_PORT_MCU | TXD_QUEUE(MCU_Q1_INDEX) : TXD_QUEUE(MAC_TXQ_AC1_INDEX);
	d[4] = AP_WLAN_INDEX;
	if (protect)
		d[6] |= TXD_PROTECTED_FRAME;	/* nicTxFillDescByPktOption() */
	d[7] = OWN_MAC_INDEX << 2;
	if (fixed) {
		d[11] = TXD_FIXED_RATE;
		put_unaligned_le16(wf->fixed_rate << 2, d + 26);
	}
	put_unaligned_le16(TXD_REMAINING_TX_COUNT(30), d + 12);
	if (pid) {
		d[20] = pid;
		d[21] = TXD_TXS_TO_MCU;
	}
}

static int mt6771_mgmt_tx(struct mt6771_wifi *wf, const u8 *frame, u32 len)
{
	const struct ieee80211_hdr *h = (const void *)frame;
	u16 fc = le16_to_cpu(h->frame_control);
	u8 *pkt;
	int ret;

	pkt = kzalloc(TXD_LONG_LEN + len, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;
	if (++wf->tx_pid >= 0x7f || wf->tx_pid < 0x40)
		wf->tx_pid = 0x40;
	mt6771_desc(wf, pkt, TXD_LONG_LEN + len, true, true,
		    ((fc & IEEE80211_FCTL_FTYPE) >> 2) << 4 | (fc & IEEE80211_FCTL_STYPE) >> 4,
		    true, wf->tx_pid, false);
	memcpy(pkt + TXD_LONG_LEN, frame, len);
	ret = mtk_consys_wifi_tx(wf->cs, MTK_CONSYS_TC_MCU, pkt, TXD_LONG_LEN + len);
	kfree(pkt);
	return ret;
}

/* a management frame from the AP while joining or joined (rx_work) */
static bool mt6771_conn_frame(struct mt6771_wifi *wf, const u8 *b, u32 len)
{
	u32 flen = min_t(u32, get_unaligned_le16(b), len), off, blen;
	const struct ieee80211_mgmt *m;
	const u8 *body;

	if (!READ_ONCE(wf->connecting) && !READ_ONCE(wf->connected))
		return false;
	off = mt6771_rx_hdr_off(b);
	if (off + 24 > flen)
		return false;
	m = (const struct ieee80211_mgmt *)(b + off);
	if (!ieee80211_is_mgmt(m->frame_control) || !ether_addr_equal(m->bssid, wf->bssid))
		return false;
	body = b + off + 24;
	blen = flen - off - 24;
	if (ieee80211_is_auth(m->frame_control) && blen >= 6 && !wf->auth_got) {
		wf->auth_status = get_unaligned_le16(body + 4);
		dev_info(wf->dev, "join: auth response: alg %u seq %u status %u\n",
			 get_unaligned_le16(body), get_unaligned_le16(body + 2),
			 wf->auth_status);
		WRITE_ONCE(wf->auth_got, true);
		wake_up(&wf->conn_wq);
		return true;
	}
	if ((ieee80211_is_assoc_resp(m->frame_control) ||
	     ieee80211_is_reassoc_resp(m->frame_control)) && blen >= 6 && !wf->assoc_got) {
		wf->assoc_status = get_unaligned_le16(body + 2);
		wf->assoc_aid = get_unaligned_le16(body + 4) & 0x3fff;
		kfree(wf->assoc_resp_ie);
		wf->assoc_resp_ie = kmemdup(body + 6, blen - 6, GFP_KERNEL);
		wf->assoc_resp_ie_len = wf->assoc_resp_ie ? blen - 6 : 0;
		dev_info(wf->dev, "join: assoc response: cap 0x%04x status %u aid %u, %u B of IEs\n",
			 get_unaligned_le16(body), wf->assoc_status, wf->assoc_aid, blen - 6);
		WRITE_ONCE(wf->assoc_got, true);
		wake_up(&wf->conn_wq);
		return true;
	}
	if ((ieee80211_is_deauth(m->frame_control) || ieee80211_is_disassoc(m->frame_control)) &&
	    blen >= 2 && ether_addr_equal(m->da, wf->addr)) {
		dev_info(wf->dev, "link: %s from the AP, reason %u\n",
			 ieee80211_is_deauth(m->frame_control) ? "deauth" : "disassoc",
			 get_unaligned_le16(body));
		if (READ_ONCE(wf->connected)) {
			WRITE_ONCE(wf->connected, false);
			netif_carrier_off(wf->ndev);
			cfg80211_disconnected(wf->ndev, get_unaligned_le16(body), NULL, 0,
					      false, GFP_KERNEL);
		} else {
			wf->auth_status = wf->assoc_status = 0xffff;
			WRITE_ONCE(wf->auth_got, true);
			WRITE_ONCE(wf->assoc_got, true);
			wake_up(&wf->conn_wq);
		}
		return true;
	}
	return ieee80211_is_beacon(m->frame_control);	/* the AP's beacons: not stray */
}

/*
 * A data frame while joined. With RX header translation (descriptor byte 6
 * bit 7, HAL_RX_STATUS_IS_HEADER_TRAN) the payload after the header offset is
 * an Ethernet frame; else it is 802.11 and is converted here.
 */
static bool mt6771_rx_data(struct mt6771_wifi *wf, const u8 *b, u32 len)
{
	u32 flen = min_t(u32, get_unaligned_le16(b), len), off;
	struct sk_buff *skb;

	if (!READ_ONCE(wf->connected) && !READ_ONCE(wf->connecting))
		return false;
	off = mt6771_rx_hdr_off(b);
	if (off + ETH_HLEN > flen)
		return false;
	if (!(b[RXD_STATUS] & BIT(7))) {
		wf->rx_data_raw++;
		skb = dev_alloc_skb(flen - off);
		if (!skb)
			return true;
		skb_put_data(skb, b + off, flen - off);
		if (ieee80211_data_to_8023(skb, wf->addr, NL80211_IFTYPE_STATION)) {
			dev_kfree_skb(skb);
			return true;
		}
	} else {
		skb = dev_alloc_skb(flen - off + NET_IP_ALIGN);
		if (!skb)
			return true;
		skb_reserve(skb, NET_IP_ALIGN);
		skb_put_data(skb, b + off, flen - off);
	}
	wf->rx_data++;
	if (skb->len >= ETH_HLEN && get_unaligned_be16(skb->data + 12) == ETH_P_PAE)
		wf->rx_eapol++;
	skb->dev = wf->ndev;
	skb->protocol = eth_type_trans(skb, wf->ndev);
	wf->ndev->stats.rx_packets++;
	wf->ndev->stats.rx_bytes += skb->len;
	netif_rx(skb);
	return true;
}

/* nicTxComposeSecurityFrameDesc() for 802.1X on TC4, else a data frame on TC1 */
static void mt6771_tx_work(struct work_struct *work)
{
	struct mt6771_wifi *wf = container_of(work, struct mt6771_wifi, tx_work);
	struct sk_buff *skb;
	bool eapol;
	u8 *pkt;
	int ret;

	while ((skb = skb_dequeue(&wf->txq))) {
		if (!READ_ONCE(wf->connected) && !READ_ONCE(wf->connecting)) {
			dev_kfree_skb(skb);
			continue;
		}
		eapol = skb->len >= ETH_HLEN && get_unaligned_be16(skb->data + 12) == ETH_P_PAE;
		pkt = kzalloc(TXD_LONG_LEN + skb->len, GFP_KERNEL);
		if (!pkt) {
			dev_kfree_skb(skb);
			continue;
		}
		if (eapol) {
			if (++wf->tx_pid >= 0x7f || wf->tx_pid < 0x40)
				wf->tx_pid = 0x40;
			WRITE_ONCE(wf->eapol_done, false);
			WRITE_ONCE(wf->eapol_pid, wf->tx_pid);
		}
		/* secIsProtectedFrame(): data in a protected BSS; 802.1X once keyed */
		mt6771_desc(wf, pkt, TXD_LONG_LEN + skb->len, eapol, false, 0, eapol,
			    eapol ? wf->tx_pid : 0,
			    eapol ? READ_ONCE(wf->ptk_installed) : wf->privacy);
		memcpy(pkt + TXD_LONG_LEN, skb->data, skb->len);
		ret = mtk_consys_wifi_tx(wf->cs, eapol ? MTK_CONSYS_TC_MCU :
					 MTK_CONSYS_TC_DATA_BE, pkt, TXD_LONG_LEN + skb->len);
		if (ret) {
			wf->tx_fail++;
			wf->ndev->stats.tx_errors++;
		} else {
			if (eapol)
				wf->tx_eapol++;
			else
				wf->tx_data++;
			wf->ndev->stats.tx_packets++;
			wf->ndev->stats.tx_bytes += skb->len;
		}
		kfree(pkt);
		dev_kfree_skb(skb);
	}
}

/* a frame outside a scan: translated data, else by its 802.11 type */
static bool mt6771_link_frame(struct mt6771_wifi *wf, const u8 *b, u32 len)
{
	u32 flen = min_t(u32, get_unaligned_le16(b), len), off;
	__le16 fc;

	if (!READ_ONCE(wf->connecting) && !READ_ONCE(wf->connected))
		return false;
	if (b[RXD_STATUS] & BIT(7))
		return mt6771_rx_data(wf, b, len);
	off = mt6771_rx_hdr_off(b);
	if (off + 24 > flen)
		return false;
	fc = *(const __le16 *)(b + off);
	if (ieee80211_is_mgmt(fc))
		return mt6771_conn_frame(wf, b, len);
	if (ieee80211_is_data(fc))
		return mt6771_rx_data(wf, b, len);
	return false;
}

static int mt6771_wait_flag(struct mt6771_wifi *wf, bool *flag, u32 ms)
{
	return wait_event_timeout(wf->conn_wq, READ_ONCE(*flag), msecs_to_jiffies(ms)) ?
		0 : -ETIMEDOUT;
}

/* the gen3 join, then cfg80211_connect_result() */
static void mt6771_conn_work(struct work_struct *work)
{
	struct mt6771_wifi *wf = container_of(work, struct mt6771_wifi, conn_work);
	u16 status = WLAN_STATUS_UNSPECIFIED_FAILURE;
	u8 *f = NULL, *p;
	int ret, i, n;

	mutex_lock(&wf->conn_lock);
	mutex_lock(&wf->lock);
	if (!wf->bss_active) {
		ret = mt6771_bss_activate(wf);
		if (!ret)
			wf->bss_active = true;
	}
	mutex_unlock(&wf->lock);

	/* 1: the channel */
	wf->ch_token++;
	WRITE_ONCE(wf->ch_got, false);
	WRITE_ONCE(wf->txt_active, true);	/* routes the grant event */
	ret = mt6771_ch_privilege(wf, CMD_CH_ACTION_REQ, wf->chan, wf->band);
	if (ret >= 0)
		ret = wait_event_timeout(wf->tx_wq, READ_ONCE(wf->ch_got),
					 msecs_to_jiffies(3000)) ? 0 : -ETIMEDOUT;
	WRITE_ONCE(wf->txt_active, false);
	if (ret || wf->ch_status != EVENT_CH_STATUS_GRANT) {
		dev_err(wf->dev, "join: channel %u not granted (%d, status %u)\n",
			wf->chan, ret, wf->ch_status);
		goto fail;
	}
	dev_info(wf->dev, "join: channel %u granted for %u ms\n", wf->chan, wf->ch_grant_ms);

	/* 2-4: the AP's StaRec, state 1 (cnmStaRecAlloc, then with rates, twice) */
	ret = mt6771_sta_rec(wf, 0xff);
	if (ret >= 0)
		ret = mt6771_sta_rec(wf, STA_STATE_1);
	if (ret < 0)
		goto fail;

	f = kzalloc(512 + wf->sme_ie_len, GFP_KERNEL);
	if (!f)
		goto fail;

	/* 5: open-system auth, seq 1 */
	for (i = 0; i < 3; i++) {
		struct ieee80211_mgmt *m = (void *)f;

		memset(f, 0, 24 + 6);
		m->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_AUTH);
		ether_addr_copy(m->da, wf->bssid);
		ether_addr_copy(m->sa, wf->addr);
		ether_addr_copy(m->bssid, wf->bssid);
		m->u.auth.auth_alg = cpu_to_le16(WLAN_AUTH_OPEN);
		m->u.auth.auth_transaction = cpu_to_le16(1);
		WRITE_ONCE(wf->auth_got, false);
		ret = mt6771_sta_rec(wf, STA_STATE_1);
		if (ret >= 0)
			ret = mt6771_mgmt_tx(wf, f, 24 + 6);
		dev_info(wf->dev, "join: auth request %d written: %d\n", i + 1, ret);
		if (ret < 0)
			goto fail;
		if (!mt6771_wait_flag(wf, &wf->auth_got, CONN_FRAME_MS))
			break;
	}
	if (i == 3 || wf->auth_status) {
		dev_err(wf->dev, "join: auth failed (%s, status %u)\n",
			i == 3 ? "no response" : "refused", wf->auth_status);
		status = i == 3 ? WLAN_STATUS_UNSPECIFIED_FAILURE : wf->auth_status;
		goto fail;
	}

	/* 6: the assoc request (assocComposeReAssocReqFrame()): capability, listen
	 * interval, SSID, rates, then the supplicant's IEs (RSN) verbatim */
	{
		struct ieee80211_mgmt *m = (void *)f;
		u8 rates[16];
		u16 cap = WLAN_CAPABILITY_ESS |
			  (wf->cap & (WLAN_CAPABILITY_PRIVACY | WLAN_CAPABILITY_SHORT_PREAMBLE |
				      WLAN_CAPABILITY_SHORT_SLOT_TIME));
		static const u8 rate_val[] = { 2, 4, 11, 22, 0, 0, 12, 18, 24, 36, 48, 72, 96, 108 };

		for (n = 0, i = 0; i < ARRAY_SIZE(rate_val); i++)
			if (wf->op_rates & BIT(i))
				rates[n++] = rate_val[i] | (wf->basic_rates & BIT(i) ? 0x80 : 0);
		memset(f, 0, 512);
		m->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_ASSOC_REQ);
		ether_addr_copy(m->da, wf->bssid);
		ether_addr_copy(m->sa, wf->addr);
		ether_addr_copy(m->bssid, wf->bssid);
		m->u.assoc_req.capab_info = cpu_to_le16(cap);
		m->u.assoc_req.listen_interval = cpu_to_le16(LISTEN_INTERVAL);
		p = m->u.assoc_req.variable;
		*p++ = WLAN_EID_SSID;
		*p++ = wf->ssid_len;
		memcpy(p, wf->ssid, wf->ssid_len);
		p += wf->ssid_len;
		*p++ = WLAN_EID_SUPP_RATES;
		*p++ = min(n, 8);
		memcpy(p, rates, min(n, 8));
		p += min(n, 8);
		if (n > 8) {
			*p++ = WLAN_EID_EXT_SUPP_RATES;
			*p++ = n - 8;
			memcpy(p, rates + 8, n - 8);
			p += n - 8;
		}
		memcpy(p, wf->sme_ie, wf->sme_ie_len);
		p += wf->sme_ie_len;
		kfree(wf->assoc_req);
		wf->assoc_req_len = p - m->u.assoc_req.variable;
		wf->assoc_req = kmemdup(m->u.assoc_req.variable, wf->assoc_req_len, GFP_KERNEL);
		if (!wf->assoc_req)
			wf->assoc_req_len = 0;
	}
	for (i = 0; i < 3; i++) {
		WRITE_ONCE(wf->assoc_got, false);
		ret = mt6771_mgmt_tx(wf, f, p - f);
		dev_info(wf->dev, "join: assoc request %d written (%td B, %zu B of supplicant IEs): %d\n",
			 i + 1, p - f, wf->sme_ie_len, ret);
		if (ret < 0)
			goto fail;
		if (!mt6771_wait_flag(wf, &wf->assoc_got, CONN_FRAME_MS))
			break;
	}
	if (i == 3 || wf->assoc_status) {
		dev_err(wf->dev, "join: assoc failed (%s, status %u)\n",
			i == 3 ? "no response" : "refused", wf->assoc_status);
		status = i == 3 ? WLAN_STATUS_UNSPECIFIED_FAILURE : wf->assoc_status;
		goto fail;
	}
	wf->aid = wf->assoc_aid;

	/* 8-9: the BSS connected, the StaRec at state 3 */
	ret = mt6771_bss_info(wf, true);
	if (ret >= 0)
		ret = mt6771_sta_rec(wf, STA_STATE_3);
	if (ret >= 0)
		ret = mt6771_pm_connected(wf);	/* gen3: on the first beacon after this */
	if (ret < 0)
		goto fail;
	dev_info(wf->dev, "join: associated, aid %u, channel %u\n", wf->aid, wf->chan);
	WRITE_ONCE(wf->connected, true);
	WRITE_ONCE(wf->connecting, false);
	netif_carrier_on(wf->ndev);
	cfg80211_connect_result(wf->ndev, wf->bssid, wf->assoc_req, wf->assoc_req_len,
				wf->assoc_resp_ie, wf->assoc_resp_ie_len,
				WLAN_STATUS_SUCCESS, GFP_KERNEL);
	kfree(f);
	mutex_unlock(&wf->conn_lock);
	return;
fail:
	kfree(f);
	if (wf->ch_got && wf->ch_status == EVENT_CH_STATUS_GRANT)
		mt6771_ch_privilege(wf, CMD_CH_ACTION_ABORT, wf->chan, wf->band);
	/*
	 * Leave the firmware as the first join found it: the BSS disconnected
	 * and inactive, with no StaRec for the AP, so the next join activates
	 * it afresh. Without this, a 2.4 GHz join after a failed 5 GHz one
	 * associated and then had none of its data frames acknowledged.
	 */
	ret = mt6771_sta_rec_remove(wf);
	dev_info(wf->dev, "join: failed; StaRec removed: %d\n", ret);
	mt6771_bss_info(wf, false);
	mutex_lock(&wf->lock);
	if (wf->bss_active && !mt6771_bss_ctrl(wf, false))
		wf->bss_active = false;
	mutex_unlock(&wf->lock);
	WRITE_ONCE(wf->connecting, false);
	cfg80211_connect_result(wf->ndev, wf->bssid, NULL, 0, NULL, 0, status, GFP_KERNEL);
	mutex_unlock(&wf->conn_lock);
}

static int mt6771_cfg_connect(struct wiphy *wiphy, struct net_device *ndev,
			      struct cfg80211_connect_params *sme)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	struct cfg80211_bss *bss;
	const struct cfg80211_bss_ies *ies;
	const u8 *tim;

	if (wf->connecting || wf->connected || READ_ONCE(wf->scanning))
		return -EBUSY;
	bss = cfg80211_get_bss(wiphy, sme->channel, sme->bssid, sme->ssid, sme->ssid_len,
			       IEEE80211_BSS_TYPE_ESS, IEEE80211_PRIVACY_ANY);
	if (!bss) {
		dev_err(wf->dev, "connect: no such BSS in the scan results\n");
		return -ENOENT;
	}
	ether_addr_copy(wf->bssid, bss->bssid);
	wf->chan = bss->channel->hw_value;
	wf->band = bss->channel->band;
	wf->beacon_int = bss->beacon_interval;
	wf->cap = bss->capability;
	wf->privacy = !!(bss->capability & WLAN_CAPABILITY_PRIVACY);
	wf->dtim = 1;
	rcu_read_lock();
	ies = rcu_dereference(bss->ies);
	mt6771_parse_rates(ies->data, ies->len, &wf->op_rates, &wf->basic_rates);
	tim = cfg80211_find_ie(WLAN_EID_TIM, ies->data, ies->len);
	if (tim && tim[1] >= 2 && tim[3])
		wf->dtim = tim[3];
	rcu_read_unlock();
	cfg80211_put_bss(wiphy, bss);
	wf->fixed_rate = mt6771_lowest_basic_code(wf->basic_rates, wf->band);
	wf->ssid_len = min_t(size_t, sme->ssid_len, IEEE80211_MAX_SSID_LEN);
	memcpy(wf->ssid, sme->ssid, wf->ssid_len);
	kfree(wf->sme_ie);
	wf->sme_ie = kmemdup(sme->ie, sme->ie_len, GFP_KERNEL);
	wf->sme_ie_len = wf->sme_ie ? sme->ie_len : 0;
	dev_info(wf->dev, "connect: channel %u, privacy %u, rates 0x%04x basic 0x%04x fixed 0x%02x, beacon %u TU dtim %u, %zu B of supplicant IEs\n",
		 wf->chan, wf->privacy, wf->op_rates, wf->basic_rates, wf->fixed_rate,
		 wf->beacon_int, wf->dtim, wf->sme_ie_len);
	WRITE_ONCE(wf->ptk_installed, false);
	WRITE_ONCE(wf->gtk_installed, false);
	WRITE_ONCE(wf->eapol_pid, 0);
	WRITE_ONCE(wf->connecting, true);
	queue_work(wf->txq_wq, &wf->conn_work);
	return 0;
}

static int mt6771_cfg_disconnect(struct wiphy *wiphy, struct net_device *ndev, u16 reason)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	struct ieee80211_mgmt m = { };

	flush_work(&wf->conn_work);
	mutex_lock(&wf->conn_lock);
	if (wf->connected) {
		m.frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_DEAUTH);
		ether_addr_copy(m.da, wf->bssid);
		ether_addr_copy(m.sa, wf->addr);
		ether_addr_copy(m.bssid, wf->bssid);
		m.u.deauth.reason_code = cpu_to_le16(reason);
		mt6771_mgmt_tx(wf, (u8 *)&m, 24 + 2);
		WRITE_ONCE(wf->connected, false);
		WRITE_ONCE(wf->ptk_installed, false);
		WRITE_ONCE(wf->gtk_installed, false);
		netif_carrier_off(ndev);
		mt6771_bss_info(wf, false);
		mt6771_ch_privilege(wf, CMD_CH_ACTION_ABORT, wf->chan, wf->band);
		dev_info(wf->dev, "disconnect: reason %u; rx data %u (raw %u, eapol %u), tx data %u eapol %u fail %u\n",
			 reason, wf->rx_data, wf->rx_data_raw, wf->rx_eapol, wf->tx_data,
			 wf->tx_eapol, wf->tx_fail);
	}
	mutex_unlock(&wf->conn_lock);
	cfg80211_disconnected(ndev, reason, NULL, 0, true, GFP_KERNEL);
	return 0;
}

/*
 * M3f-f: wlanoidSetAddKey() (common/wlan_oid.c), CMD_802_11_KEY. The pairwise
 * key goes on the AP StaRec's WTBL entry, as the TX key; the group key on the
 * StaRec's BMC entry, with its RSC. gen3 holds the pairwise key until the
 * frame before it -- 4/4 of the handshake -- has its TX done
 * (nicTxSecFrameTxDone() -> secSetKeyCmdAction()), so 4/4 goes out in clear.
 */
static int mt6771_cfg_add_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link_id,
			      u8 idx, enum nl80211_key_type type, const u8 *mac,
			      struct key_params *params)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	bool pairwise = type == NL80211_KEYTYPE_PAIRWISE;
	u8 c[KEY_CMD_LEN] = { };
	long left = 1;
	int ret;

	if (params->cipher != WLAN_CIPHER_SUITE_CCMP || params->key_len != 16) {
		dev_warn(wf->dev, "add_key: cipher 0x%08x len %d not supported (CCMP only)\n",
			 params->cipher, params->key_len);
		return -EOPNOTSUPP;
	}
	if (pairwise) {
		flush_work(&wf->tx_work);
		if (READ_ONCE(wf->eapol_pid))
			left = wait_event_timeout(wf->conn_wq, READ_ONCE(wf->eapol_done),
						  msecs_to_jiffies(EAPOL_DONE_MS));
	}
	c[0] = 1;			/* add */
	c[1] = pairwise;		/* ucTxKey */
	c[2] = pairwise;		/* ucKeyType: unicast */
	c[3] = 0;			/* not the authenticator */
	ether_addr_copy(c + 4, wf->bssid);
	c[10] = 0;			/* AIS BSS */
	c[11] = CIPHER_SUITE_CCMP;
	c[12] = idx;
	c[13] = params->key_len;
	c[14] = pairwise ? AP_WLAN_INDEX : AP_BMC_WLAN_INDEX;
	memcpy(c + 16, params->key, params->key_len);
	if (!pairwise && params->seq && params->seq_len <= 16)
		memcpy(c + 48, params->seq, params->seq_len);
	ret = mtk_consys_wifi_cmd(wf->cs, CMD_ID_ADD_REMOVE_KEY, true, c, sizeof(c));
	dev_info(wf->dev, "add_key: %s idx %u CCMP on WTBL %u%s: %d\n",
		 pairwise ? "pairwise" : "group", idx, c[14],
		 pairwise ? (left ? ", after 4/4's TX done" : ", 4/4's TX done NOT seen") : "",
		 ret < 0 ? ret : 0);
	if (ret < 0)
		return ret;
	if (pairwise)
		WRITE_ONCE(wf->ptk_installed, true);
	else
		WRITE_ONCE(wf->gtk_installed, true);
	return 0;
}

static int mt6771_cfg_del_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link_id,
			      u8 idx, enum nl80211_key_type type, const u8 *mac)
{
	return 0;
}

static int mt6771_cfg_set_default_key(struct wiphy *wiphy, struct net_device *ndev,
				      int link_id, u8 idx, bool unicast, bool multicast)
{
	return 0;
}

/* one RX packet: a scan frame, the scan's done event, or a logged event */
static void mt6771_dispatch(struct mt6771_wifi *wf, int len)
{
	bool scanning = READ_ONCE(wf->scanning);
	const u8 *b = wf->rx;
	u16 type;

	if (len < RXD_LEN)
		return;
	type = get_unaligned_le16(b + 2);
	if (type == MTK_CONSYS_RX_PKT_SW_EVENT) {
		if (scanning)
			wf->events++;
		if (b[4] == EVENT_ID_TX_DONE && len >= 8 + 2 && READ_ONCE(wf->eapol_pid) &&
		    b[8] == READ_ONCE(wf->eapol_pid)) {
			if (b[9])
				dev_warn(wf->dev, "802.1X frame pid 0x%02x: TX done status %u\n",
					 b[8], b[9]);
			WRITE_ONCE(wf->eapol_done, true);
			wake_up(&wf->conn_wq);
			return;
		}
		if (mt6771_txt_event(wf, b, len))
			return;
		if (b[4] == EVENT_ID_SCAN_DONE && len >= 8 + 12 && scanning &&
		    b[8] == wf->scan_seq) {
			wf->done_channels = b[8 + 4];
			wf->done_beacons = get_unaligned_le32(b + 8 + 8);
			WRITE_ONCE(wf->scan_done, true);
			wake_up(&wf->scan_wq);
			return;
		}
		mt6771_log_event(wf, scanning ? "scan" : "rx", b, len);
	} else if ((type & MTK_CONSYS_RX_PKT_SW_BITMAP) == MTK_CONSYS_RX_PKT_SW_FRAME ||
		   ((type >> 13) & 7) == RX_STATUS_PKT_TYPE_RX_DATA) {
		if (!scanning) {
			if (!mt6771_link_frame(wf, b, len) && !mt6771_txt_frame(wf, b, len))
				wf->stray++;
			return;
		}
		wf->frames++;
		if (mt6771_inform(wf, b, len))
			wf->informed++;
	} else if (scanning) {
		wf->other++;
	}
}

/* drain the RX ports, then rearm the interrupt (or keep polling in a scan) */
static void mt6771_rx_work(struct work_struct *work)
{
	struct mt6771_wifi *wf = container_of(work, struct mt6771_wifi, rx_work);
	u32 port, n, got = 0;
	int len, ret;

	for (n = 0; n < RX_BUDGET; n++) {
		len = mtk_consys_wifi_rx(wf->cs, wf->rx, 0, &port);
		if (len < 0) {
			dev_err_ratelimited(wf->dev, "RX: %d\n", len);
			break;
		}
		if (len) {
			got++;
			mt6771_dispatch(wf, len);
			continue;
		}
		if (!wf->irq)
			break;
		ret = mtk_consys_wifi_irq_rearm(wf->cs);
		if (ret == -EAGAIN)
			continue;
		if (!ret)
			wf->rearms++;
		if (!got)
			wf->empty_wakes++;
		return;
	}
	/* budget spent with packets still coming: stay masked, run again */
	if (wf->irq && n == RX_BUDGET)
		queue_work(wf->wq, &wf->rx_work);
}

static void mt6771_poll_work(struct work_struct *work)
{
	struct mt6771_wifi *wf = container_of(to_delayed_work(work),
					      struct mt6771_wifi, poll_work);

	if (!READ_ONCE(wf->scanning))
		return;
	queue_work(wf->wq, &wf->rx_work);
	queue_delayed_work(wf->wq, &wf->poll_work, msecs_to_jiffies(RX_POLL_MS));
}

/* the core's interrupt thread, with the HIF masked */
static void mt6771_rx_notify(void *ctx)
{
	struct mt6771_wifi *wf = ctx;

	wf->notifies++;
	queue_work(wf->wq, &wf->rx_work);
}

static void mt6771_scan_work(struct work_struct *work)
{
	struct mt6771_wifi *wf = container_of(work, struct mt6771_wifi, scan_work);
	struct cfg80211_scan_info info = { .aborted = true };
	u32 i, n, n5 = 0, notifies, rearms, empty;
	struct cfg80211_scan_request *req;
	bool passive, wildcard = false, done;
	long left;
	u8 *c = NULL;
	int ret;

	mutex_lock(&wf->lock);
	req = wf->scan_req;
	if (!req)
		goto out_unlock;

	c = kzalloc(SCAN_REQ_LEN, GFP_KERNEL);
	if (!c)
		goto out;
	if (!wf->bss_active) {
		ret = mt6771_bss_activate(wf);
		if (ret) {
			dev_err(wf->dev, "BSS activation: %d\n", ret);
			goto out;
		}
		wf->bss_active = true;
	}

	/*
	 * Passive unless cfg80211 asks for SSIDs on channels that all allow
	 * initiating radiation (gen3 sends active for an AIS scan with SSIDs).
	 */
	passive = !req->n_ssids;
	for (i = 0; i < req->n_channels; i++)
		if (req->channels[i]->flags & IEEE80211_CHAN_NO_IR)
			passive = true;

	if (!++wf->scan_seq)
		wf->scan_seq = 1;
	c[SCAN_SEQ] = wf->scan_seq;
	c[SCAN_BSS_INDEX] = 0;
	c[SCAN_STRUCT_VERSION] = CMD_SCAN_REQ_VER_4;
	if (passive) {
		c[SCAN_TYPE] = SCAN_TYPE_PASSIVE_SCAN;
		c[SCAN_SSID_TYPE] = 0;
	} else {
		c[SCAN_TYPE] = SCAN_TYPE_ACTIVE_SCAN;
		for (i = 0, n = 0; i < req->n_ssids && n < SCAN_SSID_MAX; i++) {
			const struct cfg80211_ssid *s = &req->ssids[i];

			if (!s->ssid_len) {
				wildcard = true;
				continue;
			}
			put_unaligned_le32(s->ssid_len, c + SCAN_SSID(n));
			memcpy(c + SCAN_SSID(n) + 4, s->ssid, s->ssid_len);
			n++;
		}
		c[SCAN_SSID_TYPE] = n ? SCAN_REQ_SSID_SPECIFIED : 0;
		if (wildcard || !n)
			c[SCAN_SSID_TYPE] |= SCAN_REQ_SSID_WILDCARD;
	}
	put_unaligned_le16(SCAN_DWELL_MS, c + SCAN_MIN_DWELL);
	put_unaligned_le16(SCAN_DWELL_MS, c + SCAN_DWELL);
	eth_broadcast_addr(c + SCAN_BSSID);
	c[SCAN_CHANNEL_TYPE] = SCAN_CHANNEL_SPECIFIED;
	for (i = 0, n = 0; i < req->n_channels && n < SCAN_CHANNEL_MAX; i++) {
		struct ieee80211_channel *ch = req->channels[i];

		if (ch->band == NL80211_BAND_2GHZ) {
			c[SCAN_CHANNEL(n)] = BAND_2G4;
		} else if (ch->band == NL80211_BAND_5GHZ) {
			c[SCAN_CHANNEL(n)] = BAND_5G;
			n5++;
		} else {
			continue;
		}
		c[SCAN_CHANNEL(n) + 1] = ch->hw_value;
		n++;
	}
	c[SCAN_CHANNEL_NUM] = n;
	if (!n)
		goto out;

	/* the scan's counters, reset before the request can be answered */
	flush_workqueue(wf->wq);
	wf->frames = wf->informed = wf->events = wf->other = 0;
	memset(wf->per_band, 0, sizeof(wf->per_band));
	wf->done_channels = 0;
	wf->done_beacons = 0;
	notifies = wf->notifies;
	rearms = wf->rearms;
	empty = wf->empty_wakes;
	WRITE_ONCE(wf->scan_done, false);
	WRITE_ONCE(wf->scanning, true);

	ret = mtk_consys_wifi_cmd(wf->cs, CMD_ID_SCAN_REQ_V2, true, c, SCAN_REQ_LEN);
	if (ret < 0) {
		dev_err(wf->dev, "SCAN_REQ_V2: %d\n", ret);
		WRITE_ONCE(wf->scanning, false);
		goto out;
	}
	dev_info(wf->dev, "scan %u: %s, SSID type 0x%02x, %u channels (%u at 5 GHz), sent (seq %d), RX by %s\n",
		 wf->scan_seq, passive ? "passive" : "active",
		 c[SCAN_SSID_TYPE], n, n5, ret, wf->irq ? "interrupt" : "polling");
	if (!wf->irq)
		queue_delayed_work(wf->wq, &wf->poll_work, 0);

	left = wait_event_timeout(wf->scan_wq,
				  READ_ONCE(wf->scan_done) || READ_ONCE(wf->scan_abort),
				  msecs_to_jiffies(SCAN_TIMEOUT_MS));
	WRITE_ONCE(wf->scanning, false);
	cancel_delayed_work_sync(&wf->poll_work);
	flush_workqueue(wf->wq);
	done = READ_ONCE(wf->scan_done);

	if (done)
		dev_info(wf->dev, "scan %u: SCAN_DONE, complete channels %u, beacons during scan %u\n",
			 wf->scan_seq, wf->done_channels, wf->done_beacons);
	dev_info(wf->dev, "scan %u %s: frames %u, given to cfg80211 %u (2.4 GHz %u, 5 GHz %u), events %u, other %u; interrupt wakes %u, rearms %u, empty wakes %u\n",
		 wf->scan_seq, done ? "done" : (left ? "aborted" : "timed out"),
		 wf->frames, wf->informed, wf->per_band[NL80211_BAND_2GHZ],
		 wf->per_band[NL80211_BAND_5GHZ], wf->events, wf->other,
		 wf->notifies - notifies, wf->rearms - rearms,
		 wf->empty_wakes - empty);
	if (!done)
		mtk_consys_wifi_dump(wf->cs, "scan not done");
	info.aborted = !done;
out:
	kfree(c);
	wf->scan_req = NULL;
	wf->scan_abort = false;
	cfg80211_scan_done(req, &info);
out_unlock:
	mutex_unlock(&wf->lock);
}

static int mt6771_cfg_scan(struct wiphy *wiphy,
			   struct cfg80211_scan_request *req)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wf->lock);
	if (wf->scan_req) {
		ret = -EBUSY;
	} else {
		wf->scan_req = req;
		wf->scan_abort = false;
		schedule_work(&wf->scan_work);
	}
	mutex_unlock(&wf->lock);
	return ret;
}

static void mt6771_cfg_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);

	WRITE_ONCE(wf->scan_abort, true);
	wake_up(&wf->scan_wq);
}

static struct wireless_dev *mt6771_cfg_add_intf(struct wiphy *wiphy, const char *name,
						unsigned char name_assign_type,
						enum nl80211_iftype type,
						struct vif_params *params);
static int mt6771_cfg_del_intf(struct wiphy *wiphy, struct wireless_dev *wdev);

static const struct cfg80211_ops mt6771_cfg_ops = {
	.add_virtual_intf = mt6771_cfg_add_intf,
	.del_virtual_intf = mt6771_cfg_del_intf,
	.scan = mt6771_cfg_scan,
	.abort_scan = mt6771_cfg_abort_scan,
	.connect = mt6771_cfg_connect,
	.disconnect = mt6771_cfg_disconnect,
	.add_key = mt6771_cfg_add_key,
	.del_key = mt6771_cfg_del_key,
	.set_default_key = mt6771_cfg_set_default_key,
};

static const u32 mt6771_ciphers[] = {
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_TKIP,
};

static int mt6771_ndo_open(struct net_device *ndev)
{
	netif_carrier_off(ndev);
	return 0;
}

/* a scan in flight ends (aborted) before the interface is down */
static int mt6771_ndo_stop(struct net_device *ndev)
{
	struct mt6771_wifi *wf =
		*(struct mt6771_wifi **)wiphy_priv(ndev->ieee80211_ptr->wiphy);

	WRITE_ONCE(wf->scan_abort, true);
	wake_up(&wf->scan_wq);
	flush_work(&wf->scan_work);
	return 0;
}

/* queued for tx_work, which may sleep for TX credit */
static netdev_tx_t mt6771_ndo_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct mt6771_wifi *wf =
		*(struct mt6771_wifi **)wiphy_priv(ndev->ieee80211_ptr->wiphy);

	if ((!READ_ONCE(wf->connected) && !READ_ONCE(wf->connecting)) ||
	    skb_queue_len(&wf->txq) > 256) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	skb_queue_tail(&wf->txq, skb);
	queue_work(wf->txq_wq, &wf->tx_work);
	return NETDEV_TX_OK;
}

static const struct net_device_ops mt6771_netdev_ops = {
	.ndo_open = mt6771_ndo_open,
	.ndo_stop = mt6771_ndo_stop,
	.ndo_start_xmit = mt6771_ndo_xmit,
	.ndo_validate_addr = eth_validate_addr,
};

/*
 * The one station interface. Freed by the core once unregistered
 * (needs_free_netdev), so that a userspace delete (iwd's DEL_INTERFACE)
 * needs no free of its own.
 */
static struct net_device *mt6771_ndev_alloc(struct mt6771_wifi *wf, const char *name,
					    unsigned char name_assign_type)
{
	struct net_device *ndev;

	ndev = alloc_netdev(0, name, name_assign_type, ether_setup);
	if (!ndev)
		return NULL;
	memset(&wf->wdev, 0, sizeof(wf->wdev));
	wf->wdev.wiphy = wf->wiphy;
	wf->wdev.netdev = ndev;
	wf->wdev.iftype = NL80211_IFTYPE_STATION;
	ndev->ieee80211_ptr = &wf->wdev;
	ndev->netdev_ops = &mt6771_netdev_ops;
	ndev->needs_free_netdev = true;
	SET_NETDEV_DEV(ndev, wiphy_dev(wf->wiphy));
	eth_hw_addr_set(ndev, wf->addr);
	return ndev;
}

static int mt6771_cfg_del_intf(struct wiphy *wiphy, struct wireless_dev *wdev);

/*
 * NEW_INTERFACE: one station interface at a time, as the hardware has one
 * station. iwd deletes the interface it finds and makes its own, so without
 * this it cannot run on the device (nl80211 NEW_INTERFACE unsupported).
 * cfg80211 holds the RTNL and the wiphy mutex here.
 *
 * The probe registers its default interface just after wiphy_register(), so
 * iwd can see the wiphy with no interface, ask for one, and find the default
 * registered by the time its request runs. iwd gives up on the device on
 * that -EBUSY, so a default interface nobody has brought up is replaced by
 * the requested one; an interface that is up stays, and the request fails.
 */
static struct wireless_dev *mt6771_cfg_add_intf(struct wiphy *wiphy, const char *name,
						unsigned char name_assign_type,
						enum nl80211_iftype type,
						struct vif_params *params)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	struct net_device *ndev;
	int ret;

	if (type != NL80211_IFTYPE_STATION)
		return ERR_PTR(-EOPNOTSUPP);
	if (wf->ndev) {
		if (wf->ndev->flags & IFF_UP)
			return ERR_PTR(-EBUSY);
		dev_info(wf->dev, "%s replaced by a requested interface\n",
			 netdev_name(wf->ndev));
		ret = mt6771_cfg_del_intf(wiphy, &wf->wdev);
		if (ret)
			return ERR_PTR(ret);
	}
	ndev = mt6771_ndev_alloc(wf, name, name_assign_type);
	if (!ndev)
		return ERR_PTR(-ENOMEM);
	ret = cfg80211_register_netdevice(ndev);
	if (ret) {
		free_netdev(ndev);
		return ERR_PTR(ret);
	}
	wf->ndev = ndev;
	dev_info(wf->dev, "%s added\n", netdev_name(ndev));
	return &wf->wdev;
}

/*
 * DEL_INTERFACE: the interface goes down first, so that cfg80211 disconnects
 * through the driver while the firmware still holds the BSS; then the link
 * flags clear and the workers drain, after which none of them dereferences
 * wf->ndev, and the interface is unregistered.
 */
static int mt6771_cfg_del_intf(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	struct net_device *ndev = wdev->netdev;

	if (!ndev || ndev != wf->ndev)
		return -EINVAL;
	dev_close(ndev);
	WRITE_ONCE(wf->connecting, false);
	WRITE_ONCE(wf->connected, false);
	cancel_work_sync(&wf->conn_work);
	flush_workqueue(wf->wq);
	flush_workqueue(wf->txq_wq);
	skb_queue_purge(&wf->txq);
	wf->ndev = NULL;
	dev_info(wf->dev, "%s deleted\n", netdev_name(ndev));
	cfg80211_unregister_netdevice(ndev);
	return 0;
}

/*
 * The station address and the 5 GHz switch: a bootloader-set address on the
 * CONSYS node first, then the NVRAM record, then a random one. Returns
 * whether the NVRAM record enables 5 GHz (false without a record, as gen3
 * leaves fgEnable5GBand off when NVRAM is not available).
 */
static bool mt6771_addr_and_nvram(struct mt6771_wifi *wf)
{
	const struct firmware *fw;
	const char *src = NULL;
	bool en5 = false;

	if (!of_get_mac_address(wf->dev->parent->of_node, wf->addr))
		src = "the device tree";

	if (!mtk_consys_request_firmware(&fw, NVRAM_NAME, wf->dev, true)) {
		if (fw->size >= NVRAM_LEN) {
			en5 = fw->data[NVRAM_SUPPORT_5G] && fw->data[NVRAM_ENABLE_5G];
			if (!src && is_valid_ether_addr(fw->data + NVRAM_MAC)) {
				ether_addr_copy(wf->addr, fw->data + NVRAM_MAC);
				src = "the NVRAM record";
			}
			dev_info(wf->dev, "NVRAM record %s: %zu B, 5 GHz support %u enable %u\n",
				 NVRAM_NAME, fw->size, fw->data[NVRAM_SUPPORT_5G],
				 fw->data[NVRAM_ENABLE_5G]);
		} else {
			dev_warn(wf->dev, "NVRAM record %s: %zu B, expected %u: ignored\n",
				 NVRAM_NAME, fw->size, NVRAM_LEN);
		}
		release_firmware(fw);
	} else {
		dev_info(wf->dev, "no NVRAM record (%s)\n", NVRAM_NAME);
	}

	if (src) {
		dev_info(wf->dev, "station address from %s (%s administered)\n",
			 src, is_local_ether_addr(wf->addr) ? "locally" : "globally");
	} else {
		eth_random_addr(wf->addr);
		dev_info(wf->dev, "random locally administered address (no address source)\n");
	}
	return en5;
}

static int mt6771_wifi_probe(struct auxiliary_device *adev,
			     const struct auxiliary_device_id *id)
{
	struct device *dev = &adev->dev;
	struct net_device *ndev;
	struct mt6771_wifi *wf;
	struct wiphy *wiphy;
	bool hw5_off, en5;
	int ret;

	wf = devm_kzalloc(dev, sizeof(*wf), GFP_KERNEL);
	if (!wf)
		return -ENOMEM;
	wf->rx = devm_kzalloc(dev, MTK_CONSYS_WIFI_RX_BUF, GFP_KERNEL);
	if (!wf->rx)
		return -ENOMEM;
	wf->dev = dev;
	wf->cs = mtk_consys_from_wifi(adev);
	mutex_init(&wf->lock);
	mutex_init(&wf->tx_lock);
	mutex_init(&wf->conn_lock);
	init_waitqueue_head(&wf->scan_wq);
	init_waitqueue_head(&wf->tx_wq);
	init_waitqueue_head(&wf->conn_wq);
	INIT_WORK(&wf->conn_work, mt6771_conn_work);
	INIT_WORK(&wf->tx_work, mt6771_tx_work);
	skb_queue_head_init(&wf->txq);
	INIT_WORK(&wf->scan_work, mt6771_scan_work);
	INIT_WORK(&wf->rx_work, mt6771_rx_work);
	INIT_DELAYED_WORK(&wf->poll_work, mt6771_poll_work);
	auxiliary_set_drvdata(adev, wf);

	wf->wq = alloc_ordered_workqueue("mt6771-wifi-rx", 0);
	if (!wf->wq)
		return -ENOMEM;
	wf->txq_wq = alloc_ordered_workqueue("mt6771-wifi-tx", 0);
	if (!wf->txq_wq) {
		destroy_workqueue(wf->wq);
		return -ENOMEM;
	}

	ret = mtk_consys_wifi_start(wf->cs);
	if (ret) {
		dev_err_probe(dev, ret, "RAM code start\n");
		goto err_wq;
	}
	ret = mtk_consys_wifi_init(wf->cs);
	if (ret) {
		dev_err_probe(dev, ret, "start-up queries\n");
		goto err_wq;
	}

	en5 = mt6771_addr_and_nvram(wf);
	hw5_off = mtk_consys_wifi_hw_5g_disabled(wf->cs);
	dev_info(dev, "5 GHz: %s (firmware disabled %u, NVRAM enable %u)\n",
		 !hw5_off && en5 ? "on" : "off", hw5_off, en5);

	wiphy = wiphy_new(&mt6771_cfg_ops, sizeof(wf));
	if (!wiphy) {
		ret = -ENOMEM;
		goto err_wq;
	}
	*(struct mt6771_wifi **)wiphy_priv(wiphy) = wf;
	wf->wiphy = wiphy;
	set_wiphy_dev(wiphy, dev);
	memcpy(wiphy->perm_addr, wf->addr, ETH_ALEN);
	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wiphy->max_scan_ssids = SCAN_SSID_MAX;
	wiphy->max_scan_ie_len = 0;
	wiphy->cipher_suites = mt6771_ciphers;
	wiphy->n_cipher_suites = ARRAY_SIZE(mt6771_ciphers);

	memcpy(wf->channels2, mt6771_channels_2ghz, sizeof(wf->channels2));
	wf->band2.band = NL80211_BAND_2GHZ;
	wf->band2.channels = wf->channels2;
	wf->band2.n_channels = ARRAY_SIZE(wf->channels2);
	wf->band2.bitrates = mt6771_rates;
	wf->band2.n_bitrates = ARRAY_SIZE(mt6771_rates);
	wiphy->bands[NL80211_BAND_2GHZ] = &wf->band2;

	if (!hw5_off && en5) {
		memcpy(wf->channels5, mt6771_channels_5ghz, sizeof(wf->channels5));
		wf->band5.band = NL80211_BAND_5GHZ;
		wf->band5.channels = wf->channels5;
		wf->band5.n_channels = ARRAY_SIZE(wf->channels5);
		wf->band5.bitrates = RATES_OFDM;
		wf->band5.n_bitrates = N_RATES_OFDM;
		wiphy->bands[NL80211_BAND_5GHZ] = &wf->band5;
	}

	ret = wiphy_register(wiphy);
	if (ret) {
		dev_err(dev, "wiphy_register: %d\n", ret);
		goto err_free_wiphy;
	}

	/*
	 * The default station interface, registered as cfg80211 asks of a driver: under the
	 * RTNL and the wiphy lock, which NL80211_CMD_NEW_INTERFACE (mt6771_cfg_add_intf) and
	 * DEL_INTERFACE also hold. The wiphy is visible from wiphy_register() on, and iwd
	 * deletes and re-adds the interface as soon as it sees it; registering this one with
	 * a bare register_netdev() let iwd's add run on the same wdev at the same time, and
	 * the two deadlocked in cfg80211's netdev notifier (iwd blocked, then the probe's
	 * register_netdev() gave -EINTR after 189 s and the hung-task panic rebooted the
	 * tablet). If iwd added one first, it is the interface and this adds none.
	 */
	rtnl_lock();
	wiphy_lock(wiphy);
	ndev = wf->ndev;
	if (!ndev) {
		ndev = mt6771_ndev_alloc(wf, "wlan%d", NET_NAME_ENUM);
		ret = ndev ? cfg80211_register_netdevice(ndev) : -ENOMEM;
		if (ret) {
			if (ndev)
				free_netdev(ndev);
			ndev = NULL;
		} else {
			wf->ndev = ndev;
		}
	}
	wiphy_unlock(wiphy);
	rtnl_unlock();
	if (!ndev) {
		dev_err(dev, "register_netdev: %d\n", ret);
		goto err_unreg_wiphy;
	}

	if (use_irq) {
		/* set first: start's own notify runs rx_work, which must rearm */
		wf->irq = true;
		ret = mtk_consys_wifi_irq_start(wf->cs, mt6771_rx_notify, wf);
		if (ret) {
			wf->irq = false;
			dev_warn(dev, "no RX interrupt (%d): polling during scans\n", ret);
		}
	}
	dev_info(dev, "%s registered on %s, RX by %s\n", netdev_name(ndev),
		 wiphy_name(wiphy), wf->irq ? "interrupt" : "polling");
	if (devm_device_add_group(dev, &mt6771_group))
		dev_warn(dev, "no txtest attribute\n");
	return 0;

err_unreg_wiphy:
	wiphy_unregister(wiphy);
err_free_wiphy:
	wiphy_free(wiphy);
	wf->wiphy = NULL;
err_wq:
	destroy_workqueue(wf->txq_wq);
	destroy_workqueue(wf->wq);
	return ret;
}

static void mt6771_wifi_remove(struct auxiliary_device *adev)
{
	struct mt6771_wifi *wf = auxiliary_get_drvdata(adev);

	WRITE_ONCE(wf->scan_abort, true);
	wake_up(&wf->scan_wq);
	cancel_work_sync(&wf->conn_work);
	/* no worker reaches wf->ndev once the link flags are clear and they drain */
	WRITE_ONCE(wf->connecting, false);
	WRITE_ONCE(wf->connected, false);
	flush_workqueue(wf->wq);
	flush_workqueue(wf->txq_wq);
	/*
	 * As NL80211_CMD_DEL_INTERFACE does it: the interface closed under the RTNL
	 * alone, since cfg80211's GOING_DOWN notifier takes the wiphy lock itself,
	 * then unregistered under both, so DEL_INTERFACE cannot unregister it too.
	 */
	rtnl_lock();
	if (wf->ndev)
		dev_close(wf->ndev);
	wiphy_lock(wf->wiphy);
	if (wf->ndev)
		cfg80211_unregister_netdevice(wf->ndev);	/* freed by the core: needs_free_netdev */
	wf->ndev = NULL;
	wiphy_unlock(wf->wiphy);
	rtnl_unlock();
	cancel_work_sync(&wf->scan_work);
	if (wf->scan_req) {
		struct cfg80211_scan_info info = { .aborted = true };

		cfg80211_scan_done(wf->scan_req, &info);
		wf->scan_req = NULL;
	}
	if (wf->irq)
		mtk_consys_wifi_irq_stop(wf->cs);
	WRITE_ONCE(wf->scanning, false);
	WRITE_ONCE(wf->connecting, false);
	WRITE_ONCE(wf->connected, false);
	cancel_delayed_work_sync(&wf->poll_work);
	destroy_workqueue(wf->txq_wq);
	skb_queue_purge(&wf->txq);
	kfree(wf->sme_ie);
	kfree(wf->assoc_req);
	kfree(wf->assoc_resp_ie);
	destroy_workqueue(wf->wq);
	wiphy_unregister(wf->wiphy);
	wiphy_free(wf->wiphy);
}

static const struct auxiliary_device_id mt6771_wifi_ids[] = {
	{ .name = "mtk_consys.wifi" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, mt6771_wifi_ids);

static struct auxiliary_driver mt6771_wifi_driver = {
	.probe = mt6771_wifi_probe,
	.remove = mt6771_wifi_remove,
	.id_table = mt6771_wifi_ids,
};
module_auxiliary_driver(mt6771_wifi_driver);

MODULE_DESCRIPTION("MediaTek MT6771 CONSYS Wi-Fi (cfg80211 FullMAC, scan)");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(MTK_CONSYS_FW_PKG("mt6771_wifi_nvram"));
MODULE_FIRMWARE(NVRAM_NAME);
