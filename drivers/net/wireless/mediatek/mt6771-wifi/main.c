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
/*
 * The phy type is two different things and they are not interchangeable. The
 * *set* (the STA record's ucDesiredPhyTypeSet, the BSS record's ucPhyTypeSet) is
 * a bitmask of BIT(index) over ENUM_PHY_TYPE_INDEX_T (wlan_def.h:149-153), and
 * that enum has ERP-without-HR/DSSS at index 2 (wlan_def.h:416-424), so OFDM is
 * index 3 -> bit 0x08 and HT is index 4 -> bit 0x10 (PHY_TYPE_SET_802_11N,
 * wlan_def.h:184). The BSS record's ucNonHTBasicPhyType is the *index*, not the
 * bit. 0x04 is the ERP_P2P bit, which is what the 5 GHz records were claiming.
 */
#define PHY_TYPE_SET_HR_DSSS		0x01
#define PHY_TYPE_SET_ERP		0x02
#define PHY_TYPE_SET_OFDM		0x08
#define PHY_TYPE_SET_HT			0x10	/* wlan_def.h:184 */
#define PHY_TYPE_ERP_INDEX		1
#define PHY_TYPE_OFDM_INDEX		3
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
#define CMD_ID_DEFAULT_KEY_ID		0x08	/* CMD_DEFAULT_KEY: bss idx, key id, unicast,
						 * multicast (include/nic_cmd_event.h:665-670).
						 * gen3 sends it from its own cfg80211 glue
						 * (os/linux/gl_cfg80211.c:317-355) and
						 * wlanoidSetDefaultKey() records the answer on the
						 * BSS -- fgTxBcKeyExist, ucTxDefaultKeyID
						 * (common/wlan_oid.c:10394-10401)
						 */
#define DEFAULT_KEY_CMD_LEN		4
#define GROUP_KEY_ID			0	/* the key id the firmware's own broadcast entry
						 * carries. At auth time it dumps WTIDX 2 as
						 * "Cipher=0 ... RCID=0 KeyID=0" with a healthy
						 * BSS record ("StaIdx=0 ... g_ucBCKey=2"), and
						 * rewriting that entry with cfg80211's index --
						 * iwd's own, 1 here, which the stock supplicant
						 * would have taken from the AP's key descriptor
						 * -- is what turns the record into the all-254
						 * ERROR with the bytes accepted. A group key's id
						 * is the entry's rx key id (common/wlan_oid.c:2617,
						 * :2652) and 0..3 is what the firmware's own
						 * handling accepts (nic/nic_cmd_event.c:2189)
						 */
#define CIPHER_SUITE_CCMP		4	/* include/nic/nic_rx.h */
#define EAPOL_DONE_MS			1000
#define CONN_FRAME_MS			1000	/* auth / assoc response wait */
#define LISTEN_INTERVAL			10

/*
 * HT20 (802.11n) on the join. The two elements are taken from the target BSS's IEs
 * and from the association response exactly as gen3 takes them (mgmt/rlm.c:1118-1198
 * for the AP's HT block, nic/que_mgt.c:4346-4378 for QoS); every value the driver
 * sends is a gen3 default and is cited where it is used. ELEM_ID_HT_OP is 61
 * (mac.h:865); the lengths are what gen3 requires before it trusts an element
 * (sizeof(IE_HT_CAP_T) - 2 and sizeof(IE_HT_OP_T) - 2, mac.h:1014,1206).
 */
#define IE_HT_CAP_LEN			26
#define IE_HT_OP_LEN			22
#define WMM_OUI_TYPE			2	/* VENDOR_OUI_TYPE_WMM, mac.h:1362 */
#define WMM_OUI_SUBTYPE_INFO		0x00	/* mac.h:1379 */
#define WMM_OUI_SUBTYPE_PARAM		0x01	/* mac.h:1380 */
#define IE_WMM_PARAM_LEN		24	/* the IE_LEN gen3 requires before it trusts a
					 * WMM Parameter IE (que_mgt.c:4288,4459): OUI(3),
					 * OUI type, OUI subtype, version, QoS info, reserved,
					 * then four 4-byte AC records -- which is what the
					 * kernel's own ieee80211_wmm_param_ie says the body is
					 * (include/linux/ieee80211.h:1272-1285)
					 */
#define IE_WMM_INFO_LEN			7	/* OUI(3), type, subtype, version, QoS info
					 * (que_mgt.c:4304,4716)
					 */
#define WMM_IE_QOS_INFO			6	/* the body offsets of that same struct */
#define WMM_IE_AC			8	/* AC records follow, in the order BE, BK,
					 * VI, VO (que_mgt.h:616-622, and the comment at
					 * include/linux/ieee80211.h:1282)
					 */
#define WMM_AC_STEP			4	/* WMM_AC_PARAM_T, que_mgt.h:541-544 */
#define WMM_AIFSN(a)			((a)[0] & GENMASK(3, 0))	/* que_mgt.h:186 */
#define WMM_ACM(a)			(((a)[0] & BIT(4)) ? 1 : 0)	/* que_mgt.h:187 */
#define WMM_CW_MIN(ecw)			(BIT((ecw) & GENMASK(3, 0)) - 1)	/* 200, 4633 */
#define WMM_CW_MAX(ecw)			(BIT(((ecw) & GENMASK(7, 4)) >> 4) - 1) /* 201,202,4631 */
#define WMM_SET_CNT(qi)			((qi) & GENMASK(3, 0))	/* que_mgt.h:165 */
#define WMM_AC_NUM			4	/* WMM_AC_INDEX_NUM, que_mgt.h:616-622 */
#define WMM_AC_LEN			10	/* sizeof(AC_QUE_PARMS_T), que_mgt.h:606-613 */
#define WMM_CMD_LEN			44	/* sizeof(CMD_UPDATE_WMM_PARMS_T),
					 * que_mgt.h:658-663
					 */
#define WMM_CMD_BSS_INDEX		40	/* ucBssIndex, que_mgt.h:660 */
#define WMM_CMD_IS_QBSS			41	/* fgIsQBSS, que_mgt.h:661 */
#define CMD_ID_UPDATE_WMM_PARMS		0x1d	/* nic_cmd_event.h:335 */
#define HT_OP_INFO1_SCO			GENMASK(1, 0)		/* mac.h:1208 */
#define HT_OP_INFO1_STA_CHNL_WIDTH	BIT(2)			/* mac.h:1209 */
#define HT_OP_INFO1_RIFS_MODE		BIT(3)			/* mac.h:1210 */
#define HT_OP_INFO2_HT_PROTECTION	GENMASK(1, 0)		/* mac.h:1212 */
#define HT_OP_INFO2_NON_GF_HT_STA	BIT(2)			/* mac.h:1213 */
#define GF_MODE_PROTECT			1	/* ENUM_GF_MODE_T, rlm_protection.h:65-71 */
#define RIFS_MODE_DISALLOWED		1	/* rlm_protection.h:73-77 */

/*
 * ---------------------- RX BA sessions and the reorder window ---------------
 *
 * The firmware does not reorder. It takes the AP's ADDBA, answers it, and hands
 * every MPDU to the host, whose driver owns the reordering entity:
 * nic/nic_rx.c:1985-1993 routes EVENT_ID_RX_ADDBA (0x0a) and EVENT_ID_RX_DELBA
 * (0x0b) to the queue manager, which builds the per-TID window there
 * (qmHandleEventRxAddBa(), que_mgt.c:3678-3718, and the two calls to
 * qmProcessPktWithReordering() at que_mgt.c:2806,2823). Nothing is answered to the
 * ADDBA event: it is Unsolicited (include/nic_cmd_event.h:460-461) and the handler
 * sends no command. The one ADDBA command, CMD_ID_ADDBA_REJECT (0x20), is a global
 * on/off the OID layer uses to make the firmware refuse incoming ADDBAs
 * (common/wlan_oid.c:9197-9227, CMD_ADDBA_REJECT_T at include/nic/que_mgt.h:670-673),
 * not a per-session reply, so a host that ignores the events does not stall the
 * session: the firmware keeps sending and the vendor's own data path passes the
 * MPDUs straight up -- "AMPDU from STA[..] TID[..] without BA agreement,
 * no-reordering" (que_mgt.c:2905-2910). Out-of-order and duplicated frames reach the
 * stack, which is what the window below is for. gen3 sends no BAR either: the
 * firmware originates the BA and the BARs of its own TX sessions.
 */
#define BA_TID_NUM			8	/* CFG_RX_MAX_BA_TID_NUM, nic_rx.h:49 */
#define BA_WIN_INC			4	/* CFG_RX_BA_INC_SIZE, config.h:411 */
#define BA_TRACE_FRAMES			20	/* data frames printed after an ADDBA, so a
						 * device run shows which branch they take
						 */
#define SEQ_NUM_COUNT			4096	/* MAX_SEQ_NO_COUNT, nic_rx.h:42 */
#define SEQ_NUM_HALF			2048	/* HALF_SEQ_NO_COUNT, nic_rx.h:45 */
#define BA_MISS_TIMEOUT_MS		200	/* DEFAULT_QM_RX_BA_ENTRY_MISS_TIMEOUT_MS,
						 * que_mgt.h:206; the low-latency OID
						 * drops it to 50 (wlan_oid.c:12404)
						 */
#define RXD_TID				9	/* ucTidSecMode (nic_rx.h:468) as
						 * HAL_RX_STATUS_GET_TID reads it
						 * (nic_rx.h:704) with RX_STATUS_TID_MASK
						 * = BITS(0,3) (nic_rx.h:134)
						 */
#define RXD_G4_FRAMECTL			0	/* u2FrameCtl inside
						 * HW_MAC_RX_STS_GROUP_4_T, nic_rx.h:483-485:
						 * for a header-translated frame the firmware
						 * puts the 802.11 frame control here, and it is
						 * what HAL_RX_STATUS_GET_FRAME_CTL_FIELD reads
						 * (nic_rx.h:760, used at nic_rx.c:561)
						 */
#define RXD_G4_SEQFRAG			8	/* u2SeqFrag in the same struct: DW6, eight
						 * bytes into the group (nic_rx.h:483-490),
						 * which is what HAL_RX_STATUS_GET_SEQFrag_NUM
						 * returns (nic_rx.h:768) and gen3 takes the
						 * window's number from (nic_rx.c:560,
						 * que_mgt.c:2913). It was 4, which is
						 * aucTA[2..3]: every frame of a session came in
						 * with the same "sequence number", two octets of
						 * the AP's MAC address
						 */
#define RXD_BSSID			7	/* ucBssid (HW_MAC_RX_DESC_T, nic_rx.h:460-471);
						 * its two low bits are the payload format
						 */
#define RXD_PAYLOAD_FORMAT(w)		((w) & 0x3)	/* RX_STATUS_PAYLOAD_FORMAT_MASK
						 * BITS(0,1) at OFFSET 0 (nic_rx.h:127-128),
						 * read by HAL_RX_STATUS_GET_PAYLOAD_FORMAT
						 * (nic_rx.h:697-698)
						 */
#define RX_PF_MSDU			0	/* RX_PAYLOAD_FORMAT_MSDU, nic_rx.h:68 */
#define RX_PF_LAST_SUB			1	/* RX_PAYLOAD_FORMAT_LAST_SUB_AMSDU,
						 * nic_rx.h:70
						 */
#define RX_PF_MIDDLE_SUB		2	/* RX_PAYLOAD_FORMAT_MIDDLE_SUB_AMSDU,
						 * nic_rx.h:71
						 */
#define RX_PF_FIRST_SUB			3	/* RX_PAYLOAD_FORMAT_FIRST_SUB_AMSDU,
						 * nic_rx.h:69
						 */
#define RX_STATUS_SEQ_SHIFT		4	/* RX_STATUS_SEQ_NUM_OFFSET, nic_rx.h:178,
						 * the same shift as MASK_SC_SEQ_NUM_OFFSET
						 * (mac.h:447)
						 */
#define EVENT_ID_RX_ADDBA		0x0a	/* nic_cmd_event.h:460 */
#define EVENT_ID_RX_DELBA		0x0b	/* nic_cmd_event.h:461 */
#define EVENT_ID_CHECK_BUBBLE		0x2a	/* nic_cmd_event.h:492 */
/* The two fields of the block-ack parameter octet (BA_PARAM_SET_TID_MASK and
 * BA_PARAM_SET_BUFFER_SIZE_MASK, mac.h:808-811). The u16 casts are not cosmetic:
 * GENMASK() is unsigned long, and these are the only BA masks read straight into a
 * %u argument, so without them -Wformat rejects every print of them (the +ADDBA
 * dev_info, and the window size derived from the buffer size).
 */
#define BA_PARAM_TID(p)			((u16)(((p) & GENMASK(5, 2)) >> 2))
#define BA_PARAM_SIZE(p)		((u16)(((p) & GENMASK(15, 6)) >> 6))
#define BA_PARAM_POLICY(p)		((u16)(((p) & BIT(1)) >> 1))	/*
						 * BA_PARAM_SET_ACK_POLICY_MASK is BIT(1)
						 * at OFFSET 1 (include/nic/mac.h:806-807),
						 * with BA_PARAM_SET_ACK_POLICY_IMMEDIATE_BA 1
						 * and ..._DELAYED_BA 0 (mac.h:813-814). The
						 * vendor reads this bit and refuses a request
						 * that is not immediate: "Only Immediate_BA is
						 * supported", then `fgIsReqAccepted = FALSE;`
						 * with the comment that it will send an ADDBA_RSP
						 * with DECLINED -- que_mgt.c:6038-6045. We have
						 * never looked at it, and a session opened under
						 * a delayed policy is one in which nobody owes
						 * the AP a BlockAck until the delayed timer says
						 * so.
						 */

/* the sequence number a buffered frame is waiting on, kept in skb->cb */
struct mt6771_rx_cb {
	u16 sn;
};
#define MT6771_SKB_CB(skb) ((struct mt6771_rx_cb *)((skb)->cb))

/* RX_BA_ENTRY_T (include/nic/que_mgt.h:298-322), the list in place of its QUE_T */
struct mt6771_ba {
	bool valid;
	u16 win_start, win_end, win_size;
	bool waiting_ssn;		/* fgIsWaitingForPktWithSsn, que_mgt.h:52 */
	bool has_bubble;
	u16 first_bubble;
	u16 last_sn;				/* the number most recently delivered on this
						 * session: an A-MSDU's subframes share one
						 * number, so a middle or last subframe that
						 * arrives after its first has gone out is
						 * recognised here and not judged old
						 */
	bool last_sn_valid;
	unsigned long miss_from;	/* g_arMissTimeout; 0 = nothing waiting */
	struct sk_buff *head, *tail;	/* the sorted rReOrderQue */
	u16 queued;
};

/*
 * AC_QUE_PARMS_T (include/nic/que_mgt.h:606-613): one access category of the AP's
 * WMM Parameter element once mqmFillAcQueParam() (que_mgt.c:4623-4638) has derived
 * it. Index 0..3 is BE, BK, VI, VO (ENUM_WMM_ACI_T, que_mgt.h:616-622), the order
 * the element's four records arrive in, so the copy into the command is positional.
 */
struct mt6771_ac {
	u16 cwmin, cwmax, txop, aifsn;
	u8 guard, acm;
};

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
	bool bss_dirty;			/* the firmware still holds BSS 0 active: an AP
					 * deauth sets this on the RX workqueue, where no
					 * command can be waited for, and the next join
					 * deactivates before it activates again
					 */
	/* DEBUG ONLY: the next join dies at the fail: path, armed by the sysfs knob
	 * beside txtest
	 */
	bool fail_join;
	/* DEBUG ONLY: the next join is a legacy station, armed by the sysfs knob beside
	 * fail_join; it is the control arm for the HT throughput measurement
	 */
	bool ht_off;
	/* DEBUG ONLY, drop before landing: seconds to tell the firmware for keep-alive,
	 * overriding what the AP advertised. 0 leaves the AP's own value in charge.
	 */
	u16 keepalive_s;
	/* DEBUG ONLY, drop before landing: stay awake. Armed, the next joins ask for no listen
	 * interval -- 0 in the association request (the field is LISTEN_INTERVAL 10 otherwise)
	 * and 0 in the station record -- which is the only "do not age me out" signal the host
	 * puts on the wire. This vendor drop has no host-side power-save command to send
	 * (no match for CMD_ID_SET_PMID, nicUpdatePowerSavingClientFunction,
	 * wlanUpdatePowerSetting or POWER_MODE_CAM anywhere in gen3), so if the 330 s drops
	 * survive this, the dozing is the firmware's and the question leaves the driver.
	 */
	bool ps_off;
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
	/* HT20: the AP's HT Capabilities (45) and HT Operation (61) elements, read
	 * from its beacon or probe response in .connect, and the QoS decision its
	 * IEs give (fgIsQoS in gen3)
	 */
	bool ht_ap;			/* the AP sent an HT Capabilities element */
	u16 ap_ht_cap;
	u8 ap_ht_ampdu;
	/* The AP's idle budget, from its BSS Max Idle Period element (id 90). gen3 labels
	 * that element "AP Keep-Alive parameters" (include/nic/mac.h:871) and copies it into
	 * the STA record's u2KeepAliveDuration (mgmt/cnm_mem.c:967-968), which is how the
	 * firmware keeps an idle link warm for us. 0 means the AP advertised none, which on
	 * the vendor STA path is also 0 (only the GO path sets it, mgmt/p2p_role_fsm.c:1551).
	 */
	u16 ap_max_idle;	/* the element's u2MaxIdlePeriod, unit 1000 TU */
	u8 ap_idle_opt;		/* its ucIdleOption, BIT(0) protected keep-alive required */
	/* Every management frame our AP sent that reached the host, counted from power-on.
	 * The reason-7 age-outs print no `link: deauth' line at all, so the open question is
	 * whether the frame never reached us or reached us and fell through the tests in
	 * mt6771_conn_frame(); these three numbers answer it without a second guess.
	 */
	u32 rx_mgmt_deauth;
	u32 rx_mgmt_disassoc;
	u32 rx_mgmt_other;
	u8 ap_ht_mcs[IEEE80211_HT_MCS_MASK_LEN];
	u16 ap_ht_rx_highest;
	u32 ap_ht_tx_rate;
	bool qos_ap;
	bool wmm_supported;		/* a WMM Parameter or Information IE was seen: the
					 * flag gen3 sets in mqmProcessScanResult (4701,4718)
					 * and tests before sending 0x1d (que_mgt.c:4398)
					 */
	bool wmm_param;			/* and one of them carried EDCA parameters, so ac[]
					 * is the AP's own rather than a guess
					 */
	u8 wmm_sc;			/* the AP's Parameter Set Count (que_mgt.c:4469) */
	struct mt6771_ac ac[WMM_AC_NUM];
	u8 ht_protect, ht_gf, ht_rifs, ht_op_info1;
	u16 ht_op_info2, ht_op_info3;
	/* The AP's RX BA sessions, one window per TID. rx_work and ba_work share the
	 * ordered wf->wq, the cfg80211 paths do not, so the table is under its lock.
	 */
	spinlock_t ba_lock;
	struct mt6771_ba ba[BA_TID_NUM];
	struct delayed_work ba_work;
	u32 ba_addba, ba_delba, ba_hold, ba_dup, ba_drop, ba_flushed, ba_nosn, ba_noqos;
	u32 ba_policy_delay;			/* ADDBAs accepted under a delayed-BA policy:
						 * gen3 declines those (que_mgt.c:6038-6045)
						 */
	u32 link_kicks, link_ignored;		/* Deauth/Disassoc acted on, and the ones
						 * refused because there was no link to end
						 * (mt6771_conn_frame())
						 */
	u8 ba_trace;				/* data frames still traced after an ADDBA */
	/* frames from the AP while joining, set by rx_work */
	bool auth_got, assoc_got;
	u16 auth_status, assoc_status, assoc_aid;
	u8 *assoc_resp_ie;
	size_t assoc_resp_ie_len;
	/* What the join knew about the AP when it found it: cfg80211 ages its entry out
	 * 60 s after the last inform, and .connect needs three things
	 * cfg80211_connect_params does not carry -- the AP's capability, its beacon
	 * interval, and its beacon IEs (the supported rates, HT Cap, HT Operation, the
	 * WMM Parameter IE and the TIM that sets the DTIM period). Snapshotted in
	 * .connect on a join that found the entry, read back by
	 * mt6771_join_from_saved() on a rejoin that does not; under wf->lock.
	 */
	u8 *ap_ie;
	size_t ap_ie_len;
	u8 ap_bssid[ETH_ALEN];
	u16 ap_cap;
	u16 ap_beacon_int;
	u8 ap_chan;
	enum nl80211_band ap_band;
	u32 rx_beacons_conn;			/* beacons of our BSS while connected */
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
	bool default_key_seen;		/* CMD_ID_DEFAULT_KEY_ID has been sent for this
					 * connection, whichever path sent it
					 */
	/* cfg80211's key flush calls .del_key once per key index -- on the F3, six
	 * calls naming the one group key -- and the firmware holds exactly one key of
	 * each kind, so a removal is sent once per installed key. Cleared when a key is
	 * installed and at the join. cfg80211's key ops all run under the wiphy mutex.
	 */
	bool ptk_removed, gtk_removed;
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
 * BMC WTBL index 0. It is one command and ucActive is the only field that differs:
 * gen3 sends it zeroed when the AIS link goes away with no new connection behind it
 * (mgmt/ais_fsm.c:1049-1055, nicDeactivateNetwork() at nic/nic.c:1520-1545, the
 * vendor's own comment above the call reads "sync with firmware"). Without the
 * deactivation the firmware keeps its own idea of the link -- after an iwctl
 * disconnect on the F3 it went on printing "STA[0]BSS[0]type[0x41]ST[2]...AID[4]"
 * and "pmSetAllBcn2Mcu: Fail! Bss 0 active 1, connected 1", and a join into that
 * state was never answered.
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
	/* The vendor's nicActivateNetwork() seeks the BSS's broadcast entry and names
	 * the index it got (nic/nic.c:1479-1489). We have no allocation table to seek
	 * in, so the only honest value is the one that means "allocate your own":
	 * every build that named 2 here has carried no data, and the one boot that
	 * did -- an address by DHCP, ping 20 of 20, 3437967 B/s -- named 0 in all
	 * three BSS commands. The group key still goes on AP_BMC_WLAN_INDEX, which is
	 * what that working boot did too.
	 */
	c[10] = BMC_WLAN_INDEX;		/* ucBMCWlanIndex: the same value in both
					 * directions, so the pair names one entry
					 * (nic.c:1539 names the entry it frees,
					 * :1559-1560 only then WTBL_RESERVED_ENTRY)
					 */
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

/* The mirror flag travels with the command, so no caller can send one and keep the other */
static int mt6771_bss_deactivate(struct mt6771_wifi *wf)
{
	int ret = mt6771_bss_ctrl(wf, false);

	if (!ret)
		wf->bss_active = false;		/* the next join activates it again */
	return ret;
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
	/* While connected these are the only frames the firmware gives us from our AP, so
	 * the inform below is what would keep cfg80211's entry from ageing out -- and
	 * the count is what a run reads to learn whether they reach us at all, since a
	 * rejoin 65 s into a connection still found the entry gone. The AP's own
	 * parameters are snapshotted once, at the join that found them, in
	 * mt6771_cfg_connect(): copying them here would be a kmemdup and a mutex on
	 * every beacon, about ten a second, paid against the power saving the
	 * firmware's beacon filter is for.
	 */
	if (READ_ONCE(wf->connected) && ether_addr_equal(mgmt->bssid, wf->bssid))
		wf->rx_beacons_conn++;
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

/*
 * cat fail_join, echo 1 > fail_join: DEBUG ONLY, drop before landing, and nothing
 * else depends on it. Since 054cfe0b31d22 no run has produced a join that dies
 * before cfg80211_connect_result(), which is the only path where that commit's
 * deactivate of BSS 0 runs -- round B1 on the F3 let the consys scan finish 1.7 s
 * ahead of the disconnect, so the channel was free, the join was granted, and the
 * arm stayed unexercised. This kills exactly one join, from one echo, at a point a
 * real failure reaches: after the activation, before the channel is asked for.
 * The AP is not made to ignore us and the phone does not move. echo 1 arms the next
 * join, echo 0 disarms, and the arm clears itself when the join takes it.
 */
static ssize_t fail_join_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(wf->fail_join));
}

static ssize_t fail_join_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);
	bool arm;
	int ret;

	ret = kstrtobool(buf, &arm);
	if (ret)
		return ret;
	WRITE_ONCE(wf->fail_join, arm);
	dev_info(dev, "fail_join armed %u\n", arm);
	return count;
}
static DEVICE_ATTR_RW(fail_join);

/*
 * cat ht_off, echo 1 > ht_off: DEBUG ONLY, drop before landing, and nothing else
 * depends on it. The HT path has no control arm: the throughput question this lane
 * exists for needs the same build, the same AP and the same phone on both sides of
 * it, and the only difference that answers it is whether the station associates as
 * HT. One arm of one join, like fail_join: echo 1 arms the next join, echo 0
 * disarms, and the join clears the arm itself, so the join after it is HT again. It
 * clears wf->ht_ap, which is what every HT decision in the driver is keyed off --
 * the association request's HT Capabilities element, the StaRec's HT block, and the
 * HT bit of the phy set in the BSS info -- so a legacy join is the absence of those
 * three, which is what gen3's legacy station is, and not a second set of branches.
 * The AP still advertises HT; the firmware is not told otherwise about the AP, only
 * about us.
 */
static ssize_t ht_off_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(wf->ht_off));
}

static ssize_t ht_off_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);
	bool arm;
	int ret;

	ret = kstrtobool(buf, &arm);
	if (ret)
		return ret;
	WRITE_ONCE(wf->ht_off, arm);
	dev_info(dev, "ht_off armed %u\n", arm);
	return count;
}
static DEVICE_ATTR_RW(ht_off);

/*
 * cat keepalive, echo 60 > keepalive: DEBUG ONLY, drop before landing. The seconds we
 * tell the firmware to keep an idle link warm, overriding the AP's advertised max-idle
 * (u2KeepAliveDuration, include/nic_cmd_event.h:1374). It exists because the vendor's
 * STA path has no default of its own -- if the AP advertises no BSS Max Idle Period the
 * vendor sends 0 too -- so whether a nonzero period stops the AP's fixed-period reason-7
 * deauth has to be measured, not assumed. 0 hands the decision back to the AP.
 */
static ssize_t keepalive_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(wf->keepalive_s));
}

static ssize_t keepalive_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);
	unsigned int v;
	int ret;

	ret = kstrtouint(buf, 10, &v);
	if (ret)
		return ret;
	if (v > USHRT_MAX)
		return -ERANGE;
	WRITE_ONCE(wf->keepalive_s, v);
	dev_info(dev, "keepalive set to %u s, taken by the next join\n", v);
	return count;
}
static DEVICE_ATTR_RW(keepalive);

/*
 * cat ps_off, echo 1 > ps_off: DEBUG ONLY, drop before landing. Asks for no listen interval
 * on every join until cleared -- unlike ht_off and keepalive this one does not disarm itself,
 * because the thing being measured is a link that survives (or not) for minutes at a time.
 * The read is the association request's own bytes: with the arm on, the two LE16 fields at
 * offset 4 of the request and 10 of the station record are 0 instead of 10, and the reason-7
 * age-out either follows the AP's timer or does not.
 */
static ssize_t ps_off_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(wf->ps_off));
}

static ssize_t ps_off_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct mt6771_wifi *wf = dev_get_drvdata(dev);
	bool arm;
	int ret;

	ret = kstrtobool(buf, &arm);
	if (ret)
		return ret;
	WRITE_ONCE(wf->ps_off, arm);
	dev_info(dev, "ps_off armed %u, every join until cleared\n", arm);
	return count;
}
static DEVICE_ATTR_RW(ps_off);

static struct attribute *mt6771_attrs[] = {
	&dev_attr_txtest.attr,
	&dev_attr_fail_join.attr,
	&dev_attr_ht_off.attr,
	&dev_attr_keepalive.attr,
	&dev_attr_ps_off.attr,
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

/*
 * The AP's HT Capabilities element (45), as rlmUpdateStaRecByAis() copies it into
 * the AP's STA record (rlm.c:1123-1162, sent by cnmStaSendUpdateCmd() at
 * cnm_mem.c:905-937): only at its exact length, and verbatim, because the firmware
 * does the rate control from it. The Supported MCS Set field is struct
 * ieee80211_mcs_info (linux/ieee80211-ht.h:78-83), octet for octet gen3's
 * SUP_MCS_SET_FIELD (mac.h:2110-2114): 10 bytes of Rx MCS bitmask, the Rx highest
 * supported rate, then the TX rate information.
 */
static void mt6771_parse_ht_cap(struct mt6771_wifi *wf, const u8 *ies, size_t len)
{
	const struct element *e;

	wf->ht_ap = false;
	for_each_element(e, ies, len) {
		const struct ieee80211_ht_cap *ht;

		if (e->id != WLAN_EID_HT_CAPABILITY || e->datalen != IE_HT_CAP_LEN)
			continue;
		ht = (const struct ieee80211_ht_cap *)e->data;
		wf->ap_ht_cap = le16_to_cpu(ht->cap_info);
		wf->ap_ht_ampdu = ht->ampdu_params_info;
		memcpy(wf->ap_ht_mcs, ht->mcs.rx_mask, sizeof(wf->ap_ht_mcs));
		wf->ap_ht_rx_highest = le16_to_cpu(ht->mcs.rx_highest);
		wf->ap_ht_tx_rate = get_unaligned_le32(e->data + 15);
		wf->ht_ap = true;
		break;
	}
}

/*
 * The AP's HT Operation element (61): gen3 keeps its three information words for
 * the BSS (rlm.c:1174-1179) and derives the protection, greenfield and RIFS modes
 * from them (rlm.c:1184-1198), which rlmFillSyncCmdParam() then puts in the BSS
 * record's RLM block (rlm.c:1736-1743). This driver is HT20, so it takes gen3's own
 * 20 MHz branch: HT_OP_INFO1_SCO and HT_OP_INFO1_STA_CHNL_WIDTH come out of Info 1
 * (rlm.c:1180-1181), which is what leaves the BSS's eBssSCO at CHNL_EXT_SCN (0) for
 * the RLM ucRfSco field. Without the element all of them stay 0, which is the
 * zeroed BSS descriptor gen3 starts from.
 */
static void mt6771_parse_ht_op(struct mt6771_wifi *wf, const u8 *ies, size_t len)
{
	const struct element *e;

	wf->ht_op_info1 = 0;
	wf->ht_op_info2 = 0;
	wf->ht_op_info3 = 0;
	wf->ht_protect = 0;
	wf->ht_gf = 0;
	wf->ht_rifs = 0;
	for_each_element(e, ies, len) {
		u8 info1;

		if (e->id != WLAN_EID_HT_OPERATION || e->datalen != IE_HT_OP_LEN)
			continue;
		/* payload: primary channel, HT Parameters, Info 2, Info 3 */
		info1 = e->data[1];
		wf->ht_op_info2 = get_unaligned_le16(e->data + 2);
		wf->ht_op_info3 = get_unaligned_le16(e->data + 4);
		wf->ht_protect = wf->ht_op_info2 & HT_OP_INFO2_HT_PROTECTION;
		wf->ht_gf = (wf->ht_op_info2 & HT_OP_INFO2_NON_GF_HT_STA) ?
			   GF_MODE_PROTECT : 0;
		wf->ht_rifs = (info1 & HT_OP_INFO1_RIFS_MODE) ? 0 : RIFS_MODE_DISALLOWED;
		wf->ht_op_info1 = info1 & ~(HT_OP_INFO1_SCO | HT_OP_INFO1_STA_CHNL_WIDTH);
		break;
	}
}

/*
 * Whether the AP is a QoS AP: gen3 clears fgIsQoS and then sets it only on a WMM
 * Parameter IE (IE_LEN 24), a WMM Information IE (IE_LEN 7), or -- because "some AP
 * won't put the WMM IE if client is 802.11n" -- an HT Capabilities element
 * (que_mgt.c:4346,4288-4307,4374-4377). That one field goes to the STA record's
 * ucIsQoS (cnm_mem.c:930) and to the BSS record's ucIsQBSS, which gen3 takes from
 * the same place (ais_fsm.c:3485, nic/nic.c:1604). The vendor IE is 221 with OUI
 * 00-50-F2, then the OUI type and subtype (que_mgt.h:816-818).
 */
static bool mt6771_is_qos_ap(const u8 *ies, size_t len)
{
	static const u8 wfa_oui[3] = { 0x00, 0x50, 0xf2 };
	const struct element *e;

	for_each_element(e, ies, len) {
		if (e->id == WLAN_EID_HT_CAPABILITY && e->datalen == IE_HT_CAP_LEN)
			return true;
		if (e->id != WLAN_EID_VENDOR_SPECIFIC || e->datalen < 5 ||
		    memcmp(e->data, wfa_oui, sizeof(wfa_oui)) ||
		    e->data[3] != WMM_OUI_TYPE)
			continue;
		if (e->data[4] == WMM_OUI_SUBTYPE_PARAM &&
		    e->datalen == IE_WMM_PARAM_LEN)
			return true;
		if (e->data[4] == WMM_OUI_SUBTYPE_INFO &&
		    e->datalen == IE_WMM_INFO_LEN)
			return true;
	}
	return false;
}

/*
 * The AP's EDCA parameters, from its WMM Parameter element, exactly as gen3 takes
 * them: the length gate and the ACI/AIFSN, ECW and TXOP fields are what
 * mqmParseAssocRspWmmIe() and mqmProcessScanResult() read (que_mgt.c:4286-4306,
 * 4699-4722); each value is derived by mqmFillAcQueParam() (que_mgt.c:4623-4638) --
 * AIFSN out of the low nibble, ACM out of bit 4, CW as BIT(ECW)-1 on both halves of
 * the ECW octet, TXOP verbatim, and the flush guard time at its default of 0
 * (TXM_DEFAULT_FLUSH_QUEUE_GUARD_TIME, que_mgt.h:204). gen3 keeps the result in
 * BSS_INFO_T.arACQueParms and hands it to the firmware unchanged (nic.c:2419).
 *
 * force is gen3's fgForceOverride: TRUE for the association response, where the
 * parameters are taken whatever they are (que_mgt.c:4392), FALSE for a beacon, where
 * mqmCompareEdcaParameters() (que_mgt.c:4571-4608) first checks the set count and
 * then, per AC, the ACM, AIFSN, CWmax, CWmin and TXOP, and nothing is re-sent when
 * all of it matches (4442-4445). The WMM Information element carries no EDCA, but it
 * is what tells the vendor the AP is a WMM AP at all (que_mgt.c:4713-4720).
 */
static bool mt6771_parse_wmm_param(struct mt6771_wifi *wf, const u8 *ies, size_t len,
				   bool force)
{
	static const u8 wfa_oui[3] = { 0x00, 0x50, 0xf2 };
	struct mt6771_ac ac[WMM_AC_NUM];
	const struct element *e;

	for_each_element(e, ies, len) {
		const u8 *d = e->data;
		int i;

		if (e->id != WLAN_EID_VENDOR_SPECIFIC || e->datalen < 5 ||
		    memcmp(d, wfa_oui, sizeof(wfa_oui)) || d[3] != WMM_OUI_TYPE)
			continue;
		if (d[4] == WMM_OUI_SUBTYPE_INFO && e->datalen == IE_WMM_INFO_LEN) {
			wf->wmm_supported = true;
			continue;
		}
		if (d[4] != WMM_OUI_SUBTYPE_PARAM || e->datalen != IE_WMM_PARAM_LEN)
			continue;
		for (i = 0; i < WMM_AC_NUM; i++) {
			const u8 *a = d + WMM_IE_AC + i * WMM_AC_STEP;

			ac[i].acm = WMM_ACM(a);
			ac[i].aifsn = WMM_AIFSN(a);
			ac[i].cwmax = WMM_CW_MAX(a[1]);
			ac[i].cwmin = WMM_CW_MIN(a[1]);
			ac[i].txop = get_unaligned_le16(a + 2);
			ac[i].guard = 0;
		}
		if (!force && WMM_SET_CNT(d[WMM_IE_QOS_INFO]) == wf->wmm_sc &&
		    !memcmp(ac, wf->ac, sizeof(ac)))
			return false;
		wf->wmm_sc = WMM_SET_CNT(d[WMM_IE_QOS_INFO]);
		memcpy(wf->ac, ac, sizeof(ac));
		wf->wmm_param = true;
		wf->wmm_supported = true;
		return true;
	}
	return false;
}

/*
 * Our own HT Capabilities element for the association request, as rlmFillHtCapIE()
 * (rlm.c:541-598) composes it for the request's IE table (assoc.c:56).
 * HT_CAP_INFO_DEFAULT_VAL is SUP_CHNL_WIDTH|DSSS_CCK_IN_40M (rlm.h:73-74) and the
 * 20 MHz branch drops both, with DSSS_CCK_40 (rlm.c:571-573); what remains is the
 * receive-feature defaults, every one of them FEATURE_ENABLED: SgiRx gives
 * SHORT_GI_20 (common/wlan_lib.c:5769), LdpcRx gives LDPC_CODING (5772), StbcRx one
 * RX STBC stream (5775), GfRx gives GRN_FLD (5778). So short GI is claimed for 20
 * MHz only, and only because the vendor default says the firmware receives it.
 * A-MPDU is 64 KB with no minimum start spacing (rlm.h:76-77), MCS0-7
 * (rlm.c:575; MCS32 belongs to 40 MHz), Rx highest 0 = "not specify"
 * (mac.h:1147), and TX "MCS set defined" (rlm.h:79-80, mac.h:1136). Extended
 * capabilities, TX beamforming and ASEL are 0: the PCO bits go with the 40 MHz
 * branch (rlm.c:591-593), MFB/HTC/RDG are off in this configuration
 * (rlm.h:82-100) and StaHTBfee is FEATURE_DISABLED (wlan_lib.c:5784).
 */
static size_t mt6771_ht_cap_ie(u8 *p)
{
	struct ieee80211_ht_cap *ht = (void *)(p + 2);

	p[0] = WLAN_EID_HT_CAPABILITY;
	p[1] = IE_HT_CAP_LEN;
	ht->cap_info = cpu_to_le16(IEEE80211_HT_CAP_LDPC_CODING |
				   IEEE80211_HT_CAP_GRN_FLD |
				   IEEE80211_HT_CAP_SGI_20 |
				   (1 << IEEE80211_HT_CAP_RX_STBC_SHIFT));
	ht->ampdu_params_info = IEEE80211_HT_MAX_AMPDU_64K;	/* density 0 */
	memset(&ht->mcs, 0, sizeof(ht->mcs));
	ht->mcs.rx_mask[0] = 0xff;
	ht->mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
	ht->extended_ht_cap_info = cpu_to_le16(0);
	ht->tx_BF_cap_info = cpu_to_le32(0);
	ht->antenna_selection_info = 0;
	return 2 + IE_HT_CAP_LEN;
}

/*
 * The band's HT advertisement: what mt6771_ht_cap_ie() actually sends, so that
 * what userspace sees of the interface is what the AP sees from it.
 */
static void mt6771_band_ht_cap(struct ieee80211_supported_band *band)
{
	band->ht_cap.ht_supported = true;
	band->ht_cap.cap = IEEE80211_HT_CAP_LDPC_CODING | IEEE80211_HT_CAP_GRN_FLD |
			   IEEE80211_HT_CAP_SGI_20 |
			   (1 << IEEE80211_HT_CAP_RX_STBC_SHIFT);
	band->ht_cap.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
	band->ht_cap.ampdu_density = 0;
	band->ht_cap.mcs.rx_mask[0] = 0xff;
	band->ht_cap.mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
}

/* cnmStaSendUpdateCmd(): the AP's StaRec, its rates, its HT block */
static int mt6771_sta_rec(struct mt6771_wifi *wf, u8 state)
{
	u8 c[STA_REC_LEN] = { };

	c[0] = AP_STA_INDEX;
	c[1] = STA_TYPE_LEGACY_AP;
	ether_addr_copy(c + 2, wf->bssid);
	if (state == STA_STATE_3) {
		put_unaligned_le16(wf->aid, c + 8);
		put_unaligned_le16(READ_ONCE(wf->ps_off) ? 0 : LISTEN_INTERVAL, c + 10);
	}
	c[12] = 0;	/* ucBssIndex */
	if (state != 0xff) {
		c[13] = wf->band == NL80211_BAND_5GHZ ? PHY_TYPE_SET_OFDM :
			PHY_TYPE_SET_HR_DSSS | PHY_TYPE_SET_ERP;
		if (wf->ht_ap)
			c[13] |= PHY_TYPE_SET_HT;	/* RLM_NET_IS_11N, rlm.h:267 */
		put_unaligned_le16(wf->op_rates, c + 14);
		put_unaligned_le16(wf->basic_rates, c + 16);
	}
	c[18] = wf->qos_ap;	/* ucIsQoS, cnm_mem.c:930 */
	c[20] = state == 0xff ? STA_STATE_1 : state;
	if (wf->ht_ap) {
		/* The AP's HT block, copied as gen3 copies it into the STA record
		 * (rlm.c:1123-1162 -> cnm_mem.c:905-937). Verbatim except TX STBC:
		 * StbcTx is FEATURE_DISABLED (wlan_lib.c:5774), which clears it
		 * (rlm.c:1141-1145). LdpcTx and SgiTx are FEATURE_ENABLED (5771,5768)
		 * -- neither forced nor disabled -- so LDPC and short GI stay exactly
		 * as the AP advertised them.
		 */
		c[21] = wf->ap_ht_mcs[0];		/* ucMcsSet, rlm.c:1123 */
		c[22] = !!(wf->ap_ht_mcs[4] & BIT(0));	/* ucSupMcs32, rlm.c:1124 */
		memcpy(c + 24, wf->ap_ht_mcs, sizeof(wf->ap_ht_mcs));
		put_unaligned_le16(wf->ap_ht_rx_highest, c + 34);
		put_unaligned_le32(wf->ap_ht_tx_rate, c + 36);
		put_unaligned_le16(wf->ap_ht_cap & ~IEEE80211_HT_CAP_TX_STBC, c + 40);
		c[48] = wf->ap_ht_ampdu;
	}
	c[51] = state == STA_STATE_3;	/* ucNeedResp */
	c[54] = AP_WLAN_INDEX;
	c[55] = AP_BMC_WLAN_INDEX;
	c[68] = RTS_POLICY_LEGACY;
	put_unaligned_le16(wf->fixed_rate, c + 74);
	c[76] = 2;	/* ucTxAmpdu: feature opt-in, enabled */
	c[77] = 2;	/* ucRxAmpdu */
	/* The block-ack sizes, at the offsets the vendor struct puts them (a host build of
	 * it gives ucTxBaSize 92, ucRxBaSize 93; sizeof is 124, this buffer's length). They
	 * belong here and not at 90, which is the top half of u4Flags -- a field
	 * "reserved for MTK Synergies" (include/mgmt/cnm_mem.h:508) whose only vendor source
	 * is the MediaTek OUI IE (nic/que_mgt.c:4250-4258), and which therefore stays
	 * zero. Values as gen3 takes them: "TxBaSize" 64 (common/wlan_lib.c:5875) and
	 * "RxHtBaSize" 64 (common/wlan_lib.c:5876), sent at mgmt/cnm_mem.c:964,973,975.
	 */
	c[92] = 64;	/* ucTxBaSize */
	c[93] = 64;	/* ucRxBaSize */
	/* Keep-alive, the two bytes gen3 fills from the AP's advertised max-idle at
	 * mgmt/cnm_mem.c:967-968 (struct fields at include/nic_cmd_event.h:1374-1375,
	 * "unit is 1s"). The vendor assigns the element's 1000-TU count to it unchanged, so
	 * we do too. Zero here means the firmware never keeps an idle link warm, which is
	 * what the AP aged us out for: reason 7 every 337 s on integ20.
	 */
	put_unaligned_le16(READ_ONCE(wf->keepalive_s) ? : wf->ap_max_idle, c + 94);
	c[96] = wf->ap_idle_opt;
	return mtk_consys_wifi_cmd(wf->cs, CMD_ID_UPDATE_STA_RECORD, true, c, sizeof(c));
}

/* cnmStaSendRemoveCmd() (mgmt/cnm_mem.c:1025-1046): free a station record. Action 0 is
 * remove; the record the failed join built for its AP is the one that has to go, because
 * the next join writes a different AP into the same index.
 */
static int mt6771_sta_rec_remove(struct mt6771_wifi *wf)
{
	u8 c[REMOVE_STA_REC_LEN] = { };

	c[0] = 0;		/* ucActionType: remove */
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
		c[42] = wf->qos_ap;	/* ucIsQBSS = the AP StaRec's fgIsQoS,
					 * ais_fsm.c:3485 -> nic.c:1604
					 */
		c[52] = wf->band == NL80211_BAND_5GHZ ? PHY_TYPE_OFDM_INDEX : PHY_TYPE_ERP_INDEX;
		c[53] = wf->privacy ? AUTH_MODE_WPA2_PSK_M1 : AUTH_MODE_OPEN_M1;
		c[54] = wf->privacy ? ENC3_ENABLED : ENC_DISABLED;
		c[55] = wf->band == NL80211_BAND_5GHZ ? PHY_TYPE_SET_OFDM :
			PHY_TYPE_SET_HR_DSSS | PHY_TYPE_SET_ERP;
		if (wf->ht_ap)
			c[55] |= PHY_TYPE_SET_HT;	/* = the AP StaRec's phy set,
						 * nic.c:1609, ais_fsm.c:3463
						 */
	} else {
		c[48] = STA_REC_NONE;
	}
	c[58] = BMC_WLAN_INDEX;
	rlm[0] = 0;
	rlm[1] = wf->band == NL80211_BAND_5GHZ ? BAND_5G : BAND_2G4;
	rlm[2] = wf->chan;
	rlm[3] = 0;	/* ucRfSco: CHNL_EXT_SCN, HT20 (rlm.c:1736) */
	rlm[5] = wf->ht_protect;				/* rlm.c:1738 */
	rlm[6] = wf->ht_gf;				/* rlm.c:1739 */
	rlm[7] = wf->ht_rifs;				/* rlm.c:1740 */
	put_unaligned_le16(wf->ht_op_info3, rlm + 8);	/* rlm.c:1741 */
	put_unaligned_le16(wf->ht_op_info2, rlm + 10);	/* rlm.c:1742 */
	rlm[12] = wf->ht_op_info1;				/* rlm.c:1743 */
	rlm[13] = !!(wf->cap & WLAN_CAPABILITY_SHORT_PREAMBLE);
	rlm[14] = !!(wf->cap & WLAN_CAPABILITY_SHORT_SLOT_TIME);
	put_unaligned_le16(wf->basic_rates, rlm + 18);	/* as gen3 rlm.c:1994 */
	return mtk_consys_wifi_cmd(wf->cs, CMD_ID_SET_BSS_INFO, true, c, sizeof(c));
}

/*
 * CMD_ID_UPDATE_WMM_PARMS (0x1d): the AP's EDCA parameters to the firmware, one
 * command per BSS, in gen3's nicQmUpdateWmmParms() (nic/nic.c:2408-2431). It is a
 * SET of CMD_UPDATE_WMM_PARMS_T (que_mgt.h:658-663, 44 bytes): the four
 * AC_QUE_PARMS_T in order, the BSS index, and the QBSS flag. gen3 fills the BSS
 * index from its argument and the ACs by copying its BSS_INFO_T table (2418-2419);
 * the two trailing reserved bytes are left uninitialized there and are sent as zero
 * here. Our call site is join step 7b, which is where gen3 sends it too: from the
 * association-response handler (ais_fsm.c:3483 -> que_mgt.c:4398-4399), before the
 * BSS record goes out at ais_fsm.c:3515.
 *
 * One deliberate difference: gen3 reads fgIsQBSS from the BSS (nic.c:2421), and in
 * the join path that field is assigned only after the call (ais_fsm.c:3485), so on a
 * join the vendor byte is whatever the BSS held before. We send the value our BSS
 * record carries, which is the one the firmware keeps.
 */
static int mt6771_wmm_send(struct mt6771_wifi *wf)
{
	u8 c[WMM_CMD_LEN] = { };
	int i;

	for (i = 0; i < WMM_AC_NUM; i++) {
		u8 *p = c + i * WMM_AC_LEN;

		put_unaligned_le16(wf->ac[i].cwmin, p);	/* que_mgt.h:607 */
		put_unaligned_le16(wf->ac[i].cwmax, p + 2);	/* que_mgt.h:608 */
		put_unaligned_le16(wf->ac[i].txop, p + 4);	/* que_mgt.h:609 */
		put_unaligned_le16(wf->ac[i].aifsn, p + 6);	/* que_mgt.h:610 */
		p[8] = wf->ac[i].guard;				/* que_mgt.h:611 */
		p[9] = wf->ac[i].acm;				/* que_mgt.h:612 */
	}
	c[WMM_CMD_BSS_INDEX] = 0;			/* AIS, as in every record we send */
	c[WMM_CMD_IS_QBSS] = wf->qos_ap;
	dev_info(wf->dev,
		 "wmm: 0x1d sent, set count %u, QBSS %u: BE a%u cw%u-%u txop %u acm %u; BK a%u cw%u-%u txop %u acm %u; VI a%u cw%u-%u txop %u acm %u; VO a%u cw%u-%u txop %u acm %u\n",
		 wf->wmm_sc, wf->qos_ap,
		 wf->ac[0].aifsn, wf->ac[0].cwmin, wf->ac[0].cwmax, wf->ac[0].txop,
		 wf->ac[0].acm,
		 wf->ac[1].aifsn, wf->ac[1].cwmin, wf->ac[1].cwmax, wf->ac[1].txop,
		 wf->ac[1].acm,
		 wf->ac[2].aifsn, wf->ac[2].cwmin, wf->ac[2].cwmax, wf->ac[2].txop,
		 wf->ac[2].acm,
		 wf->ac[3].aifsn, wf->ac[3].cwmin, wf->ac[3].cwmax, wf->ac[3].txop,
		 wf->ac[3].acm);
	return mtk_consys_wifi_cmd(wf->cs, CMD_ID_UPDATE_WMM_PARMS, true, c, sizeof(c));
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

/* the BA window table is further down, with the data path that fills it */
static void mt6771_ba_teardown(struct mt6771_wifi *wf);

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
	/* Booked before any of the tests below can reject the frame: a Deauth whose DA or
	 * length fails those tests would otherwise leave no trace, and that is exactly the
	 * frame whose absence from dmesg is unexplained.
	 */
	if (ieee80211_is_deauth(m->frame_control))
		wf->rx_mgmt_deauth++;
	else if (ieee80211_is_disassoc(m->frame_control))
		wf->rx_mgmt_disassoc++;
	else
		wf->rx_mgmt_other++;
	if (ieee80211_is_deauth(m->frame_control) || ieee80211_is_disassoc(m->frame_control))
		/* integ22 showed the frame arriving here and nothing being printed: the join
		 * line's counters moved 0 -> 2 -> 4 across two windows in which dmesg carried no
		 * `link: deauth' line at all, so a gate between this counter and that print is
		 * throwing the age-out away. Report the frame with the values those gates test --
		 * the body length and whether the destination is us -- before deciding, so the
		 * next round names the failing test instead of guessing among three.
		 */
		dev_info(wf->dev, "link: %s seen sa %pM da %pM bssid %pM blen %u da_is_us %u connected %u\n",
			 ieee80211_is_deauth(m->frame_control) ? "deauth" : "disassoc",
			 m->sa, m->da, m->bssid, blen,
			 ether_addr_equal(m->da, wf->addr), READ_ONCE(wf->connected));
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
		dev_info(wf->dev, "link: %s sa %pM da %pM bssid %pM reason %u (connected %u auth %d assoc %d)\n",
			 ieee80211_is_deauth(m->frame_control) ? "deauth" : "disassoc",
			 m->sa, m->da, m->bssid, get_unaligned_le16(body),
			 READ_ONCE(wf->connected), READ_ONCE(wf->auth_got),
			 READ_ONCE(wf->assoc_got));
		if (!ether_addr_equal(m->sa, wf->bssid)) {
			/* Not from our AP. gen3 matches the frame against the address of
			 * the station record it should belong to before it ends anything:
			 * assocProcessRxDisassocFrame(prAdapter, prSwRfb,
			 * prStaRec->aucMacAddr, &prStaRec->u2ReasonCode) under the comment
			 * "Check if this is the AP we are associated or associating with"
			 * (saa_fsm.c:1427-1431), and authProcessRxDeauthFrame() the same at
			 * 1229-1231. Its log line names all three addresses for the same
			 * reason ("Recv Disassoc from SA[" MACSTR "] DA[" MACSTR "] BSSID["
			 * MACSTR "] ReasonCode[%d]", saa_fsm.c:1400-1405) -- which is how a
			 * frame carrying our BSSID but another source gets seen for what it
			 * is. The BSSID alone was never enough.
			 */
			wf->link_ignored++;
			return true;
		}
		if (READ_ONCE(wf->connected)) {
			wf->link_kicks++;
			WRITE_ONCE(wf->connected, false);
			netif_carrier_off(wf->ndev);
			mt6771_ba_teardown(wf);
			WRITE_ONCE(wf->bss_dirty, true);	/* the next join deactivates
								 * BSS 0 first: no command from
								 * the RX workqueue
								 */
			cfg80211_disconnected(wf->ndev, get_unaligned_le16(body), NULL, 0,
					      false, GFP_KERNEL);
		} else {
			/* There is no link to end, and gen3 lets nothing end the join: a
			 * Deauth is acted on only once the media state already is
			 * connected (saa_fsm.c:1232-1233,
			 * kalGetMediaStateIndicated(prAdapter->prGlueInfo) ==
			 * PARAM_MEDIA_STATE_CONNECTED), and either frame only after the
			 * station record has moved past its initial state (1227 and 1425,
			 * `if (prStaRec->ucStaState > STA_STATE_1)` -- STA_STATE_1 is 0,
			 * "Accept Class 1 frames", mac.h:268, and Class 1 is precisely
			 * probe/deauth/disassoc). Aborting here is what turned a frame into
			 * "auth failed (refused, status 65535)": 65535 is our own unwritten
			 * 0xffff, so the run read a refusal when no auth answer had been
			 * received at all. Record it and let the auth answer keep its own
			 * timer (CONN_FRAME_MS, 1 s): a join that really was rejected then
			 * fails as a timeout, which is what gen3's auth path reports too
			 * (STATUS_CODE_AUTH_TIMEOUT after the retries, saa_fsm.c:255-262).
			 */
			wf->link_ignored++;
		}
		return true;
	}
	/* A beacon from our AP is the only source of the AP's EDCA parameters once we
	 * are connected, and gen3 re-sends from exactly that place: mqmProcessBcn()
	 * (que_mgt.c:4412-4449) takes the WMM Parameter IE of the beacon of the
	 * connected BSS and sends 0x1d only when mqmCompareEdcaParameters()
	 * (4571-4608) says the set count, or one of the ACM, AIFSN, CWmax, CWmin or
	 * TXOP of some AC, differs (4442-4445). The gate is the same one the join
	 * uses -- the AP advertised WMM in the scan result or the association
	 * response -- and the beacon's IEs start 12 octets into its body.
	 */
	if (ieee80211_is_beacon(m->frame_control) && READ_ONCE(wf->connected) &&
	    wf->wmm_supported && blen >= 12) {
		if (mt6771_parse_wmm_param(wf, body + 12, blen - 12, false)) {
			dev_info(wf->dev, "wmm: the AP changed its EDCA parameters, set count now %u\n",
				 wf->wmm_sc);
			if (mt6771_wmm_send(wf) < 0)
				dev_err(wf->dev, "wmm: 0x1d on the beacon change failed, the firmware keeps what it has\n");
		}
		return true;
	}
	return ieee80211_is_beacon(m->frame_control);	/* the AP's beacons: not stray */
}

/* ------------------- RX BA sessions and the reorder window -----------------
 *
 * The window, the three cases and the bubble release are gen3's, transcribed: see
 * the block comment on the constants above for the events, and
 * qmProcessPktWithReordering() (que_mgt.c:2879-3100) for the cases.
 */

/* qmCompareSnIsLessThan(): order two sequence numbers across the 4096 wrap
 * (que_mgt.c:3635-3648) */
static bool mt6771_sn_lt(u32 a, u32 b)
{
	if (a + SEQ_NUM_HALF <= b)
		return false;
	if (b + SEQ_NUM_HALF < a)
		return true;
	return a < b;
}

/* one frame, 802.3 header and all, to the stack */
static void mt6771_ba_pass(struct mt6771_wifi *wf, struct sk_buff *skb)
{
	if (skb->len >= ETH_HLEN && get_unaligned_be16(skb->data + 12) == ETH_P_PAE)
		wf->rx_eapol++;
	skb->dev = wf->ndev;
	skb->protocol = eth_type_trans(skb, wf->ndev);
	wf->ndev->stats.rx_packets++;
	wf->ndev->stats.rx_bytes += skb->len;
	netif_rx(skb);
}

static void mt6771_ba_unlink(struct mt6771_ba *ba, struct sk_buff *skb)
{
	if (skb->prev)
		skb->prev->next = skb->next;
	else
		ba->head = skb->next;
	if (skb->next)
		skb->next->prev = skb->prev;
	else
		ba->tail = skb->prev;
	skb->next = skb->prev = NULL;
	ba->queued--;
}

/* Release from the head while the window is waiting for exactly that frame:
 * qmPopOutDueToFallWithin() (que_mgt.c:3279-3378). The fall-ahead variant
 * (qmPopOutDueToFallAhead(), que_mgt.c:3381-3443) also releases frames the window has
 * jumped over, and does not force a release on the miss clock. Caller holds
 * wf->ba_lock.
 */
static void mt6771_ba_pop(struct mt6771_wifi *wf, struct mt6771_ba *ba, bool ahead)
{
	unsigned long to = msecs_to_jiffies(BA_MISS_TIMEOUT_MS);
	bool missing = !!ba->miss_from;
	struct sk_buff *skb;

	while ((skb = ba->head) != NULL) {
		u16 sn = MT6771_SKB_CB(skb)->sn;
		bool take = false;

		if (sn == ba->win_start) {
			take = true;
			ba->win_start = (sn + 1) % SEQ_NUM_COUNT;
		} else if (ahead && mt6771_sn_lt(sn, ba->win_start)) {
			take = true;
		} else {
			/* a gap: notice it once, and let the check work look at it
			 * (the timer of que_mgt.c:3320-3330)
			 */
			if (!ba->has_bubble) {
				ba->has_bubble = true;
				ba->first_bubble = ba->win_start;
				queue_delayed_work(wf->wq, &wf->ba_work, to);
			}
			/* and if it has been waiting longer than the miss timeout,
			 * deliver it anyway (que_mgt.c:3333-3344)
			 */
			if (missing && time_after(jiffies, ba->miss_from + to)) {
				take = true;
				ba->win_start = (sn + 1) % SEQ_NUM_COUNT;
				missing = false;
			}
		}
		if (!take)
			break;
		mt6771_ba_unlink(ba, skb);
		ba->last_sn = sn;			/* the chain marker below reads this */
		ba->last_sn_valid = true;
		mt6771_ba_pass(wf, skb);
	}
	/* the miss clock only runs while something is waiting, and a call that did not
	 * force a release restarts it (que_mgt.c:3368-3373) */
	if (!ba->head)
		ba->miss_from = 0;
	else if (!missing)
		ba->miss_from = jiffies;
	/* and the window end follows its start (que_mgt.c:3376-3377) */
	ba->win_end = (ba->win_start + ba->win_size - 1) % SEQ_NUM_COUNT;
	/* The vendor arms its per-entry bubble timer from inside both pop helpers --
	 * cnmTimerStartTimer(prAdapter, &(prReorderQueParm->rReorderBubbleTimer),
	 * prAdapter->u4QmRxBaMissTimeout) at que_mgt.c:3320 and again at 3419 --
	 * whenever the queue still holds frames, and once more after handling a bubble
	 * (3618). Ours was armed only where the bubble marker was first set, so a
	 * session whose first bubble drained left has_bubble raised and could never arm
	 * the check again: the next gap then waited on the firmware's own 0x2a event, or
	 * on a fall-ahead frame, and held its frames meanwhile. A delayed work that is
	 * already pending is not re-queued, so arming here costs nothing when a check is
	 * already on its way.
	 */
	if (ba->head)
		queue_delayed_work(wf->wq, &wf->ba_work, to);
}

/* sorted insert, a duplicate dropped: qmInsertFallWithinReorderPkt()
 * (que_mgt.c:3181-3252, the duplicate is Case 1 at 3214-3222)
 */
static void mt6771_ba_insert(struct mt6771_wifi *wf, struct mt6771_ba *ba,
			     struct sk_buff *skb, u16 sn, bool amsdu_cont)
{
	struct sk_buff *at;
	bool after = false;

	MT6771_SKB_CB(skb)->sn = sn;
	for (at = ba->head; at; at = at->next) {
		if (MT6771_SKB_CB(at)->sn == sn) {
			if (!amsdu_cont) {
				wf->ba_dup++;
				kfree_skb(skb);
				return;
			}
			/* An A-MSDU's subframes carry the sequence number of the one
			 * MSDU they came from -- that is what the vendor keys its
			 * fragment/AMSDU attack detector on (que_mgt.c:6887-6888,
			 * prStaRec->au2AmsduInvalidSN[ucTid] = u2SSN, compared again on
			 * the following subframes at 6892 and cleared on the last
			 * one at 6901-6903). So an equal number here is not the
			 * retransmission the duplicate case is for: chain it after the
			 * last frame with this number and keep the air order.
			 */
			while (at->next && MT6771_SKB_CB(at->next)->sn == sn)
				at = at->next;
			after = true;
			break;
		}
		if (mt6771_sn_lt(sn, MT6771_SKB_CB(at)->sn))
			break;
	}
	if (after) {
		skb->prev = at;
		skb->next = at->next;
		if (at->next)
			at->next->prev = skb;
		else
			ba->tail = skb;
		at->next = skb;
	} else if (at) {
		skb->prev = at->prev;
		skb->next = at;
		if (at->prev)
			at->prev->next = skb;
		else
			ba->head = skb;
		at->prev = skb;
	} else {
		skb->prev = ba->tail;
		skb->next = NULL;
		if (ba->tail)
			ba->tail->next = skb;
		else
			ba->head = skb;
		ba->tail = skb;
	}
	ba->queued++;
	wf->ba_hold++;
}

/* Empty the buffer: to the host, as qmDelRxBaEntry() does when a DELBA ends the
 * session (que_mgt.c:3875-3899, fgFlushToHost TRUE from qmHandleEventRxDelBa at
 * 3754), or dropped, as it does when the STA record goes away (que_mgt.c:560).
 * Caller holds wf->ba_lock.
 */
static void mt6771_ba_purge(struct mt6771_wifi *wf, struct mt6771_ba *ba, bool to_host)
{
	struct sk_buff *skb;

	while ((skb = ba->head) != NULL) {
		mt6771_ba_unlink(ba, skb);
		if (to_host)
			mt6771_ba_pass(wf, skb);
		else
			kfree_skb(skb);
	}
	ba->head = ba->tail = NULL;
	ba->queued = 0;
	ba->has_bubble = false;
	ba->first_bubble = 0;
	ba->miss_from = 0;
}

/* The reorder decision, qmProcessPktWithReordering() (que_mgt.c:2993-3100). Caller
 * holds wf->ba_lock.
 */
static void mt6771_ba_rx(struct mt6771_wifi *wf, struct mt6771_ba *ba,
			 struct sk_buff *skb, u16 sn, bool amsdu_cont)
{
	u32 ws = ba->win_start, we = ba->win_end, s = sn;

	/* An A-MSDU de-aggregated by the firmware arrives as several 802.3 frames
	 * under one sequence number: the first is marked 3, the rest 2 and 1
	 * (RX_PAYLOAD_FORMAT_*_SUB_AMSDU, nic_rx.h:68-71). The window has already
	 * released the first and moved past that number, so the rest would be "old"
	 * and be dropped -- gen3 never numbers them at all: its duplicate detector
	 * latches on the first subframe and releases the chain to the last one
	 * (nic_rx.c:905-913, afgIsIgnoreAmsduDuplicate set on
	 * RX_PAYLOAD_FORMAT_FIRST_SUB_AMSDU and cleared on ..._LAST_SUB_AMSDU, with
	 * the comment "// A duplicate." above it). Deliver it with its first.
	 */
	if (amsdu_cont && ba->last_sn_valid && sn == ba->last_sn) {
		mt6771_ba_pass(wf, skb);
		return;
	}

	/* Case 1: fall within (que_mgt.c:2995-3021) */
	if ((ws <= s && s <= we) || (we < ws && ws <= s) || (s <= we && we < ws)) {
		mt6771_ba_insert(wf, ba, skb, sn, amsdu_cont);
		if (ba->waiting_ssn) {
			/* QM_RX_WIN_SSN_AUTO_ADVANCING (que_mgt.h:52): the session's
			 * first frame opens the window at its own number
			 * (que_mgt.c:3009-3017)
			 */
			ba->win_start = sn;
			ba->win_end = (sn + ba->win_size - 1) % SEQ_NUM_COUNT;
			ba->waiting_ssn = false;
		}
		mt6771_ba_pop(wf, ba, false);
		return;
	}
	/* Case 2: fall ahead (que_mgt.c:3024-3051): the window follows the frame */
	if ((ws < we && we < s && s < ws + SEQ_NUM_HALF) ||
	    (s < ws && ws < we && s + SEQ_NUM_COUNT < ws + SEQ_NUM_HALF) ||
	    (we < s && s < ws && s + SEQ_NUM_COUNT < ws + SEQ_NUM_HALF)) {
		if (ba->waiting_ssn)
			ba->waiting_ssn = false;
		mt6771_ba_insert(wf, ba, skb, sn, amsdu_cont);
		ba->win_end = sn;
		ba->win_start = (sn - ba->win_size + SEQ_NUM_COUNT + 1) % SEQ_NUM_COUNT;
		mt6771_ba_pop(wf, ba, true);
		return;
	}
	/* Case 3: fall behind (que_mgt.c:3053-3099). Before the session's first frame
	 * such a packet still goes up (QM_RX_INIT_FALL_BEHIND_PASS, que_mgt.h:55,
	 * que_mgt.c:3082-3092); after it, it is an erroneous packet and is dropped
	 * (que_mgt.c:3096-3099).
	 */
	if (ba->waiting_ssn) {
		ba->last_sn = sn;
		ba->last_sn_valid = true;
		mt6771_ba_pass(wf, skb);
		return;
	}
	if (amsdu_cont) {
		/* behind the window and not the chain just released: still a
		 * continuation of an A-MSDU whose number has gone by, which gen3 does
		 * not judge old either (nic_rx.c:905-913). Dropping it here is the
		 * 8111 the F3 soak counted against a run that lost nothing else.
		 */
		mt6771_ba_pass(wf, skb);
		return;
	}
	wf->ba_drop++;
	kfree_skb(skb);
}

/* qmHandleEventRxAddBa() and qmAddRxBaEntry() (que_mgt.c:3678-3718, 3798-3851):
 * the window the AP's ADDBA describes. The firmware gets no answer.
 */
static void mt6771_ba_add(struct mt6771_wifi *wf, u8 tid, u16 ssn, u16 buf_size)
{
	struct mt6771_ba *ba;

	if (tid >= BA_TID_NUM)
		return;
	spin_lock_bh(&wf->ba_lock);
	ba = &wf->ba[tid];
	mt6771_ba_purge(wf, ba, true);		/* "Delete before adding", 3810-3812 */
	ba->valid = true;
	ba->win_start = ssn;
	ba->win_size = buf_size + BA_WIN_INC;	/* 3822 */
	ba->win_end = (ssn + ba->win_size - 1) % SEQ_NUM_COUNT;	/* 3825 */
	ba->waiting_ssn = true;			/* 3830 */
	ba->has_bubble = false;
	ba->last_sn_valid = false;		/* O's chain marker belongs to this session
						 * only: it is set by mt6771_ba_pop(), so a
						 * session opened over a live one would still
						 * remember the number the old window released,
						 * and an A-MSDU continuation carrying it would
						 * be passed up ahead of the window instead of
						 * being ordered by it
						 */
	ba->miss_from = 0;			/* g_arMissTimeout, 3836 */
	spin_unlock_bh(&wf->ba_lock);
	wf->ba_addba++;
	WRITE_ONCE(wf->ba_trace, BA_TRACE_FRAMES);	/* what the next frames do with it
							 * is printed, below
							 */
}

static void mt6771_ba_del(struct mt6771_wifi *wf, u8 tid)
{
	struct mt6771_ba *ba;

	if (tid >= BA_TID_NUM)
		return;
	spin_lock_bh(&wf->ba_lock);
	ba = &wf->ba[tid];
	if (ba->valid) {
		mt6771_ba_purge(wf, ba, true);
		ba->valid = false;
	}
	spin_unlock_bh(&wf->ba_lock);
	wf->ba_delba++;
}

/* the link is gone: nothing stays buffered, and nothing is flushed to the stack */
static void mt6771_ba_teardown(struct mt6771_wifi *wf)
{
	int i;

	spin_lock_bh(&wf->ba_lock);
	for (i = 0; i < BA_TID_NUM; i++) {
		if (!wf->ba[i].valid && !wf->ba[i].head)
			continue;
		mt6771_ba_purge(wf, &wf->ba[i], false);
		wf->ba[i].valid = false;
	}
	spin_unlock_bh(&wf->ba_lock);
	dev_info(wf->dev, "ba: addba %u delba %u held %u dup %u drop %u flushed %u no-seq %u no-qos %u policy-delay %u\n",
		 wf->ba_addba, wf->ba_delba, wf->ba_hold, wf->ba_dup, wf->ba_drop,
		 wf->ba_flushed, wf->ba_nosn, wf->ba_noqos, wf->ba_policy_delay);
}

/* qmHandleEventCheckReorderBubble() (que_mgt.c:3528-3632), reached either by the
 * firmware's own EVENT_ID_CHECK_REORDER_BUBBLE or by our timer -- which is what
 * gen3's qmHandleReorderBubbleTimeout() amounts to (que_mgt.c:3455-3523). A negative
 * tid checks all of them.
 */
static void mt6771_ba_check(struct mt6771_wifi *wf, int tid)
{
	unsigned long to = msecs_to_jiffies(BA_MISS_TIMEOUT_MS);
	bool again = false;
	int i;

	spin_lock_bh(&wf->ba_lock);
	for (i = 0; i < BA_TID_NUM; i++) {
		struct mt6771_ba *ba = &wf->ba[i];

		if (tid >= 0 && i != tid)
			continue;
		if (!ba->valid)
			continue;
		if (!ba->head) {
			/* nothing is buffered, so the marker follows the queue -- the way
			 * the vendor's entry state does when its pop helpers find the queue
			 * empty (que_mgt.c:3368-3370). Leaving it raised is what kept the
			 * session from ever arming another check.
			 */
			ba->has_bubble = false;
			ba->miss_from = 0;
			continue;
		}
		if (!ba->has_bubble)
			continue;
		if (!ba->miss_from || !time_after(jiffies, ba->miss_from + to)) {
			again = true;
			continue;
		}
		if (ba->first_bubble == ba->win_start) {
			/* the frame is still missing: everything buffered goes up in
			 * order and the window moves past the gap (3576-3590)
			 */
			ba->win_start = (MT6771_SKB_CB(ba->tail)->sn + 1) % SEQ_NUM_COUNT;
			ba->win_end = (ba->win_start + ba->win_size - 1) % SEQ_NUM_COUNT;
			wf->ba_flushed += ba->queued;
			mt6771_ba_pop(wf, ba, true);
			ba->has_bubble = false;
		} else {
			/* the first bubble has been filled and another is waiting:
			 * watch for that one (3608-3618)
			 */
			ba->first_bubble = ba->win_start;
			again = true;
		}
		ba->miss_from = ba->head ? jiffies : 0;	/* 3621-3627 */
	}
	spin_unlock_bh(&wf->ba_lock);
	if (again)
		queue_delayed_work(wf->wq, &wf->ba_work, to);
}

static void mt6771_ba_work_fn(struct work_struct *work)
{
	struct mt6771_wifi *wf = container_of(work, struct mt6771_wifi, ba_work.work);

	mt6771_ba_check(wf, -1);
}

/*
 * The frame's sequence number, and whether it is a QoS data frame at all: the
 * descriptor's ucTidSecMode carries the TID for both translated and raw frames
 * (nic_rx.h:468,704,134), and the RX status group 4 the firmware fills for a
 * translated frame carries its frame control and its sequence/fragment field
 * (HW_MAC_RX_STS_GROUP_4_T, nic_rx.h:482-489) -- the field gen3 takes the window's
 * number from (que_mgt.c:2913, RX_STATUS_SEQ_NUM_OFFSET at nic_rx.h:178) and whose
 * QoS control decides whether the frame belongs to a BA session at all
 * (que_mgt.c:2818-2819). A raw 802.11 frame holds both in its own header, and its
 * Sequence Control is the same number (mac.h:447).
 */
static bool mt6771_rx_ba_info(const u8 *b, u32 flen, u32 off, bool translated,
			      u16 *sn, bool *qos)
{
	u32 grp = RXD_GROUP_VLD(get_unaligned_le16(b + 2));
	const u8 *fc_at, *seq_at;
	u16 fc;

	/* Which source the frame control and the sequence come from is decided by the
	 * header-translation bit, not by whether group 4 happens to be present: that
	 * is gen3's order, nicRxDefragMPDU() (nic_rx.c:554-561) takes the pair from
	 * prRxStatusGroup4 when HAL_RX_STATUS_IS_HEADER_TRAN() and from pvHeader
	 * otherwise. Testing the group first was the bypass: for a frame the firmware
	 * did not translate it leaves the group unfilled, so the type test came out
	 * false, *qos was false, and every frame of an open session went straight to
	 * the stack -- which is why every BA counter read zero on the F3 while the
	 * download ran and the ping saw 279 duplicates.
	 */
	if (translated) {
		if (!(grp & BIT(3)))
			return false;		/* the one genuine no-source case: the
						 * header is gone and the group that
						 * carries the number is not there either
						 */
		if (flen < RXD_LEN + 16)
			return false;		/* the group is claimed but not in the
						 * capture: nothing to read either way
						 */
		fc_at = b + RXD_LEN + RXD_G4_FRAMECTL;
		seq_at = b + RXD_LEN + RXD_G4_SEQFRAG;
	} else {
		if (flen < off + 24) {
			/* no QoS control in the capture at all: not a session frame
			 * and nothing a window could order
			 */
			*qos = false;
			return true;
		}
		fc_at = b + off;
		seq_at = b + off + 22;
	}
	fc = get_unaligned_le16(fc_at);
	/* IEEE80211_FCTL_TYPE is FTYPE | STYPE -- 0x00fc, include/linux/ieee80211.h:45-46 --
	 * so masking a frame control with it and comparing to IEEE80211_FTYPE_DATA (0x0008,
	 * :62) can never be true for a QoS data frame: 0x4288 & 0x00fc is 0x0088. That was
	 * the whole remainder of the F3 result -- the descriptor was read correctly, the
	 * group-4 base was 16 as the dump shows, and every frame of an open session still
	 * failed the type test here and went out as "not qos". Test the two fields with
	 * their own masks (IEEE80211_FCTL_FTYPE 0x000c, IEEE80211_FCTL_STYPE 0x00f0 at :44-45,
	 * IEEE80211_STYPE_QOS_DATA 0x0080 at :100).
	 */
	if ((fc & IEEE80211_FCTL_FTYPE) != IEEE80211_FTYPE_DATA ||
	    (fc & IEEE80211_FCTL_STYPE) != IEEE80211_STYPE_QOS_DATA) {
		/* a frame with a header that simply is not part of a block-ack
		 * session: it has a sequence number, we just have no use for it,
		 * so this is not the N7 tell
		 */
		*qos = false;
		return true;
	}
	*qos = true;
	*sn = (get_unaligned_le16(seq_at) >> RX_STATUS_SEQ_SHIFT) & 0xfff;
	return true;
}

/*
 * A data frame while joined. With RX header translation (descriptor byte 6
 * bit 7, HAL_RX_STATUS_IS_HEADER_TRAN) the payload after the header offset is
 * an Ethernet frame; else it is 802.11 and is converted here. A QoS data frame on a
 * TID the AP has opened a BA session for goes through that TID's reorder window
 * first (gen3 que_mgt.c:2791-2824, which reaches the same conclusion the firmware's
 * AMPDU indicator leads it to: a frame of a session is only delivered once the
 * window is contiguous).
 */
static bool mt6771_rx_data(struct mt6771_wifi *wf, const u8 *b, u32 len)
{
	u32 flen = min_t(u32, get_unaligned_le16(b), len), off;
	bool translated, qos = false, reord = false;
	const char *branch = "tid out of range";
	struct sk_buff *skb;
	u16 sn = 0, tid;
	u8 pf;

	if (!READ_ONCE(wf->connected) && !READ_ONCE(wf->connecting))
		return false;
	off = mt6771_rx_hdr_off(b);
	if (off + ETH_HLEN > flen)
		return false;
	translated = !!(b[RXD_STATUS] & BIT(7));
	pf = RXD_PAYLOAD_FORMAT(b[RXD_BSSID]);
	tid = b[RXD_TID] & 0xf;
	if (tid < BA_TID_NUM) {
		bool valid;

		spin_lock_bh(&wf->ba_lock);
		valid = wf->ba[tid].valid;
		spin_unlock_bh(&wf->ba_lock);
		if (valid) {
			reord = mt6771_rx_ba_info(b, flen, off, translated, &sn, &qos);
			if (!reord) {
				branch = "no source";
				if (!wf->ba_nosn++)
					dev_info(wf->dev, "ba: a TID %u frame on an open session carries no sequence number (group 4 %s, translated %u)\n",
						 tid,
						 (RXD_GROUP_VLD(get_unaligned_le16(b + 2)) &
						  BIT(3)) ? "present" : "absent",
						 translated);
			} else if (qos) {
				branch = "window";
			} else {
				branch = "not qos";
				wf->ba_noqos++;
			}
		} else {
			branch = "no session";
		}
	} else {
		branch = "tid out of range";
	}
	/* The window is opened by every ADDBA, so the frames right after one are the
	 * ones that show whether a session is being used at all: this is what a device
	 * run reads. Twenty of them, then silence until the next ADDBA.
	 */
	if (READ_ONCE(wf->ba_trace)) {
		WRITE_ONCE(wf->ba_trace, wf->ba_trace - 1);
		dev_info(wf->dev, "ba: rx tid %u grp4 %s sn %u translated %u -> %s (grp 0x%x g4@%u off %u pf %u)\n",
			 tid,
			 (RXD_GROUP_VLD(get_unaligned_le16(b + 2)) & BIT(3)) ? "yes" : "no",
			 sn, translated, branch,
			 RXD_GROUP_VLD(get_unaligned_le16(b + 2)),
			 (RXD_GROUP_VLD(get_unaligned_le16(b + 2)) & BIT(3)) ? RXD_LEN : 0,
			 off, pf);
		/* The descriptor and every group the bitmap claims, all of it. The walk
		 * that produced `off` is gen3's own -- group 4 (16 B), group 1 (16 B),
		 * group 2 (8 B), group 3 (24 B) in that order after the 16-byte
		 * descriptor, nic_rx.c:348-372 -- and the run proves it only halfway:
		 * the translated frame is delivered from that same `off`, so the group
		 * SIZES the bitmap selects are right, but 16+16 is 16+16 in either
		 * order, so the delivery cannot say whether group 4 or group 1 comes
		 * first. This dump can: sixteen bytes that read as a CCMP PN with zeros
		 * where the frame control and the sequence should be is the order, and
		 * bytes that look like a partially filled group 4 are this firmware
		 * filling HW_MAC_RX_STS_GROUP_4_T (nic_rx.h:483-490) differently.
		 * print_hex_dump(), not print_hex_dump_bytes(): under
		 * CONFIG_DYNAMIC_DEBUG the latter is print_hex_dump_debug()
		 * (printk.h:830-831) and would print nothing until someone enabled the
		 * debug site.
		 */
		print_hex_dump(KERN_INFO, "ba: rxd ", DUMP_PREFIX_OFFSET, 16, 1, b,
			       min_t(u32, len, RXD_LEN + 64), false);
	}
	if (!translated) {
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
	if (reord && qos) {
		bool amsdu_cont = pf == RX_PF_MIDDLE_SUB || pf == RX_PF_LAST_SUB;

		spin_lock_bh(&wf->ba_lock);
		if (wf->ba[tid].valid) {
			mt6771_ba_rx(wf, &wf->ba[tid], skb, sn, amsdu_cont);
			spin_unlock_bh(&wf->ba_lock);
			return true;
		}
		spin_unlock_bh(&wf->ba_lock);
	}
	mt6771_ba_pass(wf, skb);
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

/*
 * Publish the BSS this join is about to report, when cfg80211 no longer has it.
 * On a successful connect cfg80211 looks the BSS up itself (net/wireless/sme.c:818)
 * because we hand it no pointer, and if its entry has aged out of the 60 s cache the
 * result is dropped with WARN_ON(bss_not_found) at sme.c:845 -- userspace never hears
 * that the connect finished. integ19's arm B is that shape: associated at 68.033,
 * iwd's disconnect for reason 1 at 68.163 with 4 EAPOL frames already sent, a second
 * join associated at 68.755, and that one completed. Nobody refreshes the entry while
 * we are joining -- commit K found the firmware sends no beacon of our own BSS once it
 * is active (pmSetAllBcn2Mcu: "Fail! Bss 0 active 1, connected 1") -- but we hold the
 * beacon the join was built from, so publish those bytes rather than lose the result.
 */
static void mt6771_conn_bss_inform(struct mt6771_wifi *wf)
{
	struct ieee80211_channel *ch;
	struct cfg80211_bss *bss;
	int freq;

	freq = ieee80211_channel_to_frequency(wf->chan, wf->band);
	if (freq <= 0)
		return;
	ch = ieee80211_get_channel(wf->wiphy, freq);
	if (!ch)
		return;

	mutex_lock(&wf->lock);
	if (!wf->ap_ie || !wf->ap_ie_len || !wf->ssid_len ||
	    !is_valid_ether_addr(wf->ap_bssid)) {
		mutex_unlock(&wf->lock);
		return;
	}
	/* What cfg80211's own lookup will ask for: this BSSID, this SSID, an ESS, any
	 * privacy -- and no channel, so the channel is not a filter there either.
	 */
	bss = cfg80211_get_bss(wf->wiphy, ch, wf->ap_bssid, wf->ssid, wf->ssid_len,
			       IEEE80211_BSS_TYPE_ESS, IEEE80211_PRIVACY_ANY);
	if (bss) {
		cfg80211_put_bss(wf->wiphy, bss);
		mutex_unlock(&wf->lock);
		return;
	}
	bss = cfg80211_inform_bss(wf->wiphy, ch, CFG80211_BSS_FTYPE_BEACON,
				  wf->ap_bssid, 0, wf->ap_cap, wf->ap_beacon_int,
				  wf->ap_ie, wf->ap_ie_len, 0, GFP_KERNEL);
	mutex_unlock(&wf->lock);
	if (!bss) {
		dev_err(wf->dev, "connect: could not publish the BSS this join reports; cfg80211 will drop the result if its own entry has aged out\n");
		return;
	}
	dev_info(wf->dev, "connect: cfg80211 had no entry for the joined BSS, published the %zu B of beacon IEs we hold for it\n",
		 wf->ap_ie_len);
	cfg80211_put_bss(wf->wiphy, bss);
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
	/* the join's own view, next to the firmware's activation line: whether we think
	 * BSS 0 is still active from the last link and whether a deactivate is owed.
	 * The F3's rejoin showed the activation reporting the firmware still at its
	 * connected value, and nothing on our side said which of these two we were in.
	 */
	dev_info(wf->dev, "join: bss active %u owed-deactivate %u connected %u\n",
		 wf->bss_active, READ_ONCE(wf->bss_dirty), READ_ONCE(wf->connected));
	if (READ_ONCE(wf->bss_dirty)) {
		/* an AP-initiated deauth left the firmware holding BSS 0; that flag is
		 * set on the RX workqueue where a command cannot be waited for, so it is
		 * paid for here, in process context, before the join re-activates
		 */
		dev_info(wf->dev, "join: owed a BSS 0 deactivate, paid before the activate\n");
		mt6771_bss_deactivate(wf);
		WRITE_ONCE(wf->bss_dirty, false);
	}
	if (!wf->bss_active) {
		ret = mt6771_bss_activate(wf);
		if (!ret)
			wf->bss_active = true;
	}
	mutex_unlock(&wf->lock);

	/* DEBUG ONLY -- the sysfs arm above. The channel was never asked for on this
	 * join, so say so before the fail: path, which aborts a grant only when
	 * ch_got claims we hold one.
	 */
	if (READ_ONCE(wf->fail_join)) {
		WRITE_ONCE(wf->fail_join, false);
		WRITE_ONCE(wf->ch_got, false);
		dev_err(wf->dev, "join: failed on purpose (fail_join armed)\n");
		status = WLAN_STATUS_UNSPECIFIED_FAILURE;
		goto fail;
	}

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
	/* And what the host told the firmware this channel is, in both enums. The BSS info's phy
	 * set, its non-HT rate index and the fixed rate all key off wf->band, and the grant event
	 * carries the firmware's own ucRfBand. They are different enums -- nl80211 numbers 2.4 GHz
	 * and 5 GHz as 0 and 1, gen3 as 1 and 2 (include/nic/wlan_def.h:560) -- and integ20 read
	 * the two raw values side by side on three joins and took that base difference for an
	 * off-by-one. So print the byte actually written to the descriptor, named, beside the
	 * host's. Nothing here reconciles them by arithmetic.
	 */
	{
		bool is5 = wf->band == NL80211_BAND_5GHZ;
		u8 phy_set = (is5 ? PHY_TYPE_SET_OFDM :
			      PHY_TYPE_SET_HR_DSSS | PHY_TYPE_SET_ERP) |
			     (wf->ht_ap ? PHY_TYPE_SET_HT : 0);

		dev_info(wf->dev, "join: channel %u goes out as %s, band host %u firmware %u, phy set 0x%02x, non-HT index %u, fixed rate 0x%02x\n",
			 wf->chan, is5 ? "5 GHz" : "2.4 GHz", wf->band,
			 is5 ? (u8)BAND_5G : (u8)BAND_2G4, phy_set,
			 is5 ? PHY_TYPE_OFDM_INDEX : PHY_TYPE_ERP_INDEX,
			 wf->fixed_rate);
	}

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
		m->u.assoc_req.listen_interval = cpu_to_le16(READ_ONCE(wf->ps_off) ? 0 :
						       LISTEN_INTERVAL);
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
		/* the HT Capabilities element, unless the supplicant sent one itself;
		 * gen3 emits it whenever the peer's STA record carries the HT bit
		 * (rlm.c:195-198), which is what wf->ht_ap records
		 */
		if (wf->ht_ap && !cfg80211_find_ie(WLAN_EID_HT_CAPABILITY,
						   wf->sme_ie, wf->sme_ie_len))
			p += mt6771_ht_cap_ie(p);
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

	/* 7: QoS is what the association response says, as gen3 decides it
	 * (que_mgt.c:4346-4378).
	 */
	wf->qos_ap = mt6771_is_qos_ap(wf->assoc_resp_ie, wf->assoc_resp_ie_len);

	/* 7b: and its EDCA parameters go to the firmware, as the other half of that
	 * same branch does (que_mgt.c:4391-4399 -> nic.c:2408). Forced, as gen3
	 * forces the response; if the response carries no WMM Parameter IE the
	 * parameters stay the beacon's parsed in .connect, which is what gen3's gate
	 * then sends because the beacon is where fgIsWmmSupported came from
	 * (que_mgt.c:4701). With no WMM IE in either, gen3 sends nothing (4398), so
	 * neither do we, and the firmware keeps its own defaults. A failed command
	 * does not fail the join: gen3 discards nicQmUpdateWmmParms()'s status here
	 * (que_mgt.c:4399 does not look at it).
	 */
	mt6771_parse_wmm_param(wf, wf->assoc_resp_ie, wf->assoc_resp_ie_len, true);
	if (wf->wmm_param) {
		ret = mt6771_wmm_send(wf);
		if (ret < 0)
			dev_err(wf->dev, "wmm: 0x1d failed (%d), the firmware keeps its own EDCA defaults\n",
				ret);
	} else {
		dev_info(wf->dev, "wmm: no WMM Parameter IE from the AP%s, 0x1d not sent; the firmware keeps its own EDCA defaults\n",
			 wf->wmm_supported ? " (an Information IE only)" : "");
	}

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
	/* Before the result: cfg80211 has to be able to find the BSS we are reporting,
	 * or it warns and drops the completion and iwd reconnects us.
	 */
	mt6771_conn_bss_inform(wf);
	cfg80211_connect_result(wf->ndev, wf->bssid, wf->assoc_req, wf->assoc_req_len,
				wf->assoc_resp_ie, wf->assoc_resp_ie_len,
				WLAN_STATUS_SUCCESS, GFP_KERNEL);
	kfree(f);
	mutex_unlock(&wf->conn_lock);
	return;
fail:
	kfree(f);
	/* Only teardown prints these counters, and a join that fails here never reaches
	 * .disconnect -- so a first join's block-ack numbers went unreported until the
	 * next join reset them, and one join's figures had to be read off the following
	 * join's teardown line. Teardown prints them and frees what a session still
	 * holds.
	 */
	mt6771_ba_teardown(wf);
	if (wf->ch_got && wf->ch_status == EVENT_CH_STATUS_GRANT)
		mt6771_ch_privilege(wf, CMD_CH_ACTION_ABORT, wf->chan, wf->band);
	/* A join that dies before cfg80211_connect_result() never reaches .disconnect,
	 * so nothing took BSS 0 down in the firmware and its station record went on
	 * holding this AP's address. Measured on the F3: the first join died at auth,
	 * the second opened with "join: bss active 1 owed-deactivate 0 connected 0",
	 * and the firmware's AUTH/ASSOC dumps printed the first AP's address
	 * (in its WTB words) through all three
	 * joins although the last two associated with different BSSIDs -- that is the
	 * entry a later key command has to match. gen3 leaves no such path: whenever
	 * the AIS FSM falls back to AIS_STATE_IDLE with no request pending it clears
	 * net active and deactivates, with the comment "// sync with firmware" above
	 * the call (mgmt/ais_fsm.c:1049-1055, nicDeactivateNetwork() at
	 * nic/nic.c:1520-1545). This is process context, so pay it here instead of
	 * waiting for the next join; if the command did not get through, leave the debt
	 * for that join to pay. The BSS goes disconnected before it goes inactive, the
	 * way .disconnect does it, and the AP's station record goes first: on the HiPad
	 * Plus (the same MT6631) the BSS reset alone did not bring the data path back
	 * after a failed join, and the vendor frees the record on that path
	 * (cnmStaSendRemoveCmd(), mgmt/cnm_mem.c:1025-1046). Measured on the F3 by every
	 * integ13..integ18 capture, each of which joined after a failed auth on another
	 * channel; see the two 2026-12-09 audits under mediatek/software/audit, the HiPad
	 * peripheral sweep and the F3 failed-join confound.
	 */
	ret = mt6771_sta_rec_remove(wf);
	/* Not the number mtk_consys_wifi_cmd() returns: on success that is the command's
	 * sequence number, and 0223c8b8c0b58's line printed 15 and 26 where it meant 0.
	 * Print success as 0 and a failure as its own negative errno, as 244f0e64e068f
	 * did for the BSS info.
	 */
	dev_info(wf->dev, "join: failed; StaRec removed: %d\n", ret < 0 ? ret : 0);
	mt6771_bss_info(wf, false);
	if (wf->bss_active) {
		if (mt6771_bss_deactivate(wf))
			WRITE_ONCE(wf->bss_dirty, true);
	}
	WRITE_ONCE(wf->connecting, false);
	cfg80211_connect_result(wf->ndev, wf->bssid, NULL, 0, NULL, 0, status, GFP_KERNEL);
	mutex_unlock(&wf->conn_lock);
}

/*
 * Everything the join takes from the AP's beacon or probe-response IEs. It runs on
 * the cfg80211 entry's IEs when there is one, and on our saved copy of the last
 * beacon from that BSSID when there is not, so the two routes cannot drift.
 */
static void mt6771_apply_ap_ies(struct mt6771_wifi *wf, const u8 *ie, size_t ielen)
{
	const u8 *tim, *idle;

	mt6771_parse_rates(ie, ielen, &wf->op_rates, &wf->basic_rates);
	mt6771_parse_ht_cap(wf, ie, ielen);
	mt6771_parse_ht_op(wf, ie, ielen);
	wf->qos_ap = mt6771_is_qos_ap(ie, ielen);
	/* The EDCA parameters this BSS advertises in its beacon or probe response.
	 * gen3 reads them from the scan result as well, and the flag it tests before
	 * sending 0x1d comes from there (que_mgt.c:4701,4718, tested at 4398), so the
	 * association response is not the only source. Not forced: an unchanged set
	 * count and identical parameters do not re-send (4442-4445, 4571-4608).
	 */
	wf->wmm_supported = false;
	wf->wmm_param = false;
	wf->wmm_sc = 0;
	memset(wf->ac, 0, sizeof(wf->ac));
	mt6771_parse_wmm_param(wf, ie, ielen, false);
	/* The AP's idle budget, in the same two sources the rest of this function reads.
	 * Element 90 is id, length, u16 period in units of 1000 TU, u8 option whose BIT(0)
	 * means Protected Keep-Alive Required (include/nic/mac.h:1909-1913); gen3 parses it
	 * into the STA record at mgmt/rlm.c:1885-1890.
	 */
	idle = cfg80211_find_ie(WLAN_EID_BSS_MAX_IDLE_PERIOD, ie, ielen);
	wf->ap_max_idle = idle && idle[1] >= 3 ? get_unaligned_le16(idle + 2) : 0;
	wf->ap_idle_opt = idle && idle[1] >= 3 ? idle[4] & BIT(0) : 0;
	dev_info(wf->dev, "keep-alive: AP max idle %u (x1000 TU), option 0x%02x, override %u s; mgmt from AP: deauth %u disassoc %u other %u\n",
		 wf->ap_max_idle, wf->ap_idle_opt, READ_ONCE(wf->keepalive_s),
		 wf->rx_mgmt_deauth, wf->rx_mgmt_disassoc, wf->rx_mgmt_other);
	tim = cfg80211_find_ie(WLAN_EID_TIM, ie, ielen);
	if (tim && tim[1] >= 2 && tim[3])
		wf->dtim = tim[3];
}

/*
 * The join can be built without the cfg80211 entry when we hold the last beacon of
 * the very BSSID the request names: it carries the capability, the beacon interval
 * and the IE bytes, the three things cfg80211_connect_params lacks (the request
 * carries the SSID, the BSSID or bssid_hint, the channel and the supplicant's own
 * IEs, none of which is the AP's HT/WMM advertisement). False when we have nothing
 * for that BSSID, or hold one from another channel: .connect fails honestly then.
 */
static bool mt6771_join_from_saved(struct mt6771_wifi *wf,
				   struct cfg80211_connect_params *sme,
				   const u8 *bssid)
{
	bool found, wrong_chan = false;

	if (!is_valid_ether_addr(bssid))
		return false;
	mutex_lock(&wf->lock);
	found = wf->ap_ie && ether_addr_equal(wf->ap_bssid, bssid);
	if (found && sme->channel && sme->channel->hw_value != wf->ap_chan)
		wrong_chan = true;
	if (found && !wrong_chan) {
		ether_addr_copy(wf->bssid, bssid);
		wf->beacon_int = wf->ap_beacon_int;
		wf->cap = wf->ap_cap;
		if (sme->channel) {
			wf->chan = sme->channel->hw_value;
			wf->band = sme->channel->band;
		} else {
			wf->chan = wf->ap_chan;
			wf->band = wf->ap_band;
		}
		mt6771_apply_ap_ies(wf, wf->ap_ie, wf->ap_ie_len);
	}
	mutex_unlock(&wf->lock);
	if (wrong_chan)
		dev_err(wf->dev, "connect: the only beacon we hold of %pM is on channel %u, the request asks for %u\n",
			bssid, wf->ap_chan, sme->channel->hw_value);
	else if (found)
		dev_info(wf->dev, "connect: the cfg80211 entry has aged out, the join is built from the last beacon we took from %pM: %zu B of IEs, cap 0x%04x, %u TU\n",
			 bssid, wf->ap_ie_len, wf->cap, wf->beacon_int);
	return found && !wrong_chan;
}

static int mt6771_cfg_connect(struct wiphy *wiphy, struct net_device *ndev,
			      struct cfg80211_connect_params *sme)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	const struct cfg80211_bss_ies *ies;
	struct cfg80211_bss *bss;

	if (wf->connecting || wf->connected || READ_ONCE(wf->scanning))
		return -EBUSY;
	bss = cfg80211_get_bss(wiphy, sme->channel, sme->bssid, sme->ssid, sme->ssid_len,
			       IEEE80211_BSS_TYPE_ESS, IEEE80211_PRIVACY_ANY);
	if (bss) {
		ether_addr_copy(wf->bssid, bss->bssid);
		wf->chan = bss->channel->hw_value;
		wf->band = bss->channel->band;
		wf->beacon_int = bss->beacon_interval;
		wf->cap = bss->capability;
	} else if (!mt6771_join_from_saved(wf, sme,
			is_valid_ether_addr(sme->bssid) ? sme->bssid : sme->bssid_hint)) {
		dev_err(wf->dev, "connect: no such BSS in the scan results, and no beacon of it held either; the request carries the SSID, the BSSID and the channel but not the AP's capability, beacon interval, HT or WMM IEs\n");
		return -ENOENT;
	}
	wf->privacy = !!(wf->cap & WLAN_CAPABILITY_PRIVACY);
	wf->dtim = 1;
	mt6771_ba_teardown(wf);		/* a fresh join starts with no sessions */
	/* ... and with no answers either. These belong to the join that is about to
	 * happen, and nothing but the deauth/disassoc branch of mt6771_conn_frame()
	 * clears them: left at the previous join's values, a missing association
	 * response reads as a refusal -- mt6771_join_work()'s `if (i == 3 ||
	 * wf->assoc_status)` is true on the very first timeout when assoc_status is
	 * still the 0 of the last success -- so the second join in a boot gave up
	 * after one attempt instead of retrying, and the EDCA send and the IE handed
	 * to cfg80211 came from the previous AP's response. The counters go with
	 * them, so the "ba: addba ..." line of a run reports that join alone.
	 */
	wf->auth_status = wf->assoc_status = 0xffff;
	wf->assoc_aid = 0;
	kfree(wf->assoc_resp_ie);
	wf->assoc_resp_ie = NULL;
	wf->assoc_resp_ie_len = 0;
	wf->ba_addba = wf->ba_delba = wf->ba_hold = wf->ba_dup = wf->ba_drop = 0;
	wf->ba_flushed = wf->ba_nosn = wf->ba_noqos = 0;
	wf->ba_policy_delay = 0;
	WRITE_ONCE(wf->ba_trace, 0);
	wf->rx_beacons_conn = 0;		/* the disconnect line counts this join */
	wf->link_kicks = wf->link_ignored = 0;
	if (bss) {
		const struct cfg80211_bss_ies *bcon, *plain;
		size_t ielen;
		u8 *keep;

		rcu_read_lock();
		/* the beacon is the AP's own words; the entry's `ies` may hold a
		 * probe-response variant of the same elements, so prefer beacon_ies
		 */
		bcon = rcu_dereference(bss->beacon_ies);
		plain = rcu_dereference(bss->ies);
		ies = bcon ? bcon : plain;
		ielen = ies->len;
		mt6771_apply_ap_ies(wf, ies->data, ielen);
		keep = kmemdup(ies->data, ielen, GFP_ATOMIC);	/* the copy is what has to
								 * be under RCU, and it is a
								 * few hundred bytes once per
								 * join, not per frame
								 */
		rcu_read_unlock();
		cfg80211_put_bss(wiphy, bss);
		/* One snapshot, taken where the join actually found the BSS: the
		 * capability, beacon interval, channel and IE bytes are the things
		 * cfg80211_connect_params does not carry, and this is what
		 * mt6771_join_from_saved() offers when the entry has since aged out of
		 * cfg80211's cache. It needs no beacon from the firmware, which K's run
		 * suggests it does not send while associated.
		 */
		if (keep) {
			mutex_lock(&wf->lock);
			kfree(wf->ap_ie);
			wf->ap_ie = keep;
			wf->ap_ie_len = ielen;
			wf->ap_cap = wf->cap;
			wf->ap_beacon_int = wf->beacon_int;
			ether_addr_copy(wf->ap_bssid, wf->bssid);
			wf->ap_chan = wf->chan;
			wf->ap_band = wf->band;
			mutex_unlock(&wf->lock);
		}
	}
	/* DEBUG ONLY, the control arm: ht_off makes this one join a legacy station. Taken
	 * here, after the AP's IEs are in and before the join is queued, so both sources
	 * -- the cfg80211 entry and the beacon we hold -- go through it, and the connect:
	 * HT line below prints 0 for the arm, which is the reading that says the control
	 * was actually taken.
	 */
	if (READ_ONCE(wf->ht_off)) {
		WRITE_ONCE(wf->ht_off, false);
		wf->ht_ap = false;
		dev_info(wf->dev, "ht_off: this join associates as a legacy station -- no HT Capabilities element in the association request, no HT block in the StaRec, no HT bit in the phy set\n");
	}
	wf->fixed_rate = mt6771_lowest_basic_code(wf->basic_rates, wf->band);
	wf->ssid_len = min_t(size_t, sme->ssid_len, IEEE80211_MAX_SSID_LEN);
	memcpy(wf->ssid, sme->ssid, wf->ssid_len);
	kfree(wf->sme_ie);
	wf->sme_ie = kmemdup(sme->ie, sme->ie_len, GFP_KERNEL);
	wf->sme_ie_len = wf->sme_ie ? sme->ie_len : 0;
	dev_info(wf->dev, "connect: channel %u, privacy %u, rates 0x%04x basic 0x%04x fixed 0x%02x, beacon %u TU dtim %u, %zu B of supplicant IEs\n",
		 wf->chan, wf->privacy, wf->op_rates, wf->basic_rates, wf->fixed_rate,
		 wf->beacon_int, wf->dtim, wf->sme_ie_len);
	dev_info(wf->dev, "connect: HT %u (AP cap 0x%04x ampdu 0x%02x MCS 0x%02x/0x%02x), HT Op 0x%02x/0x%04x/0x%04x, protect %u gf %u rifs %u, QoS %u\n",
		 wf->ht_ap, wf->ap_ht_cap, wf->ap_ht_ampdu, wf->ap_ht_mcs[0],
		 wf->ap_ht_mcs[4], wf->ht_op_info1, wf->ht_op_info2,
		 wf->ht_op_info3, wf->ht_protect, wf->ht_gf, wf->ht_rifs,
		 wf->qos_ap);
	WRITE_ONCE(wf->ptk_installed, false);
	WRITE_ONCE(wf->gtk_installed, false);
	WRITE_ONCE(wf->default_key_seen, false);
	wf->ptk_removed = false;
	wf->gtk_removed = false;
	WRITE_ONCE(wf->eapol_pid, 0);
	WRITE_ONCE(wf->connecting, true);
	queue_work(wf->txq_wq, &wf->conn_work);
	return 0;
}

static int mt6771_cfg_disconnect(struct wiphy *wiphy, struct net_device *ndev, u16 reason)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	struct ieee80211_mgmt m = { };
	int deauth_tx = -1;

	flush_work(&wf->conn_work);
	mutex_lock(&wf->conn_lock);
	if (wf->connected) {
		m.frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_DEAUTH);
		ether_addr_copy(m.da, wf->bssid);
		ether_addr_copy(m.sa, wf->addr);
		ether_addr_copy(m.bssid, wf->bssid);
		m.u.deauth.reason_code = cpu_to_le16(reason);
		/* gen3 sends the same frame from the host (nicSendDeauthFrame() fills SA
		 * with our MAC and BSSID with the target's, auth.c:788-793) and leaves the
		 * sequence number zero for the firmware to fill (auth.c:795,
		 * "Clear the SEQ/FRAG_NO field(HW won't overide the FRAG_NO...)"), which
		 * is what our zeroed `m` does too. What was unchecked is whether the
		 * enqueue worked: the AP has to see this frame or it keeps its association
		 * for us, and the next auth then comes back as a departure announcement.
		 */
		deauth_tx = mt6771_mgmt_tx(wf, (u8 *)&m, 24 + 2);
		WRITE_ONCE(wf->connected, false);
		WRITE_ONCE(wf->ptk_installed, false);
		WRITE_ONCE(wf->gtk_installed, false);
		netif_carrier_off(ndev);
		mt6771_ba_teardown(wf);
		mt6771_bss_info(wf, false);
		mt6771_bss_deactivate(wf);	/* nicDeactivateNetwork(): the firmware
						 * must drop BSS 0 too, not only our view
						 * of it
						 */
		mt6771_ch_privilege(wf, CMD_CH_ACTION_ABORT, wf->chan, wf->band);
		dev_info(wf->dev, "disconnect: reason %u; deauth tx %d; rx data %u (raw %u, eapol %u), tx data %u eapol %u fail %u, cfg80211 informs %u, beacons of our BSS while connected %u, link kicks %u ignored %u\n",
			 reason, deauth_tx, wf->rx_data, wf->rx_data_raw, wf->rx_eapol, wf->tx_data,
			 wf->tx_eapol, wf->tx_fail, wf->informed, wf->rx_beacons_conn,
			 wf->link_kicks, wf->link_ignored);
	}
	mutex_unlock(&wf->conn_lock);
	cfg80211_disconnected(ndev, reason, NULL, 0, true, GFP_KERNEL);
	return 0;
}

/*
 * CMD_ID_DEFAULT_KEY_ID, the command that names the key a BSS uses. gen3's cfg80211 glue
 * sends it straight from .set_default_key (os/linux/gl_cfg80211.c:335-349, which passes
 * key_index/unicast/multicast through unchanged), and its OID handler records the answer on
 * the BSS -- fgTxBcKeyExist = TRUE and ucTxDefaultKeyID = key id when the key is the
 * multicast one (common/wlan_oid.c:10394-10401). A driver that returns 0 here leaves the
 * firmware with no broadcast key for the BSS: on the F3 the privacy check right after our
 * group install says g_ucBCKey=254 (none) while printing the key bytes it has just been
 * given for WTIDX 2, and with no usable group key no ARP reply or DHCP offer can be read.
 */
static int mt6771_default_key(struct mt6771_wifi *wf, u8 idx, bool unicast, bool multicast,
			      const char *who)
{
	u8 c[DEFAULT_KEY_CMD_LEN] = { 0, idx, unicast, multicast };
	int ret;

	if (unicast && !multicast)
		return 0;		/* gl_cfg80211.c:338-339: nothing for the firmware */

	ret = mtk_consys_wifi_cmd(wf->cs, CMD_ID_DEFAULT_KEY_ID, true, c, sizeof(c));
	dev_info(wf->dev, "default_key: bss 0 idx %u unicast %u multicast %u by %s: %d\n",
		 idx, unicast, multicast, who, ret < 0 ? ret : 0);
	if (ret < 0)
		return ret;

	WRITE_ONCE(wf->default_key_seen, true);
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
	c[12] = pairwise ? idx : GROUP_KEY_ID;
	c[13] = params->key_len;
	c[14] = pairwise ? AP_WLAN_INDEX : AP_BMC_WLAN_INDEX;
	memcpy(c + 16, params->key, params->key_len);
	if (!pairwise && params->seq && params->seq_len <= 16)
		memcpy(c + 48, params->seq, params->seq_len);
	ret = mtk_consys_wifi_cmd(wf->cs, CMD_ID_ADD_REMOVE_KEY, true, c, sizeof(c));
	dev_info(wf->dev, "add_key: %s idx %u fw key id %u CCMP on WTBL %u%s: %d\n",
		 pairwise ? "pairwise" : "group", idx, c[12], c[14],
		 pairwise ? (left ? ", after 4/4's TX done" : ", 4/4's TX done NOT seen") : "",
		 ret < 0 ? ret : 0);
	if (ret < 0)
		return ret;
	if (pairwise) {
		WRITE_ONCE(wf->ptk_installed, true);
		wf->ptk_removed = false;
	} else {
		WRITE_ONCE(wf->gtk_installed, true);
		wf->gtk_removed = false;
		/* iwd normally follows a group install with SET_DEFAULT_KEY. If it has not
		 * by the time the key is in, ask anyway: the BSS has no broadcast key for
		 * the firmware until it is told which one it is, and that is what the
		 * g_ucBCKey=254 printed right after this command on the F3 is saying -- on a
		 * WTBL entry whose key bytes the firmware printed two lines earlier.
		 */
		if (!READ_ONCE(wf->default_key_seen))
			mt6771_default_key(wf, GROUP_KEY_ID, false, true,
					   "the group install");
	}
	return 0;
}

static int mt6771_cfg_del_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link_id,
			      u8 idx, enum nl80211_key_type type, const u8 *mac)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);
	bool pairwise = type == NL80211_KEYTYPE_PAIRWISE;
	u8 c[KEY_CMD_LEN] = { };
	int ret;

	/*
	 * This returned 0 and left ptk_installed set, and mt6771_tx_work() passes
	 * that flag as the protect bit of every TX descriptor. Once the supplicant
	 * deleted the pairwise key and sent the next EAPOL in the clear, this driver
	 * encrypted it, the AP dropped it, and the join sat until the supplicant
	 * timed out. The firmware was never told either: it kept the WTBL entry.
	 *
	 * The command is now composed the way gen3 composes one. Its remove is the
	 * zeroed CMD_802_11_KEY with only the identifying fields filled -- key id,
	 * peer address, BSS index (common/wlan_oid.c:2807-2812) -- and nothing else:
	 * ucTxKey stays 0, because that field belongs to the add (wlan_oid.c:2382).
	 * The group key is answered as the vendor answers it, with one command at key
	 * id 0 whose peer address is the broadcast address (common/wlan_oid.c:1936
	 * UINT_8 aucBCAddr[] = BC_MAC_ADDR, :1975-1983 kalMemZero, ucAddRemove = 0,
	 * ucKeyId = 0, aucPeerAddr = aucBCAddr, ucKeyType = 0): the firmware keeps a
	 * single broadcast key on the BSS's own entry (its privacy dump prints one
	 * g_ucBCKey), so the six calls cfg80211 makes on a flush -- idx 0..5, all
	 * naming that one key -- are six commands at the same entry. A unicast key is
	 * identified by the peer address and the caller's key id, on the entry the
	 * station record was given (wlan_oid.c:2810-2826, ucWlanIndex taken from the
	 * sta rec at :2826).
	 */
	if (pairwise) {
		if (wf->ptk_removed)
			return 0;
		wf->ptk_removed = true;
		c[2] = 1;			/* ucKeyType: unicast, a sta rec exists */
		ether_addr_copy(c + 4, mac ? mac : wf->bssid);
		c[12] = idx;
		c[14] = AP_WLAN_INDEX;		/* what mt6771_sta_rec() assigned (c[54]) */
	} else {
		if (wf->gtk_removed)
			return 0;
		wf->gtk_removed = true;
		eth_broadcast_addr(c + 4);	/* aucBCAddr, not the AP's address */
		c[12] = 0;			/* one broadcast key, key id 0 */
		c[14] = AP_BMC_WLAN_INDEX;
	}
	c[0] = 0;				/* remove */
	c[10] = 0;				/* ucBssIdx: the AIS BSS (wlan_oid.c:2812) */
	c[13] = 0;				/* no key material in a remove */
	ret = mtk_consys_wifi_cmd(wf->cs, CMD_ID_ADD_REMOVE_KEY, true, c, sizeof(c));
	dev_info(wf->dev, "del_key: %s idx %u on WTBL %u: %d\n",
		 pairwise ? "pairwise" : "group", c[12], c[14], ret < 0 ? ret : 0);
	if (pairwise)
		WRITE_ONCE(wf->ptk_installed, false);
	else
		WRITE_ONCE(wf->gtk_installed, false);
	return 0;
}

static int mt6771_cfg_set_default_key(struct wiphy *wiphy, struct net_device *ndev,
				      int link_id, u8 idx, bool unicast, bool multicast)
{
	struct mt6771_wifi *wf = *(struct mt6771_wifi **)wiphy_priv(wiphy);

	/* cfg80211's idx is the supplicant's own bookkeeping. The id the firmware matches a
	 * received group frame against is the one its broadcast entry carries, and that is
	 * GROUP_KEY_ID -- see mt6771_cfg_add_key().
	 */
	if (multicast && !unicast && READ_ONCE(wf->gtk_installed))
		idx = GROUP_KEY_ID;

	return mt6771_default_key(wf, idx, unicast, multicast, "cfg80211");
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
		/* the AP's RX block-ack session, and the bubble check the firmware
		 * may also raise itself: bodies at include/nic/que_mgt.h:438-467
		 */
		if (b[4] == EVENT_ID_RX_ADDBA && len >= 8 + 8) {
			const u8 *e = b + 8;
			u16 ps = get_unaligned_le16(e + 2);

			dev_info(wf->dev, "ba: +ADDBA sta rec %u dialog %u tid %u buffer %u -> window %u at ssn %u (ps 0x%04x policy %s timeout %u)\n",
				 e[0], e[1],
				 BA_PARAM_TID(ps), BA_PARAM_SIZE(ps),
				 BA_PARAM_SIZE(ps) + BA_WIN_INC,
				 get_unaligned_le16(e + 6) >> RX_STATUS_SEQ_SHIFT,
				 ps, BA_PARAM_POLICY(ps) ? "immediate" : "DELAYED",
				 get_unaligned_le16(e + 4));
			if (!BA_PARAM_POLICY(ps))
				wf->ba_policy_delay++;	/* the vendor would have declined
							 * this one (que_mgt.c:6038-6045)
							 */
			mt6771_ba_add(wf, BA_PARAM_TID(ps),
				      get_unaligned_le16(e + 6) >> RX_STATUS_SEQ_SHIFT,
				      BA_PARAM_SIZE(ps));
			return;
		}
		if (b[4] == EVENT_ID_RX_DELBA && len >= 8 + 2) {
			dev_info(wf->dev, "ba: -DELBA sta rec %u tid %u\n", b[8], b[9]);
			mt6771_ba_del(wf, b[9]);
			return;
		}
		if (b[4] == EVENT_ID_CHECK_BUBBLE && len >= 8 + 2) {
			mt6771_ba_check(wf, b[9] < BA_TID_NUM ? b[9] : -1);
			return;
		}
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
			/* the beacons of our own BSS are the only frames the firmware
			 * gives us while connected, and cfg80211 ages an entry out of
			 * its cache 60 s after the last inform: without this, a connect
			 * five seconds after a disconnect finds "no such BSS in the
			 * scan results" for every BSS of the SSID, which is what the F3
			 * did at 669.98 s for all five Daedaleus BSSes
			 */
			if (mt6771_inform(wf, b, len))
				wf->informed++;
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
			/*
			 * This work owns the unmask: the thread masked the HIF before
			 * queueing us, so breaking out here without a rearm leaves the
			 * mask set and no packet reader armed. Rearm (which reads WHISR
			 * and re-enables INT_EN) and let the next interrupt take it back.
			 */
			if (wf->irq)
				mtk_consys_wifi_irq_rearm(wf->cs);
			return;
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
 * The NVRAM record is the unit's RF calibration, so the unit's own copy comes
 * first: the stock name, which no package installs (a provisioning step or a
 * hand copy puts it there). Only without it is the package's template taken
 * (MTK_CONSYS_FW_PKG), which is another unit's record with its address zeroed.
 * The other CONSYS files go the other way (mtk_consys_request_firmware()):
 * the packaged copy first. Sets *name to the file that was loaded.
 */
static int mt6771_nvram_request(struct mt6771_wifi *wf, const struct firmware **fw,
				const char **name)
{
	*name = NVRAM_NAME;
	if (!request_firmware_direct(fw, NVRAM_NAME, wf->dev))
		return 0;
	*name = MTK_CONSYS_FW_PKG("mt6771_wifi_nvram");
	return firmware_request_nowarn(fw, *name, wf->dev);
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
	const char *src = NULL, *name;
	bool en5 = false;

	if (!of_get_mac_address(wf->dev->parent->of_node, wf->addr))
		src = "the device tree";

	if (!mt6771_nvram_request(wf, &fw, &name)) {
		if (fw->size >= NVRAM_LEN) {
			en5 = fw->data[NVRAM_SUPPORT_5G] && fw->data[NVRAM_ENABLE_5G];
			if (!src && is_valid_ether_addr(fw->data + NVRAM_MAC)) {
				ether_addr_copy(wf->addr, fw->data + NVRAM_MAC);
				src = "the NVRAM record";
			}
			dev_info(wf->dev, "NVRAM record %s (%s): %zu B, 5 GHz support %u enable %u\n",
				 name, strcmp(name, NVRAM_NAME) ? "the package template" : "this unit's",
				 fw->size, fw->data[NVRAM_SUPPORT_5G], fw->data[NVRAM_ENABLE_5G]);
		} else {
			dev_warn(wf->dev, "NVRAM record %s: %zu B, expected %u: ignored\n",
				 name, fw->size, NVRAM_LEN);
		}
		release_firmware(fw);
	} else {
		dev_info(wf->dev, "no NVRAM record (%s, %s)\n", NVRAM_NAME,
			 MTK_CONSYS_FW_PKG("mt6771_wifi_nvram"));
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
	spin_lock_init(&wf->ba_lock);
	INIT_DELAYED_WORK(&wf->ba_work, mt6771_ba_work_fn);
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
	mt6771_band_ht_cap(&wf->band2);
	wiphy->bands[NL80211_BAND_2GHZ] = &wf->band2;

	if (!hw5_off && en5) {
		memcpy(wf->channels5, mt6771_channels_5ghz, sizeof(wf->channels5));
		wf->band5.band = NL80211_BAND_5GHZ;
		wf->band5.channels = wf->channels5;
		wf->band5.n_channels = ARRAY_SIZE(wf->channels5);
		wf->band5.bitrates = RATES_OFDM;
		wf->band5.n_bitrates = N_RATES_OFDM;
		mt6771_band_ht_cap(&wf->band5);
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
		dev_warn(dev, "no bench attributes (txtest, fail_join, ht_off, keepalive, ps_off)\n");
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
	cancel_delayed_work_sync(&wf->ba_work);
	mt6771_ba_teardown(wf);
	destroy_workqueue(wf->txq_wq);
	skb_queue_purge(&wf->txq);
	kfree(wf->sme_ie);
	kfree(wf->assoc_req);
	kfree(wf->assoc_resp_ie);
	kfree(wf->ap_ie);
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
