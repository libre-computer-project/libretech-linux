// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek CONSYS (the connectivity subsystem inside MT6771 / MT8183-family
 * SoCs, in front of an MT6631 Wi-Fi / Bluetooth / GPS / FM radio): power the
 * block, prove it is alive by reading its chip id, and start its MCU in ROM.
 *
 * Milestones M0 / M1: no
 * firmware and no WMT protocol here (WMT runs over the BTIF tty). The sequence
 * is the stock wmt_drv.ko's (that doc's section 2), expressed through the
 * mainline providers:
 *
 *   stock                               here
 *   regulator_get vcn18/vcn28/vcn33_*   vcn18-, vcn28-, vcn33-supply
 *   scpsys "conn" clock                 the CONN power domain (runtime PM)
 *   [0x10007018] bit 12, keyed          resets = TOPRGU CONN_MCU_SW_RST (12)
 *   [0x10001380] EMI page | 0x2000      mediatek,infracfg syscon, offset 0x380
 *   consys-reserve-memory               memory-region (2 MiB, 2 MiB aligned)
 *   poll [0x18070008] == 0x788          the same, 10 tries 20 ms apart
 *   GPIO113-121 mode 1 (A-die lines)    pinctrl "default" state in the DT
 *
 * The order is the GPL source's (mtk_wcn_consys_hw_reg_ctrl() and its mt6771
 * ops): rails, 150 us, MCU reset asserted, CONN power on, 10 us, chip id --
 * read with the MCU still in reset; then the ROM select, the MBIST bypass and
 * the two AFE (A-die interface PLL / GPS) values, then the MCU release and
 * 20 ms. The EMI remap is the stock probe-time write.
 *
 * M3a (test path): writing the wifi_start attribute, after the WMT power-on
 * and ROM patches have run over BTIF, takes the Wi-Fi MCU from ROM to its RAM
 * code over the Wi-Fi host interface and reports its ready bit; wifi_regs
 * reads that interface's registers. M3b (test path): writing wifi_init after
 * that runs the rest of the gen3 wlanAdapterStart() -- the NIC capability
 * query, whose reply carries the firmware version, and the basic config.
 * M3c (test path): writing wifi_scan ("domain" to send the domain first) gives
 * the firmware a locally administered address in the AIS BSS activation and
 * runs one passive 2.4 GHz scan, counting the beacons / probe responses.
 *
 * M3d: writing 1 to wifi_netdev (after the WMT power-on and ROM patches) adds
 * the auxiliary device "mtk_consys.wifi", to which the cfg80211 driver
 * (drivers/net/wireless/mediatek/mt6771-wifi) binds; it uses the exported
 * HIF calls below (include/linux/soc/mediatek/mtk-consys.h). All HIF access,
 * test attributes included, is serialised by hif_lock.
 *
 * Not reproduced: the PMIC "op_en" writes 0x1c5a = 1 and 0x1d1e = 1 (the
 * VCN18 / VCN33 software-mode selects, which the mainline MT6358 regulator
 * driver does not expose). The CONN 26 MHz buffer's mode is set below,
 * before the MCU release, through the regmap the vcn18 supply already holds.
 */

#include <linux/auxiliary_bus.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/workqueue.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jhash.h>
#include <linux/jiffies.h>
#include <linux/random.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include "mtk-consys-wmt.h"

#define CONSYS_CHIP_ID			0x0008
#define CONSYS_CHIP_ID_MT6771		0x0788
#define CONSYS_CHIP_ID_TRIES		10
#define CONSYS_CHIP_ID_WAIT_MS		20

/*
 * The setup between the chip id and the MCU release, from the GPL source's
 * mt6771 ops (platform/mt6771.c, values in platform/include/mt6771.h):
 * update_consys_rom_desel(), consys_acr_reg_setting(), consys_afe_reg_setting().
 */
#define CONSYS_ROM_DESEL		0x0600
#define CONSYS_ROM_DESEL_VAL		0x001702a4	/* (0x17 << 16) | 0x2a4 */
#define CONSYS_MCU_CFG_ACR		0x0140
#define CONSYS_CPUPCR			0x0160	/* the MCU's PC (mt6771.h) */
#define CONSYS_MCU_CFG_ACR_MBIST	GENMASK(1, 0)	/* bypass at-speed MBIST */
#define CONSYS_AFE_WBG_PLL_03		0x0038
#define CONSYS_AFE_WBG_PLL_03_VAL	0x000c1df0
#define CONSYS_AFE_WBG_GPS_02		0x0054
#define CONSYS_AFE_WBG_GPS_02_VAL	0x110a2000

/*
 * MT6358 CW00, the DCXO clock-buffer register. The CONN/WCN buffer has TWO
 * fields: PMIC_XO_EXTBUF2_MODE, bits [4:3] (upmu_hw.h:4414-4416), and
 * PMIC_XO_EXTBUF2_EN_M, bit 5 (:4417-4419). Stock's preloader leaves mode 3
 * (WCN_BUF24_EN, the always-on buffer) with EN_M 0 inside
 * PMIC_CW00_INIT_VAL 0x4EDD (mtk_clkbuf_hw.c:82), written by
 * clk_buf_init_pmic_clkbuf() at :1566. The F3 came up in mode 1
 * (enable-baseband) with EN_M 1, and on MT6771 nothing ever holds that
 * buffer's request: WMT's clock-buffer call is gated by co_clock_type, and
 * consys_co_clock_type() returns 0 (platform/mt6771.c:397-400). Setting the
 * mode alone therefore left the buffer in a state stock never had. The regmap
 * is regulator_get_regmap() on vcn18: that supply's regulator device carries
 * the MT6358 pwrap map (16-bit registers, mtk-pmic-wrap.c:2159-2165).
 */
#define MT6358_DCXO_CW00		0x788
#define MT6358_XO_EXTBUF2_MASK		(GENMASK(4, 3) | BIT(5))
#define MT6358_XO_EXTBUF2_VAL		GENMASK(4, 3)	/* mode 3 = WCN_BUF24_EN, EN_M = 0 */
/* What mtk_consys_rails_off() may put back: the mode only. EN_M = 0 is
 * stock's value and the driver never asks for the buffer to stop, so a
 * removal must not overwrite bit 5 -- not even with what probe read there.
 */
#define MT6358_XO_EXTBUF2_MODE_MASK	GENMASK(4, 3)

#define INFRA_CONN_EMI_REMAP		0x0380
#define INFRA_CONN_EMI_PAGE		GENMASK(12, 0)
#define INFRA_CONN_EMI_EN		BIT(13)
#define CONSYS_EMI_PAGE_SHIFT		21	/* the remap is in 2 MiB pages */

/*
 * The Wi-Fi host interface (stock wifi@180f0000, "mediatek,wifi"): an
 * SDIO-like register window that the gen3 WLAN driver drives as if it were an
 * SDIO card (wlan/core/gen3/os/linux/hif/ahb_sdioLike/, the
 * android_kernel_modules_oppo_mt6771 GPL source): every access is a CMD52
 * (one CCCR byte of function 0) or CMD53 (function 1, the MT6630-style MCR
 * registers and data ports) described in CMD_SETUP, then the data through
 * CMD52_DATA or CMD53_DATA (include/sdio.h).
 */
#define HIF_CMD_SETUP			0x0000
#define HIF_CMD52_DATA			0x0004
#define HIF_IRQ_MASK			0x0200	/* __disable_irq() writes 1 */
#define HIF_CMD53_DATA			0x1000
#define HIF_RW_WRITE			BIT(31)
#define HIF_FUNC(n)			((u32)(n) << 28)
#define HIF_BLOCK_MODE			BIT(27)
#define HIF_ADDR(a)			(((u32)(a) & 0x1ffff) << 9)
#define HIF_COUNT(c)			((u32)(c) & 0x1ff)
#define HIF_FUNC_WIFI			1
#define HIF_BLKSZ			512	/* MY_SDIO_BLOCK_SIZE */

#define SDIO_CCCR_IOEX			0x02
#define SDIO_CCCR_IORX			0x03
#define SDIO_CCCR_IENX			0x04	/* bit 0 master, bit n function n */
#define SDIO_FBR_BLKSIZE(f)		((f) * 0x100 + 0x10)

/* function-1 registers (include/nic/mt6630_reg.h) */
#define MCR_WCIR			0x0000
#define WCIR_WLAN_READY			BIT(21)
#define WCIR_CHIP_ID			GENMASK(15, 0)
#define MCR_WHLPCR			0x0004
#define WHLPCR_FW_OWN_REQ_CLR		BIT(9)
#define WHLPCR_IS_DRIVER_OWN		BIT(8)
#define WHLPCR_INT_EN_CLR		BIT(1)
#define WHLPCR_INT_EN_SET		BIT(0)
#define MCR_WHCR			0x000c
#define WHCR_MAX_HIF_RX_LEN_NUM		GENMASK(13, 8)
#define WHCR_RX_ENHANCE_MODE_EN		BIT(16)
#define MCR_WHISR			0x0010
#define WHISR_ABNORMAL_INT		BIT(6)
#define WHISR_RX1_DONE_INT		BIT(2)
#define WHISR_RX0_DONE_INT		BIT(1)
#define MCR_WHIER			0x0014
#define WHIER_ABNORMAL_INT_EN		BIT(6)
#define WHIER_RX1_DONE_INT_EN		BIT(2)
#define WHIER_RX0_DONE_INT_EN		BIT(1)
#define MCR_WASR			0x0020
#define MCR_WTDR1			0x0034
#define MCR_WRDR0			0x0050
#define MCR_WRDR1			0x0054
#define MCR_D2HRM0R			0x0078
#define MCR_D2HRM1R			0x007c
#define MCR_WRPLR			0x0090
#define MCR_WASR2			0x00e0
#define MCR_WTQCR0			0x0130
#define WHIER_TX_DONE_INT_EN		BIT(0)

/*
 * TX credit (M3f-a). gen3 keeps it on the host: wlanQueryNicResourceInformation()
 * only resets host counters (nic/nic_tx.c nicTxResetResource()), each write
 * spends pages of 128 B (nicTxAcquireResource(), nicTxGetPageCount()), and a TX
 * done interrupt returns the pages released per HIF TX queue, read as 16 u16
 * from WTQCR0-7 (include/nic/hal.h HAL_READ_TX_RELEASED_COUNT,
 * nicTxReleaseResource()). Budgets are NIC_TX_BUFF_COUNT_TCx x 13 pages
 * (include/nic/nic_tx.h); TC4 carries commands, management and 802.1X frames to
 * the MCU and is credited from HIF_TX_CPU_INDEX (nic_tx.c arTcResourceControl).
 */
#define WIFI_TX_PAGE			128
#define WIFI_TX_PAGES_PER_FRAME		13
#define WIFI_TC_NUM			6
#define WIFI_TC4			4
#define WIFI_TX_CREDIT_WAIT_MS		1000

/* the init-state command set (include/nic_init_cmd_event.h) */
#define INIT_CMD_PQ_ID			0x8000
#define INIT_CMD_PDA_PQ_ID		0xc000
#define INIT_CMD_PACKET_TYPE_ID		0xa0
#define INIT_CMD_ID_DOWNLOAD_CONFIG	1
#define INIT_CMD_ID_WIFI_START		2
#define INIT_EVENT_ID_CMD_RESULT	1
#define DL_CFG_ENCRYPTION_MODE		BIT(0)
#define DL_CFG_ENCRYPT_IDX_SHIFT	1
#define DL_CFG_RESET_OPTION		BIT(3)
#define DL_CFG_ACK_OPTION		BIT(31)
#define CMD_PKT_SIZE_FOR_IMAGE		2048

/* the normal command set, after the ready bit (include/nic_cmd_event.h) */
#define WIFI_CMD_PQ_ID			0x8000	/* CMD_PQ_ID */
#define CMD_ID_BASIC_CONFIG		0x02
#define CMD_ID_GET_NIC_CAPABILITY	0x80
#define EVENT_ID_NIC_CAPABILITY		0x01
#define EVENT_ID_DEBUG_MSG		0x27
#define RXM_RXD_PKT_TYPE_SW_EVENT	0xe000	/* include/nic/nic_rx.h */
#define WIFI_NIC_CAPABILITY_LEN		116	/* sizeof(EVENT_NIC_CAPABILITY_T) */
#define WIFI_BASIC_CONFIG_LEN		8	/* sizeof(CMD_BASIC_CONFIG_T) */
#define WHISR_TX_DONE_INT		BIT(0)
#define WIFI_RX_BUF			4096

/*
 * M3c: the network address and one scan (include/nic_cmd_event.h, MT6631).
 * In gen3 the address is host-side (wlanUpdateNetworkAddress(): NVRAM, else
 * generated) and reaches the firmware in CMD_ID_BSS_ACTIVATE_CTRL
 * (nicActivateNetwork(), sent by the AIS FSM before its first scan). The scan
 * is CMD_ID_SCAN_REQ_V2 carrying struct _CMD_SCAN_REQ_V3_T, version 4
 * (scnSendScanReqV3(), the MT6631 path); beacons / probe responses come back
 * as RX packets of type RXM_RXD_PKT_TYPE_SW_FRAME, then EVENT_ID_SCAN_DONE.
 */
#define CMD_ID_SCAN_REQ_V2		0x03
#define CMD_ID_SET_DOMAIN_INFO		0x0f
#define CMD_ID_BSS_ACTIVATE_CTRL	0x11
#define EVENT_ID_SCAN_DONE		0x0d
#define RXM_RXD_PKT_TYPE_SW_BITMAP	0xe00f
#define RXM_RXD_PKT_TYPE_SW_FRAME	0xe001
#define RX_STATUS_PKT_TYPE_RX_DATA	2
#define RX_STATUS_HEADER_OFFSET		BIT(6)
#define WIFI_BSS_ACTIVATE_LEN		12	/* sizeof(CMD_BSS_ACTIVATE_CTRL) */
#define WIFI_DOMAIN_INFO_LEN		56	/* sizeof(CMD_SET_DOMAIN_INFO_T) */
#define WIFI_SCAN_REQ_LEN		502	/* OFFSET_OF(_CMD_SCAN_REQ_V3_T, aucIE) */
#define WIFI_SCAN_DWELL_MS		120	/* passive: above a 102.4 ms beacon interval */
#define WIFI_SCAN_TIMEOUT_MS		15000
#define WIFI_SCAN_MAX_BSS		64

/*
 * The RAM code (gl_kal.c kalFirmwareOpen(): "WIFI_RAM_CODE_" + the chip id,
 * 0x6771 read as 0x6759) is a divided image: an 'MTKE' header, then per
 * section {offset, key index, encrypted, length, destination}
 * (include/wlan_lib.h, MT6631). Sections 0-1 (ILM / DLM) go to the chip
 * through the HIF; the rest are copied into the CONSYS DRAM window at
 * (destination & 0xfffff) (wlan_lib.c wlanImageDividDownload()). Load and
 * start addresses come from the stock DT's hardware-values <0x788 0xa5800
 * 0xa5800>; the start command carries no override (CFG_OVERRIDE_FW_START_ADDRESS 0).
 */
#define WIFI_FW_NAME			"WIFI_RAM_CODE_6759"
#define WIFI_FW_SIGNATURE		0x454b544d	/* 'MTKE' */
#define WIFI_FW_DIRECT_SECTIONS		2
#define WIFI_EMI_SIZE			(480 * 1024)
#define WIFI_READY_TRIES		105	/* CFG_RESPONSE_POLLING_TIMEOUT x 10 ms */
#define WIFI_RX_TIMEOUT_MS		3000

struct mtk_wifi_fw_section {
	__le32 offset;
	u8 kidx;
	u8 enc;
	__le16 reserved;
	__le32 length;
	__le32 dest;
} __packed;

struct mtk_wifi_fw_head {
	__le32 signature;
	__le32 crc;
	__le32 entries;
	__le16 major;
	__le16 minor;
	__le32 chip;
	__le32 reserved;
	struct mtk_wifi_fw_section sec[];
} __packed;

struct mtk_consys {
	struct device *dev;
	void __iomem *base;
	void __iomem *afe;
	void __iomem *hif;
	u8 seq;
	phys_addr_t phys;
	struct regmap *infracfg;
	struct reset_control *rst;
	struct regulator *vcn18;
	struct regulator *vcn28;
	struct regulator *vcn33;
	phys_addr_t emi_base;
	phys_addr_t emi_size;
	u32 chip_id;
	u8 mac[ETH_ALEN];	/* locally administered, made on the first scan */
	u32 salt;		/* per-boot salt for the logged BSS hashes */
	u8 scan_seq;
	struct mutex hif_lock;	/* every HIF access */
	struct mutex adev_lock;	/* wifi_adev, bt_adev */
	struct auxiliary_device *wifi_adev;
	struct auxiliary_device *bt_adev;

	/* L1: the WMT run order in the kernel, over the optional fourth window */
	void __iomem *btif;
	struct clk *btif_clk;
	struct work_struct wmt_work;
	struct stp *stp;		/* the STP link on that window, kept for the BT pump */
	bool powered;		/* rails, power domain and MCU on (mtk_consys_power_on) */
	bool wmt_ran;		/* a run order started since the last teardown */

	/*
	 * System sleep: the chip loses everything in the CONN domain, which genpd
	 * cuts in suspend_noirq, so a PM notifier tears the stack down at
	 * PM_SUSPEND_PREPARE and pm_work brings it up again after PM_POST_SUSPEND.
	 */
	struct notifier_block pm_nb;
	struct work_struct pm_work;
	bool pm_down;		/* torn down by the notifier, PM_POST_SUSPEND not yet seen */
	bool pm_bring_up;	/* the chip was powered before the suspend */
	bool pm_want_wifi;	/* add the Wi-Fi device again */
	bool pm_want_bt;	/* add the Bluetooth device again */
	bool pm_bound_wifi;	/* a driver was bound to it: it must bind again */
	bool pm_bound_bt;
	ktime_t pm_post;	/* PM_POST_SUSPEND seen */
	ktime_t wlan_ready;	/* the last WLAN_READY seen by mtk_wifi_start() */

	/* the Wi-Fi HIF interrupt (stock wifi@180f0000 SPI 290), under hif_lock */
	int wifi_irq;
	bool wifi_irq_on;
	bool wifi_irq_masked;	/* HIF_IRQ_MASK written 1 by the thread, not yet rearmed */
	u32 wifi_irq_stuck;	/* thread runs while masked: the mask did not drop the line */
	void (*wifi_notify)(void *ctx);
	void *wifi_notify_ctx;

	/* TX credit in pages per traffic class, under hif_lock */
	u16 tx_free[WIFI_TC_NUM];
	u32 tx_done_ints;	/* WHISR TX done seen */
	u32 tx_released;	/* pages credited back, all TCs */
	u32 tx_over;		/* pages credited past a TC's budget (clamped) */
	u32 tx_waits;		/* writes that had to wait for credit */
	u32 tx_timeouts;	/* writes refused: no credit in WIFI_TX_CREDIT_WAIT_MS */
	bool rx_kick;		/* a credit poll read (and cleared) an RX done bit */
	u8 cap_5g_disabled;	/* EVENT_NIC_CAPABILITY_T ucHw5GBandDisabled */
	unsigned int cw00_before;	/* CW00 as read; only its mode field is ever restored */
	bool cw00_before_valid;
};

static int mtk_consys_rail(struct mtk_consys *cs, struct regulator *reg,
			   const char *name, int uv)
{
	int ret;

	ret = regulator_set_voltage(reg, uv, uv);
	if (ret) {
		dev_err(cs->dev, "%s to %d uV: %d\n", name, uv, ret);
		return ret;
	}
	ret = regulator_enable(reg);
	if (ret)
		dev_err(cs->dev, "%s on: %d\n", name, ret);
	return ret;
}

static void mtk_consys_rails_off(struct mtk_consys *cs)
{
	struct regmap *map;
	int ret;

	if (cs->cw00_before_valid) {
		map = regulator_get_regmap(cs->vcn18);
		if (IS_ERR(map)) {
			dev_err(cs->dev, "CW00 restore regmap: %ld\n", PTR_ERR(map));
		} else {
			unsigned int mode = cs->cw00_before & MT6358_XO_EXTBUF2_MODE_MASK;

			/* Bits [4:3] only. EN_M is not the driver's to put back: this is why a reload
			 * probes at 0x6b5d and not at the 0x6b7d the preloader left, which is the
			 * difference between FUNC_ON(BT) refusing on run27 and accepting on run27b.
			 * The log used to print the whole word it had read, which left a reader
			 * asking whether the restore re-enabled the buffer.
			 */
			ret = regmap_update_bits(map, MT6358_DCXO_CW00,
						 MT6358_XO_EXTBUF2_MODE_MASK, mode);
			if (ret) {
				dev_err(cs->dev, "CW00 mode restore (probe read 0x%04x): %d\n",
					cs->cw00_before, ret);
			} else {
				dev_info(cs->dev, "CW00 mode restored to %u (probe read 0x%04x)\n",
					 mode >> 3, cs->cw00_before);
				cs->cw00_before_valid = false;
			}
		}
	}
	regulator_disable(cs->vcn33);
	regulator_disable(cs->vcn28);
	regulator_disable(cs->vcn18);
}

/* stock order: VCN18 1.8 V, VCN28 2.8 V, VCN33 (BT) 3.5 V */
static int mtk_consys_rails_on(struct mtk_consys *cs)
{
	int ret;

	ret = mtk_consys_rail(cs, cs->vcn18, "vcn18", 1800000);
	if (ret)
		return ret;
	ret = mtk_consys_rail(cs, cs->vcn28, "vcn28", 2800000);
	if (ret)
		goto off18;
	ret = mtk_consys_rail(cs, cs->vcn33, "vcn33", 3500000);
	if (ret)
		goto off28;
	return 0;

off28:
	regulator_disable(cs->vcn28);
off18:
	regulator_disable(cs->vcn18);
	return ret;
}

static int mtk_consys_emi_remap(struct mtk_consys *cs)
{
	u32 page = (cs->emi_base >> CONSYS_EMI_PAGE_SHIFT) & INFRA_CONN_EMI_PAGE;
	u32 old, val;
	int ret;

	ret = regmap_read(cs->infracfg, INFRA_CONN_EMI_REMAP, &old);
	if (ret)
		return ret;
	ret = regmap_update_bits(cs->infracfg, INFRA_CONN_EMI_REMAP,
				 INFRA_CONN_EMI_PAGE | INFRA_CONN_EMI_EN,
				 page | INFRA_CONN_EMI_EN);
	if (ret)
		return ret;
	ret = regmap_read(cs->infracfg, INFRA_CONN_EMI_REMAP, &val);
	if (ret)
		return ret;
	dev_info(cs->dev, "EMI window %pa (+%pa): infracfg+0x%03x 0x%08x -> 0x%08x (page 0x%x | enable 0x%lx)\n",
		 &cs->emi_base, &cs->emi_size, INFRA_CONN_EMI_REMAP, old, val,
		 page, INFRA_CONN_EMI_EN);
	if ((val & (INFRA_CONN_EMI_PAGE | INFRA_CONN_EMI_EN)) !=
	    (page | INFRA_CONN_EMI_EN)) {
		dev_err(cs->dev, "EMI remap did not read back\n");
		return -EIO;
	}
	return 0;
}

static int mtk_consys_read_chip_id(struct mtk_consys *cs)
{
	int i;

	for (i = 0; i < CONSYS_CHIP_ID_TRIES; i++) {
		cs->chip_id = readl(cs->base + CONSYS_CHIP_ID);
		if (cs->chip_id == CONSYS_CHIP_ID_MT6771) {
			dev_info(cs->dev, "[%pa + 0x%x] = 0x%08x: chip id (try %d of %d)\n",
				 &cs->phys, CONSYS_CHIP_ID, cs->chip_id, i + 1,
				 CONSYS_CHIP_ID_TRIES);
			return 0;
		}
		dev_dbg(cs->dev, "chip id try %d: 0x%08x\n", i + 1, cs->chip_id);
		msleep(CONSYS_CHIP_ID_WAIT_MS);
	}
	dev_err(cs->dev, "[%pa + 0x%x] = 0x%08x after %d tries, expected 0x%04x\n",
		&cs->phys, CONSYS_CHIP_ID, cs->chip_id, CONSYS_CHIP_ID_TRIES,
		CONSYS_CHIP_ID_MT6771);
	return -ENODEV;
}

/* Set the CONN buffer's mode AND its enable, stock's pair. Every other CW00
 * bit stays as read, and rails_off() puts back only the mode.
 */
static int mtk_consys_conn_clock(struct mtk_consys *cs)
{
	struct regmap *map;
	unsigned int before, after;
	int ret;

	map = regulator_get_regmap(cs->vcn18);
	if (IS_ERR(map)) {
		dev_err(cs->dev, "vcn18 regmap: %ld\n", PTR_ERR(map));
		return PTR_ERR(map);
	}
	ret = regmap_read(map, MT6358_DCXO_CW00, &before);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, MT6358_DCXO_CW00,
				 MT6358_XO_EXTBUF2_MASK,
				 MT6358_XO_EXTBUF2_VAL);
	if (ret)
		return ret;
	cs->cw00_before = before;
	cs->cw00_before_valid = true;
	ret = regmap_read(map, MT6358_DCXO_CW00, &after);
	if (ret)
		return ret;
	dev_info(cs->dev, "CW00 0x%04x -> 0x%04x\n", before, after);
	if ((after & MT6358_XO_EXTBUF2_MASK) != MT6358_XO_EXTBUF2_VAL) {
		dev_err(cs->dev, "CW00 CONN buffer did not read back (mode + EN_M)\n");
		return -EIO;
	}
	return 0;
}

static int mtk_consys_power_on(struct mtk_consys *cs)
{
	u32 pc[3];
	int ret;

	ret = mtk_consys_emi_remap(cs);
	if (ret)
		return ret;

	ret = mtk_consys_rails_on(cs);
	if (ret)
		return ret;
	udelay(150);

	/* the MCU is held in reset through power-up and the chip id read */
	ret = reset_control_assert(cs->rst);
	if (ret)
		goto rails_off;

	ret = pm_runtime_resume_and_get(cs->dev);
	if (ret) {
		dev_err(cs->dev, "CONN power domain: %d\n", ret);
		goto rails_off;
	}
	udelay(10);

	ret = mtk_consys_read_chip_id(cs);
	if (ret)
		goto pd_off;

	/* the GPL source's order after the chip id, then the MCU release */
	writel(CONSYS_ROM_DESEL_VAL, cs->base + CONSYS_ROM_DESEL);
	writel(readl(cs->base + CONSYS_MCU_CFG_ACR) | CONSYS_MCU_CFG_ACR_MBIST,
	       cs->base + CONSYS_MCU_CFG_ACR);
	writel(CONSYS_AFE_WBG_PLL_03_VAL, cs->afe + CONSYS_AFE_WBG_PLL_03);
	writel(CONSYS_AFE_WBG_GPS_02_VAL, cs->afe + CONSYS_AFE_WBG_GPS_02);
	dev_info(cs->dev, "rom desel 0x%08x, acr 0x%08x, afe pll_03 0x%08x gps_02 0x%08x\n",
		 readl(cs->base + CONSYS_ROM_DESEL),
		 readl(cs->base + CONSYS_MCU_CFG_ACR),
		 readl(cs->afe + CONSYS_AFE_WBG_PLL_03),
		 readl(cs->afe + CONSYS_AFE_WBG_GPS_02));

	ret = mtk_consys_conn_clock(cs);
	if (ret)
		goto rst;

	ret = reset_control_deassert(cs->rst);
	if (ret)
		goto rst;
	pc[0] = readl(cs->base + CONSYS_CPUPCR);
	udelay(100);
	pc[1] = readl(cs->base + CONSYS_CPUPCR);
	msleep(20);
	pc[2] = readl(cs->base + CONSYS_CPUPCR);
	dev_info(cs->dev, "MCU released from reset, pc 0x%08x 0x%08x 0x%08x\n",
		 pc[0], pc[1], pc[2]);
	cs->powered = true;
	return 0;

rst:
	reset_control_assert(cs->rst);

pd_off:
	pm_runtime_put_sync(cs->dev);
rails_off:
	mtk_consys_rails_off(cs);
	return ret;
}

/* the reverse of mtk_consys_power_on(): MCU into reset, power domain, rails */
static void mtk_consys_power_off(struct mtk_consys *cs)
{
	if (!cs->powered)
		return;
	reset_control_assert(cs->rst);
	pm_runtime_put_sync(cs->dev);
	mtk_consys_rails_off(cs);
	cs->powered = false;
}

/* ---- the Wi-Fi host interface, PIO only (kalDevRegRead/Write, kalDevPortRead/Write) ---- */

static u8 hif_f0_readb(struct mtk_consys *cs, u32 addr)
{
	writel(HIF_FUNC(0) | HIF_ADDR(addr), cs->hif + HIF_CMD_SETUP);
	return readl(cs->hif + HIF_CMD52_DATA) & 0xff;
}

static void hif_f0_writeb(struct mtk_consys *cs, u32 addr, u8 val)
{
	writel(HIF_RW_WRITE | HIF_FUNC(0) | HIF_ADDR(addr) | val,
	       cs->hif + HIF_CMD_SETUP);
	writel(val, cs->hif + HIF_CMD52_DATA);
}

static u32 hif_cr_read(struct mtk_consys *cs, u32 addr)
{
	writel(HIF_FUNC(HIF_FUNC_WIFI) | HIF_ADDR(addr) | HIF_COUNT(4),
	       cs->hif + HIF_CMD_SETUP);
	return readl(cs->hif + HIF_CMD53_DATA);
}

static void hif_cr_write(struct mtk_consys *cs, u32 addr, u32 val)
{
	writel(HIF_RW_WRITE | HIF_FUNC(HIF_FUNC_WIFI) | HIF_ADDR(addr) |
	       HIF_COUNT(4), cs->hif + HIF_CMD_SETUP);
	writel(val, cs->hif + HIF_CMD53_DATA);
}

/* byte mode under one block, else whole blocks (the tail is the zero terminator) */
static u32 hif_port_setup(struct mtk_consys *cs, u32 port, u32 len, bool wr)
{
	u32 count = ALIGN(len, 4), word;

	if (count >= HIF_BLKSZ) {
		u32 blocks = DIV_ROUND_UP(count, HIF_BLKSZ);

		word = HIF_BLOCK_MODE | HIF_COUNT(blocks);
		count = blocks * HIF_BLKSZ;
	} else {
		word = HIF_COUNT(count);
	}
	word |= HIF_FUNC(HIF_FUNC_WIFI) | HIF_ADDR(port);
	if (wr)
		word |= HIF_RW_WRITE;
	writel(word, cs->hif + HIF_CMD_SETUP);
	wmb();
	return count;
}

/* buf holds at least ALIGN(len, HIF_BLKSZ) bytes, zero past len */
static void hif_port_write(struct mtk_consys *cs, u32 port, const void *buf,
			   u32 len)
{
	u32 count = hif_port_setup(cs, port, len, true), i;
	const u32 *p = buf;

	for (i = 0; i < count / 4; i++)
		writel(p[i], cs->hif + HIF_CMD53_DATA);
}

static void hif_port_read(struct mtk_consys *cs, u32 port, void *buf, u32 len)
{
	u32 count = hif_port_setup(cs, port, len, false), i;
	u32 *p = buf;

	for (i = 0; i < count / 4; i++)
		p[i] = readl(cs->hif + HIF_CMD53_DATA);
}

/* the HIF TX queue each TC is credited from (nic_tx.c arTcResourceControl) */
static const u8 mtk_wifi_tc_hifq[WIFI_TC_NUM] = { 0, 1, 2, 3, 15, 4 };
static const u8 mtk_wifi_tc_bufs[WIFI_TC_NUM] = { 1, 36, 1, 1, 2, 1 };

static void mtk_wifi_tx_reset(struct mtk_consys *cs)
{
	int i;

	for (i = 0; i < WIFI_TC_NUM; i++)
		cs->tx_free[i] = mtk_wifi_tc_bufs[i] * WIFI_TX_PAGES_PER_FRAME;
}

/* read the eight WTQCR release counters; the read clears them (gen3
 * HAL_READ_TX_RELEASED_COUNT, include/nic/hal.h:519-531) */
static void mtk_wifi_tx_releases(struct mtk_consys *cs, u16 *rls)
{
	u32 v, i;

	for (i = 0; i < 8; i++) {
		v = hif_cr_read(cs, MCR_WTQCR0 + 4 * i);
		rls[2 * i] = v & 0xffff;
		rls[2 * i + 1] = v >> 16;
	}
}

/* add one release sample to the per-TC mirror, capped at each TC's maximum */
static void mtk_wifi_tx_apply(struct mtk_consys *cs, const u16 *rls)
{
	u32 v, max, i;

	for (i = 0; i < WIFI_TC_NUM; i++) {
		v = cs->tx_free[i] + rls[mtk_wifi_tc_hifq[i]];
		max = mtk_wifi_tc_bufs[i] * WIFI_TX_PAGES_PER_FRAME;
		cs->tx_released += rls[mtk_wifi_tc_hifq[i]];
		if (v > max) {
			cs->tx_over += v - max;
			v = max;
		}
		cs->tx_free[i] = v;
	}
}

/* nicProcessTxInterrupt(): on TX done, the released pages back to each TC */
static void mtk_wifi_tx_credit(struct mtk_consys *cs, u32 whisr)
{
	u16 rls[16];

	if (whisr & (WHISR_RX0_DONE_INT | WHISR_RX1_DONE_INT))
		cs->rx_kick = true;
	if (!(whisr & WHISR_TX_DONE_INT))
		return;
	cs->tx_done_ints++;
	mtk_wifi_tx_releases(cs, rls);
	mtk_wifi_tx_apply(cs, rls);
	dev_dbg(cs->dev, "wifi: TX done, released %*ph, TC4 free %u\n",
		(int)sizeof(rls), rls, cs->tx_free[WIFI_TC4]);
}

/*
 * nicTxAcquireResource(): take the pages for one write of @len bytes (the whole
 * packet: header or descriptor included) from @tc, polling WHISR for TX done
 * while short. Under hif_lock.
 */
static int mtk_wifi_tx_reserve(struct mtk_consys *cs, u32 tc, u32 len)
{
	unsigned long end = jiffies + msecs_to_jiffies(WIFI_TX_CREDIT_WAIT_MS);
	u32 pages = DIV_ROUND_UP(len, WIFI_TX_PAGE);
	bool waited = false, recovered = false;
	u32 whisr;

	if (tc >= WIFI_TC_NUM)
		return -EINVAL;
	for (;;) {
		if (cs->tx_free[tc] >= pages) {
			cs->tx_free[tc] -= pages;
			if (waited)
				cs->tx_waits++;
			return 0;
		}
		if (!time_before(jiffies, end)) {
			/*
			 * tx_free is a software mirror of the chip's per-TC pages,
			 * fed only by the WTQCR releases that WHISR's TX-done bit
			 * announces. It drifts low when a release is lost: a frame the
			 * chip drops after a deauth is never reported, and a read-clear
			 * WHISR read elsewhere can swallow a TX-done. The code here used
			 * to set the mirror to the TC maximum and let the caller write,
			 * on the assumption that a full wait means a drained queue. That
			 * is a bus stall when the pages are still queued: the CMD53 write
			 * into a queue the chip is not emptying is the access that never
			 * returns. So take one final honest sample, credit what the chip
			 * says it released, and when it says nothing, fail instead of
			 * writing.
			 */
			if (recovered)
				goto fail;
			recovered = true;
			/*
			 * The sample has to be taken the only way this chip's releases
			 * are ever read: WHISR first, and WTQCR only behind its TX-done
			 * bit. WTQCR0..7 are read-clear, so a bare read here spends a
			 * release the pending TX-done still owns -- mtk_wifi_tx_credit()
			 * would then read zeros and credit nothing, and the mirror would
			 * stay short for every frame of the transfer still to come. gen3
			 * never infers credit and has no other shape: both of its wait
			 * loops read the status and only then, when
			 * HAL_IS_TX_DONE_INTR() holds, read the eight counters
			 * (nic/nic_cmd_event.c:780-781, :844-845; include/nic/hal.h:520,
			 * :577).
			 *
			 * The value read is still handed to mtk_wifi_tx_credit() every
			 * time, not only when the bit is set. WHISR is read-clear as
			 * well, so a read that skips the call swallows whatever
			 * WHISR_RX0_DONE_INT/WHISR_RX1_DONE_INT it carried, and with
			 * them the wake they owe: rx_kick is what
			 * mtk_wifi_rx_kick() turns into a queued rx_work once the
			 * caller drops hif_lock (:696-708, called from the TX path at
			 * :1640). The call
			 * returns on its own without TX-done, so this is the same call
			 * the loop's poll makes below. With the bit clear there is
			 * nothing to be told about, so say so and let the loop fail
			 * rather than write.
			 */
			whisr = hif_cr_read(cs, MCR_WHISR);
			mtk_wifi_tx_credit(cs, whisr);
			if (!(whisr & WHISR_TX_DONE_INT))
				dev_err_ratelimited(cs->dev, "wifi: TC%u: %u pages short after %d ms and WHISR 0x%08x carries no TX-done: not resyncing, the HIF needs a reset\n",
						    tc, pages - cs->tx_free[tc],
						    WIFI_TX_CREDIT_WAIT_MS, whisr);
			continue;
		}
		waited = true;
		mtk_wifi_tx_credit(cs, hif_cr_read(cs, MCR_WHISR));
		if (cs->tx_free[tc] < pages) {
			/*
			 * hif_lock serialises one CMD53 setup/data pair, not a wait. The
			 * IRQ thread takes the same mutex to mask the HIF and the RX work
			 * takes it to rearm, so sleeping here held off masking, the drain
			 * and the rearm for the whole WIFI_TX_CREDIT_WAIT_MS -- a short
			 * TC stalls the receive path for as long as it starves. Release
			 * the lock across the sleep: every access above and below is a
			 * complete pair of its own, credit is only deducted under the
			 * lock at the top of the loop, and the writer still holds the lock
			 * for its whole port write. Letting the thread in during the wait
			 * is also the wake this loop lacked: its rearm reads WHISR and
			 * credits the release the waiter is polling for.
			 */
			mutex_unlock(&cs->hif_lock);
			usleep_range(100, 200);
			mutex_lock(&cs->hif_lock);
		}
	}
fail:
	cs->tx_timeouts++;
	dev_err_ratelimited(cs->dev, "wifi: TC%u: %u pages free, %u needed, none released in %d ms\n",
		    tc, cs->tx_free[tc], pages, WIFI_TX_CREDIT_WAIT_MS);
	return -EBUSY;
}

/* after hif_lock is dropped: a credit poll that cleared an RX bit owes a wake */
static void mtk_wifi_rx_kick(struct mtk_consys *cs)
{
	void (*notify)(void *ctx) = NULL;
	void *ctx = NULL;

	mutex_lock(&cs->hif_lock);
	if (cs->rx_kick && cs->wifi_irq_on) {
		notify = cs->wifi_notify;
		ctx = cs->wifi_notify_ctx;
	}
	cs->rx_kick = false;
	mutex_unlock(&cs->hif_lock);
	if (notify)
		notify(ctx);
}

static void mtk_wifi_dump(struct mtk_consys *cs, const char *when)
{
	u32 whisr;

	/*
	 * WHISR is read-clear. Every caller of this runs while the credit mirror is
	 * live -- the end of init, a command event that timed out, a scan that did
	 * not finish -- so a bare read here swallows the TX-done it prints and the
	 * pages its WTQCR counters report are never credited: the TC drifts toward
	 * starvation and its next reserve waits the full timeout. Credit what this
	 * read clears, before any other HIF access, as wifi_regs_show already does
	 * ("WHISR is read-clear: a bare diagnostic read would swallow a pending
	 * TX-done and leak its pages"). Read it first and into a variable: the
	 * evaluation order of the other reads in the argument list is unspecified.
	 */
	whisr = hif_cr_read(cs, MCR_WHISR);
	mtk_wifi_tx_credit(cs, whisr);
	dev_info(cs->dev, "wifi %s: WCIR 0x%08x WHLPCR 0x%08x WHCR 0x%08x WHISR 0x%08x WASR 0x%08x WASR2 0x%08x WRPLR 0x%08x D2HRM0R 0x%08x D2HRM1R 0x%08x PC 0x%08x\n",
		 when, hif_cr_read(cs, MCR_WCIR), hif_cr_read(cs, MCR_WHLPCR),
		 hif_cr_read(cs, MCR_WHCR), whisr,
		 hif_cr_read(cs, MCR_WASR), hif_cr_read(cs, MCR_WASR2),
		 hif_cr_read(cs, MCR_WRPLR), hif_cr_read(cs, MCR_D2HRM0R),
		 hif_cr_read(cs, MCR_D2HRM1R), readl(cs->base + CONSYS_CPUPCR));
}

/* nicRxWaitResponse() + wlanImageSectionDownloadStatus() */
static int mtk_wifi_wait_event(struct mtk_consys *cs, u8 seq, const char *what)
{
	unsigned long end = jiffies + msecs_to_jiffies(WIFI_RX_TIMEOUT_MS);
	u32 buf[(HIF_BLKSZ * 2) / 4] = { };
	u32 len;
	u8 *b = (u8 *)buf;

	do {
		len = hif_cr_read(cs, MCR_WRPLR) & 0xffff;
		if (len)
			break;
		usleep_range(50, 100);
	} while (time_before(jiffies, end));
	if (!len) {
		dev_err(cs->dev, "wifi %s: no event in %d ms\n", what,
			WIFI_RX_TIMEOUT_MS);
		mtk_wifi_dump(cs, what);
		return -ETIMEDOUT;
	}
	if (len + 4 > sizeof(buf) - HIF_BLKSZ) {
		dev_err(cs->dev, "wifi %s: event of %u bytes, too long\n", what, len);
		return -EIO;
	}
	hif_port_read(cs, MCR_WRDR0, buf, len + 4);
	dev_info(cs->dev, "wifi %s: event (%u B) %*ph\n", what, len,
		 min_t(u32, len, 32), b);
	/* INIT_WIFI_EVENT_T: u16 len, u16 type, eid, seq, 2 rsvd, then the status */
	if (len < 9 || b[4] != INIT_EVENT_ID_CMD_RESULT || b[5] != seq) {
		dev_err(cs->dev, "wifi %s: expected eid %d seq %u\n", what,
			INIT_EVENT_ID_CMD_RESULT, seq);
		return -EIO;
	}
	if (b[8]) {
		dev_err(cs->dev, "wifi %s: status %u\n", what, b[8]);
		return -EIO;
	}
	return 0;
}

/*
 * INIT_HIF_TX_HEADER_T + INIT_WIFI_CMD_T + payload, out of WTDR1. A normal
 * command (WIFI_CMD_T, include/nic_cmd_event.h) has the same 8-byte header with
 * byte 6 the set/query flag; in the init command it is reserved (0).
 */
static void mtk_wifi_send(struct mtk_consys *cs, u16 pq, u8 cid, u8 setq,
			  u8 seq, const void *payload, u32 plen, u8 *pkt)
{
	u32 len = 8 + plen;

	memset(pkt, 0, ALIGN(len + 4, HIF_BLKSZ));
	put_unaligned_le16(len, pkt);
	put_unaligned_le16(pq, pkt + 2);
	pkt[4] = cid;
	pkt[5] = INIT_CMD_PACKET_TYPE_ID;
	pkt[6] = setq;
	pkt[7] = seq;
	memcpy(pkt + 8, payload, plen);
	hif_port_write(cs, MCR_WTDR1, pkt, len);
}

/* wlanImageDividDownloadByEntry(): config command, its event, then the data */
static int mtk_wifi_section(struct mtk_consys *cs, const struct firmware *fw,
			    const struct mtk_wifi_fw_section *s, int idx, u8 *pkt)
{
	u32 off = le32_to_cpu(s->offset), len = le32_to_cpu(s->length);
	u32 dest = le32_to_cpu(s->dest), mode = DL_CFG_ACK_OPTION, i;
	__le32 cfg[3];
	char what[32];
	u8 seq = ++cs->seq;
	int ret;

	if (off > fw->size || len > fw->size - off)
		return -EINVAL;
	if (s->enc)
		mode |= DL_CFG_ENCRYPTION_MODE |
			((s->kidx & 0x3) << DL_CFG_ENCRYPT_IDX_SHIFT);
	if (idx == 0)
		mode |= DL_CFG_RESET_OPTION;
	cfg[0] = cpu_to_le32(dest);
	cfg[1] = cpu_to_le32(len);
	cfg[2] = cpu_to_le32(mode);
	snprintf(what, sizeof(what), "section %d config", idx);
	dev_info(cs->dev, "wifi section %d: dest 0x%08x len 0x%x mode 0x%08x seq %u\n",
		 idx, dest, len, mode, seq);
	mtk_wifi_send(cs, INIT_CMD_PQ_ID, INIT_CMD_ID_DOWNLOAD_CONFIG, 0, seq,
		      cfg, sizeof(cfg), pkt);
	ret = mtk_wifi_wait_event(cs, seq, what);
	if (ret)
		return ret;

	for (i = 0; i < len; i += CMD_PKT_SIZE_FOR_IMAGE) {
		u32 n = min_t(u32, CMD_PKT_SIZE_FOR_IMAGE, len - i);

		mtk_wifi_send(cs, INIT_CMD_PDA_PQ_ID, 0, 0, 0, fw->data + off + i,
			      n, pkt);
	}
	dev_info(cs->dev, "wifi section %d: %u packets sent, WASR 0x%08x WRPLR 0x%08x\n",
		 idx, DIV_ROUND_UP(len, CMD_PKT_SIZE_FOR_IMAGE),
		 hif_cr_read(cs, MCR_WASR), hif_cr_read(cs, MCR_WRPLR));
	return 0;
}

/* the EMI half of wlanImageDividDownload() */
static int mtk_wifi_emi_sections(struct mtk_consys *cs, const struct firmware *fw,
				 const struct mtk_wifi_fw_head *h, u32 n)
{
	void *emi;
	u32 i;

	if (cs->emi_size < WIFI_EMI_SIZE)
		return -EINVAL;
	emi = memremap(cs->emi_base, WIFI_EMI_SIZE, MEMREMAP_WC);
	if (!emi)
		return -ENOMEM;
	for (i = WIFI_FW_DIRECT_SECTIONS; i < n; i++) {
		const struct mtk_wifi_fw_section *s = &h->sec[i];
		u32 off = le32_to_cpu(s->offset), len = le32_to_cpu(s->length);
		u32 dest = le32_to_cpu(s->dest) & 0xfffff;

		if (off > fw->size || len > fw->size - off ||
		    dest + len > WIFI_EMI_SIZE) {
			memunmap(emi);
			return -EINVAL;
		}
		memcpy(emi + dest, fw->data + off, len);
		dev_info(cs->dev, "wifi section %u: 0x%x bytes into the DRAM window at +0x%05x (dest 0x%08x)\n",
			 i, len, dest, le32_to_cpu(s->dest));
	}
	wmb();
	memunmap(emi);
	return 0;
}

/*
 * Milestone M3a: what FUNC_ON(Wi-Fi) does on an SOC chip after the WMT power-on
 * (core/wmt_func.c wmt_func_wifi_on(): no WMT opcode, only the WLAN probe), as
 * the gen3 driver's probe performs it (HifAhbProbe() -> wlanProbe() ->
 * glSetHifInfo() sdio_open() + wlanAdapterStart()), polled, PIO, no IRQ.
 */
static int mtk_wifi_start(struct mtk_consys *cs)
{
	const struct mtk_wifi_fw_head *h;
	const struct firmware *fw;
	u32 v, i, n, sz;
	u8 *pkt;
	int ret;

	if (!cs->hif)
		return -ENODEV;

	writel(1, cs->hif + HIF_IRQ_MASK);
	dev_info(cs->dev, "wifi: CCCR IOEx 0x%02x IORx 0x%02x, PC 0x%08x\n",
		 hif_f0_readb(cs, SDIO_CCCR_IOEX), hif_f0_readb(cs, SDIO_CCCR_IORX),
		 readl(cs->base + CONSYS_CPUPCR));

	/* sdio_open(): enable function 1, block size 512 */
	hif_f0_writeb(cs, SDIO_CCCR_IOEX,
		      hif_f0_readb(cs, SDIO_CCCR_IOEX) | BIT(HIF_FUNC_WIFI));
	for (i = 0; i < 100; i++) {
		v = hif_f0_readb(cs, SDIO_CCCR_IORX);
		if (v & BIT(HIF_FUNC_WIFI))
			break;
		usleep_range(1000, 1100);
	}
	dev_info(cs->dev, "wifi: function 1 enable: IOEx 0x%02x IORx 0x%02x after %u ms\n",
		 hif_f0_readb(cs, SDIO_CCCR_IOEX), v, i);
	if (!(v & BIT(HIF_FUNC_WIFI)))
		return -ETIMEDOUT;
	/*
	 * sdio_open() claims the function's IRQ (ahb_sdio_claim_irq(),
	 * sdio_bus_driver.c): CCCR IENx master + function 1. Without it the HIF
	 * line never asserts, whatever WHIER and WHLPCR INT_EN say. The line
	 * stays held off by HIF_IRQ_MASK and INT_EN until the Wi-Fi driver arms it.
	 */
	hif_f0_writeb(cs, SDIO_CCCR_IENX, hif_f0_readb(cs, SDIO_CCCR_IENX) |
		      BIT(0) | BIT(HIF_FUNC_WIFI));
	hif_f0_writeb(cs, SDIO_FBR_BLKSIZE(HIF_FUNC_WIFI), HIF_BLKSZ & 0xff);
	hif_f0_writeb(cs, SDIO_FBR_BLKSIZE(HIF_FUNC_WIFI) + 1, HIF_BLKSZ >> 8);
	dev_info(cs->dev, "wifi: CCCR IENx 0x%02x\n", hif_f0_readb(cs, SDIO_CCCR_IENX));
	mtk_wifi_dump(cs, "function 1 up");

	/* nicVerifyChipID(): the DT's hardware-values[0] */
	v = hif_cr_read(cs, MCR_WCIR);
	if ((v & WCIR_CHIP_ID) != CONSYS_CHIP_ID_MT6771) {
		dev_err(cs->dev, "wifi: WCIR 0x%08x, expected chip id 0x%04x\n",
			v, CONSYS_CHIP_ID_MT6771);
		return -ENODEV;
	}

	/* nicpmSetDriverOwn() */
	for (i = 0; i < 512; i++) {
		v = hif_cr_read(cs, MCR_WHLPCR);
		if (v & WHLPCR_IS_DRIVER_OWN)
			break;
		if (!(i & 255))
			hif_cr_write(cs, MCR_WHLPCR, WHLPCR_FW_OWN_REQ_CLR);
		usleep_range(900, 1000);
	}
	dev_info(cs->dev, "wifi: driver own: WHLPCR 0x%08x after %u polls\n", v, i);
	if (!(v & WHLPCR_IS_DRIVER_OWN))
		return -ETIMEDOUT;

	/* nicSDIOInit(), nicDisableInterrupt() */
	v = hif_cr_read(cs, MCR_WHCR);
	hif_cr_write(cs, MCR_WHCR, v & ~(WHCR_MAX_HIF_RX_LEN_NUM |
					 WHCR_RX_ENHANCE_MODE_EN));
	hif_cr_write(cs, MCR_WHLPCR, WHLPCR_INT_EN_CLR);
	mtk_wifi_dump(cs, "driver own");

	ret = mtk_consys_request_firmware(&fw, WIFI_FW_NAME, cs->dev, false);
	if (ret) {
		dev_err(cs->dev, "wifi: %s: %d\n", WIFI_FW_NAME, ret);
		return ret;
	}
	h = (const void *)fw->data;
	n = fw->size >= sizeof(*h) ? le32_to_cpu(h->entries) : 0;
	if (fw->size < sizeof(*h) || le32_to_cpu(h->signature) != WIFI_FW_SIGNATURE ||
	    n < WIFI_FW_DIRECT_SECTIONS || n > 8 ||
	    fw->size < struct_size(h, sec, n)) {
		dev_err(cs->dev, "wifi: %s (%zu B) is not a divided 'MTKE' image\n",
			WIFI_FW_NAME, fw->size);
		ret = -EINVAL;
		goto out_fw;
	}
	dev_info(cs->dev, "wifi: %s %zu B, %u sections, crc 0x%08x\n",
		 WIFI_FW_NAME, fw->size, n, le32_to_cpu(h->crc));

	sz = ALIGN(8 + CMD_PKT_SIZE_FOR_IMAGE + 4, HIF_BLKSZ);
	pkt = kmalloc(sz, GFP_KERNEL);
	if (!pkt) {
		ret = -ENOMEM;
		goto out_fw;
	}
	for (i = 0; i < WIFI_FW_DIRECT_SECTIONS; i++) {
		ret = mtk_wifi_section(cs, fw, &h->sec[i], i, pkt);
		if (ret)
			goto out_pkt;
	}
	ret = mtk_wifi_emi_sections(cs, fw, h, n);
	if (ret)
		goto out_pkt;

	/* wlanConfigWifiFunc(FALSE, 0): INIT_CMD_WIFI_START, no event awaited */
	{
		__le32 start[2] = { 0, 0 };
		u8 seq = ++cs->seq;

		mtk_wifi_send(cs, INIT_CMD_PQ_ID, INIT_CMD_ID_WIFI_START, 0, seq,
			      start, sizeof(start), pkt);
		dev_info(cs->dev, "wifi: WIFI_START sent (seq %u)\n", seq);
	}

	for (i = 0; i < WIFI_READY_TRIES; i++) {
		v = hif_cr_read(cs, MCR_WCIR);
		if (v & WCIR_WLAN_READY)
			break;
		msleep(10);
	}
	mtk_wifi_dump(cs, "after start");
	if (v & WCIR_WLAN_READY) {
		u32 q[8];

		for (n = 0; n < 8; n++)
			q[n] = hif_cr_read(cs, MCR_WTQCR0 + 4 * n);
		dev_info(cs->dev, "wifi: READY: WCIR 0x%08x after %u ms; WTQCR %*ph\n",
			 v, i * 10, (int)sizeof(q), q);
		cs->wlan_ready = ktime_get();
		ret = 0;
	} else {
		dev_err(cs->dev, "wifi: no ready bit after %u ms, WCIR 0x%08x\n",
			WIFI_READY_TRIES * 10, v);
		ret = -ETIMEDOUT;
	}

out_pkt:
	kfree(pkt);
out_fw:
	release_firmware(fw);
	return ret;
}

/* one packet from whichever RX port holds one (nicRxWaitResponse()); 0 if none in ms */
static int mtk_wifi_rx(struct mtk_consys *cs, u8 *buf, u32 ms, u32 *port)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);
	u32 v, len, want, off;
	u32 drop[HIF_BLKSZ / 4];

	for (;;) {
		v = hif_cr_read(cs, MCR_WRPLR);
		if (v)
			break;
		if (!time_before(jiffies, end))
			return 0;
		usleep_range(50, 100);
	}
	*port = (v & 0xffff) ? 0 : 1;
	len = *port ? v >> 16 : v & 0xffff;
	want = ALIGN(ALIGN(len + 4, 4), HIF_BLKSZ);
	if (want > WIFI_RX_BUF) {
		/*
		 * The firmware reported a packet that does not fit the RX buffer;
		 * an HT A-MSDU is what crosses 4096. Returning without reading the
		 * port leaves the FIFO full underneath the caller's next HIF access
		 * and the RX work never rearms. gen3 reads the length and then always
		 * consumes the port that reported it, even when the buffer is too
		 * small: nicRxWaitResponse() takes the over-length arm and issues one
		 * HAL_PORT_RD of ALIGN_4(u4PktLen) + 4 into the RX coalescing buffer
		 * and does not fail -- its own return is commented out
		 * (nic/nic_rx.c:3871-3883). It gets away with one
		 * transfer because that buffer is as large as the port can report;
		 * ours is WIFI_RX_BUF, so the same transfer arrives as whole blocks.
		 * Block size is not a detail here: hif_port_setup() only uses block
		 * mode at or above HIF_BLKSZ and falls back to byte mode below it
		 * (:497-516), and a sub-block setup on a port the chip filled in
		 * block mode leaves the transaction sitting mid-packet -- the next
		 * HIF access, the WRPLR read below or the rearm's WHISR read, is the
		 * one that never returns. So drain one full block per setup: @drop is
		 * exactly HIF_BLKSZ and @want was aligned up to HIF_BLKSZ above, so
		 * every chunk takes the block-mode arm and the buffer is filled to
		 * the byte. Bounded by the length the chip itself reported (a 16-bit
		 * field, so at most 64 KiB), and report no packet so the caller
		 * rearms the interrupt.
		 */
		dev_err_ratelimited(cs->dev, "wifi: RX%u packet of %u bytes, too long (WRPLR 0x%08x), discarding\n",
				    *port, len, v);
		for (off = 0; off < want; off += sizeof(drop))
			hif_port_read(cs, *port ? MCR_WRDR1 : MCR_WRDR0, drop,
				      sizeof(drop));
		*port = 0;
		if (hif_cr_read(cs, MCR_WRPLR) == v) {
			/*
			 * The port still reports what it reported before the drain, so
			 * the drain did not take it and reading it again is the access
			 * that sticks. Stop instead of looping: gen3 bounds this very
			 * retry at five loops and then returns failure, with no
			 * recovery of its own (nic/nic_rx.c:3868). Failing here reaches
			 * rx_work's len < 0 arm (main.c:2877-2887), which rearms once
			 * and returns without requeueing, so the tight 64-pass retry is
			 * gone. The rearm cannot unmask while WRPLR is set
			 * (:1784-1787), so the receive path stays stopped until the
			 * driver is reloaded -- a dead link with a console and a
			 * watchdog that does not fire, which is the trade this driver
			 * makes until the HIF has a reset entry point.
			 */
			dev_err_ratelimited(cs->dev, "wifi: RX%u still reports 0x%08x after %u bytes read out: the HIF needs a reset, RX is stopped until the Wi-Fi driver is reloaded\n",
					    *port, v, off);
			return -EIO;
		}
		return 0;
	}
	hif_port_read(cs, *port ? MCR_WRDR1 : MCR_WRDR0, buf, len + 4);
	return len;
}

/*
 * The NIC capability event carries the firmware's embedded MAC address
 * (EVENT_NIC_CAPABILITY_T aucMacAddr, event bytes 16..21). It is never logged: a
 * unit's address stays out of dmesg. Every hex dump of that event goes through
 * mtk_wifi_cap_masked(), which copies a window of it with those six bytes zeroed,
 * and the address itself is reported only as a class (mtk_wifi_cap_mac_class()).
 */
#define WIFI_CAP_MAC_OFF	16

static bool mtk_wifi_is_cap_event(const u8 *b, u32 len)
{
	return len >= 8 && get_unaligned_le16(b + 2) == RXM_RXD_PKT_TYPE_SW_EVENT &&
	       b[4] == EVENT_ID_NIC_CAPABILITY;
}

/* Copies b[off, off + n) into dst (n <= 32), the MAC bytes zeroed. */
static void mtk_wifi_cap_masked(u8 *dst, const u8 *b, u32 off, u32 n)
{
	u32 i;

	memcpy(dst, b + off, n);
	for (i = 0; i < ETH_ALEN; i++)
		if (WIFI_CAP_MAC_OFF + i >= off && WIFI_CAP_MAC_OFF + i < off + n)
			dst[WIFI_CAP_MAC_OFF + i - off] = 0;
}

/* WIFI_EVENT_T: u16 length, u16 type (0xE000), eid, seq, 2 reserved, then the body */
static void mtk_wifi_log_event(struct mtk_consys *cs, const char *what, u32 port,
			       const u8 *b, u32 len)
{
	u32 n = min_t(u32, len, 32);
	u8 m[32];

	if (mtk_wifi_is_cap_event(b, len)) {
		mtk_wifi_cap_masked(m, b, 0, n);
		b = m;	/* only the first 32 bytes are read below for this event */
	}
	dev_info(cs->dev, "wifi %s: RX%u %u B type 0x%04x eid 0x%02x seq %u: %*ph\n",
		 what, port, len, get_unaligned_le16(b + 2), b[4], b[5], (int)n, b);
	/* EVENT_DEBUG_MSG_T: u16 id, u8 type, u8 flags, u32 value, u16 size, 2, text */
	if (b[4] == EVENT_ID_DEBUG_MSG && b != m && len >= 20)
		dev_info(cs->dev, "wifi %s: debug msg id %u type %u value 0x%08x: %.*s\n",
			 what, get_unaligned_le16(b + 8), b[10],
			 get_unaligned_le32(b + 12),
			 (int)min_t(u32, get_unaligned_le16(b + 16), len - 20), b + 20);
}

/*
 * The class of the firmware's embedded address, in three words and never its
 * bytes. The gen3 driver takes it when the NVRAM record has none
 * (wlanUpdateNetworkAddress(): NVRAM, then this, then 00:08:22 + jiffies). "the
 * chip default" is an address no unit owns: all 0xff (an unprogrammed eFuse
 * reads as erased) or any group address. Everything else unicast and non-zero is
 * "a real one", which may be per unit.
 */
static const char *mtk_wifi_cap_mac_class(const u8 *mac)
{
	if (is_zero_ether_addr(mac))
		return "all-zero";
	if (is_multicast_ether_addr(mac))
		return "the chip default";
	return "a real one";
}

/*
 * Harness arm: classify fixed patterns (not a unit's) through the same function
 * at the capability step and print PASS/FAIL, so a harness can check the class
 * words without a unit that has a real embedded address. Cmdline:
 * mtk_consys.cap_mac_selftest=1
 */
static bool cap_mac_selftest;
module_param(cap_mac_selftest, bool, 0444);
MODULE_PARM_DESC(cap_mac_selftest, "at the NIC capability step, classify fixed test addresses and print PASS/FAIL (default off)");

static void mtk_wifi_cap_mac_selftest(struct mtk_consys *cs)
{
	static const struct {
		u8 mac[ETH_ALEN];
		const char *want;
	} t[] = {
		{ { 0, 0, 0, 0, 0, 0 }, "all-zero" },
		{ { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff }, "the chip default" },
		{ { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 }, "the chip default" },
		{ { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 }, "a real one" },
		{ { 0x00, 0x08, 0x22, 0x00, 0x00, 0x01 }, "a real one" },
	};
	u8 ev[8 + 57] = { 0 }, m[32];
	unsigned int i, fail = 0;

	for (i = 0; i < ARRAY_SIZE(t); i++) {
		const char *got = mtk_wifi_cap_mac_class(t[i].mac);
		bool ok = !strcmp(got, t[i].want);

		fail += !ok;
		dev_info(cs->dev, "wifi: cap_mac_selftest %u: %s, want %s: %s\n",
			 i, got, t[i].want, ok ? "PASS" : "FAIL");
	}
	/* the mask: a capability event with 0xff in every byte keeps none of its MAC */
	memset(ev, 0xff, sizeof(ev));
	put_unaligned_le16(RXM_RXD_PKT_TYPE_SW_EVENT, ev + 2);
	ev[4] = EVENT_ID_NIC_CAPABILITY;
	mtk_wifi_cap_masked(m, ev, 0, 32);
	if (!mtk_wifi_is_cap_event(ev, sizeof(ev)) ||
	    !is_zero_ether_addr(m + WIFI_CAP_MAC_OFF) || m[WIFI_CAP_MAC_OFF - 1] != 0xff ||
	    m[WIFI_CAP_MAC_OFF + ETH_ALEN] != 0xff)
		fail++;
	mtk_wifi_cap_masked(m, ev, 32, 32);
	if (memchr_inv(m, 0xff, 32))
		fail++;
	dev_info(cs->dev, "wifi: cap_mac_selftest: %u checks failed of %zu\n", fail,
		 ARRAY_SIZE(t) + 2);
}

static void mtk_wifi_log_capability(struct mtk_consys *cs, const u8 *b, u32 len)
{
	const u8 *c = b + 8;	/* EVENT_NIC_CAPABILITY_T */
	u16 fw = get_unaligned_le16(c + 2), drv = get_unaligned_le16(c + 4);
	u32 i, n;
	u8 m[32];

	cs->cap_5g_disabled = c[6];
	for (i = 0; i < len; i += 32) {
		n = min_t(u32, len - i, 32);
		mtk_wifi_cap_masked(m, b, i, n);
		dev_info(cs->dev, "wifi capability +%03x: %*ph%s\n", i, (int)n, m,
			 i <= WIFI_CAP_MAC_OFF && WIFI_CAP_MAC_OFF < i + n ?
			 " (MAC bytes zeroed)" : "");
	}
	dev_info(cs->dev, "wifi: NIC capability: product 0x%04x, FW ver %u.%u (0x%04x), driver ver %u.%u (0x%04x), FW ver extend 0x%08x, date code \"%.16s\"\n",
		 get_unaligned_le16(c), fw >> 8, fw & 0xff, fw, drv >> 8,
		 drv & 0xff, drv, get_unaligned_be32(c + 52), c + 20);
	if (cap_mac_selftest)
		mtk_wifi_cap_mac_selftest(cs);
	dev_info(cs->dev, "wifi: NIC capability: embedded MAC %s, 5G disabled %u, EEPROM used %u, no AC %u, RF ver %u, PHY ver %u, RF cal fail %u, BB cal fail %u, feature 0x%08x 0x%08x, compile 0x%08x 0x%08x, ant swap %u\n",
		 mtk_wifi_cap_mac_class(c + 8), c[6], c[7], c[15], c[16], c[17], c[18], c[19],
		 get_unaligned_le32(c + 36), get_unaligned_le32(c + 40),
		 get_unaligned_le32(c + 44), get_unaligned_le32(c + 48), c[56]);
}

/*
 * Milestone M3b: the rest of wlanAdapterStart() after the ready bit
 * (common/wlan_lib.c), polled, PIO: the interrupt status and TX released
 * counts, the TX resource reset (host-side only), CMD_ID_GET_NIC_CAPABILITY
 * (wlanQueryNicCapability(): the reply carries the firmware version) and
 * CMD_ID_BASIC_CONFIG (wlanUpdateBasicConfig(), a set with no response). The
 * events the RAM code queues on its own are read and logged on the way.
 */
static int mtk_wifi_init(struct mtk_consys *cs)
{
	u8 bc[WIFI_BASIC_CONFIG_LEN] = { };
	u32 v, port, q[8], i;
	u8 *buf, *pkt, seq;
	int len, ret;

	if (!cs->hif)
		return -ENODEV;
	v = hif_cr_read(cs, MCR_WCIR);
	if (!(v & WCIR_WLAN_READY)) {
		dev_err(cs->dev, "wifi: WCIR 0x%08x, no ready bit: run wifi_start first\n", v);
		return -ENODEV;
	}
	buf = kzalloc(WIFI_RX_BUF, GFP_KERNEL);
	pkt = kmalloc(ALIGN(8 + WIFI_NIC_CAPABILITY_LEN + 4, HIF_BLKSZ), GFP_KERNEL);
	if (!buf || !pkt) {
		ret = -ENOMEM;
		goto out;
	}
	mtk_wifi_dump(cs, "init entry");

	/*
	 * HAL_READ_INTR_STATUS(), then HAL_READ_TX_RELEASED_COUNT() on TX done:
	 * read before the reset, so a release from the download is not credited
	 * on top of the full budget
	 */
	v = hif_cr_read(cs, MCR_WHISR);
	if (v & WHISR_TX_DONE_INT) {
		for (i = 0; i < 8; i++)
			q[i] = hif_cr_read(cs, MCR_WTQCR0 + 4 * i);
		dev_info(cs->dev, "wifi: WHISR 0x%08x, TX released WTQCR %*ph (before the reset)\n",
			 v, (int)sizeof(q), q);
	} else {
		dev_info(cs->dev, "wifi: WHISR 0x%08x, no TX done\n", v);
	}
	/* wlanQueryNicResourceInformation(): nicTxResetResource() alone, no bus access */
	mtk_wifi_tx_reset(cs);
	dev_info(cs->dev, "wifi: TX resource reset: TC0-5 free pages %u %u %u %u %u %u\n",
		 cs->tx_free[0], cs->tx_free[1], cs->tx_free[2], cs->tx_free[3],
		 cs->tx_free[4], cs->tx_free[5]);

	/*
	 * what the RAM code queued after the ready bit. A negative from
	 * mtk_wifi_rx() is the stuck-port -EIO, its only failure -- 0 is an empty
	 * port. Reading on past it would put the commands below onto a bus that
	 * cannot answer, and the HIF has no reset entry point, so the run ends
	 * here. The same reasoning covers the three other drains in this file.
	 */
	for (i = 0; i < 8; i++) {
		len = mtk_wifi_rx(cs, buf, 20, &port);
		if (len < 0) {
			dev_err(cs->dev,
				"wifi: init: queued drain: RX %d, the HIF is stuck\n", len);
			ret = len;
			goto out;
		}
		if (!len)
			break;
		mtk_wifi_log_event(cs, "queued", port, buf, len);
	}

	/* wlanQueryNicCapability(): a query of sizeof(EVENT_NIC_CAPABILITY_T) zeros */
	seq = ++cs->seq;
	memset(buf, 0, WIFI_NIC_CAPABILITY_LEN);
	ret = mtk_wifi_tx_reserve(cs, WIFI_TC4, 8 + WIFI_NIC_CAPABILITY_LEN);
	if (ret)
		goto out;
	mtk_wifi_send(cs, WIFI_CMD_PQ_ID, CMD_ID_GET_NIC_CAPABILITY, 0, seq,
		      buf, WIFI_NIC_CAPABILITY_LEN, pkt);
	dev_info(cs->dev, "wifi: GET_NIC_CAPABILITY sent (seq %u)\n", seq);
	for (i = 0; i < 8; i++) {
		len = mtk_wifi_rx(cs, buf, WIFI_RX_TIMEOUT_MS, &port);
		if (len < 0) {
			ret = len;
			goto out;
		}
		if (!len) {
			dev_err(cs->dev, "wifi: no capability event in %d ms\n",
				WIFI_RX_TIMEOUT_MS);
			mtk_wifi_dump(cs, "capability");
			ret = -ETIMEDOUT;
			goto out;
		}
		mtk_wifi_log_event(cs, "capability", port, buf, len);
		if (get_unaligned_le16(buf + 2) == RXM_RXD_PKT_TYPE_SW_EVENT &&
		    buf[4] == EVENT_ID_NIC_CAPABILITY)
			break;
	}
	if (i == 8 || len < 8 + 57) {
		dev_err(cs->dev, "wifi: no NIC capability event (last %d B)\n", len);
		ret = -EIO;
		goto out;
	}
	mtk_wifi_log_capability(cs, buf, len);

	/* wlanUpdateBasicConfig(): native 802.11 off, no checksum offload */
	seq = ++cs->seq;
	ret = mtk_wifi_tx_reserve(cs, WIFI_TC4, 8 + sizeof(bc));
	if (ret)
		goto out;
	mtk_wifi_send(cs, WIFI_CMD_PQ_ID, CMD_ID_BASIC_CONFIG, 1, seq, bc,
		      sizeof(bc), pkt);
	dev_info(cs->dev, "wifi: BASIC_CONFIG sent (seq %u)\n", seq);
	for (i = 0; i < 4; i++) {
		len = mtk_wifi_rx(cs, buf, 500, &port);
		if (len < 0) {
			dev_err(cs->dev,
				"wifi: init: after BASIC_CONFIG: RX %d, the HIF is stuck\n", len);
			ret = len;
			goto out;
		}
		if (!len)
			break;
		mtk_wifi_log_event(cs, "after basic config", port, buf, len);
	}
	mtk_wifi_dump(cs, "init done");
	ret = 0;
out:
	kfree(pkt);
	kfree(buf);
	return ret;
}

/* a normal set command (wlanSendSetQueryCmd(), fgSetQuery, no response), then the TX releases */
static void mtk_wifi_set_cmd(struct mtk_consys *cs, u8 cid, const char *what,
			     const void *payload, u32 plen, u8 *pkt)
{
	u8 seq = ++cs->seq;
	u32 whisr;

	if (mtk_wifi_tx_reserve(cs, WIFI_TC4, 8 + plen))
		return;
	mtk_wifi_send(cs, WIFI_CMD_PQ_ID, cid, 1, seq, payload, plen, pkt);
	usleep_range(1000, 1100);
	whisr = hif_cr_read(cs, MCR_WHISR);
	mtk_wifi_tx_credit(cs, whisr);
	dev_info(cs->dev, "wifi: %s sent (cid 0x%02x, seq %u, %u B): WHISR 0x%08x, TC4 free %u\n",
		 what, cid, seq, plen, whisr, cs->tx_free[WIFI_TC4]);
}

struct mtk_wifi_scan_state {
	u8 bssid[WIFI_SCAN_MAX_BSS][ETH_ALEN];
	u32 n_bss;
	u32 frames, beacons, probe_resps, other_frames, events, dropped;
	u32 ssid_nonempty;
	u8 ch_seen[15];
};

/*
 * One received frame: nicRxFillRFB()'s layout (the 16-byte HW_MAC_RX_DESC_T,
 * then groups 4, 1, 2, 3 as their valid bits say, then 2 pad bytes if the
 * header-offset bit is set), then the 802.11 header. Beacons and probe
 * responses are counted per BSSID; only a salted hash is logged, never an
 * address or an SSID.
 */
static void mtk_wifi_scan_frame(struct mtk_consys *cs,
				struct mtk_wifi_scan_state *st, const u8 *b, u32 len)
{
	u16 pkt = get_unaligned_le16(b + 2), cnt = get_unaligned_le16(b);
	u32 grp = (pkt >> 9) & 0xf, off = 16, rcpi = 0, i;
	const u8 *h, *ie, *ssid = NULL;
	u8 sub, ch = b[5], ssid_len = 0;
	u32 flen, ielen;

	st->frames++;
	if (grp & BIT(3))
		off += 16;
	if (grp & BIT(0))
		off += 16;
	if (grp & BIT(1))
		off += 8;
	if (grp & BIT(2)) {
		rcpi = (get_unaligned_le32(b + off + 8) >> 8) & 0xff;
		off += 24;
	}
	if (b[6] & RX_STATUS_HEADER_OFFSET)
		off += 2;
	flen = min_t(u32, cnt, len);
	if (st->frames <= 3)
		dev_info(cs->dev, "wifi scan frame %u: RXD %*ph, groups 0x%x, header at %u, %u B, FC %*ph\n",
			 st->frames, 12, b, grp, off, flen, 2,
			 off + 2 <= flen ? b + off : b);
	if (off + 24 > flen) {
		st->dropped++;
		return;
	}
	h = b + off;
	if ((h[0] & 0x0c) != 0) {	/* not a management frame */
		st->other_frames++;
		return;
	}
	sub = h[0] >> 4;
	if (sub == 8)
		st->beacons++;
	else if (sub == 5)
		st->probe_resps++;
	else {
		st->other_frames++;
		return;
	}
	if (ch < ARRAY_SIZE(st->ch_seen))
		st->ch_seen[ch]++;
	/* fixed fields: timestamp 8, interval 2, capability 2 */
	ie = h + 36;
	ielen = flen > off + 36 ? flen - off - 36 : 0;
	while (ielen >= 2 && ie[1] + 2 <= ielen) {
		if (ie[0] == 0) {
			ssid = ie + 2;
			ssid_len = ie[1];
			break;
		}
		ielen -= ie[1] + 2;
		ie += ie[1] + 2;
	}
	for (i = 0; i < st->n_bss; i++)
		if (ether_addr_equal(st->bssid[i], h + 16))
			return;
	if (st->n_bss >= WIFI_SCAN_MAX_BSS)
		return;
	ether_addr_copy(st->bssid[st->n_bss++], h + 16);
	if (ssid_len && ssid && memchr_inv(ssid, 0, ssid_len))
		st->ssid_nonempty++;
	dev_info(cs->dev, "wifi scan: BSS %u: id %04x, %s, channel %u, RCPI %u, SSID length %u, SSID id %04x\n",
		 st->n_bss, jhash(h + 16, ETH_ALEN, cs->salt) & 0xffff,
		 sub == 8 ? "beacon" : "probe response", ch, rcpi, ssid_len,
		 ssid ? jhash(ssid, ssid_len, cs->salt) & 0xffff : 0);
}

/*
 * Milestone M3c: the network address and one passive 2.4 GHz scan, polled, PIO.
 * Order as the stock driver reaches its first scan: the generated address
 * (wlanUpdateNetworkAddress(), here locally administered), optionally the
 * domain (rlmDomainSendDomainInfoCmd(), the default group's 2.4 GHz subband,
 * channels 1-11), the AIS BSS activation carrying the address
 * (nicActivateNetwork(): BSS 0, network type AIS, own-MAC index 1, BMC WTBL
 * index 0 on a fresh table), then the scan request.
 */
static int mtk_wifi_scan(struct mtk_consys *cs, bool domain)
{
	struct mtk_wifi_scan_state *st;
	unsigned long end;
	u8 *buf, *pkt, *c;
	u32 port, i, ch;
	bool done = false;
	int len, ret;

	if (!cs->hif)
		return -ENODEV;
	if (!(hif_cr_read(cs, MCR_WCIR) & WCIR_WLAN_READY)) {
		dev_err(cs->dev, "wifi: no ready bit: run wifi_start and wifi_init first\n");
		return -ENODEV;
	}
	st = kzalloc(sizeof(*st), GFP_KERNEL);
	buf = kzalloc(WIFI_RX_BUF, GFP_KERNEL);
	pkt = kmalloc(ALIGN(8 + WIFI_SCAN_REQ_LEN + 4, HIF_BLKSZ), GFP_KERNEL);
	c = kzalloc(WIFI_SCAN_REQ_LEN, GFP_KERNEL);
	if (!st || !buf || !pkt || !c) {
		ret = -ENOMEM;
		goto out;
	}
	if (!is_valid_ether_addr(cs->mac)) {
		eth_random_addr(cs->mac);	/* locally administered, unicast */
		cs->salt = get_random_u32();
	}
	mtk_wifi_dump(cs, "scan entry");
	for (i = 0; i < 16; i++) {
		len = mtk_wifi_rx(cs, buf, 20, &port);
		if (len < 0) {
			dev_err(cs->dev,
				"wifi: scan: queued drain: RX %d, the HIF is stuck\n", len);
			ret = len;
			goto out;
		}
		if (!len)
			break;
		mtk_wifi_log_event(cs, "queued", port, buf, len);
	}
	dev_info(cs->dev, "wifi: network address %pM (locally administered: %s)\n",
		 cs->mac, (cs->mac[0] & 0x02) ? "yes" : "no");

	if (domain) {
		memset(c, 0, WIFI_DOMAIN_INFO_LEN);
		/* u16 country COUNTRY_CODE_NULL, u16 passive 0, subband 0 */
		c[4] = 81;	/* regulatory class, 2.4 GHz 20 MHz */
		c[5] = 1;	/* BAND_2G4 */
		c[6] = 1;	/* CHNL_SPAN_5 */
		c[7] = 1;	/* first channel */
		c[8] = 11;	/* channels */
		c[52] = 1;	/* CONFIG_BW_20M, 2.4 GHz */
		c[53] = 1;	/* CONFIG_BW_20M, 5 GHz */
		mtk_wifi_set_cmd(cs, CMD_ID_SET_DOMAIN_INFO, "SET_DOMAIN_INFO", c,
				 WIFI_DOMAIN_INFO_LEN, pkt);
	}

	memset(c, 0, WIFI_BSS_ACTIVATE_LEN);
	c[0] = 0;	/* ucBssIndex: AIS */
	c[1] = 1;	/* ucActive */
	c[2] = 0;	/* NETWORK_TYPE_AIS */
	c[3] = 1;	/* ucOwnMacAddrIndex */
	ether_addr_copy(c + 4, cs->mac);
	c[10] = 0;	/* ucBMCWlanIndex */
	mtk_wifi_set_cmd(cs, CMD_ID_BSS_ACTIVATE_CTRL, "BSS_ACTIVATE_CTRL", c,
			 WIFI_BSS_ACTIVATE_LEN, pkt);
	for (i = 0; i < 8; i++) {
		len = mtk_wifi_rx(cs, buf, 200, &port);
		if (len < 0) {
			dev_err(cs->dev,
				"wifi: scan: after activate: RX %d, the HIF is stuck\n", len);
			ret = len;
			goto out;
		}
		if (!len)
			break;
		mtk_wifi_log_event(cs, "after activate", port, buf, len);
	}

	memset(c, 0, WIFI_SCAN_REQ_LEN);
	c[0] = ++cs->scan_seq;	/* ucSeqNum */
	c[1] = 0;		/* ucBssIndex */
	c[2] = 0;		/* SCAN_TYPE_PASSIVE_SCAN */
	c[3] = 0;		/* ucSSIDType: none, as the AIS passive branch */
	c[7] = 4;		/* CMD_SCAN_REQ_VER_4 */
	put_unaligned_le16(WIFI_SCAN_DWELL_MS, c + 370);	/* min dwell */
	put_unaligned_le16(WIFI_SCAN_DWELL_MS, c + 372);	/* dwell */
	eth_broadcast_addr(c + 376);	/* aucBSSID */
	c[389] = 4;		/* SCAN_CHANNEL_SPECIFIED */
	c[390] = 11;		/* ucChannelListNum */
	for (ch = 1; ch <= 11; ch++) {
		c[391 + 2 * (ch - 1)] = 1;	/* BAND_2G4 */
		c[392 + 2 * (ch - 1)] = ch;
	}
	mtk_wifi_set_cmd(cs, CMD_ID_SCAN_REQ_V2, "SCAN_REQ_V2 (passive, 2.4 GHz 1-11)",
			 c, WIFI_SCAN_REQ_LEN, pkt);

	end = jiffies + msecs_to_jiffies(WIFI_SCAN_TIMEOUT_MS);
	while (time_before(jiffies, end)) {
		u16 type;

		len = mtk_wifi_rx(cs, buf, 200, &port);
		if (len < 0) {
			ret = len;
			goto out;
		}
		if (!len)
			continue;
		type = get_unaligned_le16(buf + 2);
		if (type == RXM_RXD_PKT_TYPE_SW_EVENT) {
			st->events++;
			mtk_wifi_log_event(cs, "scan", port, buf, len);
			if (buf[4] == EVENT_ID_SCAN_DONE && len >= 8 + 12) {
				const u8 *e = buf + 8;	/* EVENT_SCAN_DONE */

				dev_info(cs->dev, "wifi: SCAN_DONE seq %u (sent %u), sparse %u, complete channels %u, state %u, version %u, beacons during scan %u\n",
					 e[0], cs->scan_seq, e[1], e[4], e[5], e[6],
					 get_unaligned_le32(e + 8));
				if (e[0] == cs->scan_seq) {
					done = true;
					break;
				}
			}
		} else if ((type & RXM_RXD_PKT_TYPE_SW_BITMAP) == RXM_RXD_PKT_TYPE_SW_FRAME ||
			   ((type >> 13) & 7) == RX_STATUS_PKT_TYPE_RX_DATA) {
			mtk_wifi_scan_frame(cs, st, buf, len);
		} else {
			st->dropped++;
			if (st->dropped <= 4)
				dev_info(cs->dev, "wifi scan: RX%u %u B type 0x%04x: %*ph\n",
					 port, len, type, 16, buf);
		}
	}
	dev_info(cs->dev, "wifi: scan %s: %u BSS (%u with an SSID), frames %u (beacons %u, probe responses %u, other %u, short %u), events %u\n",
		 done ? "done" : "timed out", st->n_bss, st->ssid_nonempty,
		 st->frames, st->beacons, st->probe_resps, st->other_frames,
		 st->dropped, st->events);
	dev_info(cs->dev, "wifi: scan frames per channel 1-14: %*ph\n", 14,
		 st->ch_seen + 1);
	mtk_wifi_dump(cs, "scan end");
	ret = done ? st->n_bss : -ETIMEDOUT;
out:
	kfree(c);
	kfree(pkt);
	kfree(buf);
	kfree(st);
	return ret;
}

static ssize_t wifi_scan_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct mtk_consys *cs = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&cs->hif_lock);
	ret = mtk_wifi_scan(cs, sysfs_streq(buf, "domain"));
	mutex_unlock(&cs->hif_lock);
	dev_info(dev, "wifi: scan returned %d\n", ret);
	return ret < 0 ? ret : count;
}
static DEVICE_ATTR_WO(wifi_scan);

static ssize_t wifi_init_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct mtk_consys *cs = dev_get_drvdata(dev);
	int ret = mtk_consys_wifi_init(cs);

	dev_info(dev, "wifi: init returned %d\n", ret);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(wifi_init);

static ssize_t wifi_start_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct mtk_consys *cs = dev_get_drvdata(dev);
	int ret = mtk_consys_wifi_start(cs);

	dev_info(dev, "wifi: start returned %d\n", ret);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(wifi_start);

static ssize_t wifi_regs_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct mtk_consys *cs = dev_get_drvdata(dev);
	ssize_t n;
	u32 whisr;

	if (!cs->hif)
		return -ENODEV;
	mutex_lock(&cs->hif_lock);
	/*
	 * WHISR is read-clear: a bare diagnostic read would swallow a pending
	 * TX-done and leak its pages, drifting a TC's credit toward starvation.
	 * Credit what we clear here; RX stays driven by WRPLR, so clearing the
	 * RX_DONE bits in passing is harmless.
	 */
	whisr = hif_cr_read(cs, MCR_WHISR);
	mtk_wifi_tx_credit(cs, whisr);
	n = sysfs_emit(buf, "IOEx 0x%02x IORx 0x%02x WCIR 0x%08x WHLPCR 0x%08x WHISR 0x%08x WASR 0x%08x WRPLR 0x%08x D2HRM0R 0x%08x PC 0x%08x\n",
		       hif_f0_readb(cs, SDIO_CCCR_IOEX),
		       hif_f0_readb(cs, SDIO_CCCR_IORX),
		       hif_cr_read(cs, MCR_WCIR), hif_cr_read(cs, MCR_WHLPCR),
		       whisr, hif_cr_read(cs, MCR_WASR),
		       hif_cr_read(cs, MCR_WRPLR), hif_cr_read(cs, MCR_D2HRM0R),
		       readl(cs->base + CONSYS_CPUPCR));
	mutex_unlock(&cs->hif_lock);
	return n;
}
static DEVICE_ATTR_RO(wifi_regs);

/* ---- the Wi-Fi sub-driver's interface (include/linux/soc/mediatek/mtk-consys.h) ---- */

struct mtk_consys *mtk_consys_from_wifi(struct auxiliary_device *adev)
{
	return dev_get_drvdata(adev->dev.parent);
}
EXPORT_SYMBOL_GPL(mtk_consys_from_wifi);

/*
 * The packaged name first (firmware-libre-computer installs these files as
 * mediatek/mt8183/<base>-libre-computer.bin; no distribution ships them),
 * quietly, then the stock name as a hand-installed file would be called
 */
int mtk_consys_request_firmware(const struct firmware **fw, const char *name,
				struct device *dev, bool direct)
{
	const char *dot = strrchr(name, '.');
	int base = dot ? dot - name : strlen(name);
	char pkg[96];

	snprintf(pkg, sizeof(pkg), "mediatek/mt8183/%.*s-libre-computer.bin", base, name);
	if (!firmware_request_nowarn(fw, pkg, dev)) {
		dev_info(dev, "firmware %s\n", pkg);
		return 0;
	}
	return direct ? request_firmware_direct(fw, name, dev) :
			request_firmware(fw, name, dev);
}
EXPORT_SYMBOL_GPL(mtk_consys_request_firmware);

int mtk_consys_wifi_start(struct mtk_consys *cs)
{
	int ret;

	mutex_lock(&cs->hif_lock);
	ret = mtk_wifi_start(cs);
	mutex_unlock(&cs->hif_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_start);

int mtk_consys_wifi_init(struct mtk_consys *cs)
{
	int ret;

	mutex_lock(&cs->hif_lock);
	ret = mtk_wifi_init(cs);
	mutex_unlock(&cs->hif_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_init);

int mtk_consys_wifi_cmd(struct mtk_consys *cs, u8 cid, bool set,
			const void *payload, u32 len)
{
	u8 *pkt, seq;
	int ret;

	if (!cs->hif)
		return -ENODEV;
	if (8 + len + 4 > MTK_CONSYS_WIFI_RX_BUF)
		return -EINVAL;
	pkt = kmalloc(ALIGN(8 + len + 4, HIF_BLKSZ), GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;
	mutex_lock(&cs->hif_lock);
	ret = mtk_wifi_tx_reserve(cs, WIFI_TC4, 8 + len);
	if (!ret) {
		seq = ++cs->seq;
		mtk_wifi_send(cs, WIFI_CMD_PQ_ID, cid, set, seq, payload, len, pkt);
		ret = seq;
	}
	mutex_unlock(&cs->hif_lock);
	kfree(pkt);
	mtk_wifi_rx_kick(cs);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_cmd);

/*
 * One TX packet as the caller built it (HW_MAC_TX_DESC_T + frame, gen3
 * nicTxCmd() / nicTxMsduQueue()), written to WTDR1 once @tc has the pages.
 */
int mtk_consys_wifi_tx(struct mtk_consys *cs, u32 tc, const void *buf, u32 len)
{
	u8 *pkt;
	int ret;

	if (!cs->hif)
		return -ENODEV;
	if (!len || len + 4 > MTK_CONSYS_WIFI_RX_BUF)
		return -EINVAL;
	pkt = kzalloc(ALIGN(len + 4, HIF_BLKSZ), GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;
	memcpy(pkt, buf, len);
	mutex_lock(&cs->hif_lock);
	ret = mtk_wifi_tx_reserve(cs, tc, len);
	if (!ret)
		hif_port_write(cs, MCR_WTDR1, pkt, len);
	mutex_unlock(&cs->hif_lock);
	kfree(pkt);
	mtk_wifi_rx_kick(cs);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_tx);

/* free pages per TC and the credit counters, for logs and tests */
void mtk_consys_wifi_tx_stats(struct mtk_consys *cs, struct mtk_consys_tx_stats *st)
{
	mutex_lock(&cs->hif_lock);
	memcpy(st->free, cs->tx_free, sizeof(st->free));
	st->done_ints = cs->tx_done_ints;
	st->released = cs->tx_released;
	st->over = cs->tx_over;
	st->waits = cs->tx_waits;
	st->timeouts = cs->tx_timeouts;
	mutex_unlock(&cs->hif_lock);
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_tx_stats);

/* M3f-a: n back-to-back sets on TC4, then the credit after a settle */
static ssize_t wifi_txtest_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct mtk_consys *cs = dev_get_drvdata(dev);
	u8 bc[WIFI_BASIC_CONFIG_LEN] = { };
	struct mtk_consys_tx_stats a, b;
	unsigned int n, i, ok = 0;
	int ret;

	if (kstrtouint(buf, 0, &n) || !n || n > 1000)
		return -EINVAL;
	mtk_consys_wifi_tx_stats(cs, &a);
	for (i = 0; i < n; i++) {
		ret = mtk_consys_wifi_cmd(cs, CMD_ID_BASIC_CONFIG, true, bc, sizeof(bc));
		if (ret < 0)
			break;
		ok++;
	}
	msleep(200);
	mutex_lock(&cs->hif_lock);
	mtk_wifi_tx_credit(cs, hif_cr_read(cs, MCR_WHISR));
	mutex_unlock(&cs->hif_lock);
	mtk_wifi_rx_kick(cs);
	mtk_consys_wifi_tx_stats(cs, &b);
	dev_info(dev, "wifi txtest: %u of %u sent (last %d); TC4 free %u -> %u of %u; TX done %u, released %u, over %u, waits %u, timeouts %u\n",
		 ok, n, ok == n ? 0 : ret, a.free[WIFI_TC4], b.free[WIFI_TC4],
		 mtk_wifi_tc_bufs[WIFI_TC4] * WIFI_TX_PAGES_PER_FRAME,
		 b.done_ints - a.done_ints, b.released - a.released,
		 b.over - a.over, b.waits - a.waits, b.timeouts - a.timeouts);
	return ok == n ? count : -EIO;
}
static DEVICE_ATTR_WO(wifi_txtest);

int mtk_consys_wifi_rx(struct mtk_consys *cs, void *buf, u32 ms, u32 *port)
{
	int ret;

	if (!cs->hif)
		return -ENODEV;
	mutex_lock(&cs->hif_lock);
	ret = mtk_wifi_rx(cs, buf, ms, port);
	mutex_unlock(&cs->hif_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_rx);

void mtk_consys_wifi_dump(struct mtk_consys *cs, const char *when)
{
	if (!cs->hif)
		return;
	mutex_lock(&cs->hif_lock);
	mtk_wifi_dump(cs, when);
	mutex_unlock(&cs->hif_lock);
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_dump);

bool mtk_consys_wifi_hw_5g_disabled(struct mtk_consys *cs)
{
	return cs->cap_5g_disabled;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_hw_5g_disabled);

/*
 * The Wi-Fi HIF interrupt, as the gen3 AHB glue runs it (os/linux/hif/
 * ahb_sdioLike/ahb.c HifAhbISR(), include/sdio.h __disable_irq() /
 * __enable_irq(), nic/nic.c nicEnableInterrupt()): the interrupt masks the
 * HIF's line (HIF_IRQ_MASK = 1) and wakes the RX path, which drains the RX
 * ports and then sets WHLPCR INT_EN again and clears the mask. The sources
 * are WHIER's RX0/RX1 done, TX done and abnormal bits (nicInitializeAdapter()
 * writes WHIER_DEFAULT; the mailbox bits are left off because nothing here
 * consumes them). TX done returns TX credit, in the rearm.
 *
 * The thread runs with the GIC line held off (IRQF_ONESHOT) and takes the HIF
 * mutex, so the mask write never lands inside a CMD53 setup/data pair.
 */
static irqreturn_t mtk_wifi_irq_thread(int irq, void *data)
{
	struct mtk_consys *cs = data;
	void (*notify)(void *ctx);
	void *ctx;

	mutex_lock(&cs->hif_lock);
	if (cs->wifi_irq_masked) {
		/* the HIF mask is set, yet the line still asserts */
		if (++cs->wifi_irq_stuck >= 100) {
			disable_irq_nosync(irq);
			dev_err(cs->dev, "wifi irq %d: line asserted with the HIF mask set, %u times: disabled\n",
				irq, cs->wifi_irq_stuck);
		}
		mutex_unlock(&cs->hif_lock);
		return IRQ_NONE;
	}
	writel(1, cs->hif + HIF_IRQ_MASK);
	cs->wifi_irq_masked = true;
	notify = cs->wifi_notify;
	ctx = cs->wifi_notify_ctx;
	mutex_unlock(&cs->hif_lock);
	if (notify)
		notify(ctx);
	return IRQ_HANDLED;
}

/*
 * Re-enable the interrupt once the RX ports are empty: -EAGAIN (still masked)
 * if a packet is waiting, else 0 with WHLPCR INT_EN set and the HIF unmasked.
 * WHISR is read first (read-clear with WHCR W_INT_CLR_CTRL 0).
 */
int mtk_consys_wifi_irq_rearm(struct mtk_consys *cs)
{
	u32 whisr, wrplr;
	int ret = 0;

	mutex_lock(&cs->hif_lock);
	if (!cs->wifi_irq_on) {
		ret = -ENODEV;
		goto out;
	}
	whisr = hif_cr_read(cs, MCR_WHISR);
	if (whisr & WHISR_ABNORMAL_INT)
		dev_warn_ratelimited(cs->dev, "wifi: abnormal interrupt, WHISR 0x%08x WASR 0x%08x\n",
				     whisr, hif_cr_read(cs, MCR_WASR));
	mtk_wifi_tx_credit(cs, whisr);
	cs->rx_kick = false;	/* WRPLR below decides whether RX is pending */
	wrplr = hif_cr_read(cs, MCR_WRPLR);
	if (wrplr) {
		ret = -EAGAIN;
		goto out;
	}
	hif_cr_write(cs, MCR_WHLPCR, WHLPCR_INT_EN_SET);
	cs->wifi_irq_masked = false;
	cs->wifi_irq_stuck = 0;
	writel(0, cs->hif + HIF_IRQ_MASK);
out:
	mutex_unlock(&cs->hif_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_irq_rearm);

int mtk_consys_wifi_irq_start(struct mtk_consys *cs, void (*notify)(void *ctx),
			      void *ctx)
{
	int ret;

	if (!cs->hif)
		return -ENODEV;
	if (cs->wifi_irq <= 0)
		return cs->wifi_irq ? cs->wifi_irq : -ENXIO;

	mutex_lock(&cs->hif_lock);
	writel(1, cs->hif + HIF_IRQ_MASK);
	cs->wifi_irq_masked = true;
	cs->wifi_irq_stuck = 0;
	cs->wifi_notify = notify;
	cs->wifi_notify_ctx = ctx;
	mutex_unlock(&cs->hif_lock);

	ret = request_threaded_irq(cs->wifi_irq, NULL, mtk_wifi_irq_thread,
				   IRQF_ONESHOT, "mtk-consys-wifi", cs);
	if (ret) {
		dev_err(cs->dev, "wifi: irq %d: %d\n", cs->wifi_irq, ret);
		return ret;
	}

	mutex_lock(&cs->hif_lock);
	hif_cr_write(cs, MCR_WHIER, WHIER_RX0_DONE_INT_EN |
		     WHIER_RX1_DONE_INT_EN | WHIER_TX_DONE_INT_EN |
		     WHIER_ABNORMAL_INT_EN);
	cs->wifi_irq_on = true;
	dev_info(cs->dev, "wifi: irq %d requested, WHIER 0x%08x WHCR 0x%08x\n",
		 cs->wifi_irq, hif_cr_read(cs, MCR_WHIER), hif_cr_read(cs, MCR_WHCR));
	mutex_unlock(&cs->hif_lock);

	/* the caller drains, then rearms; a packet already waiting needs a wake now */
	if (notify)
		notify(ctx);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_irq_start);

void mtk_consys_wifi_irq_stop(struct mtk_consys *cs)
{
	mutex_lock(&cs->hif_lock);
	if (!cs->wifi_irq_on) {
		mutex_unlock(&cs->hif_lock);
		return;
	}
	writel(1, cs->hif + HIF_IRQ_MASK);
	cs->wifi_irq_masked = true;
	hif_cr_write(cs, MCR_WHIER, 0);
	hif_cr_write(cs, MCR_WHLPCR, WHLPCR_INT_EN_CLR);
	cs->wifi_irq_on = false;
	cs->wifi_notify = NULL;
	mutex_unlock(&cs->hif_lock);
	free_irq(cs->wifi_irq, cs);
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_irq_stop);

/* ---- the Bluetooth sub-driver's interface (include/linux/soc/mediatek/mtk-consys.h) ---- */

struct mtk_consys *mtk_consys_from_bt(struct auxiliary_device *adev)
{
	return dev_get_drvdata(adev->dev.parent);
}
EXPORT_SYMBOL_GPL(mtk_consys_from_bt);

int mtk_consys_bt_open(struct mtk_consys *cs, mtk_consys_bt_rx rx, void *ctx)
{
	if (!cs->stp || !cs->btif)
		return -ENODEV;	/* no BTIF window on the node, or the WMT run never ran */
	return mtk_consys_bt_start(cs->stp, rx, ctx);
}
EXPORT_SYMBOL_GPL(mtk_consys_bt_open);

void mtk_consys_bt_close(struct mtk_consys *cs)
{
	mtk_consys_bt_stop(cs->stp);
}
EXPORT_SYMBOL_GPL(mtk_consys_bt_close);

int mtk_consys_bt_tx(struct mtk_consys *cs, const void *pkt, size_t len)
{
	return mtk_consys_bt_write(cs->stp, pkt, len);
}
EXPORT_SYMBOL_GPL(mtk_consys_bt_tx);

void mtk_consys_bt_stats(struct mtk_consys *cs, struct mtk_consys_bt_stats *st)
{
	mtk_consys_stp_stats(cs->stp, st);
}
EXPORT_SYMBOL_GPL(mtk_consys_bt_stats);

/*
 * The node the board description of this device lives on. A sub-driver matches on
 * the auxiliary device's name and has no node of its own, so a board property --
 * a provisioned address, a calibration file -- is read from here: this is the node
 * the Wi-Fi side already takes its MAC from
 * (drivers/net/wireless/mediatek/mt6771-wifi/main.c:3581).
 */
struct device_node *mtk_consys_of_node(struct mtk_consys *cs)
{
	return cs ? cs->dev->of_node : NULL;
}
EXPORT_SYMBOL_GPL(mtk_consys_of_node);

static void mtk_consys_adev_release(struct device *dev)
{
	kfree(to_auxiliary_dev(dev));
}

/* the auxiliary device the Wi-Fi driver binds to; its probe starts the RAM code */
static int mtk_consys_wifi_add(struct mtk_consys *cs)
{
	struct auxiliary_device *adev;
	int ret = 0;

	/* not on a chip the suspend teardown (or a failed bring-up) powered off */
	if (!cs->hif || !cs->powered)
		return -ENODEV;
	mutex_lock(&cs->adev_lock);
	if (cs->wifi_adev)
		goto out;
	adev = kzalloc(sizeof(*adev), GFP_KERNEL);
	if (!adev) {
		ret = -ENOMEM;
		goto out;
	}
	adev->name = "wifi";
	adev->id = 0;
	adev->dev.parent = cs->dev;
	adev->dev.release = mtk_consys_adev_release;
	ret = auxiliary_device_init(adev);
	if (ret) {
		kfree(adev);
		goto out;
	}
	ret = auxiliary_device_add(adev);
	if (ret) {
		auxiliary_device_uninit(adev);
		goto out;
	}
	cs->wifi_adev = adev;
	dev_info(cs->dev, "wifi: added %s\n", dev_name(&adev->dev));
out:
	mutex_unlock(&cs->adev_lock);
	return ret;
}

static void mtk_consys_wifi_del(struct mtk_consys *cs)
{
	mutex_lock(&cs->adev_lock);
	if (cs->wifi_adev) {
		auxiliary_device_delete(cs->wifi_adev);
		auxiliary_device_uninit(cs->wifi_adev);
		cs->wifi_adev = NULL;
	}
	mutex_unlock(&cs->adev_lock);
}

/* the auxiliary device the Bluetooth driver binds to: "mtk_consys.bt.0" */
static int mtk_consys_bt_add(struct mtk_consys *cs)
{
	struct auxiliary_device *adev;
	int ret = 0;

	if (!cs->btif || !cs->stp)
		return -ENODEV;
	mutex_lock(&cs->adev_lock);
	if (cs->bt_adev)
		goto out;
	adev = kzalloc_obj(*adev);
	if (!adev) {
		ret = -ENOMEM;
		goto out;
	}
	adev->name = "bt";
	adev->id = 0;
	adev->dev.parent = cs->dev;
	adev->dev.release = mtk_consys_adev_release;
	ret = auxiliary_device_init(adev);
	if (ret) {
		kfree(adev);
		goto out;
	}
	ret = auxiliary_device_add(adev);
	if (ret) {
		auxiliary_device_uninit(adev);
		goto out;
	}
	cs->bt_adev = adev;
	dev_info(cs->dev, "bt: added %s\n", dev_name(&adev->dev));
out:
	mutex_unlock(&cs->adev_lock);
	return ret;
}

static void mtk_consys_bt_del(struct mtk_consys *cs)
{
	mutex_lock(&cs->adev_lock);
	if (cs->bt_adev) {
		auxiliary_device_delete(cs->bt_adev);
		auxiliary_device_uninit(cs->bt_adev);
		cs->bt_adev = NULL;
	}
	mutex_unlock(&cs->adev_lock);
}

static ssize_t wifi_netdev_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct mtk_consys *cs = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (on)
		ret = mtk_consys_wifi_add(cs);
	else
		mtk_consys_wifi_del(cs);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(wifi_netdev);

/* the same switch for the Bluetooth side: 1 adds the auxiliary device the hci_dev
 * driver binds to, 0 takes it away again (its remove stops the BTIF pump)
 */
static ssize_t bt_netdev_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct mtk_consys *cs = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (on)
		ret = mtk_consys_bt_add(cs);
	else
		mtk_consys_bt_del(cs);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(bt_netdev);

/* what the BTIF pump has seen: read it after a failed hciconfig up to tell a chip
 * that never answered from one whose answer the driver dropped
 */
static ssize_t bt_stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_consys *cs = dev_get_drvdata(dev);
	struct mtk_consys_bt_stats st = { };
	u32 err;
	int n;

	mtk_consys_bt_stats(cs, &st);
	err = st.err[MTK_CONSYS_BT_ERR_LEN] + st.err[MTK_CONSYS_BT_ERR_MAND] +
	      st.err[MTK_CONSYS_BT_ERR_HBITS] + st.err[MTK_CONSYS_BT_ERR_HCK] +
	      st.err[MTK_CONSYS_BT_ERR_CRC] + st.err[MTK_CONSYS_BT_ERR_LOG] +
	      st.err[MTK_CONSYS_BT_ERR_PART];
	n = sysfs_emit(buf, "tx %u rx %u bad %u other %u asserted %u err %u\n",
		       st.tx, st.rx, st.bad, st.other, st.asserted, err);
	return sysfs_emit_at(buf, n, "     len %u mand %u hbits %u hck %u crc %u log %u part %u\n",
			     st.err[MTK_CONSYS_BT_ERR_LEN], st.err[MTK_CONSYS_BT_ERR_MAND],
			     st.err[MTK_CONSYS_BT_ERR_HBITS], st.err[MTK_CONSYS_BT_ERR_HCK],
			     st.err[MTK_CONSYS_BT_ERR_CRC], st.err[MTK_CONSYS_BT_ERR_LOG],
			     st.err[MTK_CONSYS_BT_ERR_PART]);
}
static DEVICE_ATTR_RO(bt_stats);

static struct attribute *mtk_consys_attrs[] = {
	&dev_attr_wifi_start.attr,
	&dev_attr_wifi_init.attr,
	&dev_attr_wifi_scan.attr,
	&dev_attr_wifi_regs.attr,
	&dev_attr_wifi_netdev.attr,
	&dev_attr_wifi_txtest.attr,
	&dev_attr_bt_netdev.attr,
	&dev_attr_bt_stats.attr,
	NULL
};
ATTRIBUTE_GROUPS(mtk_consys);

/*
 * Off: the F3's boot path is unchanged and no hci_dev exists. On, the consys device
 * also gets a "bt" auxiliary device once the WMT run passes, and
 * drivers/bluetooth/btmtkconsys.c registers an hci_dev that puts HCI frames on STP
 * task 0 and takes the answers off it. FUNC_ON(BT) is then sent by the hci_dev's own
 * open (it skips the send if bt_func_on=1 already had it accepted, so setting both
 * is not a second FUNC_ON), so this one parameter is enough on its own. This is the
 * arm M2 of the ranked plan is about: a Read Local Version Information reply. Cmdline:
 * mtk_consys.bt_hci=1
 */
static bool bt_hci;
module_param(bt_hci, bool, 0444);
MODULE_PARM_DESC(bt_hci, "add the Bluetooth auxiliary device (hci_dev on STP task 0) after the WMT run (default off)");

/*
 * L1: with a BTIF window on the node, the WMT run order (ROM patches through
 * the firmware loader) runs here after the power-on, and the Wi-Fi device is
 * added when it passes: the Wi-Fi comes up at boot with no userspace step. A
 * work item, so the probe does not wait on the firmware loader.
 */
/*
 * Some power-ons leave the MCU deaf: the run order's first command (the
 * GEN_HCR read) gets no STP reply, while a power-off and power-on (a module
 * reload) brings it up. The vendor WMT core retries a failed power-on the
 * same way (opfunc_pwr_on, WMT_PWRON_RTY_DFT).
 */
#define WMT_POWER_ON_TRIES	3

/*
 * The run order on a powered chip, with up to WMT_POWER_ON_TRIES power-ons.
 * Returns the power-on it passed on (1 .. WMT_POWER_ON_TRIES) with cs->stp set,
 * or a negative error with cs->stp NULL. *bt gets FUNC_ON(BT)'s result.
 */
static int mtk_consys_wmt_run(struct mtk_consys *cs, int *bt)
{
	int ret, i;

	WRITE_ONCE(cs->wmt_ran, true);
	for (i = 1; ; i++) {
		ret = clk_prepare_enable(cs->btif_clk);
		if (ret) {
			dev_err(cs->dev, "wmt: btif clock: %d\n", ret);
			return ret;
		}
		/* the STP link outlives the run: the Bluetooth pump reads this same pipe */
		cs->stp = mtk_consys_stp_alloc(cs->dev, cs->btif, cs->btif_clk);
		if (!cs->stp) {
			clk_disable_unprepare(cs->btif_clk);
			return -ENOMEM;
		}
		ret = mtk_consys_wmt_m1(cs->stp, bt);
		/* Back to off here; mtk_consys_bt_start() takes it for as long as the BT
		 * function is open, the way btmtkuart_open() takes its own clock (:430).
		 * The Wi-Fi side never needed BTIF clocked.
		 */
		clk_disable_unprepare(cs->btif_clk);
		if (!ret)
			return i;
		/* each power-on gets a fresh STP link: the deaf MCU's is of no use */
		mtk_consys_stp_free(cs->stp);
		cs->stp = NULL;
		if (i == WMT_POWER_ON_TRIES) {
			dev_err(cs->dev, "wmt: run order failed (%d) on %d power-ons; no Wi-Fi\n",
				ret, i);
			return ret < 0 ? ret : -EIO;
		}
		dev_warn(cs->dev, "wmt: run order failed (%d) on power-on %d of %d; power-cycling\n",
			 ret, i, WMT_POWER_ON_TRIES);
		mtk_consys_power_off(cs);
		msleep(50);
		ret = mtk_consys_power_on(cs);
		if (ret) {
			dev_err(cs->dev, "wmt: power-on %d: %d; no Wi-Fi\n", i + 1, ret);
			return ret;
		}
	}
}

static void mtk_consys_wmt_work(struct work_struct *work)
{
	struct mtk_consys *cs = container_of(work, struct mtk_consys, wmt_work);
	int ret, bt = 0, i;

	i = mtk_consys_wmt_run(cs, &bt);
	if (i < 0)
		return;
	if (i > 1)
		dev_info(cs->dev, "wmt: run order passed on power-on %d\n", i);
	if (bt)
		dev_warn(cs->dev, "wmt: FUNC_ON(BT) failed (%d); Wi-Fi still starts\n",
			 bt);
	ret = mtk_consys_wifi_add(cs);
	if (ret)
		dev_err(cs->dev, "wifi: add: %d\n", ret);
	if (bt_hci) {
		ret = mtk_consys_bt_add(cs);
		if (ret)
			dev_err(cs->dev, "bt: add: %d\n", ret);
	}
}

/*
 * Probe zeroes the firmware window before the first power-on, as the stock
 * driver does (mtk_wcn_consys_hw.c: memset_io(pConnsysEmiStart, 0, gConEmiSize)),
 * because the firmware's control block and dump areas live in it. A bring-up
 * after resume does the same, so the new firmware never reads the old one's.
 */
static int mtk_consys_emi_clear(struct mtk_consys *cs)
{
	void *emi;

	emi = memremap(cs->emi_base, cs->emi_size, MEMREMAP_WC);
	if (!emi)
		return -ENOMEM;
	memset(emi, 0, cs->emi_size);
	memunmap(emi);
	return 0;
}

/* -- system sleep -- */

static bool mtk_consys_adev_bound(struct mtk_consys *cs, struct auxiliary_device **slot)
{
	bool bound;

	mutex_lock(&cs->adev_lock);
	bound = *slot && READ_ONCE((*slot)->dev.driver);
	mutex_unlock(&cs->adev_lock);
	return bound;
}

static const char *mtk_consys_adev_state(bool added, bool bound)
{
	return !added ? "none" : bound ? "bound" : "unbound";
}

/* everything a powered-off chip leaves stale, in mtk_consys_remove()'s order */
static void mtk_consys_stack_down(struct mtk_consys *cs)
{
	/* the Bluetooth side first: its remove unregisters the hci_dev, whose close
	 * stops the pump, and only then may the STP state it reads be freed
	 */
	mtk_consys_bt_del(cs);
	mtk_consys_stp_free(cs->stp);
	cs->stp = NULL;
	mtk_consys_wifi_del(cs);
	mtk_consys_power_off(cs);
}

/*
 * PM_SUSPEND_PREPARE: userspace still runs and runtime PM still works, so the
 * power-off below really cuts the CONN domain, in the driver's own order.
 * Nothing here can refuse the suspend; the notifier returns NOTIFY_DONE whatever
 * happens.
 */
static void mtk_consys_pm_teardown(struct mtk_consys *cs)
{
	bool powered, wmt_up, ran, wifi, wifi_bound, bt, bt_bound;
	ktime_t t0 = ktime_get();

	/*
	 * A bring-up left from the last resume, then the boot run order: each either
	 * never starts or is waited for, so the state read below is settled. A run
	 * order still in progress at the suspend ends first (bounded by its own
	 * timeouts and WMT_POWER_ON_TRIES), and is then torn down like a finished one.
	 */
	cancel_work_sync(&cs->pm_work);
	cancel_work_sync(&cs->wmt_work);

	powered = cs->powered;
	wmt_up = cs->stp;
	ran = READ_ONCE(cs->wmt_ran);
	mutex_lock(&cs->adev_lock);
	wifi = cs->wifi_adev;
	wifi_bound = wifi && READ_ONCE(cs->wifi_adev->dev.driver);
	bt = cs->bt_adev;
	bt_bound = bt && READ_ONCE(cs->bt_adev->dev.driver);
	mutex_unlock(&cs->adev_lock);

	/*
	 * What the bring-up puts back: what was up, after a run order that passed;
	 * else, when the boot run order failed or never ran, the boot path itself.
	 * Without the BTIF window there is no run order and nothing to add.
	 */
	cs->pm_bring_up = powered;
	cs->pm_want_wifi = cs->btif && (wmt_up ? wifi : !!cs->hif);
	cs->pm_want_bt = cs->btif && (wmt_up ? bt : bt_hci);
	cs->pm_bound_wifi = wifi_bound;
	cs->pm_bound_bt = bt_bound;
	cs->wlan_ready = 0;

	mtk_consys_stack_down(cs);
	cs->pm_down = true;
	WRITE_ONCE(cs->wmt_ran, false);
	dev_info(cs->dev, "pm: down for suspend in %lld ms; before it: power %s, run order %s, wifi %s, bt %s; CONSYS now %s\n",
		 ktime_ms_delta(ktime_get(), t0), powered ? "on" : "off",
		 wmt_up ? "passed" : ran ? "failed" : "not run",
		 mtk_consys_adev_state(wifi, wifi_bound), mtk_consys_adev_state(bt, bt_bound),
		 cs->powered ? "STILL POWERED" : "off");
}

/*
 * After PM_POST_SUSPEND: the tail of mtk_consys_probe() and mtk_consys_wmt_work().
 * It runs as a work item, not in the resume callbacks: there genpd refuses a
 * runtime power-off (prepared_count), so the run order's power-cycle retry would
 * not cycle the domain. A failure leaves the chip off and no device added.
 */
static void mtk_consys_pm_work(struct work_struct *work)
{
	struct mtk_consys *cs = container_of(work, struct mtk_consys, pm_work);
	const char *step;
	s64 ready = -1;
	int ret, bt = 0, try = 0;

	step = "EMI window clear";
	ret = mtk_consys_emi_clear(cs);
	if (ret)
		goto fail;
	step = "power-on";
	ret = mtk_consys_power_on(cs);
	if (ret)
		goto fail;
	if (!cs->btif) {
		dev_info(cs->dev, "pm: up after resume in %lld ms: powered, no BTIF window, no run order\n",
			 ktime_ms_delta(ktime_get(), cs->pm_post));
		return;
	}

	step = "run order";
	try = mtk_consys_wmt_run(cs, &bt);
	if (try < 0) {
		ret = try;
		goto fail;
	}
	if (bt)
		dev_warn(cs->dev, "wmt: FUNC_ON(BT) failed (%d); Wi-Fi still starts\n", bt);

	if (cs->pm_want_wifi) {
		/* the driver's probe runs inside the add: RAM code, start-up queries, wlan0 */
		step = "wifi";
		ret = mtk_consys_wifi_add(cs);
		if (!ret && cs->pm_bound_wifi && !mtk_consys_adev_bound(cs, &cs->wifi_adev))
			ret = -ENODEV;	/* the probe failed and cleaned up after itself */
		if (ret)
			goto fail;
	}
	if (cs->pm_want_bt) {
		ret = mtk_consys_bt_add(cs);
		if (!ret && cs->pm_bound_bt && !mtk_consys_adev_bound(cs, &cs->bt_adev))
			ret = -ENODEV;
		if (ret) {
			/* Wi-Fi is up on this chip: keep it, drop the half of the stack that failed */
			mtk_consys_bt_del(cs);
			dev_err(cs->dev, "pm: bluetooth not restored after resume (%d); Wi-Fi kept\n", ret);
		}
	}

	if (cs->wlan_ready)
		ready = ktime_ms_delta(cs->wlan_ready, cs->pm_post);
	dev_info(cs->dev, "pm: up after resume in %lld ms: run order passed on power-on %d of %d, WLAN ready %lld ms after PM_POST_SUSPEND; wifi %s, bt %s\n",
		 ktime_ms_delta(ktime_get(), cs->pm_post), try, WMT_POWER_ON_TRIES, ready,
		 mtk_consys_adev_state(cs->wifi_adev, mtk_consys_adev_bound(cs, &cs->wifi_adev)),
		 mtk_consys_adev_state(cs->bt_adev, mtk_consys_adev_bound(cs, &cs->bt_adev)));
	return;

fail:
	mtk_consys_stack_down(cs);
	dev_err(cs->dev, "pm: bring-up after resume FAILED at %s (%d) after %lld ms; CONSYS powered off, no Wi-Fi or Bluetooth until mtk-consys is rebound\n",
		step, ret, ktime_ms_delta(ktime_get(), cs->pm_post));
}

static int mtk_consys_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct mtk_consys *cs = container_of(nb, struct mtk_consys, pm_nb);

	switch (action) {
	case PM_SUSPEND_PREPARE:
		mtk_consys_pm_teardown(cs);
		break;
	case PM_POST_SUSPEND:
		/* also after a suspend that failed or was aborted past our prepare */
		if (!cs->pm_down)
			break;
		cs->pm_down = false;
		if (!cs->pm_bring_up) {
			dev_info(cs->dev, "pm: resume: CONSYS was off before the suspend; left off\n");
			break;
		}
		cs->pm_post = ktime_get();
		queue_work(system_unbound_wq, &cs->pm_work);
		break;
	}
	return NOTIFY_DONE;
}

static int mtk_consys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reserved_mem *rmem;
	struct device_node *np;
	struct resource *res;
	struct mtk_consys *cs;
	int ret;

	cs = devm_kzalloc(dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	cs->dev = dev;
	mutex_init(&cs->hif_lock);
	mutex_init(&cs->adev_lock);
	platform_set_drvdata(pdev, cs);

	cs->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(cs->base))
		return PTR_ERR(cs->base);
	cs->phys = res->start;

	cs->afe = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(cs->afe))
		return PTR_ERR(cs->afe);

	/* optional third window: the Wi-Fi host interface */
	if (platform_get_resource(pdev, IORESOURCE_MEM, 2)) {
		cs->hif = devm_platform_ioremap_resource(pdev, 2);
		if (IS_ERR(cs->hif))
			return PTR_ERR(cs->hif);
		/* its interrupt, the third (optional: absent means polled) */
		cs->wifi_irq = platform_get_irq_optional(pdev, 2);
		if (cs->wifi_irq == -EPROBE_DEFER)
			return cs->wifi_irq;
	}

	/* optional fourth window: BTIF, for the in-kernel WMT run order (L1) */
	INIT_WORK(&cs->wmt_work, mtk_consys_wmt_work);
	INIT_WORK(&cs->pm_work, mtk_consys_pm_work);
	cs->pm_nb.notifier_call = mtk_consys_pm_notify;
	if (cs->hif && platform_get_resource(pdev, IORESOURCE_MEM, 3)) {
		cs->btif = devm_platform_ioremap_resource(pdev, 3);
		if (IS_ERR(cs->btif))
			return PTR_ERR(cs->btif);
		cs->btif_clk = devm_clk_get(dev, "btif");
		if (IS_ERR(cs->btif_clk))
			return dev_err_probe(dev, PTR_ERR(cs->btif_clk), "btif clock\n");
	}

	cs->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "mediatek,infracfg");
	if (IS_ERR(cs->infracfg))
		return dev_err_probe(dev, PTR_ERR(cs->infracfg), "infracfg\n");

	cs->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(cs->rst))
		return dev_err_probe(dev, PTR_ERR(cs->rst), "reset\n");

	cs->vcn18 = devm_regulator_get(dev, "vcn18");
	if (IS_ERR(cs->vcn18))
		return dev_err_probe(dev, PTR_ERR(cs->vcn18), "vcn18\n");
	cs->vcn28 = devm_regulator_get(dev, "vcn28");
	if (IS_ERR(cs->vcn28))
		return dev_err_probe(dev, PTR_ERR(cs->vcn28), "vcn28\n");
	cs->vcn33 = devm_regulator_get(dev, "vcn33");
	if (IS_ERR(cs->vcn33))
		return dev_err_probe(dev, PTR_ERR(cs->vcn33), "vcn33\n");

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "memory-region\n");
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return dev_err_probe(dev, -EINVAL, "memory-region not reserved\n");
	if (rmem->base & (BIT(CONSYS_EMI_PAGE_SHIFT) - 1))
		return dev_err_probe(dev, -EINVAL,
				     "memory-region %pa not 2 MiB aligned\n",
				     &rmem->base);
	cs->emi_base = rmem->base;
	cs->emi_size = rmem->size;

	ret = mtk_consys_emi_clear(cs);
	if (ret)
		return dev_err_probe(dev, ret, "memory-region map\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = mtk_consys_power_on(cs);
	if (ret)
		return ret;
	if (cs->btif)
		schedule_work(&cs->wmt_work);
	/*
	 * After the boot run order is queued, so a suspend's teardown always finds it
	 * (cancel_work_sync() either stops it before it starts or waits for it). A
	 * kernel without the notifier just keeps the old behaviour across a suspend.
	 */
	ret = register_pm_notifier(&cs->pm_nb);
	if (ret) {
		dev_warn(dev, "pm notifier: %d; Wi-Fi and Bluetooth will not come back after a suspend\n",
			 ret);
		cs->pm_nb.notifier_call = NULL;
	}
	return 0;
}

static void mtk_consys_remove(struct platform_device *pdev)
{
	struct mtk_consys *cs = platform_get_drvdata(pdev);

	/*
	 * The notifier first: unregistering waits for a call in progress, so no
	 * teardown or bring-up can be queued after this. Then the bring-up from the
	 * last resume and the boot run order, then the stack as a suspend takes it
	 * down. Every step is a no-op on what is already down, so an unbind after a
	 * failed bring-up is safe.
	 */
	if (cs->pm_nb.notifier_call)
		unregister_pm_notifier(&cs->pm_nb);
	cancel_work_sync(&cs->pm_work);
	cancel_work_sync(&cs->wmt_work);
	mtk_consys_stack_down(cs);
}

static const struct of_device_id mtk_consys_of_match[] = {
	{ .compatible = "mediatek,mt6771-consys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_consys_of_match);

static struct platform_driver mtk_consys_driver = {
	.probe = mtk_consys_probe,
	.remove = mtk_consys_remove,
	.driver = {
		.name = "mtk-consys",
		.of_match_table = mtk_consys_of_match,
		.dev_groups = mtk_consys_groups,
	},
};
module_platform_driver(mtk_consys_driver);

MODULE_DESCRIPTION("MediaTek CONSYS power-up and chip id (M0)");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(MTK_CONSYS_FW_PKG(WIFI_FW_NAME));
MODULE_FIRMWARE(WIFI_FW_NAME);
