/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2014-2019 MediaTek Inc.
 *
 * Author: Tianping.Fang <tianping.fang@mediatek.com>
 *        Sean Wang <sean.wang@mediatek.com>
 */

#ifndef _LINUX_MFD_MT6397_RTC_H_
#define _LINUX_MFD_MT6397_RTC_H_

#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

#define RTC_BBPU               0x0000
#define RTC_BBPU_PWREN         BIT(0)
#define RTC_BBPU_RESET_AL      BIT(3)
#define RTC_BBPU_RELOAD        BIT(5)
#define RTC_BBPU_CBUSY         BIT(6)
#define RTC_BBPU_AL_STA        BIT(7)
#define RTC_BBPU_KEY           (0x43 << 8)

#define RTC_WRTGR_MT6358       0x003a
#define RTC_WRTGR_MT6397       0x003c
#define RTC_WRTGR_MT6323       RTC_WRTGR_MT6397

#define RTC_IRQ_STA            0x0002
#define RTC_IRQ_STA_AL         BIT(0)
#define RTC_IRQ_STA_LP         BIT(3)

#define RTC_IRQ_EN             0x0004
#define RTC_IRQ_EN_AL          BIT(0)
#define RTC_IRQ_EN_ONESHOT     BIT(2)
#define RTC_IRQ_EN_LP          BIT(3)
#define RTC_IRQ_EN_ONESHOT_AL  (RTC_IRQ_EN_ONESHOT | RTC_IRQ_EN_AL)

#define RTC_AL_MASK            0x0008
#define RTC_AL_MASK_DOW                BIT(4)

#define RTC_TC_SEC             0x000a
#define RTC_TC_MTH_MASK        0x000f
/* Min, Hour, Dom... register offset to RTC_TC_SEC */
#define RTC_OFFSET_SEC         0
#define RTC_OFFSET_MIN         1
#define RTC_OFFSET_HOUR                2
#define RTC_OFFSET_DOM         3
#define RTC_OFFSET_DOW         4
#define RTC_OFFSET_MTH         5
#define RTC_OFFSET_YEAR                6
#define RTC_OFFSET_COUNT       7

#define RTC_AL_SEC             0x0018

/* The high byte of four of the alarms is spare, always-on storage */
#define RTC_AL_HOU             0x001c
#define RTC_AL_DOM             0x001e
#define RTC_AL_DOW             0x0020
#define RTC_AL_MTH             0x0022
#define RTC_SPARE_MASK         GENMASK(15, 8)

#define RTC_AL_SEC_MASK        0x003f
#define RTC_AL_MIN_MASK        0x003f
#define RTC_AL_HOU_MASK        0x001f
#define RTC_AL_DOM_MASK        0x001f
#define RTC_AL_DOW_MASK        0x0007
#define RTC_AL_MTH_MASK        0x000f
#define RTC_AL_YEA_MASK        0x007f

#define RTC_PDN2               0x002e
#define RTC_PDN2_PWRON_ALARM   BIT(4)

/*
 * SPAR0 [15:8]: a pattern our set_time writes last, so a clock reads valid only
 * once it was set. No firmware or driver uses that byte, and a loss of the
 * RTC's supply clears it (the firmware's time-reset wipe writes SPAR0 = 0).
 */
#define RTC_SPAR0              0x0030
#define RTC_SPAR0_LC_MASK      0xff00
#define RTC_SPAR0_LC_VALID     0xa500

#define MTK_RTC_POLL_DELAY_US  10
#define MTK_RTC_POLL_TIMEOUT   (jiffies_to_usecs(HZ))

/*
 * MT6685 (an SPMI clock IC): the RTC registers sit behind a top block whose
 * clock-gate and interrupt registers are byte wide. Offsets from the cros
 * include/linux/mfd/mt6685/registers.h; bits from its
 * include/linux/mfd/mt6685/rtc.h.
 */
#define MT6685_SCK_TOP_CKPDN_CON0_L_SET	0x0515
#define MT6685_SCK_TOP_CKPDN_CON0_L_CLR	0x0516
#define MT6685_RG_RTC_MCLK_PDN		BIT(4)
#define MT6685_RG_RTC_32K_CK_PDN	BIT(5)
#define MT6685_SCK_TOP_INT_CON0		0x0528
#define MT6685_RG_INT_EN_RTC		BIT(0)
#define MT6685_SCK_TOP_INT_STATUS0	0x0534
#define MT6685_INT_STATUS_RTC		BIT(0)

struct mtk_rtc_data {
	u32                     wrtgr;
	bool                    valid_mark;	/* SPAR0 [15:8] carries RTC_SPAR0_LC_VALID */
	bool                    spmi;		/* MT6685: behind an SPMI top block */
};

struct mt6397_rtc {
	struct rtc_device       *rtc_dev;

	/* Protect register access from multiple tasks */
	struct mutex            lock;
	struct regmap           *regmap;
	/* SPMI only: the parent's byte-wide regmap, for the top block */
	struct regmap           *top;
	int                     irq;
	u32                     addr_base;
	const struct mtk_rtc_data *data;
};

#endif /* _LINUX_MFD_MT6397_RTC_H_ */
