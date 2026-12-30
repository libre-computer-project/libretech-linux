// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson GXL Internal PHY Driver
 *
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 * Copyright (C) 2016 BayLibre, SAS. All rights reserved.
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 */
#include <linux/kernel.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/pm_wakeirq.h>
#include <linux/mii.h>
#include <linux/ethtool.h>
#include <linux/phy.h>
#include <linux/netdevice.h>
#include <linux/bitfield.h>
#include <linux/smscphy.h>
#include <linux/net/phy/meson-gxl.h>

#define ANEG_ADV	4
#define TSTCNTL		20
#define  TSTCNTL_READ		BIT(15)
#define  TSTCNTL_WRITE		BIT(14)
#define  TSTCNTL_REG_BANK_SEL	GENMASK(12, 11)
#define  TSTCNTL_TEST_MODE	BIT(10)
#define  TSTCNTL_READ_ADDRESS	GENMASK(9, 5)
#define  TSTCNTL_WRITE_ADDRESS	GENMASK(4, 0)
#define TSTREAD1	21
#define TSTWRITE	23

#define PHY_INT_SRC	29 // 0x1D
#define PHY_INT_MASK	30 // 0x1E
#define PHY_INT_WOL			GENMASK(11,9)
#define PHY_INT_WOL_MP			BIT(11)
#define PHY_INT_ENERGYON		BIT(7)
#define PHY_INT_ANEG_COMP		BIT(6)
#define PHY_INT_REMOTE_FAULT		BIT(5)
#define PHY_INT_LINK_DOWN		BIT(4)
#define PHY_INT_ANEG_LP_ACK		BIT(3)
#define PHY_INT_PARALLEL_DET_FAULT	BIT(2)
#define PHY_INT_ANEG_PAGE		BIT(1)
#define PHY_INT_DEFAULT	(PHY_INT_ANEG_COMP | PHY_INT_LINK_DOWN | PHY_INT_ENERGYON)

#define BANK_ANALOG_DSP		0
#define BANK_WOL		1
#define BANK_BIST		3

/*
 * Analog/DSP registers.
 * ADC_SAMPLE reads the latest receiver sample, 6 bits, two's complement (as the
 * Amlogic BSP's am_net_adc_show() reads it). At 100BASE-TX the samples fall in
 * three groups, the MLT-3 levels: measured -24..-14, -8..8 and 14..25 with
 * nothing between, so a sample below ADC_INNER_MAX in size is the zero level.
 */
#define ADC_SAMPLE	0x10
#define  ADC_SAMPLE_MASK	GENMASK(5, 0)
#define  ADC_INNER_MAX		11
#define ADC_SAMPLES	256

/* WOL Registers */
#define LPI_STATUS	0xc
#define  LPI_STATUS_RSV12	BIT(12)

/* BIST Registers */
#define FR_PLL_CONTROL	0x1b
#define FR_PLL_DIV0	0x1c
#define FR_PLL_DIV1	0x1d

static int meson_gxl_open_banks(struct phy_device *phydev)
{
	int ret;

	/* Enable Analog and DSP register Bank access by
	 * toggling TSTCNTL_TEST_MODE bit in the TSTCNTL register
	 */
	ret = phy_write(phydev, TSTCNTL, 0);
	if (ret)
		return ret;
	ret = phy_write(phydev, TSTCNTL, TSTCNTL_TEST_MODE);
	if (ret)
		return ret;
	ret = phy_write(phydev, TSTCNTL, 0);
	if (ret)
		return ret;
	return phy_write(phydev, TSTCNTL, TSTCNTL_TEST_MODE);
}

static void meson_gxl_close_banks(struct phy_device *phydev)
{
	phy_write(phydev, TSTCNTL, 0);
}

static int meson_gxl_read_reg(struct phy_device *phydev,
			      unsigned int bank, unsigned int reg)
{
	int ret;

	ret = meson_gxl_open_banks(phydev);
	if (ret)
		goto out;

	ret = phy_write(phydev, TSTCNTL, TSTCNTL_READ |
			FIELD_PREP(TSTCNTL_REG_BANK_SEL, bank) |
			TSTCNTL_TEST_MODE |
			FIELD_PREP(TSTCNTL_READ_ADDRESS, reg));
	if (ret)
		goto out;

	ret = phy_read(phydev, TSTREAD1);
out:
	/* Close the bank access on our way out */
	meson_gxl_close_banks(phydev);
	return ret;
}

static int meson_gxl_write_reg(struct phy_device *phydev,
			       unsigned int bank, unsigned int reg,
			       uint16_t value)
{
	int ret;

	ret = meson_gxl_open_banks(phydev);
	if (ret)
		goto out;

	ret = phy_write(phydev, TSTWRITE, value);
	if (ret)
		goto out;

	ret = phy_write(phydev, TSTCNTL, TSTCNTL_WRITE |
			FIELD_PREP(TSTCNTL_REG_BANK_SEL, bank) |
			TSTCNTL_TEST_MODE |
			FIELD_PREP(TSTCNTL_WRITE_ADDRESS, reg));

out:
	/* Close the bank access on our way out */
	meson_gxl_close_banks(phydev);
	return ret;
}

struct meson_gxl_priv {
	/*
	 * Wake-on-LAN: the arm set_wol was given, whether this suspend wrote
	 * it to the PHY, the link interrupts that arm masked, and whether the
	 * PHY's interrupt is attached as its wake IRQ.
	 */
	u32 wolopts;
	bool wol_armed;
	u16 int_masked;
	bool wake_irq_attached;

	/* Re-runs the state machine while a negotiation may end unannounced */
	struct delayed_work aneg_recheck;
	struct phy_device *phydev;
};

static void meson_gxl_wol_clear_irq(void *data)
{
	dev_pm_clear_wake_irq(data);
}

static void meson_gxl_aneg_recheck_work(struct work_struct *work)
{
	struct meson_gxl_priv *priv =
		container_of(work, struct meson_gxl_priv, aneg_recheck.work);

	if (phy_is_started(priv->phydev))
		phy_trigger_machine(priv->phydev);
}

static void meson_gxl_aneg_recheck_cancel(void *data)
{
	struct meson_gxl_priv *priv = data;

	cancel_delayed_work_sync(&priv->aneg_recheck);
}

/*
 * The PHY can finish autonegotiation, link up, without latching
 * ANEG_COMP: INT_SRC then holds only the page-exchange bits, which are
 * not interrupt sources, and no interrupt ever reports the link (about 1
 * deep resume in 100 on the CC-V2). While the link is down with a
 * partner on the wire (ENERGYON), and the link is interrupt-driven,
 * look again in a second. With no cable there is no energy and no
 * polling; plugging one in raises ENERGYON, which runs this.
 */
static void meson_gxl_aneg_recheck_arm(struct phy_device *phydev)
{
	struct meson_gxl_priv *priv = phydev->priv;
	int mode;

	if (!phy_interrupt_is_valid(phydev) || phydev->autoneg != AUTONEG_ENABLE ||
	    phydev->link)
		return;

	mode = phy_read(phydev, MII_LAN83C185_CTRL_STATUS);
	if (mode < 0 || !(mode & MII_LAN83C185_ENERGYON))
		return;

	mod_delayed_work(system_power_efficient_wq, &priv->aneg_recheck, HZ);
}

static int meson_gxl_probe(struct phy_device *phydev)
{
	struct device *dev = &phydev->mdio.dev;
	struct meson_gxl_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	phydev->priv = priv;
	priv->phydev = phydev;
	INIT_DELAYED_WORK(&priv->aneg_recheck, meson_gxl_aneg_recheck_work);
	ret = devm_add_action_or_reset(dev, meson_gxl_aneg_recheck_cancel, priv);
	if (ret)
		return ret;

	/* set_wol attaches the wake IRQ; detach whatever is attached at unbind */
	ret = devm_add_action_or_reset(dev, meson_gxl_wol_clear_irq, dev);
	if (ret)
		return ret;

	/*
	 * A PHY with its interrupt wired can wake the system (the magic-packet
	 * match raises it). Say so at probe, so set_wol works before the
	 * first attach and the boot key wol_wake (WoL policy P2), applied at
	 * that attach, finds a PHY that can wake.
	 */
	if (phy_interrupt_is_valid(phydev))
		device_set_wakeup_capable(dev, true);

	return 0;
}

/*
 * The magic-packet match on @mac and its interrupt: the PHY's WoL arm. Only
 * the match may interrupt the sleep, so the link interrupts are masked and
 * kept for the disarm.
 */
static int meson_gxl_wol_arm(struct phy_device *phydev, const u8 *mac)
{
	struct meson_gxl_priv *priv = phydev->priv;
	int mask, ret;

	priv->int_masked = 0;
	ret = meson_gxl_write_reg(phydev, BANK_WOL, 0, mac[5] | mac[4] << 8);
	if (ret)
		return ret;
	ret = meson_gxl_write_reg(phydev, BANK_WOL, 1, mac[3] | mac[2] << 8);
	if (ret)
		return ret;
	ret = meson_gxl_write_reg(phydev, BANK_WOL, 2, mac[1] | mac[0] << 8);
	if (ret)
		return ret;
	ret = meson_gxl_write_reg(phydev, BANK_WOL, 3, 0x9);
	if (ret)
		return ret;

	mask = phy_read(phydev, PHY_INT_MASK);
	if (mask < 0)
		return mask;
	priv->int_masked = mask & PHY_INT_DEFAULT;

	return phy_write(phydev, PHY_INT_MASK,
			 (mask & ~PHY_INT_DEFAULT) | PHY_INT_WOL);
}

/* Stop matching, and give back the link interrupts the arm masked. */
static int meson_gxl_wol_disarm(struct phy_device *phydev)
{
	struct meson_gxl_priv *priv = phydev->priv;

	return phy_modify(phydev, PHY_INT_MASK, PHY_INT_WOL, priv->int_masked);
}

static int meson_gxl_config_init(struct phy_device *phydev)
{
	int ret;

	/* Enable fractional PLL */
	ret = meson_gxl_write_reg(phydev, BANK_BIST, FR_PLL_CONTROL, 0x5);
	if (ret)
		return ret;

	/* Program fraction FR_PLL_DIV1 */
	ret = meson_gxl_write_reg(phydev, BANK_BIST, FR_PLL_DIV1, 0x029a);
	if (ret)
		return ret;

	/* Program fraction FR_PLL_DIV1 */
	return meson_gxl_write_reg(phydev, BANK_BIST, FR_PLL_DIV0, 0xaaaa);
}

/* The arm is the stored wolopts; the PHY's power/wakeup can only veto it. */
static void meson_gxl_get_wol(struct phy_device *phydev, struct ethtool_wolinfo *wol)
{
	struct meson_gxl_priv *priv = phydev->priv;

	if (!device_can_wakeup(&phydev->mdio.dev)) {
		wol->supported = 0;
		return;
	}

	wol->supported = WAKE_MAGIC;
	wol->wolopts = priv->wolopts;
}

/*
 * Store the arm; nothing is written to the PHY until suspend or power-off,
 * which read the station address then. So the arm needs no attached
 * interface, survives the soft reset of every attach (an interface down/up,
 * WoL policy A2) without being re-made there, and follows a later address
 * change.
 *
 * A magic-packet match raises the PHY's own interrupt (GIC SPI 9 on GXL),
 * which the GIC masks on suspend unless it is a wake source. It is attached
 * as the PHY's wake IRQ while an arm is stored, so the PM core marks it only
 * when the PHY's power/wakeup allows: a "disabled" there vetoes the wake,
 * and an "enabled" with nothing stored arms nothing.
 */
static int meson_gxl_set_wol(struct phy_device *phydev, struct ethtool_wolinfo *wol)
{
	struct meson_gxl_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;

	if (!device_can_wakeup(dev))
		return -EOPNOTSUPP;

	if (wol->wolopts & ~WAKE_MAGIC)
		return -EOPNOTSUPP;

	if (wol->wolopts && !priv->wake_irq_attached) {
		int ret = dev_pm_set_wake_irq(dev, phydev->irq);

		if (ret)
			return ret;
		priv->wake_irq_attached = true;
	} else if (!wol->wolopts && priv->wake_irq_attached) {
		dev_pm_clear_wake_irq(dev);
		priv->wake_irq_attached = false;
	}

	/*
	 * The PHY's own power/wakeup follows the arm (WoL policy A1): phylib
	 * reports a sleep arm only for a PHY that may wake the system, and the
	 * SC watches the Ethernet lines only when the kernel confirms it (F1).
	 */
	priv->wolopts = wol->wolopts;
	device_set_wakeup_enable(dev, !!wol->wolopts);

	return 0;
}

static int meson_gxl_phy_suspend(struct phy_device *phydev)
{
	struct meson_gxl_priv *priv = phydev->priv;
	const u8 *mac = phydev->attached_dev ?
			phydev->attached_dev->dev_addr : NULL;
	int ret;

	cancel_delayed_work_sync(&priv->aneg_recheck);

	/* phylib calls this once per stop and again on detach: arm once. */
	if (priv->wol_armed)
		return 0;

	if (!priv->wolopts || !mac)
		return genphy_suspend(phydev);

	if (!device_may_wakeup(&phydev->mdio.dev)) {
		phydev_info(phydev, "wake-on-LAN not armed: power/wakeup is disabled\n");
		return genphy_suspend(phydev);
	}

	/* The address is read at suspend so a later MAC change is matched. */
	ret = meson_gxl_wol_arm(phydev, mac);
	if (ret) {
		phydev_warn(phydev, "wake-on-LAN not armed: %pe\n", ERR_PTR(ret));
		meson_gxl_wol_disarm(phydev);
		return genphy_suspend(phydev);
	}

	priv->wol_armed = true;
	phydev_info(phydev, "wake-on-LAN armed: magic packet\n");
	return 0;
}

static int meson_gxl_phy_resume(struct phy_device *phydev)
{
	struct meson_gxl_priv *priv = phydev->priv;
	int ret;

	if (priv->wol_armed) {
		priv->wol_armed = false;
		ret = meson_gxl_wol_disarm(phydev);
		if (ret)
			return ret;
	}

	/*
	 * Clear the power-down on every resume, the WoL arm or not. A resume
	 * cannot assume the matching suspend kept the PHY powered: an interrupt
	 * that lands while phylib still holds the PHY HALTED (an autoneg
	 * finishing inside the system resume) runs the state machine, and
	 * HALTED means phy_suspend(). If that pass did not arm it
	 * took genphy_suspend() and set BMCR_PDOWN, and a WoL-branch resume
	 * that skipped genphy_resume() left the PHY powered down: no link and
	 * no error until the interface is re-initialised. genphy_resume() only
	 * clears BMCR_PDOWN, so on a PHY that stayed up it changes nothing.
	 */
	ret = genphy_resume(phydev);
	pr_debug("%s: genphy_resume %d\n", __func__, ret);
	if (ret)
		return ret;

	ret = meson_gxl_config_init(phydev);
	if (ret) return ret;

	return 0;
}

/* This function is provided to cope with the possible failures of this phy
 * during aneg process. When aneg fails, the PHY reports that aneg is done
 * but the value found in MII_LPA is wrong:
 *  - Early failures: MII_LPA is just 0x0001. if MII_EXPANSION reports that
 *    the link partner (LP) supports aneg but the LP never acked our base
 *    code word, it is likely that we never sent it to begin with.
 *  - Late failures: MII_LPA is filled with a value which seems to make sense
 *    but it actually is not what the LP is advertising. It seems that we
 *    can detect this using a magic bit in the WOL bank (reg 12 - bit 12).
 *    If this particular bit is not set when aneg is reported being done,
 *    it means MII_LPA is likely to be wrong.
 *
 * In both case, forcing a restart of the aneg process solve the problem.
 * When this failure happens, the first retry is usually successful but,
 * in some cases, it may take up to 6 retries to get a decent result
 */
static int meson_gxl_read_status(struct phy_device *phydev)
{
	int ret, wol, lpa, exp;

	if (phydev->autoneg == AUTONEG_ENABLE) {
		ret = genphy_aneg_done(phydev);
		if (ret < 0)
			return ret;
		else if (!ret)
			goto read_status_continue;

		/* Aneg is done, let's check everything is fine */
		wol = meson_gxl_read_reg(phydev, BANK_WOL, LPI_STATUS);
		if (wol < 0)
			return wol;

		lpa = phy_read(phydev, MII_LPA);
		if (lpa < 0)
			return lpa;

		exp = phy_read(phydev, MII_EXPANSION);
		if (exp < 0)
			return exp;

		if (!(wol & LPI_STATUS_RSV12) ||
		    ((exp & EXPANSION_NWAY) && !(lpa & LPA_LPACK))) {
			/* Looks like aneg failed after all */
			phydev_dbg(phydev, "LPA corruption - aneg restart\n");
			ret = genphy_restart_aneg(phydev);
			if (!ret)
				meson_gxl_aneg_recheck_arm(phydev);
			return ret;
		} else {
			phydev->autoneg_complete = 1;
		}
	}

read_status_continue:
	ret = genphy_read_status(phydev);
	if (!ret)
		meson_gxl_aneg_recheck_arm(phydev);
	return ret;
}

/* Receive signal at 100BASE-TX, in hundredths of an ADC step */
static const char * const meson_gxl_phy_stats[] = {
	"phy_rx_level_x100",	/* mean size of the outer levels */
	"phy_rx_noise_x100",	/* rms distance from the nearest level */
};

static int meson_gxl_get_sset_count(struct phy_device *phydev)
{
	return ARRAY_SIZE(meson_gxl_phy_stats);
}

static void meson_gxl_get_strings(struct phy_device *phydev, u8 *data)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(meson_gxl_phy_stats); i++)
		ethtool_puts(&data, meson_gxl_phy_stats[i]);
}

/*
 * Sample the receiver. Only the bank access registers are written, and the link
 * is not disturbed. phydev->lock is held, so a link status read, which uses the
 * banks too, cannot run between the accesses.
 */
static int meson_gxl_rx_signal(struct phy_device *phydev, u32 *level, u32 *noise)
{
	s8 sample[ADC_SAMPLES];
	u32 sum = 0, outer = 0, sq = 0;
	int i, ret, size, d;

	ret = meson_gxl_open_banks(phydev);
	if (ret)
		goto out;

	for (i = 0; i < ADC_SAMPLES; i++) {
		ret = phy_write(phydev, TSTCNTL, TSTCNTL_READ |
				FIELD_PREP(TSTCNTL_REG_BANK_SEL, BANK_ANALOG_DSP) |
				TSTCNTL_TEST_MODE |
				FIELD_PREP(TSTCNTL_READ_ADDRESS, ADC_SAMPLE));
		if (ret)
			goto out;

		ret = phy_read(phydev, TSTREAD1);
		if (ret < 0)
			goto out;

		sample[i] = sign_extend32(FIELD_GET(ADC_SAMPLE_MASK, ret), 5);
		size = abs(sample[i]);
		if (size >= ADC_INNER_MAX) {
			sum += size;
			outer++;
		}
	}
	ret = outer ? 0 : -ENODATA;
out:
	meson_gxl_close_banks(phydev);
	if (ret)
		return ret;

	*level = DIV_ROUND_CLOSEST(sum * 100, outer);
	for (i = 0; i < ADC_SAMPLES; i++) {
		size = abs(sample[i]);
		d = size * 100 - (size >= ADC_INNER_MAX ? (int)*level : 0);
		sq += d * d;
	}
	*noise = int_sqrt(sq / ADC_SAMPLES);

	return 0;
}

static void meson_gxl_get_stats(struct phy_device *phydev,
				struct ethtool_stats *stats, u64 *data)
{
	u32 level, noise;

	data[0] = U64_MAX;
	data[1] = U64_MAX;
	if (!phydev->link || phydev->speed != SPEED_100)
		return;

	if (meson_gxl_rx_signal(phydev, &level, &noise))
		return;

	data[0] = level;
	data[1] = noise;
}

irqreturn_t meson_gxl_phy_handle_interrupt(struct phy_device *phydev)
{
	int irq_status;

	irq_status = phy_read(phydev, PHY_INT_SRC);
	pr_debug("%s: interrupt source %x\n", __func__, irq_status);
	if (irq_status < 0) {
		if (irq_status != -ENODEV)
			phy_error(phydev);

		return IRQ_NONE;
	}

	if (!(irq_status & PHY_INT_DEFAULT)){
		pr_debug("%s: ignoring non-default interrupts\n", __func__);
		return IRQ_NONE;
	}

	if (phydev->autoneg == AUTONEG_ENABLE){
		pr_debug("%s: interrupt during aneg\n", __func__);
		if (irq_status == PHY_INT_LINK_DOWN){
			pr_debug("%s: ignoring link down interrupt while aneg\n", __func__);
			return IRQ_HANDLED;
		}
	}

	if (irq_status & PHY_INT_WOL){
		pr_debug("%s: ignoring wol interrupt\n", __func__);
		return IRQ_HANDLED;
	}

	phy_trigger_machine(phydev);

	return IRQ_HANDLED;
}

EXPORT_SYMBOL_GPL(meson_gxl_phy_handle_interrupt);

static struct phy_driver meson_gxl_phy[] = {
	{
		PHY_ID_MATCH_EXACT(0x01814400),
		.name		= "Meson GXL Internal PHY",
		/* PHY_BASIC_FEATURES */
		.flags		= PHY_IS_INTERNAL | PHY_ALWAYS_CALL_SUSPEND,
		.probe		= meson_gxl_probe,
		.soft_reset	= genphy_soft_reset,
		.config_init	= meson_gxl_config_init,
		.read_status	= meson_gxl_read_status,
		.config_intr	= smsc_phy_config_intr,
		.handle_interrupt = meson_gxl_phy_handle_interrupt,
		.suspend	= meson_gxl_phy_suspend,
		.resume		= meson_gxl_phy_resume,
		.read_mmd	= genphy_read_mmd_unsupported,
		.write_mmd	= genphy_write_mmd_unsupported,
		.get_wol	= meson_gxl_get_wol,
		.set_wol	= meson_gxl_set_wol,
		.get_sset_count	= meson_gxl_get_sset_count,
		.get_strings	= meson_gxl_get_strings,
		.get_stats	= meson_gxl_get_stats,
	}, {
		PHY_ID_MATCH_EXACT(0x01803301),
		.name		= "Meson G12A Internal PHY",
		/* PHY_BASIC_FEATURES */
		.flags		= PHY_IS_INTERNAL,
		.probe		= smsc_phy_probe,
		.config_init	= smsc_phy_config_init,
		.soft_reset	= genphy_soft_reset,
		.read_status	= lan87xx_read_status,
		.config_intr	= smsc_phy_config_intr,
		.handle_interrupt = smsc_phy_handle_interrupt,

		.get_tunable	= smsc_phy_get_tunable,
		.set_tunable	= smsc_phy_set_tunable,

		.suspend	= genphy_suspend,
		.resume		= genphy_resume,
		.read_mmd	= genphy_read_mmd_unsupported,
		.write_mmd	= genphy_write_mmd_unsupported,
	},
};

static const struct mdio_device_id __maybe_unused meson_gxl_tbl[] = {
	{ PHY_ID_MATCH_VENDOR(0x01814400) },
	{ PHY_ID_MATCH_VENDOR(0x01803301) },
	{ }
};

module_phy_driver(meson_gxl_phy);

MODULE_DEVICE_TABLE(mdio, meson_gxl_tbl);

MODULE_DESCRIPTION("Amlogic Meson GXL Internal PHY driver");
MODULE_AUTHOR("Baoqi wang");
MODULE_AUTHOR("Neil Armstrong <narmstrong@baylibre.com>");
MODULE_AUTHOR("Jerome Brunet <jbrunet@baylibre.com>");
MODULE_LICENSE("GPL");
