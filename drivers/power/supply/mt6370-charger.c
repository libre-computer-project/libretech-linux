// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2022 Richtek Technology Corp.
 *
 * Author: ChiaEn Wu <chiaen_wu@richtek.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/linear_range.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#define MT6370_REG_CHG_CTRL1		0x111
#define MT6370_REG_CHG_CTRL2		0x112
#define MT6370_REG_CHG_CTRL3		0x113
#define MT6370_REG_CHG_CTRL4		0x114
#define MT6370_REG_CHG_CTRL5		0x115
#define MT6370_REG_CHG_CTRL6		0x116
#define MT6370_REG_CHG_CTRL7		0x117
#define MT6370_REG_CHG_CTRL8		0x118
#define MT6370_REG_CHG_CTRL9		0x119
#define MT6370_REG_CHG_CTRL10		0x11A
#define MT6370_REG_DEVICE_TYPE		0x122
#define MT6370_REG_USB_STATUS1		0x127
#define MT6370_REG_CHG_STAT		0x14A
#define MT6370_REG_FLED_EN		0x17E
#define MT6370_REG_CHG_STAT1		0X1D0
#define MT6370_REG_OVPCTRL_STAT		0x1D8

/*
 * The charge watchdog, which the stock driver reaches for by number rather than
 * by name: reg 0x1D bit 7 enables it, and a bare read of reg 0x4A kicks it
 * (read from the stock driver
 * -- probe's clear at 0x85f9204-0x85f9214, plug_in's set at
 * 0x85f9ef4-0x85f9f04, plug_out's clear at 0x85fa084-0x85fa094, and
 * mt6370_kick_wdt's read at 0x85fa650-0x85fa658, all in the F3's own boot_a
 * kernel). This driver numbers the same registers 0x100 higher, which is why
 * MT6370_REG_CHG_STAT is already 0x14A -- the register whose read is the kick.
 */
#define MT6370_REG_CHG_WDT		0x11D

#define MT6370_CHG_WDT_KICK_MS		1000

/*
 * How often the cold charge check re-reads the battery while a source is
 * attached. It is the interval the battery's own thermal zone already polls at
 * (arch/arm64/boot/dts/mediatek/mt8183-umidigi-f3.dts:174-175), because it is
 * the same reading: a faster poll here would only sample the same ADC harder.
 */
#define MT6370_CHG_COLD_POLL_MS		5000

/*
 * The charge safety timer, the other register the stock driver reaches for by
 * number rather than by name: reg 0x1C bits 7:5 carry the charge-time limit and
 * bit 1 arms it (read from the stock driver
 * -- the DT value parsed at 0x85f892c-0x85f8944, the ladder at
 * 0x85f8fe4-0x85f9050, the code written lsl #5 with mask 0xE0 at
 * 0x85f9070-0x85f9080, and probe's enable at 0x85f91b8-0x85f91c8).
 */
#define MT6370_REG_CHG_SAFE_TIMER	0x11C

#define MT6370_VOBST_MASK		GENMASK(7, 2)
#define MT6370_HZ_MASK			BIT(2)
#define MT6370_OTG_PIN_EN_MASK		BIT(1)
#define MT6370_OPA_MODE_MASK		BIT(0)
#define MT6370_OTG_OC_MASK		GENMASK(2, 0)

#define MT6370_MIVR_IBUS_TH_100_mA	100000
#define MT6370_ADC_CHAN_VBUSDIV5	0
#define MT6370_ADC_CHAN_IBUS		5
#define MT6370_ADC_CHAN_TEMP_JC		8
#define MT6370_ADC_CHAN_MAX		9

enum mt6370_chg_reg_field {
	/* MT6370_REG_CHG_CTRL2 */
	F_IINLMTSEL, F_CFO_EN, F_CHG_EN,
	/* MT6370_REG_CHG_CTRL3 */
	F_IAICR, F_AICR_EN, F_ILIM_EN,
	/* MT6370_REG_CHG_CTRL4 */
	F_VOREG,
	/* MT6370_REG_CHG_CTRL6 */
	F_VMIVR,
	/* MT6370_REG_CHG_CTRL7 */
	F_ICHG,
	/* MT6370_REG_CHG_CTRL8 */
	F_IPREC,
	/* MT6370_REG_CHG_CTRL9 */
	F_IEOC,
	/* MT6370_REG_DEVICE_TYPE */
	F_USBCHGEN,
	/* MT6370_REG_USB_STATUS1 */
	F_USB_STAT, F_CHGDET,
	/* MT6370_REG_CHG_STAT */
	F_CHG_STAT, F_BOOST_STAT, F_VBAT_LVL,
	/* MT6370_REG_FLED_EN */
	F_FL_STROBE,
	/* MT6370_REG_CHG_STAT1 */
	F_CHG_TREG_STAT, F_CHG_MIVR_STAT,
	/* MT6370_REG_OVPCTRL_STAT */
	F_UVP_D_STAT, F_OVP_STAT,
	/* MT6370_REG_CHG_WDT */
	F_WDT_EN,
	/* MT6370_REG_CHG_SAFE_TIMER */
	F_SAFE_TIMER_TMRSEL, F_SAFE_TIMER_EN,
	F_MAX
};

enum mt6370_irq {
	MT6370_IRQ_ATTACH_I = 0,
	MT6370_IRQ_UVP_D_EVT,
	MT6370_IRQ_MIVR,
	MT6370_IRQ_MAX
};

struct mt6370_priv {
	struct device *dev;
	struct iio_channel *iio_adcs;
	struct mutex attach_lock;
	/*
	 * Over the cooling state, the user's CONSTANT_CHARGE_CURRENT ask and
	 * every write of F_ICHG/F_CHG_EN. Without it the thermal core's
	 * set_cur_state(2) and a sysfs current write interleave: the sysfs
	 * caller can pass the OFF test and then write CHG_EN=1 after the
	 * thermal caller wrote CHG_EN=0, and get_cur_state reports the stored
	 * state the chip never got, which is what gov_step_wise.c:104 compares
	 * before skipping a later set. Held by both writers, never nested.
	 */
	struct mutex thermal_lock;
	struct power_supply *psy;
	struct regmap *regmap;
	struct regmap_field *rmap_fields[F_MAX];
	struct regulator_dev *rdev;
	struct workqueue_struct *wq;
	struct work_struct bc12_work;
	struct delayed_work mivr_dwork;
	/*
	 * The cold half of the charge policy, decided by this driver because the
	 * thermal core cannot express it: a trip fires above its threshold, so
	 * there is no below-trip to hang a cold stop on, and
	 *
	 * the vendor does the same thing in its charging
	 * manager -- the numbers sit in the "SwitchCharging" charger node
	 * (f3-boot-mt6771.dts:4196-4198) and the chip is told nothing about
	 * temperature. cold_tz is the zone named by the charger node's
	 * thermal-zone property; battery_cold mirrors what the last check
	 * decided, so write_ichg and get_cur_state see one answer, not a race.
	 */
	struct thermal_zone_device *cold_tz;
	int cold_temp_mc;
	int cold_hyst_mc;
	bool battery_cold;
	struct delayed_work cold_dwork;
	/*
	 * The watchdog is a read-to-clear timer, so it needs a reader while
	 * charging: see mt6370_chg_wdt_kick_work_func(). wdt_on mirrors the
	 * enable bit so the loop knows whether it still has a job, and is only
	 * written by mt6370_chg_set_wdt().
	 */
	struct delayed_work wdt_kick_dwork;
	bool wdt_on;
	unsigned int irq_nums[MT6370_IRQ_MAX];
	int attach;
	int psy_usb_type;
	bool pwr_rdy;
	/*
	 * The charge current the monitored battery asked for, or the 900 mA
	 * mt6370_chg_init_setting() wrote with no such node; what the user last
	 * wrote to CONSTANT_CHARGE_CURRENT; the charge voltage the battery asked
	 * for, which is the ceiling a CONSTANT_CHARGE_VOLTAGE write may not pass
	 * (0 when no node named one); and the thermal state the cooling device of
	 * mt6370_chg_init_cooling() left them in. priv->cdev is NULL on a board
	 * whose charger node has no #cooling-cells, and then nothing here caps
	 * anything.
	 */
	unsigned int battery_ichg_ua;
	unsigned int battery_cv_uv;
	unsigned int user_ichg_ua;
	unsigned int cooling_state;
	/*
	 * The monitored battery asked for less charge current than F_ICHG can
	 * encode. mt6370_chg_write_ichg() treats it like the OFF state, so no
	 * later cooling change or user write turns charging back on.
	 */
	bool ichg_below_floor;
	struct thermal_cooling_device *cdev;
	/*
	 * CHARGE_BEHAVIOUR inhibit-charge: charging is off while set, on the same
	 * footing as the cold and hot stops. Written under thermal_lock.
	 */
	bool inhibit;
	/*
	 * CHARGE_BEHAVIOUR force-discharge: CHG_CTRL1 HZ is set and the system
	 * runs from the battery. inhibit is set with it. Under thermal_lock.
	 */
	bool discharge;
	/*
	 * Safety-timer restarts spent since the input was last plugged in,
	 * under thermal_lock; see mt6370_chg_tmr_handler().
	 */
	unsigned int tmr_restarts;
};

enum mt6370_usb_status {
	MT6370_USB_STAT_NO_VBUS = 0,
	MT6370_USB_STAT_VBUS_FLOW_IS_UNDER_GOING,
	MT6370_USB_STAT_SDP,
	MT6370_USB_STAT_SDP_NSTD,
	MT6370_USB_STAT_DCP,
	MT6370_USB_STAT_CDP,
	MT6370_USB_STAT_MAX
};

struct mt6370_chg_field {
	const char *name;
	const struct linear_range *range;
	struct reg_field field;
};

enum {
	MT6370_RANGE_F_IAICR = 0,
	MT6370_RANGE_F_VOREG,
	MT6370_RANGE_F_VMIVR,
	MT6370_RANGE_F_ICHG,
	MT6370_RANGE_F_IPREC,
	MT6370_RANGE_F_IEOC,
	MT6370_RANGE_F_MAX
};

static const struct linear_range mt6370_chg_ranges[MT6370_RANGE_F_MAX] = {
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IAICR, 100000, 0x0, 0x3F, 50000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_VOREG, 3900000, 0x0, 0x51, 10000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_VMIVR, 3900000, 0x0, 0x5F, 100000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_ICHG, 900000, 0x08, 0x31, 100000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IPREC, 100000, 0x0, 0x0F, 50000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IEOC, 100000, 0x0, 0x0F, 50000),
};

#define MT6370_CHG_FIELD(_fd, _reg, _lsb, _msb)				\
[_fd] = {								\
	.name = #_fd,							\
	.range = NULL,							\
	.field = REG_FIELD(_reg, _lsb, _msb),				\
}

#define MT6370_CHG_FIELD_RANGE(_fd, _reg, _lsb, _msb)			\
[_fd] = {								\
	.name = #_fd,							\
	.range = &mt6370_chg_ranges[MT6370_RANGE_##_fd],		\
	.field = REG_FIELD(_reg, _lsb, _msb),				\
}

static const struct mt6370_chg_field mt6370_chg_fields[F_MAX] = {
	MT6370_CHG_FIELD(F_IINLMTSEL, MT6370_REG_CHG_CTRL2, 2, 3),
	MT6370_CHG_FIELD(F_CFO_EN, MT6370_REG_CHG_CTRL2, 1, 1),
	MT6370_CHG_FIELD(F_CHG_EN, MT6370_REG_CHG_CTRL2, 0, 0),
	MT6370_CHG_FIELD_RANGE(F_IAICR, MT6370_REG_CHG_CTRL3, 2, 7),
	MT6370_CHG_FIELD(F_AICR_EN, MT6370_REG_CHG_CTRL3, 1, 1),
	MT6370_CHG_FIELD(F_ILIM_EN, MT6370_REG_CHG_CTRL3, 0, 0),
	MT6370_CHG_FIELD_RANGE(F_VOREG, MT6370_REG_CHG_CTRL4, 1, 7),
	MT6370_CHG_FIELD_RANGE(F_VMIVR, MT6370_REG_CHG_CTRL6, 1, 7),
	MT6370_CHG_FIELD_RANGE(F_ICHG, MT6370_REG_CHG_CTRL7, 2, 7),
	MT6370_CHG_FIELD_RANGE(F_IPREC, MT6370_REG_CHG_CTRL8, 0, 3),
	MT6370_CHG_FIELD_RANGE(F_IEOC, MT6370_REG_CHG_CTRL9, 4, 7),
	MT6370_CHG_FIELD(F_USBCHGEN, MT6370_REG_DEVICE_TYPE, 7, 7),
	MT6370_CHG_FIELD(F_USB_STAT, MT6370_REG_USB_STATUS1, 4, 6),
	MT6370_CHG_FIELD(F_CHGDET, MT6370_REG_USB_STATUS1, 3, 3),
	MT6370_CHG_FIELD(F_CHG_STAT, MT6370_REG_CHG_STAT, 6, 7),
	MT6370_CHG_FIELD(F_BOOST_STAT, MT6370_REG_CHG_STAT, 3, 3),
	MT6370_CHG_FIELD(F_VBAT_LVL, MT6370_REG_CHG_STAT, 5, 5),
	MT6370_CHG_FIELD(F_FL_STROBE, MT6370_REG_FLED_EN, 2, 2),
	MT6370_CHG_FIELD(F_CHG_TREG_STAT, MT6370_REG_CHG_STAT1, 4, 4),
	MT6370_CHG_FIELD(F_CHG_MIVR_STAT, MT6370_REG_CHG_STAT1, 6, 6),
	MT6370_CHG_FIELD(F_UVP_D_STAT, MT6370_REG_OVPCTRL_STAT, 4, 4),
	MT6370_CHG_FIELD(F_OVP_STAT, MT6370_REG_OVPCTRL_STAT, 7, 7),
	MT6370_CHG_FIELD(F_WDT_EN, MT6370_REG_CHG_WDT, 7, 7),
	MT6370_CHG_FIELD(F_SAFE_TIMER_TMRSEL, MT6370_REG_CHG_SAFE_TIMER, 5, 7),
	MT6370_CHG_FIELD(F_SAFE_TIMER_EN, MT6370_REG_CHG_SAFE_TIMER, 1, 1),
};

static inline int mt6370_chg_field_get(struct mt6370_priv *priv,
				       enum mt6370_chg_reg_field fd,
				       unsigned int *val)
{
	int ret;
	unsigned int reg_val;

	ret = regmap_field_read(priv->rmap_fields[fd], &reg_val);
	if (ret)
		return ret;

	if (mt6370_chg_fields[fd].range)
		return linear_range_get_value(mt6370_chg_fields[fd].range,
					       reg_val, val);

	*val = reg_val;
	return 0;
}

static inline int mt6370_chg_field_set(struct mt6370_priv *priv,
				       enum mt6370_chg_reg_field fd,
				       unsigned int val)
{
	int ret;
	bool f;
	const struct linear_range *r;

	if (mt6370_chg_fields[fd].range) {
		r = mt6370_chg_fields[fd].range;

		if (fd == F_VMIVR) {
			ret = linear_range_get_selector_high(r, val, &val, &f);
			if (ret)
				val = r->max_sel;
		} else {
			linear_range_get_selector_within(r, val, &val);
		}
	}

	return regmap_field_write(priv->rmap_fields[fd], val);
}

enum {
	MT6370_CHG_STAT_READY = 0,
	MT6370_CHG_STAT_CHARGE_IN_PROGRESS,
	MT6370_CHG_STAT_DONE,
	MT6370_CHG_STAT_FAULT,
	MT6370_CHG_STAT_MAX
};

enum {
	MT6370_ATTACH_STAT_DETACH = 0,
	MT6370_ATTACH_STAT_ATTACH_WAIT_FOR_BC12,
	MT6370_ATTACH_STAT_ATTACH_BC12_DONE,
	MT6370_ATTACH_STAT_ATTACH_MAX
};

static int mt6370_chg_otg_of_parse_cb(struct device_node *of,
				      const struct regulator_desc *rdesc,
				      struct regulator_config *rcfg)
{
	struct mt6370_priv *priv = rcfg->driver_data;

	rcfg->ena_gpiod = fwnode_gpiod_get_index(of_fwnode_handle(of),
						 "enable", 0, GPIOD_OUT_LOW |
						 GPIOD_FLAGS_BIT_NONEXCLUSIVE,
						 rdesc->name);
	if (IS_ERR(rcfg->ena_gpiod)) {
		rcfg->ena_gpiod = NULL;
		return 0;
	}

	return regmap_update_bits(priv->regmap, MT6370_REG_CHG_CTRL1,
				  MT6370_OTG_PIN_EN_MASK,
				  MT6370_OTG_PIN_EN_MASK);
}

#define MT6370_AICR_DEFAULT_UA		500000
#define MT6370_AICR_BC12_UA		1500000

/*
 * The smallest charge current F_ICHG can encode: the range starts at 900000 uA
 * at selector 0x08, and mt6370_chg_init_setting() writes exactly that under the
 * vendor comment "ICHG can not be set less than 900mA". It is the chip's floor,
 * not the battery's -- what the battery asked for is used verbatim above it
 * (mt6370_chg_apply_battery_info()), and a battery that asks for less is stopped
 * rather than clamped up, because a clamped-up code charges a cell harder than
 * it asked to be charged.
 */
#define MT6370_CHG_ICHG_FLOOR_UA	900000

/*
 * The thermal states, in the order the thermal core raises them: FULL charges
 * at what the monitored battery asked for, SLOW at the driver's own floor, OFF
 * stops charging. The F3's battery zone pins the charger to OFF above the 55 C
 * trip and the step_wise governor brings it back on that trip's hysteresis
 * (arch/arm64/boot/dts/mediatek/mt8183-umidigi-f3.dts).
 */
#define MT6370_CHG_COOL_FULL		0
#define MT6370_CHG_COOL_SLOW		1
#define MT6370_CHG_COOL_OFF		2
#define MT6370_CHG_COOL_MAX_STATES	(MT6370_CHG_COOL_OFF + 1)

/* Safety-timer restarts per plug-in: 12 h at reset, so 36 h in all. */
#define MT6370_CHG_TMR_RESTARTS		2

/*
 * The input limit from the port BC 1.2 found: a dedicated charger (DCP), a
 * charging host port (CDP) and a standard host port (SDP) all get 1.5 A. A
 * standard port is only promised 500 mA, but the Type-A ports these devices
 * are plugged into supply 1.5 A and more (2026-12-08), and the
 * MT6370's input voltage regulation (MIVR) cuts the draw back before a weaker
 * port's VBUS can sag below it. It is never lowered on a result, since a
 * bootloader or the Type-C port (see mt6370_chg_external_power_changed) may
 * have set more. A detach returns it to 500 mA, so a source that BC 1.2
 * cannot classify starts there.
 */
static void mt6370_chg_set_aicr_by_type(struct mt6370_priv *priv,
					unsigned int attach)
{
	int ret, aicr;

	if (attach == MT6370_ATTACH_STAT_DETACH) {
		ret = mt6370_chg_field_set(priv, F_IAICR, MT6370_AICR_DEFAULT_UA);
	} else if (priv->psy_usb_type == POWER_SUPPLY_USB_TYPE_DCP ||
		   priv->psy_usb_type == POWER_SUPPLY_USB_TYPE_CDP ||
		   priv->psy_usb_type == POWER_SUPPLY_USB_TYPE_SDP) {
		ret = mt6370_chg_field_get(priv, F_IAICR, &aicr);
		if (!ret && aicr < MT6370_AICR_BC12_UA)
			ret = mt6370_chg_field_set(priv, F_IAICR,
						   MT6370_AICR_BC12_UA);
	} else {
		return;
	}

	if (ret)
		dev_err(priv->dev, "Failed to set AICR for the port type\n");
}

/*
 * Kick the charge watchdog. Stock's mt6370_kick_wdt is a bare read of reg 0x4A
 * (0x85fa650-0x85fa658) and it issues that read from the charging algorithm
 * worker -- charger_dev_kick_wdt @ 0x8cfb068 called from mtk_linear_charging_run
 * @ 0x8d093d8 -- so the kick rides on something that runs while charging rather
 * than on a timer of its own. This driver has no charging loop, so this work is
 * that something: while a source is attached it reads F_CHG_STAT, which lives in
 * reg 0x14A, once a second. The value is the point, not the content, so it is
 * discarded; a failed read is logged rather than swallowed, because a kick loop
 * that stops quietly is the failure mode this exists to avoid, and the loop
 * carries on to the next period either way.
 *
 * The 1 s is a choice, not a recovered number: the timeout's duration is
 * not known (the code->duration map is a datasheet constant this tree
 * does not hold), so the kick is put well inside any plausible timeout.
 */
static void mt6370_chg_wdt_kick_work_func(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv,
						wdt_kick_dwork.work);
	unsigned int stat;
	bool attached;
	int ret;

	mutex_lock(&priv->attach_lock);
	attached = priv->attach != MT6370_ATTACH_STAT_DETACH && priv->wdt_on;
	mutex_unlock(&priv->attach_lock);

	if (!attached)
		return;

	ret = mt6370_chg_field_get(priv, F_CHG_STAT, &stat);
	if (ret)
		dev_err_ratelimited(priv->dev, "Failed to kick the charge watchdog\n");

	/*
	 * On the freezable workqueue: a kick that ran while the system was going to
	 * sleep read the PMIC over an I2C adapter already marked suspended.
	 */
	queue_delayed_work(system_freezable_wq, &priv->wdt_kick_dwork,
			   msecs_to_jiffies(MT6370_CHG_WDT_KICK_MS));
}

static int mt6370_chg_set_wdt(struct mt6370_priv *priv, bool on)
{
	int ret;

	if (priv->wdt_on == on)
		return 0;

	ret = mt6370_chg_field_set(priv, F_WDT_EN, on);
	if (ret) {
		dev_err(priv->dev, "Failed to %s the charge watchdog\n",
			on ? "enable" : "disable");
		return ret;
	}

	priv->wdt_on = on;

	if (on)
		queue_delayed_work(system_freezable_wq, &priv->wdt_kick_dwork,
				   msecs_to_jiffies(MT6370_CHG_WDT_KICK_MS));
	else
		cancel_delayed_work(&priv->wdt_kick_dwork);

	return 0;
}

static void mt6370_chg_bc12_work_func(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv,
						bc12_work);
	int ret;
	bool rpt_psy = false;
	unsigned int attach, usb_stat;

	mutex_lock(&priv->attach_lock);
	attach = priv->attach;

	switch (attach) {
	case MT6370_ATTACH_STAT_DETACH:
		usb_stat = 0;
		/*
		 * Plug-out clears the watchdog, as stock's mt6370_plug_out does
		 * (reg 0x1D mask 0x80 val 0 at 0x85fa084-0x85fa094), and the kick
		 * loop retires with it. The cold check retires too: with no source
		 * there is no charge to stop, and its flag is left as the last
		 * reading decided it, so a cable that comes back on a frozen cell
		 * is refused by the check the plug-in path runs at once.
		 */
		mt6370_chg_set_wdt(priv, false);
		cancel_delayed_work(&priv->cold_dwork);
		break;
	case MT6370_ATTACH_STAT_ATTACH_WAIT_FOR_BC12:
		ret = mt6370_chg_field_set(priv, F_USBCHGEN, attach);
		if (ret)
			dev_err(priv->dev, "Failed to enable USB CHG EN\n");
		/*
		 * A plug-in looks at the battery before it charges rather than at
		 * the next poll, so a cell that is cold gets CHG_EN closed on the
		 * first pass. Armed here rather than in the BC12_DONE branch
		 * because a cable whose BC1.2 never completes is still a cable.
		 */
		if (priv->cold_tz)
			queue_delayed_work(system_freezable_wq, &priv->cold_dwork, 0);
		goto bc12_work_func_out;
	case MT6370_ATTACH_STAT_ATTACH_BC12_DONE:
		ret = mt6370_chg_field_get(priv, F_USB_STAT, &usb_stat);
		if (ret) {
			dev_err(priv->dev, "Failed to get USB status\n");
			goto bc12_work_func_out;
		}
		break;
	default:
		dev_err(priv->dev, "Invalid attach state\n");
		goto bc12_work_func_out;
	}

	rpt_psy = true;

	switch (usb_stat) {
	case MT6370_USB_STAT_SDP:
	case MT6370_USB_STAT_SDP_NSTD:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case MT6370_USB_STAT_DCP:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	case MT6370_USB_STAT_CDP:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case MT6370_USB_STAT_NO_VBUS:
	case MT6370_USB_STAT_VBUS_FLOW_IS_UNDER_GOING:
	default:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	}

	mt6370_chg_set_aicr_by_type(priv, attach);

	/*
	 * Plug-in enables the watchdog, as stock's mt6370_plug_in does (reg 0x1D
	 * mask 0x80 val 0x80 at 0x85f9ef4-0x85f9f04). Our plug-in point is here,
	 * where BC1.2 is done and the source has a type, so a cable that BC1.2
	 * cannot classify -- NO_VBUS, or UNKNOWN -- is left without an enabled
	 * watchdog rather than getting one it has no reason to have; stock sets
	 * the bit on every plug-in regardless of the type. Deviation disclosed.
	 */
	if (priv->psy_usb_type == POWER_SUPPLY_USB_TYPE_SDP ||
	    priv->psy_usb_type == POWER_SUPPLY_USB_TYPE_DCP ||
	    priv->psy_usb_type == POWER_SUPPLY_USB_TYPE_CDP)
		mt6370_chg_set_wdt(priv, true);
	else
		mt6370_chg_set_wdt(priv, false);

bc12_work_func_out:
	mutex_unlock(&priv->attach_lock);

	if (rpt_psy)
		power_supply_changed(priv->psy);
}

static int mt6370_chg_toggle_cfo(struct mt6370_priv *priv)
{
	int ret;
	unsigned int fl_strobe;

	/* check if flash led in strobe mode */
	ret = mt6370_chg_field_get(priv, F_FL_STROBE, &fl_strobe);
	if (ret) {
		dev_err(priv->dev, "Failed to get FL_STROBE_EN\n");
		return ret;
	}

	if (fl_strobe) {
		dev_err(priv->dev, "Flash led is still in strobe mode\n");
		return -EINVAL;
	}

	/* cfo off */
	ret = mt6370_chg_field_set(priv, F_CFO_EN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable CFO_EN\n");
		return ret;
	}

	/* cfo on */
	ret = mt6370_chg_field_set(priv, F_CFO_EN, 1);
	if (ret)
		dev_err(priv->dev, "Failed to enable CFO_EN\n");

	return ret;
}

static int mt6370_chg_read_adc_chan(struct mt6370_priv *priv, unsigned int chan,
				    int *val)
{
	struct iio_channel *iio_chan;
	int ret;

	if (chan >= MT6370_ADC_CHAN_MAX)
		return -EINVAL;

	/*
	 * The binding takes io-channels with minItems: 1, so the array from
	 * devm_iio_channel_get_all() holds only the channels the DT lists,
	 * ended by an entry with no indio_dev. Indexing it by the ADC's
	 * channel number reads past its end on a DT that lists IBUS alone
	 * (the F3's): the MIVR work then locked a mutex in garbage memory
	 * and oopsed 24 s into boot, leaving its per-CPU worker dead.
	 * Match the ADC's own channel number instead.
	 */
	for (iio_chan = priv->iio_adcs; iio_chan->indio_dev; iio_chan++)
		if (iio_chan->channel->channel == chan)
			break;

	if (!iio_chan->indio_dev)
		return -ENODEV;

	ret = iio_read_channel_processed(iio_chan, val);
	if (ret)
		dev_err(priv->dev, "Failed to read ADC\n");

	return ret;
}

static void mt6370_chg_mivr_dwork_func(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv,
						mivr_dwork.work);
	int ret;
	unsigned int mivr_stat, ibus;

	ret = mt6370_chg_field_get(priv, F_CHG_MIVR_STAT, &mivr_stat);
	if (ret) {
		dev_err(priv->dev, "Failed to get mivr state\n");
		goto mivr_handler_out;
	}

	if (!mivr_stat)
		goto mivr_handler_out;

	ret = mt6370_chg_read_adc_chan(priv, MT6370_ADC_CHAN_IBUS, &ibus);
	if (ret) {
		dev_err(priv->dev, "Failed to get ibus\n");
		goto mivr_handler_out;
	}

	if (ibus < MT6370_MIVR_IBUS_TH_100_mA) {
		ret = mt6370_chg_toggle_cfo(priv);
		if (ret)
			dev_err(priv->dev, "Failed to toggle cfo\n");
	}

mivr_handler_out:
	enable_irq(priv->irq_nums[MT6370_IRQ_MIVR]);
	pm_relax(priv->dev);
}

static void mt6370_chg_pwr_rdy_check(struct mt6370_priv *priv)
{
	int ret;
	unsigned int opposite_pwr_rdy, otg_en;
	union power_supply_propval val;

	/* Check in OTG mode or not */
	ret = mt6370_chg_field_get(priv, F_BOOST_STAT, &otg_en);
	if (ret) {
		dev_err(priv->dev, "Failed to get OTG state\n");
		return;
	}

	if (otg_en)
		return;

	ret = mt6370_chg_field_get(priv, F_UVP_D_STAT, &opposite_pwr_rdy);
	if (ret) {
		dev_err(priv->dev, "Failed to get opposite power ready state\n");
		return;
	}

	val.intval = opposite_pwr_rdy ?
		     MT6370_ATTACH_STAT_DETACH :
		     MT6370_ATTACH_STAT_ATTACH_WAIT_FOR_BC12;

	/* A replug restarts the chip's timer, and with it the restart budget. */
	if (opposite_pwr_rdy) {
		mutex_lock(&priv->thermal_lock);
		priv->tmr_restarts = 0;
		mutex_unlock(&priv->thermal_lock);
	}

	ret = power_supply_set_property(priv->psy, POWER_SUPPLY_PROP_ONLINE,
					&val);
	if (ret)
		dev_err(priv->dev, "Failed to start attach/detach flow\n");
}

static int mt6370_chg_get_online(struct mt6370_priv *priv,
				 union power_supply_propval *val)
{
	mutex_lock(&priv->attach_lock);
	val->intval = !!priv->attach;
	mutex_unlock(&priv->attach_lock);

	return 0;
}

static int mt6370_chg_get_status(struct mt6370_priv *priv,
				 union power_supply_propval *val)
{
	int ret;
	unsigned int chg_stat;
	union power_supply_propval online;

	/*
	 * Online is this driver's own cached attach flag, so take it from the field
	 * it lives in. Asking the core for it was a recursive lock:
	 * power_supply_get_property() opens a read guard on psy->epc_sem
	 * (drivers/power/supply/power_supply_core.c:1423), so when
	 * power_supply_changed_work's LED update reads STATUS (power_supply_leds.c:96)
	 * and this function asked for ONLINE, the same task read-locked the same
	 * semaphore twice and lockdep reported "possible recursive locking detected,
	 * &psy->epc_sem" on the phone. The core itself says so above
	 * power_supply_get_property_direct(): a driver accessing "their own power
	 * supply as using power_supply_get_property() directly will result in a
	 * potential deadlock". mt6370_chg_get_property()'s ONLINE case is this very
	 * helper, and no extension is registered on this psy, so the value is the one
	 * the round trip returned. The helper cannot fail -- it reads priv->attach
	 * under attach_lock and returns 0.
	 */
	mt6370_chg_get_online(priv, &online);

	if (!online.intval) {
		val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	ret = mt6370_chg_field_get(priv, F_CHG_STAT, &chg_stat);
	if (ret)
		return ret;

	switch (chg_stat) {
	case MT6370_CHG_STAT_READY:
	case MT6370_CHG_STAT_FAULT:
		val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return ret;
	case MT6370_CHG_STAT_CHARGE_IN_PROGRESS:
		val->intval = POWER_SUPPLY_STATUS_CHARGING;
		return ret;
	case MT6370_CHG_STAT_DONE:
		val->intval = POWER_SUPPLY_STATUS_FULL;
		return ret;
	default:
		val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		return ret;
	}
}

static int mt6370_chg_get_charge_type(struct mt6370_priv *priv,
				      union power_supply_propval *val)
{
	int type, ret;
	unsigned int chg_stat, vbat_lvl;

	ret = mt6370_chg_field_get(priv, F_CHG_STAT, &chg_stat);
	if (ret)
		return ret;

	ret = mt6370_chg_field_get(priv, F_VBAT_LVL, &vbat_lvl);
	if (ret)
		return ret;

	switch (chg_stat) {
	case MT6370_CHG_STAT_CHARGE_IN_PROGRESS:
		if (vbat_lvl)
			type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		else
			type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MT6370_CHG_STAT_READY:
	case MT6370_CHG_STAT_DONE:
	case MT6370_CHG_STAT_FAULT:
	default:
		type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	val->intval = type;

	return 0;
}

static int mt6370_chg_set_online(struct mt6370_priv *priv,
				 const union power_supply_propval *val)
{
	bool pwr_rdy = !!val->intval;

	mutex_lock(&priv->attach_lock);
	if (pwr_rdy == !!priv->attach) {
		dev_err(priv->dev, "pwr_rdy is same(%d)\n", pwr_rdy);
		mutex_unlock(&priv->attach_lock);
		return 0;
	}

	priv->attach = pwr_rdy;
	mutex_unlock(&priv->attach_lock);

	if (!queue_work(priv->wq, &priv->bc12_work))
		dev_err(priv->dev, "bc12 work has already queued\n");

	return 0;
}

/*
 * Put the state's ceiling and the user's ask on the chip. What F_ICHG gets is
 * the smaller of the two, and CHG_EN is closed instead of throttled for any of
 * three reasons: the thermal core's OFF state, which is the 55 C hot stop; a
 * battery asking for less current than the chip can represent; and a battery
 * colder than the charger node's cold-charge-temp. Closing rather than
 * throttling leaves ICHG as it was, so the current comes back when the reason
 * goes away. CHG_EN has exactly this one writer in the driver: neither the
 * attach path nor ONLINE turns charging back on behind a stopped battery's
 * back, which is what makes the 55 C stop a stop rather than a momentary dip.
 *
 * Called with priv->thermal_lock held -- see the field's comment in struct
 * mt6370_priv for what it keeps apart. Every caller keeps its stored value in
 * step with what this returns: a cooling_state or user_ichg_ua the chip never
 * took is a lie get_cur_state tells the thermal core.
 */
static bool mt6370_chg_stopped(struct mt6370_priv *priv)
{
	return priv->cooling_state == MT6370_CHG_COOL_OFF ||
	       priv->ichg_below_floor || priv->battery_cold || priv->inhibit;
}

static int mt6370_chg_write_ichg(struct mt6370_priv *priv)
{
	unsigned int cap;
	int ret;

	if (mt6370_chg_stopped(priv))
		return mt6370_chg_field_set(priv, F_CHG_EN, 0);

	if (priv->cooling_state == MT6370_CHG_COOL_SLOW)
		cap = MT6370_CHG_ICHG_FLOOR_UA;
	else
		cap = priv->battery_ichg_ua;

	ret = mt6370_chg_field_set(priv, F_ICHG,
				   min_t(unsigned int, priv->user_ichg_ua, cap));
	if (ret)
		return ret;

	return mt6370_chg_field_set(priv, F_CHG_EN, 1);
}

/*
 * Decide whether this battery is too cold to charge, and act on it.
 *
 * The F3's battery temperature is the NTC on the MT6358 PMIC's AUXADC --
 * arch/arm64/boot/dts/mediatek/mt8183-umidigi-f3.dts:148, whose io-channels
 * entry at :151 is <&pmic_adc MT6358_AUXADC_BAT_TEMP> -- and the only thing in
 * this tree that reads that channel is the thermal core, through the
 * battery-thermal zone registered at :173-176, which is the same zone whose
 * 55 C passive trip (:179-181) priv->cdev's OFF state implements. So the cold
 * half asks that zone rather than opening a second path to the same ADC: one
 * sensor, one lookup table, one temperature, and the hot and cold halves of the
 * policy cannot disagree about what the battery is.
 *
 * Stock stops below 0 C and resumes at +5 C (from
 * f3-boot-mt6771.dts:4196-4198); here those are the DT's cold-charge-temp and its
 * hysteresis, compared in the unit the zone reports -- millicelsius -- so the
 * open question about what unit the stock DT thresholds are in does not
 * reach this code: stock's numbers are copied as a policy, not as integers whose
 * unit is assumed.
 *
 * A temperature that cannot be read stops charging. Stopped is the safe side of
 * this decision and the next poll tries again, so a one-off ADC failure costs
 * one poll interval of charge instead of leaving a cold cell unmonitored.
 *
 * The temperature is read before priv->thermal_lock is taken, and the mutex is
 * taken only for the decision and the current write. The thermal core calls
 * mt6370_chg_cooling_set_cur_state() from __thermal_cdev_update() with tz->lock
 * held, and that path takes priv->thermal_lock; reading the zone here with the
 * mutex held was the other side of that pair, which lockdep reported on the F3
 * as charger-mutex-then-tz->lock against tz->lock-then-charger-mutex.
 */
static int mt6370_chg_cold_check(struct mt6370_priv *priv)
{
	bool read_ok = true, stop, previous;
	int temp;
	int ret;

	temp = 0;
	ret = thermal_zone_get_temp(priv->cold_tz, &temp);
	if (ret) {
		read_ok = false;
		stop = true;
		dev_err_ratelimited(priv->dev, "Failed to read the battery temperature; charging stopped\n");
	} else if (priv->battery_cold) {
		/* stopped already: stay stopped until the resume temperature */
		stop = temp < priv->cold_temp_mc + priv->cold_hyst_mc;
	} else {
		stop = temp < priv->cold_temp_mc;
	}

	/* priv->battery_cold is read here without the mutex: the most a concurrent
	 * cooling change can cost is one poll acting on the value it is about to
	 * rewrite, and the next poll re-reads the temperature anyway.
	 */
	mutex_lock(&priv->thermal_lock);
	if (stop == priv->battery_cold) {
		mutex_unlock(&priv->thermal_lock);
		return 0;
	}

	previous = priv->battery_cold;
	priv->battery_cold = stop;
	ret = mt6370_chg_write_ichg(priv);
	if (ret) {
		priv->battery_cold = previous;
		mutex_unlock(&priv->thermal_lock);
		return ret;
	}
	mutex_unlock(&priv->thermal_lock);

	if (read_ok)
		dev_info(priv->dev, "battery at %d mC: charging %s (stop below %d mC, resume at %d mC)\n",
			 temp, stop ? "stopped" : "resumed",
			 priv->cold_temp_mc,
			 priv->cold_temp_mc + priv->cold_hyst_mc);
	else
		dev_info(priv->dev, "battery temperature unreadable: charging stopped\n");

	power_supply_changed(priv->psy);

	return 0;
}

static void mt6370_chg_cold_dwork_func(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv,
						cold_dwork.work);
	bool attached;

	/* no priv->thermal_lock here: mt6370_chg_cold_check() takes it, and only
	 * after the thermal zone has been read (see the ABBA it documents)
	 */
	mt6370_chg_cold_check(priv);

	/*
	 * The loop runs while a source is attached: with nothing attached there
	 * is no charge to stop, and re-arming from the plug-in path is what
	 * catches a battery that is cold the moment a cable arrives.
	 */
	mutex_lock(&priv->attach_lock);
	attached = priv->attach != MT6370_ATTACH_STAT_DETACH;
	mutex_unlock(&priv->attach_lock);

	if (attached && priv->cold_tz)
		queue_delayed_work(system_freezable_wq, &priv->cold_dwork,
				   msecs_to_jiffies(MT6370_CHG_COLD_POLL_MS));
}

/*
 * Take the cold stop from the charger node. A board that names no thermal-zone
 * gets no cold check at all and charges at any temperature, which is how every
 * board using this driver behaves today -- so this is strictly an addition.
 *
 * The zone belongs to another driver (the PMIC's ADC and thermal-generic-adc),
 * so a name that is not there yet is usually a probe order and is deferred, for
 * the same reason mt6370_chg_init_cooling() defers: a board that asked for the
 * policy gets it or does not probe, rather than probing into a board that
 * charges a frozen cell. With no thermal core there is no zone to find and no
 * amount of deferring will produce one, so that case says so instead.
 *
 * The pointer is borrowed rather than held: the thermal core offers no matching
 * put for thermal_zone_get_zone_by_name(), so what this driver relies on is
 * probe order -- the lookup defers until the zone is really there, and the
 * battery zone's driver is not meant to be unbound underneath a charger that is
 * still bound. A reviewer should note that the poll would fault rather than fail
 * if that ever happened, which is the price of consuming a zone by name.
 */
static int mt6370_chg_init_cold_stop(struct mt6370_priv *priv)
{
	const char *name;
	int ret;

	ret = of_property_read_string(priv->dev->of_node, "thermal-zone", &name);
	if (ret == -EINVAL)
		return 0;
	if (ret)
		return dev_err_probe(priv->dev, ret, "Failed to read thermal-zone\n");

	if (of_property_read_s32(priv->dev->of_node, "cold-charge-temp",
				 &priv->cold_temp_mc) ||
	    of_property_read_s32(priv->dev->of_node, "cold-charge-temp-hysteresis",
				 &priv->cold_hyst_mc))
		return dev_err_probe(priv->dev, -EINVAL,
				     "thermal-zone \"%s\" needs cold-charge-temp and cold-charge-temp-hysteresis\n",
				     name);

	if (priv->cold_hyst_mc < 0)
		return dev_err_probe(priv->dev, -EINVAL,
				     "cold-charge-temp-hysteresis must not be negative\n");

	if (!IS_ENABLED(CONFIG_THERMAL))
		return dev_err_probe(priv->dev, -ENODEV,
				     "thermal-zone \"%s\" asks for a cold charge stop but this kernel has no thermal core\n",
				     name);

	priv->cold_tz = thermal_zone_get_zone_by_name(name);
	if (IS_ERR(priv->cold_tz)) {
		ret = PTR_ERR(priv->cold_tz);
		priv->cold_tz = NULL;
		if (ret == -ENODEV)
			ret = -EPROBE_DEFER;
		return dev_err_probe(priv->dev, ret,
				     "thermal-zone \"%s\" has no thermal zone behind it\n", name);
	}

	dev_info(priv->dev, "cold charge stop on thermal-zone \"%s\": below %d mC, resume at %d mC\n",
		 name, priv->cold_temp_mc, priv->cold_temp_mc + priv->cold_hyst_mc);

	return 0;
}

static int mt6370_chg_cooling_get_max_state(struct thermal_cooling_device *cdev,
					    unsigned long *state)
{
	*state = MT6370_CHG_COOL_OFF;
	return 0;
}

static int mt6370_chg_cooling_get_cur_state(struct thermal_cooling_device *cdev,
					    unsigned long *state)
{
	struct mt6370_priv *priv = cdev->devdata;

	*state = priv->cooling_state;
	return 0;
}

static int mt6370_chg_cooling_set_cur_state(struct thermal_cooling_device *cdev,
					    unsigned long state_in)
{
	struct mt6370_priv *priv = cdev->devdata;
	unsigned int previous;
	int ret;

	if (state_in >= MT6370_CHG_COOL_MAX_STATES)
		return -EINVAL;

	mutex_lock(&priv->thermal_lock);
	previous = priv->cooling_state;
	priv->cooling_state = state_in;
	ret = mt6370_chg_write_ichg(priv);
	if (ret)
		priv->cooling_state = previous;
	mutex_unlock(&priv->thermal_lock);

	return ret;
}

static const struct thermal_cooling_device_ops mt6370_chg_cooling_ops = {
	.get_max_state = mt6370_chg_cooling_get_max_state,
	.get_cur_state = mt6370_chg_cooling_get_cur_state,
	.set_cur_state = mt6370_chg_cooling_set_cur_state,
};

/*
 * A power supply used to get its cooling device from the power-supply core;
 * power_supply_core.c registers none now, so a charger that is in a thermal
 * map registers its own -- and only a board that maps it, which is the charger
 * node's own #cooling-cells saying so. A board without it takes none of the
 * capping above: the user's CONSTANT_CHARGE_CURRENT still goes straight to the
 * chip, as it always did.
 *
 * cdev_id 0 with #cooling-cells = <2> is the legacy <&cdev lower upper> form
 * (drivers/thermal/thermal_of.c:264-288), which is what the F3's cooling map
 * uses; the type is the name the map's cooling-device phandle resolves to.
 */
static int mt6370_chg_init_cooling(struct mt6370_priv *priv)
{
	struct thermal_cooling_device *cdev;

	if (!of_property_present(priv->dev->of_node, "#cooling-cells"))
		return 0;

	priv->cooling_state = MT6370_CHG_COOL_FULL;
	priv->user_ichg_ua = priv->battery_ichg_ua;

	cdev = devm_thermal_of_cooling_device_register(priv->dev, 0,
						       "mt6370-charger", priv,
						       &mt6370_chg_cooling_ops);
	if (IS_ERR(cdev)) {
		/*
		 * The charger node asks for the hot stop, so a kernel that cannot
		 * give it one is the broken half of the pairing and has to say so:
		 * the !CONFIG_THERMAL_OF stub answers -ENODEV outright
		 * (include/linux/thermal.h:241-247), and a charger that goes on
		 * charging a hot battery because the thermal core was left out is
		 * the failure this driver exists to prevent. Failing probe is the
		 * loud half of that trade -- the phone does not charge at all and
		 * the line says why, instead of charging past 55 C quietly. The
		 * board that wants no map never gets here: it has no
		 * #cooling-cells and mt6370_chg_init_cooling() returned above.
		 */
		return dev_err_probe(priv->dev, PTR_ERR(cdev),
				     "charger node describes #cooling-cells but no cooling device was registered (CONFIG_THERMAL_OF?)\n");
	}

	priv->cdev = cdev;

	return 0;
}

static int mt6370_chg_get_health(struct mt6370_priv *priv,
				 union power_supply_propval *val)
{
	unsigned int ovp, treg, chg_stat;
	int ret;

	ret = mt6370_chg_field_get(priv, F_OVP_STAT, &ovp);
	if (ret)
		return ret;
	if (ovp) {
		val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	}

	ret = mt6370_chg_field_get(priv, F_CHG_TREG_STAT, &treg);
	if (ret)
		return ret;
	if (treg) {
		val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		return 0;
	}

	ret = mt6370_chg_field_get(priv, F_CHG_STAT, &chg_stat);
	if (ret)
		return ret;
	if (chg_stat == MT6370_CHG_STAT_FAULT) {
		val->intval = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		return 0;
	}

	val->intval = POWER_SUPPLY_HEALTH_GOOD;
	return 0;
}

static int mt6370_chg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct mt6370_priv *priv = power_supply_get_drvdata(psy);
	int adc_val, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return mt6370_chg_get_online(priv, val);
	case POWER_SUPPLY_PROP_STATUS:
		return mt6370_chg_get_status(priv, val);
	case POWER_SUPPLY_PROP_HEALTH:
		return mt6370_chg_get_health(priv, val);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return mt6370_chg_get_charge_type(priv, val);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = mt6370_chg_read_adc_chan(priv, MT6370_ADC_CHAN_VBUSDIV5, &adc_val);
		if (ret)
			return ret;
		val->intval = adc_val * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = mt6370_chg_read_adc_chan(priv, MT6370_ADC_CHAN_IBUS, &adc_val);
		if (ret)
			return ret;
		val->intval = adc_val * 1000;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		ret = mt6370_chg_read_adc_chan(priv, MT6370_ADC_CHAN_TEMP_JC, &adc_val);
		if (ret)
			return ret;
		val->intval = adc_val / 100;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mt6370_chg_field_get(priv, F_ICHG, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = linear_range_get_max_value(&mt6370_chg_ranges[MT6370_RANGE_F_ICHG]);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mt6370_chg_field_get(priv, F_VOREG, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = linear_range_get_max_value(&mt6370_chg_ranges[MT6370_RANGE_F_VOREG]);
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mt6370_chg_field_get(priv, F_IAICR, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mt6370_chg_field_get(priv, F_VMIVR, &val->intval);
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		return mt6370_chg_field_get(priv, F_IPREC, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return mt6370_chg_field_get(priv, F_IEOC, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = priv->psy_usb_type;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		mutex_lock(&priv->thermal_lock);
		if (priv->discharge)
			val->intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
		else if (priv->inhibit)
			val->intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		else
			val->intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		mutex_unlock(&priv->thermal_lock);
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * CHARGE_BEHAVIOUR: auto, or inhibit-charge with the input still powering the
 * system. With a cooling device or a cold stop the inhibit is one more reason
 * mt6370_chg_write_ichg() closes CHG_EN, so it neither overrides nor is
 * overridden by the hot and cold stops; with neither, CHG_EN is written as is.
 * Closing and reopening CHG_EN also restarts the chip's charge timer
 * (CHG_CTRL12 WT_FC), so a battery held near full by a threshold policy does
 * not sit in the timer's fault.
 *
 * force-discharge also puts the charger in high-impedance mode (CHG_CTRL1 HZ):
 * the buck stops and the system runs from the battery with the cable in. HZ
 * outlives a SoC reboot, so mt6370_chg_init_setting() clears it at probe.
 */
static int mt6370_chg_set_behaviour(struct mt6370_priv *priv, int behaviour)
{
	bool inhibit, discharge, prev_inhibit, prev_discharge;
	int ret;

	switch (behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		inhibit = false;
		discharge = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		inhibit = true;
		discharge = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		inhibit = true;
		discharge = true;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&priv->thermal_lock);
	prev_inhibit = priv->inhibit;
	prev_discharge = priv->discharge;
	priv->inhibit = inhibit;
	if (priv->cdev || priv->cold_tz)
		ret = mt6370_chg_write_ichg(priv);
	else
		ret = mt6370_chg_field_set(priv, F_CHG_EN, !inhibit);
	if (!ret && discharge != prev_discharge)
		ret = regmap_update_bits(priv->regmap, MT6370_REG_CHG_CTRL1,
					 MT6370_HZ_MASK,
					 discharge ? MT6370_HZ_MASK : 0);
	if (ret) {
		priv->inhibit = prev_inhibit;
		if (priv->cdev || priv->cold_tz)
			mt6370_chg_write_ichg(priv);
		else
			mt6370_chg_field_set(priv, F_CHG_EN, !prev_inhibit);
	} else {
		priv->discharge = discharge;
	}
	mutex_unlock(&priv->thermal_lock);
	if (ret)
		return ret;
	if (discharge != prev_discharge)
		dev_info(priv->dev, "forced discharge %s\n", discharge ? "on" : "off");
	if (inhibit != prev_inhibit)
		dev_info(priv->dev, "charging %s\n", inhibit ? "inhibited" : "resumed");
	return 0;
}

static int mt6370_chg_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct mt6370_priv *priv = power_supply_get_drvdata(psy);
	unsigned int previous;
	int ret;

	/*
	 * No writeable property here means a negative number, and each of them
	 * reaches mt6370_chg_field_set() with an int that becomes unsigned
	 * before linear_range_get_selector_within() sees it. That helper clamps
	 * to the nearest selector, so an unsigned -1 sits above the maximum and
	 * lands on max_sel: CONSTANT_CHARGE_CURRENT of -1 was 5.0 A through the
	 * cell, and CONSTANT_CHARGE_VOLTAGE of -1 was 4.71 V on F_VOREG -- over
	 * what the monitored battery asked for, because -1 > battery_cv_uv is
	 * false and the clamp below never runs. Refused on both paths, the raw
	 * one and the capped one.
	 */
	if (val->intval < 0 &&
	    (psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT ||
	     psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE ||
	     psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	     psp == POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT ||
	     psp == POWER_SUPPLY_PROP_PRECHARGE_CURRENT ||
	     psp == POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT))
		return -EINVAL;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return mt6370_chg_set_online(priv, val);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		/*
		 * A board with a cooling map keeps the ask and lets the state
		 * decide the chip; the read-back of CONSTANT_CHARGE_CURRENT is
		 * then the effective current, not the ask. Without a map the
		 * write is the raw one it always was.
		 */
		if (!priv->cdev)
			return mt6370_chg_field_set(priv, F_ICHG, val->intval);
		mutex_lock(&priv->thermal_lock);
		previous = priv->user_ichg_ua;
		priv->user_ichg_ua = val->intval;
		ret = mt6370_chg_write_ichg(priv);
		if (ret)
			priv->user_ichg_ua = previous;
		mutex_unlock(&priv->thermal_lock);
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE: {
		/*
		 * F_VOREG encodes up to 4.71 V and the write used to go straight
		 * to it, so one sysfs write could take a 4.35 V cell to 4.70 V.
		 * The battery is the part that knows its own CV, so a write above
		 * what it asked for is clamped down to it; below it the write is
		 * the raw one it always was, and the read-back of the field shows
		 * what the chip got.
		 */
		int cv = val->intval;

		if (priv->battery_cv_uv && cv > (int)priv->battery_cv_uv)
			cv = priv->battery_cv_uv;

		return mt6370_chg_field_set(priv, F_VOREG, cv);
	}
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mt6370_chg_field_set(priv, F_IAICR, val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mt6370_chg_field_set(priv, F_VMIVR, val->intval);
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		return mt6370_chg_field_set(priv, F_IPREC, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return mt6370_chg_field_set(priv, F_IEOC, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return mt6370_chg_set_behaviour(priv, val->intval);
	default:
		return -EINVAL;
	}
}

static int mt6370_chg_property_is_writeable(struct power_supply *psy,
					    enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return 1;
	default:
		return 0;
	}
}

/*
 * The input limit from the Type-C port, when the board names it in
 * power-supplies: TCPM's supply reports the Rp current (1.5 A or 3 A) or the
 * PD contract's current as CURRENT_MAX, and 0 for a default-Rp source, where
 * the BC 1.2 result stands. AICR follows a nonzero value both up and down, so
 * a renegotiated contract is honoured; a detach is left to the BC 1.2 path.
 */
static void mt6370_chg_external_power_changed(struct power_supply *psy)
{
	struct mt6370_priv *priv = power_supply_get_drvdata(psy);
	union power_supply_propval val;
	int ret;

	ret = power_supply_get_property_from_supplier(psy,
						      POWER_SUPPLY_PROP_ONLINE,
						      &val);
	if (ret || !val.intval)
		return;

	ret = power_supply_get_property_from_supplier(psy,
						      POWER_SUPPLY_PROP_CURRENT_MAX,
						      &val);
	if (ret || val.intval <= 0)
		return;

	ret = mt6370_chg_field_set(priv, F_IAICR, val.intval);
	if (ret)
		dev_err(priv->dev, "Failed to set AICR from the Type-C port\n");
	else
		dev_dbg(priv->dev, "AICR %d uA from the Type-C port\n",
			val.intval);
}

static enum power_supply_property mt6370_chg_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static const struct power_supply_desc mt6370_chg_psy_desc = {
	.name = "mt6370-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = mt6370_chg_properties,
	.num_properties = ARRAY_SIZE(mt6370_chg_properties),
	.get_property = mt6370_chg_get_property,
	.set_property = mt6370_chg_set_property,
	.property_is_writeable = mt6370_chg_property_is_writeable,
	.external_power_changed = mt6370_chg_external_power_changed,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
};

static const struct regulator_ops mt6370_chg_otg_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
};

static const u32 mt6370_chg_otg_oc_ma[] = {
	500000, 700000, 1100000, 1300000, 1800000, 2100000, 2400000,
};

static const struct regulator_desc mt6370_chg_otg_rdesc = {
	.of_match = "usb-otg-vbus-regulator",
	.of_parse_cb = mt6370_chg_otg_of_parse_cb,
	.name = "mt6370-usb-otg-vbus",
	.ops = &mt6370_chg_otg_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 4425000,
	.uV_step = 25000,
	.n_voltages = 57,
	.vsel_reg = MT6370_REG_CHG_CTRL5,
	.vsel_mask = MT6370_VOBST_MASK,
	.enable_reg = MT6370_REG_CHG_CTRL1,
	.enable_mask = MT6370_OPA_MODE_MASK,
	.curr_table = mt6370_chg_otg_oc_ma,
	.n_current_limits = ARRAY_SIZE(mt6370_chg_otg_oc_ma),
	.csel_reg = MT6370_REG_CHG_CTRL10,
	.csel_mask = MT6370_OTG_OC_MASK,
};

static int mt6370_chg_init_rmap_fields(struct mt6370_priv *priv)
{
	int i;
	const struct mt6370_chg_field *fds = mt6370_chg_fields;

	for (i = 0; i < F_MAX; i++) {
		priv->rmap_fields[i] = devm_regmap_field_alloc(priv->dev,
							       priv->regmap,
							       fds[i].field);
		if (IS_ERR(priv->rmap_fields[i]))
			return dev_err_probe(priv->dev,
					PTR_ERR(priv->rmap_fields[i]),
					"Failed to allocate regmapfield[%s]\n",
					fds[i].name);
	}

	return 0;
}

static int mt6370_chg_init_setting(struct mt6370_priv *priv)
{
	int ret;

	/* Disable usb_chg_en */
	ret = mt6370_chg_field_set(priv, F_USBCHGEN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable usb_chg_en\n");
		return ret;
	}

	/* Disable input current limit */
	ret = mt6370_chg_field_set(priv, F_ILIM_EN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable input current limit\n");
		return ret;
	}

	/* ICHG/IEOC Workaround, ICHG can not be set less than 900mA */
	priv->battery_ichg_ua = MT6370_CHG_ICHG_FLOOR_UA;
	ret = mt6370_chg_field_set(priv, F_ICHG, MT6370_CHG_ICHG_FLOOR_UA);
	if (ret) {
		dev_err(priv->dev, "Failed to set ICHG to 900mA");
		return ret;
	}

	/* Change input current limit selection to using IAICR results */
	ret = mt6370_chg_field_set(priv, F_IINLMTSEL, 2);
	if (ret) {
		dev_err(priv->dev, "Failed to set IINLMTSEL\n");
		return ret;
	}

	/*
	 * The watchdog is a plug-in state, not a power-on one: stock's probe
	 * leaves it clear (reg 0x1D mask 0x80 val 0 at 0x85f9204-0x85f9214, after
	 * its "mt6370_enable_wdt" dev_dbg) and only mt6370_plug_in sets it. Doing
	 * the same here means the bit is never set without this driver also
	 * running the kick loop that goes with it.
	 */
	ret = mt6370_chg_field_set(priv, F_WDT_EN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable the charge watchdog\n");
		return ret;
	}

	/* A forced discharge left by the last kernel: the chip is not reset by a SoC reboot */
	ret = regmap_update_bits(priv->regmap, MT6370_REG_CHG_CTRL1,
				 MT6370_HZ_MASK, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to leave high-impedance mode\n");
		return ret;
	}

	return 0;
}

/*
 * The charge-time limit, in hours, becomes a 3-bit code on the way to the chip.
 * The stock driver reads its DT value ("safety_timer", parsed at
 * 0x85f892c-0x85f8944 into the charger struct's +0x14) and runs it through a
 * comparison ladder (0x85f8fe4-0x85f9050) before writing reg 0x1C bits 7:5
 * (lsl #5 at 0x85f9070, mask 0xE0). The ladder's steps are 6/8/10/12/14/16/18
 * hours and the code is how many of them the hours reach, capped at 7, which
 * reproduces the one case the binary pins down: the F3's DT carries
 * safety_timer = <0x0c> and the field is written 0x80, i.e. code 4. What each
 * code means in hours is a datasheet constant this tree does not have (the
 * open question), so the code is written and never read back as hours.
 */
static void mt6370_chg_safety_timer_code(unsigned int hours, unsigned int *code)
{
	static const unsigned int steps[] = { 6, 8, 10, 12, 14, 16, 18 };
	unsigned int i = 0;

	while (i < ARRAY_SIZE(steps) && hours >= steps[i])
		i++;

	*code = i;
}

/*
 * Arm the charger's own limit on how long a charge may run. Stock arms it once,
 * at power-on (reg 0x1C mask 0x2 val 0x2 at 0x85f91c8), and the only thing that
 * can arm it again is its userspace knob -- charger_dev_enable_safety_timer has
 * exactly one call site in all 56,051 symbols, 0x8d033dc inside
 * mtk_chg_en_safety_timer_write -- so on stock a replug never re-arms an
 * expired timer, and neither does it here. A charger node with no
 * mediatek,chg-safety-timer-hours is left as it was: unarmed, because there is
 * no encoding for "unlimited" in this field and guessing one on a safety limit
 * is not this driver's call.
 */
static int mt6370_chg_init_safety_timer(struct mt6370_priv *priv)
{
	unsigned int hours, code;
	int ret;

	if (of_property_read_u32(priv->dev->of_node,
				 "mediatek,chg-safety-timer-hours", &hours))
		return 0;

	if (!hours)
		return dev_err_probe(priv->dev, -EINVAL,
				     "mediatek,chg-safety-timer-hours must be greater than 0; omit the property for no timer\n");

	mt6370_chg_safety_timer_code(hours, &code);

	ret = mt6370_chg_field_set(priv, F_SAFE_TIMER_TMRSEL, code);
	if (ret) {
		dev_err(priv->dev, "Failed to set the charge safety timer limit\n");
		return ret;
	}

	ret = mt6370_chg_field_set(priv, F_SAFE_TIMER_EN, 1);
	if (ret) {
		dev_err(priv->dev, "Failed to enable the charge safety timer\n");
		return ret;
	}

	dev_info(priv->dev, "charge safety timer armed: %u h -> reg 0x1C code %u\n",
		 hours, code);

	return 0;
}

#define MT6370_CHG_DT_PROP_DECL(_name, _type, _field)	\
{							\
	.name = "mediatek,chg-" #_name,			\
	.type = MT6370_PARSE_TYPE_##_type,		\
	.fd = _field,					\
}

static int mt6370_chg_init_otg_regulator(struct mt6370_priv *priv)
{
	struct regulator_config rcfg = {
		.dev = priv->dev,
		.regmap = priv->regmap,
		.driver_data = priv,
	};

	priv->rdev = devm_regulator_register(priv->dev, &mt6370_chg_otg_rdesc,
					     &rcfg);

	return PTR_ERR_OR_ZERO(priv->rdev);
}

/*
 * The charge limits come from the battery, which is the part that knows them:
 * power_supply_get_battery_info() reads the node the charger's monitored-battery
 * phandle names, and its three charge fields go straight to the chip -- ICHG,
 * VOREG (CV) and IEOC. Values the node leaves out stay as mt6370_chg_init_setting()
 * left them, which is what a board with no monitored-battery node has always run
 * with. The core finds the node through the psy's fwnode, which
 * mt6370_chg_init_psy() passes.
 *
 * ICHG is the battery's own value wherever the field can express it. Below the
 * 900 mA the code starts at there is no selector that honours the ask, so the
 * charger stops instead of clamping up -- see MT6370_CHG_ICHG_FLOOR_UA.
 */
static int mt6370_chg_apply_battery_info(struct mt6370_priv *priv)
{
	struct power_supply_battery_info *info;
	int ret;

	ret = power_supply_get_battery_info(priv->psy, &info);
	if (ret) {
		/*
		 * No monitored-battery node (fwnode core: -ENODATA; the core's own
		 * "not a simple-battery": -ENODEV) is not a fault -- the board runs
		 * on what mt6370_chg_init_setting() wrote. Anything else, a deferred
		 * probe included, is real and is passed up.
		 */
		if (ret == -ENODATA || ret == -ENODEV || ret == -ENOENT)
			return 0;
		return dev_err_probe(priv->dev, ret, "Failed to get the battery info\n");
	}

	if (info->constant_charge_current_max_ua > 0) {
		int ask = info->constant_charge_current_max_ua;

		priv->battery_ichg_ua = ask;

		if (ask < MT6370_CHG_ICHG_FLOOR_UA) {
			/*
			 * No code of this field charges this cell at the current
			 * it asked for, and raising it to the floor would charge
			 * it harder than it asked. This is the one place that
			 * says why the phone will not charge.
			 */
			priv->ichg_below_floor = true;
			dev_warn(priv->dev,
				 "battery asks for %d uA, under the %d uA F_ICHG minimum; not charging\n",
				 ask, MT6370_CHG_ICHG_FLOOR_UA);
			ret = mt6370_chg_field_set(priv, F_CHG_EN, 0);
			if (ret)
				dev_err(priv->dev, "Failed to stop charging for a below-floor ICHG\n");
		} else {
			ret = mt6370_chg_field_set(priv, F_ICHG, ask);
			if (ret)
				dev_err(priv->dev, "Failed to set ICHG from the battery\n");
		}
	}

	if (!ret && info->constant_charge_voltage_max_uv > 0) {
		priv->battery_cv_uv = info->constant_charge_voltage_max_uv;
		ret = mt6370_chg_field_set(priv, F_VOREG,
					   info->constant_charge_voltage_max_uv);
		if (ret)
			dev_err(priv->dev, "Failed to set CV from the battery\n");
	}

	if (!ret && info->charge_term_current_ua > 0) {
		ret = mt6370_chg_field_set(priv, F_IEOC,
					   info->charge_term_current_ua);
		if (ret)
			dev_err(priv->dev, "Failed to set IEOC from the battery\n");
	}

	power_supply_put_battery_info(priv->psy, info);

	return ret;
}

static int mt6370_chg_init_psy(struct mt6370_priv *priv)
{
	struct power_supply_config cfg = {
		.drv_data = priv,
		.fwnode = dev_fwnode(priv->dev),
	};

	priv->psy = devm_power_supply_register(priv->dev, &mt6370_chg_psy_desc,
					       &cfg);

	return PTR_ERR_OR_ZERO(priv->psy);
}

static irqreturn_t mt6370_attach_i_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;
	unsigned int otg_en;
	int ret;

	/* Check in OTG mode or not */
	ret = mt6370_chg_field_get(priv, F_BOOST_STAT, &otg_en);
	if (ret) {
		dev_err(priv->dev, "Failed to get OTG state\n");
		return IRQ_NONE;
	}

	if (otg_en)
		return IRQ_HANDLED;

	mutex_lock(&priv->attach_lock);
	priv->attach = MT6370_ATTACH_STAT_ATTACH_BC12_DONE;
	mutex_unlock(&priv->attach_lock);

	if (!queue_work(priv->wq, &priv->bc12_work))
		dev_err(priv->dev, "bc12 work has already queued\n");

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_uvp_d_evt_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	mt6370_chg_pwr_rdy_check(priv);

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_mivr_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	pm_stay_awake(priv->dev);
	disable_irq_nosync(priv->irq_nums[MT6370_IRQ_MIVR]);
	schedule_delayed_work(&priv->mivr_dwork, msecs_to_jiffies(200));

	return IRQ_HANDLED;
}

/*
 * The fast-charge safety timer (CHG_CTRL12 WT_FC, 12 h at reset) ran out: the
 * chip has stopped charging and holds CHG_STAT at fault until CHG_EN is closed
 * and reopened or the input is replugged. A large battery on a weak input is
 * not full in 12 h, so the timer is restarted, at most MT6370_CHG_TMR_RESTARTS
 * times per plug-in, which keeps a bound on a battery that never terminates.
 * While a charging stop is in force (cooling OFF, cold, inhibit) CHG_EN stays
 * closed and no restart is spent.
 */
static irqreturn_t mt6370_chg_tmr_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;
	int ret;

	mutex_lock(&priv->thermal_lock);
	if (mt6370_chg_stopped(priv))
		goto out;

	if (priv->tmr_restarts >= MT6370_CHG_TMR_RESTARTS) {
		dev_warn(priv->dev,
			 "charge timer ran out after %u restarts; charging stays off until replug\n",
			 priv->tmr_restarts);
		goto out;
	}

	ret = mt6370_chg_field_set(priv, F_CHG_EN, 0);
	if (!ret)
		ret = mt6370_chg_field_set(priv, F_CHG_EN, 1);
	if (ret) {
		dev_err(priv->dev, "Failed to restart the charge timer\n");
		goto out;
	}

	priv->tmr_restarts++;
	dev_info(priv->dev, "charge timer ran out; restarted (%u of %u)\n",
		 priv->tmr_restarts, MT6370_CHG_TMR_RESTARTS);
out:
	mutex_unlock(&priv->thermal_lock);
	power_supply_changed(priv->psy);

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_chg_fault_irq_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	dev_warn_ratelimited(priv->dev, "charger fault irq %d\n", irq);
	power_supply_changed(priv->psy);

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_chg_stat_irq_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	power_supply_changed(priv->psy);

	return IRQ_HANDLED;
}

#define MT6370_CHG_IRQ(_name)						\
{									\
	.name = #_name,							\
	.handler = mt6370_##_name##_handler,				\
}

static int mt6370_chg_init_irq(struct mt6370_priv *priv)
{
	int i, ret;
	const struct {
		char *name;
		irq_handler_t handler;
	} mt6370_chg_irqs[] = {
		MT6370_CHG_IRQ(attach_i),
		MT6370_CHG_IRQ(uvp_d_evt),
		MT6370_CHG_IRQ(mivr),
	};
	const struct {
		const char *name;
		const char *devname;
		irq_handler_t handler;
	} mt6370_chg_opt_irqs[] = {
		{ "chg_tmr",       "mt6370-chg-tmr",       mt6370_chg_tmr_handler },
		{ "chg_treg",      "mt6370-chg-treg",      mt6370_chg_fault_irq_handler },
		{ "chg_vsysuv",    "mt6370-chg-vsysuv",    mt6370_chg_fault_irq_handler },
		{ "chg_vbatov",    "mt6370-chg-vbatov",    mt6370_chg_fault_irq_handler },
		{ "chg_vinovpchg", "mt6370-chg-vinovpchg", mt6370_chg_fault_irq_handler },
		{ "chg_fault",     "mt6370-chg-fault",     mt6370_chg_fault_irq_handler },
		{ "chg_batabs",    "mt6370-chg-batabs",    mt6370_chg_fault_irq_handler },
		{ "chg_adpbad",    "mt6370-chg-adpbad",    mt6370_chg_fault_irq_handler },
		{ "chg_tshutdown", "mt6370-chg-tshutdown", mt6370_chg_fault_irq_handler },
		{ "chg_statc",     "mt6370-chg-statc",     mt6370_chg_stat_irq_handler },
		{ "chg_rechg",     "mt6370-chg-rechg",     mt6370_chg_stat_irq_handler },
		{ "chg_ieoc",      "mt6370-chg-ieoc",      mt6370_chg_stat_irq_handler },
	};

	for (i = 0; i < ARRAY_SIZE(mt6370_chg_irqs); i++) {
		ret = platform_get_irq_byname(to_platform_device(priv->dev),
					      mt6370_chg_irqs[i].name);
		if (ret < 0)
			return ret;

		priv->irq_nums[i] = ret;
		ret = devm_request_threaded_irq(priv->dev, ret, NULL,
						mt6370_chg_irqs[i].handler,
						IRQF_TRIGGER_FALLING,
						dev_name(priv->dev), priv);
		if (ret)
			return ret;
	}

	for (i = 0; i < ARRAY_SIZE(mt6370_chg_opt_irqs); i++) {
		ret = platform_get_irq_byname_optional(to_platform_device(priv->dev),
						       mt6370_chg_opt_irqs[i].name);
		if (ret == -ENXIO)
			continue;
		if (ret < 0)
			return ret;

		ret = devm_request_threaded_irq(priv->dev, ret, NULL,
						mt6370_chg_opt_irqs[i].handler,
						IRQF_TRIGGER_FALLING,
						mt6370_chg_opt_irqs[i].devname,
						priv);
		if (ret)
			return ret;
	}

	return 0;
}

static int mt6370_chg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6370_priv *priv;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->dev = &pdev->dev;

	priv->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get regmap\n");

	ret = mt6370_chg_init_rmap_fields(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init regmap fields\n");

	platform_set_drvdata(pdev, priv);

	priv->iio_adcs = devm_iio_channel_get_all(priv->dev);
	if (IS_ERR(priv->iio_adcs))
		return dev_err_probe(dev, PTR_ERR(priv->iio_adcs),
				     "Failed to get iio adc\n");

	ret = mt6370_chg_init_otg_regulator(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init OTG regulator\n");

	ret = mt6370_chg_init_psy(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init psy\n");

	ret = devm_mutex_init(dev, &priv->attach_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &priv->thermal_lock);
	if (ret)
		return ret;

	priv->attach = MT6370_ATTACH_STAT_DETACH;

	priv->wq = devm_alloc_ordered_workqueue(dev, "%s", 0, dev_name(priv->dev));
	if (!priv->wq)
		return -ENOMEM;

	ret = devm_work_autocancel(dev, &priv->bc12_work, mt6370_chg_bc12_work_func);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init bc12 work\n");

	ret = devm_delayed_work_autocancel(dev, &priv->mivr_dwork, mt6370_chg_mivr_dwork_func);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init mivr delayed work\n");

	ret = devm_delayed_work_autocancel(dev, &priv->wdt_kick_dwork,
					   mt6370_chg_wdt_kick_work_func);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to init watchdog kick delayed work\n");

	ret = devm_delayed_work_autocancel(dev, &priv->cold_dwork,
					   mt6370_chg_cold_dwork_func);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to init cold charge delayed work\n");

	ret = mt6370_chg_init_setting(priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to init mt6370 charger setting\n");

	ret = mt6370_chg_apply_battery_info(priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to apply the battery's charge limits\n");

	ret = mt6370_chg_init_cooling(priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register the charger cooling device\n");

	ret = mt6370_chg_init_cold_stop(priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to arm the cold charge stop\n");

	/*
	 * Armed last, and only once: mt6370_chg_init_cold_stop() is the one call
	 * in probe that can return -EPROBE_DEFER (the battery zone is another
	 * driver's, and on this board it is a module that arrives seconds later),
	 * so an arm placed before it runs again on every deferred attempt -- five
	 * "charge safety timer armed" lines on one boot of the F3, and five
	 * writes of F_SAFE_TIMER_EN to a chip whose timer stock arms exactly once
	 * at power-on (0x85f91c8). Whether a second write of that bit restarts the
	 * countdown is not known, so the safe shape is the
	 * one stock has: write it when probe is committed to succeeding.
	 */
	ret = mt6370_chg_init_safety_timer(priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to arm the charge safety timer\n");

	ret = mt6370_chg_init_irq(priv);
	if (ret)
		return ret;

	mt6370_chg_pwr_rdy_check(priv);

	/*
	 * A Type-C supply that settled before this probe (the PD contract forms
	 * about 4 s into boot, before a deferred charger probe) sends no further
	 * change, so read it once here.
	 */
	mt6370_chg_external_power_changed(priv->psy);

	return 0;
}

static const struct of_device_id mt6370_chg_of_match[] = {
	{ .compatible = "mediatek,mt6370-charger", },
	{}
};
MODULE_DEVICE_TABLE(of, mt6370_chg_of_match);

static struct platform_driver mt6370_chg_driver = {
	.probe = mt6370_chg_probe,
	.driver = {
		.name = "mt6370-charger",
		.of_match_table = mt6370_chg_of_match,
	},
};
module_platform_driver(mt6370_chg_driver);

MODULE_AUTHOR("ChiaEn Wu <chiaen_wu@richtek.com>");
MODULE_DESCRIPTION("MediaTek MT6370 Charger Driver");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("IIO_CONSUMER");
