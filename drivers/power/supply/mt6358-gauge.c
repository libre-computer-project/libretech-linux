// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6358 fuel gauge: voltage, current and charge counter, and with
 * a monitored battery the state of charge and a charge-threshold policy.
 *
 * The coulomb counter and its latch are the stock MT6358 gauge
 * (GPL mt6358_gauge.c, oppo/mt6771_r_11 62bb52f13a67). Register addresses
 * are that tree's upmu_hw.h (PMIC_BASE is 0, upmu_hw.h:20). The sense
 * resistor is mediatek,sense-resistor-milli-ohms (default 10, the value
 * the current LSB is calibrated for). CAR tune stays 0.980.
 *
 * Voltage is not read from the FG block. The MT6358 AUXADC driver already
 * owns that converter, and the battery-temperature zone reads it too, so a
 * second register-level BATADC request would race it. The "bat_adc" channel
 * is the stock channel 0 at ratio 3/1 (mt6359-auxadc.c:254, :273; vref 1800,
 * :569). Its scale is millivolts (mt6359-auxadc.c:771-776) even though the
 * channel is typed IIO_RESISTANCE. The "batt_v" impedance channel is not
 * used: its ratio is 7/2 and mt6358_read_imp() forces the current to 0.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* upmu_hw.h:527, :532, :533, :578 */
#define MT6358_FGADC_CON1		0x0d0a
#define MT6358_FGADC_CAR_CON0		0x0d14
#define MT6358_FGADC_CAR_CON1		0x0d16
#define MT6358_FGADC_CUR_CON0		0x0d8a

/* upmu_hw.h:6625-6627, FG_LATCHDATA_ST is bit 15 of FGADC_CON1 */
#define MT6358_FG_LATCHDATA_ST		BIT(15)

/* upmu_hw.h:521, PMIC_BASE is 0. RG_FG_OFFSET_SWAP is bits 2:0
 * (upmu_hw.h:6541-6543).
 */
#define MT6358_FGADC_ANA_ELR1		0x0c90
#define MT6358_FG_OFFSET_SWAP_MASK	0x7

/*
 * mt6358_gauge.c:46-47. UNIT_FGCURRENT is 381.470 uA per code when the
 * sense resistor is 10 mOhm (r_fg_value == 100). Dividing by 100000
 * yields 0.1 mA. The trace in that function calls the result "mA".
 */
#define MT6358_UNIT_FGCURRENT		381470LL

/* mt6358_gauge.c:49-52. CHARGE_LSB 190735 * 2^11 / 3600. Unit of the
 * scaled CAR result is 0.1 mAh (mt6358_gauge.c:1270). */
#define MT6358_UNIT_FGCAR		108507LL

/* Current LSB is calibrated at 10 mOhm (stock r_fg_value 100).
 * The binding allows 1 to 100 milliohms.
 */
#define MT6358_SENSE_MOHM_DEFAULT	10
#define MT6358_SENSE_MOHM_MIN		1
#define MT6358_SENSE_MOHM_MAX		100

/*
 * CAR_TUNE_VALUE 0x62 = 98, stored times 10 as 980 and applied as /1000
 * (mtk_battery_core.c:1079, mt6358_gauge.c:1058). That is 0.980.
 */
#define MT6358_CAR_TUNE			980

/* The latch wait stays under gauge->lock. Cap it, and sleep instead of
 * spinning for the old 1000 * udelay(10).
 */
#define MT6358_FG_WAIT_MAX_US		10000

/* How often the state of charge and the threshold policy are brought up to date */
#define MT6358_SOC_PERIOD_MS		30000

/*
 * Full: within this much of the battery's charge voltage, with the battery
 * current between 0 and the end-of-charge current (or no charge voltage given:
 * never declared full this way).
 */
#define MT6358_FULL_MARGIN_UV		30000
#define MT6358_FULL_IEOC_UA		250000

/* |current| under this is idle, neither charging nor discharging */
#define MT6358_IDLE_UA			50000

struct mt6358_gauge {
	struct device *dev;
	struct regmap *regmap;
	struct device *auxadc;
	struct iio_channel batadc;
	struct mutex lock;
	struct power_supply *psy;
	u32 sense_mohm;
	/*
	 * State of charge, with a monitored battery that has an OCV table and a
	 * design capacity; soc_ok is false without one, and the capacity
	 * properties are then not reported. charge_uah is the charge left,
	 * set from the OCV at probe and at every full detection, and moved by
	 * the coulomb counter in between (car_last, the raw 21-bit counter).
	 * All under lock.
	 */
	struct power_supply_battery_info *info;
	bool soc_ok;
	s64 charge_uah;
	u32 car_last;
	int capacity;
	/*
	 * The charge thresholds (CHARGE_CONTROL_START/END_THRESHOLD): charging
	 * is inhibited at end_pct and resumes below start_pct, through the
	 * charger's CHARGE_BEHAVIOUR. charger is the supply named by
	 * power-supplies, looked up until it registers.
	 */
	int start_pct;
	int end_pct;
	bool inhibited;
	bool synced;		/* the charger has been told inhibited */
	struct power_supply *charger;
	struct delayed_work soc_work;
};

/* v is in the 10 mOhm unit. A 5 mOhm board reads twice that. */
static s64 mt6358_gauge_scale_sense(struct mt6358_gauge *gauge, s64 v)
{
	return div_s64(v * MT6358_SENSE_MOHM_DEFAULT, gauge->sense_mohm);
}

static int mt6358_iio_by_name(struct device *dev, const void *data)
{
	struct iio_dev *indio = dev_to_iio_dev(dev);

	return indio->name && !strcmp(indio->name, data);
}

static int mt6358_gauge_find_batadc(struct mt6358_gauge *gauge)
{
	struct device *dev;
	struct iio_dev *indio;
	int i;

	dev = bus_find_device(&iio_bus_type, NULL, "MT6358", mt6358_iio_by_name);
	if (!dev)
		return -EPROBE_DEFER;

	indio = dev_to_iio_dev(dev);
	for (i = 0; i < indio->num_channels; i++) {
		const struct iio_chan_spec *ch = &indio->channels[i];

		if (!ch->datasheet_name || strcmp(ch->datasheet_name, "bat_adc"))
			continue;

		gauge->batadc.indio_dev = indio;
		gauge->batadc.channel = ch;
		gauge->auxadc = dev;
		return 0;
	}

	put_device(dev);
	return -ENODEV;
}

/* mt6358_gauge.c fg_get_data_ready_status, :218-228. Stock polls 1000 times.
 * Both readers share FGADC_CON1, so the lock stays held. The wait itself
 * sleeps and stops at MT6358_FG_WAIT_MAX_US.
 */
static int mt6358_fg_wait(struct mt6358_gauge *gauge, bool ready)
{
	ktime_t deadline = ktime_add_us(ktime_get(), MT6358_FG_WAIT_MAX_US);
	int ret;
	unsigned int val;

	for (;;) {
		ret = regmap_read(gauge->regmap, MT6358_FGADC_CON1, &val);
		if (ret)
			return ret;
		if (!!(val & MT6358_FG_LATCHDATA_ST) == ready)
			return 0;
		if (ktime_compare(ktime_get(), deadline) >= 0)
			return -ETIMEDOUT;
		usleep_range(200, 400);
	}
}

/*
 * Stock's release is two steps even after the clear wait times out
 * (mt6358_gauge.c:993, then :1009): strobe the clear, wait for the
 * status to drop, then write 0. Writing only the final 0 leaves the
 * latch claimed, and the next read times out until the PMIC resets.
 */
static void mt6358_fg_idle(struct mt6358_gauge *gauge)
{
	regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0x0008);
	mt6358_fg_wait(gauge, false);
	regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0);
}

/*
 * Positive means charging. Stock subtracts 65535, not 65536, in every
 * 16-bit current read (mt6358_gauge.c:249, :288, :537, :1018, :1872,
 * :1933). Code 65535 is therefore 0. A set high bit is (code - 65535),
 * already the discharge sign. Stock negates that to a positive
 * magnitude and keeps direction in a separate flag (:1016-1022).
 * CURRENT_NOW keeps the signed value. The unit is microamps. Stock's
 * integer is 0.1 mA, so the last step multiplies by 100.
 */
static int mt6358_gauge_read_current(struct mt6358_gauge *gauge, int *ua)
{
	unsigned int raw;
	s32 signed_raw;
	s64 v;
	int ret;

	lockdep_assert_held(&gauge->lock);

	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0x0001);
	if (ret)
		return ret;
	ret = mt6358_fg_wait(gauge, true);
	if (ret)
		goto out;

	ret = regmap_read(gauge->regmap, MT6358_FGADC_CUR_CON0, &raw);
	if (ret)
		goto out;
	raw &= 0xffff;

	/* mt6358_gauge.c:993 clear, :1009 back to idle */
	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0x0008);
	if (ret)
		goto out;
	ret = mt6358_fg_wait(gauge, false);
	if (ret)
		goto out;
	/* A failed return to idle must retry. Leaving the low nibble at the
	 * clear value (0x8) makes the next latch wait time out.
	 */
	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0);
	if (ret)
		goto out;

	/* mt6358_gauge.c:1018. High bit set: code - 65535. 65535 is 0. */
	if (raw & BIT(15))
		signed_raw = (s32)raw - 65535;
	else
		signed_raw = raw;

	v = div_s64((s64)signed_raw * MT6358_UNIT_FGCURRENT, 100000);
	v = mt6358_gauge_scale_sense(gauge, v);
	v = div_s64(v * MT6358_CAR_TUNE, 1000);
	*ua = (int)(v * 100);
	return 0;

out:
	mt6358_fg_idle(gauge);
	return ret;
}

/*
 * The raw counter as one 21-bit two's complement value: the direction bit
 * (CAR_CON1 bit 15) on top of the 20 count bits, as read for
 * mt6358_gauge_read_charge() below. Differences of two reads, taken modulo
 * 2^21, are what the state of charge moves by.
 */
static int mt6358_gauge_read_car(struct mt6358_gauge *gauge, u32 *car21)
{
	unsigned int lo, hi;
	int ret;

	lockdep_assert_held(&gauge->lock);

	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x1f05, 0x0001);
	if (ret)
		return ret;
	ret = mt6358_fg_wait(gauge, true);
	if (ret)
		goto out;
	ret = regmap_read(gauge->regmap, MT6358_FGADC_CAR_CON0, &lo);
	if (ret)
		goto out;
	ret = regmap_read(gauge->regmap, MT6358_FGADC_CAR_CON1, &hi);
	if (ret)
		goto out;
	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0x0008);
	if (ret)
		goto out;
	ret = mt6358_fg_wait(gauge, false);
	if (ret)
		goto out;
	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0);
	if (ret)
		goto out;

	*car21 = ((lo & 0xffff) >> 11) | ((hi & 0xffff) << 5);
	*car21 &= GENMASK(20, 0);
	return 0;

out:
	mt6358_fg_idle(gauge);
	return ret;
}

/*
 * Counter codes to microamp-hours, the scale of mt6358_gauge_read_charge()
 * without its rounding: 0.1 mAh per MT6358_UNIT_FGCAR / 100000 codes, the
 * sense resistor and the CAR tune.
 */
static s64 mt6358_gauge_car_to_uah(struct mt6358_gauge *gauge, s64 codes)
{
	s64 uah = div_s64(codes * MT6358_UNIT_FGCAR, 1000);

	uah = mt6358_gauge_scale_sense(gauge, uah);
	return div_s64(uah * MT6358_CAR_TUNE, 1000);
}

/*
 * CAR is 20 bits plus a direction bit. Low register bits 15:11 and high
 * register bits 14:0 (mt6358_gauge.c:1220 and the shift just below it).
 * Bit 15 of CAR_CON1 set means discharging (mt6358_gauge.c:1261, :1283).
 * 0 and 0xfffff are both reported as zero (:1257). The magnitude is then
 * scaled as 0.1 mAh and converted to microamp-hours.
 */
static int mt6358_gauge_read_charge(struct mt6358_gauge *gauge, int *uah)
{
	unsigned int lo, hi, car, msb;
	s64 mag;
	int ret;

	lockdep_assert_held(&gauge->lock);

	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x1f05, 0x0001);
	if (ret)
		return ret;
	ret = mt6358_fg_wait(gauge, true);
	if (ret)
		goto out;

	ret = regmap_read(gauge->regmap, MT6358_FGADC_CAR_CON0, &lo);
	if (ret)
		goto out;
	ret = regmap_read(gauge->regmap, MT6358_FGADC_CAR_CON1, &hi);
	if (ret)
		goto out;
	lo &= 0xffff;
	hi &= 0xffff;

	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0x0008);
	if (ret)
		goto out;
	ret = mt6358_fg_wait(gauge, false);
	if (ret)
		goto out;
	ret = regmap_update_bits(gauge->regmap, MT6358_FGADC_CON1, 0x000f, 0);
	if (ret)
		goto out;

	car = (lo >> 11) | ((hi & 0x7fff) << 5);
	msb = (hi >> 15) & 1;

	if (car == 0 || car == 0xfffff) {
		*uah = 0;
		return 0;
	}

	if (msb)
		mag = 0xfffffLL - car;
	else
		mag = car;

	/* mt6358_gauge.c:1270-1278, truncating, then +5 before the last /10 */
	mag = div_s64(mag * MT6358_UNIT_FGCAR, 1000);
	mag = div_s64(mag, 10);
	mag += 5;
	mag = div_s64(mag, 10);
	mag = mt6358_gauge_scale_sense(gauge, mag);
	mag = div_s64(mag * MT6358_CAR_TUNE, 1000);
	if (msb)
		mag = -mag;
	*uah = (int)(mag * 100);
	return 0;

out:
	mt6358_fg_idle(gauge);
	return ret;
}

static int mt6358_gauge_read_uv(struct mt6358_gauge *gauge, int *uv)
{
	int mv, ret;

	ret = iio_read_channel_processed(&gauge->batadc, &mv);
	if (ret < 0)
		return ret;
	*uv = mv * 1000;
	return 0;
}

/*
 * The charge left from the open-circuit voltage: the terminal voltage less
 * the drop the current makes across the battery's internal resistance
 * (positive current is charging, which raises the terminal voltage), looked
 * up in the monitored battery's OCV table at 25 C.
 */
static int mt6358_gauge_soc_from_ocv(struct mt6358_gauge *gauge)
{
	int uv, ua, ocv, pct, ret;

	lockdep_assert_held(&gauge->lock);

	ret = mt6358_gauge_read_uv(gauge, &uv);
	if (ret)
		return ret;
	ret = mt6358_gauge_read_current(gauge, &ua);
	if (ret)
		return ret;
	ocv = uv - (int)div_s64((s64)ua * gauge->info->factory_internal_resistance_uohm,
				1000000);
	pct = power_supply_batinfo_ocv2cap(gauge->info, ocv, 25);
	if (pct < 0)
		return pct;
	gauge->charge_uah = div_s64((s64)pct * gauge->info->charge_full_design_uah, 100);
	dev_info(gauge->dev, "state of charge from OCV: %d uV at %d uA, OCV %d uV, %d%%\n",
		 uv, ua, ocv, pct);
	return 0;
}

/*
 * Move the charge left by the counter since the last call, clamp it to the
 * design capacity, and set it to full when the battery sits at its charge
 * voltage with only the end-of-charge current flowing into it.
 */
static int mt6358_gauge_soc_update(struct mt6358_gauge *gauge)
{
	s64 full = gauge->info->charge_full_design_uah;
	int cv = gauge->info->constant_charge_voltage_max_uv;
	s32 delta;
	u32 car;
	int uv, ua, ret;

	lockdep_assert_held(&gauge->lock);

	ret = mt6358_gauge_read_car(gauge, &car);
	if (ret)
		return ret;
	delta = sign_extend32((car - gauge->car_last) & GENMASK(20, 0), 20);
	gauge->car_last = car;
	gauge->charge_uah += mt6358_gauge_car_to_uah(gauge, delta);

	if (cv > 0 && !mt6358_gauge_read_uv(gauge, &uv) &&
	    !mt6358_gauge_read_current(gauge, &ua) &&
	    uv >= cv - MT6358_FULL_MARGIN_UV && ua >= 0 && ua < MT6358_FULL_IEOC_UA &&
	    gauge->charge_uah < full) {
		dev_info(gauge->dev, "full at %d uV, %d uA: state of charge %lld -> %lld uAh\n",
			 uv, ua, gauge->charge_uah, full);
		gauge->charge_uah = full;
	}

	gauge->charge_uah = clamp_val(gauge->charge_uah, 0, full);
	gauge->capacity = (int)div64_s64(gauge->charge_uah * 100 + full / 2, full);
	return 0;
}

/*
 * The threshold policy: inhibit charging at end_pct, let it resume below
 * start_pct. The charger's own STATUS is left alone; it reads Not charging
 * while inhibited.
 */
static void mt6358_gauge_apply_policy(struct mt6358_gauge *gauge, int capacity)
{
	union power_supply_propval val;
	bool inhibit = gauge->inhibited;
	int ret;

	if (!gauge->charger) {
		gauge->charger = power_supply_get_by_reference(dev_fwnode(gauge->dev),
							       "power-supplies");
		if (IS_ERR_OR_NULL(gauge->charger)) {
			gauge->charger = NULL;
			return;
		}
		/* what the charger does now is unknown: the first decision is written */
		gauge->synced = false;
		inhibit = false;
	}

	if (capacity >= gauge->end_pct)
		inhibit = true;
	else if (capacity < gauge->start_pct)
		inhibit = false;
	if (gauge->synced && inhibit == gauge->inhibited)
		return;

	val.intval = inhibit ? POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
			       POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	ret = power_supply_set_property(gauge->charger,
					POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &val);
	if (ret) {
		dev_warn_ratelimited(gauge->dev, "charge behaviour %d: %d\n",
				     val.intval, ret);
		return;
	}
	gauge->inhibited = inhibit;
	gauge->synced = true;
	dev_info(gauge->dev, "%d%%: charging %s (thresholds %d-%d%%)\n", capacity,
		 inhibit ? "inhibited" : "allowed", gauge->start_pct, gauge->end_pct);
}

static void mt6358_gauge_soc_work(struct work_struct *work)
{
	struct mt6358_gauge *gauge = container_of(to_delayed_work(work),
						  struct mt6358_gauge, soc_work);
	int capacity, previous, ret;

	scoped_guard(mutex, &gauge->lock) {
		previous = gauge->capacity;
		ret = mt6358_gauge_soc_update(gauge);
		capacity = gauge->capacity;
		if (!ret)
			mt6358_gauge_apply_policy(gauge, capacity);
	}
	if (ret)
		dev_warn_ratelimited(gauge->dev, "state of charge update: %d\n", ret);
	else if (capacity != previous)
		power_supply_changed(gauge->psy);

	schedule_delayed_work(&gauge->soc_work, msecs_to_jiffies(MT6358_SOC_PERIOD_MS));
}

static int mt6358_gauge_get_status(struct mt6358_gauge *gauge, int *status)
{
	union power_supply_propval online = { .intval = 0 };
	int ua, ret;

	scoped_guard(mutex, &gauge->lock) {
		ret = mt6358_gauge_read_current(gauge, &ua);
		if (ret)
			return ret;
		if (gauge->charger)
			power_supply_get_property(gauge->charger,
						  POWER_SUPPLY_PROP_ONLINE, &online);
		if (ua > MT6358_IDLE_UA)
			*status = POWER_SUPPLY_STATUS_CHARGING;
		else if (ua < -MT6358_IDLE_UA && !online.intval)
			*status = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (gauge->soc_ok && gauge->capacity >= 100)
			*status = POWER_SUPPLY_STATUS_FULL;
		else if (online.intval)
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			*status = POWER_SUPPLY_STATUS_DISCHARGING;
	}
	return 0;
}

static int mt6358_gauge_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct mt6358_gauge *gauge = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return mt6358_gauge_get_status(gauge, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6358_gauge_read_uv(gauge, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW: {
		guard(mutex)(&gauge->lock);
		return mt6358_gauge_read_current(gauge, &val->intval);
	}
	case POWER_SUPPLY_PROP_CHARGE_COUNTER: {
		guard(mutex)(&gauge->lock);
		return mt6358_gauge_read_charge(gauge, &val->intval);
	}
	default:
		break;
	}

	if (!gauge->soc_ok)
		return -ENODATA;

	guard(mutex)(&gauge->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = gauge->capacity;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = (int)gauge->charge_uah;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = gauge->info->charge_full_design_uah;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = gauge->start_pct;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = gauge->end_pct;
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * The thresholds keep start below end: a write that would cross the other
 * one is refused, so writing 80 to the end on a 95 start needs the start
 * lowered first. Applied at once, not at the next update.
 */
static int mt6358_gauge_set_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     const union power_supply_propval *val)
{
	struct mt6358_gauge *gauge = power_supply_get_drvdata(psy);
	int v = val->intval;

	if (!gauge->soc_ok)
		return -ENODATA;

	guard(mutex)(&gauge->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (v < 0 || v >= gauge->end_pct)
			return -EINVAL;
		gauge->start_pct = v;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (v <= gauge->start_pct || v > 100)
			return -EINVAL;
		gauge->end_pct = v;
		break;
	default:
		return -EINVAL;
	}
	mt6358_gauge_apply_policy(gauge, gauge->capacity);
	return 0;
}

static int mt6358_gauge_property_is_writeable(struct power_supply *psy,
					      enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static enum power_supply_property mt6358_gauge_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc mt6358_gauge_desc = {
	.name = "mt6358-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6358_gauge_props,
	.num_properties = ARRAY_SIZE(mt6358_gauge_props),
	.get_property = mt6358_gauge_get_property,
	.set_property = mt6358_gauge_set_property,
	.property_is_writeable = mt6358_gauge_property_is_writeable,
};

/*
 * The state of charge needs a monitored battery with a design capacity, an
 * OCV table and an internal resistance; without one the gauge reports what
 * it always did and nothing else.
 */
static void mt6358_gauge_init_soc(struct mt6358_gauge *gauge)
{
	int ret;

	ret = power_supply_get_battery_info(gauge->psy, &gauge->info);
	if (ret) {
		dev_info(gauge->dev, "no monitored battery (%d): no state of charge\n", ret);
		return;
	}
	if (gauge->info->charge_full_design_uah <= 0 || !gauge->info->ocv_table_size[0] ||
	    gauge->info->factory_internal_resistance_uohm < 0) {
		dev_warn(gauge->dev, "monitored battery lacks capacity, OCV table or resistance\n");
		return;
	}

	gauge->start_pct = 95;
	gauge->end_pct = 100;
	scoped_guard(mutex, &gauge->lock) {
		ret = mt6358_gauge_read_car(gauge, &gauge->car_last);
		if (!ret)
			ret = mt6358_gauge_soc_from_ocv(gauge);
		if (!ret)
			ret = mt6358_gauge_soc_update(gauge);
	}
	if (ret) {
		dev_warn(gauge->dev, "state of charge init: %d\n", ret);
		return;
	}
	gauge->soc_ok = true;
	schedule_delayed_work(&gauge->soc_work, 0);
}

/* mt6358_gauge.c:907-908. A set field swaps the current offset sign. */
static int mt6358_gauge_clear_offset_swap(struct mt6358_gauge *gauge)
{
	unsigned int val;
	int ret;

	ret = regmap_read(gauge->regmap, MT6358_FGADC_ANA_ELR1, &val);
	if (ret)
		return ret;

	dev_info(gauge->dev, "RG_FG_OFFSET_SWAP was %u\n",
		 val & MT6358_FG_OFFSET_SWAP_MASK);
	return regmap_update_bits(gauge->regmap, MT6358_FGADC_ANA_ELR1,
				  MT6358_FG_OFFSET_SWAP_MASK, 0);
}

static int mt6358_gauge_probe(struct platform_device *pdev)
{
	struct mt6397_chip *mt6397 = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config cfg = {};
	struct mt6358_gauge *gauge;
	int ret;

	/*
	 * The MFD core adds this cell on every MT6358 board, node or not. Only a
	 * board that describes its gauge has one (a Chromebook's battery is the
	 * EC's), so without the node there is nothing to probe -- and nothing
	 * may be written to the PMIC on that board's behalf.
	 */
	if (!dev_fwnode(&pdev->dev))
		return -ENODEV;

	if (!mt6397 || !mt6397->regmap)
		return dev_err_probe(&pdev->dev, -ENODEV, "no parent regmap\n");
	if (mt6397->chip_id != MT6358_CHIP_ID)
		return dev_err_probe(&pdev->dev, -ENODEV, "chip id 0x%x\n",
				     mt6397->chip_id);

	gauge = devm_kzalloc(&pdev->dev, sizeof(*gauge), GFP_KERNEL);
	if (!gauge)
		return -ENOMEM;

	gauge->dev = &pdev->dev;
	gauge->regmap = mt6397->regmap;
	gauge->sense_mohm = MT6358_SENSE_MOHM_DEFAULT;
	ret = device_property_read_u32(&pdev->dev,
				       "mediatek,sense-resistor-milli-ohms",
				       &gauge->sense_mohm);
	/* Absent property leaves the default. Any other error is a bad node. */
	if (ret && ret != -EINVAL)
		return dev_err_probe(&pdev->dev, ret, "sense resistor\n");
	if (gauge->sense_mohm < MT6358_SENSE_MOHM_MIN ||
	    gauge->sense_mohm > MT6358_SENSE_MOHM_MAX)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "sense resistor %u mOhm\n",
				     gauge->sense_mohm);
	mutex_init(&gauge->lock);

	ret = mt6358_gauge_clear_offset_swap(gauge);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "FG offset swap\n");

	ret = mt6358_gauge_find_batadc(gauge);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "MT6358 bat_adc\n");

	INIT_DELAYED_WORK(&gauge->soc_work, mt6358_gauge_soc_work);
	cfg.drv_data = gauge;
	cfg.fwnode = dev_fwnode(&pdev->dev);
	gauge->psy = devm_power_supply_register(&pdev->dev, &mt6358_gauge_desc, &cfg);
	if (IS_ERR(gauge->psy)) {
		ret = PTR_ERR(gauge->psy);
		put_device(gauge->auxadc);
		return ret;
	}

	platform_set_drvdata(pdev, gauge);
	mt6358_gauge_init_soc(gauge);
	return 0;
}

static void mt6358_gauge_remove(struct platform_device *pdev)
{
	struct mt6358_gauge *gauge = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&gauge->soc_work);
	if (gauge->charger) {
		/* hand the charger back without a gauge holding it off */
		if (gauge->inhibited) {
			union power_supply_propval val = {
				.intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO,
			};

			power_supply_set_property(gauge->charger,
						  POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &val);
		}
		power_supply_put(gauge->charger);
	}
	if (gauge->info)
		power_supply_put_battery_info(gauge->psy, gauge->info);
	put_device(gauge->auxadc);
}

static const struct of_device_id mt6358_gauge_of_match[] = {
	{ .compatible = "mediatek,mt6358-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6358_gauge_of_match);

static const struct platform_device_id mt6358_gauge_ids[] = {
	{ .name = "mt6358-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(platform, mt6358_gauge_ids);

static struct platform_driver mt6358_gauge_driver = {
	.probe = mt6358_gauge_probe,
	.remove = mt6358_gauge_remove,
	.driver = {
		.name = "mt6358-gauge",
		.of_match_table = mt6358_gauge_of_match,
	},
	.id_table = mt6358_gauge_ids,
};
module_platform_driver(mt6358_gauge_driver);

MODULE_DESCRIPTION("MediaTek MT6358 fuel gauge");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
