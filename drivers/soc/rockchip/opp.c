// SPDX-License-Identifier: GPL-2.0-only
/*
 * Voltage corrections of a single chip, from the RK3568's OTP.
 *
 * The devicetree's opp-microvolt is the voltage for the slowest chips. The OTP
 * says how fast this chip is, and whether it needs more:
 *
 *   core-pvtm   the rate of a ring oscillator at the factory, in 10 kHz. It
 *               gives the speed grade 0 to 3. An operating point may have a lower
 *               voltage for a grade, in opp-microvolt-L<grade>.
 *   opp-info    one each for CPU, GPU and NPU: a range of rates in MHz, and the
 *               millivolts to add there. The firmware uses the last byte.
 *   mbist-vmin  the lowest voltage for the memories, as an index.
 *
 * The layout and the limits of the grades are those of Rockchip's 5.10 kernel,
 * rk3568.dtsi and rockchip_opp_select.c. This differs in one point: where a chip
 * needs more than its grade's voltage, it never gets less than opp-microvolt.
 *
 * If a value cannot be read or makes no sense, the chip counts as the slowest.
 *
 * The RK3568J has a table of its own at Rockchip, with a lower last rate, and a
 * higher voltage for the GPU and the NPU. Here it gets that voltage for all
 * rates. The rates above the last one are disabled, or for the CPU limited by
 * the caller, as cpufreq has its own copy of them.
 *
 * On the way to a higher rate the OPP core sets the new voltage before the new
 * rate. So the voltages must never fall from one rate to the next, or the old
 * rate would run with too little for that moment.
 */

#include <linux/array_size.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/device/driver.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <linux/units.h>

#include <soc/rockchip/rockchip_opp.h>

#define OTP_SPEC_SERIAL		0x07
#define OTP_MBIST_VMIN		0x09
#define OTP_CORE_PVTM		0x2a
#define OTP_REMARK_SERIAL	0x56

#define SERIAL_MASK		0x1f
#define SERIAL_RK3568J		0x0a
#define SERIAL_RK3568M		0x0d
#define MBIST_VMIN_MASK		0x0f
#define CORE_PVTM_MAX		10000

static const unsigned int rockchip_opp_info_offset[] = {
	[ROCKCHIP_OPP_CPU] = 0x36,
	[ROCKCHIP_OPP_GPU] = 0x3c,
	[ROCKCHIP_OPP_NPU] = 0x42,
};

/* What Rockchip lists for the RK3568J. The CPU's voltages are not above ours. */
static const struct {
	unsigned int max_mhz, floor_uv;
} rockchip_opp_rk3568j[] = {
	[ROCKCHIP_OPP_CPU] = { 1416, 0 },
	[ROCKCHIP_OPP_GPU] = { 600, 900000 },
	[ROCKCHIP_OPP_NPU] = { 600, 900000 },
};

struct rockchip_opp_change {
	unsigned long rate, volt;
	struct dev_pm_opp_supply old;
	bool off;
};

static bool rockchip_opp_read_cell(struct nvmem_device *otp, unsigned int offset,
			      void *buf, size_t size)
{
	return nvmem_device_read(otp, offset, size, buf) == size;
}

/* False if the chip has to count as the slowest. What it needs more stays valid. */
static bool rockchip_opp_read_fix(struct nvmem_device *otp, enum rockchip_opp_part part,
				  struct rockchip_opp_fix *fix)
{
	static const unsigned int floor_uv[] = { 0, 825000, 900000, 950000 };
	u8 info[6], vmin, spec, remark, raw_pvtm[2];
	unsigned int pvtm;
	bool good = true;

	memset(fix, 0, sizeof(*fix));
	fix->last_mhz = UINT_MAX;

	if (rockchip_opp_read_cell(otp, rockchip_opp_info_offset[part], info, sizeof(info))) {
		fix->min_mhz = get_unaligned_le16(info);
		fix->max_mhz = get_unaligned_le16(info + 2);
		fix->add_uv = info[4] * 1000;
		if (fix->add_uv && fix->min_mhz > fix->max_mhz) {
			fix->add_uv = 0;
			good = false;
		}
	} else {
		good = false;
	}

	if (rockchip_opp_read_cell(otp, OTP_MBIST_VMIN, &vmin, 1) &&
	    (vmin & MBIST_VMIN_MASK) < ARRAY_SIZE(floor_uv))
		fix->floor_uv = floor_uv[vmin & MBIST_VMIN_MASK];
	else
		good = false;

	/* The grades are only for the plain RK3568; Rockchip gives the others own points */
	if (rockchip_opp_read_cell(otp, OTP_SPEC_SERIAL, &spec, 1) &&
	    rockchip_opp_read_cell(otp, OTP_REMARK_SERIAL, &remark, 1)) {
		if (remark & SERIAL_MASK)
			spec = remark;
		spec &= SERIAL_MASK;
		if (spec == SERIAL_RK3568J || spec == SERIAL_RK3568M)
			good = false;
		if (spec == SERIAL_RK3568J) {
			fix->last_mhz = rockchip_opp_rk3568j[part].max_mhz;
			fix->floor_uv = max(fix->floor_uv,
					    rockchip_opp_rk3568j[part].floor_uv);
		}
	} else {
		good = false;
	}

	if (!rockchip_opp_read_cell(otp, OTP_CORE_PVTM, raw_pvtm, sizeof(raw_pvtm)))
		return false;

	pvtm = get_unaligned_le16(raw_pvtm);
	if (!good || !pvtm || pvtm > CORE_PVTM_MAX)
		return false;

	fix->grade = (pvtm > 8400) + (pvtm > 8700) + (pvtm > 9100);

	return true;
}

/*
 * @table is the voltage for the slowest chips, @graded the one for this chip's
 * grade, or 0 if the operating point has none.
 */
static unsigned long rockchip_opp_voltage(const struct rockchip_opp_fix *fix, u64 rate,
					  unsigned long table, unsigned long graded,
					  unsigned long max_uv)
{
	unsigned long base = graded ?: table;
	unsigned long want = base;

	if (rate >= (u64)fix->min_mhz * HZ_PER_MHZ &&
	    rate <= (u64)fix->max_mhz * HZ_PER_MHZ)
		want += fix->add_uv;
	want = max(want, fix->floor_uv);
	if (want != base)
		want = max(want, table);

	return min(want, max_uv);
}

/*
 * A board may replace opp-microvolt of a shared table, and still inherit the
 * voltages by grade. They belong to it only if the maximum is the same.
 */
static unsigned long rockchip_opp_graded(struct dev_pm_opp *opp, unsigned int grade,
					 unsigned long max_uv)
{
	static const char * const names[] = {
		"opp-microvolt-L1", "opp-microvolt-L2", "opp-microvolt-L3",
	};
	struct device_node *np __free(device_node) = dev_pm_opp_get_of_node(opp);
	u32 volt[3];

	if (!grade ||
	    of_property_read_u32_array(np, names[grade - 1], volt, ARRAY_SIZE(volt)) ||
	    volt[2] != max_uv)
		return 0;

	return volt[0];
}

/* What the operating point at or above @rate has to become. Changes nothing. */
static int rockchip_opp_plan(struct device *dev, unsigned long rate,
			     const struct rockchip_opp_fix *fix,
			     struct rockchip_opp_change *change)
{
	struct dev_pm_opp *opp __free(put_opp) = dev_pm_opp_find_freq_ceil(dev, &rate);
	int ret;

	if (IS_ERR(opp))
		return PTR_ERR(opp);

	change->rate = rate;
	change->off = rate > (u64)fix->last_mhz * HZ_PER_MHZ;

	ret = dev_pm_opp_get_supplies(opp, &change->old);
	if (ret)
		return ret;

	change->volt = rockchip_opp_voltage(fix, rate, change->old.u_volt,
					    rockchip_opp_graded(opp, fix->grade,
								change->old.u_volt_max),
					    change->old.u_volt_max);
	return 0;
}

static int rockchip_opp_do(struct device *dev, const struct rockchip_opp_change *change)
{
	if (change->off)
		return dev_pm_opp_disable(dev, change->rate);

	return dev_pm_opp_adjust_voltage(dev, change->rate, change->volt, change->volt,
					 change->old.u_volt_max);
}

static void rockchip_opp_undo(struct device *dev, const struct rockchip_opp_change *change)
{
	if (change->off)
		dev_pm_opp_enable(dev, change->rate);
	else
		dev_pm_opp_adjust_voltage(dev, change->rate, change->old.u_volt,
					  change->old.u_volt_min, change->old.u_volt_max);
}

/**
 * rockchip_opp_read() - read a device's corrections from the OTP
 * @dev: the device
 * @part: what the device is
 * @fix: the corrections
 *
 * Return: 0, -ENODEV without an OTP that is known here, or -EPROBE_DEFER if the
 * OTP's driver is still to come.
 */
int rockchip_opp_read(struct device *dev, enum rockchip_opp_part part,
		      struct rockchip_opp_fix *fix)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "rockchip,rk3568-otp");
	struct nvmem_device *otp;
	bool good;

	if (!np || !of_device_is_available(np))
		return -ENODEV;

	otp = nvmem_device_find(np, device_match_of_node);
	if (IS_ERR_OR_NULL(otp)) {
		if (PTR_ERR_OR_ZERO(otp) == -EPROBE_DEFER &&
		    driver_deferred_probe_check_state(dev) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "no OTP, voltages for the slowest chips\n");
		return -ENODEV;
	}

	good = rockchip_opp_read_fix(otp, part, fix);
	nvmem_device_put(otp);

	dev_info(dev, "OTP: speed grade %u%s, %u uV more from %u to %u MHz, at least %u uV\n",
		 fix->grade, good ? "" : " (not known)", fix->add_uv, fix->min_mhz,
		 fix->max_mhz, fix->floor_uv);

	return 0;
}
EXPORT_SYMBOL_GPL(rockchip_opp_read);

/**
 * rockchip_opp_apply() - fit a device's operating points to this chip
 * @dev: the device; it has its operating points already, with one supply
 * @fix: the corrections
 * @running: the rate in Hz that the device runs at, or 0 if it does not run yet
 *
 * Nothing may set an operating point of @dev meanwhile, and it must not be called
 * twice for the same operating points. A lower voltage reaches the regulator with
 * the next change of the rate. If @running needs a higher one, it is set here.
 *
 * Return: 0, or an error, after which the operating points are as they were.
 */
int rockchip_opp_apply(struct device *dev, const struct rockchip_opp_fix *fix,
		       unsigned long running)
{
	struct rockchip_opp_change *changes __free(kfree) = NULL;
	int count = dev_pm_opp_get_opp_count(dev);
	unsigned long rate = 0, volt = 0;
	int i, ret = 0;

	if (count <= 0)
		return count;

	changes = kzalloc_objs(*changes, count);
	if (!changes)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		struct rockchip_opp_change *c = &changes[i];

		ret = rockchip_opp_plan(dev, rate, fix, c);
		if (ret)
			return ret;

		if (c->volt < volt)
			c->volt = min(max(volt, c->old.u_volt), c->old.u_volt_max);
		volt = c->volt;
		rate = c->rate + 1;
	}

	for (i = 0; i < count; i++) {
		ret = rockchip_opp_do(dev, &changes[i]);
		if (ret)
			goto undo;
	}

	for (i = 0; running && i < count; i++) {
		if (changes[i].rate < running)
			continue;
		if (changes[i].volt > changes[i].old.u_volt)
			ret = dev_pm_opp_set_rate(dev, running);
		break;
	}
	if (!ret)
		return 0;

	i = count;
undo:
	while (i--)
		rockchip_opp_undo(dev, &changes[i]);

	return ret;
}
EXPORT_SYMBOL_GPL(rockchip_opp_apply);

/**
 * rockchip_opp_adjust() - read the corrections and apply them
 * @dev: the device; it has its operating points already, with one supply
 * @part: what the device is
 *
 * Call it before the first change of the rate. Without an OTP that is known here
 * the operating points stay as they are.
 *
 * Return: 0, -EPROBE_DEFER if the OTP's driver is still to come, or an error, after
 * which the voltages may be too low for the chip.
 */
int rockchip_opp_adjust(struct device *dev, enum rockchip_opp_part part)
{
	struct rockchip_opp_fix fix;
	int ret;

	ret = rockchip_opp_read(dev, part, &fix);
	if (ret)
		return ret == -ENODEV ? 0 : ret;

	return rockchip_opp_apply(dev, &fix, 0);
}
EXPORT_SYMBOL_GPL(rockchip_opp_adjust);

MODULE_DESCRIPTION("Rockchip voltage corrections from the OTP");
MODULE_LICENSE("GPL");
