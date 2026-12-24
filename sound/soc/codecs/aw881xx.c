// SPDX-License-Identifier: GPL-2.0-only
//
// aw881xx.c -- Awinic AW881xx (chip ID 0x1806) smart amplifier, ASoC codec driver
//
// The AW881xx is an older member of the family mainline drives with aw88395:
// the same ACF configuration container (parsed here by aw88395_lib), the same
// DSP memory window (address at 0x40, data at 0x41) and the same DSP firmware
// base. Its mute, I2S enable, volume encoding, status mask and DSP config
// addresses differ; those constants were read from a vendor kernel's aw881xx
// driver.
//

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/soc.h>
#include "aw88395/aw88395_device.h"

#define AW881XX_ID_REG			0x00
#define AW881XX_CHIP_ID			0x1806
#define AW881XX_SYSST_REG		0x01
#define AW881XX_SYSINT_REG		0x02
#define AW881XX_SYSINTM_REG		0x03
#define AW881XX_SYSCTRL_REG		0x04
#define AW881XX_I2SCTRL_REG		0x06
#define AW881XX_MUTE_REG		0x08
#define AW881XX_VOL_REG			0x0f
#define AW881XX_MEMCLK_REG		0x11
#define AW881XX_DSPMADD_REG		0x40
#define AW881XX_DSPMDAT_REG		0x41
#define AW881XX_WDT_REG			0x42
#define AW881XX_ITRIM_REG		0x78
#define AW881XX_VTRIM_REG		0x79
#define AW881XX_REG_MAX			0x7f

/* SYSCTRL */
#define AW881XX_PWDN			BIT(0)
#define AW881XX_AMPPD			BIT(1)
#define AW881XX_DSPBY			BIT(2)
/* SYSST: PLL locked, and the state a running amplifier reads */
#define AW881XX_SYSST_PLLS		BIT(0)
#define AW881XX_SYSST_CHECK_MASK	0x4b3b
#define AW881XX_SYSST_CHECK		0x0311
#define AW881XX_I2SEN			BIT(0)
#define AW881XX_HMUTE			BIT(0)
#define AW881XX_MEMCLK_PLL		BIT(12)

/* VOL bits 15:8 = 6 dB steps in the high nibble, 0.5 dB steps in the low nibble */
#define AW881XX_VOL_MASK		GENMASK(15, 8)
#define AW881XX_VOL_6DB_STEPS		12
#define AW881XX_MUTE_VOL		(15 * AW881XX_VOL_6DB_STEPS)

#define AW881XX_DSP_FW_ADDR		0x8c00
#define AW881XX_DSP_CFG_ADDR		0x8600
#define AW881XX_DSP_VMAX_ADDR		0x8614
#define AW881XX_DSP_VCALB_ADDR		0x866d
#define AW881XX_VCALB_FACTOR		14903
#define AW881XX_DSP_WRITE_CHUNK		128

#define AW881XX_ACF_FILE		"aw881xx_acf.bin"
#define AW881XX_START_RETRIES		5
#define AW881XX_SYSST_RETRIES		10
#define AW881XX_DSP_CHECK_RETRIES	5
#define AW881XX_FADE_US			1000

struct aw881xx {
	struct aw_device *aw_dev;
	struct regmap *regmap;
	struct gpio_desc *reset;
	struct mutex lock;		/* serialises start, stop and profile changes */
	struct delayed_work start_work;
	struct aw_container *aw_cfg;
	unsigned int intmask;		/* SYSINTM from the profile, restored on start */
	bool dsp_work;			/* the profile leaves the DSP running (DSPBY 0) */
	bool fw_loaded;			/* DSP firmware written since the last reset */
};

static bool aw881xx_noinc(struct device *dev, unsigned int reg)
{
	return reg == AW881XX_DSPMDAT_REG;
}

static const struct regmap_config aw881xx_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = AW881XX_REG_MAX,
	.writeable_noinc_reg = aw881xx_noinc,
	.reg_format_endian = REGMAP_ENDIAN_LITTLE,
	.val_format_endian = REGMAP_ENDIAN_BIG,
};

static int aw881xx_dsp_write(struct aw881xx *aw, u16 addr, u16 val)
{
	int ret;

	ret = regmap_write(aw->regmap, AW881XX_DSPMADD_REG, addr);
	if (ret)
		return ret;

	return regmap_write(aw->regmap, AW881XX_DSPMDAT_REG, val);
}

static int aw881xx_dsp_read(struct aw881xx *aw, u16 addr, unsigned int *val)
{
	int ret;

	ret = regmap_write(aw->regmap, AW881XX_DSPMADD_REG, addr);
	if (ret)
		return ret;

	return regmap_read(aw->regmap, AW881XX_DSPMDAT_REG, val);
}

/* data is already in device (big-endian) word order: aw88395_lib swapped it */
static int aw881xx_dsp_load(struct aw881xx *aw, const u8 *data, unsigned int len, u16 base)
{
	unsigned int i, n;
	int ret;

	if (!data || !len || (len & 1))
		return -EINVAL;

	ret = regmap_write(aw->regmap, AW881XX_DSPMADD_REG, base);
	if (ret)
		return ret;

	for (i = 0; i < len; i += n) {
		n = min(len - i, AW881XX_DSP_WRITE_CHUNK);
		ret = regmap_noinc_write(aw->regmap, AW881XX_DSPMDAT_REG, data + i, n);
		if (ret)
			return ret;
	}

	return 0;
}

static unsigned int aw881xx_vol_to_reg(unsigned int vol)
{
	return ((vol / AW881XX_VOL_6DB_STEPS) << 4 | (vol % AW881XX_VOL_6DB_STEPS)) << 8;
}

static unsigned int aw881xx_reg_to_vol(unsigned int reg)
{
	return ((reg >> 12) & 0xf) * AW881XX_VOL_6DB_STEPS + ((reg >> 8) & 0xf);
}

/* vol is attenuation in 0.5 dB steps on top of the profile's own volume */
static void aw881xx_set_volume(struct aw881xx *aw, unsigned int vol)
{
	struct aw_volume_desc *desc = &aw->aw_dev->volume_desc;

	vol = min(vol + desc->init_volume, (unsigned int)AW881XX_MUTE_VOL);
	regmap_update_bits(aw->regmap, AW881XX_VOL_REG, AW881XX_VOL_MASK,
			   aw881xx_vol_to_reg(vol));
}

static void aw881xx_mute(struct aw881xx *aw, bool mute)
{
	struct aw_device *aw_dev = aw->aw_dev;
	unsigned int ctl = aw_dev->volume_desc.ctl_volume;
	unsigned int step = aw_dev->fade_step;
	int i;

	if (mute) {
		for (i = ctl; step && i < AW881XX_MUTE_VOL; i += step) {
			aw881xx_set_volume(aw, i);
			usleep_range(aw_dev->fade_out_time, aw_dev->fade_out_time + 10);
		}
		aw881xx_set_volume(aw, AW881XX_MUTE_VOL);
		regmap_update_bits(aw->regmap, AW881XX_MUTE_REG, AW881XX_HMUTE, AW881XX_HMUTE);
	} else {
		regmap_update_bits(aw->regmap, AW881XX_MUTE_REG, AW881XX_HMUTE, 0);
		for (i = AW881XX_MUTE_VOL; step && i > (int)ctl; i -= step) {
			aw881xx_set_volume(aw, i);
			usleep_range(aw_dev->fade_in_time, aw_dev->fade_in_time + 10);
		}
		aw881xx_set_volume(aw, ctl);
	}
}

static void aw881xx_sysctrl(struct aw881xx *aw, unsigned int bit, bool set)
{
	regmap_update_bits(aw->regmap, AW881XX_SYSCTRL_REG, bit, set ? bit : 0);
}

/*
 * The profile's register list, written as the vendor driver writes it: SYSINTM
 * is kept and every interrupt masked until start; the hard mute is forced on.
 */
static int aw881xx_reg_load(struct aw881xx *aw, const u8 *data, unsigned int len)
{
	const u16 *words = (const u16 *)data;
	unsigned int i, val;
	u16 reg;
	int ret;

	if (!data || !len || (len % 4))
		return -EINVAL;

	for (i = 0; i < len / 2; i += 2) {
		reg = words[i];
		val = words[i + 1];

		switch (reg) {
		case AW881XX_SYSINTM_REG:
			aw->intmask = val;
			val = 0xffff;
			break;
		case AW881XX_MUTE_REG:
			val |= AW881XX_HMUTE;
			break;
		}

		ret = regmap_write(aw->regmap, reg, val);
		if (ret)
			return ret;
	}

	ret = regmap_read(aw->regmap, AW881XX_VOL_REG, &val);
	if (ret)
		return ret;
	aw->aw_dev->volume_desc.init_volume = aw881xx_reg_to_vol(val);

	ret = regmap_read(aw->regmap, AW881XX_SYSCTRL_REG, &val);
	if (ret)
		return ret;
	aw->dsp_work = !(val & AW881XX_DSPBY);

	return 0;
}

/* VCALB scales the DSP's voltage sense by the part's current and voltage trims */
static int aw881xx_set_vcalb(struct aw881xx *aw)
{
	unsigned int itrim, vtrim;
	int icalk, vcalk, vcalb;
	int ret;

	ret = regmap_read(aw->regmap, AW881XX_ITRIM_REG, &itrim);
	if (ret)
		return ret;
	ret = regmap_read(aw->regmap, AW881XX_VTRIM_REG, &vtrim);
	if (ret)
		return ret;

	icalk = 1000 + 2 * sign_extend32(itrim & 0xff, 7);
	vcalk = 1000 + 5 * sign_extend32(vtrim >> 10, 5);
	if (icalk == 0 || (vcalk & 0xffff) == 0)
		return -EINVAL;

	vcalb = vcalk * AW881XX_VCALB_FACTOR / icalk;
	dev_dbg(aw->aw_dev->dev, "trim 0x%04x 0x%04x: icalk %d vcalk %d vcalb 0x%04x\n",
		itrim, vtrim, icalk, vcalk, vcalb & 0xffff);

	return aw881xx_dsp_write(aw, AW881XX_DSP_VCALB_ADDR, vcalb);
}

static int aw881xx_fw_update(struct aw881xx *aw)
{
	struct aw_device *aw_dev = aw->aw_dev;
	struct aw_sec_data_desc *sec;
	unsigned int vmax;
	int ret;

	if (aw_dev->prof_index >= aw_dev->prof_info.count)
		return -EINVAL;
	sec = aw_dev->prof_info.prof_desc[aw_dev->prof_index].sec_desc;

	ret = aw881xx_reg_load(aw, sec[AW88395_DATA_TYPE_REG].data,
			       sec[AW88395_DATA_TYPE_REG].len);
	if (ret) {
		dev_err(aw_dev->dev, "register list: %d\n", ret);
		return ret;
	}

	/*
	 * A profile that bypasses the DSP (a register-only HDR_REG profile)
	 * carries no DSP firmware or config: there is nothing to write.
	 */
	if (!aw->dsp_work) {
		aw->fw_loaded = true;
		aw_dev->prof_cur = aw_dev->prof_index;
		return 0;
	}

	/* DSP bypassed, its memory on the oscillator clock while it is written */
	aw881xx_sysctrl(aw, AW881XX_DSPBY, true);
	regmap_update_bits(aw->regmap, AW881XX_MEMCLK_REG, AW881XX_MEMCLK_PLL, 0);

	ret = aw881xx_dsp_load(aw, sec[AW88395_DATA_TYPE_DSP_FW].data,
			       sec[AW88395_DATA_TYPE_DSP_FW].len, AW881XX_DSP_FW_ADDR);
	if (ret) {
		dev_err(aw_dev->dev, "DSP firmware: %d\n", ret);
		goto out;
	}
	aw->fw_loaded = true;

	ret = aw881xx_dsp_load(aw, sec[AW88395_DATA_TYPE_DSP_CFG].data,
			       sec[AW88395_DATA_TYPE_DSP_CFG].len, AW881XX_DSP_CFG_ADDR);
	if (ret) {
		dev_err(aw_dev->dev, "DSP config: %d\n", ret);
		goto out;
	}

	ret = aw881xx_set_vcalb(aw);
	if (ret) {
		dev_err(aw_dev->dev, "VCALB: %d\n", ret);
		goto out;
	}

	if (!aw881xx_dsp_read(aw, AW881XX_DSP_VMAX_ADDR, &vmax))
		aw_dev->vmax_desc.init_vmax = vmax;

	aw_dev->prof_cur = aw_dev->prof_index;
out:
	regmap_update_bits(aw->regmap, AW881XX_MEMCLK_REG, AW881XX_MEMCLK_PLL,
			   AW881XX_MEMCLK_PLL);
	return ret;
}

static int aw881xx_check_sysst(struct aw881xx *aw)
{
	unsigned int st = 0;
	int i;

	for (i = 0; i < AW881XX_SYSST_RETRIES; i++) {
		if (!regmap_read(aw->regmap, AW881XX_SYSST_REG, &st) &&
		    (st & AW881XX_SYSST_CHECK_MASK) == AW881XX_SYSST_CHECK)
			return 0;
		usleep_range(2000, 2010);
	}
	dev_err(aw->aw_dev->dev, "SYSST 0x%04x, want 0x%04x under 0x%04x\n",
		st, AW881XX_SYSST_CHECK, AW881XX_SYSST_CHECK_MASK);

	return -ETIMEDOUT;
}

static int aw881xx_dsp_check(struct aw881xx *aw)
{
	unsigned int wdt = 0;
	int i;

	if (!aw->dsp_work)
		return 0;

	aw881xx_sysctrl(aw, AW881XX_DSPBY, true);
	aw881xx_sysctrl(aw, AW881XX_DSPBY, false);
	usleep_range(1000, 1010);
	for (i = 0; i < AW881XX_DSP_CHECK_RETRIES; i++) {
		if (!regmap_read(aw->regmap, AW881XX_WDT_REG, &wdt) && wdt)
			return 0;
		usleep_range(2000, 2010);
	}
	dev_err(aw->aw_dev->dev, "DSP not running (0x42 reads 0)\n");

	return -EIO;
}

static void aw881xx_clear_int(struct aw881xx *aw)
{
	unsigned int val;

	regmap_read(aw->regmap, AW881XX_SYSINT_REG, &val);
	regmap_read(aw->regmap, AW881XX_SYSINT_REG, &val);
}

static int aw881xx_dev_start(struct aw881xx *aw)
{
	struct aw_device *aw_dev = aw->aw_dev;
	unsigned int st;
	int ret;

	if (aw_dev->status == AW88395_DEV_PW_ON)
		return 0;

	aw881xx_sysctrl(aw, AW881XX_PWDN, false);
	usleep_range(2000, 2010);

	ret = regmap_read(aw->regmap, AW881XX_SYSST_REG, &st);
	if (ret || !(st & AW881XX_SYSST_PLLS)) {
		dev_err(aw_dev->dev, "PLL not locked, SYSST 0x%04x: no I2S clock?\n", st);
		ret = -EIO;
		goto pll_fail;
	}

	aw881xx_sysctrl(aw, AW881XX_AMPPD, false);
	usleep_range(1000, 1050);

	ret = aw881xx_check_sysst(aw);
	if (ret)
		goto sysst_fail;

	ret = aw881xx_dsp_check(aw);
	if (ret)
		goto sysst_fail;

	regmap_update_bits(aw->regmap, AW881XX_I2SCTRL_REG, AW881XX_I2SEN, AW881XX_I2SEN);
	aw881xx_clear_int(aw);
	regmap_write(aw->regmap, AW881XX_SYSINTM_REG, aw->intmask);
	aw881xx_mute(aw, false);
	aw_dev->status = AW88395_DEV_PW_ON;

	return 0;

sysst_fail:
	aw881xx_sysctrl(aw, AW881XX_AMPPD, true);
pll_fail:
	aw881xx_sysctrl(aw, AW881XX_PWDN, true);
	aw_dev->status = AW88395_DEV_PW_OFF;

	return ret;
}

static void aw881xx_dev_stop(struct aw881xx *aw)
{
	struct aw_device *aw_dev = aw->aw_dev;

	if (aw_dev->status == AW88395_DEV_PW_OFF)
		return;
	aw_dev->status = AW88395_DEV_PW_OFF;

	regmap_write(aw->regmap, AW881XX_SYSINTM_REG, 0xffff);
	aw881xx_clear_int(aw);
	aw881xx_mute(aw, true);
	regmap_update_bits(aw->regmap, AW881XX_I2SCTRL_REG, AW881XX_I2SEN, 0);
	usleep_range(1100, 1150);
	aw881xx_sysctrl(aw, AW881XX_AMPPD, true);
	aw881xx_sysctrl(aw, AW881XX_PWDN, true);
}

static void aw881xx_start_pa(struct aw881xx *aw)
{
	struct aw_device *aw_dev = aw->aw_dev;
	int i, ret;

	for (i = 0; i < AW881XX_START_RETRIES; i++) {
		if (!aw->fw_loaded || aw_dev->prof_cur != aw_dev->prof_index) {
			ret = aw881xx_fw_update(aw);
			if (ret)
				continue;
		}
		ret = aw881xx_dev_start(aw);
		if (!ret)
			return;
		/* the next attempt reloads the profile from scratch */
		aw->fw_loaded = false;
	}
	dev_err(aw_dev->dev, "start failed after %d attempts: %d\n", i, ret);
}

static void aw881xx_start_work(struct work_struct *work)
{
	struct aw881xx *aw = container_of(work, struct aw881xx, start_work.work);

	guard(mutex)(&aw->lock);
	aw881xx_start_pa(aw);
}

static int aw881xx_playback_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *k, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aw881xx *aw = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (aw->aw_dev->fw_status == AW88395_DEV_FW_OK)
			/* after the CPU DAI starts the bit clock the PLL locks to */
			queue_delayed_work(system_dfl_wq, &aw->start_work, msecs_to_jiffies(10));
		break;
	case SND_SOC_DAPM_POST_PMD:
		cancel_delayed_work_sync(&aw->start_work);
		scoped_guard(mutex, &aw->lock)
			aw881xx_dev_stop(aw);
		break;
	}

	return 0;
}

static int aw881xx_volume_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *uc)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw881xx *aw = snd_soc_component_get_drvdata(component);

	uc->value.integer.value[0] = aw->aw_dev->volume_desc.ctl_volume;

	return 0;
}

static int aw881xx_volume_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *uc)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw881xx *aw = snd_soc_component_get_drvdata(component);
	struct aw_volume_desc *desc = &aw->aw_dev->volume_desc;
	long val = uc->value.integer.value[0];

	if (val < 0 || val > AW881XX_MUTE_VOL)
		return -EINVAL;
	if (desc->ctl_volume == val)
		return 0;

	guard(mutex)(&aw->lock);
	desc->ctl_volume = val;
	if (aw->aw_dev->status == AW88395_DEV_PW_ON)
		aw881xx_set_volume(aw, val);

	return 1;
}

static int aw881xx_profile_info(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_info *uinfo)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw881xx *aw = snd_soc_component_get_drvdata(component);
	struct aw_prof_info *info = &aw->aw_dev->prof_info;
	unsigned int item;

	uinfo->type = SNDRV_CTL_ELEM_TYPE_ENUMERATED;
	uinfo->count = 1;
	uinfo->value.enumerated.items = max(info->count, 0);
	if (info->count <= 0 || !info->prof_name_list)
		return 0;

	item = min_t(unsigned int, uinfo->value.enumerated.item, info->count - 1);
	uinfo->value.enumerated.item = item;
	strscpy(uinfo->value.enumerated.name,
		info->prof_name_list[info->prof_desc[item].id]);

	return 0;
}

static int aw881xx_profile_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *uc)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw881xx *aw = snd_soc_component_get_drvdata(component);

	uc->value.enumerated.item[0] = aw->aw_dev->prof_index;

	return 0;
}

static int aw881xx_profile_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *uc)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aw881xx *aw = snd_soc_component_get_drvdata(component);
	struct aw_device *aw_dev = aw->aw_dev;
	unsigned int index = uc->value.enumerated.item[0];

	if (index >= aw_dev->prof_info.count)
		return -EINVAL;
	if (index == aw_dev->prof_index)
		return 0;

	guard(mutex)(&aw->lock);
	aw_dev->prof_index = index;
	if (aw_dev->status == AW88395_DEV_PW_ON) {
		aw881xx_dev_stop(aw);
		aw881xx_start_pa(aw);
	}

	return 1;
}

static const struct snd_kcontrol_new aw881xx_controls[] = {
	/* attenuation in 0.5 dB steps: 0 is the profile's level, 180 is muted */
	SOC_SINGLE_EXT("PCM Playback Volume", SND_SOC_NOPM, 0, AW881XX_MUTE_VOL, 0,
		       aw881xx_volume_get, aw881xx_volume_put),
	AW88395_PROFILE_EXT("Profile Set", aw881xx_profile_info,
			    aw881xx_profile_get, aw881xx_profile_put),
};

static const struct snd_soc_dapm_widget aw881xx_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN_E("AIF_RX", "Speaker_Playback", 0, SND_SOC_NOPM, 0, 0,
			      aw881xx_playback_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("DAC Output"),
	SND_SOC_DAPM_AIF_OUT("AIF_TX", "Speaker_Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_INPUT("ADC Input"),
};

static const struct snd_soc_dapm_route aw881xx_routes[] = {
	{ "DAC Output", NULL, "AIF_RX" },
	{ "AIF_TX", NULL, "ADC Input" },
};

static struct snd_soc_dai_driver aw881xx_dai[] = {
	{
		.name = "aw881xx-aif",
		.playback = {
			.stream_name = "Speaker_Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = AW88395_RATES,
			.formats = AW88395_FORMATS,
		},
		.capture = {
			.stream_name = "Speaker_Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = AW88395_RATES,
			.formats = AW88395_FORMATS,
		},
	},
};

static int aw881xx_load_acf(struct aw881xx *aw)
{
	const struct firmware *fw __free(firmware) = NULL;
	struct aw_device *aw_dev = aw->aw_dev;
	int ret;

	aw_dev->fw_status = AW88395_DEV_FW_FAILED;
	aw->fw_loaded = false;

	/*
	 * The component is probed again on every card bind, and the library
	 * adds to prof_info: drop the previous file's profiles and copy first.
	 */
	if (aw_dev->prof_info.prof_desc)
		devm_kfree(aw_dev->dev, aw_dev->prof_info.prof_desc);
	aw_dev->prof_info.prof_desc = NULL;
	aw_dev->prof_info.count = 0;
	if (aw->aw_cfg)
		devm_kfree(aw_dev->dev, aw->aw_cfg);
	aw->aw_cfg = NULL;

	ret = request_firmware(&fw, AW881XX_ACF_FILE, aw_dev->dev);
	if (ret)
		return dev_err_probe(aw_dev->dev, ret, "no %s\n", AW881XX_ACF_FILE);

	aw->aw_cfg = devm_kzalloc(aw_dev->dev, struct_size(aw->aw_cfg, data, fw->size),
				  GFP_KERNEL);
	if (!aw->aw_cfg)
		return -ENOMEM;
	aw->aw_cfg->len = fw->size;
	memcpy(aw->aw_cfg->data, fw->data, fw->size);

	ret = aw88395_dev_load_acf_check(aw_dev, aw->aw_cfg);
	if (ret)
		return dev_err_probe(aw_dev->dev, ret, "%s fails its checks\n", AW881XX_ACF_FILE);

	/* sections are matched to this amplifier by I2C bus number and address */
	ret = aw88395_dev_cfg_load(aw_dev, aw->aw_cfg);
	if (ret)
		return dev_err_probe(aw_dev->dev, ret, "%s has no profile for this amplifier\n",
				     AW881XX_ACF_FILE);

	aw_dev->prof_index = 0;
	aw_dev->prof_cur = 0;
	aw_dev->fw_status = AW88395_DEV_FW_OK;
	dev_info(aw_dev->dev, "%s: %d profiles\n", AW881XX_ACF_FILE, aw_dev->prof_info.count);

	return 0;
}

static int aw881xx_component_probe(struct snd_soc_component *component)
{
	struct aw881xx *aw = snd_soc_component_get_drvdata(component);
	int ret;

	INIT_DELAYED_WORK(&aw->start_work, aw881xx_start_work);

	ret = aw881xx_load_acf(aw);
	if (ret)
		return ret;

	/* load the first profile now so a register or DSP fault shows at probe */
	guard(mutex)(&aw->lock);
	ret = aw881xx_fw_update(aw);
	aw->aw_dev->status = AW88395_DEV_PW_ON;
	aw881xx_dev_stop(aw);

	return ret;
}

static void aw881xx_component_remove(struct snd_soc_component *component)
{
	struct aw881xx *aw = snd_soc_component_get_drvdata(component);

	cancel_delayed_work_sync(&aw->start_work);
	guard(mutex)(&aw->lock);
	aw881xx_dev_stop(aw);
}

static const struct snd_soc_component_driver aw881xx_component = {
	.probe = aw881xx_component_probe,
	.remove = aw881xx_component_remove,
	.controls = aw881xx_controls,
	.num_controls = ARRAY_SIZE(aw881xx_controls),
	.dapm_widgets = aw881xx_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aw881xx_dapm_widgets),
	.dapm_routes = aw881xx_routes,
	.num_dapm_routes = ARRAY_SIZE(aw881xx_routes),
};

static int aw881xx_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct aw_device *aw_dev;
	struct aw881xx *aw;
	unsigned int id;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	aw_dev = devm_kzalloc(dev, sizeof(*aw_dev), GFP_KERNEL);
	if (!aw || !aw_dev)
		return -ENOMEM;
	aw->aw_dev = aw_dev;
	mutex_init(&aw->lock);
	i2c_set_clientdata(i2c, aw);

	/* pulse reset: the line is active low */
	aw->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(aw->reset))
		return dev_err_probe(dev, PTR_ERR(aw->reset), "reset GPIO\n");
	if (aw->reset) {
		usleep_range(1000, 1100);
		gpiod_set_value_cansleep(aw->reset, 0);
		usleep_range(2000, 2100);
	}

	aw->regmap = devm_regmap_init_i2c(i2c, &aw881xx_regmap_config);
	if (IS_ERR(aw->regmap))
		return dev_err_probe(dev, PTR_ERR(aw->regmap), "regmap\n");

	ret = regmap_read(aw->regmap, AW881XX_ID_REG, &id);
	if (ret)
		return dev_err_probe(dev, ret, "reading the chip ID\n");
	if (id != AW881XX_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "chip ID 0x%04x, not 0x%04x\n",
				     id, AW881XX_CHIP_ID);

	aw_dev->i2c = i2c;
	aw_dev->dev = dev;
	aw_dev->regmap = aw->regmap;
	aw_dev->chip_id = id;
	aw_dev->prof_info.prof_type = AW88395_DEV_NONE_TYPE_ID;
	aw_dev->status = AW88395_DEV_PW_OFF;
	aw_dev->fade_step = AW881XX_VOL_6DB_STEPS;
	aw_dev->fade_in_time = AW881XX_FADE_US;
	aw_dev->fade_out_time = AW881XX_FADE_US;
	aw_dev->volume_desc.mute_volume = AW881XX_MUTE_VOL;
	mutex_init(&aw_dev->dsp_lock);

	return devm_snd_soc_register_component(dev, &aw881xx_component,
					       aw881xx_dai, ARRAY_SIZE(aw881xx_dai));
}

static const struct i2c_device_id aw881xx_i2c_id[] = {
	{ "aw881xx" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw881xx_i2c_id);

static const struct of_device_id aw881xx_of_match[] = {
	{ .compatible = "awinic,aw881xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw881xx_of_match);

static struct i2c_driver aw881xx_i2c_driver = {
	.driver = {
		.name = "aw881xx",
		.of_match_table = aw881xx_of_match,
	},
	.probe = aw881xx_i2c_probe,
	.id_table = aw881xx_i2c_id,
};
module_i2c_driver(aw881xx_i2c_driver);

MODULE_DESCRIPTION("ASoC Awinic AW881xx smart amplifier driver");
MODULE_LICENSE("GPL");
