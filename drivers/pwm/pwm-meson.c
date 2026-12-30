// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/*
 * PWM controller driver for Amlogic Meson SoCs.
 *
 * This PWM is only a set of Gates, Dividers and Counters:
 * PWM output is achieved by calculating a clock that permits calculating
 * two periods (low and high). The counter then has to be set to switch after
 * N cycles for the first half period.
 * Partly the hardware has no "polarity" setting. This driver reverses the period
 * cycles (the low length is inverted with the high length) for
 * PWM_POLARITY_INVERSED. This means that .get_state cannot read the polarity
 * from the hardware.
 * Setting the duty cycle will disable and re-enable the PWM output.
 * Disabling the PWM stops the output immediately (without waiting for the
 * current period to complete first).
 *
 * The public S912 (GXM) datasheet contains some documentation for this PWM
 * controller starting on page 543:
 * https://dl.khadas.com/Hardware/VIM2/Datasheet/S912_Datasheet_V0.220170314publicversion-Wesion.pdf
 * An updated version of this IP block is found in S922X (G12B) SoCs. The
 * datasheet contains the description for this IP block revision starting at
 * page 1084:
 * https://dn.odroid.com/S922X/ODROID-N2/Datasheet/S922X_Public_Datasheet_V0.2.pdf
 *
 * Copyright (c) 2016 BayLibre, SAS.
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2014 Amlogic, Inc.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#define REG_PWM_A		0x0
#define REG_PWM_B		0x4
#define PWM_LOW_MASK		GENMASK(15, 0)
#define PWM_HIGH_MASK		GENMASK(31, 16)

#define REG_MISC_AB		0x8
#define MISC_B_CLK_EN_SHIFT	23
#define MISC_A_CLK_EN_SHIFT	15
#define MISC_CLK_DIV_WIDTH	7
#define MISC_B_CLK_DIV_SHIFT	16
#define MISC_A_CLK_DIV_SHIFT	8
#define MISC_B_CLK_SEL_SHIFT	6
#define MISC_A_CLK_SEL_SHIFT	4
#define MISC_CLK_SEL_MASK	0x3
#define MISC_B_CONSTANT_EN	BIT(29)
#define MISC_A_CONSTANT_EN	BIT(28)
#define MISC_B_INVERT_EN	BIT(27)
#define MISC_A_INVERT_EN	BIT(26)
#define MISC_B2_EN		BIT(25)
#define MISC_A2_EN		BIT(24)
#define MISC_B_EN		BIT(1)
#define MISC_A_EN		BIT(0)

/* Additional bank registers (0x0c..0x1c, present on G12/SM1 banks) */
#define REG_DS_AB		0xc
#define DS_B_EN			BIT(31)
#define DS_B_MASK		GENMASK(30, 16)
#define DS_A_EN			BIT(15)
#define DS_A_MASK		GENMASK(14, 0)

#define REG_TIME_AB		0x10
#define TIME_A_MASK		GENMASK(31, 24)
#define TIME_B_MASK		GENMASK(23, 16)
#define TIME_A2_MASK		GENMASK(15, 8)
#define TIME_B2_MASK		GENMASK(7, 0)

#define REG_PWM_A2		0x14
#define REG_PWM_B2		0x18

#define REG_BLINK_AB		0x1c
#define BLINK_B_EN		BIT(9)
#define BLINK_A_EN		BIT(8)
#define BLINK_B_TIMES_MASK	GENMASK(7, 4)
#define BLINK_A_TIMES_MASK	GENMASK(3, 0)

/* First argument of the SM_PWM_I2C_SET call, then its PWM operations */
#define SM_TYPE_PWM		0
#define SM_PWM_ENABLE		0
#define SM_PWM_DISABLE		2
#define SM_PWM_CONSTANT_ON	4
#define SM_PWM_CONSTANT_OFF	5

#define MESON_NUM_PWMS		2
#define MESON_NUM_MUX_PARENTS	4

static struct meson_pwm_channel_data {
	u8		reg_offset;
	u8		clk_sel_shift;
	u8		clk_div_shift;
	u8		clk_en_shift;
	u32		pwm_en_mask;
	u32		const_en_mask;
	u32		inv_en_mask;
} meson_pwm_per_channel_data[MESON_NUM_PWMS] = {
	{
		.reg_offset	= REG_PWM_A,
		.clk_sel_shift	= MISC_A_CLK_SEL_SHIFT,
		.clk_div_shift	= MISC_A_CLK_DIV_SHIFT,
		.clk_en_shift	= MISC_A_CLK_EN_SHIFT,
		.pwm_en_mask	= MISC_A_EN,
		.const_en_mask	= MISC_A_CONSTANT_EN,
		.inv_en_mask	= MISC_A_INVERT_EN,
	},
	{
		.reg_offset	= REG_PWM_B,
		.clk_sel_shift	= MISC_B_CLK_SEL_SHIFT,
		.clk_div_shift	= MISC_B_CLK_DIV_SHIFT,
		.clk_en_shift	= MISC_B_CLK_EN_SHIFT,
		.pwm_en_mask	= MISC_B_EN,
		.const_en_mask	= MISC_B_CONSTANT_EN,
		.inv_en_mask	= MISC_B_INVERT_EN,
	}
};

struct meson_pwm_channel {
	unsigned long rate;
	/*
	 * The last clk_round_rate() request and its answer. A pwm-regulator
	 * changes only the duty cycle, so the period, and with it the rate to
	 * round, repeats on every voltage step; rounding searches every divider
	 * value across the mux inputs, which costs hundreds of microseconds.
	 */
	unsigned long round_req;
	long round_rate;
	unsigned int hi;
	unsigned int lo;
	bool constant;
	bool inverted;

	struct clk_mux mux;
	struct clk_divider div;
	struct clk_gate gate;
	struct clk *clk;
};

struct meson_pwm_data {
	const char *const parent_names[MESON_NUM_MUX_PARENTS];
	int (*channels_init)(struct pwm_chip *chip);
	bool has_constant;
	bool has_polarity;
	/* One output, and only the secure monitor can write the registers */
	bool secure;
};

struct meson_pwm {
	const struct meson_pwm_data *data;
	struct meson_pwm_channel channels[MESON_NUM_PWMS];
	void __iomem *base;
	/*
	 * Protects register (write) access to the REG_MISC_AB register
	 * that is shared between the two PWMs.
	 */
	spinlock_t lock;
	/* Channels the firmware drives, DT "amlogic,reserved-channels" */
	unsigned long reserved;
	struct meson_sm_firmware *sm_fw;
	u32 sm_index;
};

static inline struct meson_pwm *to_meson_pwm(struct pwm_chip *chip)
{
	return pwmchip_get_drvdata(chip);
}

static int meson_pwm_request(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct meson_pwm_channel *channel = &meson->channels[pwm->hwpwm];
	struct device *dev = pwmchip_parent(chip);
	int err;

	/*
	 * Even a request that changes nothing ends in meson_pwm_free(), which
	 * gates the channel's clock and so stops the firmware's output.
	 */
	if (test_bit(pwm->hwpwm, &meson->reserved))
		return -EBUSY;

	err = clk_prepare_enable(channel->clk);
	if (err < 0) {
		dev_err(dev, "failed to enable clock %s: %d\n",
			__clk_get_name(channel->clk), err);
		return err;
	}

	return 0;
}

static void meson_pwm_free(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct meson_pwm_channel *channel = &meson->channels[pwm->hwpwm];

	clk_disable_unprepare(channel->clk);
}

static int meson_pwm_calc(struct pwm_chip *chip, struct pwm_device *pwm,
			  const struct pwm_state *state)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct meson_pwm_channel *channel = &meson->channels[pwm->hwpwm];
	unsigned int cnt, duty_cnt;
	long fin_freq;
	u64 duty, period, freq;

	duty = state->duty_cycle;
	period = state->period;

	/*
	 * Note this is wrong. The result is an output wave that isn't really
	 * inverted and so is wrongly identified by .get_state as normal.
	 * Fixing this needs some care however as some machines might rely on
	 * this.
	 */
	if (state->polarity == PWM_POLARITY_INVERSED && !meson->data->has_polarity)
		duty = period - duty;

	freq = div64_u64(NSEC_PER_SEC * 0xffffULL, period);
	if (freq > ULONG_MAX)
		freq = ULONG_MAX;

	/*
	 * The mux inputs are fixed-rate clocks, so the same request rounds to
	 * the same rate: reuse the last answer.
	 */
	if (channel->round_rate > 0 && channel->round_req == freq) {
		fin_freq = channel->round_rate;
	} else {
		fin_freq = clk_round_rate(channel->clk, freq);
		if (fin_freq <= 0) {
			dev_err(pwmchip_parent(chip),
				"invalid source clock frequency %llu\n", freq);
			return fin_freq ? fin_freq : -EINVAL;
		}
		channel->round_req = freq;
		channel->round_rate = fin_freq;
	}

	dev_dbg(pwmchip_parent(chip), "fin_freq: %ld Hz\n", fin_freq);

	cnt = mul_u64_u64_div_u64(fin_freq, period, NSEC_PER_SEC);
	if (cnt > 0xffff) {
		dev_err(pwmchip_parent(chip), "unable to get period cnt\n");
		return -EINVAL;
	}

	dev_dbg(pwmchip_parent(chip), "period=%llu cnt=%u\n", period, cnt);

	if (duty == period) {
		channel->hi = cnt;
		channel->lo = 0;
		channel->constant = true;
	} else if (duty == 0) {
		channel->hi = 0;
		channel->lo = cnt;
		channel->constant = true;
	} else {
		duty_cnt = mul_u64_u64_div_u64(fin_freq, duty, NSEC_PER_SEC);

		dev_dbg(pwmchip_parent(chip), "duty=%llu duty_cnt=%u\n", duty, duty_cnt);

		channel->hi = duty_cnt;
		channel->lo = cnt - duty_cnt;
		channel->constant = false;
	}

	channel->rate = fin_freq;

	return 0;
}

static void meson_pwm_enable(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct meson_pwm_channel *channel = &meson->channels[pwm->hwpwm];
	struct meson_pwm_channel_data *channel_data;
	unsigned long flags;
	u32 value;
	int err;

	channel_data = &meson_pwm_per_channel_data[pwm->hwpwm];

	err = clk_set_rate(channel->clk, channel->rate);
	if (err)
		dev_err(pwmchip_parent(chip), "setting clock rate failed\n");

	spin_lock_irqsave(&meson->lock, flags);

	value = FIELD_PREP(PWM_HIGH_MASK, channel->hi) |
		FIELD_PREP(PWM_LOW_MASK, channel->lo);
	writel(value, meson->base + channel_data->reg_offset);

	value = readl(meson->base + REG_MISC_AB);
	value |= channel_data->pwm_en_mask;

	if (meson->data->has_constant) {
		value &= ~channel_data->const_en_mask;
		if (channel->constant)
			value |= channel_data->const_en_mask;
	}

	if (meson->data->has_polarity) {
		value &= ~channel_data->inv_en_mask;
		if (channel->inverted)
			value |= channel_data->inv_en_mask;
	}

	writel(value, meson->base + REG_MISC_AB);

	spin_unlock_irqrestore(&meson->lock, flags);
}

static void meson_pwm_disable(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct meson_pwm_channel *channel = &meson->channels[pwm->hwpwm];
	struct meson_pwm_channel_data *channel_data;
	unsigned long flags;
	u32 value;

	channel_data = &meson_pwm_per_channel_data[pwm->hwpwm];

	spin_lock_irqsave(&meson->lock, flags);

	value = readl(meson->base + REG_MISC_AB);
	value &= ~channel_data->pwm_en_mask;

	if (meson->data->has_polarity) {
		value &= ~channel_data->inv_en_mask;
		if (channel->inverted)
			value |= channel_data->inv_en_mask;
	}

	writel(value, meson->base + REG_MISC_AB);

	spin_unlock_irqrestore(&meson->lock, flags);
}

static int meson_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			   const struct pwm_state *state)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct meson_pwm_channel *channel = &meson->channels[pwm->hwpwm];
	int err = 0;

	channel->inverted = (state->polarity == PWM_POLARITY_INVERSED);

	if (!state->enabled) {
		if (channel->inverted && !meson->data->has_polarity) {
			/*
			 * Some of IP block revisions don't have an "always high"
			 * setting which we can use for "inverted disabled".
			 * Instead we achieve this by setting mux parent with
			 * highest rate and minimum divider value, resulting
			 * in the shortest possible duration for one "count"
			 * and "period == duty_cycle". This results in a signal
			 * which is LOW for one "count", while being HIGH for
			 * the rest of the (so the signal is HIGH for slightly
			 * less than 100% of the period, but this is the best
			 * we can achieve).
			 */
			channel->rate = ULONG_MAX;
			channel->hi = ~0;
			channel->lo = 0;
			channel->constant = true;

			meson_pwm_enable(chip, pwm);
		} else {
			meson_pwm_disable(chip, pwm);
		}
	} else {
		err = meson_pwm_calc(chip, pwm, state);
		if (err < 0)
			return err;

		meson_pwm_enable(chip, pwm);
	}

	return 0;
}

static u64 meson_pwm_cnt_to_ns(unsigned long fin_freq, u32 cnt)
{
	return fin_freq ? div64_ul(NSEC_PER_SEC * (u64)cnt, fin_freq) : 0;
}

static int meson_pwm_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
			       struct pwm_state *state)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct meson_pwm_channel_data *channel_data;
	unsigned long fin_freq;
	unsigned int hi, lo;
	u32 value;

	channel_data = &meson_pwm_per_channel_data[pwm->hwpwm];
	fin_freq = clk_get_rate(meson->channels[pwm->hwpwm].clk);

	value = readl(meson->base + REG_MISC_AB);
	state->enabled = value & channel_data->pwm_en_mask;

	if (meson->data->has_polarity && (value & channel_data->inv_en_mask))
		state->polarity = PWM_POLARITY_INVERSED;
	else
		state->polarity = PWM_POLARITY_NORMAL;

	value = readl(meson->base + channel_data->reg_offset);
	lo = FIELD_GET(PWM_LOW_MASK, value);
	hi = FIELD_GET(PWM_HIGH_MASK, value);

	state->period = meson_pwm_cnt_to_ns(fin_freq, lo + hi);
	state->duty_cycle = meson_pwm_cnt_to_ns(fin_freq, hi);

	return 0;
}

static const struct pwm_ops meson_pwm_ops = {
	.request = meson_pwm_request,
	.free = meson_pwm_free,
	.apply = meson_pwm_apply,
	.get_state = meson_pwm_get_state,
};

static int meson_pwm_a9_call(struct meson_pwm *meson, u32 op, u32 value)
{
	return meson_sm_call(meson->sm_fw, SM_PWM_I2C_SET, NULL, SM_TYPE_PWM,
			     meson->sm_index, op, value, 0);
}

static int meson_pwm_a9_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			      const struct pwm_state *state)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	u32 value, misc, expected;
	unsigned long rate;
	u64 period, duty;
	bool constant;
	int err;

	/* The secure monitor has no call for the invert bit. */
	if (state->polarity != PWM_POLARITY_NORMAL)
		return -EINVAL;

	if (!state->enabled) {
		err = meson_pwm_a9_call(meson, SM_PWM_DISABLE, 0);
		if (err)
			return err;

		if (readl(meson->base + REG_MISC_AB) & MISC_A_EN) {
			dev_err(pwmchip_parent(chip), "output is still on\n");
			return -EIO;
		}

		return 0;
	}

	/*
	 * Leave the clock rate alone. Some outputs set the voltage of a running
	 * supply, and the clock cannot change together with the counts.
	 */
	rate = clk_get_rate(meson->channels[pwm->hwpwm].clk);
	if (!rate)
		return -EINVAL;

	period = mul_u64_u64_div_u64(rate, state->period, NSEC_PER_SEC);
	if (!period)
		return -EINVAL;
	period = min_t(u64, period, U16_MAX);
	duty = mul_u64_u64_div_u64(rate, state->duty_cycle, NSEC_PER_SEC);
	duty = min(duty, period);

	/* Each half lasts one count more than its field, except when constant. */
	constant = !duty || duty == period;
	if (constant)
		value = FIELD_PREP(PWM_HIGH_MASK, duty) |
			FIELD_PREP(PWM_LOW_MASK, period - duty);
	else
		value = FIELD_PREP(PWM_HIGH_MASK, duty - 1) |
			FIELD_PREP(PWM_LOW_MASK, period - duty - 1);
	expected = MISC_A_EN | (constant ? MISC_A_CONSTANT_EN : 0);

	/*
	 * Write nothing if the output already runs like this. pwm-regulator
	 * applies the boot state at probe, and that may be a live CPU supply.
	 */
	misc = readl(meson->base + REG_MISC_AB);
	if (readl(meson->base + REG_PWM_A) == value &&
	    (misc & (MISC_A_EN | MISC_A_CONSTANT_EN | MISC_A_INVERT_EN)) == expected)
		return 0;

	err = meson_pwm_a9_call(meson, SM_PWM_ENABLE, value);
	if (err)
		return err;

	err = meson_pwm_a9_call(meson, constant ? SM_PWM_CONSTANT_ON :
						  SM_PWM_CONSTANT_OFF, value);
	if (err)
		return err;

	/* What the call returns is not documented, so check the registers. */
	misc = readl(meson->base + REG_MISC_AB);
	if (readl(meson->base + REG_PWM_A) != value ||
	    (misc & (MISC_A_EN | MISC_A_CONSTANT_EN)) != expected) {
		dev_err(pwmchip_parent(chip),
			"secure monitor did not set the output\n");
		return -EIO;
	}

	return 0;
}

static int meson_pwm_a9_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
				  struct pwm_state *state)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	unsigned long rate = clk_get_rate(meson->channels[pwm->hwpwm].clk);
	u32 misc = readl(meson->base + REG_MISC_AB);
	u32 value = readl(meson->base + REG_PWM_A);
	u32 hi = FIELD_GET(PWM_HIGH_MASK, value);
	u32 lo = FIELD_GET(PWM_LOW_MASK, value);

	if (!rate)
		return -EINVAL;

	if (!(misc & MISC_A_CONSTANT_EN)) {
		hi++;
		lo++;
	}

	state->enabled = misc & MISC_A_EN;
	state->polarity = misc & MISC_A_INVERT_EN ? PWM_POLARITY_INVERSED :
						    PWM_POLARITY_NORMAL;
	/* Round up, so that applying this state gives the same counts. */
	state->period = DIV64_U64_ROUND_UP((u64)NSEC_PER_SEC * (hi + lo), rate);
	state->duty_cycle = DIV64_U64_ROUND_UP((u64)NSEC_PER_SEC * hi, rate);

	return 0;
}

static const struct pwm_ops meson_pwm_a9_ops = {
	.request = meson_pwm_request,
	.free = meson_pwm_free,
	.apply = meson_pwm_a9_apply,
	.get_state = meson_pwm_a9_get_state,
};

static int meson_pwm_init_clocks_meson8b(struct pwm_chip *chip,
					 struct clk_parent_data *mux_parent_data)
{
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct device *dev = pwmchip_parent(chip);
	unsigned int i;
	char name[255];
	int err;

	for (i = 0; i < MESON_NUM_PWMS; i++) {
		struct meson_pwm_channel *channel = &meson->channels[i];
		struct clk_parent_data div_parent = {}, gate_parent = {};
		struct clk_init_data init = {};

		snprintf(name, sizeof(name), "%s#mux%u", dev_name(dev), i);

		init.name = name;
		init.ops = &clk_mux_ops;
		init.flags = 0;
		init.parent_data = mux_parent_data;
		init.num_parents = MESON_NUM_MUX_PARENTS;

		channel->mux.reg = meson->base + REG_MISC_AB;
		channel->mux.shift =
				meson_pwm_per_channel_data[i].clk_sel_shift;
		channel->mux.mask = MISC_CLK_SEL_MASK;
		channel->mux.flags = 0;
		channel->mux.lock = &meson->lock;
		channel->mux.table = NULL;
		channel->mux.hw.init = &init;

		err = devm_clk_hw_register(dev, &channel->mux.hw);
		if (err)
			return dev_err_probe(dev, err,
					     "failed to register %s\n", name);

		snprintf(name, sizeof(name), "%s#div%u", dev_name(dev), i);

		init.name = name;
		init.ops = &clk_divider_ops;
		init.flags = CLK_SET_RATE_PARENT;
		div_parent.index = -1;
		div_parent.hw = &channel->mux.hw;
		init.parent_data = &div_parent;
		init.num_parents = 1;

		channel->div.reg = meson->base + REG_MISC_AB;
		channel->div.shift = meson_pwm_per_channel_data[i].clk_div_shift;
		channel->div.width = MISC_CLK_DIV_WIDTH;
		channel->div.hw.init = &init;
		channel->div.flags = 0;
		channel->div.lock = &meson->lock;

		err = devm_clk_hw_register(dev, &channel->div.hw);
		if (err)
			return dev_err_probe(dev, err,
					     "failed to register %s\n", name);

		snprintf(name, sizeof(name), "%s#gate%u", dev_name(dev), i);

		init.name = name;
		init.ops = &clk_gate_ops;
		init.flags = CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED;
		gate_parent.index = -1;
		gate_parent.hw = &channel->div.hw;
		init.parent_data = &gate_parent;
		init.num_parents = 1;

		channel->gate.reg = meson->base + REG_MISC_AB;
		channel->gate.bit_idx = meson_pwm_per_channel_data[i].clk_en_shift;
		channel->gate.hw.init = &init;
		channel->gate.flags = 0;
		channel->gate.lock = &meson->lock;

		err = devm_clk_hw_register(dev, &channel->gate.hw);
		if (err)
			return dev_err_probe(dev, err, "failed to register %s\n", name);

		channel->clk = devm_clk_hw_get_clk(dev, &channel->gate.hw, NULL);
		if (IS_ERR(channel->clk))
			return dev_err_probe(dev, PTR_ERR(channel->clk),
					     "failed to register %s\n", name);
	}

	return 0;
}

static int meson_pwm_init_channels_meson8b_legacy(struct pwm_chip *chip)
{
	struct clk_parent_data mux_parent_data[MESON_NUM_MUX_PARENTS] = {};
	struct meson_pwm *meson = to_meson_pwm(chip);
	int i;

	dev_warn_once(pwmchip_parent(chip),
		      "using obsolete compatible, please consider updating dt\n");

	for (i = 0; i < MESON_NUM_MUX_PARENTS; i++) {
		mux_parent_data[i].index = -1;
		mux_parent_data[i].name = meson->data->parent_names[i];
	}

	return meson_pwm_init_clocks_meson8b(chip, mux_parent_data);
}

static int meson_pwm_init_channels_meson8b_v2(struct pwm_chip *chip)
{
	struct clk_parent_data mux_parent_data[MESON_NUM_MUX_PARENTS] = {};
	struct device_node *np = pwmchip_parent(chip)->of_node;
	struct of_phandle_args args;
	int i;

	/*
	 * NOTE: Instead of relying on the hard coded names in the driver
	 * as the legacy version, this relies on DT to provide the list of
	 * clocks.
	 * For once, using input numbers actually makes more sense than names.
	 * Also DT requires clock-names to be explicitly ordered, so there is
	 * no point bothering with clock names in this case.
	 *
	 * An input the DT leaves out (a short "clocks" list) or marks absent
	 * (a <0> entry) gets no index: the clock core does not cache a failed
	 * parent lookup, so an indexed but missing input would be parsed from
	 * the DT again on every rate determination.
	 */
	for (i = 0; i < MESON_NUM_MUX_PARENTS; i++) {
		mux_parent_data[i].index = -1;
		if (of_parse_phandle_with_args(np, "clocks", "#clock-cells", i,
					       &args))
			continue;
		of_node_put(args.np);
		mux_parent_data[i].index = i;
	}

	return meson_pwm_init_clocks_meson8b(chip, mux_parent_data);
}

static void meson_pwm_s4_put_clk(void *data)
{
	struct clk *clk = data;

	clk_put(clk);
}

static int meson_pwm_init_channels_s4(struct pwm_chip *chip)
{
	struct device *dev = pwmchip_parent(chip);
	struct device_node *np = dev->of_node;
	struct meson_pwm *meson = to_meson_pwm(chip);
	int i, ret;

	for (i = 0; i < MESON_NUM_PWMS; i++) {
		meson->channels[i].clk = of_clk_get(np, i);
		if (IS_ERR(meson->channels[i].clk))
			return dev_err_probe(dev,
					     PTR_ERR(meson->channels[i].clk),
					     "Failed to get clk\n");

		ret = devm_add_action_or_reset(dev, meson_pwm_s4_put_clk,
					       meson->channels[i].clk);
		if (ret)
			return dev_err_probe(dev, ret,
					     "Failed to add clk_put action\n");
	}

	return 0;
}

static int meson_pwm_init_channels_a9(struct pwm_chip *chip)
{
	struct device *dev = pwmchip_parent(chip);
	struct meson_pwm *meson = to_meson_pwm(chip);
	struct of_phandle_args args;
	struct clk *clk;
	int ret;

	if (!IS_ENABLED(CONFIG_MESON_SM))
		return dev_err_probe(dev, -ENODEV, "needs CONFIG_MESON_SM\n");

	ret = of_parse_phandle_with_fixed_args(dev->of_node,
					       "amlogic,secure-monitor", 1, 0,
					       &args);
	if (ret)
		return dev_err_probe(dev, ret, "no secure monitor in the DT\n");

	meson->sm_index = args.args[0];
	meson->sm_fw = meson_sm_get(args.np);
	of_node_put(args.np);
	if (!meson->sm_fw)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "secure monitor is not ready\n");

	clk = devm_clk_get(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "Failed to get clk\n");
	meson->channels[0].clk = clk;

	/*
	 * The bootloader starts the PWMs that set the CPU and DRAM supplies.
	 * Hold the clock of a running output and never drop it, so that neither
	 * a consumer that lets go nor an unbind can stop it.
	 */
	if (readl(meson->base + REG_MISC_AB) & MISC_A_EN) {
		ret = clk_prepare_enable(clk);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to enable clk\n");
	}

	return 0;
}

static const struct meson_pwm_data pwm_meson8b_data = {
	.parent_names = { "xtal", NULL, "fclk_div4", "fclk_div3" },
	.channels_init = meson_pwm_init_channels_meson8b_legacy,
};

/*
 * Only the 2 first inputs of the GXBB AO PWMs are valid
 * The last 2 are grounded
 */
static const struct meson_pwm_data pwm_gxbb_ao_data = {
	.parent_names = { "xtal", "clk81", NULL, NULL },
	.channels_init = meson_pwm_init_channels_meson8b_legacy,
};

static const struct meson_pwm_data pwm_axg_ee_data = {
	.parent_names = { "xtal", "fclk_div5", "fclk_div4", "fclk_div3" },
	.channels_init = meson_pwm_init_channels_meson8b_legacy,
	.has_constant = true,
	.has_polarity = true,
};

static const struct meson_pwm_data pwm_axg_ao_data = {
	.parent_names = { "xtal", "axg_ao_clk81", "fclk_div4", "fclk_div5" },
	.channels_init = meson_pwm_init_channels_meson8b_legacy,
	.has_constant = true,
	.has_polarity = true,
};

static const struct meson_pwm_data pwm_g12a_ee_data = {
	.parent_names = { "xtal", NULL, "fclk_div4", "fclk_div3" },
	.channels_init = meson_pwm_init_channels_meson8b_legacy,
	.has_constant = true,
	.has_polarity = true,
};

static const struct meson_pwm_data pwm_g12a_ao_ab_data = {
	.parent_names = { "xtal", "g12a_ao_clk81", "fclk_div4", "fclk_div5" },
	.channels_init = meson_pwm_init_channels_meson8b_legacy,
	.has_constant = true,
	.has_polarity = true,
};

static const struct meson_pwm_data pwm_g12a_ao_cd_data = {
	.parent_names = { "xtal", "g12a_ao_clk81", NULL, NULL },
	.channels_init = meson_pwm_init_channels_meson8b_legacy,
	.has_constant = true,
	.has_polarity = true,
};

static const struct meson_pwm_data pwm_meson8_v2_data = {
	.channels_init = meson_pwm_init_channels_meson8b_v2,
};

static const struct meson_pwm_data pwm_meson_axg_v2_data = {
	.channels_init = meson_pwm_init_channels_meson8b_v2,
	.has_constant = true,
	.has_polarity = true,
};

static const struct meson_pwm_data pwm_s4_data = {
	.channels_init = meson_pwm_init_channels_s4,
	.has_constant = true,
	.has_polarity = true,
};

static const struct meson_pwm_data pwm_a9_data = {
	.channels_init = meson_pwm_init_channels_a9,
	.secure = true,
};

static const struct of_device_id meson_pwm_matches[] = {
	{
		.compatible = "amlogic,a9-pwm",
		.data = &pwm_a9_data
	}, {
		.compatible = "amlogic,meson8-pwm-v2",
		.data = &pwm_meson8_v2_data
	}, {
		.compatible = "amlogic,meson-axg-pwm-v2",
		.data = &pwm_meson_axg_v2_data
	}, {
		.compatible = "amlogic,meson-g12-pwm-v2",
		.data = &pwm_meson_axg_v2_data
	},

	/* The following compatibles are obsolete */
	{
		.compatible = "amlogic,meson8b-pwm",
		.data = &pwm_meson8b_data
	},
	{
		.compatible = "amlogic,meson-gxbb-pwm",
		.data = &pwm_meson8b_data
	},
	{
		.compatible = "amlogic,meson-gxbb-ao-pwm",
		.data = &pwm_gxbb_ao_data
	},
	{
		.compatible = "amlogic,meson-axg-ee-pwm",
		.data = &pwm_axg_ee_data
	},
	{
		.compatible = "amlogic,meson-axg-ao-pwm",
		.data = &pwm_axg_ao_data
	},
	{
		.compatible = "amlogic,meson-g12a-ee-pwm",
		.data = &pwm_g12a_ee_data
	},
	{
		.compatible = "amlogic,meson-g12a-ao-pwm-ab",
		.data = &pwm_g12a_ao_ab_data
	},
	{
		.compatible = "amlogic,meson-g12a-ao-pwm-cd",
		.data = &pwm_g12a_ao_cd_data
	},
	{
		.compatible = "amlogic,meson-s4-pwm",
		.data = &pwm_s4_data
	},
	{ }
};
MODULE_DEVICE_TABLE(of, meson_pwm_matches);

static int meson_pwm_get_reserved(struct device *dev, struct meson_pwm *meson)
{
	u32 channels[MESON_NUM_PWMS];
	int i, n;

	if (!of_property_present(dev->of_node, "amlogic,reserved-channels"))
		return 0;

	n = of_property_read_variable_u32_array(dev->of_node,
						"amlogic,reserved-channels",
						channels, 1, MESON_NUM_PWMS);
	if (n < 0)
		return dev_err_probe(dev, n, "invalid amlogic,reserved-channels\n");

	for (i = 0; i < n; i++) {
		if (channels[i] >= MESON_NUM_PWMS)
			return dev_err_probe(dev, -EINVAL,
					     "no channel %u to reserve\n",
					     channels[i]);
		__set_bit(channels[i], &meson->reserved);
	}

	return 0;
}

static int meson_pwm_probe(struct platform_device *pdev)
{
	const struct meson_pwm_data *data = of_device_get_match_data(&pdev->dev);
	struct pwm_chip *chip;
	struct meson_pwm *meson;
	int err;

	chip = devm_pwmchip_alloc(&pdev->dev, data->secure ? 1 : MESON_NUM_PWMS,
				  sizeof(*meson));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	meson = to_meson_pwm(chip);

	meson->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(meson->base))
		return PTR_ERR(meson->base);

	spin_lock_init(&meson->lock);
	chip->ops = data->secure ? &meson_pwm_a9_ops : &meson_pwm_ops;

	meson->data = data;

	err = meson_pwm_get_reserved(&pdev->dev, meson);
	if (err)
		return err;

	err = meson->data->channels_init(chip);
	if (err < 0)
		return err;

	err = devm_pwmchip_add(&pdev->dev, chip);
	if (err < 0)
		return dev_err_probe(&pdev->dev, err,
				     "failed to register PWM chip\n");

	return 0;
}

static struct platform_driver meson_pwm_driver = {
	.driver = {
		.name = "meson-pwm",
		.of_match_table = meson_pwm_matches,
	},
	.probe = meson_pwm_probe,
};
module_platform_driver(meson_pwm_driver);

MODULE_DESCRIPTION("Amlogic Meson PWM Generator driver");
MODULE_AUTHOR("Neil Armstrong <narmstrong@baylibre.com>");
MODULE_LICENSE("Dual BSD/GPL");
