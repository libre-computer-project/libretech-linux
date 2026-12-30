// SPDX-License-Identifier: GPL-2.0+
/*
 * The clocks of the engines when the SoC gets hot.
 *
 * The thermal framework asks for another state up to several times a second,
 * at any moment.  A change in the middle of a picture ends MPEG-4 streams
 * early, so a request is only noted here:
 *
 *  - A slower clock is set between two pictures, by amvdec_clock_point(), or
 *    after clk_wait_ms when no picture ends (a paused stream, no session).
 *  - A faster clock is set one state at a time, each after cool_hold_ms.
 *
 * The change itself never leaves an engine without a clean clock, see
 * amvdec_clk_switch().
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#include "hcodec.h"
#include "vdec_1.h"
#include "vdec_clock.h"
#include "vdec_hevc.h"

static unsigned int cool_hold_ms = 2000;
module_param(cool_hold_ms, uint, 0644);
MODULE_PARM_DESC(cool_hold_ms,
		 "After heat: ms before each step to a faster clock, 0 = at once (default=2000)");

static unsigned int clk_wait_ms = 300;
module_param(clk_wait_ms, uint, 0644);
MODULE_PARM_DESC(clk_wait_ms,
		 "A clock change waits this long for the end of a picture, ms (default=300)");

/*
 * fclk_div2p5 / 1, 2, 3, 4 on G12A and later.  GXL has no such parent, its
 * clocks come from the closest rate the clock framework finds.
 */
static const unsigned long vdec_cooling_rates[] = {
	800000000,	/* state 0: max */
	400000000,	/* state 1 */
	267000000,	/* state 2 */
	200000000,	/* state 3 */
};

#define VDEC_COOLING_MAX_STATE (ARRAY_SIZE(vdec_cooling_rates) - 1)

unsigned long amvdec_clock_rate(struct amvdec_core *core)
{
	return vdec_cooling_rates[READ_ONCE(core->clk_state)];
}

/*
 * Each engine has two clocks and a switch between them that makes no short
 * pulse.  The clock framework knows the first ones only (HHI_VDEC_CLK_CNTL,
 * HHI_VDEC2_CLK_CNTL); the second ones have the same fields, two registers on.
 */
#define HHI_VDEC_CLK_CNTL	0x1e0
#define HHI_VDEC2_CLK_CNTL	0x1e4
#define HHI_VDEC_SECOND		0x8		/* to HHI_VDEC3/4_CLK_CNTL */
#define HHI_CLK_FIELDS		0xe7f		/* source [11:9], divider [6:0] */
#define HHI_CLK_GATE		BIT(8)
#define HHI_CLK_USE_SECOND	BIT(15)		/* in the second register */

static const struct {
	u32 reg;
	u32 shift;
} vdec_clks[] = {
	[VDEC_CLK_1]		= { HHI_VDEC_CLK_CNTL, 0 },
	[VDEC_CLK_HCODEC]	= { HHI_VDEC_CLK_CNTL, 16 },
	[VDEC_CLK_HEVCF]	= { HHI_VDEC2_CLK_CNTL, 0 },
	[VDEC_CLK_HEVC]		= { HHI_VDEC2_CLK_CNTL, 16 },
};

/*
 * amvdec_clk_switch - give a running engine another clock rate
 *
 * clk_set_rate() writes source and divider one after the other: between the two
 * the rate can be higher than both (733 MHz / 1 to 800 / 2 passes 800 / 1), and
 * neither write waits for the clock.  So let the engine run from its
 * second clock meanwhile, at the old rate.  The BSP's clock driver has the same
 * two clocks and switch for each engine.
 *
 * Called with hw_lock held: the engine is not powered on or off meanwhile.
 */
void amvdec_clk_switch(struct amvdec_core *core, struct clk *clk,
		       enum vdec_clk_id id, unsigned long rate)
{
	u32 shift = vdec_clks[id].shift;
	u32 second = vdec_clks[id].reg + HHI_VDEC_SECOND;
	struct clk *source;
	u32 val;

	if (!clk || clk_round_rate(clk, rate) == clk_get_rate(clk))
		return;

	if (!core->hhi || !__clk_is_enabled(clk)) {
		clk_set_rate(clk, rate);
		return;
	}

	/* gate -> divider -> source; nobody else may keep the old one on */
	source = clk_get_parent(clk_get_parent(clk_get_parent(clk)));
	if (!source || clk_prepare_enable(source)) {
		dev_warn(core->dev, "clock %u: no source, stays at %lu MHz\n", id,
			 clk_get_rate(clk) / 1000000);
		return;
	}

	regmap_read(core->hhi, vdec_clks[id].reg, &val);
	regmap_update_bits(core->hhi, second,
			   (HHI_CLK_FIELDS | HHI_CLK_GATE) << shift,
			   val & (HHI_CLK_FIELDS << shift));
	regmap_update_bits(core->hhi, second, HHI_CLK_GATE << shift,
			   HHI_CLK_GATE << shift);
	udelay(5);
	regmap_update_bits(core->hhi, second, HHI_CLK_USE_SECOND << shift,
			   HHI_CLK_USE_SECOND << shift);
	udelay(5);

	clk_disable(clk);
	clk_set_rate(clk, rate);
	if (clk_enable(clk)) {
		/* the second clock stays in use, and its source on */
		dev_err(core->dev, "clock %u does not come back\n", id);
		return;
	}
	udelay(5);

	regmap_update_bits(core->hhi, second, HHI_CLK_USE_SECOND << shift, 0);
	udelay(5);
	regmap_update_bits(core->hhi, second, HHI_CLK_GATE << shift, 0);

	clk_disable_unprepare(source);
}

/* Called with hw_lock held */
static void vdec_clk_apply(struct amvdec_core *core, unsigned int which,
			   const char *when)
{
	unsigned long state, rate;

	if (!test_and_clear_bit(which, &core->clk_pending))
		return;

	state = READ_ONCE(core->clk_state);
	rate = vdec_cooling_rates[state];

	if (which == VDEC_CLK_ENCODER) {
		hcodec_thermal_update(core, rate);
		return;
	}

	/* a VDEC_1 decode uses the HEVC core's clocks too, for its DC cache */
	vdec_1_thermal_update(core, rate);
	vdec_hevc_thermal_update(core, rate);
	dev_info(core->dev, "thermal throttle: state %lu -> %lu MHz, %s\n",
		 state, rate / 1000000, when);
}

/*
 * amvdec_clock_point - the decoder is between two pictures
 *
 * The codecs call this from the threaded interrupt handler, where the firmware
 * waits for the driver or has just ended a picture.  Sets a clock that heat
 * asked for.  Never waits for hw_lock: then the next picture does it.
 */
void amvdec_clock_point(struct amvdec_core *core)
{
	if (!test_bit(VDEC_CLK_DECODER, &core->clk_pending) ||
	    !mutex_trylock(&core->hw_lock))
		return;

	vdec_clk_apply(core, VDEC_CLK_DECODER, "between pictures");
	mutex_unlock(&core->hw_lock);
}
EXPORT_SYMBOL_GPL(amvdec_clock_point);

/* Before an encode starts.  Called with hw_lock held. */
void amvdec_encoder_clock_point(struct amvdec_core *core)
{
	vdec_clk_apply(core, VDEC_CLK_ENCODER, "");
}

/*
 * No picture ended in time, or no engine is in use.  A decode or encode may be
 * in flight: then amvdec_clk_switch() alone makes the change safe.
 */
static void vdec_clk_wait_work(struct work_struct *work)
{
	struct amvdec_core *core = container_of(work, struct amvdec_core,
						clk_wait_work.work);
	unsigned long wait = msecs_to_jiffies(clk_wait_ms);
	bool used = READ_ONCE(core->cur_sess) || READ_ONCE(core->enc_job_ctx);
	bool again = false;
	unsigned int i;

	mutex_lock(&core->hw_lock);
	for (i = 0; i < ARRAY_SIZE(core->clk_since); i++) {
		/* the change that this work was for may be made, and this one new */
		if (used && test_bit(i, &core->clk_pending) &&
		    time_before(jiffies, READ_ONCE(core->clk_since[i]) + wait))
			again = true;
		else
			vdec_clk_apply(core, i, used ? "no picture" : "idle");
	}
	mutex_unlock(&core->hw_lock);

	if (again)
		schedule_delayed_work(&core->clk_wait_work, wait / 4 + 1);
}

/* Called with clk_state_lock held */
static void vdec_clk_set_state(struct amvdec_core *core, unsigned long state)
{
	bool used = READ_ONCE(core->cur_sess) || READ_ONCE(core->enc_job_ctx);
	unsigned int i;

	WRITE_ONCE(core->clk_state, state);
	for (i = 0; i < ARRAY_SIZE(core->clk_since); i++) {
		/* a further change does not start the wait again */
		if (!test_bit(i, &core->clk_pending))
			WRITE_ONCE(core->clk_since[i], jiffies);
		smp_mb__before_atomic();	/* state and time before the bit */
		set_bit(i, &core->clk_pending);
	}
	schedule_delayed_work(&core->clk_wait_work,
			      used ? msecs_to_jiffies(clk_wait_ms) : 0);
}

static void vdec_clk_faster_work(struct work_struct *work)
{
	struct amvdec_core *core = container_of(work, struct amvdec_core,
						clk_faster_work.work);

	mutex_lock(&core->clk_state_lock);
	if (core->thermal_state < core->clk_state)
		vdec_clk_set_state(core, core->clk_state - 1);
	if (core->thermal_state < core->clk_state)
		schedule_delayed_work(&core->clk_faster_work,
				      msecs_to_jiffies(cool_hold_ms));
	mutex_unlock(&core->clk_state_lock);
}

static int vdec_cooling_get_max_state(struct thermal_cooling_device *cdev,
				      unsigned long *state)
{
	*state = VDEC_COOLING_MAX_STATE;
	return 0;
}

/* What was asked for: the governor counts its steps from here */
static int vdec_cooling_get_cur_state(struct thermal_cooling_device *cdev,
				      unsigned long *state)
{
	struct amvdec_core *core = cdev->devdata;

	*state = READ_ONCE(core->thermal_state);
	return 0;
}

static int vdec_cooling_set_cur_state(struct thermal_cooling_device *cdev,
				      unsigned long state)
{
	struct amvdec_core *core = cdev->devdata;

	if (state > VDEC_COOLING_MAX_STATE)
		return -EINVAL;

	mutex_lock(&core->clk_state_lock);
	WRITE_ONCE(core->thermal_state, state);
	if (state >= core->clk_state)
		cancel_delayed_work(&core->clk_faster_work);

	if (state > core->clk_state ||
	    (state < core->clk_state && !cool_hold_ms))
		vdec_clk_set_state(core, state);
	else if (state < core->clk_state)
		/* not pushed back by a further request */
		schedule_delayed_work(&core->clk_faster_work,
				      msecs_to_jiffies(cool_hold_ms));
	mutex_unlock(&core->clk_state_lock);
	return 0;
}

static const struct thermal_cooling_device_ops vdec_cooling_ops = {
	.get_max_state = vdec_cooling_get_max_state,
	.get_cur_state = vdec_cooling_get_cur_state,
	.set_cur_state = vdec_cooling_set_cur_state,
};

/* Not fatal if it fails: decode works at the full clock, without throttling */
void vdec_cooling_init(struct amvdec_core *core)
{
	struct device *dev = core->dev;

	mutex_init(&core->clk_state_lock);
	INIT_DELAYED_WORK(&core->clk_wait_work, vdec_clk_wait_work);
	INIT_DELAYED_WORK(&core->clk_faster_work, vdec_clk_faster_work);

	core->hhi = syscon_regmap_lookup_by_compatible("amlogic,meson-gx-hhi-sysctrl");
	if (IS_ERR(core->hhi))
		core->hhi = NULL;

	core->cooling = thermal_of_cooling_device_register(dev->of_node, 0,
			"meson-vdec", core, &vdec_cooling_ops);
	if (IS_ERR(core->cooling)) {
		dev_warn(dev, "failed to register thermal cooling device: %ld\n",
			 PTR_ERR(core->cooling));
		core->cooling = NULL;
	}
}

void vdec_cooling_exit(struct amvdec_core *core)
{
	if (core->cooling)
		thermal_cooling_device_unregister(core->cooling);
	core->cooling = NULL;
	cancel_delayed_work_sync(&core->clk_faster_work);
	cancel_delayed_work_sync(&core->clk_wait_work);
}
