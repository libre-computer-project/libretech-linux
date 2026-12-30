// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (c) 2016 Rockchip Electronics Co. Ltd.
 * Author: Lin Huang <hl@rock-chips.com>
 */

#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cpumask.h>
#include <linux/export.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/stop_machine.h>
#include <linux/units.h>
#include <soc/rockchip/rockchip_ddrclk.h>
#include <soc/rockchip/rockchip_sip.h>
#include "clk.h"

struct rockchip_ddrclk {
	struct clk_hw	hw;
	void __iomem	*reg_base;
	int		mux_offset;
	int		mux_shift;
	int		mux_width;
	int		div_shift;
	int		div_width;
	int		ddr_flag;
	spinlock_t	*lock;
};

#define to_rockchip_ddrclk_hw(hw) container_of(hw, struct rockchip_ddrclk, hw)

/*
 * The DRAM frequency switch is a cross-CPU rendezvous, not an SMC.
 *
 * BL31's ddr_set_rate() takes the DDR controller offline for the CIC change
 * and then retrains the PHY with the NoC live; during the retrain a read
 * through the PHY returns garbage and a cache write-back lands as garbage.
 * The calling CPU's caches BL31 cleans itself, but it has no way to reach
 * the other five -- an EL3-initiated SGI is not deliverable on RK3399's
 * insecure GIC integration -- so the OS, which owns its CPUs, parks them:
 * the switch runs under stop_machine(), every CPU enters the callback with
 * interrupts off, the first to claim it issues DRAM_SET_RATE and every other
 * one issues DRAM_PARK, which cleans that CPU's caches in BL31 and spins it
 * in SRAM until the switch is over. DRAM_SET_RATE waits for every other
 * online CPU to have parked before it starts and REFUSES the switch (old
 * rate kept) if one does not arrive, so the ordering between the callbacks
 * does not matter and nothing can hang.
 *
 * _cpuslocked: the caller holds cpus_read_lock(). It cannot be taken here
 * because clk_set_rate() already holds the prepare lock, and the hotplug
 * path nests the prepare lock inside the hotplug lock (cpufreq online).
 */
struct rockchip_ddrclk_switch {
	unsigned long rate;
	unsigned long parkers;
	atomic_t claimed;
	unsigned long got;
	ktime_t deadline;	/* the sync hook's: spin to it, then enter */
	ktime_t entered;	/* the SET_RATE CPU's entry to the SMC */
	ktime_t returned;	/* ... and its return from it */
	atomic64_t parked_back;	/* the last parked CPU's return from its SMC */
};

static int rockchip_ddrclk_sip_switch(void *arg)
{
	struct rockchip_ddrclk_switch *sw = arg;
	struct arm_smccc_res res;
	s64 now, last;

	if (atomic_cmpxchg(&sw->claimed, 0, 1) == 0) {
		/*
		 * x2 tells BL31 how many other CPUs are parking for this
		 * switch. It has its own online mask, but that is a PSCI
		 * on/off/suspend snapshot and under cpuidle churn a CPU can
		 * be running with its bit clear (measured: five parked, mask
		 * said one); this count is authoritative, the mask its floor.
		 *
		 * A deadline from the sync hook: the hook returned early so
		 * the stop could launch meanwhile, and the arrival is this
		 * spin's end instead of the launch's. Bounded: a deadline more
		 * than a millisecond out is not one the hook meant.
		 */
		if (sw->deadline &&
		    ktime_us_delta(sw->deadline, ktime_get()) < USEC_PER_MSEC)
			while (ktime_before(ktime_get(), sw->deadline))
				cpu_relax();
		sw->entered = ktime_get();
		arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, sw->rate, sw->parkers,
			      ROCKCHIP_SIP_CONFIG_DRAM_SET_RATE,
			      0, 0, 0, 0, &res);
		sw->got = res.a0;
		sw->returned = ktime_get();
	} else {
		arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, 0, 0,
			      ROCKCHIP_SIP_CONFIG_DRAM_PARK,
			      0, 0, 0, 0, &res);
		now = ktime_to_ns(ktime_get());
		last = atomic64_read(&sw->parked_back);
		while (now > last &&
		       !atomic64_try_cmpxchg(&sw->parked_back, &last, now))
			;
	}

	return 0;
}

/*
 * A BL31 that times the switch into a display's blanking spins for the
 * blanking with every CPU stopped. A display that knows its own frame timing
 * registers a hook here, and the switch calls it, outside stop_machine and
 * free to sleep, so the machine stops just before the blanking instead.
 * The lock is held across the switch, so the hook cannot be cleared while it
 * is in use. After each switch a vblank-sync BL31 reports how long it waited
 * for the line flag; the next call passes that on as the hook's feedback.
 */
static DEFINE_MUTEX(rockchip_ddrclk_sync_lock);
static rockchip_ddrclk_sync_fn rockchip_ddrclk_sync;
static void *rockchip_ddrclk_sync_data;
static int rockchip_ddrclk_sync_last_wait = -1;

int rockchip_ddrclk_set_sync(rockchip_ddrclk_sync_fn sync, void *data)
{
	int ret = 0;

	mutex_lock(&rockchip_ddrclk_sync_lock);
	if (rockchip_ddrclk_sync) {
		ret = -EBUSY;
	} else {
		rockchip_ddrclk_sync = sync;
		rockchip_ddrclk_sync_data = data;
		rockchip_ddrclk_sync_last_wait = -1;
	}
	mutex_unlock(&rockchip_ddrclk_sync_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(rockchip_ddrclk_set_sync);

void rockchip_ddrclk_clear_sync(void *data)
{
	mutex_lock(&rockchip_ddrclk_sync_lock);
	if (rockchip_ddrclk_sync_data == data) {
		rockchip_ddrclk_sync = NULL;
		rockchip_ddrclk_sync_data = NULL;
	}
	mutex_unlock(&rockchip_ddrclk_sync_lock);
}
EXPORT_SYMBOL_GPL(rockchip_ddrclk_clear_sync);

static int rockchip_ddrclk_sip_set_rate(struct clk_hw *hw, unsigned long drate,
					unsigned long prate)
{
	struct rockchip_ddrclk_switch sw = {
		.rate = drate,
		.parkers = num_online_cpus() - 1,
		.claimed = ATOMIC_INIT(0),
	};
	struct arm_smccc_res res, times = {}, hold = {};
	struct pm_qos_request exit_qos = {};
	ktime_t synced, done;
	s64 stopped_us = 0;
	unsigned int late = 0, overran = 0;
	bool hooked;
	int ret;

	/*
	 * cpu_online_mask, NOT NULL: with a NULL cpumask stop_machine() runs
	 * the callback on the first online CPU only and merely parks the rest
	 * in its own loop -- in DRAM, unparked -- and BL31 then refuses every
	 * switch with "0 of N other CPUs parked" (measured 2026-09-12).
	 */
	mutex_lock(&rockchip_ddrclk_sync_lock);
	hooked = rockchip_ddrclk_sync;
	/*
	 * A synced switch: have BL31 prepare the rate's timing now, before the
	 * hook sleeps, rather than with every CPU stopped. A BL31 without
	 * DRAM_PREPARE returns 0 and prepares inside the switch as before.
	 */
	if (hooked)
		arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, drate, 0,
			      ROCKCHIP_SIP_CONFIG_DRAM_PREPARE,
			      0, 0, 0, 0, &res);
retry:
	sw.deadline = hooked ?
		rockchip_ddrclk_sync(rockchip_ddrclk_sync_data,
				     rockchip_ddrclk_sync_last_wait) : 0;
	/*
	 * No CPU may enter a deep idle state around the switch: this task
	 * sleeps until the last stopper completes it, and a CPU whose stopper
	 * finished first idles meanwhile, so the wakeup back into this task
	 * pays its exit latency inside the stall.
	 */
	cpu_latency_qos_add_request(&exit_qos, 0);
	synced = ktime_get();
	ret = stop_machine_cpuslocked(rockchip_ddrclk_sip_switch, &sw,
				      cpu_online_mask);
	done = ktime_get();
	cpu_latency_qos_remove_request(&exit_qos);
	stopped_us += ktime_us_delta(done, synced);
	if (hooked || IS_ENABLED(CONFIG_DYNAMIC_DEBUG))
		arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, 0, 0,
			      ROCKCHIP_SIP_CONFIG_DRAM_GET_SWITCH_TIMES,
			      0, 0, 0, 0, &times);
	/*
	 * A BL31 built with RK3399_DFS_VBLANK_LATE_US refuses a switch that
	 * arrives after its line flag (state 7) rather than hold every CPU for
	 * the next frame: sleep to that frame in the hook and ask again. A few
	 * tries bound it; a stale state 7 from a switch that returned before
	 * the wait can only cost those few.
	 *
	 * State 8 is a switch that arrived in time but whose work after the
	 * flag (the M0's grant) overran the window: retried the same way, but
	 * with no feedback, since the arrival was not what ran late. Treated
	 * as a late arrival it moved each try a margin earlier and spiralled.
	 */
	if (!ret && hooked && times.a0 &&
	    (upper_32_bits(times.a2) == 7 || upper_32_bits(times.a2) == 8) &&
	    sw.got != drate / HZ_PER_MHZ && late < 3) {
		late++;
		overran += upper_32_bits(times.a2) == 8;
		rockchip_ddrclk_sync_last_wait =
			upper_32_bits(times.a2) == 7 ?
			ROCKCHIP_DDRCLK_SYNC_LATE : -1;
		atomic_set(&sw.claimed, 0);
		goto retry;
	}
	/*
	 * Feedback only from a switch BL31 ran and synced (state 1): a refused
	 * or returned-early switch leaves an earlier switch's times.
	 */
	rockchip_ddrclk_sync_last_wait =
		(!ret && times.a0 && upper_32_bits(times.a2) == 1 &&
		 sw.got == drate / HZ_PER_MHZ) ?
		(int)min_t(u32, lower_32_bits(times.a2), INT_MAX) : -1;
	mutex_unlock(&rockchip_ddrclk_sync_lock);
	if (ret)
		return ret;

	arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, 0, 0,
		      ROCKCHIP_SIP_CONFIG_DRAM_GET_RENDEZVOUS,
		      0, 0, 0, 0, &res);
	if (res.a0 & ROCKCHIP_SIP_DRAM_RENDEZVOUS_REFUSED)
		pr_warn_ratelimited("%s: %lu Hz refused by BL31: rendezvous timed out, %lu of %lu other CPUs parked; staying at %lu MHz\n",
				    clk_hw_get_name(hw), drate,
				    FIELD_GET(ROCKCHIP_SIP_DRAM_RENDEZVOUS_PARKED, res.a0),
				    sw.parkers, sw.got);
	else
		pr_debug("%s: %lu Hz: got %lu MHz, %lu CPUs parked, rendezvous %lu us, SMC %lld us after sync, stopped %lld us, late %u, in SMC %lld us, exit %lld us, parked back %lld us, overran %u\n",
			 clk_hw_get_name(hw), drate, sw.got,
			 FIELD_GET(ROCKCHIP_SIP_DRAM_RENDEZVOUS_PARKED, res.a0),
			 FIELD_GET(ROCKCHIP_SIP_DRAM_RENDEZVOUS_US, res.a0),
			 ktime_us_delta(sw.entered, synced), stopped_us, late,
			 ktime_us_delta(sw.returned, sw.entered),
			 ktime_us_delta(done, sw.returned),
			 (atomic64_read(&sw.parked_back) -
			  ktime_to_ns(sw.returned)) / NSEC_PER_USEC, overran);

	if (times.a0)
		pr_debug("%s: BL31 us: entry %u grant+mr4 %u prepare %u to-hold %u vbl-wait %u (state %u) hold-release %u after %u\n",
			 clk_hw_get_name(hw),
			 lower_32_bits(times.a0), upper_32_bits(times.a0),
			 lower_32_bits(times.a1), upper_32_bits(times.a1),
			 lower_32_bits(times.a2), upper_32_bits(times.a2),
			 lower_32_bits(times.a3), upper_32_bits(times.a3));

	/* page 1, the hold split; a BL31 without it answers page 0 */
	if (times.a0 && IS_ENABLED(CONFIG_DYNAMIC_DEBUG)) {
		arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, 0, 0,
			      ROCKCHIP_SIP_CONFIG_DRAM_GET_SWITCH_TIMES,
			      1, 0, 0, 0, &hold);
		if (upper_32_bits(hold.a3) == ROCKCHIP_SIP_DRAM_SWITCH_TIMES_PAGE1)
			pr_debug("%s: BL31 hold us: park %u pickup %u spin %u idle %u clean %u m0 %u release %u\n",
				 clk_hw_get_name(hw),
				 lower_32_bits(hold.a0), upper_32_bits(hold.a0),
				 lower_32_bits(hold.a1), upper_32_bits(hold.a1),
				 lower_32_bits(hold.a2), upper_32_bits(hold.a2),
				 lower_32_bits(hold.a3));
		/* page 2, the M0 phase split, as 16-bit fields */
		arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, 0, 0,
			      ROCKCHIP_SIP_CONFIG_DRAM_GET_SWITCH_TIMES,
			      2, 0, 0, 0, &hold);
		if (upper_32_bits(hold.a3) == ROCKCHIP_SIP_DRAM_SWITCH_TIMES_PAGE2)
			pr_debug("%s: BL31 m0 us: done-wait %u train %u post-inv %u settle %u canary %u tail %u msch-idle %u cic-ready %u dpll %u cic-done %u de-idle %u grant-i2c %u grant-drain %u grant-answer %u\n",
				 clk_hw_get_name(hw),
				 (u16)hold.a0, (u16)(hold.a0 >> 16),
				 (u16)(hold.a0 >> 32), (u16)(hold.a0 >> 48),
				 (u16)hold.a1, (u16)(hold.a1 >> 16),
				 (u16)(hold.a1 >> 32), (u16)(hold.a1 >> 48),
				 (u16)hold.a2, (u16)(hold.a2 >> 16),
				 (u16)(hold.a2 >> 32), (u16)(hold.a2 >> 48),
				 (u16)hold.a3, (u16)(hold.a3 >> 16));
		/* page 3 (diagnostic builds only): the M0 loop pass before the grant */
		arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, 0, 0,
			      ROCKCHIP_SIP_CONFIG_DRAM_GET_SWITCH_TIMES,
			      3, 0, 0, 0, &hold);
		if (upper_32_bits(hold.a3) == ROCKCHIP_SIP_DRAM_SWITCH_TIMES_PAGE3)
			pr_debug("%s: BL31 m0 pass us: reply-start %u reply-end %u hk-beat %u hk-mr4 %u hk-tshut %u hk-premirror %u armclk-start %u armclk-end %u to-grant %u\n",
				 clk_hw_get_name(hw),
				 (u16)hold.a0, (u16)(hold.a0 >> 16),
				 (u16)(hold.a0 >> 32), (u16)(hold.a0 >> 48),
				 (u16)hold.a1, (u16)(hold.a1 >> 16),
				 (u16)(hold.a1 >> 32), (u16)(hold.a1 >> 48),
				 (u16)hold.a2);
	}

	return 0;
}

static unsigned long
rockchip_ddrclk_sip_recalc_rate(struct clk_hw *hw,
				unsigned long parent_rate)
{
	struct arm_smccc_res res;

	arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, 0, 0,
		      ROCKCHIP_SIP_CONFIG_DRAM_GET_RATE,
		      0, 0, 0, 0, &res);

	return res.a0;
}

static int rockchip_ddrclk_sip_determine_rate(struct clk_hw *hw,
					      struct clk_rate_request *req)
{
	struct arm_smccc_res res;

	arm_smccc_smc(ROCKCHIP_SIP_DRAM_FREQ, req->rate, 0,
		      ROCKCHIP_SIP_CONFIG_DRAM_ROUND_RATE,
		      0, 0, 0, 0, &res);

	req->rate = res.a0;

	return 0;
}

static u8 rockchip_ddrclk_get_parent(struct clk_hw *hw)
{
	struct rockchip_ddrclk *ddrclk = to_rockchip_ddrclk_hw(hw);
	u32 val;

	val = readl(ddrclk->reg_base +
			ddrclk->mux_offset) >> ddrclk->mux_shift;
	val &= GENMASK(ddrclk->mux_width - 1, 0);

	return val;
}

static const struct clk_ops rockchip_ddrclk_sip_ops = {
	.recalc_rate = rockchip_ddrclk_sip_recalc_rate,
	.set_rate = rockchip_ddrclk_sip_set_rate,
	.determine_rate = rockchip_ddrclk_sip_determine_rate,
	.get_parent = rockchip_ddrclk_get_parent,
};

struct clk *rockchip_clk_register_ddrclk(const char *name, int flags,
					 const char *const *parent_names,
					 u8 num_parents, int mux_offset,
					 int mux_shift, int mux_width,
					 int div_shift, int div_width,
					 int ddr_flag, void __iomem *reg_base,
					 spinlock_t *lock)
{
	struct rockchip_ddrclk *ddrclk;
	struct clk_init_data init;
	struct clk *clk;

	ddrclk = kzalloc(sizeof(*ddrclk), GFP_KERNEL);
	if (!ddrclk)
		return ERR_PTR(-ENOMEM);

	init.name = name;
	init.parent_names = parent_names;
	init.num_parents = num_parents;

	init.flags = flags;
	init.flags |= CLK_SET_RATE_NO_REPARENT;

	switch (ddr_flag) {
	case ROCKCHIP_DDRCLK_SIP:
		init.ops = &rockchip_ddrclk_sip_ops;
		/* The firmware or another kernel can have changed the rate. */
		init.flags |= CLK_GET_RATE_NOCACHE;
		break;
	default:
		pr_err("%s: unsupported ddrclk type %d\n", __func__, ddr_flag);
		kfree(ddrclk);
		return ERR_PTR(-EINVAL);
	}

	ddrclk->reg_base = reg_base;
	ddrclk->lock = lock;
	ddrclk->hw.init = &init;
	ddrclk->mux_offset = mux_offset;
	ddrclk->mux_shift = mux_shift;
	ddrclk->mux_width = mux_width;
	ddrclk->div_shift = div_shift;
	ddrclk->div_width = div_width;
	ddrclk->ddr_flag = ddr_flag;

	clk = clk_register(NULL, &ddrclk->hw);
	if (IS_ERR(clk))
		kfree(ddrclk);

	return clk;
}
EXPORT_SYMBOL_GPL(rockchip_clk_register_ddrclk);
