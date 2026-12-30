// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8196 MCUPM (CPU EB) start-up.
 *
 * The AP side of the MCUPM start-up, ported from the ChromeOS mcupm driver
 * (cros-6.6 drivers/remoteproc/mcupm/v2: mcupm_driver.c, mcupm_plt.c,
 * mcupm_timesync.c, and the tinysys mailbox code they use), in the order its
 * probe runs it:
 *
 *   1. mailbox: claim the 16 MCUPM->AP mailbox interrupts and acknowledge
 *      whatever MCUPM has raised (mtk_ipi_init)
 *   2. alive ping: command 0xDEAD on mailbox 0, wait 2 s for the answer
 *      (mcupm_plt_module_init)
 *   3. time sync: the AP's arch-timer tick and sched_clock base in mailbox 4
 *      slots 12-15, refreshed by a timer and frozen across system sleep
 *      (mcupm_timesync_init)
 *
 * The time sync is what moves MCUPM on: MCUPM stays in MCUPM_TASK_INIT
 * (TASK_STA 1, mailbox 3 slot 8) until the time-sync words are written, and
 * reaches MCUPM_TASK_WAIT (3) within a second after. On rauru the alive ping
 * was answered (1) with TASK_STA still 1, and the four time-sync words alone
 * then moved it to 3. BL31 refuses every PSCI CPU_SUSPEND until TASK_STA is
 * 2 or 3.
 *
 * Idle gate. BL31 (TF-A cpcv5_4 cpupm_pwr_state_valid) accepts CPU_SUSPEND
 * only after three steps, each taken by one refused call: DEPD_INIT, which
 * needs TASK_STA 1 and writes AP_READY; DEPD_READY, which needs TASK_STA 2
 * or 3; and PLAT_READY, which needs CNTPCT past CPUPM_READY_MS (40 s).
 * Until then every call is refused, and as the governor keeps picking the
 * state an idle core spins on refusals. So a CPU latency QoS request below
 * the shallowest power-down state's exit latency is added at arch_initcall,
 * before cpuidle-psci registers, whenever this node is present: only WFI is
 * offered. Probe lifts it just long enough for BL31's DEPD_INIT step (it
 * must happen while TASK_STA is still 1, so before the time sync), and
 * removes it once TASK_STA is 2 or 3 and the counter is past 40 s.
 *
 * Mailbox layout (cros mt8196.dtsi mcupm node, mcupm_ipi_table.h): mailbox n
 * is 40 32-bit slots at mbox + 0xa0 * n, slots 0-19 written by the AP and
 * slots 20-39 by MCUPM. One set of control registers serves all 16, bit n
 * per mailbox; mailbox n interrupts the AP on its own line.
 *
 * This driver never writes mailbox 3: its slots are BL31's CPU-PM handshake
 * with MCUPM (TF-A plat/mediatek/drivers/cpu_pm/cpcv5_4/mt_cpu_pm_mbox.h,
 * MCUPM_MBOX_3_BASE = 0x0c2cf7e0). It only reads AP_READY and TASK_STA there
 * for the log. It changes no clock, regulator or cpufreq register either.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clocksource.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_qos.h>
#include <linux/workqueue.h>
#include <linux/sched/clock.h>
#include <linux/spinlock.h>
#include <linux/timecounter.h>
#include <linux/wordpart.h>
#include <asm/arch_timer.h>
#include <clocksource/arm_arch_timer.h>

#define MCUPM_NUM_MBOX			16
#define MCUPM_MBOX_STRIDE		0xa0	/* 40 slots of 4 bytes */
#define MCUPM_MBOX_RX			0x50	/* slot 20: MCUPM -> AP */
#define MCUPM_SLOT(n)			((n) * 4)

/* control registers, one bit per mailbox */
#define MCUPM_CTL_SEND_STA		0x00	/* AP -> MCUPM still pending */
#define MCUPM_CTL_IRQ_SET		0x04	/* AP raises MCUPM's interrupt */
#define MCUPM_CTL_RECV_STA		0x10	/* MCUPM -> AP pending */
#define MCUPM_CTL_IRQ_CLR		0x18	/* AP acknowledges */

/* mailbox 0: CH_S_PLATFORM, struct mcupm_ipi_data_s, 3 words out, 1 back */
#define MCUPM_MBOX_PLT			0
#define MCUPM_PLT_CMD_ALIVE		0xdead
#define MCUPM_PLT_MSG_WORDS		3
#define MCUPM_PLT_TIMEOUT_MS		2000

/* mailbox 3: BL31 <-> MCUPM CPU-PM handshake, read only here */
#define MCUPM_MBOX_CPUPM		3
#define CPUPM_SLOT_AP_READY		0
#define CPUPM_SLOT_TASK_STA		8
#define MCUPM_TASK_INIT			1	/* TF-A mt_cpu_pm_mbox.h */
#define MCUPM_TASK_INIT_FINISH		2
#define MCUPM_TASK_WAIT			3

/* idle gate */
#define CPUPM_READY_MS			40000	/* TF-A cpcv5_4 mt_cpu_pm.c */
#define MCUPM_GATE_MARGIN_MS		1000
/* below the shallowest power-down exit latency, cpuoff-b 107 us; WFI is 1 */
#define MCUPM_GATE_LATENCY_US		100
#define MCUPM_DEPD_INIT_MIN_MS		10
#define MCUPM_AP_READY_TIMEOUT_US	1000000
#define MCUPM_TASK_TIMEOUT_MS		10000
#define MCUPM_TASK_POLL_MS		100

/* mailbox 4 (SHAREMBOX_ON_SUSPEND): time sync in slots 12-15 */
#define MCUPM_MBOX_TS			4
#define MCUPM_TS_TICK_H			12
#define MCUPM_TS_TICK_L			13
#define MCUPM_TS_TS_H			14
#define MCUPM_TS_TS_L			15

#define TIMESYNC_MAX_VER		0x7
#define TIMESYNC_HEADER_FREEZE		BIT(31)
#define TIMESYNC_HEADER_VER		GENMASK(30, 28)

struct mtk_mcupm {
	struct device *dev;
	void __iomem *mbox;
	void __iomem *ctl;

	struct completion plt_ack;
	u32 plt_ack_data;

	/* time sync */
	bool ts_enabled;
	spinlock_t ts_lock;		/* the four time-sync slots */
	u8 ts_ver;
	struct cyclecounter ts_cc;
	struct timecounter ts_tc;
	struct hrtimer ts_timer;
	ktime_t ts_period;

	/* idle gate */
	struct delayed_work gate_work;
	unsigned long task_deadline;
	u64 ready_tick;
};

static struct pm_qos_request mcupm_idle_gate;

struct mtk_mcupm_irq {
	struct mtk_mcupm *mp;
	unsigned int n;
};

static void __iomem *mcupm_slot(struct mtk_mcupm *mp, unsigned int mbox,
				unsigned int slot)
{
	return mp->mbox + mbox * MCUPM_MBOX_STRIDE + MCUPM_SLOT(slot);
}

static void mcupm_log_cpupm(struct mtk_mcupm *mp, const char *when)
{
	dev_info(mp->dev, "%s: AP_READY %u TASK_STA %u\n", when,
		 readl(mcupm_slot(mp, MCUPM_MBOX_CPUPM, CPUPM_SLOT_AP_READY)),
		 readl(mcupm_slot(mp, MCUPM_MBOX_CPUPM, CPUPM_SLOT_TASK_STA)));
}

/* step 1: what the tinysys mailbox ISR does for a pin nobody else owns */
static irqreturn_t mcupm_mbox_irq(int irq, void *data)
{
	struct mtk_mcupm_irq *mi = data;
	struct mtk_mcupm *mp = mi->mp;
	u32 bit = BIT(mi->n);

	if (!(readl(mp->ctl + MCUPM_CTL_RECV_STA) & bit))
		return IRQ_NONE;

	if (mi->n == MCUPM_MBOX_PLT)
		mp->plt_ack_data = readl(mp->mbox + MCUPM_MBOX_RX);

	writel(bit, mp->ctl + MCUPM_CTL_IRQ_CLR);

	if (mi->n == MCUPM_MBOX_PLT)
		complete(&mp->plt_ack);
	else
		dev_dbg(mp->dev, "mailbox %u: message acknowledged\n", mi->n);

	return IRQ_HANDLED;
}

static int mcupm_mbox_init(struct mtk_mcupm *mp, struct platform_device *pdev)
{
	u32 pending = readl(mp->ctl + MCUPM_CTL_RECV_STA);
	unsigned int n;
	int ret;

	dev_info(mp->dev, "MCUPM->AP pending 0x%08x, AP->MCUPM pending 0x%08x\n",
		 pending, readl(mp->ctl + MCUPM_CTL_SEND_STA));

	for (n = 0; n < MCUPM_NUM_MBOX; n++) {
		struct mtk_mcupm_irq *mi;
		char name[8];
		int irq;

		mi = devm_kzalloc_obj(mp->dev, *mi);
		if (!mi)
			return -ENOMEM;
		mi->mp = mp;
		mi->n = n;

		snprintf(name, sizeof(name), "mbox%u", n);
		irq = platform_get_irq_byname(pdev, name);
		if (irq < 0)
			return irq;

		/* cros requests mailbox 0 with IRQF_NO_SUSPEND, the rest plain */
		ret = devm_request_irq(mp->dev, irq, mcupm_mbox_irq,
				       n == MCUPM_MBOX_PLT ? IRQF_NO_SUSPEND : 0,
				       dev_name(mp->dev), mi);
		if (ret)
			return dev_err_probe(mp->dev, ret,
					     "mailbox %u interrupt\n", n);
	}

	return 0;
}

/* step 2: mcupm_plt_module_init(); like cros, a missing answer is logged */
static void mcupm_alive(struct mtk_mcupm *mp)
{
	const u32 msg[MCUPM_PLT_MSG_WORDS] = { MCUPM_PLT_CMD_ALIVE, 0, 0 };
	unsigned int i;

	if (readl(mp->ctl + MCUPM_CTL_SEND_STA) & BIT(MCUPM_MBOX_PLT)) {
		dev_warn(mp->dev, "alive ping: mailbox 0 still busy\n");
		return;
	}

	reinit_completion(&mp->plt_ack);
	mp->plt_ack_data = 0;

	for (i = 0; i < MCUPM_PLT_MSG_WORDS; i++)
		writel(msg[i], mcupm_slot(mp, MCUPM_MBOX_PLT, i));
	/* the message is in SRAM before MCUPM is interrupted (mtk_mbox_send) */
	wmb();
	writel(BIT(MCUPM_MBOX_PLT), mp->ctl + MCUPM_CTL_IRQ_SET);

	if (!wait_for_completion_timeout(&mp->plt_ack,
					 msecs_to_jiffies(MCUPM_PLT_TIMEOUT_MS)))
		dev_warn(mp->dev, "alive ping: no answer in %u ms\n",
			 MCUPM_PLT_TIMEOUT_MS);
	else
		dev_info(mp->dev, "alive ping: %s (0x%x)\n",
			 mp->plt_ack_data ? "Alive" : "Dead", mp->plt_ack_data);
}

/* step 3, the one that moves TASK_STA: mcupm_timesync.c */
static void mcupm_ts_write(struct mtk_mcupm *mp, unsigned int slot, u32 val)
{
	writel(val, mcupm_slot(mp, MCUPM_MBOX_TS, slot));
	/* cros: "fix update sequence to promise atomicity" after each word */
	mb();
}

static void mcupm_ts_sync(struct mtk_mcupm *mp, bool freeze)
{
	unsigned long flags;
	u32 header;
	u64 tick, ts;

	spin_lock_irqsave(&mp->ts_lock, flags);

	ts = timecounter_read(&mp->ts_tc);
	tick = mp->ts_tc.cycle_last;

	mp->ts_ver = (mp->ts_ver + 1) % (TIMESYNC_MAX_VER + 1);
	header = (freeze ? TIMESYNC_HEADER_FREEZE : 0) |
		 FIELD_PREP(TIMESYNC_HEADER_VER, mp->ts_ver);

	/* tick high then low, ts low then high, as mcupm_ts_update() */
	mcupm_ts_write(mp, MCUPM_TS_TICK_H, upper_32_bits(tick) | header);
	mcupm_ts_write(mp, MCUPM_TS_TICK_L, lower_32_bits(tick));
	mcupm_ts_write(mp, MCUPM_TS_TS_L, lower_32_bits(ts));
	mcupm_ts_write(mp, MCUPM_TS_TS_H, upper_32_bits(ts) | header);

	spin_unlock_irqrestore(&mp->ts_lock, flags);
}

static u64 mcupm_ts_tick_read(struct cyclecounter *cc)
{
	return arch_timer_read_counter();
}

static enum hrtimer_restart mcupm_ts_refresh(struct hrtimer *t)
{
	struct mtk_mcupm *mp = container_of(t, struct mtk_mcupm, ts_timer);

	hrtimer_forward_now(t, mp->ts_period);
	mcupm_ts_sync(mp, false);

	return HRTIMER_RESTART;
}

static void mcupm_ts_init(struct mtk_mcupm *mp)
{
	u64 max_cycles, period;

	spin_lock_init(&mp->ts_lock);

	/* same counter and scaling as sched_clock, as cros */
	mp->ts_cc.read = mcupm_ts_tick_read;
	mp->ts_cc.mask = CLOCKSOURCE_MASK(56);
	clocks_calc_mult_shift(&mp->ts_cc.mult, &mp->ts_cc.shift,
			       arch_timer_get_cntfrq(), NSEC_PER_SEC, 3600);

	/* refresh at half the counter's span, as get_ts_max_nsecs() */
	max_cycles = ULLONG_MAX;
	do_div(max_cycles, mp->ts_cc.mult);
	max_cycles = min(max_cycles, mp->ts_cc.mask);
	period = clocksource_cyc2ns(max_cycles, mp->ts_cc.mult,
				    mp->ts_cc.shift) >> 1;
	mp->ts_period = ns_to_ktime(period);

	timecounter_init(&mp->ts_tc, &mp->ts_cc, sched_clock());

	hrtimer_setup(&mp->ts_timer, mcupm_ts_refresh, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	hrtimer_start(&mp->ts_timer, mp->ts_period, HRTIMER_MODE_REL);

	mp->ts_enabled = true;
	mcupm_ts_sync(mp, false);

	dev_info(mp->dev, "time sync: tick 0x%llx ns %llu, refresh %llu s\n",
		 mp->ts_tc.cycle_last, mp->ts_tc.nsec,
		 div_u64(period, NSEC_PER_SEC));
}

static void mcupm_ts_stop(void *data)
{
	struct mtk_mcupm *mp = data;

	if (mp->ts_enabled)
		hrtimer_cancel(&mp->ts_timer);
	mp->ts_enabled = false;
}

static u32 mcupm_cpupm_read(struct mtk_mcupm *mp, unsigned int slot)
{
	return readl(mcupm_slot(mp, MCUPM_MBOX_CPUPM, slot));
}

/*
 * BL31's DEPD_INIT step runs inside a refused CPU_SUSPEND and only while
 * TASK_STA is 1; it ends by writing AP_READY. Open the gate until it has.
 * The gate stays open at least MCUPM_DEPD_INIT_MIN_MS even when AP_READY
 * already reads 1, as a word left from before this boot could, and the
 * step is harmless to repeat (it writes the same mode words again).
 */
static void mcupm_gate_depd_init(struct mtk_mcupm *mp)
{
	u32 val;
	int ret;

	if (!cpu_latency_qos_request_active(&mcupm_idle_gate) ||
	    mcupm_cpupm_read(mp, CPUPM_SLOT_TASK_STA) != MCUPM_TASK_INIT)
		return;

	cpu_latency_qos_update_request(&mcupm_idle_gate, PM_QOS_DEFAULT_VALUE);
	msleep(MCUPM_DEPD_INIT_MIN_MS);
	ret = readl_poll_timeout(mcupm_slot(mp, MCUPM_MBOX_CPUPM,
					    CPUPM_SLOT_AP_READY),
				 val, val == 1, USEC_PER_MSEC,
				 MCUPM_AP_READY_TIMEOUT_US);
	cpu_latency_qos_update_request(&mcupm_idle_gate, MCUPM_GATE_LATENCY_US);

	if (ret)
		dev_warn(mp->dev, "BL31 did not write AP_READY\n");
}

/* offer the power-down states once BL31 can accept them */
static void mcupm_gate_work(struct work_struct *work)
{
	struct mtk_mcupm *mp = container_of(to_delayed_work(work),
					    struct mtk_mcupm, gate_work);
	u32 sta = mcupm_cpupm_read(mp, CPUPM_SLOT_TASK_STA);
	u64 now;

	if (sta != MCUPM_TASK_INIT_FINISH && sta != MCUPM_TASK_WAIT) {
		if (time_after(jiffies, mp->task_deadline)) {
			dev_warn(mp->dev,
				 "TASK_STA %u: CPU power-down states stay off\n",
				 sta);
			return;
		}
		schedule_delayed_work(&mp->gate_work,
				      msecs_to_jiffies(MCUPM_TASK_POLL_MS));
		return;
	}

	/*
	 * BL31 compares CNTPCT; this reads CNTVCT, the same count when no
	 * virtual offset is set. An offset only delays the gate, and the
	 * margin covers the work running a little early.
	 */
	now = arch_timer_read_counter();
	if (now < mp->ready_tick) {
		u64 ms = div_u64((mp->ready_tick - now) * MSEC_PER_SEC,
				 arch_timer_get_cntfrq());

		schedule_delayed_work(&mp->gate_work, msecs_to_jiffies(ms) + 1);
		return;
	}

	cpu_latency_qos_remove_request(&mcupm_idle_gate);
	dev_info(mp->dev, "TASK_STA %u: CPU power-down states offered\n", sta);
}

static void mcupm_gate_start(struct mtk_mcupm *mp)
{
	if (!cpu_latency_qos_request_active(&mcupm_idle_gate))
		return;

	mp->ready_tick = div_u64((u64)(CPUPM_READY_MS + MCUPM_GATE_MARGIN_MS) *
				 arch_timer_get_cntfrq(), MSEC_PER_SEC);
	mp->task_deadline = jiffies + msecs_to_jiffies(MCUPM_TASK_TIMEOUT_MS);
	INIT_DELAYED_WORK(&mp->gate_work, mcupm_gate_work);
	schedule_delayed_work(&mp->gate_work, 0);
}

static int mtk_mcupm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_mcupm *mp;
	int ret;

	mp = devm_kzalloc_obj(dev, *mp);
	if (!mp)
		return -ENOMEM;
	mp->dev = dev;
	init_completion(&mp->plt_ack);
	platform_set_drvdata(pdev, mp);

	mp->ctl = devm_platform_ioremap_resource_byname(pdev, "ctl");
	if (IS_ERR(mp->ctl))
		return PTR_ERR(mp->ctl);

	mp->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(mp->mbox))
		return PTR_ERR(mp->mbox);

	mcupm_log_cpupm(mp, "before start-up");

	ret = mcupm_mbox_init(mp, pdev);
	if (ret)
		return ret;

	mcupm_alive(mp);
	mcupm_log_cpupm(mp, "after alive ping");

	/* BL31's first step needs TASK_STA 1, so before the time sync */
	mcupm_gate_depd_init(mp);
	mcupm_log_cpupm(mp, "after BL31 DEPD_INIT");

	ret = devm_add_action_or_reset(dev, mcupm_ts_stop, mp);
	if (ret)
		return ret;
	/* this is the step that takes MCUPM out of MCUPM_TASK_INIT */
	mcupm_ts_init(mp);
	mcupm_log_cpupm(mp, "after time sync");

	mcupm_gate_start(mp);

	return 0;
}

/* mcupm_timesync_suspend/resume(): freeze the base across system sleep */
static int mtk_mcupm_suspend(struct device *dev)
{
	struct mtk_mcupm *mp = dev_get_drvdata(dev);

	if (!mp->ts_enabled)
		return 0;

	hrtimer_cancel(&mp->ts_timer);
	mcupm_ts_sync(mp, true);

	return 0;
}

static int mtk_mcupm_resume(struct device *dev)
{
	struct mtk_mcupm *mp = dev_get_drvdata(dev);

	if (!mp->ts_enabled)
		return 0;

	/* sched_clock stopped in suspend but the arch counter did not */
	timecounter_init(&mp->ts_tc, &mp->ts_cc, sched_clock());
	hrtimer_start(&mp->ts_timer, mp->ts_period, HRTIMER_MODE_REL);
	mcupm_ts_sync(mp, false);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_mcupm_pm_ops, mtk_mcupm_suspend,
				mtk_mcupm_resume);

static const struct of_device_id mtk_mcupm_of_match[] = {
	{ .compatible = "mediatek,mt8196-mcupm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_mcupm_of_match);

static struct platform_driver mtk_mcupm_driver = {
	.probe = mtk_mcupm_probe,
	.driver = {
		.name = "mtk-mcupm",
		.of_match_table = mtk_mcupm_of_match,
		.pm = pm_sleep_ptr(&mtk_mcupm_pm_ops),
		/* the gate work and the time-sync timer live as long as the SoC */
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mtk_mcupm_driver);

/*
 * Close the idle gate before cpuidle-psci registers its states
 * (subsys_initcall), on SoCs that have this node only.
 */
static int __init mcupm_idle_gate_init(void)
{
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt8196-mcupm");
	if (np && of_device_is_available(np))
		cpu_latency_qos_add_request(&mcupm_idle_gate,
					    MCUPM_GATE_LATENCY_US);
	of_node_put(np);

	return 0;
}
arch_initcall(mcupm_idle_gate_init);

MODULE_DESCRIPTION("MediaTek MT8196 MCUPM start-up");
MODULE_LICENSE("GPL");
