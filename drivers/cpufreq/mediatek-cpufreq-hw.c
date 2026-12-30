// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/cpufreq.h>
#include <linux/energy_model.h>
#include <linux/init.h>
#include <linux/interconnect.h>
#include <linux/iopoll.h>
#include <linux/irq_work.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#define LUT_MAX_ENTRIES			32U
#define LUT_FREQ			GENMASK(11, 0)
#define LUT_ROW_SIZE			0x4
#define CPUFREQ_HW_STATUS		BIT(0)
#define SVS_HW_STATUS			BIT(1)
#define POLL_USEC			1000
#define TIMEOUT_USEC			300000

#define FDVFS_FDIV_HZ (26 * 1000)
#define FDVFS_MAGIC			0xabcd0001

/*
 * MT8196 CCI (DSU) request: ChromeOS sends cpufreq_fdvfs_cci_switch(
 * CCI_MAX_FREQ = 1900000 kHz) once at probe and never changes it. Without
 * it the register holds 0x20 (832 MHz) and an 8-core fill reaches about
 * half the bandwidth.
 */
#define MT8196_CCI_REQ_KHZ		1900000

#define MTK_CPUFREQ_MAX_VOTE_DOMAINS	3

enum {
	REG_FREQ_LUT_TABLE,
	REG_FREQ_ENABLE,
	REG_FREQ_PERF_STATE,
	REG_FREQ_HW_STATE,
	REG_EM_POWER_TBL,
	REG_FREQ_LATENCY,

	REG_ARRAY_SIZE,
};

struct mtk_cpufreq_priv {
	struct device *dev;
	const struct mtk_cpufreq_variant *variant;
	void __iomem *fdvfs;
	void __iomem *fdvfs_cci;
	/* DRAM bandwidth path of each performance domain, or NULL */
	struct icc_path *mem_path[MTK_CPUFREQ_MAX_VOTE_DOMAINS];
};

struct mtk_cpufreq_domain {
	struct mtk_cpufreq_priv *parent;
	struct cpufreq_frequency_table *table;
	void __iomem *reg_bases[REG_ARRAY_SIZE];
	struct resource *res;
	void __iomem *base;
	int nr_opp;

	/* DRAM vote, see mtk_cpufreq_hw_dram_vote() */
	struct icc_path *mem_path;
	unsigned int vote_freq;
	bool vote_want;
	struct irq_work vote_irq_work;
	struct work_struct vote_work;

	/* Idle drop of the DRAM vote, see mtk_cpufreq_hw_vote_apply() */
	struct cpumask cpus;
	struct mutex vote_lock;		/* the fields below */
	bool freq_high;			/* vote_want as the work last saw it */
	bool idle_off;			/* vote dropped: the domain went idle */
	bool vote_on;			/* what the path carries */
	bool dying;			/* cpu_exit has begun */
	unsigned int quiet;		/* idle checks in a row below the bar */
	struct delayed_work idle_work;
	bool wake_armed;		/* rise checks wanted; read unlocked */
	bool wake_req;			/* a rise check saw a busy CPU */
	struct mtk_cpufreq_wake *wake;	/* nr_cpu_ids entries, by CPU number */
	struct list_head vote_node;	/* on mtk_vote_domains */
};

/* Per-CPU idle-time samples, and the deferrable check that brings a dropped
 * vote back when this CPU gets busy
 */
struct mtk_cpufreq_wake {
	struct timer_list timer;
	struct mtk_cpufreq_domain *data;
	u64 rise_idle, rise_wall;	/* at the last rise check */
	u64 drop_idle, drop_wall;	/* at the last idle check */
};

struct mtk_cpufreq_variant {
	int (*init)(struct mtk_cpufreq_priv *priv);
	const u16 reg_offsets[REG_ARRAY_SIZE];
	const bool is_hybrid_dvfs;
	/* DRAM avg and peak bandwidth voted while a domain runs fast, 0: none */
	const u32 dram_vote_kBps;
};

static const struct mtk_cpufreq_variant cpufreq_mtk_base_variant = {
	.reg_offsets = {
		[REG_FREQ_LUT_TABLE]	= 0x0,
		[REG_FREQ_ENABLE]	= 0x84,
		[REG_FREQ_PERF_STATE]	= 0x88,
		[REG_FREQ_HW_STATE]	= 0x8c,
		[REG_EM_POWER_TBL]	= 0x90,
		[REG_FREQ_LATENCY]	= 0x110,
	},
};

static int mtk_cpufreq_hw_mt8196_init(struct mtk_cpufreq_priv *priv)
{
	void __iomem *support, *cci;
	u32 magic;

	priv->fdvfs = devm_of_iomap(priv->dev, priv->dev->of_node, 0, NULL);
	if (IS_ERR(priv->fdvfs))
		return dev_err_probe(priv->dev, PTR_ERR(priv->fdvfs),
				     "failed to get fdvfs iomem\n");

	/*
	 * The CCI request (reg 4) is used only when the FDVFS support word
	 * (reg 5) holds the magic, as ChromeOS checks; a node without them
	 * makes no request.
	 */
	support = devm_of_iomap(priv->dev, priv->dev->of_node, 5, NULL);
	if (IS_ERR(support))
		return 0;

	magic = readl_relaxed(support);
	if (magic != FDVFS_MAGIC) {
		dev_info(priv->dev, "FDVFS support word %#x, no CCI request\n",
			 magic);
		return 0;
	}

	cci = devm_of_iomap(priv->dev, priv->dev->of_node, 4, NULL);
	if (!IS_ERR(cci))
		priv->fdvfs_cci = cci;

	return 0;
}

static void mtk_cpufreq_hw_cci_request(struct mtk_cpufreq_priv *priv)
{
	if (priv->fdvfs_cci)
		writel_relaxed(DIV_ROUND_UP(MT8196_CCI_REQ_KHZ, FDVFS_FDIV_HZ),
			       priv->fdvfs_cci);
}

static const struct mtk_cpufreq_variant cpufreq_mtk_mt8196_variant = {
	.init = mtk_cpufreq_hw_mt8196_init,
	.reg_offsets = {
		[REG_FREQ_LUT_TABLE]	= 0x0,
		[REG_FREQ_ENABLE]	= 0x84,
		[REG_FREQ_PERF_STATE]	= 0x88,
		[REG_FREQ_HW_STATE]	= 0x8c,
		[REG_EM_POWER_TBL]	= 0x90,
		[REG_FREQ_LATENCY]	= 0x114,
	},
	.is_hybrid_dvfs = true,
	/*
	 * 772 DVFSRC units of 64 MB/s (mt8196_bw_units), above the top
	 * DRAM threshold TF-A programs for LPDDR5-8533 (mt8196
	 * mt_vcore_dvfsrc_plat_def.h: DVFSRC_DDR_QOS7 0x2b4 = 692; on rauru
	 * a peak of 0x2b0 gave DRAM level 7, 0x304 to 0x3ff level 8). The
	 * peak goes to SW_PEAK_BW and sets the DRAM level; the average goes
	 * to SW_BW and to SW_EMI_BW (0x60c), which sets the EMI level.
	 */
	.dram_vote_kBps = 772 * 64 * 1000,
};

static int __maybe_unused
mtk_cpufreq_get_cpu_power(struct device *cpu_dev, unsigned long *uW,
			  unsigned long *KHz)
{
	struct mtk_cpufreq_domain *data;
	struct cpufreq_policy *policy;
	int i;

	policy = cpufreq_cpu_get_raw(cpu_dev->id);
	if (!policy)
		return -EINVAL;

	data = policy->driver_data;

	for (i = 0; i < data->nr_opp; i++) {
		if (data->table[i].frequency < *KHz)
			break;
	}
	i--;

	*KHz = data->table[i].frequency;
	/* Provide micro-Watts value to the Energy Model */
	*uW = readl_relaxed(data->reg_bases[REG_EM_POWER_TBL] +
			    i * LUT_ROW_SIZE);

	return 0;
}

static void mtk_cpufreq_hw_fdvfs_switch(unsigned int target_freq,
					struct cpufreq_policy *policy)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	struct mtk_cpufreq_priv *priv = data->parent;
	unsigned int cpu;

	target_freq = DIV_ROUND_UP(target_freq, FDVFS_FDIV_HZ);
	for_each_cpu(cpu, policy->real_cpus) {
		writel_relaxed(target_freq, priv->fdvfs + cpu * 4);
	}
}

/*
 * DRAM follows CPU load: while a domain's frequency is in the upper half of
 * its table, its path votes dram_vote_kBps of average and of peak bandwidth;
 * below, 0. The interconnect sums the averages of the three domains and
 * takes the largest peak: the peak raises the DRAM level and the average the
 * EMI level (a peak alone left an 8-core fill at 21.5 GB/s from 4212 to
 * 7488 MT/s). icc_set_bw()
 * sleeps and fast switching runs in scheduler context, so the switch only
 * records the wanted vote and an irq_work hands it to a work item.
 *
 * A domain that goes idle keeps its last frequency: schedutil changes it
 * only when the domain's CPUs run, so an idle cluster left at its top
 * frequency kept its vote, and with START the DRAM never came down (int9,
 * cpu7 at 3626 MHz while idle). So the vote also ends when the domain is
 * idle:
 *
 * - drop: while the vote is on, a work item looks every
 *   MTK_DRAM_IDLE_CHECK_MS at each CPU's busy share since its last look
 *   (cpufreq's get_cpu_idle_time()). When no CPU of the domain was busy
 *   for MTK_DRAM_IDLE_BUSY_PCT or more over dram_vote_idle_ms, the vote
 *   goes to 0. This timer runs only while a vote is on, so an idle system
 *   wakes for it at most dram_vote_idle_ms / MTK_DRAM_IDLE_CHECK_MS + 1
 *   times after its load ends.
 * - rise: the frequency stays high, so no switch comes to bring the vote
 *   back. While the vote is dropped and the frequency high, every online
 *   CPU of the domain has a pinned, deferrable 1-jiffy timer: it never
 *   wakes an idle CPU, and on a CPU that runs it measures the busy share
 *   since its last run. A share of MTK_DRAM_RISE_BUSY_PCT or more brings
 *   the vote back. The first run after an idle stretch sees mostly idle,
 *   so the rise comes at the second tick of a busy CPU: within 2 jiffies
 *   plus the work item and the DVFSRC's DRAM step.
 * - a switch from the lower to the upper half of the table brings it back
 *   at once, as before.
 *
 * dram_vote_idle_ms = 0 turns the drop off: the vote follows the clock
 * alone.
 */
#define MTK_DRAM_IDLE_CHECK_MS		50
#define MTK_DRAM_IDLE_BUSY_PCT		10
#define MTK_DRAM_RISE_BUSY_PCT		50

static unsigned int dram_vote_idle_ms = 100;

/* Domains with a DRAM path, for a change of dram_vote_idle_ms */
static LIST_HEAD(mtk_vote_domains);
static DEFINE_MUTEX(mtk_vote_domains_lock);	/* before any vote_lock */

/* Busy share in percent since *idle_prev / *wall_prev, which move to now */
static unsigned int mtk_cpufreq_busy_pct(unsigned int cpu, u64 *idle_prev,
					 u64 *wall_prev)
{
	u64 wall, idle = get_cpu_idle_time(cpu, &wall, 0);
	u64 d_wall = wall - *wall_prev, d_idle = idle - *idle_prev;

	*idle_prev = idle;
	*wall_prev = wall;
	if (!d_wall || d_idle >= d_wall)
		return 0;
	return div64_u64((d_wall - d_idle) * 100, d_wall);
}

static void mtk_cpufreq_hw_wake_fn(struct timer_list *t)
{
	struct mtk_cpufreq_wake *w = timer_container_of(w, t, timer);
	struct mtk_cpufreq_domain *data = w->data;
	unsigned int cpu = w - data->wake;

	/* the timer of a CPU gone offline was moved to another; let it end */
	if (!cpu_online(cpu))
		return;

	if (mtk_cpufreq_busy_pct(cpu, &w->rise_idle, &w->rise_wall) >=
	    MTK_DRAM_RISE_BUSY_PCT) {
		WRITE_ONCE(data->wake_req, true);
		queue_work(system_highpri_wq, &data->vote_work);
		return;
	}
	/* a disarm racing with this run leaves at most one more run */
	if (READ_ONCE(data->wake_armed))
		mod_timer(&w->timer, jiffies + 1);
}

static void mtk_cpufreq_hw_wake_arm(struct mtk_cpufreq_domain *data)
{
	unsigned int cpu;

	WRITE_ONCE(data->wake_armed, true);
	for_each_cpu_and(cpu, &data->cpus, cpu_online_mask) {
		struct mtk_cpufreq_wake *w = &data->wake[cpu];

		if (timer_pending(&w->timer))
			continue;
		mtk_cpufreq_busy_pct(cpu, &w->rise_idle, &w->rise_wall);
		w->timer.expires = jiffies + 1;
		add_timer_on(&w->timer, cpu);
	}
}

static void mtk_cpufreq_hw_wake_disarm(struct mtk_cpufreq_domain *data)
{
	unsigned int cpu;

	WRITE_ONCE(data->wake_armed, false);
	for_each_cpu(cpu, &data->cpus)
		timer_delete(&data->wake[cpu].timer);
}

/* With vote_lock held: carry freq_high && !idle_off on the path */
static void mtk_cpufreq_hw_vote_apply(struct mtk_cpufreq_domain *data)
{
	bool on = data->freq_high && !data->idle_off;
	u32 bw = on ? data->parent->variant->dram_vote_kBps : 0;
	unsigned int cpu;

	if (on != data->vote_on) {
		icc_set_bw(data->mem_path, bw, bw);
		data->vote_on = on;
	}

	if (on && READ_ONCE(dram_vote_idle_ms)) {
		if (!delayed_work_pending(&data->idle_work)) {
			for_each_cpu_and(cpu, &data->cpus, cpu_online_mask)
				mtk_cpufreq_busy_pct(cpu, &data->wake[cpu].drop_idle,
						     &data->wake[cpu].drop_wall);
			data->quiet = 0;
			queue_delayed_work(system_unbound_wq, &data->idle_work,
					   msecs_to_jiffies(MTK_DRAM_IDLE_CHECK_MS));
		}
	} else {
		cancel_delayed_work(&data->idle_work);
	}

	if (data->freq_high && data->idle_off)
		mtk_cpufreq_hw_wake_arm(data);
	else
		mtk_cpufreq_hw_wake_disarm(data);
}

static void mtk_cpufreq_hw_vote_work(struct work_struct *work)
{
	struct mtk_cpufreq_domain *data =
		container_of(work, struct mtk_cpufreq_domain, vote_work);
	bool high = READ_ONCE(data->vote_want);

	mutex_lock(&data->vote_lock);
	if (data->dying)
		goto out;
	/* a rise into the upper half, or a busy CPU, ends an idle drop */
	if ((high && !data->freq_high) || xchg(&data->wake_req, false))
		data->idle_off = false;
	data->freq_high = high;
	mtk_cpufreq_hw_vote_apply(data);
out:
	mutex_unlock(&data->vote_lock);
}

static void mtk_cpufreq_hw_idle_work(struct work_struct *work)
{
	struct mtk_cpufreq_domain *data =
		container_of(to_delayed_work(work), struct mtk_cpufreq_domain,
			     idle_work);
	unsigned int idle_ms = READ_ONCE(dram_vote_idle_ms);
	unsigned int cpu, busy = 0;

	mutex_lock(&data->vote_lock);
	/* off, turned off, or requeued with fresh samples while this waited */
	if (data->dying || !data->vote_on || !idle_ms ||
	    delayed_work_pending(&data->idle_work))
		goto out;

	/* an offline CPU's idle time stops while its wall time runs on */
	for_each_cpu_and(cpu, &data->cpus, cpu_online_mask)
		busy = max(busy, mtk_cpufreq_busy_pct(cpu, &data->wake[cpu].drop_idle,
						      &data->wake[cpu].drop_wall));

	data->quiet = busy < MTK_DRAM_IDLE_BUSY_PCT ? data->quiet + 1 : 0;
	if (data->quiet * MTK_DRAM_IDLE_CHECK_MS >= idle_ms) {
		data->idle_off = true;
		mtk_cpufreq_hw_vote_apply(data);
	} else {
		queue_delayed_work(system_unbound_wq, &data->idle_work,
				   msecs_to_jiffies(MTK_DRAM_IDLE_CHECK_MS));
	}
out:
	mutex_unlock(&data->vote_lock);
}

/*
 * A new dram_vote_idle_ms takes effect at once, with no frequency change
 * needed: 0 brings back every vote a domain's clock asks for, and a
 * non-zero value starts the idle check of every vote that is on.
 */
static int mtk_dram_vote_idle_ms_set(const char *val, const struct kernel_param *kp)
{
	struct mtk_cpufreq_domain *data;
	int ret;

	ret = param_set_uint(val, kp);
	if (ret)
		return ret;

	mutex_lock(&mtk_vote_domains_lock);
	list_for_each_entry(data, &mtk_vote_domains, vote_node) {
		mutex_lock(&data->vote_lock);
		if (!data->dying) {
			if (!READ_ONCE(dram_vote_idle_ms))
				data->idle_off = false;
			mtk_cpufreq_hw_vote_apply(data);
		}
		mutex_unlock(&data->vote_lock);
	}
	mutex_unlock(&mtk_vote_domains_lock);

	return 0;
}

static const struct kernel_param_ops mtk_dram_vote_idle_ms_ops = {
	.set = mtk_dram_vote_idle_ms_set,
	.get = param_get_uint,
};
module_param_cb(dram_vote_idle_ms, &mtk_dram_vote_idle_ms_ops, &dram_vote_idle_ms, 0644);
MODULE_PARM_DESC(dram_vote_idle_ms,
		 "Drop a domain's DRAM vote after its CPUs were idle this long, 0: never (default 100)");

static void mtk_cpufreq_hw_vote_irq_work(struct irq_work *irq_work)
{
	struct mtk_cpufreq_domain *data =
		container_of(irq_work, struct mtk_cpufreq_domain, vote_irq_work);

	queue_work(system_highpri_wq, &data->vote_work);
}

static void mtk_cpufreq_hw_dram_vote(struct mtk_cpufreq_domain *data,
				     unsigned int freq)
{
	bool want = freq >= data->vote_freq;

	if (!data->mem_path || READ_ONCE(data->vote_want) == want)
		return;

	WRITE_ONCE(data->vote_want, want);
	irq_work_queue(&data->vote_irq_work);
}

static int mtk_cpufreq_hw_target_index(struct cpufreq_policy *policy,
				       unsigned int index)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	unsigned int target_freq;

	target_freq = policy->freq_table[index].frequency;
	if (data->parent->fdvfs)
		mtk_cpufreq_hw_fdvfs_switch(target_freq, policy);
	else
		writel_relaxed(index, data->reg_bases[REG_FREQ_PERF_STATE]);

	mtk_cpufreq_hw_dram_vote(data, target_freq);

	return 0;
}

static unsigned int mtk_cpufreq_hw_get(unsigned int cpu)
{
	struct mtk_cpufreq_domain *data;
	struct cpufreq_policy *policy;
	unsigned int index;

	policy = cpufreq_cpu_get_raw(cpu);
	if (!policy)
		return 0;

	data = policy->driver_data;

	index = readl_relaxed(data->reg_bases[REG_FREQ_PERF_STATE]);
	index = min(index, LUT_MAX_ENTRIES - 1);

	return data->table[index].frequency;
}

static unsigned int mtk_cpufreq_hw_fast_switch(struct cpufreq_policy *policy,
					       unsigned int target_freq)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	unsigned int index;

	index = cpufreq_table_find_index_dl(policy, target_freq, false);

	if (data->parent->fdvfs)
		mtk_cpufreq_hw_fdvfs_switch(target_freq, policy);
	else
		writel_relaxed(index, data->reg_bases[REG_FREQ_PERF_STATE]);

	mtk_cpufreq_hw_dram_vote(data, policy->freq_table[index].frequency);

	return policy->freq_table[index].frequency;
}

static int mtk_cpu_create_freq_table(struct platform_device *pdev,
				     struct mtk_cpufreq_domain *data)
{
	struct device *dev = &pdev->dev;
	u32 temp, i, freq, prev_freq = 0;
	void __iomem *base_table;

	data->table = devm_kzalloc_objs(dev, *data->table, LUT_MAX_ENTRIES + 1);
	if (!data->table)
		return -ENOMEM;

	base_table = data->reg_bases[REG_FREQ_LUT_TABLE];

	for (i = 0; i < LUT_MAX_ENTRIES; i++) {
		temp = readl_relaxed(base_table + (i * LUT_ROW_SIZE));
		freq = FIELD_GET(LUT_FREQ, temp) * 1000;

		if (freq == prev_freq)
			break;

		data->table[i].frequency = freq;

		dev_dbg(dev, "index=%d freq=%d\n", i, data->table[i].frequency);

		prev_freq = freq;
	}

	data->table[i].frequency = CPUFREQ_TABLE_END;
	data->nr_opp = i;

	return 0;
}

static int mtk_cpu_resources_init(struct platform_device *pdev,
				  struct cpufreq_policy *policy,
				  struct mtk_cpufreq_priv *priv)
{
	struct mtk_cpufreq_domain *data;
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct of_phandle_args args;
	void __iomem *base;
	int ret, i;
	int index;

	data = devm_kzalloc_obj(dev, *data);
	if (!data)
		return -ENOMEM;

	ret = of_perf_domain_get_sharing_cpumask(policy->cpu, "performance-domains",
						 "#performance-domain-cells",
						 policy->cpus, &args);
	if (ret < 0)
		return ret;

	index = args.args[0];
	of_node_put(args.np);

	if (index < MTK_CPUFREQ_MAX_VOTE_DOMAINS)
		data->mem_path = priv->mem_path[index];

	/*
	 * In a cpufreq with hybrid DVFS, such as the MT8196, the first declared
	 * register range is for FDVFS, followed by the frequency domain MMIOs.
	 */
	if (priv->variant->is_hybrid_dvfs)
		index++;

	data->parent = priv;

	res = platform_get_resource(pdev, IORESOURCE_MEM, index);
	if (!res) {
		dev_err(dev, "failed to get mem resource %d\n", index);
		return -ENODEV;
	}

	if (!request_mem_region(res->start, resource_size(res), res->name)) {
		dev_err(dev, "failed to request resource %pR\n", res);
		return -EBUSY;
	}

	base = ioremap(res->start, resource_size(res));
	if (!base) {
		dev_err(dev, "failed to map resource %pR\n", res);
		ret = -ENOMEM;
		goto release_region;
	}

	data->base = base;
	data->res = res;

	for (i = REG_FREQ_LUT_TABLE; i < REG_ARRAY_SIZE; i++)
		data->reg_bases[i] = base + priv->variant->reg_offsets[i];

	ret = mtk_cpu_create_freq_table(pdev, data);
	if (ret) {
		dev_info(dev, "Domain-%d failed to create freq table\n", index);
		return ret;
	}

	policy->freq_table = data->table;
	policy->driver_data = data;

	if (data->mem_path) {
		unsigned int max_freq = 0;

		for (i = 0; i < data->nr_opp; i++)
			max_freq = max(max_freq, data->table[i].frequency);
		data->vote_freq = max_freq / 2;

		data->wake = devm_kcalloc(dev, nr_cpu_ids, sizeof(*data->wake),
					  GFP_KERNEL);
		if (!data->wake) {
			iounmap(base);
			ret = -ENOMEM;
			goto release_region;
		}
		cpumask_copy(&data->cpus, policy->cpus);
		for_each_cpu(i, &data->cpus) {
			data->wake[i].data = data;
			timer_setup(&data->wake[i].timer, mtk_cpufreq_hw_wake_fn,
				    TIMER_DEFERRABLE | TIMER_PINNED);
		}
		mutex_init(&data->vote_lock);
		INIT_DELAYED_WORK(&data->idle_work, mtk_cpufreq_hw_idle_work);
		init_irq_work(&data->vote_irq_work, mtk_cpufreq_hw_vote_irq_work);
		INIT_WORK(&data->vote_work, mtk_cpufreq_hw_vote_work);
		mutex_lock(&mtk_vote_domains_lock);
		list_add(&data->vote_node, &mtk_vote_domains);
		mutex_unlock(&mtk_vote_domains_lock);
	}

	return 0;
release_region:
	release_mem_region(res->start, resource_size(res));
	return ret;
}

static int mtk_cpufreq_hw_cpu_init(struct cpufreq_policy *policy)
{
	struct platform_device *pdev = cpufreq_get_driver_data();
	int sig, pwr_hw = CPUFREQ_HW_STATUS | SVS_HW_STATUS;
	struct mtk_cpufreq_domain *data;
	unsigned int latency;
	int ret;

	/* Get the bases of cpufreq for domains */
	ret = mtk_cpu_resources_init(pdev, policy, platform_get_drvdata(pdev));
	if (ret) {
		dev_info(&pdev->dev, "CPUFreq resource init failed\n");
		return ret;
	}

	data = policy->driver_data;

	latency = readl_relaxed(data->reg_bases[REG_FREQ_LATENCY]) * 1000;
	if (!latency)
		latency = CPUFREQ_DEFAULT_TRANSITION_LATENCY_NS;

	policy->cpuinfo.transition_latency = latency;
	policy->fast_switch_possible = true;

	/* HW should be in enabled state to proceed now */
	writel_relaxed(0x1, data->reg_bases[REG_FREQ_ENABLE]);
	if (readl_poll_timeout(data->reg_bases[REG_FREQ_HW_STATE], sig,
			       (sig & pwr_hw) == pwr_hw, POLL_USEC,
			       TIMEOUT_USEC)) {
		if (!(sig & CPUFREQ_HW_STATUS)) {
			pr_info("cpufreq hardware of CPU%d is not enabled\n",
				policy->cpu);
			/* no cpu_exit follows a failed cpu_init */
			if (data->mem_path) {
				mutex_lock(&mtk_vote_domains_lock);
				list_del(&data->vote_node);
				mutex_unlock(&mtk_vote_domains_lock);
			}
			return -ENODEV;
		}

		pr_info("SVS of CPU%d is not enabled\n", policy->cpu);
	}

	return 0;
}

static void mtk_cpufreq_hw_cpu_exit(struct cpufreq_policy *policy)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	struct resource *res = data->res;
	void __iomem *base = data->base;

	if (data->mem_path) {
		unsigned int cpu;

		mutex_lock(&mtk_vote_domains_lock);
		list_del(&data->vote_node);
		mutex_unlock(&mtk_vote_domains_lock);

		/* the work items do nothing from here on */
		mutex_lock(&data->vote_lock);
		data->dying = true;
		mutex_unlock(&data->vote_lock);

		irq_work_sync(&data->vote_irq_work);
		cancel_work_sync(&data->vote_work);
		cancel_delayed_work_sync(&data->idle_work);
		WRITE_ONCE(data->wake_armed, false);
		for_each_cpu(cpu, &data->cpus)
			timer_delete_sync(&data->wake[cpu].timer);
		/* a last rise check may have queued the work again */
		cancel_work_sync(&data->vote_work);
		WRITE_ONCE(data->vote_want, false);
		icc_set_bw(data->mem_path, 0, 0);
	}

	/* HW should be in paused state now */
	writel_relaxed(0x0, data->reg_bases[REG_FREQ_ENABLE]);
	iounmap(base);
	release_mem_region(res->start, resource_size(res));
}

static void mtk_cpufreq_register_em(struct cpufreq_policy *policy)
{
	struct em_data_callback em_cb = EM_DATA_CB(mtk_cpufreq_get_cpu_power);
	struct mtk_cpufreq_domain *data = policy->driver_data;

	em_dev_register_perf_domain(get_cpu_device(policy->cpu), data->nr_opp,
				    &em_cb, policy->cpus, true);
}

static struct cpufreq_driver cpufreq_mtk_hw_driver = {
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= mtk_cpufreq_hw_target_index,
	.get		= mtk_cpufreq_hw_get,
	.init		= mtk_cpufreq_hw_cpu_init,
	.exit		= mtk_cpufreq_hw_cpu_exit,
	.register_em	= mtk_cpufreq_register_em,
	.fast_switch	= mtk_cpufreq_hw_fast_switch,
	.name		= "mtk-cpufreq-hw",
};

static int mtk_cpufreq_hw_driver_probe(struct platform_device *pdev)
{
	struct mtk_cpufreq_priv *priv;
	const void *data;
	int ret, cpu, i;
	struct device *cpu_dev;
	struct regulator *cpu_reg;

	/* Make sure that all CPU supplies are available before proceeding. */
	for_each_present_cpu(cpu) {
		cpu_dev = get_cpu_device(cpu);
		if (!cpu_dev)
			return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
					     "Failed to get cpu%d device\n", cpu);

		cpu_reg = devm_regulator_get(cpu_dev, "cpu");
		if (IS_ERR(cpu_reg))
			return dev_err_probe(&pdev->dev, PTR_ERR(cpu_reg),
					     "CPU%d regulator get failed\n", cpu);
	}


	data = of_device_get_match_data(&pdev->dev);
	if (!data)
		return -EINVAL;

	priv = devm_kzalloc_obj(&pdev->dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->variant = data;
	priv->dev = &pdev->dev;

	/*
	 * Paths of the DRAM vote; NULL each when the node names none. The
	 * vote is optional: if the interconnect provider (the DVFSRC) never
	 * comes, run without it once the driver core stops waiting, so CPU
	 * frequency control and the CCI request do not hang on it.
	 */
	if (priv->variant->dram_vote_kBps) {
		for (i = 0; i < MTK_CPUFREQ_MAX_VOTE_DOMAINS; i++) {
			struct icc_path *path;

			path = devm_of_icc_get_by_index(&pdev->dev, i);
			if (!IS_ERR(path)) {
				priv->mem_path[i] = path;
				continue;
			}

			ret = PTR_ERR(path);
			if (ret == -EPROBE_DEFER)
				ret = driver_deferred_probe_check_state(&pdev->dev);
			if (ret == -EPROBE_DEFER)
				return ret;

			dev_warn(&pdev->dev, "no DRAM vote: path of domain %d: %d\n",
				 i, ret);
			memset(priv->mem_path, 0, sizeof(priv->mem_path));
			break;
		}
	}

	if (priv->variant->init) {
		ret = priv->variant->init(priv);
		if (ret)
			return ret;
	}

	platform_set_drvdata(pdev, priv);
	cpufreq_mtk_hw_driver.driver_data = pdev;

	ret = cpufreq_register_driver(&cpufreq_mtk_hw_driver);
	if (ret) {
		dev_err(&pdev->dev, "CPUFreq HW driver failed to register\n");
		return ret;
	}

	mtk_cpufreq_hw_cci_request(priv);

	return 0;
}

/* ChromeOS has no resume hook; repeat the request in case S3 lost it */
static int mtk_cpufreq_hw_resume(struct device *dev)
{
	mtk_cpufreq_hw_cci_request(dev_get_drvdata(dev));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_cpufreq_hw_pm_ops, NULL,
				mtk_cpufreq_hw_resume);

static void mtk_cpufreq_hw_driver_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&cpufreq_mtk_hw_driver);
}

static const struct of_device_id mtk_cpufreq_hw_match[] = {
	{ .compatible = "mediatek,cpufreq-hw", .data = &cpufreq_mtk_base_variant },
	{ .compatible = "mediatek,mt8196-cpufreq-hw", .data = &cpufreq_mtk_mt8196_variant },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_cpufreq_hw_match);

static struct platform_driver mtk_cpufreq_hw_driver = {
	.probe = mtk_cpufreq_hw_driver_probe,
	.remove = mtk_cpufreq_hw_driver_remove,
	.driver = {
		.name = "mtk-cpufreq-hw",
		.of_match_table = mtk_cpufreq_hw_match,
		.pm = pm_sleep_ptr(&mtk_cpufreq_hw_pm_ops),
	},
};
module_platform_driver(mtk_cpufreq_hw_driver);

MODULE_AUTHOR("Hector Yuan <hector.yuan@mediatek.com>");
MODULE_DESCRIPTION("Mediatek cpufreq-hw driver");
MODULE_LICENSE("GPL v2");
