// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8196 low-power notifications to TF-A for suspend-to-idle.
 *
 * TF-A for MT8196 (plat/mediatek/drivers/cpu_pm/cpcv5_4), when compiled
 * with CPU_PM_SUSPEND_NOTIFY defined, takes its suspend scenario, power
 * state MT_PLAT_PWR_STATE_SUSPEND with the SPM suspend entry, only when
 * every online CPU has been marked by the kernel through the
 * MTK_SIP_MTK_LPM_CONTROL call, user CPU_PM_LP, id SUSPEND_SRC
 * (IS_PLAT_ALL_ONLINE_CORES_S2IDLE in mt_cpu_pm.c). Unmarked, the last CPU
 * down tries the generic MCUSYS-off idle scenario instead.
 *
 * The CPUs are marked after the noirq device suspend and unmarked before
 * the noirq resume (platform_s2idle_ops prepare_late and restore_early).
 * Only the s2idle CPU idle state requests the MCUSYS power level, so the
 * mark does not change runtime idle.
 *
 * Mainline TF-A's make never passes CPU_PM_SUSPEND_NOTIFY to the compiler
 * (plat_config.mk sets it, no add_defined_option names it), so a BL31 built
 * from it ignores the mark and selects the suspend scenario by the state id
 * 0x80ff. Whether the BL31 on a board is built like that is what the mark
 * is kept for.
 *
 * debugfs mtk_lpm/status reads what TF-A records of the MCUSYS-level
 * attempts: the number of MCUSYS-off entries and the name of the last one,
 * and the outcome of the last attempt (ok, a held power request, the
 * last-core protection, or no valid SPM constraint). TF-A's LPM dispatcher
 * answers 0 for a user or id it does not have, so these read 0 on a BL31
 * without them too. debugfs mtk_lpm/probe tells the two apart:
 *   spm_canary       the SPM user's PHYPLL_MODE GET, which returns
 *                    SPM_POWER_ON_VAL0 (0x1c004004): equal to that register
 *                    when the dispatcher reaches its users
 *   cpupm_lp_canary  the CPU_PM_LP user's counter switch, read, set to 1,
 *                    read again and set back: 1 when the user that keeps
 *                    the MCUSYS record is there
 *   psci_stat_count  PSCI_STAT_COUNT, when the firmware has it, for each
 *                    DT idle state and CPU: for a state above the core
 *                    level, how often PSCI coordinated the CPU's group
 *                    (level 1, CPUs 0-3, 4-6, 7) or the system (level 2)
 *                    off; TF-A keeps it per power domain node, so every
 *                    CPU of a node reads the same number
 */

#include <linux/arm-smccc.h>
#include <linux/cpumask.h>
#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/seq_file.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/suspend.h>
#include <uapi/linux/psci.h>
#include <asm/cputype.h>
#include <asm/smp_plat.h>

#define MTK_SIP_MTK_LPM_CONTROL		MTK_SIP_SMC_CMD(0x507)

/* TF-A plat/mediatek/include/lpm_v2/mt_lpm_smc.h */
#define MT_LPM_SMC_MAGIC		0xda000000
#define MT_LPM_SMC_USER_SPM		2
#define MT_LPM_SMC_USER_CPU_PM_LP	3
#define MT_LPM_SMC_ID(user, id)		(MT_LPM_SMC_MAGIC | ((user) << 16) | (id))
#define MT_LPM_SMC_ACT_SET		BIT(0)
#define MT_LPM_SMC_ACT_CLR		BIT(1)
#define MT_LPM_SMC_ACT_GET		BIT(2)

/* TF-A cpcv5_4 mt_cpu_pm.h, enum mt_cpu_pm_lp_smc_id */
#define CPU_PM_LP_SUSPEND_SRC		6
#define CPU_PM_LP_COUNTER_CTRL		7
#define CPU_PM_LP_RECORD_CTRL		8
#define CPU_PM_LP_SUSPEND_ABORT_REASON	9

/* TF-A drivers/spm/common/mt_spm_smc.h, enum mt_spm_smc_uid */
#define MT_SPM_SMC_UID_PHYPLL_MODE	4

static bool s2idle_notify = true;
module_param(s2idle_notify, bool, 0644);
MODULE_PARM_DESC(s2idle_notify,
		 "Mark the CPUs for TF-A's suspend scenario during s2idle (default: on)");

static bool marked;

static unsigned long mtk_lpm_user_call(u32 user, u32 id, unsigned long act,
				       unsigned long arg)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_MTK_LPM_CONTROL, MT_LPM_SMC_ID(user, id),
		      act, arg, 0, 0, 0, 0, &res);
	return res.a0;
}

static unsigned long mtk_lpm_call(u32 id, unsigned long act, unsigned long arg)
{
	return mtk_lpm_user_call(MT_LPM_SMC_USER_CPU_PM_LP, id, act, arg);
}

/* TF-A numbers the CPUs by MPIDR affinity 1 (plat_mediatek_calc_core_pos) */
static void mtk_lpm_mark(unsigned long act)
{
	unsigned int cpu;

	for_each_online_cpu(cpu)
		mtk_lpm_call(CPU_PM_LP_SUSPEND_SRC, act,
			     MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1));
}

static int mtk_lpm_s2idle_prepare_late(void)
{
	if (READ_ONCE(s2idle_notify)) {
		mtk_lpm_mark(MT_LPM_SMC_ACT_SET);
		marked = true;
	}
	return 0;
}

static void mtk_lpm_s2idle_restore_early(void)
{
	if (marked) {
		mtk_lpm_mark(MT_LPM_SMC_ACT_CLR);
		marked = false;
	}
}

static const struct platform_s2idle_ops mtk_lpm_s2idle_ops = {
	.prepare_late = mtk_lpm_s2idle_prepare_late,
	.restore_early = mtk_lpm_s2idle_restore_early,
};

static const char * const mtk_lpm_abort_reason[] = {
	"ok", "power request held", "last core protection", "no valid constraint",
};

static int mtk_lpm_status_show(struct seq_file *m, void *v)
{
	unsigned long reason, count, name[2];
	char buf[17];
	int i;

	count = mtk_lpm_call(CPU_PM_LP_RECORD_CTRL, MT_LPM_SMC_ACT_GET, 0);
	/* TF-A hands out the 16-byte name in two halves, alternately */
	name[0] = mtk_lpm_call(CPU_PM_LP_RECORD_CTRL, MT_LPM_SMC_ACT_GET, 1);
	name[1] = mtk_lpm_call(CPU_PM_LP_RECORD_CTRL, MT_LPM_SMC_ACT_GET, 1);
	for (i = 0; i < 16; i++)
		buf[i] = (name[i / 8] >> ((i % 8) * 8)) & 0xff;
	buf[16] = '\0';

	reason = mtk_lpm_call(CPU_PM_LP_SUSPEND_ABORT_REASON, MT_LPM_SMC_ACT_GET, 0);

	seq_printf(m, "mcusys_off_count %lu\n", count);
	seq_printf(m, "mcusys_off_last %s\n", buf[0] ? buf : "-");
	seq_printf(m, "last_attempt %lu (%s)\n", reason,
		   reason < ARRAY_SIZE(mtk_lpm_abort_reason) ?
		   mtk_lpm_abort_reason[reason] : "unknown");
	seq_printf(m, "s2idle_notify %d\n", READ_ONCE(s2idle_notify));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_lpm_status);

static unsigned long mtk_lpm_psci(u32 fn, unsigned long a1, unsigned long a2)
{
	struct arm_smccc_res res;

	arm_smccc_smc(fn, a1, a2, 0, 0, 0, 0, 0, &res);
	return res.a0;
}

static int mtk_lpm_probe_show(struct seq_file *m, void *v)
{
	unsigned long before, after, feat;
	struct device_node *np;
	unsigned int cpu;
	u32 param;

	seq_printf(m, "spm_canary 0x%lx\n",
		   mtk_lpm_user_call(MT_LPM_SMC_USER_SPM, MT_SPM_SMC_UID_PHYPLL_MODE,
				     MT_LPM_SMC_ACT_GET, 0));

	before = mtk_lpm_call(CPU_PM_LP_COUNTER_CTRL, MT_LPM_SMC_ACT_GET, 0);
	mtk_lpm_call(CPU_PM_LP_COUNTER_CTRL, MT_LPM_SMC_ACT_SET, 1);
	after = mtk_lpm_call(CPU_PM_LP_COUNTER_CTRL, MT_LPM_SMC_ACT_GET, 0);
	mtk_lpm_call(CPU_PM_LP_COUNTER_CTRL, MT_LPM_SMC_ACT_SET, before ? 1 : 0);
	seq_printf(m, "cpupm_lp_canary %lu %lu\n", before, after);

	/* PSCI_FEATURES returns a 32-bit int: NOT_SUPPORTED is -1 */
	feat = mtk_lpm_psci(PSCI_1_0_FN_PSCI_FEATURES, PSCI_1_0_FN64_STAT_COUNT, 0);
	if ((int)feat < 0) {
		seq_printf(m, "psci_stat_count unsupported %d\n", (int)feat);
		return 0;
	}

	for_each_compatible_node(np, NULL, "arm,idle-state") {
		if (of_property_read_u32(np, "arm,psci-suspend-param", &param))
			continue;
		seq_printf(m, "psci_stat_count %pOFn 0x%08x", np, param);
		for_each_possible_cpu(cpu)
			seq_printf(m, " %lu",
				   mtk_lpm_psci(PSCI_1_0_FN64_STAT_COUNT,
						cpu_logical_map(cpu), param));
		seq_putc(m, '\n');
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_lpm_probe);

static int __init mtk_lpm_init(void)
{
	struct dentry *dir;

	if (!of_machine_is_compatible("mediatek,mt8196"))
		return 0;

	s2idle_set_ops(&mtk_lpm_s2idle_ops);

	dir = debugfs_create_dir("mtk_lpm", NULL);
	debugfs_create_file("status", 0444, dir, NULL, &mtk_lpm_status_fops);
	debugfs_create_file("probe", 0400, dir, NULL, &mtk_lpm_probe_fops);
	return 0;
}
late_initcall(mtk_lpm_init);
