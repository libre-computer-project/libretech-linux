// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT8196 multimedia SMMU: the wrapper registers next to the SMMU,
 * and a trap that shows a master which bypasses translation.
 *
 * The wrapper sits 0x1e0000 past the SMMU base, outside its "reg". ChromeOS
 * programs it from arm-smmu-v3-mediatek.c; this file keeps only what the
 * staged bring-up needs:
 *
 *  - GLB_CTL0.STD_AXI_MODE_DIS, which ChromeOS sets for the MM SMMU only
 *    ("used for MM_SMMU read command overtaking"). The decoder's pictures are
 *    exact without it too (rauru, mtk_mm_wrapper=0).
 *  - The wrapper's interrupt status, which feeds the "combined" line and is
 *    acknowledged here, so that a second event raises a second edge.
 *  - The TBU translation-fault monitors, which name the stream and address
 *    of a faulting transaction.
 *
 * The trap is a no-map reserved-memory region named by "mediatek,bypass-trap".
 * It is filled with a pattern at probe. A test confines its masters' IOVAs to
 * the trap's own physical range (reserved-memory "iommu-addresses"), so a
 * master that bypasses translation writes into the trap and nowhere else.
 * "mtk_mm_state" reports the wrapper, CR0, the queues, the system resumes, the
 * fault monitors and the number of trap words changed.
 *
 * The stream probe tells a master with an unexpected stream ID apart from one
 * that never reaches this SMMU (rauru, int11: the decoder wrote IOVAs into the
 * trap with no event). Writing 1 to "mtk_mm_stream_probe" sets every
 * unattached stream below 256 invalid, except those in mtk_mm_probe_keep
 * (display 144 and VCP 160 by default). Their traffic is then aborted, and each
 * raises C_BAD_STE with its stream ID, which "mtk_mm_state" lists. Writing 0
 * restores bypass.
 * Writing to "mtk_mm_rearm" refills the trap and clears that list. Optionally,
 * "mediatek,probe-smi-commons" names SMI common blocks in MMinfra whose
 * bus-select and arbitration registers "mtk_mm_state" prints, read-only.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kstrtox.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/sysfs.h>

#include "arm-smmu-v3.h"

#define MTK_MM_WP_OFFSET		0x1e0000

#define MTK_MM_WP_GLB_CTL0		0x0
#define CTL0_STD_AXI_MODE_DIS		BIT(0)
#define CTL0_DCM_EN			BIT(2)
#define CTL0_ABT_CNT_CLR		BIT(6)
#define CTL0_CFG_TAB_DCM_EN		BIT(11)
#define CTL0_TCU2SLC_DCM_EN		BIT(18)
#define CTL0_APB_DCM_EN			BIT(19)
#define CTL0_DVM_DCM_EN			BIT(20)

#define MTK_MM_WP_IRQ_STA		0x80
#define MTK_MM_WP_IRQ_ACK		0x84
#define MTK_MM_WP_IRQ_ACK_CNT		0x88
#define IRQ_ACK_CNT_MSK			GENMASK(7, 0)
#define MTK_MM_WP_IRQ_CNT(n)		(0x100 + 4 * (n))
/* TCU global, CMD_SYNC, event queue, PRI and PMU interrupts */
#define MTK_MM_WP_IRQ_TCU_MSK		GENMASK(4, 0)

#define MTK_MM_WP_TCU_CTL1_AXSLC	0x204
#define AXSLC_SLC_SB_ONLY_EN		BIT(1)
#define AXSLC_FIELD			GENMASK(8, 4)
#define AXSLC_SET			(BIT(5) | BIT(6) | BIT(7))

/* Translation-fault monitors, one read and one write set per TBU */
#define MTK_MM_TBU_CNT			3
#define MTK_MM_WP_TFM0(tbu, wr)		(0x380 + 0x100 * (tbu) + 0x10 * (wr))
#define MTK_MM_WP_TFM1(tbu, wr)		(0x384 + 0x100 * (tbu) + 0x10 * (wr))
#define MTK_MM_WP_TFM2(tbu, wr)		(0x388 + 0x100 * (tbu) + 0x10 * (wr))
#define TFM0_FAULT_DET			BIT(31)
#define TFM0_AXI_ID			GENMASK(19, 0)
#define TFM1_VA_31_12			GENMASK(31, 12)
#define TFM1_VA_35_32			GENMASK(3, 0)
#define TFM2_SID			GENMASK(7, 0)
#define TFM2_SECSID			BIT(17)

#define MTK_MM_TRAP_WORD(pa)		((u64)(pa) ^ 0x5afec0de5afec0deULL)

/* The staged stream range of arm-smmu-v3.c */
#define MTK_MM_PROBE_SIDS		256

/* SMI common registers (ChromeOS mtk-smi.c), printed by the read-only dump */
#define MTK_MM_SMI_MAX			8
static const u16 mtk_mm_smi_regs[] = {
	0x100,	/* L1LEN */
	0x104, 0x108, 0x10c, 0x110, 0x114, 0x118, 0x11c, 0x120, /* L1ARB0-7 */
	0x200,	/* L1_ARB */
	0x220,	/* BUS_SEL */
	0x230, 0x234, 0x238, 0x23c, 0x244, /* READ_FIFO_TH, M4U_TH, FIFO_TH1/2, PREULTRA_MASK1 */
	0x300,	/* DCM */
	0x444,	/* DUMMY */
};

struct arm_smmu_mtk_mm {
	void __iomem	*wp;
	u64		*trap;
	phys_addr_t	trap_base;
	size_t		trap_size;
	atomic_t	faults;

	/* The stream probe and the events it raises */
	struct mutex	probe_lock;
	bool		probing;
	unsigned int	probe_invalid;
	DECLARE_BITMAP(event_sids, MTK_MM_PROBE_SIDS);
	atomic_t	events;
	atomic_t	events_bad_ste;
	atomic_t	events_high_sid;

	void __iomem	*smi[MTK_MM_SMI_MAX];
	u32		smi_pa[MTK_MM_SMI_MAX];
	unsigned int	nsmi;

	/* System resumes, and those that found the registers lost */
	unsigned int	resumes;
	unsigned int	reprogrammed;
};

static int mtk_mm_wrapper = 2;
module_param(mtk_mm_wrapper, int, 0444);
MODULE_PARM_DESC(mtk_mm_wrapper,
		 "MT8196 MM SMMU wrapper at probe: 0 untouched, 1 STD_AXI_MODE_DIS, 2 all ChromeOS sets (default)");

/*
 * Display EXDMA 144 and the VCP 160 are the bypassed masters that run in the
 * test; the others ChromeOS names (JPEG 164/165, encoder 176, GCE 183/199)
 * have no node or stay idle in this tree, so their streams go invalid too.
 * The decoder's 177 (core) and 179 (LAT) are attached in the test DTB, which
 * the probe skips anyway; they are listed so that a DTB without them shows up
 * in the trap rather than as a hung decode.
 */
static unsigned int mtk_mm_probe_keep[16] = { 144, 160, 177, 179 };
static unsigned int mtk_mm_probe_nkeep = 4;
module_param_array_named(mtk_mm_probe_keep, mtk_mm_probe_keep, uint,
			 &mtk_mm_probe_nkeep, 0644);
MODULE_PARM_DESC(mtk_mm_probe_keep,
		 "Unattached streams the stream probe leaves in bypass (default 144,160,177,179: display, VCP, decoder)");

static bool mtk_mm_probe_kept(u32 sid)
{
	int i;

	for (i = 0; i < mtk_mm_probe_nkeep && i < ARRAY_SIZE(mtk_mm_probe_keep); i++)
		if (mtk_mm_probe_keep[i] == sid)
			return true;
	return false;
}

static void mtk_mm_wp_set(struct arm_smmu_mtk_mm *mm, u32 reg, u32 mask, u32 val)
{
	u32 v = readl_relaxed(mm->wp + reg);

	writel_relaxed((v & ~mask) | val, mm->wp + reg);
}

static void arm_smmu_mtk_mm_setup_wrapper(struct arm_smmu_device *smmu)
{
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;
	u32 dcm = CTL0_DCM_EN | CTL0_CFG_TAB_DCM_EN | CTL0_TCU2SLC_DCM_EN |
		  CTL0_APB_DCM_EN | CTL0_DVM_DCM_EN;

	if (mtk_mm_wrapper >= 1)
		mtk_mm_wp_set(mm, MTK_MM_WP_GLB_CTL0, CTL0_STD_AXI_MODE_DIS,
			      CTL0_STD_AXI_MODE_DIS);
	if (mtk_mm_wrapper >= 2) {
		mtk_mm_wp_set(mm, MTK_MM_WP_GLB_CTL0, dcm, dcm);
		mtk_mm_wp_set(mm, MTK_MM_WP_TCU_CTL1_AXSLC, AXSLC_FIELD, AXSLC_SET);
		mtk_mm_wp_set(mm, MTK_MM_WP_TCU_CTL1_AXSLC, AXSLC_SLC_SB_ONLY_EN,
			      AXSLC_SLC_SB_ONLY_EN);
	}
	dev_info(smmu->dev, "wrapper mode %d: GLB_CTL0 0x%08x, AXSLC 0x%08x\n",
		 mtk_mm_wrapper, readl_relaxed(mm->wp + MTK_MM_WP_GLB_CTL0),
		 readl_relaxed(mm->wp + MTK_MM_WP_TCU_CTL1_AXSLC));
}

/*
 * Early in system resume, before arm-smmu-v3.c programs the SMMU again when
 * @lost (CR0.SMMUEN read clear). The wrapper is set again either way.
 */
void arm_smmu_mtk_mm_resume(struct arm_smmu_device *smmu, bool lost)
{
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;

	if (!mm)
		return;
	mm->resumes++;
	if (lost)
		mm->reprogrammed++;
	dev_info(smmu->dev, "resume %u: registers %s\n", mm->resumes,
		 lost ? "lost, programming the SMMU again" : "kept");
	arm_smmu_mtk_mm_setup_wrapper(smmu);
}

static u64 arm_smmu_mtk_mm_trap_scan(struct arm_smmu_mtk_mm *mm,
				     phys_addr_t *first, phys_addr_t *last)
{
	size_t i, n = mm->trap_size / sizeof(u64);
	u64 changed = 0;

	for (i = 0; i < n; i++) {
		phys_addr_t pa = mm->trap_base + i * sizeof(u64);

		if (READ_ONCE(mm->trap[i]) != MTK_MM_TRAP_WORD(pa)) {
			if (!changed)
				*first = pa;
			*last = pa;
			changed++;
		}
		if (!(i & (SZ_1M / sizeof(u64) - 1)))
			cond_resched();
	}
	return changed;
}

static void arm_smmu_mtk_mm_trap_fill(struct arm_smmu_mtk_mm *mm)
{
	size_t i, n = mm->trap_size / sizeof(u64);

	for (i = 0; i < n; i++) {
		mm->trap[i] = MTK_MM_TRAP_WORD(mm->trap_base + i * sizeof(u64));
		if (!(i & (SZ_1M / sizeof(u64) - 1)))
			cond_resched();
	}
	/* The pattern is in DRAM before any master can be attached to read it */
	wmb();
}

static int arm_smmu_mtk_mm_arm_trap(struct arm_smmu_device *smmu)
{
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;
	struct device *dev = smmu->dev;
	struct reserved_mem *rmem;
	struct device_node *np;

	np = of_parse_phandle(dev->of_node, "mediatek,bypass-trap", 0);
	if (!np)
		return 0;
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);

	/* Only a region the kernel reserved, and never one it maps as RAM */
	if (!rmem || !rmem->size || !PAGE_ALIGNED(rmem->base) ||
	    !PAGE_ALIGNED(rmem->size)) {
		dev_err(dev, "bypass trap: region not reserved\n");
		return -EINVAL;
	}
	if (region_intersects(rmem->base, rmem->size, IORESOURCE_SYSTEM_RAM,
			      IORES_DESC_NONE) != REGION_DISJOINT) {
		dev_err(dev, "bypass trap: %pa is System RAM\n", &rmem->base);
		return -EBUSY;
	}
	mm->trap = devm_memremap(dev, rmem->base, rmem->size, MEMREMAP_WC);
	if (IS_ERR(mm->trap))
		return PTR_ERR(mm->trap);
	mm->trap_base = rmem->base;
	mm->trap_size = rmem->size;

	arm_smmu_mtk_mm_trap_fill(mm);
	dev_info(dev, "bypass trap armed at %pa, %zu MiB\n", &mm->trap_base,
		 mm->trap_size / SZ_1M);
	return 0;
}

/* From the combined interrupt's hard handler */
void arm_smmu_mtk_mm_ack_irq(struct arm_smmu_device *smmu)
{
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;
	unsigned long sta;
	unsigned int bit;
	u32 cnt;

	if (!mm)
		return;
	sta = readl_relaxed(mm->wp + MTK_MM_WP_IRQ_STA) & MTK_MM_WP_IRQ_TCU_MSK;
	for_each_set_bit(bit, &sta, 5) {
		cnt = readl_relaxed(mm->wp + MTK_MM_WP_IRQ_CNT(bit));
		mtk_mm_wp_set(mm, MTK_MM_WP_IRQ_ACK_CNT, IRQ_ACK_CNT_MSK,
			      FIELD_PREP(IRQ_ACK_CNT_MSK, cnt));
		writel_relaxed(BIT(bit), mm->wp + MTK_MM_WP_IRQ_ACK);
	}
}

/* From the combined interrupt's thread, after the event queue */
void arm_smmu_mtk_mm_report_faults(struct arm_smmu_device *smmu)
{
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;
	unsigned int tbu, wr;
	u32 m0, m1, m2;
	bool seen = false;

	if (!mm)
		return;
	for (tbu = 0; tbu < MTK_MM_TBU_CNT; tbu++) {
		for (wr = 0; wr < 2; wr++) {
			m0 = readl_relaxed(mm->wp + MTK_MM_WP_TFM0(tbu, wr));
			if (!(m0 & TFM0_FAULT_DET))
				continue;
			m1 = readl_relaxed(mm->wp + MTK_MM_WP_TFM1(tbu, wr));
			m2 = readl_relaxed(mm->wp + MTK_MM_WP_TFM2(tbu, wr));
			seen = true;
			atomic_inc(&mm->faults);
			dev_err_ratelimited(smmu->dev,
					    "TBU%u %s fault: stream %lu%s, iova 0x%llx, axi id 0x%lx\n",
					    tbu, wr ? "write" : "read",
					    FIELD_GET(TFM2_SID, m2),
					    (m2 & TFM2_SECSID) ? " (secure)" : "",
					    (u64)(m1 & TFM1_VA_31_12) |
					    ((u64)FIELD_GET(TFM1_VA_35_32, m1) << 32),
					    FIELD_GET(TFM0_AXI_ID, m0));
		}
	}
	if (seen) {
		mtk_mm_wp_set(mm, MTK_MM_WP_GLB_CTL0, CTL0_ABT_CNT_CLR,
			      CTL0_ABT_CNT_CLR);
		mtk_mm_wp_set(mm, MTK_MM_WP_GLB_CTL0, CTL0_ABT_CNT_CLR, 0);
	}
}

/* From the event queue thread, for every event, before it is handled */
void arm_smmu_mtk_mm_note_event(struct arm_smmu_device *smmu, u8 id, u32 sid)
{
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;

	if (!mm)
		return;
	atomic_inc(&mm->events);
	if (id == EVT_ID_BAD_STE_CONFIG)
		atomic_inc(&mm->events_bad_ste);
	if (sid < MTK_MM_PROBE_SIDS)
		set_bit(sid, mm->event_sids);
	else
		atomic_inc(&mm->events_high_sid);
}

static int mtk_mm_state_smi(struct arm_smmu_mtk_mm *mm, char *buf, int len)
{
	unsigned int i, r;

	for (i = 0; i < mm->nsmi; i++) {
		len += sysfs_emit_at(buf, len, "smi 0x%08x", mm->smi_pa[i]);
		for (r = 0; r < ARRAY_SIZE(mtk_mm_smi_regs); r++)
			len += sysfs_emit_at(buf, len, " %03x=%08x", mtk_mm_smi_regs[r],
					     readl_relaxed(mm->smi[i] + mtk_mm_smi_regs[r]));
		len += sysfs_emit_at(buf, len, "\n");
	}
	return len;
}

static ssize_t mtk_mm_state_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct arm_smmu_device *smmu = dev_get_drvdata(dev);
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;
	phys_addr_t first = 0, last = 0;
	unsigned int tbu, wr;
	u32 ctl0, cr0, m0, m2;
	int len = 0, i;
	u64 changed;

	ctl0 = readl_relaxed(mm->wp + MTK_MM_WP_GLB_CTL0);
	len += sysfs_emit_at(buf, len, "wrapper_mode %d ctl0 0x%08x std_axi_mode_dis %u irq_sta 0x%08x\n",
			     mtk_mm_wrapper, ctl0,
			     !!(ctl0 & CTL0_STD_AXI_MODE_DIS),
			     readl_relaxed(mm->wp + MTK_MM_WP_IRQ_STA));
	len += sysfs_emit_at(buf, len, "evtq_prod 0x%08x evtq_cons 0x%08x gerror 0x%08x gerrorn 0x%08x\n",
			     readl_relaxed(smmu->page1 + ARM_SMMU_EVTQ_PROD),
			     readl_relaxed(smmu->page1 + ARM_SMMU_EVTQ_CONS),
			     readl_relaxed(smmu->base + ARM_SMMU_GERROR),
			     readl_relaxed(smmu->base + ARM_SMMU_GERRORN));
	cr0 = readl_relaxed(smmu->base + ARM_SMMU_CR0);
	len += sysfs_emit_at(buf, len, "cr0 0x%08x smmuen %u cmdq_prod 0x%08x cmdq_cons 0x%08x resumes %u reprogrammed %u\n",
			     cr0, !!(cr0 & CR0_SMMUEN),
			     readl_relaxed(smmu->base + ARM_SMMU_CMDQ_PROD),
			     readl_relaxed(smmu->base + ARM_SMMU_CMDQ_CONS),
			     mm->resumes, mm->reprogrammed);
	len += sysfs_emit_at(buf, len, "faults_logged %d\n",
			     atomic_read(&mm->faults));
	for (tbu = 0; tbu < MTK_MM_TBU_CNT; tbu++) {
		for (wr = 0; wr < 2; wr++) {
			m0 = readl_relaxed(mm->wp + MTK_MM_WP_TFM0(tbu, wr));
			m2 = readl_relaxed(mm->wp + MTK_MM_WP_TFM2(tbu, wr));
			len += sysfs_emit_at(buf, len, "tbu%u_%s fault %u stream %lu\n",
					     tbu, wr ? "write" : "read",
					     !!(m0 & TFM0_FAULT_DET),
					     FIELD_GET(TFM2_SID, m2));
		}
	}
	len += sysfs_emit_at(buf, len, "stream_probe %s invalid %u keep",
			     mm->probing ? "on" : "off", mm->probe_invalid);
	for (i = 0; i < mtk_mm_probe_nkeep && i < ARRAY_SIZE(mtk_mm_probe_keep); i++)
		len += sysfs_emit_at(buf, len, " %u", mtk_mm_probe_keep[i]);
	len += sysfs_emit_at(buf, len, "\n");
	len += sysfs_emit_at(buf, len, "events %d c_bad_ste %d sid_ge_256 %d sids %*pbl\n",
			     atomic_read(&mm->events),
			     atomic_read(&mm->events_bad_ste),
			     atomic_read(&mm->events_high_sid),
			     MTK_MM_PROBE_SIDS, mm->event_sids);
	len = mtk_mm_state_smi(mm, buf, len);
	if (!mm->trap) {
		len += sysfs_emit_at(buf, len, "trap none\n");
		return len;
	}
	changed = arm_smmu_mtk_mm_trap_scan(mm, &first, &last);
	len += sysfs_emit_at(buf, len, "trap base %pa size 0x%zx changed_words %llu first %pa last %pa\n",
			     &mm->trap_base, mm->trap_size, changed, &first, &last);
	return len;
}
static DEVICE_ATTR_RO(mtk_mm_state);

static ssize_t mtk_mm_stream_probe_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct arm_smmu_device *smmu = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", smmu->mtk_mm->probing);
}

/* 1: unattached, unkept streams below 256 invalid; 0: back to bypass */
static ssize_t mtk_mm_stream_probe_store(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct arm_smmu_device *smmu = dev_get_drvdata(dev);
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;
	unsigned int set = 0, busy = 0;
	bool on;
	u32 sid;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	mutex_lock(&mm->probe_lock);
	/* With the queue stopped, every stream below would wait out a timeout */
	ret = arm_smmu_mtk_mm_check_cmdq(smmu);
	if (ret) {
		mutex_unlock(&mm->probe_lock);
		dev_err(dev, "stream probe refused: command queue stopped: %d\n", ret);
		return ret;
	}
	for (sid = 0; sid < MTK_MM_PROBE_SIDS; sid++) {
		if (mtk_mm_probe_kept(sid))
			continue;
		ret = arm_smmu_mtk_mm_set_unattached_ste(smmu, sid, on);
		if (ret == -EBUSY)
			busy++;
		else if (ret == -ERANGE)
			break;
		else if (!ret)
			set++;
	}
	mm->probing = on;
	mm->probe_invalid = on ? set : 0;
	mutex_unlock(&mm->probe_lock);

	dev_info(dev, "stream probe %s: %u streams %s, %u attached left alone, %d kept\n",
		 on ? "on" : "off", set, on ? "invalid" : "in bypass", busy,
		 mtk_mm_probe_nkeep);
	return count;
}
static DEVICE_ATTR_RW(mtk_mm_stream_probe);

/* Refill the trap and clear the event record, before the next clip */
static ssize_t mtk_mm_rearm_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct arm_smmu_device *smmu = dev_get_drvdata(dev);
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;

	mutex_lock(&mm->probe_lock);
	if (mm->trap)
		arm_smmu_mtk_mm_trap_fill(mm);
	bitmap_zero(mm->event_sids, MTK_MM_PROBE_SIDS);
	atomic_set(&mm->events, 0);
	atomic_set(&mm->events_bad_ste, 0);
	atomic_set(&mm->events_high_sid, 0);
	atomic_set(&mm->faults, 0);
	mutex_unlock(&mm->probe_lock);
	return count;
}
static DEVICE_ATTR_WO(mtk_mm_rearm);

static struct attribute *arm_smmu_mtk_mm_attrs[] = {
	&dev_attr_mtk_mm_state.attr,
	&dev_attr_mtk_mm_stream_probe.attr,
	&dev_attr_mtk_mm_rearm.attr,
	NULL,
};

/*
 * Optional, test overlays only: SMI common blocks in MMinfra, powered with the
 * SMMU, whose registers mtk_mm_state prints. Nothing writes them.
 */
static int arm_smmu_mtk_mm_map_smi(struct arm_smmu_device *smmu)
{
	struct arm_smmu_mtk_mm *mm = smmu->mtk_mm;
	struct device *dev = smmu->dev;
	int n, i, ret;

	n = of_property_count_u32_elems(dev->of_node, "mediatek,probe-smi-commons");
	if (n <= 0)
		return 0;
	if (n > MTK_MM_SMI_MAX)
		return -EINVAL;
	ret = of_property_read_u32_array(dev->of_node, "mediatek,probe-smi-commons",
					 mm->smi_pa, n);
	if (ret)
		return ret;
	for (i = 0; i < n; i++) {
		mm->smi[i] = devm_ioremap(dev, mm->smi_pa[i], SZ_4K);
		if (!mm->smi[i])
			return -ENOMEM;
	}
	mm->nsmi = n;
	return 0;
}

static const struct attribute_group arm_smmu_mtk_mm_group = {
	.attrs = arm_smmu_mtk_mm_attrs,
};

/*
 * Before the SMMU is reset and enabled. A trap that is named but cannot be
 * armed fails the probe: the masters that point at this SMMU then never probe,
 * rather than run without the trap.
 */
int arm_smmu_mtk_mm_init(struct arm_smmu_device *smmu, resource_size_t ioaddr)
{
	struct device *dev = smmu->dev;
	struct arm_smmu_mtk_mm *mm;
	int ret;

	if (!(smmu->options & ARM_SMMU_OPT_MTK_MM_STAGED))
		return 0;

	mm = devm_kzalloc(dev, sizeof(*mm), GFP_KERNEL);
	if (!mm)
		return -ENOMEM;
	mm->wp = devm_ioremap(dev, ioaddr + MTK_MM_WP_OFFSET, SZ_4K);
	if (!mm->wp)
		return -ENOMEM;
	mutex_init(&mm->probe_lock);
	smmu->mtk_mm = mm;

	arm_smmu_mtk_mm_setup_wrapper(smmu);

	ret = arm_smmu_mtk_mm_arm_trap(smmu);
	if (ret)
		return ret;

	ret = arm_smmu_mtk_mm_map_smi(smmu);
	if (ret)
		return ret;

	return devm_device_add_group(dev, &arm_smmu_mtk_mm_group);
}
