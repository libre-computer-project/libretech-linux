// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8188 APU top power domain.
 *
 * On MT8188 the APU bucks and clocks are under hardware control (the APU
 * PCU); what software does is wake the RCX RPC, clear its clock gates and
 * open the infra bus slaves towards it, and the reverse on the way down.
 * The RPC wake, CG clear and forced power-off are BL31 SiP calls; the
 * PWR_RDY polls, the bus-slave enables and the RV power-flow handshake are
 * direct MMIO.  This provider runs that sequence so the devices inside the
 * domain, the APU IOMMUs first, are only touched while it is on.
 *
 * Sequence from the MediaTek APUSYS power v3.0 driver (mt8188_aputop.c,
 * GPL-2.0), which ran it out of tree after the IOMMUs had already probed.
 *
 * Two BL31 ABIs share the APUSYS SiP call and number its ops differently.
 * The MediaTek BSP BL31 has op 26 (PWR_RCX) with the sub-steps above, and
 * its ops 0 and 1 are reviser and debug-select calls.  Upstream TF-A has
 * no op 26; its ops 0 and 1 (PWR_TOP_ON/OFF) run the whole sequence in
 * BL31, bus slaves and power-flow word included.  Probe tells them apart
 * with op 26 and a sub-op neither defines: the BSP BL31 logs it and
 * returns 0 without touching a register, upstream returns -1 for the op.
 */

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#define MTK_SIP_APUSYS_CONTROL		MTK_SIP_SMC_CMD(0x51e)
/* upstream TF-A ABI */
#define APUSYS_OP_PWR_TOP_ON		0
#define APUSYS_OP_PWR_TOP_OFF		1
/* MediaTek BSP BL31 ABI */
#define APUSYS_OP_PWR_RCX		26
#define RCX_PWR_AFC_EN			0
#define RCX_PWR_WAKEUP_RPC		1
#define RCX_PWR_CG_EN			2
#define RCX_PWR_OFF			3
#define RCX_PWR_ABI_PROBE		0xff	/* a sub-op neither ABI defines */

/* APU RPC (this node's "rpc" reg) */
#define RPC_INTF_PWR_RDY		0x44
#define RPC_PWR_RDY_TOP			BIT(0)
#define RPC_STATUS			0x14
#define RPC_STATUS_FSM_ON_OFF		BIT(29)

/* infra FMEM bus: the xpu-to-APUSYS D4 slaves ("fmem" reg) */
static const struct {
	u16 off;
	u8 bit;
} apu_d4_slv[] = {
	{ 0x02c, 12 },	/* SI21 */
	{ 0x044, 13 },	/* SI22 */
	{ 0x048, 11 },	/* SI11 */
	{ 0x1d0, 15 },	/* M6M7 SI24 */
};

#define APU_VSRAM_SAFE_UV		750000
#define APU_VSRAM_SAFE_HIGH_UV		800000

#define APU_WAKE_TIMEOUT_US		10000
#define APU_SLEEP_TIMEOUT_US		500000

struct mt8188_apu_pm {
	struct device *dev;
	struct generic_pm_domain genpd;
	void __iomem *rpc;
	void __iomem *mbox;
	void __iomem *fmem;
	struct regulator *vapu;
	struct regulator *vsram;
	int vapu_uv;
	bool upstream_abi;
};

static long apu_rcx_smc(struct mt8188_apu_pm *apu, u32 op)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_APUSYS_CONTROL, APUSYS_OP_PWR_RCX, op,
		      0, 0, 0, 0, 0, &res);
	if ((long)res.a0 < 0)
		dev_err(apu->dev, "APUSYS RCX SiP op %u: %ld\n", op, (long)res.a0);
	return res.a0;
}

/* Upstream TF-A: BL31 runs the whole power-on or power-off sequence. */
static int apu_top_smc(struct mt8188_apu_pm *apu, u32 op)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_APUSYS_CONTROL, op, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(apu->dev, "APUSYS PWR_TOP_%s: %ld\n",
			op == APUSYS_OP_PWR_TOP_ON ? "ON" : "OFF", (long)res.a0);
		return -EIO;
	}
	return 0;
}

static bool apu_upstream_abi(void)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_APUSYS_CONTROL, APUSYS_OP_PWR_RCX,
		      RCX_PWR_ABI_PROBE, 0, 0, 0, 0, 0, &res);
	return res.a0 != 0;
}

/*
 * The xpu-to-APUSYS D4 slave bits: set while the domain is on, cleared
 * before it goes off (the vendor's __apu_xpu2apusys_d4_slv_en(0) at power
 * on and (1) at power off).
 */
static void apu_d4_slv_set(struct mt8188_apu_pm *apu, bool set)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(apu_d4_slv); i++) {
		void __iomem *addr = apu->fmem + apu_d4_slv[i].off;
		u32 val = readl(addr);

		if (set)
			val |= BIT(apu_d4_slv[i].bit);
		else
			val &= ~BIT(apu_d4_slv[i].bit);
		writel(val, addr);
	}
}

static int apu_rails_on(struct mt8188_apu_pm *apu)
{
	int ret;

	ret = regulator_enable(apu->vsram);
	if (ret)
		return ret;
	udelay(300);
	ret = regulator_enable(apu->vapu);
	if (ret) {
		regulator_disable(apu->vsram);
		return ret;
	}
	udelay(300);
	return 0;
}

static void apu_rails_off(struct mt8188_apu_pm *apu)
{
	regulator_disable(apu->vapu);
	udelay(10);
	regulator_disable(apu->vsram);
	udelay(10);
}

static int apu_wake(struct mt8188_apu_pm *apu)
{
	u32 val;
	int ret;

	if (apu->upstream_abi)
		return apu_top_smc(apu, APUSYS_OP_PWR_TOP_ON);

	/* Tell the RV the AP is powering the domain (it clears this once up). */
	writel(1, apu->mbox);

	apu_rcx_smc(apu, RCX_PWR_AFC_EN);
	apu_rcx_smc(apu, RCX_PWR_WAKEUP_RPC);

	ret = readl_poll_timeout(apu->rpc + RPC_INTF_PWR_RDY, val,
				 val & RPC_PWR_RDY_TOP, 50, APU_WAKE_TIMEOUT_US);
	if (ret) {
		dev_err(apu->dev, "RPC power-ready timeout (0x%08x)\n", val);
		return ret;
	}

	ret = readl_poll_timeout(apu->rpc + RPC_STATUS, val,
				 val & RPC_STATUS_FSM_ON_OFF, 50,
				 APU_WAKE_TIMEOUT_US);
	if (ret) {
		dev_err(apu->dev, "RPC FSM timeout (0x%08x)\n", val);
		return ret;
	}

	apu_rcx_smc(apu, RCX_PWR_CG_EN);
	apu_d4_slv_set(apu, true);

	return 0;
}

static int apu_sleep(struct mt8188_apu_pm *apu)
{
	u32 val;
	int ret;

	if (apu->upstream_abi)
		return apu_top_smc(apu, APUSYS_OP_PWR_TOP_OFF);

	apu_d4_slv_set(apu, false);

	if (readl(apu->mbox) == 0)
		/* The RV came up: ask it to take the RPC to sleep itself. */
		writel(1, apu->mbox);
	else
		/* No RV running: BL31 powers the RCX off. */
		apu_rcx_smc(apu, RCX_PWR_OFF);

	ret = readl_poll_timeout(apu->rpc + RPC_INTF_PWR_RDY, val,
				 !(val & RPC_PWR_RDY_TOP), 50,
				 APU_SLEEP_TIMEOUT_US);
	if (ret) {
		apu_d4_slv_set(apu, true);
		dev_err(apu->dev, "RPC sleep timeout (0x%08x)\n", val);
		return ret;
	}

	return 0;
}

/*
 * The PCU switches the bucks, but the kernel must hold them too while the
 * domain is on: regulator_late_cleanup() turns off every enabled rail that
 * has no user, 30 s after boot, under a running APU.
 */
static int mt8188_apu_power_on(struct generic_pm_domain *genpd)
{
	struct mt8188_apu_pm *apu = container_of(genpd, struct mt8188_apu_pm, genpd);
	int ret;

	ret = apu_rails_on(apu);
	if (ret) {
		dev_err(apu->dev, "APU rails: %d\n", ret);
		return ret;
	}

	ret = apu_wake(apu);
	if (ret)
		apu_rails_off(apu);
	return ret;
}

static int mt8188_apu_power_off(struct generic_pm_domain *genpd)
{
	struct mt8188_apu_pm *apu = container_of(genpd, struct mt8188_apu_pm, genpd);
	int ret;

	ret = apu_sleep(apu);
	if (!ret)
		apu_rails_off(apu);
	return ret;
}

/* vapu default: the highest first-row voltage of the APU OPP tables. */
static int mt8188_apu_read_opp(struct mt8188_apu_pm *apu)
{
	struct of_phandle_iterator it;
	int ret;

	of_for_each_phandle(&it, ret, apu->dev->of_node, "operating-points-v2",
			    NULL, 0) {
		struct device_node *row;
		u32 uv = 0;

		row = of_get_next_available_child(it.node, NULL);
		if (!row)
			continue;
		of_property_read_u32(row, "opp-microvolt", &uv);
		of_node_put(row);
		apu->vapu_uv = max_t(int, apu->vapu_uv, uv);
	}

	if (!apu->vapu_uv)
		return dev_err_probe(apu->dev, -EINVAL, "no OPP voltage\n");
	return 0;
}

/* Set the target voltages with the rails enabled, as the BSP does at probe. */
static int mt8188_apu_set_rails(struct mt8188_apu_pm *apu)
{
	int vsram_uv = apu->vapu_uv > APU_VSRAM_SAFE_UV ?
		       APU_VSRAM_SAFE_HIGH_UV : APU_VSRAM_SAFE_UV;
	int ret;

	ret = apu_rails_on(apu);
	if (ret)
		return ret;

	ret = regulator_set_voltage(apu->vsram, vsram_uv, vsram_uv);
	if (!ret)
		ret = regulator_set_voltage(apu->vapu, apu->vapu_uv, apu->vapu_uv);

	apu_rails_off(apu);
	return ret;
}

static void __iomem *apu_map_word(struct platform_device *pdev, const char *name)
{
	struct resource *res;

	/* These pages belong to other blocks; map our words, unrequested. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static int mt8188_apu_pm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8188_apu_pm *apu;
	int ret;

	apu = devm_kzalloc(dev, sizeof(*apu), GFP_KERNEL);
	if (!apu)
		return -ENOMEM;
	apu->dev = dev;

	apu->rpc = devm_platform_ioremap_resource_byname(pdev, "rpc");
	if (IS_ERR(apu->rpc))
		return PTR_ERR(apu->rpc);
	apu->mbox = apu_map_word(pdev, "mbox");
	if (IS_ERR(apu->mbox))
		return dev_err_probe(dev, PTR_ERR(apu->mbox), "mbox reg\n");
	apu->fmem = apu_map_word(pdev, "fmem");
	if (IS_ERR(apu->fmem))
		return dev_err_probe(dev, PTR_ERR(apu->fmem), "fmem reg\n");

	apu->vapu = devm_regulator_get(dev, "vapu");
	if (IS_ERR(apu->vapu))
		return PTR_ERR(apu->vapu);
	apu->vsram = devm_regulator_get(dev, "vsram");
	if (IS_ERR(apu->vsram))
		return PTR_ERR(apu->vsram);

	ret = mt8188_apu_read_opp(apu);
	if (ret)
		return ret;
	ret = mt8188_apu_set_rails(apu);
	if (ret)
		return dev_err_probe(dev, ret, "set APU rail voltage\n");

	apu->upstream_abi = apu_upstream_abi();

	apu->genpd.name = "apu-top";
	apu->genpd.power_on = mt8188_apu_power_on;
	apu->genpd.power_off = mt8188_apu_power_off;
	ret = pm_genpd_init(&apu->genpd, NULL, true);
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(dev->of_node, &apu->genpd);
	if (ret) {
		pm_genpd_remove(&apu->genpd);
		return dev_err_probe(dev, ret, "add genpd provider\n");
	}

	dev_info(dev, "APU top domain: vapu %d uV, %s BL31 power ABI\n",
		 apu->vapu_uv, apu->upstream_abi ? "upstream" : "BSP");
	return 0;
}

static const struct of_device_id mt8188_apu_pm_of_match[] = {
	{ .compatible = "mediatek,mt8188-apu-pm" },
	{ }
};

static struct platform_driver mt8188_apu_pm_driver = {
	.probe = mt8188_apu_pm_probe,
	.driver = {
		.name = "mt8188-apu-pm",
		.of_match_table = mt8188_apu_pm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt8188_apu_pm_driver);
