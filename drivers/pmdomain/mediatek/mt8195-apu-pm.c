// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8195 APU top power domain.
 *
 * The APU (APUSYS: RV33 uP, MDLA, VPU, APU IOMMUs) sits behind one top power
 * domain that the SPM cross-wakes and the APU RPC (remote power controller)
 * sequences.  Its rails (vapu, vmdla, vsram) and APU PLLs are switched by
 * software around that wake.  This provider runs that sequence so the devices
 * inside the domain, the APU IOMMUs first, are only touched while it is on.
 *
 * Sequence from the MediaTek APUSYS power v3.0 driver (mt8195_aputop.c,
 * GPL-2.0), which ran it out of tree after the IOMMUs had already probed.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

/* SPM (scpsys syscon) */
#define SPM_OTHER_PWR_STATUS		0x198
#define SPM_OTHER_PWR_APU_ACK		BIT(4)
#define SPM_BUCK_ISOLATION		0x3ec
#define SPM_BUCK_ISO_APU		(BIT(5) | BIT(0))
#define SPM_CROSS_WAKE_M01_REQ		0x670
#define SPM_CROSS_WAKE_APU		BIT(0)

/* APU RPC (this node's reg) */
#define RPC_TOP_CON			0x00
#define RPC_TOP_CON_SLEEP_REQ		BIT(0)
#define RPC_TOP_CON_BUCK_ELS_EN		BIT(3)
#define RPC_TOP_SEL			0x04
#define RPC_TOP_SEL_SW_BUCK		0x9e
#define RPC_INTF_PWR_RDY		0x44
#define RPC_PWR_RDY_TOP			BIT(0)

/* APU AO control */
#define AO_CSR_DUMMY_0			0x24
#define AO_BUS_SLEEP_PROT		GENMASK(1, 0)

/* vcore / conn / conn1 clock gates */
#define CG_CLR				0x08

/* APU ACC: clock source select per sub-block */
#define ACC_SET(n)			(0x00 + 4 * (n))
#define ACC_CLR(n)			(0x40 + 4 * (n))
#define ACC_CGEN_SOC			BIT(2)
#define ACC_CGEN_APU			BIT(3)
#define ACC_SEL_APU			BIT(11)
#define ACC_INVEN_OUT			BIT(15)


#define APU_VSRAM_SAFE_UV		750000
#define APU_VSRAM_SAFE_HIGH_UV		850000

#define APU_WAKE_TIMEOUT_US		10000
#define APU_SLEEP_TIMEOUT_US		500000

/* ACC sub-blocks: mnoc/uP, vpu0, vpu1, mdla0, mdla1, iommu */
static const u8 apu_acc_blocks[] = { 0, 1, 2, 4, 5, 7 };

enum apu_opp_table { APU_OPP_CONN, APU_OPP_RV, APU_OPP_VPU, APU_OPP_DLA, APU_OPP_NUM };

static const char * const apu_clk_names[] = {
	"top_dsp", "top_dsp1", "top_dsp2", "top_dsp4", "top_dsp5",
	"top_ipu_if", "apupll", "npupll", "apupll1", "apupll2",
	"infra_ao_debugsys",
};

struct mt8195_apu_pm {
	struct device *dev;
	struct generic_pm_domain genpd;
	void __iomem *rpc;
	void __iomem *mbox;
	struct regmap *spm;
	struct regmap *ao;
	struct regmap *acc;
	struct regmap *cg[3];		/* vcore, conn, conn1 */
	struct clk_bulk_data clks[ARRAY_SIZE(apu_clk_names)];
	struct regulator *vsram;
	struct regulator *vapu;
	struct regulator *vmdla;
	int vapu_uv;
	int vmdla_uv;
	unsigned long rate[APU_OPP_NUM];
};

static int apu_rails_on(struct mt8195_apu_pm *apu)
{
	struct regulator *rails[] = { apu->vsram, apu->vapu, apu->vmdla };
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		ret = regulator_enable(rails[i]);
		if (ret) {
			while (--i >= 0)
				regulator_disable(rails[i]);
			return ret;
		}
		udelay(300);
	}
	return 0;
}

static void apu_rails_off(struct mt8195_apu_pm *apu)
{
	regulator_disable(apu->vmdla);
	udelay(10);
	regulator_disable(apu->vapu);
	udelay(10);
	regulator_disable(apu->vsram);
	udelay(10);
}

static void apu_clear_cgs(struct mt8195_apu_pm *apu)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(apu->cg); i++)
		regmap_write(apu->cg[i], CG_CLR, 0xffffffff);
}

static int mt8195_apu_power_on(struct generic_pm_domain *genpd)
{
	struct mt8195_apu_pm *apu = container_of(genpd, struct mt8195_apu_pm, genpd);
	u32 val;
	int i, ret;

	/* Tell the RV the AP is powering the domain (it clears this once up). */
	writel(1, apu->mbox);

	ret = apu_rails_on(apu);
	if (ret)
		return ret;

	regmap_clear_bits(apu->spm, SPM_BUCK_ISOLATION, SPM_BUCK_ISO_APU);

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(apu->clks), apu->clks);
	if (ret)
		goto err_rails;

	for (i = 0; i < ARRAY_SIZE(apu_acc_blocks); i++)
		regmap_write(apu->acc, ACC_SET(apu_acc_blocks[i]), ACC_CGEN_APU);

	regmap_write(apu->spm, SPM_CROSS_WAKE_M01_REQ, SPM_CROSS_WAKE_APU);
	ret = regmap_read_poll_timeout(apu->spm, SPM_OTHER_PWR_STATUS, val,
				       val & SPM_OTHER_PWR_APU_ACK, 50,
				       APU_WAKE_TIMEOUT_US);
	if (ret) {
		dev_err(apu->dev, "SPM power ack timeout\n");
		goto err_clks;
	}

	ret = readl_poll_timeout(apu->rpc + RPC_INTF_PWR_RDY, val,
				 val & RPC_PWR_RDY_TOP, 50, APU_WAKE_TIMEOUT_US);
	if (ret) {
		dev_err(apu->dev, "RPC power-ready timeout (0x%08x)\n", val);
		goto err_clks;
	}

	regmap_clear_bits(apu->ao, AO_CSR_DUMMY_0, AO_BUS_SLEEP_PROT);
	apu_clear_cgs(apu);

	return 0;

err_clks:
	regmap_clear_bits(apu->spm, SPM_CROSS_WAKE_M01_REQ, SPM_CROSS_WAKE_APU);
	for (i = ARRAY_SIZE(apu_acc_blocks) - 1; i >= 0; i--)
		regmap_write(apu->acc, ACC_CLR(apu_acc_blocks[i]), ACC_CGEN_APU);
	clk_bulk_disable_unprepare(ARRAY_SIZE(apu->clks), apu->clks);
err_rails:
	regmap_set_bits(apu->spm, SPM_BUCK_ISOLATION, SPM_BUCK_ISO_APU);
	apu_rails_off(apu);
	return ret;
}

static int mt8195_apu_power_off(struct generic_pm_domain *genpd)
{
	struct mt8195_apu_pm *apu = container_of(genpd, struct mt8195_apu_pm, genpd);
	u32 val;
	int i, ret;

	if (readl(apu->mbox) == 0) {
		/* The RV came up: ask it to take the RPC to sleep itself. */
		writel(1, apu->mbox);
	} else {
		/* No RV running: the AP requests the RPC sleep. */
		apu_clear_cgs(apu);
		regmap_clear_bits(apu->spm, SPM_CROSS_WAKE_M01_REQ,
				  SPM_CROSS_WAKE_APU);
		writel(RPC_TOP_CON_SLEEP_REQ, apu->rpc + RPC_TOP_CON);
	}

	ret = readl_poll_timeout(apu->rpc + RPC_INTF_PWR_RDY, val,
				 !(val & RPC_PWR_RDY_TOP), 50,
				 APU_SLEEP_TIMEOUT_US);
	if (ret) {
		dev_err(apu->dev, "RPC sleep timeout (0x%08x)\n", val);
		return ret;
	}

	for (i = ARRAY_SIZE(apu_acc_blocks) - 1; i >= 0; i--)
		regmap_write(apu->acc, ACC_CLR(apu_acc_blocks[i]), ACC_CGEN_APU);
	clk_bulk_disable_unprepare(ARRAY_SIZE(apu->clks), apu->clks);
	regmap_set_bits(apu->spm, SPM_BUCK_ISOLATION, SPM_BUCK_ISO_APU);
	apu_rails_off(apu);

	return 0;
}

/*
 * The default operating point is the first row of each of the four APU OPP
 * tables (conn, rv, vpu, dla); the tables are listed fastest first.
 */
static int mt8195_apu_read_opp(struct mt8195_apu_pm *apu)
{
	struct device_node *np = apu->dev->of_node;
	int i;

	for (i = 0; i < APU_OPP_NUM; i++) {
		struct device_node *tbl, *row;
		u64 hz = 0;
		u32 uv = 0;

		tbl = of_parse_phandle(np, "operating-points-v2", i);
		if (!tbl)
			return dev_err_probe(apu->dev, -EINVAL,
					     "operating-points-v2[%d] missing\n", i);
		row = of_get_next_available_child(tbl, NULL);
		of_node_put(tbl);
		if (!row)
			return dev_err_probe(apu->dev, -EINVAL,
					     "operating-points-v2[%d] empty\n", i);
		of_property_read_u64(row, "opp-hz", &hz);
		of_property_read_u32(row, "opp-microvolt", &uv);
		of_node_put(row);

		/* The PLLs run at a whole number of MHz. */
		apu->rate[i] = (unsigned long)div_u64(hz, 1000000) * 1000000;
		if (i == APU_OPP_DLA)
			apu->vmdla_uv = uv;
		else
			apu->vapu_uv = max_t(int, apu->vapu_uv, uv);
	}

	if (!apu->vapu_uv || !apu->vmdla_uv)
		return dev_err_probe(apu->dev, -EINVAL, "no OPP voltage\n");
	return 0;
}

/* One-time APU hardware init, with the rails and clocks up. */
static int mt8195_apu_hw_init(struct mt8195_apu_pm *apu)
{
	int vsram_uv = apu->vapu_uv > APU_VSRAM_SAFE_UV ?
		       APU_VSRAM_SAFE_HIGH_UV : APU_VSRAM_SAFE_UV;
	struct clk *apupll, *npupll, *apupll1, *apupll2;
	int i, ret;

	ret = regulator_set_voltage(apu->vsram, vsram_uv, vsram_uv);
	if (!ret)
		ret = regulator_set_voltage(apu->vapu, apu->vapu_uv, apu->vapu_uv);
	if (!ret)
		ret = regulator_set_voltage(apu->vmdla, apu->vmdla_uv, apu->vmdla_uv);
	if (ret)
		return dev_err_probe(apu->dev, ret, "set APU rail voltage\n");

	ret = apu_rails_on(apu);
	if (ret)
		return dev_err_probe(apu->dev, ret, "enable APU rails\n");

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(apu->clks), apu->clks);
	if (ret) {
		apu_rails_off(apu);
		return dev_err_probe(apu->dev, ret, "enable APU clocks\n");
	}

	/* AOC: release the buck isolation the SoC holds at reset. */
	regmap_clear_bits(apu->spm, SPM_BUCK_ISOLATION, SPM_BUCK_ISO_APU);

	/* PLL rates: mnoc on apupll1/2, VPU on npupll, MDLA on apupll. */
	apupll = apu->clks[6].clk;
	npupll = apu->clks[7].clk;
	apupll1 = apu->clks[8].clk;
	apupll2 = apu->clks[9].clk;
	clk_set_rate(apupll1, apu->rate[APU_OPP_CONN]);
	clk_set_rate(apupll2, apu->rate[APU_OPP_CONN]);
	clk_set_rate(npupll, apu->rate[APU_OPP_VPU]);
	clk_set_rate(apupll, apu->rate[APU_OPP_DLA]);

	/* ACC: every sub-block on its APU clock source. */
	for (i = 0; i < ARRAY_SIZE(apu_acc_blocks); i++) {
		u8 b = apu_acc_blocks[i];

		regmap_write(apu->acc, ACC_SET(b), ACC_SEL_APU);
		regmap_write(apu->acc, ACC_CLR(b), ACC_CGEN_SOC);
		if (b == 2 || b == 5)
			regmap_write(apu->acc, ACC_SET(b), ACC_INVEN_OUT);
	}

	/* RPC: the kernel switches the bucks; enable buck ELS. */
	writel(readl(apu->rpc + RPC_TOP_SEL) | RPC_TOP_SEL_SW_BUCK,
	       apu->rpc + RPC_TOP_SEL);
	writel(readl(apu->rpc + RPC_TOP_CON) | RPC_TOP_CON_BUCK_ELS_EN,
	       apu->rpc + RPC_TOP_CON);

	clk_bulk_disable_unprepare(ARRAY_SIZE(apu->clks), apu->clks);

	/* The BSP leaves vmdla at the vapu default once init is done. */
	regulator_set_voltage(apu->vmdla, apu->vapu_uv, apu->vapu_uv);
	apu_rails_off(apu);

	return 0;
}

static struct regmap *apu_syscon(struct device *dev, const char *prop)
{
	struct regmap *map = syscon_regmap_lookup_by_phandle(dev->of_node, prop);

	if (IS_ERR(map))
		dev_err_probe(dev, PTR_ERR(map), "%s\n", prop);
	return map;
}

static int mt8195_apu_pm_probe(struct platform_device *pdev)
{
	static const char * const cg_props[] = {
		"mediatek,apu-vcore", "mediatek,apu-conn", "mediatek,apu-conn1",
	};
	struct device *dev = &pdev->dev;
	struct mt8195_apu_pm *apu;
	struct resource *res;
	int i, ret;

	apu = devm_kzalloc(dev, sizeof(*apu), GFP_KERNEL);
	if (!apu)
		return -ENOMEM;
	apu->dev = dev;

	apu->rpc = devm_platform_ioremap_resource_byname(pdev, "rpc");
	if (IS_ERR(apu->rpc))
		return PTR_ERR(apu->rpc);

	/* The mailbox page is the RV driver's; map our one word, unrequested. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mbox");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no mbox reg\n");
	apu->mbox = devm_ioremap(dev, res->start, resource_size(res));
	if (!apu->mbox)
		return -ENOMEM;

	apu->spm = apu_syscon(dev, "mediatek,scpsys");
	if (IS_ERR(apu->spm))
		return PTR_ERR(apu->spm);
	apu->ao = apu_syscon(dev, "mediatek,apu-ao-ctrl");
	if (IS_ERR(apu->ao))
		return PTR_ERR(apu->ao);
	apu->acc = apu_syscon(dev, "mediatek,apu-acc");
	if (IS_ERR(apu->acc))
		return PTR_ERR(apu->acc);
	for (i = 0; i < ARRAY_SIZE(cg_props); i++) {
		apu->cg[i] = apu_syscon(dev, cg_props[i]);
		if (IS_ERR(apu->cg[i]))
			return PTR_ERR(apu->cg[i]);
	}

	for (i = 0; i < ARRAY_SIZE(apu_clk_names); i++)
		apu->clks[i].id = apu_clk_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(apu->clks), apu->clks);
	if (ret)
		return dev_err_probe(dev, ret, "get APU clocks\n");

	apu->vsram = devm_regulator_get(dev, "vsram");
	if (IS_ERR(apu->vsram))
		return PTR_ERR(apu->vsram);
	apu->vapu = devm_regulator_get(dev, "vapu");
	if (IS_ERR(apu->vapu))
		return PTR_ERR(apu->vapu);
	apu->vmdla = devm_regulator_get(dev, "vmdla");
	if (IS_ERR(apu->vmdla))
		return PTR_ERR(apu->vmdla);

	ret = mt8195_apu_read_opp(apu);
	if (ret)
		return ret;

	ret = mt8195_apu_hw_init(apu);
	if (ret)
		return ret;

	apu->genpd.name = "apu-top";
	apu->genpd.power_on = mt8195_apu_power_on;
	apu->genpd.power_off = mt8195_apu_power_off;
	ret = pm_genpd_init(&apu->genpd, NULL, true);
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(dev->of_node, &apu->genpd);
	if (ret) {
		pm_genpd_remove(&apu->genpd);
		return dev_err_probe(dev, ret, "add genpd provider\n");
	}

	dev_info(dev, "APU top domain: vapu %d uV, vmdla %d uV\n",
		 apu->vapu_uv, apu->vmdla_uv);
	return 0;
}

static const struct of_device_id mt8195_apu_pm_of_match[] = {
	{ .compatible = "mediatek,mt8195-apu-pm" },
	{ }
};

static struct platform_driver mt8195_apu_pm_driver = {
	.probe = mt8195_apu_pm_probe,
	.driver = {
		.name = "mt8195-apu-pm",
		.of_match_table = mt8195_apu_pm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt8195_apu_pm_driver);
