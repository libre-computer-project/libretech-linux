// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2024 MediaTek Inc.
 */

#include <linux/arm-smccc.h>
#include <linux/kernel.h>
#include <linux/dev_printk.h>
#include <linux/err.h>
#include <linux/firmware/mediatek/mtk-apu.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mailbox/mtk-apu-mailbox.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#include <linux/remoteproc/mtk_apu.h>
#include <linux/remoteproc/mtk_apu_loadimage.h>
#include <linux/soc/mediatek/mtk_apu_pwr.h>
#include "../mtk_apu_top.h"

/* RPC offset define */
#define MTK_APU_RPC_STATUS_1		(0x0034)
#define MTK_APU_RPC_INTF_PWR_RDY	(0x0044)
#define MTK_APU_RPC_PWR_ACK		(0x0048)

/* vcore offset define */
#define MTK_APU_VCORE_CG_CLR		(0x0008)

/* rcx offset define */
#define MTK_APU_RCX_CG_CLR		(0x0008)

enum apupw_reg {
	RCX,
	VCORE,
	RPC,
	APUPW_MAX_REGS,
};

struct mtk_apu_power {
	void __iomem *regs[APUPW_MAX_REGS];
	struct regmap_field *apu_smmu_sema_regmap_field;
	struct device *dev;
	/*
	 * The APU top power domain. After probe its power_on/power_off are
	 * the only callers of the PWR_TOP_ON/OFF SMCs. The apu_top_3 device is
	 * a member, so a runtime-PM get/put on it (the remoteproc's power
	 * votes) is a vote on the domain.
	 */
	struct generic_pm_domain genpd;
	/* Attached devices other than apu_top_3 itself (the APU SMMU). */
	atomic_t consumers;
};

static const char *reg_name[APUPW_MAX_REGS] = {
	"RCX", "VCORE", "RPC"
};

static struct regmap *get_mbox_regmap(struct device *dev)
{
	struct device_node *mbox_node;
	struct platform_device *mbox_pdev;
	struct regmap *regmap = NULL;
	struct device_link *link;

	mbox_node = of_parse_phandle(dev->of_node, "mediatek,mbox-spare-reg", 0);
	if (!mbox_node)
		return ERR_PTR(-ENODEV);

	mbox_pdev = of_find_device_by_node(mbox_node);
	if (!mbox_pdev) {
		regmap = ERR_PTR(-EPROBE_DEFER);
		goto out_put_node;
	}

	regmap = dev_get_regmap(&mbox_pdev->dev, NULL);
	if (!regmap)
		regmap = ERR_PTR(-EINVAL);

	link = device_link_add(dev, &mbox_pdev->dev, DL_FLAG_PM_RUNTIME);
	if (!link)
		return dev_err_ptr_probe(dev, -EPROBE_DEFER,
					 "failed to add device link between power and mailbox\n");

	platform_device_put(mbox_pdev);

out_put_node:
	of_node_put(mbox_node);
	return regmap;
}

static int init_reg_base(struct platform_device *pdev, struct mtk_apu_power *apupw)
{
	for (unsigned int idx = 0; idx < ARRAY_SIZE(reg_name); idx++) {
		apupw->regs[idx] = devm_platform_ioremap_resource_byname(pdev, reg_name[idx]);
		if (IS_ERR(apupw->regs[idx]))
			return dev_err_probe(&pdev->dev, PTR_ERR(apupw->regs[idx]),
					     "%s remap base fail\n", reg_name[idx]);
	}

	return 0;
}

static uint32_t apusys_pwr_smc_call(struct device *dev, uint32_t smc_id, uint32_t a2)
{
	struct arm_smccc_res res;

	dev_dbg(dev, "%s: smc call %d\n", __func__, smc_id);

	arm_smccc_smc(MTK_SIP_APUSYS_CONTROL, smc_id, a2, 0, 0, 0, 0, 0, &res);
	if (((long) res.a0) < 0)
		dev_err(dev, "%s: smc call %d return error(%lu)\n", __func__, smc_id, res.a0);

	return res.a0;
}


static int get_reserved_mem(struct device *dev, void **resv_mem_va, size_t *resv_mem_size)
{
	struct device_node *data_np;
	struct resource r;
	int ret;

	/*
	 * To enable the MTK APU power feature, we need to load the binary of the
	 * Command Engine (CE) into the reserved memory, which is shared with the
	 * MTK APU remote processor (remoteproc) to store the APU image.
	 * Therefore, we need to parse the phandle and obtain the virtual address
	 * of that reserved memory.
	 */
	data_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!data_np) {
		dev_err(dev, "No reserved memory region found.\n");
		return -EINVAL;
	}

	ret = of_address_to_resource(data_np, 0, &r);
	if (ret) {
		dev_err(dev, "failed to parse reserved memory: %d\n", ret);
		of_node_put(data_np);
		return ret;
	}
	of_node_put(data_np);

	*resv_mem_va = devm_ioremap_wc(dev, r.start, resource_size(&r));
	if (!*resv_mem_va) {
		dev_err(dev, "failed to map reserved memory %pR\n", &r);
		return -ENOMEM;
	}
	*resv_mem_size = resource_size(&r);

	return 0;
}

/* sec_info sits 1 MiB into the reserved memory; the CE binary follows it */
#define MTK_APU_CE_SEC_INFO_OFS	(0x100000)

static int load_ce_bin(struct device *dev, const struct firmware *fw, void *resv_mem_va,
		       size_t resv_mem_size)
{
	struct apusys_secure_info_t *sec_info_ptr = NULL;
	const struct ptimg_hdr_t *hdr;
	size_t off, next, img_off, ce_ofs;
	u32 ce_sz;
	int ret;

	if (fw->size < MTK_APU_PTIMG_OFFSET) {
		dev_err(dev, "apusys image: size 0x%zx smaller than its header\n", fw->size);
		return -EINVAL;
	}

	ce_ofs = MTK_APU_CE_SEC_INFO_OFS + roundup(sizeof(*sec_info_ptr), 16);
	if (resv_mem_size < ce_ofs) {
		dev_err(dev, "reserved memory 0x%zx too small for the CE binary\n", resv_mem_size);
		return -EINVAL;
	}

	/* offsets below are from the start of the file */
	off = MTK_APU_PTIMG_OFFSET;
	while ((ret = mtk_apu_ptimg_next(dev, fw->data, fw->size, off, &hdr, &next)) == 0) {
		dev_dbg(dev, "%s: header at 0x%zx id %u\n", __func__, off, hdr->id);

		if (hdr->id == PT_ID_CE_BIN) {
			/* the CE copy is hdr_size + img_size bytes from the image start */
			img_off = off + hdr->hdr_size;
			if (check_add_overflow(hdr->hdr_size, hdr->img_size, &ce_sz) ||
			    ce_sz > fw->size - img_off) {
				dev_err(dev, "apusys image: CE size 0x%x + 0x%x past the end (0x%zx)\n",
					hdr->hdr_size, hdr->img_size, fw->size);
				return -EINVAL;
			}
			if (ce_sz > resv_mem_size - ce_ofs) {
				dev_err(dev, "apusys image: CE size 0x%x larger than reserved memory\n",
					ce_sz);
				return -EINVAL;
			}

			sec_info_ptr = resv_mem_va + MTK_APU_CE_SEC_INFO_OFS;
			sec_info_ptr->ce_bin_ofs = ce_ofs;
			sec_info_ptr->ce_bin_sz = ce_sz;
			memcpy_toio(resv_mem_va + ce_ofs, fw->data + img_off, ce_sz);
			dev_dbg(dev, "ce_bin_sz = 0x%x\n", ce_sz);
			return 0;
		}
		off = next;
	}
	if (ret < 0)
		return ret;

	dev_err(dev, "apusys image: no CE section\n");
	return -EINVAL;
}

static int setup_ce_bin(struct device *dev, const char *fw_path)
{
	const struct firmware *fw;
	int ret;
	void *resv_mem_va;
	size_t resv_mem_size;

	ret = request_firmware(&fw, fw_path, dev);
	if (ret < 0) {
		dev_err(dev, "failed to load firmware '%s': %d\n", fw_path, ret);
		return ret;
	}

	ret = get_reserved_mem(dev, &resv_mem_va, &resv_mem_size);
	if (ret)
		goto out_release_fw;

	ret = load_ce_bin(dev, fw, resv_mem_va, resv_mem_size);
	if (ret)
		goto out_unmap_mem;

	ret = apusys_pwr_smc_call(dev, MTK_APUSYS_KERNEL_OP_APUSYS_SETUP_CE_BIN, 0);
	if (ret)
		dev_err(dev, "%s: load ce bin failed, ret = %d\n", __func__, ret);

out_unmap_mem:
	devm_iounmap(dev, resv_mem_va);

out_release_fw:
	release_firmware(fw);

	return ret;
}

static int __apu_wake_rpc_rcx(struct device *dev, struct mtk_apu_power *apupw)
{
	int ret = 0, val = 0;

	dev_dbg(dev, "%s before wakeup RCX MTK_APU_RPC_INTF_PWR_RDY = 0x%x\n", __func__,
		readl(apupw->regs[RPC] + MTK_APU_RPC_INTF_PWR_RDY));

	/* Used RV SMC call to wake up RPC */
	apusys_pwr_smc_call(dev, MTK_APUSYS_KERNEL_OP_APUSYS_PWR_TOP_ON, 0);

	ret = readl_relaxed_poll_timeout_atomic((apupw->regs[RPC] + MTK_APU_RPC_INTF_PWR_RDY),
			val, (val & 0x1UL), 50, 10000);

	if (ret) {
		dev_err(dev, "%s polling RPC RDY timeout, ret %d\n", __func__, ret);
		dev_err(dev, "%s RCX MTK_APU_RPC_PWR_ACK = 0x%x\n", __func__,
			readl(apupw->regs[RPC] + MTK_APU_RPC_PWR_ACK));
		goto out;
	}

	dev_dbg(dev, "%s after wakeup RCX MTK_APU_RPC_INTF_PWR_RDY = 0x%x\n", __func__,
		readl(apupw->regs[RPC] + MTK_APU_RPC_INTF_PWR_RDY));

	ret |= readl_relaxed_poll_timeout_atomic((apupw->regs[RPC] + MTK_APU_RPC_STATUS_1),
			val, (val & (0x1 << 13)), 50, 10000);

	if (ret) {
		dev_err(dev, "%s polling ARE FSM timeout, ret %d\n", __func__, ret);
		dev_err(dev, "%s RCX MTK_APU_RPC_PWR_ACK 0x%x\n", __func__,
			 readl(apupw->regs[RPC] + MTK_APU_RPC_PWR_ACK));
		goto out;
	}

	/* clear vcore/rcx cgs */
	writel(0xFFFFFFFF, apupw->regs[VCORE] + MTK_APU_VCORE_CG_CLR);
	writel(0xFFFFFFFF, apupw->regs[RCX] + MTK_APU_RCX_CG_CLR);

out:
	return ret;
}

static int mt8196_apu_top_on(struct device *dev, struct mtk_apu_power *apupw)
{
	int ret;

	ret = __apu_wake_rpc_rcx(dev, apupw);
	if (ret) {
		dev_err(dev, "%s fail to wakeup RPC, ret %d\n", __func__, ret);
		return ret;
	}

	return ret;
}

static int mt8196_apu_pd_power_on(struct generic_pm_domain *genpd)
{
	int ret = 0, val = 0;
	struct mtk_apu_power *apupw = container_of(genpd, struct mtk_apu_power, genpd);
	struct device *dev = apupw->dev;

	ret = apusys_pwr_smc_call(dev, MTK_APUSYS_KERNEL_OP_APUSYS_PWR_TOP_ON, 0);
	if (ret) {
		dev_err(dev, "%s: APU power on fail(%d)\n", __func__, ret);
		return ret;
	}
	dev_dbg(dev, "%s: APU power on success\n", __func__);

	ret = readl_relaxed_poll_timeout_atomic((apupw->regs[RPC] + MTK_APU_RPC_INTF_PWR_RDY),
						val, (val & 0x1UL), 50, 10000);
	if (ret)
		dev_err(dev, "%s polling RPC timeout, ret %d, val=0x%x\n", __func__, ret, val);

	return ret;
}

static int mt8196_apu_pd_power_off(struct generic_pm_domain *genpd)
{
	int ret = 0, val = 0;
	struct mtk_apu_power *apupw = container_of(genpd, struct mtk_apu_power, genpd);
	struct device *dev = apupw->dev;

	/*
	 * Keep the domain on through system sleep. genpd_sync_power_off(),
	 * called from the members' suspend_noirq, powers off once every member
	 * is suspended and does not look at runtime-PM state. The APU SMMU's
	 * registers are in this domain and arm-smmu-v3 has no suspend/resume
	 * to restore them, and the RISC-V core may hold a runtime reference on
	 * apu_top_3. So refuse while the SMMU is attached, and refuse while
	 * apu_top_3 is not in a runtime suspend (pm_runtime_active() is also
	 * true while system sleep has runtime PM disabled). On the runtime
	 * path, the only one that reaches here otherwise, apu_top_3 is
	 * RPM_SUSPENDING and no SMMU is attached.
	 */
	if (atomic_read(&apupw->consumers) || pm_runtime_active(dev))
		return -EBUSY;

	ret = apusys_pwr_smc_call(dev, MTK_APUSYS_KERNEL_OP_APUSYS_PWR_TOP_OFF, 0);
	if (ret) {
		dev_err(dev, "%s: APU power off fail(%d)\n", __func__, ret);
		return ret;
	}
	dev_dbg(dev, "%s: APU power off success\n", __func__);

	ret = readl_relaxed_poll_timeout_atomic((apupw->regs[RPC] + MTK_APU_RPC_INTF_PWR_RDY),
						    val, !(val & 0x1UL), 50, 10000);
	if (ret)
		dev_info(dev, "%s polling RPC timeout, ret %d, val=0x%x\n", __func__, ret, val);

	return 0;
}

static int mt8196_apu_pd_attach_dev(struct generic_pm_domain *genpd, struct device *dev)
{
	struct mtk_apu_power *apupw = container_of(genpd, struct mtk_apu_power, genpd);

	if (dev != apupw->dev)
		atomic_inc(&apupw->consumers);

	return 0;
}

static void mt8196_apu_pd_detach_dev(struct generic_pm_domain *genpd, struct device *dev)
{
	struct mtk_apu_power *apupw = container_of(genpd, struct mtk_apu_power, genpd);

	if (dev != apupw->dev)
		atomic_dec(&apupw->consumers);
}

/*
 * Register the APU top power domain. The hardware is off here (probe has just
 * issued PWR_TOP_OFF), so the domain starts off.
 */
static int mt8196_apu_pd_register(struct mtk_apu_power *apupw)
{
	struct device *dev = apupw->dev;
	int ret;

	apupw->genpd.name = "apu_top";
	apupw->genpd.power_on = mt8196_apu_pd_power_on;
	apupw->genpd.power_off = mt8196_apu_pd_power_off;
	apupw->genpd.attach_dev = mt8196_apu_pd_attach_dev;
	apupw->genpd.detach_dev = mt8196_apu_pd_detach_dev;
	atomic_set(&apupw->consumers, 0);

	ret = pm_genpd_init(&apupw->genpd, NULL, true);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init APU power domain\n");

	/* apu_top_3's own runtime-PM get/put become votes on the domain. */
	ret = pm_genpd_add_device(&apupw->genpd, dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to add apu_top_3 to its domain\n");
		goto err_remove_genpd;
	}

	ret = of_genpd_add_provider_simple(dev->of_node, &apupw->genpd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to add APU power domain provider\n");
		goto err_remove_device;
	}

	return 0;

err_remove_device:
	pm_genpd_remove_device(dev);
err_remove_genpd:
	pm_genpd_remove(&apupw->genpd);
	return ret;
}

static int mt8196_apu_top_probe(struct platform_device *pdev)
{
	int ret = 0, val = 0;
	struct device *dev = &pdev->dev;
	struct regmap *mbox_regmap;
	struct mtk_apu_power *apupw;
	const char *fw_path = "mediatek/mt8196/apusys.img";

	ret = setup_ce_bin(dev, fw_path);
	if (ret)
		return ret;

	apupw = devm_kzalloc(dev, sizeof(*apupw), GFP_KERNEL);
	if (!apupw)
		return -ENOMEM;

	ret = init_reg_base(pdev, apupw);
	if (ret)
		return ret;

	mbox_regmap = get_mbox_regmap(dev);
	if (IS_ERR(mbox_regmap)) {
		ret = PTR_ERR(mbox_regmap);
		return dev_err_probe(dev, ret, "failed to get mailbox regmap: %d\n", ret);
	}

	ret = mt8196_apu_top_on(dev, apupw);
	if (ret)
		return dev_err_probe(dev, ret, "fail to power on APU\n");

	ret = readl_relaxed_poll_timeout_atomic((apupw->regs[RPC] + MTK_APU_RPC_INTF_PWR_RDY),
			val, (val & 0x1UL), 50, 10000);
	if (ret)
		return dev_err_probe(dev, ret, "fail to wait for RPC ready\n");

	/* release hw sema before smmu driver init */
	dev_dbg(dev, "%s release hw sema before smmu driver init\n", __func__);
	ret = regmap_write(mbox_regmap, 0xA0, 0x2);
	if (ret)
		return dev_err_probe(dev, ret, "failed to release hw sema (%d)\n", ret);

	dev_set_drvdata(dev, apupw);

	/*
	 * During APU init, apu_top is powered on without a matching power-off.
	 * Other devices, like apusys_rv and apu_iommu, power on or off as needed.
	 * When the APU microP firmware boots, it clears the power reference count to correct it.
	 * Sometimes, the clear happens after other devices powered on apu, causing count errors.
	 * To fix this, we power off apu_top after init for symmetry without clear ref count.
	 */
	ret = apusys_pwr_smc_call(dev, MTK_APUSYS_KERNEL_OP_APUSYS_PWR_TOP_OFF, 0);
	if (!ret)
		dev_dbg(dev, "%s: APU power off success\n", __func__);
	else
		dev_err(dev, "%s: APU power off fail(%d)\n", __func__, ret);

	if (ret)
		return ret;

	apupw->dev = dev;

	return mt8196_apu_pd_register(apupw);
}

static void mt8196_apu_top_remove(struct platform_device *pdev)
{
	struct mtk_apu_power *apupw = dev_get_drvdata(&pdev->dev);

	of_genpd_del_provider(pdev->dev.of_node);
	pm_genpd_remove_device(&pdev->dev);
	/* -EBUSY if a consumer is still attached; its device link unbinds it first. */
	if (pm_genpd_remove(&apupw->genpd))
		dev_warn(&pdev->dev, "APU power domain still in use\n");
}

static int mt8196_get_rpc_status(struct platform_device *pdev)
{
	struct mtk_apu_power *apupw = dev_get_drvdata(&pdev->dev);

	return readl(apupw->regs[RPC] + MTK_APU_RPC_STATUS_1);
}

static int mt8196_get_rpc_pwr_status(struct platform_device *pdev)
{
	struct mtk_apu_power *apupw = dev_get_drvdata(&pdev->dev);

	return (readl(apupw->regs[RPC] + MTK_APU_RPC_INTF_PWR_RDY) & 1);
}

const struct apupwr_plat_data mt8196_plat_data = {
	.probe = mt8196_apu_top_probe,
	.remove = mt8196_apu_top_remove,
	.get_rpc_status = mt8196_get_rpc_status,
	.get_rpc_pwr_status = mt8196_get_rpc_pwr_status,
};
