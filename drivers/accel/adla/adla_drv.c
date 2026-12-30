// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic Deep Learning Accelerator (ADLA)
 *
 * Copyright (C) 2026 Libre Computer
 *
 * Device setup, power management and buffers. The MMU is in adla_mmu.c and the
 * job queue in adla_job.c. The registers of a neural network layer are checked
 * in adla_layer.c.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/ratelimit.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include <drm/drm_accel.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <uapi/drm/adla_accel.h>

#include "adla_drv.h"

#define ADLA_IDLE_TIMEOUT_US	30000
#define ADLA_AUTOSUSPEND_MS	50

/* Lines of each kind of message in a minute */
#define ADLA_MSG_BURST		5

int adla_test_mode;
module_param_named_unsafe(test_mode, adla_test_mode, int, 0644);
MODULE_PARM_DESC(test_mode, "Test mode mask: 1 = jobs end without an interrupt, 2 = bypass the MMU, 4 = use an unmapped address");

bool adla_layers;
module_param_named_unsafe(layers, adla_layers, bool, 0644);
MODULE_PARM_DESC(layers, "Let users run neural network layers (default: no)");

struct adla_bo {
	struct drm_gem_shmem_object base;
	/* Both unused in imported buffers, which the engine cannot reach yet */
	struct adla_vm *vm;
	struct drm_mm_node node;
	/* Nonzero when allocated from on-chip AXI SRAM instead of shmem */
	unsigned long sram_vaddr;
	phys_addr_t sram_phys;
	/* In adla_job.dead_bos */
	struct list_head dead;
};

#define to_adla_bo(obj)	container_of(to_drm_gem_shmem_obj(obj), struct adla_bo, base)

/* Hardware */

static void adla_hw_enable(struct adla_device *adla, bool enable)
{
	u32 autoclk = enable ? ~0 : 0;
	u32 en = enable ? ADLA_EN_ENABLE : 0;

	/* Let the engine gate the clock of each idle unit by itself. */
	adla_master_write(adla, ADLA_CLK_AUTOCLK, autoclk);
	adla_core_write(adla, ADLA_CLK_AUTOCLK, autoclk);
	adla_core_write(adla, ADLA_CORE_MC_CTL,
			enable ? ADLA_CORE_MC_CTL_GATING : 0);

	adla_master_write(adla, ADLA_EN, en);
	adla_core_write(adla, ADLA_EN, en);
}

void adla_hw_mask_irqs(struct adla_device *adla)
{
	adla_master_write(adla, ADLA_IRQ_MASK, 0);
	adla_core_write(adla, ADLA_IRQ_MASK, 0);
	adla_master_write(adla, ADLA_IRQ_RAW, ~0);
	adla_core_write(adla, ADLA_IRQ_RAW, ~0);
	/* Arrives before another CPU can unmask them for the next job. */
	adla_master_read(adla, ADLA_IRQ_MASK);
	adla_core_read(adla, ADLA_IRQ_MASK);
}

int adla_hw_wait_idle(struct adla_device *adla)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(adla->regs + ADLA_MASTER + ADLA_PS_M_IDLE_STS,
				 val, (val & ADLA_MASTER_IDLE) == ADLA_MASTER_IDLE,
				 1, ADLA_IDLE_TIMEOUT_US);
	if (ret)
		return ret;

	return readl_poll_timeout(adla->regs + ADLA_CORE + ADLA_PS_M_IDLE_STS,
				  val, (val & ADLA_CORE_IDLE) == ADLA_CORE_IDLE,
				  1, ADLA_IDLE_TIMEOUT_US);
}

/* Leaves the interrupts masked and the MMU off. */
int adla_hw_reset(struct adla_device *adla)
{
	struct device *dev = adla->drm.dev;
	u32 val;
	int ret;

	adla->needs_reset = true;
	adla_hw_enable(adla, true);

	/* A reset during a bus transfer would hang the bus: stop them first. */
	val = adla_core_read(adla, ADLA_CORE_AB_CTL);
	adla_core_write(adla, ADLA_CORE_AB_CTL,
			val | ADLA_CORE_AB_FORCE_STOP_EN);
	ret = readl_poll_timeout(adla->regs + ADLA_CORE + ADLA_CORE_AB_CTL, val,
				 val & ADLA_CORE_AB_FORCE_STOP_IDLE, 1,
				 ADLA_IDLE_TIMEOUT_US);
	if (ret) {
		if (__ratelimit(&adla->fault_msgs))
			dev_err(dev, "bus did not stop, AB_CTL %#010x\n", val);
		goto err_disable;
	}
	val &= ~(ADLA_CORE_AB_FORCE_STOP_EN | ADLA_CORE_AB_FORCE_STOP_IDLE);
	adla_core_write(adla, ADLA_CORE_AB_CTL, val);

	/* The bit does not clear itself. It resets both blocks. */
	adla_master_write(adla, ADLA_MASTER_SWRST, ADLA_MASTER_SWRST_RESET);
	adla_master_write(adla, ADLA_MASTER_SWRST, 0);
	adla->ring_base = 0;
	adla->ring_pos = 0;
	adla->queue_slot = 0;
	adla->active_vm_id = 0;
	adla->active_vm_gen = 0;

	adla_hw_mask_irqs(adla);
	adla_hw_enable(adla, true);

	if (adla->sram_size) {
		adla_core_write(adla, ADLA_CORE_AB_AXI_SADDR,
				ADLA_SRAM_IOVA >> 12);
		adla_core_write(adla, ADLA_CORE_AB_AXI_EADDR,
				(ADLA_SRAM_IOVA + adla->sram_size) >> 12);
		adla_core_write(adla, ADLA_CORE_AB_AXI_PADDR,
				adla->sram_phys >> 12);
	}

	ret = adla_hw_wait_idle(adla);
	if (ret) {
		if (__ratelimit(&adla->fault_msgs))
			dev_err(dev, "not idle after reset, master %#010x core %#010x\n",
				adla_master_read(adla, ADLA_PS_M_IDLE_STS),
				adla_core_read(adla, ADLA_PS_M_IDLE_STS));
		goto err_disable;
	}

	/* Each job turns it on with its own page table. */
	adla_mmu_disable(adla);
	adla->needs_reset = false;

	return 0;

err_disable:
	adla_hw_enable(adla, false);
	return ret;
}

/*
 * Clear the on-chip buffers, so that a layer cannot read what the layer of
 * another file left there. The engine must be idle.
 */
void adla_hw_clear_buffers(struct adla_device *adla)
{
	u32 val;
	int ret;

	adla_core_write(adla, ADLA_CORE_CBUF_CTL, ADLA_CORE_CBUF_CLEAR);
	adla_core_write(adla, ADLA_CORE_DBUF_CTL, ADLA_CORE_DBUF_CLEAR);

	ret = readl_poll_timeout(adla->regs + ADLA_CORE + ADLA_CORE_CBUF_CTL,
				 val, (val & ADLA_CORE_CBUF_CLEAR_DONE) ==
				 ADLA_CORE_CBUF_CLEAR_DONE, 1,
				 ADLA_IDLE_TIMEOUT_US);
	if (!ret)
		ret = readl_poll_timeout(adla->regs + ADLA_CORE +
					 ADLA_CORE_DBUF_CTL, val,
					 val & ADLA_CORE_DBUF_CLEAR_DONE, 1,
					 ADLA_IDLE_TIMEOUT_US);
	if (ret)
		dev_warn_once(adla->drm.dev,
			      "on-chip buffers not cleared, CBUF_CTL %#010x DBUF_CTL %#010x\n",
			      adla_core_read(adla, ADLA_CORE_CBUF_CTL),
			      adla_core_read(adla, ADLA_CORE_DBUF_CTL));
}

static int adla_runtime_suspend(struct device *dev)
{
	struct adla_device *adla = dev_get_drvdata(dev);

	adla_hw_mask_irqs(adla);
	/* The handler must not touch the registers without power. */
	disable_irq(adla->irq);
	adla_hw_enable(adla, false);
	clk_bulk_disable_unprepare(adla->num_clks, adla->clks);

	return 0;
}

static void adla_sram_unlock(struct adla_device *adla)
{
	struct arm_smccc_res res;

	if (!adla->sram_pool)
		return;
	arm_smccc_smc(ADLA_SMC_SRAM_UNLOCK, 0, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0)
		dev_warn(adla->drm.dev, "ADLA SRAM unlock SMC returned %ld\n",
			 res.a0);
}

static int adla_runtime_resume(struct device *dev)
{
	struct adla_device *adla = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(adla->num_clks, adla->clks);
	if (ret)
		return ret;

	/* The power domain was off, so nothing is left of the old state. */
	ret = adla_hw_reset(adla);
	if (ret) {
		clk_bulk_disable_unprepare(adla->num_clks, adla->clks);
		return ret;
	}
	adla_sram_unlock(adla);

	enable_irq(adla->irq);

	return 0;
}

static int adla_suspend(struct device *dev)
{
	struct adla_device *adla = dev_get_drvdata(dev);
	int ret;

	ret = adla_job_suspend(adla);
	if (ret)
		return ret;

	ret = pm_runtime_force_suspend(dev);
	if (ret)
		adla_job_resume(adla);

	return ret;
}

static int adla_resume(struct device *dev)
{
	struct adla_device *adla = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret) {
		dev_err(dev, "failed to resume: %d\n", ret);
		adla->dead = true;
	}
	adla_job_resume(adla);

	return ret;
}

/* Buffers */

static void adla_bo_release(struct adla_bo *bo)
{
	struct adla_vm *vm = bo->vm;

	if (bo->sram_vaddr) {
		struct adla_device *adla = to_adla_device(bo->base.base.dev);

		gen_pool_free(adla->sram_pool, bo->sram_vaddr,
			      bo->base.base.size);
		drm_gem_object_release(&bo->base.base);
		kfree(bo);
	} else {
		drm_gem_shmem_free(&bo->base);
	}
	if (vm)
		adla_vm_put(vm);
}

static void adla_gem_free(struct drm_gem_object *obj)
{
	struct adla_bo *bo = to_adla_bo(obj);

	if (bo->vm) {
		if (!bo->sram_vaddr)
			adla_vm_unmap(bo->vm, &bo->node);
		if (adla_job_keep_bo(bo->vm, &bo->dead))
			return;
	}

	adla_bo_release(bo);
}

/* The engine can no longer have translations for these buffers. */
void adla_bo_release_list(struct list_head *list)
{
	struct adla_bo *bo, *next;

	list_for_each_entry_safe(bo, next, list, dead)
		adla_bo_release(bo);
}

/* False also for imported buffers. */
bool adla_bo_in_vm(struct drm_gem_object *obj, struct adla_vm *vm)
{
	return to_adla_bo(obj)->vm == vm;
}

void adla_bo_range(struct drm_gem_object *obj, u64 *start, u64 *end)
{
	struct adla_bo *bo = to_adla_bo(obj);

	*start = bo->node.start;
	*end = bo->node.start + bo->node.size;
}

/*
 * On-chip AXI SRAM (unlocked for the NPU via ADLA_SMC_SRAM_UNLOCK) is
 * device-local scratchpad memory; non-secure CPU accesses fault with SError.
 */
static const struct drm_gem_object_funcs adla_sram_gem_funcs = {
	.free = adla_gem_free,
};

static const struct drm_gem_object_funcs adla_gem_funcs = {
	.free = adla_gem_free,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

static struct drm_gem_object *adla_gem_create_object(struct drm_device *drm,
						     size_t size)
{
	struct adla_bo *bo;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	bo->base.base.funcs = &adla_gem_funcs;
	bo->base.map_wc = !dev_is_dma_coherent(drm->dev);

	return &bo->base.base;
}

/* User interface */

static int adla_ioctl_get_param(struct drm_device *drm, void *data,
				struct drm_file *file)
{
	struct adla_device *adla = to_adla_device(drm);
	struct drm_adla_get_param *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case DRM_ADLA_PARAM_MASTER_REV:
		args->value = adla->master_rev;
		return 0;
	case DRM_ADLA_PARAM_CORE_REV:
		args->value = adla->core_rev;
		return 0;
	case DRM_ADLA_PARAM_SRAM_SIZE:
		args->value = adla->sram_size;
		return 0;
	default:
		return -EINVAL;
	}
}

static int adla_ioctl_bo_create_sram(struct drm_device *drm,
				     struct drm_adla_bo_create *args,
				     struct drm_file *file)
{
	struct adla_device *adla = to_adla_device(drm);
	struct adla_file *afile = file->driver_priv;
	size_t size = PAGE_ALIGN(args->size);
	struct adla_bo *bo;
	int ret;

	if (!adla->sram_pool || size > adla->sram_size)
		return -ENOSPC;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	bo->sram_vaddr = gen_pool_alloc(adla->sram_pool, size);
	if (!bo->sram_vaddr) {
		kfree(bo);
		return -ENOSPC;
	}
	bo->sram_phys = gen_pool_virt_to_phys(adla->sram_pool, bo->sram_vaddr);
	bo->base.base.funcs = &adla_sram_gem_funcs;
	drm_gem_private_object_init(drm, &bo->base.base, size);

	/* Routed directly by the core AXI bridge (AB_AXI_SADDR..EADDR), bypassing SMMU */
	bo->node.start = ADLA_SRAM_IOVA + (bo->sram_phys - adla->sram_phys);
	bo->node.size = size;
	bo->vm = adla_vm_get(afile->vm);

	args->size = size;
	args->iova = bo->node.start;
	ret = drm_gem_handle_create(file, &bo->base.base, &args->handle);

	drm_gem_object_put(&bo->base.base);
	return ret;
}

static int adla_ioctl_bo_create(struct drm_device *drm, void *data,
				struct drm_file *file)
{
	struct adla_file *afile = file->driver_priv;
	struct drm_adla_bo_create *args = data;
	struct drm_gem_shmem_object *shmem;
	struct sg_table *sgt;
	struct adla_bo *bo;
	int ret;

	/* The second test catches a size that wraps when it is rounded up. */
	if ((args->flags & ~DRM_ADLA_BO_SRAM) || !args->size ||
	    !PAGE_ALIGN(args->size))
		return -EINVAL;

	if (args->flags & DRM_ADLA_BO_SRAM)
		return adla_ioctl_bo_create_sram(drm, args, file);

	shmem = drm_gem_shmem_create(drm, args->size);
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	bo = to_adla_bo(&shmem->base);

	/* Allocates the pages and maps them for DMA. */
	sgt = drm_gem_shmem_get_pages_sgt(shmem);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto out_put;
	}

	ret = adla_vm_map_sgt(afile->vm, &bo->node, sgt, shmem->base.size);
	if (ret)
		goto out_put;
	bo->vm = adla_vm_get(afile->vm);

	args->size = shmem->base.size;
	args->iova = bo->node.start;
	ret = drm_gem_handle_create(file, &shmem->base, &args->handle);

out_put:
	/* The handle holds its own reference. */
	drm_gem_object_put(&shmem->base);

	return ret;
}

static int adla_ioctl_bo_mmap_offset(struct drm_device *drm, void *data,
				     struct drm_file *file)
{
	struct drm_adla_bo_mmap_offset *args = data;

	if (args->pad)
		return -EINVAL;

	/* Refuses imported buffers: their exporter maps them. */
	return drm_gem_dumb_map_offset(file, drm, args->handle, &args->offset);
}

static int adla_open(struct drm_device *drm, struct drm_file *file)
{
	struct adla_device *adla = to_adla_device(drm);
	struct adla_file *afile;
	int ret;

	afile = kzalloc_obj(*afile);
	if (!afile)
		return -ENOMEM;

	afile->vm = adla_vm_create(adla);
	if (IS_ERR(afile->vm)) {
		ret = PTR_ERR(afile->vm);
		goto err_free;
	}

	ret = adla_job_open(adla, afile);
	if (ret)
		goto err_put_vm;

	mutex_init(&afile->submit_lock);
	file->driver_priv = afile;

	return 0;

err_put_vm:
	adla_vm_put(afile->vm);
err_free:
	kfree(afile);
	return ret;
}

static void adla_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct adla_file *afile = file->driver_priv;

	adla_job_close(to_adla_device(drm), afile);
	adla_vm_put(afile->vm);
	mutex_destroy(&afile->submit_lock);
	kfree(afile);
}

static const struct drm_ioctl_desc adla_ioctls[] = {
	DRM_IOCTL_DEF_DRV(ADLA_GET_PARAM, adla_ioctl_get_param, 0),
	DRM_IOCTL_DEF_DRV(ADLA_BO_CREATE, adla_ioctl_bo_create, 0),
	DRM_IOCTL_DEF_DRV(ADLA_BO_MMAP_OFFSET, adla_ioctl_bo_mmap_offset, 0),
	DRM_IOCTL_DEF_DRV(ADLA_SUBMIT, adla_ioctl_submit, 0),
	DRM_IOCTL_DEF_DRV(ADLA_JOB_STATE, adla_ioctl_job_state, 0),
	DRM_IOCTL_DEF_DRV(ADLA_SUBMIT_LAYER, adla_ioctl_submit_layer, 0),
};

DEFINE_DRM_ACCEL_FOPS(adla_fops);

static const struct drm_driver adla_drm_driver = {
	.driver_features = DRIVER_COMPUTE_ACCEL | DRIVER_GEM | DRIVER_SYNCOBJ,
	.open = adla_open,
	.postclose = adla_postclose,
	.gem_create_object = adla_gem_create_object,
	.gem_prime_import = drm_gem_shmem_prime_import_no_map,
	.ioctls = adla_ioctls,
	.num_ioctls = ARRAY_SIZE(adla_ioctls),
	.fops = &adla_fops,
	.name = "adla",
	.desc = "Amlogic Deep Learning Accelerator",
	.major = 0,
	.minor = 6,
};

/* Debugfs */

struct adla_reg {
	const char *name;
	u32 offset;
};

#define ADLA_MASTER_REG(r)	{ "master " #r, ADLA_MASTER + ADLA_##r }
#define ADLA_CORE_REG(r)	{ "core " #r, ADLA_CORE + ADLA_##r }

static const struct adla_reg adla_debug_regs[] = {
	ADLA_MASTER_REG(REV),
	ADLA_MASTER_REG(WAIT_TIMER),
	ADLA_MASTER_REG(IRQ_MASK),
	ADLA_MASTER_REG(IRQ_RAW),
	ADLA_MASTER_REG(STS_REPORT),
	ADLA_MASTER_REG(EN),
	ADLA_MASTER_REG(CLK_IDLE_CNT),
	ADLA_MASTER_REG(PS_STS),
	ADLA_MASTER_REG(PS_OST),
	ADLA_MASTER_REG(PS_M_IDLE_STS),
	ADLA_MASTER_REG(MASTER_PS_FINISH_ID_2),
	ADLA_CORE_REG(REV),
	ADLA_CORE_REG(WAIT_TIMER),
	ADLA_CORE_REG(IRQ_MASK),
	ADLA_CORE_REG(IRQ_RAW),
	ADLA_CORE_REG(STS_REPORT),
	ADLA_CORE_REG(EN),
	ADLA_CORE_REG(CLK_IDLE_CNT),
	ADLA_CORE_REG(PS_STS),
	ADLA_CORE_REG(PS_OST),
	ADLA_CORE_REG(PS_M_IDLE_STS),
	ADLA_CORE_REG(CORE_AB_CTL),
	ADLA_CORE_REG(CORE_SMMU_EN),
	ADLA_CORE_REG(CORE_SMMU_CTRL),
	ADLA_CORE_REG(CORE_PM_EN),
	ADLA_CORE_REG(CORE_PM_BWCNT0),
	ADLA_CORE_REG(CORE_PM_BWCNT1),
	ADLA_CORE_REG(CORE_MC_CTL),
	ADLA_CORE_REG(CORE_DBUF_CTL),
	ADLA_CORE_REG(CORE_CBUF_CTL),
};

static int adla_debugfs_regs(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct adla_device *adla = to_adla_device(entry->dev);
	struct device *dev = adla->drm.dev;
	int i, ret, cookie;

	if (!drm_dev_enter(&adla->drm, &cookie))
		return -ENODEV;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto out_exit;

	for (i = 0; i < ARRAY_SIZE(adla_debug_regs); i++)
		seq_printf(m, "%-29s %#010x\n", adla_debug_regs[i].name,
			   readl(adla->regs + adla_debug_regs[i].offset));

	pm_runtime_put_autosuspend(dev);
out_exit:
	drm_dev_exit(cookie);
	return ret;
}

static int adla_debugfs_last_job(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;

	adla_job_print_state(to_adla_device(entry->dev), m);
	return 0;
}

static int adla_debugfs_lost_irqs(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;

	adla_job_print_lost_irqs(to_adla_device(entry->dev), m);
	return 0;
}

static const struct drm_debugfs_info adla_debugfs_files[] = {
	{ "regs", adla_debugfs_regs, 0 },
	{ "last_job", adla_debugfs_last_job, 0 },
	{ "lost_irqs", adla_debugfs_lost_irqs, 0 },
};

/* Platform driver */

static int adla_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct adla_device *adla;
	int ret;

	adla = devm_drm_dev_alloc(dev, &adla_drm_driver, struct adla_device,
				  drm);
	if (IS_ERR(adla))
		return PTR_ERR(adla);
	platform_set_drvdata(pdev, adla);
	spin_lock_init(&adla->fence_lock);
	spin_lock_init(&adla->job_lock);
	ratelimit_state_init(&adla->job_msgs, 60 * HZ, ADLA_MSG_BURST);
	ratelimit_state_init(&adla->fault_msgs, 60 * HZ, ADLA_MSG_BURST);
	ratelimit_state_init(&adla->lost_msgs, 60 * HZ, ADLA_MSG_BURST);

	adla->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adla->regs))
		return PTR_ERR(adla->regs);

	adla->num_clks = devm_clk_bulk_get_all(dev, &adla->clks);
	if (adla->num_clks < 0)
		return dev_err_probe(dev, adla->num_clks,
				     "failed to get clocks\n");

	/*
	 * The engine puts out 34 address bits. The ring base register has only
	 * 32, which matters when the MMU is bypassed.
	 */
	ret = dma_set_mask(dev, DMA_BIT_MASK(34));
	if (!ret)
		ret = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "no usable DMA mask\n");

	ret = adla_mmu_init(adla);
	if (ret)
		return ret;

	/* The driver core has already switched the power domain on. */
	ret = clk_bulk_prepare_enable(adla->num_clks, adla->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable clocks\n");

	adla->master_rev = adla_master_read(adla, ADLA_REV);
	adla->core_rev = adla_core_read(adla, ADLA_REV);
	dev_info(dev, "ADLA r%lup%lu (master %#010x, core %#010x)\n",
		 FIELD_GET(ADLA_REV_MAJOR, adla->master_rev),
		 FIELD_GET(ADLA_REV_MINOR, adla->master_rev),
		 adla->master_rev, adla->core_rev);

	adla->sram_pool = of_gen_pool_get(dev->of_node, "sram", 0);
	if (adla->sram_pool) {
		struct device_node *sram_np;
		struct resource sram_res;
		struct arm_smccc_res res;

		sram_np = of_parse_phandle(dev->of_node, "sram", 0);
		if (!sram_np || of_address_to_resource(sram_np, 0, &sram_res)) {
			adla->sram_pool = NULL;
		} else {
			arm_smccc_smc(ADLA_SMC_SRAM_UNLOCK, 0, 0, 0, 0, 0, 0, 0,
				      &res);
			if (res.a0) {
				dev_warn(dev, "ADLA SRAM unlock SMC failed: %ld\n",
					 res.a0);
				adla->sram_pool = NULL;
			} else {
				adla->sram_phys = sram_res.start;
				adla->sram_size = min_t(size_t,
							gen_pool_size(adla->sram_pool),
							ADLA_IOVA_START - ADLA_SRAM_IOVA);
				dev_info(dev, "ADLA AXI SRAM: %zu KiB at %pa -> IOVA %#x\n",
					 adla->sram_size >> 10, &adla->sram_phys,
					 ADLA_SRAM_IOVA);
			}
		}
		of_node_put(sram_np);
	}

	ret = adla_hw_reset(adla);
	if (ret)
		goto err_clk;

	ret = adla_job_init(adla);
	if (ret)
		goto err_disable;

	pm_runtime_set_active(dev);
	pm_runtime_set_autosuspend_delay(dev, ADLA_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	drm_debugfs_add_files(&adla->drm, adla_debugfs_files,
			      ARRAY_SIZE(adla_debugfs_files));

	ret = drm_dev_register(&adla->drm, 0);
	if (ret)
		goto err_pm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_force_suspend(dev);
	adla_job_fini(adla);
	return ret;

err_disable:
	adla_hw_enable(adla, false);
err_clk:
	clk_bulk_disable_unprepare(adla->num_clks, adla->clks);
	return ret;
}

static void adla_remove(struct platform_device *pdev)
{
	struct adla_device *adla = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	drm_dev_unplug(&adla->drm);
	adla_job_fini(adla);

	pm_runtime_dont_use_autosuspend(dev);
	/* Switches the clocks off if the engine is still awake. */
	pm_runtime_force_suspend(dev);
}

static const struct dev_pm_ops adla_pm_ops = {
	RUNTIME_PM_OPS(adla_runtime_suspend, adla_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(adla_suspend, adla_resume)
};

static const struct of_device_id adla_of_match[] = {
	{ .compatible = "amlogic,a9-adla" },
	{}
};
MODULE_DEVICE_TABLE(of, adla_of_match);

static struct platform_driver adla_platform_driver = {
	.probe = adla_probe,
	.remove = adla_remove,
	.driver = {
		.name = "adla",
		.pm = pm_ptr(&adla_pm_ops),
		.of_match_table = adla_of_match,
	},
};
module_platform_driver(adla_platform_driver);

MODULE_DESCRIPTION("Amlogic Deep Learning Accelerator driver");
MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_LICENSE("GPL");
