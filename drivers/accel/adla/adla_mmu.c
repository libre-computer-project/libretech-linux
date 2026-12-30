// SPDX-License-Identifier: GPL-2.0-only
/*
 * The MMU inside the ADLA core
 *
 * Copyright (C) 2026 Libre Computer
 *
 * Three levels of tables with 8-byte entries, for 1 GiB, 2 MiB and 4 KiB. An
 * entry is a physical address and two flag bits; there are no access rights
 * and no memory attributes, so none of the io-pgtable formats fit.
 *
 * The hardware has one page table base register and no address space IDs. The
 * driver runs one job at a time and changes the table between jobs. An address
 * without an entry raises an interrupt, but the access still happens: it goes
 * to the page in SMMU_DFT, which is physical page 0 after a reset. Each address
 * space has a page of its own there, so that a wrong address cannot reach the
 * memory of the system or of another file.
 */

#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/iopoll.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <drm/drm_drv.h>
#include <drm/drm_managed.h>

#include "adla_drv.h"

#define ADLA_PT_ENTRIES		512
#define ADLA_PT_SIZE		(ADLA_PT_ENTRIES * sizeof(u64))

/* The same value marks a table in levels 1 and 2 and a page in level 3. */
#define ADLA_PTE_VALID		0x3ULL

#define ADLA_L1_SHIFT		30
#define ADLA_L2_SHIFT		21
#define ADLA_L3_SHIFT		12

#define ADLA_INVALIDATE_TIMEOUT_US	1000

/* A level 2 table, with the CPU's view of the tables below it */
struct adla_pt_l2 {
	u64 *entries;
	dma_addr_t dma;
	u64 *l3[ADLA_PT_ENTRIES];
	dma_addr_t l3_dma[ADLA_PT_ENTRIES];
};

static unsigned int adla_pt_index(u64 iova, unsigned int shift)
{
	return (iova >> shift) & (ADLA_PT_ENTRIES - 1);
}

static u64 *adla_vm_get_l3(struct adla_vm *vm, u64 iova)
{
	struct dma_pool *pool = vm->adla->pt_pool;
	unsigned int i1 = iova >> ADLA_L1_SHIFT;
	unsigned int i2 = adla_pt_index(iova, ADLA_L2_SHIFT);
	struct adla_pt_l2 *l2 = vm->l2[i1];

	if (!l2) {
		l2 = kvzalloc_obj(*l2);
		if (!l2)
			return NULL;

		l2->entries = dma_pool_zalloc(pool, GFP_KERNEL, &l2->dma);
		if (!l2->entries) {
			kvfree(l2);
			return NULL;
		}

		vm->l2[i1] = l2;
		/* The table must be clear before the engine can find it. */
		dma_wmb();
		WRITE_ONCE(vm->l1[i1], l2->dma | ADLA_PTE_VALID);
	}

	if (!l2->l3[i2]) {
		l2->l3[i2] = dma_pool_zalloc(pool, GFP_KERNEL, &l2->l3_dma[i2]);
		if (!l2->l3[i2])
			return NULL;

		dma_wmb();
		WRITE_ONCE(l2->entries[i2], l2->l3_dma[i2] | ADLA_PTE_VALID);
	}

	return l2->l3[i2];
}

static int adla_vm_map(struct adla_vm *vm, u64 iova, dma_addr_t addr,
		       size_t size)
{
	u64 *l3;

	lockdep_assert_held(&vm->lock);

	for (; size; size -= SZ_4K, iova += SZ_4K, addr += SZ_4K) {
		l3 = adla_vm_get_l3(vm, iova);
		if (!l3)
			return -ENOMEM;

		WRITE_ONCE(l3[adla_pt_index(iova, ADLA_L3_SHIFT)],
			   addr | ADLA_PTE_VALID);
	}

	return 0;
}

/* Tables stay until the address space goes away. */
static void adla_vm_clear(struct adla_vm *vm, u64 iova, size_t size)
{
	struct adla_pt_l2 *l2;
	u64 *l3;

	lockdep_assert_held(&vm->lock);

	for (; size; size -= SZ_4K, iova += SZ_4K) {
		l2 = vm->l2[iova >> ADLA_L1_SHIFT];
		l3 = l2 ? l2->l3[adla_pt_index(iova, ADLA_L2_SHIFT)] : NULL;
		if (l3)
			WRITE_ONCE(l3[adla_pt_index(iova, ADLA_L3_SHIFT)], 0);
	}
}

int adla_vm_map_sgt(struct adla_vm *vm, struct drm_mm_node *node,
		    struct sg_table *sgt, size_t size)
{
	struct scatterlist *sg;
	u64 iova;
	int i, ret;

	mutex_lock(&vm->lock);

	ret = drm_mm_insert_node_generic(&vm->mm, node, size, PAGE_SIZE, 0, 0);
	if (ret)
		goto out_unlock;

	iova = node->start;
	for_each_sgtable_dma_sg(sgt, sg, i) {
		ret = adla_vm_map(vm, iova, sg_dma_address(sg), sg_dma_len(sg));
		if (ret) {
			adla_vm_clear(vm, node->start, size);
			drm_mm_remove_node(node);
			goto out_unlock;
		}
		iova += sg_dma_len(sg);
	}
	vm->tlbi_gen++;

out_unlock:
	mutex_unlock(&vm->lock);
	return ret;
}

/*
 * A running job may still use old translations afterwards, because only the
 * start of a job empties the TLB. See adla_job_keep_bo().
 */
void adla_vm_unmap(struct adla_vm *vm, struct drm_mm_node *node)
{
	mutex_lock(&vm->lock);
	adla_vm_clear(vm, node->start, node->size);
	drm_mm_remove_node(node);
	mutex_unlock(&vm->lock);
}

static void adla_vm_free(struct adla_vm *vm)
{
	struct adla_device *adla = vm->adla;
	struct dma_pool *pool = adla->pt_pool;
	struct adla_pt_l2 *l2;
	int i, j;

	for (i = 0; i < ADLA_MMU_L1_USED; i++) {
		l2 = vm->l2[i];
		if (!l2)
			continue;

		for (j = 0; j < ADLA_PT_ENTRIES; j++)
			if (l2->l3[j])
				dma_pool_free(pool, l2->l3[j], l2->l3_dma[j]);
		dma_pool_free(pool, l2->entries, l2->dma);
		kvfree(l2);
	}

	dma_pool_free(pool, vm->dummy, vm->dummy_dma);
	dma_pool_free(pool, vm->l1, vm->l1_dma);
	drm_mm_takedown(&vm->mm);
	mutex_destroy(&vm->lock);
	kfree(vm);
	drm_dev_put(&adla->drm);
}

struct adla_vm *adla_vm_create(struct adla_device *adla)
{
	struct adla_vm *vm;
	int ret;

	vm = kzalloc_obj(*vm);
	if (!vm)
		return ERR_PTR(-ENOMEM);

	/* More than the few entries in use, which also meets the alignment. */
	vm->l1 = dma_pool_zalloc(adla->pt_pool, GFP_KERNEL, &vm->l1_dma);
	if (!vm->l1)
		goto err_free;

	/* A parser that ends up here does nothing. */
	vm->dummy = dma_pool_alloc(adla->pt_pool, GFP_KERNEL, &vm->dummy_dma);
	if (!vm->dummy)
		goto err_free_l1;
	memset32(vm->dummy, ADLA_CMD_NOP, ADLA_PT_SIZE / sizeof(u32));

	kref_init(&vm->refcount);
	vm->id = atomic64_inc_return(&adla->num_vms);
	/* Jobs and buffers can outlive their file, and need the pool. */
	drm_dev_get(&adla->drm);
	vm->adla = adla;
	mutex_init(&vm->lock);
	drm_mm_init(&vm->mm, ADLA_IOVA_START, ADLA_IOVA_END - ADLA_IOVA_START);

	/* The parser fetches its commands through the MMU as well. */
	mutex_lock(&vm->lock);
	ret = adla_vm_map(vm, ADLA_RING_IOVA, adla->ring_dma,
			  ADLA_CMD_MEM_SIZE);
	mutex_unlock(&vm->lock);
	if (ret) {
		adla_vm_free(vm);
		return ERR_PTR(ret);
	}

	return vm;

err_free_l1:
	dma_pool_free(adla->pt_pool, vm->l1, vm->l1_dma);
err_free:
	kfree(vm);
	return ERR_PTR(-ENOMEM);
}

struct adla_vm *adla_vm_get(struct adla_vm *vm)
{
	kref_get(&vm->refcount);
	return vm;
}

static void adla_vm_release(struct kref *ref)
{
	adla_vm_free(container_of(ref, struct adla_vm, refcount));
}

void adla_vm_put(struct adla_vm *vm)
{
	kref_put(&vm->refcount, adla_vm_release);
}

/* The engine must be idle. */
int adla_mmu_enable(struct adla_device *adla, struct adla_vm *vm)
{
	u32 val;

	/* Page table updates must be visible before the engine walks them. */
	dma_wmb();

	adla_core_write(adla, ADLA_CORE_SMMU_DFT, vm->dummy_dma >> ADLA_L3_SHIFT);
	adla_core_write(adla, ADLA_CORE_SMMU_EN, ADLA_CORE_SMMU_EN_ENABLE);
	adla_core_write(adla, ADLA_CORE_SMMU_TTBR_L, lower_32_bits(vm->l1_dma));
	adla_core_write(adla, ADLA_CORE_SMMU_TTBR_H, upper_32_bits(vm->l1_dma));

	adla_core_write(adla, ADLA_CORE_SMMU_INV_VA, 0);
	adla_core_write(adla, ADLA_CORE_SMMU_INV_CTL,
			ADLA_CORE_SMMU_INV_ALL | ADLA_CORE_SMMU_INV_BUSY);

	return readl_poll_timeout(adla->regs + ADLA_CORE +
				  ADLA_CORE_SMMU_INV_CTL, val,
				  !(val & ADLA_CORE_SMMU_INV_BUSY), 1,
				  ADLA_INVALIDATE_TIMEOUT_US);
}

void adla_mmu_disable(struct adla_device *adla)
{
	adla_core_write(adla, ADLA_CORE_SMMU_EN, 0);
}

static void adla_mmu_fini(struct drm_device *drm, void *pool)
{
	dma_pool_destroy(pool);
}

int adla_mmu_init(struct adla_device *adla)
{
	/* A pool, because the CPU's pages can be larger than a table. */
	adla->pt_pool = dma_pool_create("adla-pt", adla->drm.dev, ADLA_PT_SIZE,
					ADLA_PT_SIZE, 0);
	if (!adla->pt_pool)
		return -ENOMEM;

	/* Buffers can outlive the driver's hold on the device. */
	return drmm_add_action_or_reset(&adla->drm, adla_mmu_fini,
					adla->pt_pool);
}
