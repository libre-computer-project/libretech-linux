// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU-agnostic ARM page table allocator.
 *
 * Copyright (C) 2014 ARM Limited
 *
 * Author: Will Deacon <will.deacon@arm.com>
 */

#define pr_fmt(fmt)	"arm-lpae io-pgtable: " fmt

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/io-pgtable.h>
#include <linux/kernel.h>

#include "io-pgtable-arm.h"

static struct io_pgtable_cfg *cfg_cookie;

static void dummy_tlb_flush_all(void *cookie)
{
	WARN_ON(cookie != cfg_cookie);
}

static void dummy_tlb_flush(unsigned long iova, size_t size,
			    size_t granule, void *cookie)
{
	WARN_ON(cookie != cfg_cookie);
	WARN_ON(!(size & cfg_cookie->pgsize_bitmap));
}

static void dummy_tlb_add_page(struct iommu_iotlb_gather *gather,
			       unsigned long iova, size_t granule,
			       void *cookie)
{
	dummy_tlb_flush(iova, granule, granule, cookie);
}

static const struct iommu_flush_ops dummy_tlb_ops = {
	.tlb_flush_all	= dummy_tlb_flush_all,
	.tlb_flush_walk	= dummy_tlb_flush,
	.tlb_add_page	= dummy_tlb_add_page,
};

#define __FAIL(test, i) ({							\
		KUNIT_FAIL(test, "test failed for fmt idx %d\n", (i));		\
		-EFAULT;							\
})

static int arm_lpae_run_tests(struct kunit *test, struct io_pgtable_cfg *cfg)
{
	static const enum io_pgtable_fmt fmts[] = {
		ARM_64_LPAE_S1,
		ARM_64_LPAE_S2,
	};

	int i, j;
	unsigned long iova;
	size_t size, mapped;
	struct io_pgtable_ops *ops;

	for (i = 0; i < ARRAY_SIZE(fmts); ++i) {
		cfg_cookie = cfg;
		ops = alloc_io_pgtable_ops(fmts[i], cfg, cfg);
		if (!ops) {
			kunit_err(test, "failed to allocate io pgtable ops\n");
			return -ENOMEM;
		}

		/*
		 * Initial sanity checks.
		 * Empty page tables shouldn't provide any translations.
		 */
		if (ops->iova_to_phys(ops, 42))
			return __FAIL(test, i);

		if (ops->iova_to_phys(ops, SZ_1G + 42))
			return __FAIL(test, i);

		if (ops->iova_to_phys(ops, SZ_2G + 42))
			return __FAIL(test, i);

		/*
		 * Distinct mappings of different granule sizes.
		 */
		iova = 0;
		for_each_set_bit(j, &cfg->pgsize_bitmap, BITS_PER_LONG) {
			size = 1UL << j;

			if (ops->map_pages(ops, iova, iova, size, 1,
					   IOMMU_READ | IOMMU_WRITE |
					   IOMMU_NOEXEC | IOMMU_CACHE,
					   GFP_KERNEL, &mapped))
				return __FAIL(test, i);

			/* Overlapping mappings */
			if (!ops->map_pages(ops, iova, iova + size, size, 1,
					    IOMMU_READ | IOMMU_NOEXEC,
					    GFP_KERNEL, &mapped))
				return __FAIL(test, i);

			if (ops->iova_to_phys(ops, iova + 42) != (iova + 42))
				return __FAIL(test, i);

			iova += SZ_1G;
		}

		/* Full unmap */
		iova = 0;
		for_each_set_bit(j, &cfg->pgsize_bitmap, BITS_PER_LONG) {
			size = 1UL << j;

			if (ops->unmap_pages(ops, iova, size, 1, NULL) != size)
				return __FAIL(test, i);

			if (ops->iova_to_phys(ops, iova + 42))
				return __FAIL(test, i);

			/* Remap full block */
			if (ops->map_pages(ops, iova, iova, size, 1,
					   IOMMU_WRITE, GFP_KERNEL, &mapped))
				return __FAIL(test, i);

			if (ops->iova_to_phys(ops, iova + 42) != (iova + 42))
				return __FAIL(test, i);

			iova += SZ_1G;
		}

		/*
		 * Map/unmap the last largest supported page of the IAS, this can
		 * trigger corner cases in the concatednated page tables.
		 */
		mapped = 0;
		size = 1UL << __fls(cfg->pgsize_bitmap);
		iova = (1UL << cfg->ias) - size;
		if (ops->map_pages(ops, iova, iova, size, 1,
				   IOMMU_READ | IOMMU_WRITE |
				   IOMMU_NOEXEC | IOMMU_CACHE,
				   GFP_KERNEL, &mapped))
			return __FAIL(test, i);
		if (mapped != size)
			return __FAIL(test, i);
		if (ops->unmap_pages(ops, iova, size, 1, NULL) != size)
			return __FAIL(test, i);

		free_io_pgtable_ops(ops);
	}

	return 0;
}

static void arm_lpae_do_selftests(struct kunit *test)
{
	static const unsigned long pgsize[] = {
		SZ_4K | SZ_2M | SZ_1G,
		SZ_16K | SZ_32M,
		SZ_64K | SZ_512M,
	};

	static const unsigned int address_size[] = {
		32, 36, 40, 42, 44, 48,
	};

	int i, j, k, pass = 0, fail = 0;
	struct device *dev;
	struct io_pgtable_cfg cfg = {
		.tlb = &dummy_tlb_ops,
		.coherent_walk = true,
		.quirks = IO_PGTABLE_QUIRK_NO_WARN,
	};

	dev = kunit_device_register(test, "io-pgtable-test");
	KUNIT_EXPECT_NOT_ERR_OR_NULL(test, dev);
	if (IS_ERR_OR_NULL(dev))
		return;

	cfg.iommu_dev = dev;

	for (i = 0; i < ARRAY_SIZE(pgsize); ++i) {
		for (j = 0; j < ARRAY_SIZE(address_size); ++j) {
			/* Don't use ias > oas as it is not valid for stage-2. */
			for (k = 0; k <= j; ++k) {
				cfg.pgsize_bitmap = pgsize[i];
				cfg.ias = address_size[k];
				cfg.oas = address_size[j];
				kunit_info(test, "pgsize_bitmap 0x%08lx, IAS %u OAS %u\n",
					   pgsize[i], cfg.ias, cfg.oas);
				if (arm_lpae_run_tests(test, &cfg))
					fail++;
				else
					pass++;
			}
		}
	}

	kunit_info(test, "completed with %d PASS %d FAIL\n", pass, fail);
}

#define PTE_SH_MASK		GENMASK_ULL(9, 8)
#define PTE_SH_OS		(2ULL << 8)
#define PTE_SH_IS		(3ULL << 8)

/* The entry that maps @size at address 0 with @prot */
static u64 arm_lpae_leaf(struct kunit *test, struct io_pgtable_ops *ops,
			 size_t size, int prot)
{
	struct arm_lpae_io_pgtable_walk_data wd = {};
	size_t mapped = 0;

	KUNIT_ASSERT_EQ(test, 0, ops->map_pages(ops, 0, SZ_1G, size, 1, prot,
						GFP_KERNEL, &mapped));
	KUNIT_ASSERT_EQ(test, 0, ops->pgtable_walk(ops, 0, &wd));
	KUNIT_ASSERT_EQ(test, size, ops->unmap_pages(ops, 0, size, 1, NULL));

	return wd.ptes[size == SZ_4K ? 3 : 2];
}

/*
 * IOMMU_DEVONLY takes a Mali mapping from the Outer to the Inner shareable
 * domain and changes nothing else. All other formats ignore it.
 */
static void arm_lpae_test_devonly(struct kunit *test)
{
	static const enum io_pgtable_fmt fmts[] = {
		ARM_MALI_LPAE, ARM_64_LPAE_S1, ARM_64_LPAE_S2,
	};
	static const size_t sizes[] = { SZ_4K, SZ_2M };
	static const int more[] = { 0, IOMMU_NOEXEC };
	struct device *dev = kunit_device_register(test, "io-pgtable-devonly");
	int i, j, k;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	for (i = 0; i < ARRAY_SIZE(fmts); i++) {
		struct io_pgtable_cfg cfg = {
			.pgsize_bitmap = SZ_4K | SZ_2M,
			.ias = 40,
			.oas = 40,
			.coherent_walk = true,
			.tlb = &dummy_tlb_ops,
			.iommu_dev = dev,
		};
		struct io_pgtable_ops *ops;

		cfg_cookie = &cfg;
		ops = alloc_io_pgtable_ops(fmts[i], &cfg, &cfg);
		KUNIT_ASSERT_NOT_NULL(test, ops);

		for (j = 0; j < ARRAY_SIZE(sizes); j++) {
			for (k = 0; k < ARRAY_SIZE(more); k++) {
				int prot = IOMMU_READ | IOMMU_WRITE |
					   IOMMU_CACHE | more[k];
				u64 was = arm_lpae_leaf(test, ops, sizes[j], prot);
				u64 now = arm_lpae_leaf(test, ops, sizes[j],
							prot | IOMMU_DEVONLY);

				KUNIT_EXPECT_EQ(test, was & PTE_SH_MASK,
						fmts[i] == ARM_MALI_LPAE ?
						PTE_SH_OS : PTE_SH_IS);
				KUNIT_EXPECT_EQ(test, now & PTE_SH_MASK, PTE_SH_IS);
				KUNIT_EXPECT_EQ(test, now & ~PTE_SH_MASK,
						was & ~PTE_SH_MASK);
			}
		}

		free_io_pgtable_ops(ops);
	}
}

static struct kunit_case io_pgtable_arm_test_cases[] = {
	KUNIT_CASE(arm_lpae_do_selftests),
	KUNIT_CASE(arm_lpae_test_devonly),
	{},
};

static struct kunit_suite io_pgtable_arm_test = {
	.name = "io-pgtable-arm-test",
	.test_cases = io_pgtable_arm_test_cases,
};

kunit_test_suite(io_pgtable_arm_test);

MODULE_DESCRIPTION("io-pgtable-arm library kunit tests");
MODULE_LICENSE("GPL");
