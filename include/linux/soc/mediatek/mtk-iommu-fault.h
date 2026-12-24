/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek IOMMU per-(larb, port) fault listener API for DMA-API domains.
 *
 * iommu_set_fault_handler() is rejected/WARNs on IOMMU_DOMAIN_DMA domains;
 * mtk_iommu_isr() already decodes (larb, port) from REG_MMU*_INT_ID and
 * notifies registered listeners matching that master in hard IRQ context.
 */
#ifndef __LINUX_SOC_MEDIATEK_IOMMU_FAULT_H__
#define __LINUX_SOC_MEDIATEK_IOMMU_FAULT_H__

#include <linux/list.h>
#include <linux/types.h>

struct mtk_iommu_fault_info {
	u64 iova;
	u64 pa;
	u32 int_state;
	unsigned int larb;
	unsigned int port;
	bool write;
	bool layer;
};

typedef void (*mtk_iommu_fault_fn)(const struct mtk_iommu_fault_info *info,
				   void *data);

struct mtk_iommu_fault_listener {
	struct list_head node;
	unsigned int larb;
	u32 port_mask;		/* BIT(port) mask; 0 matches any port on larb */
	mtk_iommu_fault_fn fn;
	void *data;
};

#if IS_ENABLED(CONFIG_MTK_IOMMU)
int mtk_iommu_register_fault_listener(struct mtk_iommu_fault_listener *l);
void mtk_iommu_unregister_fault_listener(struct mtk_iommu_fault_listener *l);
#else
static inline int
mtk_iommu_register_fault_listener(struct mtk_iommu_fault_listener *l)
{
	return 0;
}

static inline void
mtk_iommu_unregister_fault_listener(struct mtk_iommu_fault_listener *l)
{
}
#endif

#endif /* __LINUX_SOC_MEDIATEK_IOMMU_FAULT_H__ */
