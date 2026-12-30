/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __SOC_ROCKCHIP_IOMMU_H__
#define __SOC_ROCKCHIP_IOMMU_H__

#include <linux/types.h>

struct device;

#ifdef CONFIG_ROCKCHIP_IOMMU
bool rockchip_iommu_bypassed(struct device *dev);
#else
static inline bool rockchip_iommu_bypassed(struct device *dev)
{
	return false;
}
#endif

#endif /* __SOC_ROCKCHIP_IOMMU_H__ */
