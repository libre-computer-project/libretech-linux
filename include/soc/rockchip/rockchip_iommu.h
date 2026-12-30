/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __SOC_ROCKCHIP_IOMMU_H__
#define __SOC_ROCKCHIP_IOMMU_H__

struct device;

#ifdef CONFIG_ROCKCHIP_IOMMU
int rockchip_iommu_restore(struct device *dev);
bool rockchip_iommu_bypassed(struct device *dev);
void rockchip_iommu_hold(struct device *dev);
void rockchip_iommu_release(struct device *dev);
#else
static inline int rockchip_iommu_restore(struct device *dev)
{
	return 0;
}

static inline bool rockchip_iommu_bypassed(struct device *dev)
{
	return false;
}

static inline void rockchip_iommu_hold(struct device *dev)
{
}

static inline void rockchip_iommu_release(struct device *dev)
{
}
#endif

#endif /* __SOC_ROCKCHIP_IOMMU_H__ */
