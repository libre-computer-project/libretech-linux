/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Data the MediaTek DP transmitter (drivers/gpu/drm/mediatek/mtk_dp.c) passes
 * to the eDP PHY it registers (drivers/phy/mediatek/phy-mtk-edp.c).
 */
#ifndef __SOC_MEDIATEK_MTK_EDP_PHY_H
#define __SOC_MEDIATEK_MTK_EDP_PHY_H

struct regmap;

/* eDP transmitter generation, mtk_dp_data.edp_ver */
enum {
	MTK_EDP_SOC_TYPE_NONE = 0,
	MTK_EDP_SOC_TYPE_MT8196,
	MTK_EDP_SOC_TYPE_MT8189,
};

/**
 * struct mtk_edp_phy_data - platform data of the "mediatek-edp-phy" device
 * @phy_regs: regmap of the eDP PHY register region
 * @edp_ver: MTK_EDP_SOC_TYPE_*
 */
struct mtk_edp_phy_data {
	struct regmap *phy_regs;
	u32 edp_ver;
};

#endif /* __SOC_MEDIATEK_MTK_EDP_PHY_H */
