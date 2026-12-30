// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014 MediaTek Inc.
 * Author: James Liao <jamesjj.liao@mediatek.com>
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>
#include <linux/soc/mediatek/mtk-mmsys.h>

#include "mtk-mmsys.h"
#include "mt8167-mmsys.h"
#include "mt8173-mmsys.h"
#include "mt8183-mmsys.h"
#include "mt8186-mmsys.h"
#include "mt8188-mmsys.h"
#include "mt8189-mmsys.h"
#include "mt8192-mmsys.h"
#include "mt8195-mmsys.h"
#include "mt8196-mmsys.h"
#include "mt8365-mmsys.h"

#define MMSYS_SW_RESET_PER_REG 32

static const struct mtk_mmsys_driver_data mt2701_mmsys_driver_data = {
	.clk_driver = "clk-mt2701-mm",
	.routes = mmsys_default_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_default_routing_table),
};

static const struct mtk_mmsys_driver_data mt2712_mmsys_driver_data = {
	.clk_driver = "clk-mt2712-mm",
	.routes = mmsys_default_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_default_routing_table),
};

static const struct mtk_mmsys_driver_data mt6779_mmsys_driver_data = {
	.clk_driver = "clk-mt6779-mm",
};

static const struct mtk_mmsys_driver_data mt6795_mmsys_driver_data = {
	.clk_driver = "clk-mt6795-mm",
	.routes = mt8173_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8173_mmsys_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 64,
};

static const struct mtk_mmsys_driver_data mt6797_mmsys_driver_data = {
	.clk_driver = "clk-mt6797-mm",
};

static const struct mtk_mmsys_driver_data mt8167_mmsys_driver_data = {
	.clk_driver = "clk-mt8167-mm",
	.routes = mt8167_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8167_mmsys_routing_table),
};

static const struct mtk_mmsys_driver_data mt8173_mmsys_driver_data = {
	.clk_driver = "clk-mt8173-mm",
	.routes = mt8173_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8173_mmsys_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 64,
};

static const struct mtk_mmsys_driver_data mt8183_mmsys_driver_data = {
	.clk_driver = "clk-mt8183-mm",
	.routes = mmsys_mt8183_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8183_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 32,
	.mdp_isp_ctrl[ISP_CTRL_CAM1] = mmsys_mt8183_mdp_isp_ctrl_table1,
	.mdp_isp_ctrl[ISP_CTRL_CAM2] = mmsys_mt8183_mdp_isp_ctrl_table2,
};

static const struct mtk_mmsys_driver_data mt8186_mmsys_driver_data = {
	.clk_driver = "clk-mt8186-mm",
	.routes = mmsys_mt8186_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8186_routing_table),
	.sw0_rst_offset = MT8186_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8188_vdosys0_driver_data = {
	.clk_driver = "clk-mt8188-vdo0",
	.routes = mmsys_mt8188_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8188_routing_table),
	.sw0_rst_offset = MT8188_VDO0_SW0_RST_B,
	.rst_tb = mmsys_mt8188_vdo0_rst_tb,
	.num_resets = ARRAY_SIZE(mmsys_mt8188_vdo0_rst_tb),
	.cross_sys_cfg_wd = mmsys_mt8188_vdo0_cross_sys_cfg_wd,
	.num_cross_sys_cfg_wd = ARRAY_SIZE(mmsys_mt8188_vdo0_cross_sys_cfg_wd),
	.cross_sys_clk = mmsys_mt8188_vdo0_cross_sys_clk,
	.num_cross_sys_clk = ARRAY_SIZE(mmsys_mt8188_vdo0_cross_sys_clk),
	.cross_sys_link_rst = mmsys_mt8188_vdo0_cross_sys_link_rst,
	.num_cross_sys_link_rst = ARRAY_SIZE(mmsys_mt8188_vdo0_cross_sys_link_rst),
};

static const struct mtk_mmsys_driver_data mt8188_vdosys1_driver_data = {
	.clk_driver = "clk-mt8188-vdo1",
	.routes = mmsys_mt8188_vdo1_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8188_vdo1_routing_table),
	.sw0_rst_offset = MT8188_VDO1_SW0_RST_B,
	.rst_tb = mmsys_mt8188_vdo1_rst_tb,
	.num_resets = ARRAY_SIZE(mmsys_mt8188_vdo1_rst_tb),
	.vsync_len = 1,
	.main_sys_cfg_wd = mmsys_mt8188_vdo1_main_sys_cfg_wd,
	.num_main_sys_cfg_wd = ARRAY_SIZE(mmsys_mt8188_vdo1_main_sys_cfg_wd),
	.main_sys_clk = mmsys_mt8188_vdo1_main_sys_clk,
	.num_main_sys_clk = ARRAY_SIZE(mmsys_mt8188_vdo1_main_sys_clk),
	.main_sys_link_rst = mmsys_mt8188_vdo1_main_sys_link_rst,
	.num_main_sys_link_rst = ARRAY_SIZE(mmsys_mt8188_vdo1_main_sys_link_rst),
};

/*
 * The MT8189 display clocks are a separate "mediatek,mt8189-dispsys" provider
 * inside the mmsys register block, so mmsys spawns no clock driver.
 */
static const struct mtk_mmsys_driver_data mt8189_mmsys_driver_data = {
	.routes = mmsys_mt8189_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8189_routing_table),
	.sw0_rst_offset = MT8189_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8188_vppsys0_driver_data = {
	.clk_driver = "clk-mt8188-vpp0",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8188_vppsys1_driver_data = {
	.clk_driver = "clk-mt8188-vpp1",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8192_mmsys_driver_data = {
	.clk_driver = "clk-mt8192-mm",
	.routes = mmsys_mt8192_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8192_routing_table),
	.sw0_rst_offset = MT8186_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8195_vdosys0_driver_data = {
	.clk_driver = "clk-mt8195-vdo0",
	.routes = mmsys_mt8195_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8195_routing_table),
};

static const struct mtk_mmsys_driver_data mt8195_vdosys1_driver_data = {
	.clk_driver = "clk-mt8195-vdo1",
	.routes = mmsys_mt8195_vdo1_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8195_vdo1_routing_table),
	.sw0_rst_offset = MT8195_VDO1_SW0_RST_B,
	.num_resets = 64,
};

static const struct mtk_mmsys_driver_data mt8195_vppsys0_driver_data = {
	.clk_driver = "clk-mt8195-vpp0",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8195_vppsys1_driver_data = {
	.clk_driver = "clk-mt8195-vpp1",
	.is_vppsys = true,
};

/*
 * MT8196: one display path spans three mmsys (OVLSYS0 -> DISPSYS0 ->
 * DISPSYS1), joined by async relays the mmsys clocks and sizes. OVLSYS0
 * also routes the display interrupts through VDISP_AO.
 */
static const struct mtk_mmsys_driver_data mt8196_dispsys0_driver_data = {
	.clk_driver = "clk-mt8196-disp0",
	.routes = mmsys_mt8196_disp0_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8196_disp0_routing_table),
	.async_info = mmsys_mt8196_disp0_async_comp_table,
	.num_async_info = ARRAY_SIZE(mmsys_mt8196_disp0_async_comp_table),
	.def_config = mmsys_mt8196_disp0_default_table,
	.num_def_config = ARRAY_SIZE(mmsys_mt8196_disp0_default_table),
	.path_config = mmsys_mt8196_disp0_path_table,
	.num_path_config = ARRAY_SIZE(mmsys_mt8196_disp0_path_table),
	.num_top_clk = 1,
};

static const struct mtk_mmsys_driver_data mt8196_dispsys1_driver_data = {
	.clk_driver = "clk-mt8196-disp1",
	.routes = mmsys_mt8196_disp1_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8196_disp1_routing_table),
	.async_info = mmsys_mt8196_disp1_async_comp_table,
	.num_async_info = ARRAY_SIZE(mmsys_mt8196_disp1_async_comp_table),
	.def_config = mmsys_mt8196_disp1_default_table,
	.num_def_config = ARRAY_SIZE(mmsys_mt8196_disp1_default_table),
	.path_config = mmsys_mt8196_disp1_path_table,
	.num_path_config = ARRAY_SIZE(mmsys_mt8196_disp1_path_table),
	.num_top_clk = 1,
};

static const struct mtk_mmsys_driver_data mt8196_ovlsys0_driver_data = {
	.clk_driver = "clk-mt8196-ovl0",
	.routes = mmsys_mt8196_ovl0_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8196_ovl0_routing_table),
	.async_info = mmsys_mt8196_ovl0_async_comp_table,
	.num_async_info = ARRAY_SIZE(mmsys_mt8196_ovl0_async_comp_table),
	.def_config = mmsys_mt8196_ovl0_default_table,
	.num_def_config = ARRAY_SIZE(mmsys_mt8196_ovl0_default_table),
	.vdisp_ao_config = mmsys_mt8196_vdisp_ao_default_table,
	.num_vdisp_ao_config = ARRAY_SIZE(mmsys_mt8196_vdisp_ao_default_table),
	.path_config = mmsys_mt8196_ovl0_path_table,
	.num_path_config = ARRAY_SIZE(mmsys_mt8196_ovl0_path_table),
};

static const struct mtk_mmsys_driver_data mt8365_mmsys_driver_data = {
	.clk_driver = "clk-mt8365-mm",
	.routes = mt8365_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8365_mmsys_routing_table),
};

struct mtk_mmsys {
	void __iomem *regs;
	const struct mtk_mmsys_driver_data *data;
	struct platform_device *clks_pdev;
	struct platform_device *drm_pdev;
	spinlock_t lock; /* protects mmsys_sw_rst_b reg */
	struct reset_controller_dev rcdev;
	struct cmdq_client_reg cmdq_base;
	/* held async gates of a path between two mmsys, see below */
	struct clk *xsys_clk[MTK_MMSYS_XSYS_CLK_MAX];
	unsigned int num_xsys_clk;
	struct device *dev;
	/* taken on first use: the providers are the clock driver mmsys spawns */
	struct clk **top_clk;
	struct clk **async_clk;
	/*
	 * Display paths running through this mmsys (MT8196 main and ext),
	 * counted by mtk_mmsys_top_clk_enable/_disable(). The defaults are
	 * written once, by the first path to start after the mmsys was idle.
	 */
	struct mutex path_lock;
	unsigned int path_users;
	bool def_written;
};

static void mtk_mmsys_update_bits(struct mtk_mmsys *mmsys, u32 offset, u32 mask, u32 val,
				  struct cmdq_pkt *cmdq_pkt)
{
	int ret;
	u32 tmp;

	if (mmsys->cmdq_base.size && cmdq_pkt) {
		ret = mmsys->cmdq_base.pkt_write_mask(cmdq_pkt,
						      mmsys->cmdq_base.subsys,
						      mmsys->cmdq_base.pa_base,
						      mmsys->cmdq_base.offset + offset,
						      val, mask);
		if (ret)
			pr_debug("CMDQ unavailable: using CPU write\n");
		else
			return;
	}
	tmp = readl_relaxed(mmsys->regs + offset);
	tmp = (tmp & ~mask) | (val & mask);
	writel_relaxed(tmp, mmsys->regs + offset);
}

void mtk_mmsys_ddp_connect(struct device *dev,
			   enum mtk_ddp_comp_id cur,
			   enum mtk_ddp_comp_id next)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_routes *routes = mmsys->data->routes;
	int i;

	for (i = 0; i < mmsys->data->num_routes; i++)
		if (cur == routes[i].from_comp && next == routes[i].to_comp)
			mtk_mmsys_update_bits(mmsys, routes[i].addr, routes[i].mask,
					      routes[i].val, NULL);

	if (mmsys->data->vsync_len)
		mtk_mmsys_update_bits(mmsys, MT8188_VDO1_MIXER_VSYNC_LEN, GENMASK(31, 0),
				      mmsys->data->vsync_len, NULL);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_connect);

void mtk_mmsys_ddp_disconnect(struct device *dev,
			      enum mtk_ddp_comp_id cur,
			      enum mtk_ddp_comp_id next)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_routes *routes = mmsys->data->routes;
	int i;

	for (i = 0; i < mmsys->data->num_routes; i++)
		if (cur == routes[i].from_comp && next == routes[i].to_comp)
			mtk_mmsys_update_bits(mmsys, routes[i].addr, routes[i].mask, 0, NULL);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_disconnect);

void mtk_mmsys_merge_async_config(struct device *dev, int idx, int width, int height,
				  struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_MERGE0_ASYNC_CFG_WD + 0x10 * idx,
			      ~0, height << 16 | width, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_merge_async_config);

void mtk_mmsys_hdr_config(struct device *dev, int be_width, int be_height,
			  struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_HDRBE_ASYNC_CFG_WD, ~0,
			      be_height << 16 | be_width, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_hdr_config);

/*
 * The frame size of a path from @main_dev's mmsys into @cross_dev's: each
 * side's relay must hold it, or the link stops or splits the frame.
 */
void mtk_mmsys_cross_sys_config(struct device *main_dev, struct device *cross_dev,
				int width, int height, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_mmsys *main_sys = dev_get_drvdata(main_dev);
	struct mtk_mmsys *cross_sys = dev_get_drvdata(cross_dev);
	u32 size = height << 16 | width;
	int i;

	for (i = 0; i < main_sys->data->num_main_sys_cfg_wd; i++)
		mtk_mmsys_update_bits(main_sys, main_sys->data->main_sys_cfg_wd[i],
				      ~0, size, cmdq_pkt);
	for (i = 0; i < cross_sys->data->num_cross_sys_cfg_wd; i++)
		mtk_mmsys_update_bits(cross_sys, cross_sys->data->cross_sys_cfg_wd[i],
				      ~0, size, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_cross_sys_config);

static void mtk_mmsys_xsys_clk_put(struct mtk_mmsys *mmsys)
{
	while (mmsys->num_xsys_clk) {
		struct clk *clk = mmsys->xsys_clk[--mmsys->num_xsys_clk];

		clk_disable_unprepare(clk);
		clk_put(clk);
	}
}

static int mtk_mmsys_xsys_clk_get(struct device *dev, const u8 *ids,
				  unsigned int num)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	struct of_phandle_args spec = {
		.np = dev->of_node,
		.args_count = 1,
	};
	struct clk *clk;
	unsigned int i;
	int ret;

	if (mmsys->num_xsys_clk)
		return -EBUSY;
	if (num > MTK_MMSYS_XSYS_CLK_MAX)
		return -EINVAL;
	for (i = 0; i < num; i++) {
		spec.args[0] = ids[i];
		clk = of_clk_get_from_provider(&spec);
		if (IS_ERR(clk)) {
			ret = PTR_ERR(clk);
			goto err;
		}
		ret = clk_prepare_enable(clk);
		if (ret) {
			clk_put(clk);
			goto err;
		}
		mmsys->xsys_clk[mmsys->num_xsys_clk++] = clk;
	}
	return 0;
err:
	mtk_mmsys_xsys_clk_put(mmsys);
	return ret;
}

/*
 * Ungate the async relay of a path from @main_dev's mmsys into @cross_dev's,
 * on both sides. A closed gate stops the path at the relay with no error.
 */
int mtk_mmsys_cross_sys_clk_enable(struct device *main_dev, struct device *cross_dev)
{
	struct mtk_mmsys *main_sys = dev_get_drvdata(main_dev);
	struct mtk_mmsys *cross_sys = dev_get_drvdata(cross_dev);
	int ret;

	ret = mtk_mmsys_xsys_clk_get(main_dev, main_sys->data->main_sys_clk,
				     main_sys->data->num_main_sys_clk);
	if (ret)
		return ret;
	ret = mtk_mmsys_xsys_clk_get(cross_dev, cross_sys->data->cross_sys_clk,
				     cross_sys->data->num_cross_sys_clk);
	if (ret)
		mtk_mmsys_xsys_clk_put(main_sys);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_mmsys_cross_sys_clk_enable);

void mtk_mmsys_cross_sys_clk_disable(struct device *main_dev, struct device *cross_dev)
{
	mtk_mmsys_xsys_clk_put(dev_get_drvdata(cross_dev));
	mtk_mmsys_xsys_clk_put(dev_get_drvdata(main_dev));
}
EXPORT_SYMBOL_GPL(mtk_mmsys_cross_sys_clk_disable);

void mtk_mmsys_mixer_in_config(struct device *dev, int idx, bool alpha_sel, u16 alpha,
			       u8 mode, u32 biwidth, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_MIXER_IN1_ALPHA + (idx - 1) * 4, ~0,
			      alpha << 16 | alpha, cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_HDR_TOP_CFG, BIT(15 + idx), 0, cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_HDR_TOP_CFG, BIT(19 + idx),
			      alpha_sel << (19 + idx), cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_MIXER_IN1_PAD + (idx - 1) * 4,
			      GENMASK(31, 16) | GENMASK(1, 0), biwidth << 16 | mode, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_mixer_in_config);

void mtk_mmsys_mixer_in_channel_swap(struct device *dev, int idx, bool channel_swap,
				     struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_MIXER_IN1_PAD + (idx - 1) * 4,
			      BIT(4), channel_swap << 4, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_mixer_in_channel_swap);

void mtk_mmsys_ddp_dpi_fmt_config(struct device *dev, u32 val)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	switch (val) {
	case MTK_DPI_RGB888_SDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB888_SDR_CON, NULL);
		break;
	case MTK_DPI_RGB565_SDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB565_SDR_CON, NULL);
		break;
	case MTK_DPI_RGB565_DDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB565_DDR_CON, NULL);
		break;
	case MTK_DPI_RGB888_DDR_CON:
	default:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB888_DDR_CON, NULL);
		break;
	}
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_dpi_fmt_config);

void mtk_mmsys_vpp_rsz_merge_config(struct device *dev, u32 id, bool enable,
				    struct cmdq_pkt *cmdq_pkt)
{
	u32 reg;

	/*
	 * @id is the MERGE the RSZ feeds, identified by its id within the MERGE
	 * type (0 = the one on SVPP2, 1 = the one on SVPP3), which is the same on
	 * every SoC that has these switches. It is NOT the RSZ's own alias: MT8195
	 * numbers RSZ2/RSZ3 2/3 while MT8188 numbers the same two instances 1/2.
	 */
	switch (id) {
	case 0:
		reg = MT8195_SVPP2_BUF_BF_RSZ_SWITCH;
		break;
	case 1:
		reg = MT8195_SVPP3_BUF_BF_RSZ_SWITCH;
		break;
	default:
		dev_err(dev, "Invalid id %d\n", id);
		return;
	}

	mtk_mmsys_update_bits(dev_get_drvdata(dev), reg, ~0, enable, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_vpp_rsz_merge_config);

void mtk_mmsys_vpp_rsz_dcm_config(struct device *dev, bool enable,
				  struct cmdq_pkt *cmdq_pkt)
{
	u32 client;

	client = MT8195_SVPP1_MDP_RSZ;
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_1ST_DIS0, client,
			      ((enable) ? client : 0), cmdq_pkt);
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_2ND_DIS0, client,
			      ((enable) ? client : 0), cmdq_pkt);

	client = MT8195_SVPP2_MDP_RSZ | MT8195_SVPP3_MDP_RSZ;
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_1ST_DIS1, client,
			      ((enable) ? client : 0), cmdq_pkt);
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_2ND_DIS1, client,
			      ((enable) ? client : 0), cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_vpp_rsz_dcm_config);

static void mtk_mmsys_link_rst_set(struct mtk_mmsys *mmsys,
				   const struct mtk_mmsys_link_rst *rst,
				   unsigned int num, bool assert)
{
	unsigned int i;
	u32 val;

	for (i = 0; i < num; i++) {
		val = readl(mmsys->regs + rst[i].reg);
		if (assert == rst[i].active_high)
			val |= BIT(rst[i].bit);
		else
			val &= ~BIT(rst[i].bit);
		writel(val, mmsys->regs + rst[i].reg);
	}
}

/*
 * Reset the modules of the path from @main_dev into @cross_dev, which must be
 * closed with its clocks on. Without it the link keeps what it held at the
 * last close, and an open runs either at its skew or with none, depending on
 * history; after it every open settles at the skew.
 */
void mtk_mmsys_cross_sys_link_reset(struct device *main_dev,
				    struct device *cross_dev)
{
	struct mtk_mmsys *main_sys = dev_get_drvdata(main_dev);
	struct mtk_mmsys *cross_sys = dev_get_drvdata(cross_dev);
	unsigned long flags;

	spin_lock_irqsave(&main_sys->lock, flags);
	mtk_mmsys_link_rst_set(main_sys, main_sys->data->main_sys_link_rst,
			       main_sys->data->num_main_sys_link_rst, true);
	spin_unlock_irqrestore(&main_sys->lock, flags);
	spin_lock_irqsave(&cross_sys->lock, flags);
	mtk_mmsys_link_rst_set(cross_sys, cross_sys->data->cross_sys_link_rst,
			       cross_sys->data->num_cross_sys_link_rst, true);
	udelay(2);
	mtk_mmsys_link_rst_set(cross_sys, cross_sys->data->cross_sys_link_rst,
			       cross_sys->data->num_cross_sys_link_rst, false);
	spin_unlock_irqrestore(&cross_sys->lock, flags);
	spin_lock_irqsave(&main_sys->lock, flags);
	mtk_mmsys_link_rst_set(main_sys, main_sys->data->main_sys_link_rst,
			       main_sys->data->num_main_sys_link_rst, false);
	spin_unlock_irqrestore(&main_sys->lock, flags);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_cross_sys_link_reset);

void mtk_mmsys_mdp_isp_ctrl(struct device *dev, struct cmdq_pkt *cmdq_pkt,
			    enum mtk_isp_ctrl idx)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const unsigned int *isp_ctrl;
	u32 ofst;

	if (idx >= ISP_CTRL_MAX) {
		dev_err(dev, "Invalid idx %d\n", idx);
		return;
	}

	isp_ctrl = mmsys->data->mdp_isp_ctrl[idx];

	/* Reset MDP_DL_ASYNC_TX */
	ofst = isp_ctrl[ISP_REG_MMSYS_SW0_RST_B];
	mtk_mmsys_update_bits(mmsys, ofst, isp_ctrl[ISP_BIT_MDP_DL_ASYNC_TX],
			      0x0, cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, ofst, isp_ctrl[ISP_BIT_MDP_DL_ASYNC_TX],
			      isp_ctrl[ISP_BIT_MDP_DL_ASYNC_TX], cmdq_pkt);

	/* Reset MDP_DL_ASYNC_RX */
	ofst = isp_ctrl[ISP_REG_MMSYS_SW1_RST_B];
	mtk_mmsys_update_bits(mmsys, ofst, isp_ctrl[ISP_BIT_MDP_DL_ASYNC_RX],
			      0x0, cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, ofst, isp_ctrl[ISP_BIT_MDP_DL_ASYNC_RX],
			      isp_ctrl[ISP_BIT_MDP_DL_ASYNC_RX], cmdq_pkt);

	/* Enable sof mode */
	ofst = isp_ctrl[ISP_REG_ISP_RELAY_CFG_WD];
	mtk_mmsys_update_bits(mmsys, ofst, isp_ctrl[ISP_BIT_NO_SOF_MODE],
			      0x0, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_mdp_isp_ctrl);

void mtk_mmsys_mdp_camin_ctrl(struct device *dev, struct cmdq_pkt *cmdq_pkt,
			      enum mtk_isp_ctrl idx, u32 camin_w, u32 camin_h)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const unsigned int *isp_ctrl;
	u32 ofst;

	if (idx >= ISP_CTRL_MAX) {
		dev_err(dev, "Invalid idx %d\n", idx);
		return;
	}

	isp_ctrl = mmsys->data->mdp_isp_ctrl[idx];

	/* Config for direct link */

	ofst = isp_ctrl[ISP_REG_MDP_ASYNC_CFG_WD];
	mtk_mmsys_update_bits(mmsys, ofst, 0x3FFF3FFF,
			      (camin_h << 16) + camin_w, cmdq_pkt);

	ofst = isp_ctrl[ISP_REG_ISP_RELAY_CFG_WD];
	mtk_mmsys_update_bits(mmsys, ofst, 0x3FFF3FFF,
			      (camin_h << 16) + camin_w, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_mdp_camin_ctrl);
static void mtk_mmsys_clk_put(void *data)
{
	clk_put(data);
}

/*
 * Get the @num clocks of the @name child node. Called on first use, not at
 * probe: the clock provider is the clock driver mmsys itself spawns.
 */
static struct clk **mtk_mmsys_get_child_clks(struct mtk_mmsys *mmsys,
					      const char *name, unsigned int num)
{
	struct device_node *node;
	struct clk **clks;
	unsigned int i;

	node = of_get_child_by_name(mmsys->dev->of_node, name);
	if (!node) {
		dev_err(mmsys->dev, "no \"%s\" clock node\n", name);
		return ERR_PTR(-EINVAL);
	}

	clks = devm_kcalloc(mmsys->dev, num, sizeof(*clks), GFP_KERNEL);
	if (!clks) {
		of_node_put(node);
		return ERR_PTR(-ENOMEM);
	}

	for (i = 0; i < num; i++) {
		clks[i] = of_clk_get(node, i);
		if (IS_ERR(clks[i]) ||
		    devm_add_action_or_reset(mmsys->dev, mtk_mmsys_clk_put, clks[i])) {
			struct clk *err = IS_ERR(clks[i]) ? clks[i] : ERR_PTR(-ENOMEM);

			dev_err(mmsys->dev, "\"%s\" clock %u: %pe\n", name, i, err);
			of_node_put(node);
			devm_kfree(mmsys->dev, clks);
			return ERR_CAST(err);
		}
	}

	of_node_put(node);
	return clks;
}

static void mtk_mmsys_path_get(struct mtk_mmsys *mmsys)
{
	mutex_lock(&mmsys->path_lock);
	mmsys->path_users++;
	mutex_unlock(&mmsys->path_lock);
}

static void mtk_mmsys_path_put(struct mtk_mmsys *mmsys)
{
	mutex_lock(&mmsys->path_lock);
	if (mmsys->path_users && !--mmsys->path_users)
		mmsys->def_written = false;
	mutex_unlock(&mmsys->path_lock);
}

int mtk_mmsys_top_clk_enable(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	unsigned int i;
	int ret;

	if (!mmsys->data->num_top_clk) {
		mtk_mmsys_path_get(mmsys);
		return 0;
	}

	if (!mmsys->top_clk) {
		struct clk **clks = mtk_mmsys_get_child_clks(mmsys, "top",
							     mmsys->data->num_top_clk);

		if (IS_ERR(clks))
			return PTR_ERR(clks);
		mmsys->top_clk = clks;
	}

	for (i = 0; i < mmsys->data->num_top_clk; i++) {
		ret = clk_prepare_enable(mmsys->top_clk[i]);
		if (ret) {
			while (i--)
				clk_disable_unprepare(mmsys->top_clk[i]);
			return ret;
		}
	}

	mtk_mmsys_path_get(mmsys);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_mmsys_top_clk_enable);

void mtk_mmsys_top_clk_disable(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	unsigned int i;

	mtk_mmsys_path_put(mmsys);

	if (!mmsys->top_clk)
		return;

	for (i = 0; i < mmsys->data->num_top_clk; i++)
		clk_disable_unprepare(mmsys->top_clk[i]);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_top_clk_disable);

/*
 * Write the default settings, once per busy period of the mmsys: only the
 * first path to start after it was idle writes them. A second path starting
 * beside a running one must not: the DISPSYS0 table clears the PQ routing
 * registers, PQ_IN_CB0 among them, which also holds the running main path's
 * bypass bit.
 */
void mtk_mmsys_default_config(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_default *def = mmsys->data->def_config;
	struct regmap *vdisp_ao;
	unsigned int i;

	mutex_lock(&mmsys->path_lock);
	if (mmsys->def_written)
		goto out;
	mmsys->def_written = true;

	for (i = 0; i < mmsys->data->num_def_config; i++)
		mtk_mmsys_update_bits(mmsys, def[i].offset, def[i].mask, def[i].val, NULL);

	if (!mmsys->data->num_vdisp_ao_config)
		goto out;

	vdisp_ao = syscon_regmap_lookup_by_compatible("mediatek,mt8196-vdisp-ao");
	if (IS_ERR(vdisp_ao)) {
		dev_err(dev, "no VDISP_AO syscon, display interrupts not routed: %pe\n",
			vdisp_ao);
		goto out;
	}

	def = mmsys->data->vdisp_ao_config;
	for (i = 0; i < mmsys->data->num_vdisp_ao_config; i++)
		regmap_update_bits(vdisp_ao, def[i].offset, def[i].mask, def[i].val);
out:
	mutex_unlock(&mmsys->path_lock);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_default_config);

/*
 * Write the settings only the path ending in @output needs, each time it
 * starts. Their registers belong to that path alone, so they are written
 * whatever else runs. A path with no entries writes nothing.
 */
void mtk_mmsys_path_config(struct device *dev, enum mtk_ddp_comp_id output)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_path_default *cfg = mmsys->data->path_config;
	struct regmap *vdisp_ao = NULL;
	unsigned int i;

	for (i = 0; i < mmsys->data->num_path_config; i++) {
		if (cfg[i].output != output)
			continue;

		if (!cfg[i].vdisp_ao) {
			mtk_mmsys_update_bits(mmsys, cfg[i].offset, cfg[i].mask,
					      cfg[i].val, NULL);
			continue;
		}

		if (!vdisp_ao)
			vdisp_ao = syscon_regmap_lookup_by_compatible("mediatek,mt8196-vdisp-ao");
		if (IS_ERR(vdisp_ao)) {
			dev_err(dev, "no VDISP_AO syscon, path interrupt not routed: %pe\n",
				vdisp_ao);
			vdisp_ao = NULL;
			continue;
		}
		regmap_update_bits(vdisp_ao, cfg[i].offset, cfg[i].mask, cfg[i].val);
	}
}
EXPORT_SYMBOL_GPL(mtk_mmsys_path_config);

static const struct mtk_mmsys_async_info *
mtk_mmsys_find_async(struct mtk_mmsys *mmsys, enum mtk_ddp_comp_id id)
{
	unsigned int i;

	for (i = 0; i < mmsys->data->num_async_info; i++)
		if (mmsys->data->async_info[i].comp_id == id)
			return &mmsys->data->async_info[i];

	return NULL;
}

/*
 * The clock of one relay, taken on its first use. Taken one by one, so that
 * a path's relays only need their own clocks in the "async" node.
 */
static struct clk *mtk_mmsys_async_clk_get(struct mtk_mmsys *mmsys,
					   const struct mtk_mmsys_async_info *async)
{
	struct device_node *node;
	struct clk *clk;

	guard(mutex)(&mmsys->path_lock);

	if (!mmsys->async_clk) {
		mmsys->async_clk = devm_kcalloc(mmsys->dev, mmsys->data->num_async_info,
						sizeof(*mmsys->async_clk), GFP_KERNEL);
		if (!mmsys->async_clk)
			return ERR_PTR(-ENOMEM);
	}

	if (mmsys->async_clk[async->clk_idx])
		return mmsys->async_clk[async->clk_idx];

	node = of_get_child_by_name(mmsys->dev->of_node, "async");
	if (!node) {
		dev_err(mmsys->dev, "no \"async\" clock node\n");
		return ERR_PTR(-EINVAL);
	}

	clk = of_clk_get(node, async->clk_idx);
	of_node_put(node);
	if (IS_ERR(clk)) {
		dev_err(mmsys->dev, "\"async\" clock %u: %pe\n", async->clk_idx, clk);
		return clk;
	}

	if (devm_add_action_or_reset(mmsys->dev, mtk_mmsys_clk_put, clk))
		return ERR_PTR(-ENOMEM);

	mmsys->async_clk[async->clk_idx] = clk;
	return clk;
}

int mtk_mmsys_async_clk_enable(struct device *dev, enum mtk_ddp_comp_id id)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_async_info *async = mtk_mmsys_find_async(mmsys, id);
	struct clk *clk;

	if (!async)
		return 0;

	clk = mtk_mmsys_async_clk_get(mmsys, async);
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	return clk_prepare_enable(clk);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_async_clk_enable);

void mtk_mmsys_async_clk_disable(struct device *dev, enum mtk_ddp_comp_id id)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_async_info *async = mtk_mmsys_find_async(mmsys, id);

	if (async && mmsys->async_clk && mmsys->async_clk[async->clk_idx])
		clk_disable_unprepare(mmsys->async_clk[async->clk_idx]);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_async_clk_disable);

void mtk_mmsys_async_config(struct device *dev, enum mtk_ddp_comp_id id,
			    unsigned int width, unsigned int height,
			    struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_async_info *async = mtk_mmsys_find_async(mmsys, id);

	if (async)
		mtk_mmsys_update_bits(mmsys, async->offset, async->mask,
				      height << 16 | width, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_async_config);

static int mtk_mmsys_reset_update(struct reset_controller_dev *rcdev, unsigned long id,
				  bool assert)
{
	struct mtk_mmsys *mmsys = container_of(rcdev, struct mtk_mmsys, rcdev);
	unsigned long flags;
	u32 offset;
	u32 reg;

	if (mmsys->data->rst_tb) {
		if (id >= mmsys->data->num_resets) {
			dev_err(rcdev->dev, "Invalid reset ID: %lu (>=%u)\n",
				id, mmsys->data->num_resets);
			return -EINVAL;
		}
		id = mmsys->data->rst_tb[id];
	}

	offset = (id / MMSYS_SW_RESET_PER_REG) * sizeof(u32);
	id = id % MMSYS_SW_RESET_PER_REG;
	reg = mmsys->data->sw0_rst_offset + offset;

	spin_lock_irqsave(&mmsys->lock, flags);

	if (assert)
		mtk_mmsys_update_bits(mmsys, reg, BIT(id), 0, NULL);
	else
		mtk_mmsys_update_bits(mmsys, reg, BIT(id), BIT(id), NULL);

	spin_unlock_irqrestore(&mmsys->lock, flags);

	return 0;
}

static int mtk_mmsys_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return mtk_mmsys_reset_update(rcdev, id, true);
}

static int mtk_mmsys_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return mtk_mmsys_reset_update(rcdev, id, false);
}

static int mtk_mmsys_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	int ret;

	ret = mtk_mmsys_reset_assert(rcdev, id);
	if (ret)
		return ret;

	usleep_range(1000, 1100);

	return mtk_mmsys_reset_deassert(rcdev, id);
}

static const struct reset_control_ops mtk_mmsys_reset_ops = {
	.assert = mtk_mmsys_reset_assert,
	.deassert = mtk_mmsys_reset_deassert,
	.reset = mtk_mmsys_reset,
};

static int mtk_mmsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *clks;
	struct platform_device *drm;
	struct mtk_mmsys *mmsys;
	int ret;

	mmsys = devm_kzalloc_obj(dev, *mmsys);
	if (!mmsys)
		return -ENOMEM;

	mmsys->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mmsys->regs)) {
		ret = PTR_ERR(mmsys->regs);
		dev_err(dev, "Failed to ioremap mmsys registers: %d\n", ret);
		return ret;
	}

	mmsys->data = of_device_get_match_data(&pdev->dev);
	mmsys->dev = dev;
	mutex_init(&mmsys->path_lock);

	if (mmsys->data->num_resets > 0) {
		spin_lock_init(&mmsys->lock);

		mmsys->rcdev.owner = THIS_MODULE;
		mmsys->rcdev.nr_resets = mmsys->data->num_resets;
		mmsys->rcdev.ops = &mtk_mmsys_reset_ops;
		mmsys->rcdev.of_node = pdev->dev.of_node;
		ret = devm_reset_controller_register(&pdev->dev, &mmsys->rcdev);
		if (ret) {
			dev_err(&pdev->dev, "Couldn't register mmsys reset controller: %d\n", ret);
			return ret;
		}
	}

	/* CMDQ is optional */
	ret = cmdq_dev_get_client_reg(dev, &mmsys->cmdq_base, 0);
	if (ret)
		dev_dbg(dev, "No mediatek,gce-client-reg!\n");

	platform_set_drvdata(pdev, mmsys);

	/* MT8189 registers its display clocks from their own DT node */
	if (mmsys->data->clk_driver) {
		clks = platform_device_register_data(&pdev->dev, mmsys->data->clk_driver,
						     PLATFORM_DEVID_AUTO, NULL, 0);
		if (IS_ERR(clks))
			return PTR_ERR(clks);
		mmsys->clks_pdev = clks;
	} else {
		clks = NULL;
	}

	if (mmsys->data->is_vppsys)
		goto out_probe_done;

	drm = platform_device_register_data(&pdev->dev, "mediatek-drm",
					    PLATFORM_DEVID_AUTO, NULL, 0);
	if (IS_ERR(drm)) {
		platform_device_unregister(clks);
		return PTR_ERR(drm);
	}
	mmsys->drm_pdev = drm;

out_probe_done:
	return 0;
}

static void mtk_mmsys_remove(struct platform_device *pdev)
{
	struct mtk_mmsys *mmsys = platform_get_drvdata(pdev);

	platform_device_unregister(mmsys->drm_pdev);
	platform_device_unregister(mmsys->clks_pdev);
}

static const struct of_device_id of_match_mtk_mmsys[] = {
	{ .compatible = "mediatek,mt2701-mmsys", .data = &mt2701_mmsys_driver_data },
	{ .compatible = "mediatek,mt2712-mmsys", .data = &mt2712_mmsys_driver_data },
	{ .compatible = "mediatek,mt6779-mmsys", .data = &mt6779_mmsys_driver_data },
	{ .compatible = "mediatek,mt6795-mmsys", .data = &mt6795_mmsys_driver_data },
	{ .compatible = "mediatek,mt6797-mmsys", .data = &mt6797_mmsys_driver_data },
	{ .compatible = "mediatek,mt8167-mmsys", .data = &mt8167_mmsys_driver_data },
	{ .compatible = "mediatek,mt8173-mmsys", .data = &mt8173_mmsys_driver_data },
	{ .compatible = "mediatek,mt8183-mmsys", .data = &mt8183_mmsys_driver_data },
	{ .compatible = "mediatek,mt8186-mmsys", .data = &mt8186_mmsys_driver_data },
	{ .compatible = "mediatek,mt8188-vdosys0", .data = &mt8188_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8188-vdosys1", .data = &mt8188_vdosys1_driver_data },
	{ .compatible = "mediatek,mt8188-vppsys0", .data = &mt8188_vppsys0_driver_data },
	{ .compatible = "mediatek,mt8188-vppsys1", .data = &mt8188_vppsys1_driver_data },
	{ .compatible = "mediatek,mt8189-mmsys", .data = &mt8189_mmsys_driver_data },
	{ .compatible = "mediatek,mt8192-mmsys", .data = &mt8192_mmsys_driver_data },
	/* "mediatek,mt8195-mmsys" compatible is deprecated */
	{ .compatible = "mediatek,mt8195-mmsys", .data = &mt8195_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8195-vdosys0", .data = &mt8195_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8195-vdosys1", .data = &mt8195_vdosys1_driver_data },
	{ .compatible = "mediatek,mt8195-vppsys0", .data = &mt8195_vppsys0_driver_data },
	{ .compatible = "mediatek,mt8195-vppsys1", .data = &mt8195_vppsys1_driver_data },
	{ .compatible = "mediatek,mt8196-dispsys0", .data = &mt8196_dispsys0_driver_data },
	{ .compatible = "mediatek,mt8196-dispsys1", .data = &mt8196_dispsys1_driver_data },
	{ .compatible = "mediatek,mt8196-ovlsys0", .data = &mt8196_ovlsys0_driver_data },
	{ .compatible = "mediatek,mt8365-mmsys", .data = &mt8365_mmsys_driver_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_mtk_mmsys);

static struct platform_driver mtk_mmsys_drv = {
	.driver = {
		.name = "mtk-mmsys",
		.of_match_table = of_match_mtk_mmsys,
	},
	.probe = mtk_mmsys_probe,
	.remove = mtk_mmsys_remove,
};
module_platform_driver(mtk_mmsys_drv);

MODULE_AUTHOR("Yongqiang Niu <yongqiang.niu@mediatek.com>");
MODULE_DESCRIPTION("MediaTek SoC MMSYS driver");
MODULE_LICENSE("GPL");
