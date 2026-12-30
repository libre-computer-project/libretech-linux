// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8196 OVLSYS adaptor: presents one pipe of OVLSYS0 layer
 * engines to its CRTC as one four-layer overlay component. Instance 0 is the
 * main pipe (EXDMA2-5 each feeding BLENDER1-4, chained into OUTPROC0),
 * instance 1 the ext pipe (EXDMA6-9, BLENDER5-8, OUTPROC1).
 *
 * Ported from the ChromeOS driver (chromeos-6.6
 * drivers/gpu/drm/mediatek/mtk_disp_ovlsys_adaptor.c, Nancy Lin, MediaTek),
 * carrying only these two OVLSYS0 pipes, without CRC, MMQoS bandwidth and
 * the secure path.
 */

#include <drm/drm_fourcc.h>
#include <drm/drm_of.h>
#include <linux/component.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-mmsys.h>
#include <linux/soc/mediatek/mtk-mutex.h>

#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mtk_plane.h"

enum mtk_ovlsys_adaptor_comp_type {
	OVLSYS_ADAPTOR_TYPE_EXDMA,
	OVLSYS_ADAPTOR_TYPE_BLENDER,
	OVLSYS_ADAPTOR_TYPE_OUTPROC,
	OVLSYS_ADAPTOR_TYPE_NUM,
};

enum mtk_ovlsys_adaptor_comp_id {
	OVLSYS_ADAPTOR_EXDMA2,
	OVLSYS_ADAPTOR_EXDMA3,
	OVLSYS_ADAPTOR_EXDMA4,
	OVLSYS_ADAPTOR_EXDMA5,
	OVLSYS_ADAPTOR_BLENDER1,
	OVLSYS_ADAPTOR_BLENDER2,
	OVLSYS_ADAPTOR_BLENDER3,
	OVLSYS_ADAPTOR_BLENDER4,
	OVLSYS_ADAPTOR_OUTPROC0,
	OVLSYS_ADAPTOR_EXDMA6,
	OVLSYS_ADAPTOR_EXDMA7,
	OVLSYS_ADAPTOR_EXDMA8,
	OVLSYS_ADAPTOR_EXDMA9,
	OVLSYS_ADAPTOR_BLENDER5,
	OVLSYS_ADAPTOR_BLENDER6,
	OVLSYS_ADAPTOR_BLENDER7,
	OVLSYS_ADAPTOR_BLENDER8,
	OVLSYS_ADAPTOR_OUTPROC1,
	OVLSYS_ADAPTOR_ID_MAX
};

struct ovlsys_adaptor_comp_match {
	enum mtk_ovlsys_adaptor_comp_type type;
	int alias_id;
	enum mtk_ddp_comp_id comp_id;
};

static const char * const private_comp_stem[OVLSYS_ADAPTOR_TYPE_NUM] = {
	[OVLSYS_ADAPTOR_TYPE_EXDMA]	= "exdma",
	[OVLSYS_ADAPTOR_TYPE_BLENDER]	= "blender",
	[OVLSYS_ADAPTOR_TYPE_OUTPROC]	= "outproc",
};

static const struct ovlsys_adaptor_comp_match comp_matches[OVLSYS_ADAPTOR_ID_MAX] = {
	[OVLSYS_ADAPTOR_EXDMA2]   = { OVLSYS_ADAPTOR_TYPE_EXDMA, 2, DDP_COMPONENT_OVL0_EXDMA2 },
	[OVLSYS_ADAPTOR_EXDMA3]   = { OVLSYS_ADAPTOR_TYPE_EXDMA, 3, DDP_COMPONENT_OVL0_EXDMA3 },
	[OVLSYS_ADAPTOR_EXDMA4]   = { OVLSYS_ADAPTOR_TYPE_EXDMA, 4, DDP_COMPONENT_OVL0_EXDMA4 },
	[OVLSYS_ADAPTOR_EXDMA5]   = { OVLSYS_ADAPTOR_TYPE_EXDMA, 5, DDP_COMPONENT_OVL0_EXDMA5 },
	[OVLSYS_ADAPTOR_BLENDER1] = { OVLSYS_ADAPTOR_TYPE_BLENDER, 1, DDP_COMPONENT_OVL0_BLENDER1 },
	[OVLSYS_ADAPTOR_BLENDER2] = { OVLSYS_ADAPTOR_TYPE_BLENDER, 2, DDP_COMPONENT_OVL0_BLENDER2 },
	[OVLSYS_ADAPTOR_BLENDER3] = { OVLSYS_ADAPTOR_TYPE_BLENDER, 3, DDP_COMPONENT_OVL0_BLENDER3 },
	[OVLSYS_ADAPTOR_BLENDER4] = { OVLSYS_ADAPTOR_TYPE_BLENDER, 4, DDP_COMPONENT_OVL0_BLENDER4 },
	[OVLSYS_ADAPTOR_OUTPROC0] = { OVLSYS_ADAPTOR_TYPE_OUTPROC, 0, DDP_COMPONENT_OVL0_OUTPROC0 },
	[OVLSYS_ADAPTOR_EXDMA6]   = { OVLSYS_ADAPTOR_TYPE_EXDMA, 6, DDP_COMPONENT_OVL0_EXDMA6 },
	[OVLSYS_ADAPTOR_EXDMA7]   = { OVLSYS_ADAPTOR_TYPE_EXDMA, 7, DDP_COMPONENT_OVL0_EXDMA7 },
	[OVLSYS_ADAPTOR_EXDMA8]   = { OVLSYS_ADAPTOR_TYPE_EXDMA, 8, DDP_COMPONENT_OVL0_EXDMA8 },
	[OVLSYS_ADAPTOR_EXDMA9]   = { OVLSYS_ADAPTOR_TYPE_EXDMA, 9, DDP_COMPONENT_OVL0_EXDMA9 },
	[OVLSYS_ADAPTOR_BLENDER5] = { OVLSYS_ADAPTOR_TYPE_BLENDER, 5, DDP_COMPONENT_OVL0_BLENDER5 },
	[OVLSYS_ADAPTOR_BLENDER6] = { OVLSYS_ADAPTOR_TYPE_BLENDER, 6, DDP_COMPONENT_OVL0_BLENDER6 },
	[OVLSYS_ADAPTOR_BLENDER7] = { OVLSYS_ADAPTOR_TYPE_BLENDER, 7, DDP_COMPONENT_OVL0_BLENDER7 },
	[OVLSYS_ADAPTOR_BLENDER8] = { OVLSYS_ADAPTOR_TYPE_BLENDER, 8, DDP_COMPONENT_OVL0_BLENDER8 },
	[OVLSYS_ADAPTOR_OUTPROC1] = { OVLSYS_ADAPTOR_TYPE_OUTPROC, 1, DDP_COMPONENT_OVL0_OUTPROC1 },
};

/* EXDMAn feeds BLENDERn-1; the blenders chain in order into OUTPROC0 */
static const unsigned int mt8196_ovlsys_main[] = {
	OVLSYS_ADAPTOR_EXDMA2,
	OVLSYS_ADAPTOR_BLENDER1,
	OVLSYS_ADAPTOR_EXDMA3,
	OVLSYS_ADAPTOR_BLENDER2,
	OVLSYS_ADAPTOR_EXDMA4,
	OVLSYS_ADAPTOR_BLENDER3,
	OVLSYS_ADAPTOR_EXDMA5,
	OVLSYS_ADAPTOR_BLENDER4,
	OVLSYS_ADAPTOR_OUTPROC0,
};

/* the same for the ext pipe: EXDMA6-9 into BLENDER5-8, then OUTPROC1 */
static const unsigned int mt8196_ovlsys_ext[] = {
	OVLSYS_ADAPTOR_EXDMA6,
	OVLSYS_ADAPTOR_BLENDER5,
	OVLSYS_ADAPTOR_EXDMA7,
	OVLSYS_ADAPTOR_BLENDER6,
	OVLSYS_ADAPTOR_EXDMA8,
	OVLSYS_ADAPTOR_BLENDER7,
	OVLSYS_ADAPTOR_EXDMA9,
	OVLSYS_ADAPTOR_BLENDER8,
	OVLSYS_ADAPTOR_OUTPROC1,
};

static_assert(ARRAY_SIZE(mt8196_ovlsys_main) == ARRAY_SIZE(mt8196_ovlsys_ext));

/* by instance: the pipe of DDP_COMPONENT_DRM_OVLSYS_ADAPTOR0 + inst */
static const unsigned int * const mt8196_ovlsys_paths[] = {
	mt8196_ovlsys_main,
	mt8196_ovlsys_ext,
};

#define OVLSYS_ADAPTOR_LAYER_NR		4
#define OVLSYS_ADAPTOR_PATH_LEN		ARRAY_SIZE(mt8196_ovlsys_main)
#define OVLSYS_ADAPTOR_OUTPROC_IDX	(OVLSYS_ADAPTOR_PATH_LEN - 1)

struct mtk_disp_ovlsys_adaptor {
	struct device *comp[OVLSYS_ADAPTOR_ID_MAX];
	/* the instance's pipe, OVLSYS_ADAPTOR_PATH_LEN entries */
	const unsigned int *path;
	struct device *mmsys_dev;
	bool children_bound;
};

static enum mtk_ovlsys_adaptor_comp_type get_type(unsigned int id)
{
	return comp_matches[id].type;
}

static struct device *path_comp(struct mtk_disp_ovlsys_adaptor *priv, unsigned int i)
{
	return priv->comp[priv->path[i]];
}

static struct device *outproc(struct mtk_disp_ovlsys_adaptor *priv)
{
	return path_comp(priv, OVLSYS_ADAPTOR_OUTPROC_IDX);
}

static bool in_path(struct mtk_disp_ovlsys_adaptor *priv, unsigned int id)
{
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_PATH_LEN; i++)
		if (priv->path[i] == id)
			return true;

	return false;
}

void mtk_ovlsys_adaptor_layer_config(struct device *dev, unsigned int idx,
				     struct mtk_plane_state *state,
				     struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);

	if (idx >= OVLSYS_ADAPTOR_LAYER_NR)
		return;

	mtk_disp_exdma_layer_config(path_comp(priv, idx * 2), state, cmdq_pkt);
	mtk_disp_blender_layer_config(path_comp(priv, idx * 2 + 1), state, cmdq_pkt);
}

void mtk_ovlsys_adaptor_config(struct device *dev, unsigned int w,
			       unsigned int h, unsigned int vrefresh,
			       unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_LAYER_NR; i++) {
		mtk_disp_exdma_config(path_comp(priv, i * 2));
		mtk_disp_blender_config(path_comp(priv, i * 2 + 1), w, h,
					i == OVLSYS_ADAPTOR_LAYER_NR - 1, i == 0);
	}

	mtk_disp_outproc_config(outproc(priv), w, h);
}

void mtk_ovlsys_adaptor_start(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_PATH_LEN; i++) {
		struct device *comp = path_comp(priv, i);

		switch (get_type(priv->path[i])) {
		case OVLSYS_ADAPTOR_TYPE_EXDMA:
			mtk_disp_exdma_start(comp);
			break;
		case OVLSYS_ADAPTOR_TYPE_BLENDER:
			mtk_disp_blender_start(comp);
			break;
		default:
			mtk_disp_outproc_start(comp);
			break;
		}
	}
}

void mtk_ovlsys_adaptor_stop(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_PATH_LEN; i++) {
		struct device *comp = path_comp(priv, i);

		switch (get_type(priv->path[i])) {
		case OVLSYS_ADAPTOR_TYPE_EXDMA:
			mtk_disp_exdma_stop(comp);
			break;
		case OVLSYS_ADAPTOR_TYPE_BLENDER:
			mtk_disp_blender_stop(comp);
			break;
		default:
			mtk_disp_outproc_stop(comp);
			break;
		}
	}
}

static void mtk_ovlsys_adaptor_comp_clk_disable(struct device *comp, unsigned int id)
{
	switch (get_type(id)) {
	case OVLSYS_ADAPTOR_TYPE_EXDMA:
		mtk_disp_exdma_clk_disable(comp);
		pm_runtime_put(comp);
		break;
	case OVLSYS_ADAPTOR_TYPE_BLENDER:
		mtk_disp_blender_clk_disable(comp);
		break;
	default:
		mtk_disp_outproc_clk_disable(comp);
		break;
	}
}

int mtk_ovlsys_adaptor_clk_enable(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;
	int ret;

	for (i = 0; i < OVLSYS_ADAPTOR_ID_MAX; i++) {
		struct device *comp = priv->comp[i];

		if (!in_path(priv, i))
			continue;

		switch (get_type(i)) {
		case OVLSYS_ADAPTOR_TYPE_EXDMA:
			ret = pm_runtime_resume_and_get(comp);
			if (ret)
				break;
			ret = mtk_disp_exdma_clk_enable(comp);
			if (ret)
				pm_runtime_put(comp);
			break;
		case OVLSYS_ADAPTOR_TYPE_BLENDER:
			ret = mtk_disp_blender_clk_enable(comp);
			break;
		default:
			ret = mtk_disp_outproc_clk_enable(comp);
			break;
		}

		if (ret) {
			dev_err(dev, "Failed to enable component %u: %d\n", i, ret);
			while (i--)
				if (in_path(priv, i))
					mtk_ovlsys_adaptor_comp_clk_disable(priv->comp[i], i);
			return ret;
		}
	}

	return 0;
}

void mtk_ovlsys_adaptor_clk_disable(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_ID_MAX; i++)
		if (in_path(priv, i))
			mtk_ovlsys_adaptor_comp_clk_disable(priv->comp[i], i);
}

unsigned int mtk_ovlsys_adaptor_layer_nr(struct device *dev)
{
	return OVLSYS_ADAPTOR_LAYER_NR;
}

struct device *mtk_ovlsys_adaptor_dma_dev_get(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);

	return path_comp(priv, 0);
}

void mtk_ovlsys_adaptor_register_vblank_cb(struct device *dev, void (*vblank_cb)(void *),
					   void *vblank_cb_data)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);

	mtk_disp_outproc_register_vblank_cb(outproc(priv), vblank_cb, vblank_cb_data);
}

void mtk_ovlsys_adaptor_unregister_vblank_cb(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);

	if (priv->children_bound)
		mtk_disp_outproc_unregister_vblank_cb(outproc(priv));
}

void mtk_ovlsys_adaptor_enable_vblank(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);

	mtk_disp_outproc_enable_vblank(outproc(priv));
}

void mtk_ovlsys_adaptor_disable_vblank(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);

	mtk_disp_outproc_disable_vblank(outproc(priv));
}

u32 mtk_ovlsys_adaptor_get_blend_modes(struct device *dev)
{
	return mtk_disp_blender_get_blend_modes(NULL);
}

const u32 *mtk_ovlsys_adaptor_get_formats(struct device *dev)
{
	return mtk_disp_exdma_get_formats(NULL);
}

size_t mtk_ovlsys_adaptor_get_num_formats(struct device *dev)
{
	return mtk_disp_exdma_get_num_formats(NULL);
}

void mtk_ovlsys_adaptor_add_comp(struct device *dev, struct mtk_mutex *mutex)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_PATH_LEN; i++)
		mtk_mutex_add_comp(mutex, comp_matches[priv->path[i]].comp_id);
}

void mtk_ovlsys_adaptor_remove_comp(struct device *dev, struct mtk_mutex *mutex)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_PATH_LEN; i++)
		mtk_mutex_remove_comp(mutex, comp_matches[priv->path[i]].comp_id);
}

void mtk_ovlsys_adaptor_connect(struct device *dev, struct device *mmsys_dev, unsigned int next)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_OUTPROC_IDX; i++)
		mtk_mmsys_ddp_connect(mmsys_dev, comp_matches[priv->path[i]].comp_id,
				      comp_matches[priv->path[i + 1]].comp_id);

	mtk_mmsys_ddp_connect(mmsys_dev, comp_matches[priv->path[i]].comp_id, next);
}

void mtk_ovlsys_adaptor_disconnect(struct device *dev, struct device *mmsys_dev,
				   unsigned int next)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < OVLSYS_ADAPTOR_OUTPROC_IDX; i++)
		mtk_mmsys_ddp_disconnect(mmsys_dev, comp_matches[priv->path[i]].comp_id,
					 comp_matches[priv->path[i + 1]].comp_id);

	mtk_mmsys_ddp_disconnect(mmsys_dev, comp_matches[priv->path[i]].comp_id, next);
}

static const struct of_device_id mtk_ovlsys_adaptor_comp_dt_ids[] = {
	{ .compatible = "mediatek,mt8196-exdma", .data = (void *)OVLSYS_ADAPTOR_TYPE_EXDMA },
	{ .compatible = "mediatek,mt8196-blender", .data = (void *)OVLSYS_ADAPTOR_TYPE_BLENDER },
	{ .compatible = "mediatek,mt8196-outproc", .data = (void *)OVLSYS_ADAPTOR_TYPE_OUTPROC },
	{ /* sentinel */ }
};

static int ovlsys_adaptor_comp_get_id(struct device_node *node,
				      enum mtk_ovlsys_adaptor_comp_type type)
{
	int alias_id = of_alias_get_id(node, private_comp_stem[type]);
	int i;

	for (i = 0; i < ARRAY_SIZE(comp_matches); i++)
		if (comp_matches[i].type == type && comp_matches[i].alias_id == alias_id)
			return i;

	return -EINVAL;
}

static void ovlsys_adaptor_put_device(void *_dev)
{
	put_device(_dev);
}

static int ovlsys_adaptor_comp_init(struct device *dev, struct component_match **match)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	struct device_node *parent;
	struct platform_device *comp_pdev;
	int i, ret;

	/* adaptor -> mediatek-drm -> mmsys; the components are the mmsys' siblings */
	parent = dev->parent->parent->of_node->parent;

	for_each_child_of_node_scoped(parent, node) {
		const struct of_device_id *of_id;
		int id;

		of_id = of_match_node(mtk_ovlsys_adaptor_comp_dt_ids, node);
		if (!of_id || !of_device_is_available(node))
			continue;

		id = ovlsys_adaptor_comp_get_id(node, (uintptr_t)of_id->data);
		if (id < 0 || !in_path(priv, id))
			continue;

		comp_pdev = of_find_device_by_node(node);
		if (!comp_pdev)
			return -EPROBE_DEFER;

		ret = devm_add_action_or_reset(dev, ovlsys_adaptor_put_device, &comp_pdev->dev);
		if (ret)
			return ret;

		priv->comp[id] = &comp_pdev->dev;
		drm_of_component_match_add(dev, match, component_compare_of, node);
	}

	for (i = 0; i < OVLSYS_ADAPTOR_ID_MAX; i++)
		if (in_path(priv, i) && !priv->comp[i])
			return dev_err_probe(dev, -ENODEV, "%s%d missing\n",
					     private_comp_stem[comp_matches[i].type],
					     comp_matches[i].alias_id);

	return 0;
}

static int mtk_disp_ovlsys_adaptor_comp_bind(struct device *dev, struct device *master,
					     void *data)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);

	if (!priv->children_bound)
		return -EPROBE_DEFER;

	return 0;
}

static void mtk_disp_ovlsys_adaptor_comp_unbind(struct device *dev, struct device *master,
						void *data)
{
}

static const struct component_ops mtk_disp_ovlsys_adaptor_comp_ops = {
	.bind	= mtk_disp_ovlsys_adaptor_comp_bind,
	.unbind = mtk_disp_ovlsys_adaptor_comp_unbind,
};

static int mtk_disp_ovlsys_adaptor_master_bind(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);
	int ret;

	ret = component_bind_all(dev, priv->mmsys_dev);
	if (ret)
		return dev_err_probe(dev, ret, "component_bind_all failed!\n");

	priv->children_bound = true;
	return 0;
}

static void mtk_disp_ovlsys_adaptor_master_unbind(struct device *dev)
{
	struct mtk_disp_ovlsys_adaptor *priv = dev_get_drvdata(dev);

	priv->children_bound = false;
	component_unbind_all(dev, priv->mmsys_dev);
}

static const struct component_master_ops mtk_disp_ovlsys_adaptor_master_ops = {
	.bind		= mtk_disp_ovlsys_adaptor_master_bind,
	.unbind		= mtk_disp_ovlsys_adaptor_master_unbind,
};

static int mtk_disp_ovlsys_adaptor_probe(struct platform_device *pdev)
{
	const struct mtk_ovlsys_adaptor_pdata *pdata = dev_get_platdata(&pdev->dev);
	struct mtk_disp_ovlsys_adaptor *priv;
	struct device *dev = &pdev->dev;
	struct component_match *match = NULL;
	int ret;

	if (!pdata || pdata->inst >= ARRAY_SIZE(mt8196_ovlsys_paths))
		return -EINVAL;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	platform_set_drvdata(pdev, priv);
	priv->mmsys_dev = pdata->mmsys_dev;
	priv->path = mt8196_ovlsys_paths[pdata->inst];

	ret = ovlsys_adaptor_comp_init(dev, &match);
	if (ret < 0)
		return ret;

	ret = component_master_add_with_match(dev, &mtk_disp_ovlsys_adaptor_master_ops, match);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add component master\n");

	pm_runtime_enable(dev);

	ret = component_add(dev, &mtk_disp_ovlsys_adaptor_comp_ops);
	if (ret) {
		component_master_del(dev, &mtk_disp_ovlsys_adaptor_master_ops);
		pm_runtime_disable(dev);
		return dev_err_probe(dev, ret, "Failed to add component\n");
	}

	return 0;
}

static void mtk_disp_ovlsys_adaptor_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_disp_ovlsys_adaptor_comp_ops);
	component_master_del(&pdev->dev, &mtk_disp_ovlsys_adaptor_master_ops);
	pm_runtime_disable(&pdev->dev);
}

struct platform_driver mtk_disp_ovlsys_adaptor_driver = {
	.probe		= mtk_disp_ovlsys_adaptor_probe,
	.remove		= mtk_disp_ovlsys_adaptor_remove,
	.driver		= {
		.name	= "mediatek-disp-ovlsys-adaptor",
	},
};
