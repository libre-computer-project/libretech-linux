// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Ping-Hsun Wu <ping-hsun.wu@mediatek.com>
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/mtk_scp.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk-mdp3-core.h"
#include "mtk-mdp3-cfg.h"
#include "mtk-mdp3-cmdq.h"
#include "mtk-mdp3-m2m.h"

static const struct of_device_id mdp_of_ids[] = {
	{ .compatible = "mediatek,mt8183-mdp3-rdma",
	  .data = &mt8183_mdp_driver_data,
	},
	/*
	 * Stubs (probe's success_return): the MT8183 WROT and WDMA nodes carry
	 * a power domain, and with no driver bound fw_devlink kept the power
	 * controller's sync_state() pending, so unused domains stayed on.
	 */
	{ .compatible = "mediatek,mt8183-mdp3-wrot",
	  .data = &mt8183_mdp_driver_data,
	},
	{ .compatible = "mediatek,mt8183-mdp3-wdma",
	  .data = &mt8183_mdp_driver_data,
	},
	{ .compatible = "mediatek,mt8186-mdp3-rdma",
	  .data = &mt8186_mdp_driver_data,
	},
	{ .compatible = "mediatek,mt8188-mdp3-rdma",
	  .data = &mt8188_mdp_driver_data,
	},
	{ .compatible = "mediatek,mt8189-mdp3-rdma",
	  .data = &mt8189_mdp_driver_data,
	},
	{ .compatible = "mediatek,mt8195-mdp3-rdma",
	  .data = &mt8195_mdp_driver_data,
	},
	{ .compatible = "mediatek,mt8195-mdp3-wrot",
	  .data = &mt8195_mdp_driver_data,
	},
	/*
	 * Bound as stubs like the second-pipe RDMA/WROT nodes, so the driver
	 * core configures their DMA: the FG engine reads its grain tables
	 * through its own IOMMU port (see mdp_fg_tables_get()).
	 */
	{ .compatible = "mediatek,mt8195-mdp3-fg",
	  .data = &mt8195_mdp_driver_data,
	},
	{},
};
MODULE_DEVICE_TABLE(of, mdp_of_ids);

static struct platform_device *__get_pdev_by_id(struct platform_device *pdev,
						struct platform_device *from,
						enum mdp_infra_id id)
{
	struct device_node *node, *f = NULL;
	struct platform_device *mdp_pdev = NULL;
	const struct mtk_mdp_driver_data *mdp_data;
	const char *compat;

	if (!pdev)
		return NULL;

	if (id < MDP_INFRA_MMSYS || id >= MDP_INFRA_MAX) {
		dev_err(&pdev->dev, "Illegal infra id %d\n", id);
		return NULL;
	}

	mdp_data = of_device_get_match_data(&pdev->dev);
	if (!mdp_data) {
		dev_err(&pdev->dev, "have no driver data to find node\n");
		return NULL;
	}

	compat = mdp_data->mdp_probe_infra[id].compatible;
	if (strlen(compat) == 0)
		return NULL;

	/*
	 * of_find_compatible_node() drops a reference on @from's node, so
	 * take one for it: without it every probe that chains from a first
	 * MMSYS lost one reference on that MMSYS node, and the third probe
	 * of a boot freed it.
	 */
	if (from)
		f = of_node_get(from->dev.of_node);
	node = of_find_compatible_node(f, NULL, compat);
	if (WARN_ON(!node)) {
		dev_err(&pdev->dev, "find node from id %d failed\n", id);
		return NULL;
	}

	mdp_pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (WARN_ON(!mdp_pdev)) {
		dev_err(&pdev->dev, "find pdev from id %d failed\n", id);
		return NULL;
	}

	return mdp_pdev;
}

/*
 * The fully initialized MDP3 instance (the one that registered the m2m node;
 * the other RDMA/WROT nodes bound by this driver only carry a stub), with a
 * device reference the caller drops with put_device(). NULL if not probed.
 */
struct mdp_dev *mdp_find_main_dev(void)
{
	struct device_node *np;

	for_each_matching_node(np, mdp_of_ids) {
		struct platform_device *pdev = of_find_device_by_node(np);
		struct mdp_dev *mdp;

		if (!pdev)
			continue;
		mdp = platform_get_drvdata(pdev);
		if (mdp && mdp->m2m_dev) {
			of_node_put(np);
			return mdp;
		}
		put_device(&pdev->dev);
	}
	return NULL;
}

int mdp_vpu_get_locked(struct mdp_dev *mdp)
{
	int ret = 0;

	/* Open in kernel-direct mode: no SCP boot, no INIT handshake. The SCP
	 * is attached only when a frame reaches the SCP config fallback
	 * (mdp_vpu_scp_attach), so a board whose ops are all kernel-direct
	 * runs MDP without any SCP firmware. */
	if (mdp->vpu_count++ == 0) {
		ret = mdp_vpu_dev_init(&mdp->vpu, NULL, &mdp->vpu_lock);
		if (ret) {
			dev_err(&mdp->pdev->dev,
				"mdp_vpu device init failed %d\n", ret);
			mdp->vpu_count--;
		}
	}
	return ret;
}

void mdp_vpu_put_locked(struct mdp_dev *mdp)
{
	if (--mdp->vpu_count == 0)
		mdp_vpu_scp_detach(&mdp->vpu);
}

void mdp_video_device_release(struct video_device *vdev)
{
	struct mdp_dev *mdp = (struct mdp_dev *)video_get_drvdata(vdev);
	int i;

	/*
	 * mdp_remove() cancels the GCE watchdog before the node is
	 * unregistered, and a file still open then can queue a job that
	 * re-arms it; job completion cancels it without waiting. Make sure it
	 * is neither pending nor running before mdp is freed.
	 */
	cancel_delayed_work_sync(&mdp->timeout_work);

	for (i = 0; i < mdp->mdp_data->pp_used; i++)
		if (mdp->cmdq_clt[i])
			cmdq_mbox_destroy(mdp->cmdq_clt[i]);

	if (mdp->scp)
		scp_put(mdp->scp);

	destroy_workqueue(mdp->job_wq);
	destroy_workqueue(mdp->clock_wq);

	/*
	 * No pm_runtime_disable() of mdp->pdev here: this device is also the
	 * RDMA0 component, whose runtime PM mdp_comp_config() enabled once and
	 * mdp_comp_destroy() below disables once. A second disable here left the
	 * count unbalanced, so after a reload every job failed to power RDMA0
	 * with -EACCES.
	 */
	vb2_dma_contig_clear_max_seg_size(&mdp->pdev->dev);

	mdp_comp_destroy(mdp);
	for (i = 0; i < mdp->mdp_data->pipe_info_len; i++) {
		enum mdp_mm_subsys_id idx;
		struct mtk_mutex *m;
		u32 m_id;

		idx = mdp->mdp_data->pipe_info[i].sub_id;
		m_id = mdp->mdp_data->pipe_info[i].mutex_id;
		m = mdp->mm_subsys[idx].mdp_mutex[m_id];
		if (!IS_ERR_OR_NULL(m))
			mtk_mutex_put(m);
	}

	mdp_vpu_shared_mem_free(&mdp->vpu);
	v4l2_m2m_release(mdp->m2m_dev);
	kfree(mdp);
}

static void mdp_put_device(void *_dev)
{
	struct device *dev = _dev;

	put_device(dev);
}

static int mdp_mm_subsys_deploy(struct mdp_dev *mdp, enum mdp_infra_id id)
{
	struct platform_device *mm_pdev = NULL;
	struct device **dev;
	int ret;
	int i;

	if (!mdp)
		return -EINVAL;

	for (i = 0; i < MDP_MM_SUBSYS_MAX; i++) {
		const char *compat;
		enum mdp_infra_id sub_id = id + i;

		switch (id) {
		case MDP_INFRA_MMSYS:
			dev = &mdp->mm_subsys[i].mmsys;
			break;
		case MDP_INFRA_MUTEX:
			dev = &mdp->mm_subsys[i].mutex;
			break;
		default:
			dev_err(&mdp->pdev->dev, "Unknown infra id %d", id);
			return -EINVAL;
		}

		/*
		 * Not every chip has multiple multimedia subsystems, so
		 * the config may be null.
		 */
		compat = mdp->mdp_data->mdp_probe_infra[sub_id].compatible;
		if (strlen(compat) == 0)
			continue;

		mm_pdev = __get_pdev_by_id(mdp->pdev, mm_pdev, sub_id);
		if (WARN_ON(!mm_pdev))
			return -ENODEV;

		ret = devm_add_action_or_reset(&mdp->pdev->dev, mdp_put_device,
					       &mm_pdev->dev);
		if (ret)
			return ret;

		*dev = &mm_pdev->dev;
	}

	return 0;
}

static int mdp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mdp_dev *mdp;
	struct platform_device *mm_pdev;
	struct resource *res;
	int ret, i, mutex_id;

	mdp = kzalloc_obj(*mdp);
	if (!mdp) {
		ret = -ENOMEM;
		goto err_return;
	}

	mdp->pdev = pdev;
	mdp->mdp_data = of_device_get_match_data(&pdev->dev);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res->start != mdp->mdp_data->mdp_con_res) {
		platform_set_drvdata(pdev, mdp);
		goto success_return;
	}

	ret = mdp_mm_subsys_deploy(mdp, MDP_INFRA_MMSYS);
	if (ret)
		goto err_destroy_device;

	ret = mdp_mm_subsys_deploy(mdp, MDP_INFRA_MUTEX);
	if (ret)
		goto err_destroy_device;

	for (i = 0; i < mdp->mdp_data->pipe_info_len; i++) {
		enum mdp_mm_subsys_id idx;
		struct mtk_mutex **m;

		idx = mdp->mdp_data->pipe_info[i].sub_id;
		mutex_id = mdp->mdp_data->pipe_info[i].mutex_id;
		m = &mdp->mm_subsys[idx].mdp_mutex[mutex_id];

		if (!IS_ERR_OR_NULL(*m))
			continue;

		*m = mtk_mutex_get(mdp->mm_subsys[idx].mutex);
		if (IS_ERR(*m)) {
			ret = PTR_ERR(*m);
			goto err_free_mutex;
		}
	}

	ret = mdp_comp_config(mdp);
	if (ret) {
		dev_err(dev, "Failed to config mdp components\n");
		goto err_free_mutex;
	}

	mdp->job_wq = alloc_workqueue(MDP_MODULE_NAME,
				      WQ_FREEZABLE | WQ_PERCPU, 0);
	if (!mdp->job_wq) {
		dev_err(dev, "Unable to create job workqueue\n");
		ret = -ENOMEM;
		goto err_deinit_comp;
	}

	mdp->clock_wq = alloc_workqueue(MDP_MODULE_NAME "-clock",
					WQ_FREEZABLE | WQ_PERCPU,
					0);
	if (!mdp->clock_wq) {
		dev_err(dev, "Unable to create clock workqueue\n");
		ret = -ENOMEM;
		goto err_destroy_job_wq;
	}

	mdp->scp = scp_get(pdev);
	if (!mdp->scp) {
		mm_pdev = __get_pdev_by_id(pdev, NULL, MDP_INFRA_SCP);
		if (mm_pdev) {
			/* Keep the reference: scp_put() drops it. */
			mdp->scp = platform_get_drvdata(mm_pdev);
			if (!mdp->scp)
				put_device(&mm_pdev->dev);
		}
	}

	/* The SCP is OPTIONAL. It only computes the img_config for the SCP-path ops
	 * (scale / rotate / CSC). The MM21->NV12 detile is kernel-direct: it
	 * computes its config in-kernel and drives the MDP engines straight through
	 * the GCE, with zero SCP involvement. So a missing or un-bootable SCP is
	 * non-fatal -- we probe and run in kernel-direct-only mode. */
	if (mdp->scp) {
		mdp->rproc_handle = scp_get_rproc(mdp->scp);
		dev_dbg(&pdev->dev, "MDP rproc_handle: %p", mdp->rproc_handle);
	} else {
		dev_info(&pdev->dev,
			 "no SCP; kernel-direct-only mode (MM21 detile, no SCP ops)\n");
	}

	mutex_init(&mdp->vpu_lock);
	mutex_init(&mdp->vpu.attach_lock);
	mutex_init(&mdp->m2m_lock);
	mutex_init(&mdp->job_lock);
	init_waitqueue_head(&mdp->kapi_wq);

	for (i = 0; i < mdp->mdp_data->pp_used; i++) {
		mdp->cmdq_clt[i] = cmdq_mbox_create(dev, i);
		if (IS_ERR(mdp->cmdq_clt[i])) {
			ret = PTR_ERR(mdp->cmdq_clt[i]);
			goto err_mbox_destroy;
		}

		mdp->cmdq_shift_pa[i] = cmdq_get_shift_pa(mdp->cmdq_clt[i]->chan);
	}

	init_waitqueue_head(&mdp->callback_wq);
	/* Per-job GCE watchdog (see mtk-mdp3-cmdq.c mdp_gce_timeout_work). */
	INIT_DELAYED_WORK(&mdp->timeout_work, mdp_gce_timeout_work);
	atomic_set(&mdp->job_done, 1);
	ida_init(&mdp->mdp_ida);
	platform_set_drvdata(pdev, mdp);

	vb2_dma_contig_set_max_seg_size(&pdev->dev, DMA_BIT_MASK(32));

	ret = v4l2_device_register(dev, &mdp->v4l2_dev);
	if (ret) {
		dev_err(dev, "Failed to register v4l2 device\n");
		ret = -EINVAL;
		goto err_mbox_destroy;
	}

	ret = mdp_m2m_device_register(mdp);
	if (ret) {
		v4l2_err(&mdp->v4l2_dev, "Failed to register m2m device\n");
		goto err_unregister_device;
	}
	ret = mdp_twod_register(mdp);
	if (ret)
		dev_warn(dev, "Failed to register twod ring engine: %d\n", ret);
	mdp_kapi_debugfs_init(mdp);

success_return:
	dev_dbg(dev, "mdp-%d registered successfully\n", pdev->id);
	return 0;

err_unregister_device:
	v4l2_device_unregister(&mdp->v4l2_dev);
err_mbox_destroy:
	while (--i >= 0)
		cmdq_mbox_destroy(mdp->cmdq_clt[i]);
	if (mdp->scp)
		scp_put(mdp->scp);
err_destroy_clock_wq:
	destroy_workqueue(mdp->clock_wq);
err_destroy_job_wq:
	destroy_workqueue(mdp->job_wq);
err_deinit_comp:
	mdp_comp_destroy(mdp);
err_free_mutex:
	for (i = 0; i < mdp->mdp_data->pipe_info_len; i++) {
		enum mdp_mm_subsys_id idx;
		struct mtk_mutex *m;

		idx = mdp->mdp_data->pipe_info[i].sub_id;
		mutex_id = mdp->mdp_data->pipe_info[i].mutex_id;
		m = mdp->mm_subsys[idx].mdp_mutex[mutex_id];
		if (!IS_ERR_OR_NULL(m))
			mtk_mutex_put(m);
	}
err_destroy_device:
	kfree(mdp);
err_return:
	dev_dbg(dev, "Errno %d\n", ret);
	return ret;
}

static void mdp_remove(struct platform_device *pdev)
{
	struct mdp_dev *mdp = platform_get_drvdata(pdev);

	debugfs_remove_recursive(mdp->kapi_dbg);
	/* A secondary instance (probe's success_return) set up no work, node or channels. */
	if (mdp->m2m_vdev)
		cancel_delayed_work_sync(&mdp->timeout_work);
	/* The step-0 GCE dispatch bench runs on a workqueue (mdp_step0_worker) and a
	 * work item takes no module reference, so an rmmod while an arm executes would
	 * free the module's text from under it -- and the arm holds the comp clocks and
	 * a PM reference while it lasts. Cancel beside the watchdog's own cancel above;
	 * on a module that was never kicked this is a no-op. */
	mdp_cmdq_step0_shutdown();
	mdp_twod_unregister(mdp);
	if (mdp->m2m_dev)
		mdp_fg_tables_put(mdp);
	v4l2_device_unregister(&mdp->v4l2_dev);
	dev_dbg(&pdev->dev, "%s driver unloaded\n", pdev->name);

	/*
	 * Last: the video device's release callback (mdp_video_device_release)
	 * frees the GCE mailbox channels, the workqueues and mdp itself, and runs
	 * from here when no file holds the node open. Without this the node was
	 * never unregistered, so the channels stayed requested and the next probe
	 * failed cmdq_mbox_create() with -EBUSY.
	 */
	if (mdp->m2m_vdev)
		mdp_m2m_device_unregister(mdp);
}

static int __maybe_unused mdp_suspend(struct device *dev)
{
	struct mdp_dev *mdp = dev_get_drvdata(dev);
	int ret;

	atomic_set(&mdp->suspended, 1);

	if (refcount_read(&mdp->job_count)) {
		ret = wait_event_timeout(mdp->callback_wq,
					 !refcount_read(&mdp->job_count),
					 2 * HZ);
		if (ret == 0) {
			dev_err(dev,
				"%s:flushed cmdq task incomplete, count=%d\n",
				__func__, refcount_read(&mdp->job_count));
			/* no resume follows a failed suspend: take jobs again */
			atomic_set(&mdp->suspended, 0);
			return -EBUSY;
		}
	}

	/*
	 * The 2D core's ring: it drains the
	 * packets it sent and powers the engine down, and starts no more until
	 * the resume.
	 */
	if (mdp->twod_eng) {
		ret = twod_engine_suspend(mdp->twod_eng);
		if (ret) {
			atomic_set(&mdp->suspended, 0);
			return ret;
		}
	}

	return 0;
}

static int __maybe_unused mdp_resume(struct device *dev)
{
	struct mdp_dev *mdp = dev_get_drvdata(dev);

	if (mdp->twod_eng)
		twod_engine_resume(mdp->twod_eng);
	atomic_set(&mdp->suspended, 0);

	return 0;
}

static const struct dev_pm_ops mdp_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(mdp_suspend, mdp_resume)
};

static struct platform_driver mdp_driver = {
	.probe		= mdp_probe,
	.remove		= mdp_remove,
	.driver = {
		.name	= MDP_MODULE_NAME,
		.pm	= &mdp_pm_ops,
		.of_match_table = mdp_of_ids,
	},
};

module_platform_driver(mdp_driver);

MODULE_AUTHOR("Ping-Hsun Wu <ping-hsun.wu@mediatek.com>");
MODULE_DESCRIPTION("MediaTek image processor 3 driver");
MODULE_LICENSE("GPL");
/* dma_buf_put() -- the imported-source RDMA pin drop (mtk-mdp3-cmdq.c) -- lives
 * in the DMA_BUF symbol namespace. */
MODULE_IMPORT_NS("DMA_BUF");
