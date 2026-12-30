// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2024 MediaTek Inc.
 */

#include <linux/device.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/init.h>
#include <linux/iommu.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/mtk_vcp_ipi.h>
#include <linux/workqueue.h>

#include "mtk_vcp_reg.h"
#include "mtk_vcp_rproc.h"

/* vcp ready status for notify */
static bool vcp_ready[VCP_CORE_TOTAL];
static DEFINE_MUTEX(vcp_ready_mutex);
static DEFINE_MUTEX(vcp_pw_clk_mutex);
static DEFINE_MUTEX(vcp_A_notify_mutex);
static DEFINE_MUTEX(vcp_feature_mutex);
static DEFINE_SPINLOCK(vcp_awake_spinlock);

/* vcp awake variable */
static int vcp_awake_counts[VCP_CORE_TOTAL];

static dma_addr_t vcp_mem_base_iova;
static void *vcp_mem_base_virt;
static size_t vcp_mem_size;
/* the shared block is the board's no-map region, not a DMA allocation */
static bool vcp_mem_from_rmem;

static struct workqueue_struct *vcp_workqueue;
static BLOCKING_NOTIFIER_HEAD(mmup_notifier_list);
static BLOCKING_NOTIFIER_HEAD(vcp_notifier_list);

static struct mtk_mbox_device vcp_mboxdev = {
	.name = "vcp_mboxdev",
};

static struct mtk_ipi_device vcp_ipidev = {
	.name = "vcp_ipidev",
	.id = IPI_DEV_VCP,
	.mbdev = &vcp_mboxdev,
	.pre_cb = vcp_awake_lock,
	.post_cb = vcp_awake_unlock,
	.prdata = NULL,
};

/*
 * MT8196 IPI pins, in the firmware's order: the mtk-send-table and
 * mtk-recv-table children of the ChromeOS vcp node (cros-6.6
 * arch/arm64/boot/dts/mediatek/mt8196.dtsi). The order inside a mailbox
 * fixes each pin's slot offset and signal bit.
 */
static const struct mtk_vcp_pin_desc mt8196_vcp_send_pins[] = {
	{ .mbox = 0, .chan_id = IPI_OUT_VDEC_1,			.msg_size = 18 },
	{ .mbox = 1, .chan_id = IPI_OUT_C_VCP_HWVOTER_DEBUG,	.msg_size = 8 },
	{ .mbox = 1, .chan_id = IPI_OUT_VENC_0,			.msg_size = 18 },
	{ .mbox = 1, .chan_id = IPI_OUT_MMDVFS_VCP,		.msg_size = 2 },
	{ .mbox = 2, .chan_id = IPI_OUT_MMQOS,			.msg_size = 18 },
	{ .mbox = 2, .chan_id = IPI_OUT_C_SLEEP_0,		.msg_size = 2 },
	{ .mbox = 2, .chan_id = IPI_OUT_TEST_0,			.msg_size = 3 },
	{ .mbox = 2, .chan_id = IPI_OUT_VCPCTL_0,		.msg_size = 2 },
	{ .mbox = 3, .chan_id = IPI_OUT_MMDVFS_MMUP,		.msg_size = 2 },
	{ .mbox = 3, .chan_id = IPI_OUT_MMDEBUG,		.msg_size = 2 },
	{ .mbox = 3, .chan_id = IPI_OUT_VDISP,			.msg_size = 2 },
	{ .mbox = 4, .chan_id = IPI_OUT_C_SLEEP_1,		.msg_size = 2 },
	{ .mbox = 4, .chan_id = IPI_OUT_TEST_1,			.msg_size = 3 },
	{ .mbox = 4, .chan_id = IPI_OUT_VCPCTL_1,		.msg_size = 2 },
};

static const struct mtk_vcp_pin_desc mt8196_vcp_recv_pins[] = {
	{ .mbox = 0, .chan_id = IPI_IN_VDEC_1,		.msg_size = 18, .recv_opt = MBOX_RECV_MESSAGE },
	{ .mbox = 1, .chan_id = IPI_OUT_C_VCP_HWVOTER_DEBUG,
						.msg_size = 8,	.recv_opt = MBOX_RECV_ACK },
	{ .mbox = 1, .chan_id = IPI_IN_VENC_0,		.msg_size = 18, .recv_opt = MBOX_RECV_MESSAGE },
	{ .mbox = 1, .chan_id = IPI_IN_MMDVFS_VCP,	.msg_size = 2,	.recv_opt = MBOX_RECV_MESSAGE },
	{ .mbox = 2, .chan_id = IPI_IN_MMQOS,		.msg_size = 18, .recv_opt = MBOX_RECV_MESSAGE },
	{ .mbox = 2, .chan_id = IPI_IN_VCP_READY_0,	.msg_size = 1,	.recv_opt = MBOX_RECV_MESSAGE },
	{ .mbox = 2, .chan_id = IPI_OUT_C_SLEEP_0,	.msg_size = 1,	.recv_opt = MBOX_RECV_ACK },
	{ .mbox = 3, .chan_id = IPI_IN_MMDVFS_MMUP,	.msg_size = 2,	.recv_opt = MBOX_RECV_MESSAGE },
	{ .mbox = 3, .chan_id = IPI_IN_MMDEBUG,		.msg_size = 2,	.recv_opt = MBOX_RECV_MESSAGE },
	{ .mbox = 4, .chan_id = IPI_IN_VCP_READY_1,	.msg_size = 1,	.recv_opt = MBOX_RECV_MESSAGE },
	{ .mbox = 4, .chan_id = IPI_OUT_C_SLEEP_1,	.msg_size = 1,	.recv_opt = MBOX_RECV_ACK },
};

static const struct mtk_vcp_ipi_ops mt8196_vcp_ipi_ops = {
	.ipi_send = vcp_ipi_send,
	.ipi_send_compl = vcp_ipi_send_compl,
	.ipi_register = vcp_mbox_ipi_register,
	.ipi_unregister = vcp_mbox_ipi_unregister,
};

static struct vcp_reserve_mblock vcp_reserve_mblock[NUMS_MEM_ID] = {
	{
		.num = VCP_RTOS_MEM_ID,
		.start_phys = 0x0,
		.start_iova = 0x0,
		.start_virt = 0x0,
		.size = 0x0,
	},
	{
		.num = VDEC_MEM_ID,
		.start_phys = 0x0,
		.start_iova = 0x0,
		.start_virt = 0x0,
		.size = 0x0,
	},
	{
		.num = VENC_MEM_ID,
		.start_phys = 0x0,
		.start_iova = 0x0,
		.start_virt = 0x0,
		.size = 0x0,
	},
	{
		.num = MMDVFS_VCP_MEM_ID,
		.start_phys = 0x0,
		.start_iova = 0x0,
		.start_virt = 0x0,
		.size = 0x0,
	},
	{
		.num = MMDVFS_MMUP_MEM_ID,
		.start_phys = 0x0,
		.start_iova = 0x0,
		.start_virt = 0x0,
		.size = 0x0,
	},
	{
		.num = MMQOS_MEM_ID,
		.start_phys = 0x0,
		.start_iova = 0x0,
		.start_virt = 0x0,
		.size = 0x0,
	},
};

/* vcp feature list */
static struct vcp_feature_tb feature_table[NUM_FEATURE_ID] = {
	{
		.feature    = RTOS_FEATURE_ID,
		.core_id    = VCP_CORE_TOTAL,
		.enable     = 0,
	},
	{
		.feature    = VDEC_FEATURE_ID,
		.core_id    = VCP_ID,
		.enable     = 0,
	},
	{
		.feature    = VENC_FEATURE_ID,
		.core_id    = VCP_ID,
		.enable     = 0,
	},
	{
		.feature    = MMDVFS_MMUP_FEATURE_ID,
		.core_id    = MMUP_ID,
		.enable	    = 0,
	},
	{
		.feature    = MMDVFS_VCP_FEATURE_ID,
		.core_id    = VCP_ID,
		.enable	    = 0,
	},
	{
		.feature    = MMDEBUG_FEATURE_ID,
		.core_id    = MMUP_ID,
		.enable	    = 0,
	},
	{
		.feature    = VMM_FEATURE_ID,
		.core_id    = MMUP_ID,
		.enable	    = 0,
	},
	{
		.feature    = VDISP_FEATURE_ID,
		.core_id    = MMUP_ID,
		.enable	    = 0,
	},
	{
		.feature    = MMQOS_FEATURE_ID,
		.core_id    = VCP_ID,
		.enable	    = 0,
	},
};

/**
 * vcp_get() - get a reference to VCP.
 *
 * @pdev:	the platform device of the module requesting VCP platform
 *		device for using VCP API.
 *
 * Return: Return NULL if failed.  otherwise reference to VCP.
 **/
struct mtk_vcp_device *vcp_get(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *vcp_node;
	struct platform_device *vcp_pdev;
	struct mtk_vcp_device *vcp;

	vcp_node = of_parse_phandle(dev->of_node, "mediatek,vcp", 0);
	if (!vcp_node) {
		dev_err(dev, "can't get VCP node\n");
		return NULL;
	}

	vcp_pdev = of_find_device_by_node(vcp_node);
	of_node_put(vcp_node);

	if (WARN_ON(!vcp_pdev)) {
		dev_err(dev, "VCP pdev failed\n");
		return NULL;
	}

	/* not bound yet: drop the reference, the caller defers */
	vcp = platform_get_drvdata(vcp_pdev);
	if (!vcp)
		put_device(&vcp_pdev->dev);

	return vcp;
}
EXPORT_SYMBOL_GPL(vcp_get);

/**
 * vcp_put() - "free" the VCP
 *
 * @scp:	mtk_vcp_device structure from vcp_put().
 **/
void vcp_put(struct mtk_vcp_device *vcp)
{
	put_device(vcp->dev);
}
EXPORT_SYMBOL_GPL(vcp_put);

struct mtk_ipi_device *vcp_get_ipidev(struct mtk_vcp_device *vcp)
{
	return vcp->ipi_dev;
}
EXPORT_SYMBOL_GPL(vcp_get_ipidev);

/*
 * @return: true if vcp is ready for running tasks
 */
static bool is_vcp_ready_by_coreid(enum vcp_core_id core_id)
{
	switch (core_id) {
	case VCP_ID:
		return vcp_ready[VCP_ID];
	case MMUP_ID:
		return vcp_ready[MMUP_ID];
	case VCP_CORE_TOTAL:
	default:
		return vcp_ready[VCP_ID] == true &&
		       vcp_ready[MMUP_ID] == true;
	}
}

static enum vcp_core_id get_core_by_feature(enum feature_id id)
{
	int i = 0;

	for (i = 0; i < NUM_FEATURE_ID; i++) {
		if (feature_table[i].feature == id)
			return feature_table[i].core_id;
	}

	return VCP_ID;
}

static bool is_vcp_ready(enum feature_id id)
{
	enum vcp_core_id core_id = get_core_by_feature(id);

	return is_vcp_ready_by_coreid(core_id);
}

static u32 wait_core_hart_shutdown(struct mtk_vcp_device *vcp,
				   enum vcp_core_id core_id)
{
	u32 retry;
	bool twohart_support;
	u32 core_hart0 = 0;
	u32 core_hart1 = 0;

	twohart_support = vcp->vcp_cluster->twohart[core_id];

	for (retry = VCP_AWAKE_TIMEOUT; retry > 0; retry--) {
		switch (core_id) {
		case VCP_ID:
			core_hart0 = readl(vcp->vcp_cluster->cfg + VCP_C0_GPR5_H0_REBOOT);
			if (twohart_support)
				core_hart1 = readl(vcp->vcp_cluster->cfg + VCP_C0_GPR6_H1_REBOOT);
			break;
		case MMUP_ID:
			core_hart0 = readl(vcp->vcp_cluster->cfg + VCP_C1_GPR5_H0_REBOOT);
			if (twohart_support)
				core_hart1 = readl(vcp->vcp_cluster->cfg + VCP_C1_GPR6_H1_REBOOT);
			break;
		case VCP_CORE_TOTAL:
		default:
			break;
		}

		if (twohart_support) {
			if ((core_hart0 == CORE_RDY_TO_REBOOT)
			     && (core_hart1 == CORE_RDY_TO_REBOOT))
				break;
		} else {
			if (core_hart0 == CORE_RDY_TO_REBOOT)
				break;
		}
		usleep_range(USDELAY_RANGE_MIN, USDELAY_RANGE_MAX);
	}

	return retry;
}

static void vcp_A_register_notify(enum feature_id id,
				  struct notifier_block *nb)
{
	enum vcp_core_id core_id = get_core_by_feature(id);

	mutex_lock(&vcp_A_notify_mutex);
	switch (core_id) {
	case VCP_ID:
		blocking_notifier_chain_register(&vcp_notifier_list, nb);
		if (is_vcp_ready_by_coreid(VCP_ID))
			nb->notifier_call(nb, VCP_EVENT_READY, NULL);
		break;
	case MMUP_ID:
		blocking_notifier_chain_register(&mmup_notifier_list, nb);
		if (is_vcp_ready_by_coreid(MMUP_ID))
			nb->notifier_call(nb, VCP_EVENT_READY, NULL);
		break;
	default:
		break;
	}
	mutex_unlock(&vcp_A_notify_mutex);
}

static void vcp_A_unregister_notify(enum feature_id id,
				    struct notifier_block *nb)
{
	enum vcp_core_id core_id = get_core_by_feature(id);

	mutex_lock(&vcp_A_notify_mutex);
	switch (core_id) {
	case VCP_ID:
		blocking_notifier_chain_unregister(&vcp_notifier_list, nb);
		break;
	case MMUP_ID:
		blocking_notifier_chain_unregister(&mmup_notifier_list, nb);
		break;
	default:
		break;
	}
	mutex_unlock(&vcp_A_notify_mutex);
}

static void vcp_extern_notify(enum vcp_core_id core_id,
			      enum VCP_NOTIFY_EVENT notify_status)
{
	switch (core_id) {
	case VCP_ID:
		blocking_notifier_call_chain(&vcp_notifier_list, notify_status, NULL);
		break;
	case MMUP_ID:
		blocking_notifier_call_chain(&mmup_notifier_list, notify_status, NULL);
		break;
	default:
		break;
	}
}

static void vcp_reset_awake_counts(void)
{
	int i;

	/* vcp ready static flag initialise */
	for (i = 0; i < VCP_CORE_TOTAL ; i++)
		vcp_awake_counts[i] = 0;
}

static void vcp_wait_awake_count(struct mtk_vcp_device *vcp)
{
	int i = 0;
	unsigned long spin_flags;

	while (vcp_awake_counts[VCP_ID] != 0 || vcp_awake_counts[MMUP_ID] != 0) {
		i++;
		if (i > WAKE_POLL_TIMES) {
			dev_info(vcp->dev, "wait vcp_awake_counts timeout %d %d\n",
				 vcp_awake_counts[VCP_ID], vcp_awake_counts[MMUP_ID]);
			break;
		}
		usleep_range(USDELAY_RANGE_MIN, USDELAY_RANGE_MAX);
	}

	spin_lock_irqsave(&vcp_awake_spinlock, spin_flags);
	vcp_reset_awake_counts();
	spin_unlock_irqrestore(&vcp_awake_spinlock, spin_flags);
}

static void vcp_schedule_work(struct vcp_work_struct *vcp_ws)
{
	if (!vcp_workqueue)
		dev_err(vcp_ws->dev, "vcp_workqueue is NULL\n");
	else
		queue_work(vcp_workqueue, &vcp_ws->work);
}

/*
 * callback function for work struct
 * notify apps to start their tasks
 * @param ws:   work struct
 */
static void vcp_A_notify_ws(struct work_struct *ws)
{
	struct vcp_work_struct *sws =
		container_of(ws, struct vcp_work_struct, work);
	enum vcp_core_id core_id = sws->flags;

	if (core_id < VCP_CORE_TOTAL) {
		mutex_lock(&vcp_ready_mutex);
		vcp_ready[core_id] = 1;
		vcp_ipidev.prdata = (void *)(uintptr_t)core_id;
		mutex_unlock(&vcp_ready_mutex);

		mutex_lock(&vcp_A_notify_mutex);

		vcp_extern_notify(core_id, VCP_EVENT_READY);
		mutex_unlock(&vcp_A_notify_mutex);

		/*clear reset status and unlock wake lock*/
		dev_info(sws->dev, "%s core id %u ready\n", __func__, core_id);
	} else
		dev_warn(sws->dev, "%s wrong core id %u\n", __func__, core_id);
}

static void vcp_A_set_ready(struct mtk_vcp_device *vcp,
			    enum vcp_core_id core_id)
{
	if (core_id < VCP_CORE_TOTAL)
		vcp_schedule_work(&vcp->vcp_cluster->vcp_ready_notify_wk[core_id]);
}

/*
 * handle notification from vcp
 * mark vcp is ready for running tasks
 * It is important to call vcp_ram_dump_init() in this IPI handler. This
 * timing is necessary to ensure that the region_info has been initialized.
 * @param id:   ipi id
 * @param prdata: ipi handler parameter
 * @param data: ipi data
 * @param len:  length of ipi data
 */
static int vcp_A_ready_ipi_handler(u32 id, void *prdata, void *data, u32 len)
{
	struct mtk_vcp_device *vcp = (struct mtk_vcp_device *)prdata;

	switch (id) {
	case IPI_IN_VCP_READY_0:
		if (!is_vcp_ready_by_coreid(VCP_ID))
			vcp_A_set_ready(vcp, VCP_ID);
		break;
	case IPI_IN_VCP_READY_1:
		if (!is_vcp_ready_by_coreid(MMUP_ID))
			vcp_A_set_ready(vcp, MMUP_ID);
		break;
	default:
		break;
	}

	return 0;
}

static void vcp_wait_ready_sync(struct mtk_vcp_device *vcp)
{
	u32 feature_id = 0;
	bool core_statue = false;

	read_poll_timeout_atomic(is_vcp_ready_by_coreid,
				 core_statue, core_statue,
				 USEC_PER_MSEC,
				 VCP_SYNC_TIMEOUT_MS * USEC_PER_MSEC,
				 false, VCP_CORE_TOTAL);
	if (!core_statue) {
		dev_warn(vcp->dev, "wait VCP_CORE_TOTAL ready timeout!\n");
		for (feature_id = 0; feature_id < NUM_FEATURE_ID; feature_id++)
			if (feature_table[feature_id].enable)
				dev_dbg(vcp->dev, "feature id %d cnt %d\n",
					feature_table[feature_id].feature,
					feature_table[feature_id].enable);
	}
}

static void vcp_wait_suspend_resume(struct mtk_vcp_device *vcp, bool suspend)
{
	int timeout = SUSPEND_WAIT_TIMEOUT_MS;

	if (suspend) {
		writel(B_CORE0_SUSPEND, vcp->vcp_cluster->cfg_core + AP_R_GPR2);
		writel(B_CORE1_SUSPEND, vcp->vcp_cluster->cfg_core + AP_R_GPR3);
		writel(SUSPEND_IPI_MAGIC, vcp->vcp_cluster->cfg + VCP_C0_GPR0_SUSPEND_RESUME_FLAG);
		writel(SUSPEND_IPI_MAGIC, vcp->vcp_cluster->cfg + VCP_C1_GPR0_SUSPEND_RESUME_FLAG);
		if (!readl(vcp->vcp_cluster->cfg_core + AP_R_GPR2) ||
		    !readl(vcp->vcp_cluster->cfg_core + AP_R_GPR3)) {
			dev_info(vcp->dev, "[%s] AP_R_GPR2/3 is null %x %x %x %x flag %x %x\n",
				 suspend ? "suspend" : "resume",
				 readl(vcp->vcp_cluster->cfg_core + AP_R_GPR2),
				 readl(vcp->vcp_cluster->cfg_core + AP_R_GPR3),
				 readl(vcp->vcp_cluster->cfg + VCP_C0_GPR0_SUSPEND_RESUME_FLAG),
				 readl(vcp->vcp_cluster->cfg + VCP_C1_GPR0_SUSPEND_RESUME_FLAG),
				 readl(vcp->vcp_cluster->mbox_init + R_GPR2_CFGREG_SEC),
				 readl(vcp->vcp_cluster->mbox_init + R_GPR3_CFGREG_SEC));
		}
		writel(B_GIPC4_SETCLR_3, vcp->vcp_cluster->cfg_core + R_GIPC_IN_SET);
	} else {
		writel(B_CORE0_RESUME, vcp->vcp_cluster->cfg_core + AP_R_GPR2);
		writel(B_CORE1_RESUME, vcp->vcp_cluster->cfg_core + AP_R_GPR3);
		writel(RESUME_IPI_MAGIC, vcp->vcp_cluster->cfg + VCP_C0_GPR0_SUSPEND_RESUME_FLAG);
		writel(RESUME_IPI_MAGIC, vcp->vcp_cluster->cfg + VCP_C1_GPR0_SUSPEND_RESUME_FLAG);
		if (!readl(vcp->vcp_cluster->cfg_core + AP_R_GPR2) ||
		    !readl(vcp->vcp_cluster->cfg_core + AP_R_GPR3)) {
			dev_info(vcp->dev, "[%s] AP_R_GPR2/3 is null %x %x %x %x flag %x %x\n",
				 suspend ? "suspend" : "resume",
				 readl(vcp->vcp_cluster->cfg_core + AP_R_GPR2),
				 readl(vcp->vcp_cluster->cfg_core + AP_R_GPR3),
				 readl(vcp->vcp_cluster->cfg + VCP_C0_GPR0_SUSPEND_RESUME_FLAG),
				 readl(vcp->vcp_cluster->cfg + VCP_C1_GPR0_SUSPEND_RESUME_FLAG),
				 readl(vcp->vcp_cluster->mbox_init + R_GPR2_CFGREG_SEC),
				 readl(vcp->vcp_cluster->mbox_init + R_GPR3_CFGREG_SEC));
		}
		writel(B_GIPC4_SETCLR_3, vcp->vcp_cluster->cfg_core + R_GIPC_IN_SET);
	}

	while (--timeout) {
		if (suspend && (readl(vcp->vcp_cluster->mbox_init + R_GPR3_CFGREG_SEC) & (VCP_AP_SUSPEND))
		    && (readl(vcp->vcp_cluster->mbox_init + R_GPR2_CFGREG_SEC) & (MMUP_AP_SUSPEND)))
			break;
		else if (!suspend && !(readl(vcp->vcp_cluster->mbox_init + R_GPR3_CFGREG_SEC) & (VCP_AP_SUSPEND))
			 && !(readl(vcp->vcp_cluster->mbox_init + R_GPR2_CFGREG_SEC) & (MMUP_AP_SUSPEND)))
			break;
		usleep_range(USDELAY_RANGE_MIN, USDELAY_RANGE_MAX);
	}
	if (timeout <= 0) {
		dev_info(vcp->dev, "vcp %s timeout GPIC 0x%x 0x%x 0x%x 0x%x flag 0x%x 0x%x\n",
			 suspend ? "suspend" : "resume",
			 readl(vcp->vcp_cluster->cfg_core + R_GIPC_IN_SET),
			 readl(vcp->vcp_cluster->cfg_core + R_GIPC_IN_CLR),
			 readl(vcp->vcp_cluster->cfg_core + AP_R_GPR2),
			 readl(vcp->vcp_cluster->cfg_core + AP_R_GPR3),
			 readl(vcp->vcp_cluster->mbox_init + R_GPR2_CFGREG_SEC),
			 readl(vcp->vcp_cluster->mbox_init + R_GPR3_CFGREG_SEC));
	}
}

static void vcp_wait_core_stop(struct mtk_vcp_device *vcp, enum vcp_core_id core_id)
{
	u32 core_halt = 1;
	u32 core_axi = 0;
	u32 core_status = 0;
	u32 status = 0;

	/* make sure vcp is in idle state */
	int timeout = SUSPEND_WAIT_TIMEOUT_MS;

	while (--timeout) {
		switch (core_id) {
		case VCP_ID:
			core_status = readl(vcp->vcp_cluster->cfg + R_CORE0_STATUS);
			status = (vcp->vcp_cluster->twohart[VCP_ID] ?
				 (B_CORE_GATED | B_HART0_HALT | B_HART1_HALT) :
				 (B_CORE_GATED | B_HART0_HALT));
			break;
		case MMUP_ID:
			core_status = readl(vcp->vcp_cluster->cfg + R_CORE1_STATUS);
			status = (vcp->vcp_cluster->twohart[MMUP_ID] ?
				 (B_CORE_GATED | B_HART0_HALT | B_HART1_HALT) :
				 (B_CORE_GATED | B_HART0_HALT));
			break;
		case VCP_CORE_TOTAL:
		default:
			dev_info(vcp->dev, "unexcepted core_id = %d\n", core_id);
			break;
		}

		core_halt = ((core_status & status) == status);
		core_axi = core_status & (B_CORE_AXIS_BUSY);

		if (core_halt && (!core_axi)) {
			dev_err(vcp->dev, "[%s] core status 0x%x, GPIC 0x%x flag 0x%x\n",
				core_id ? "MMUP_ID" : "VCP_ID", core_status,
				readl(vcp->vcp_cluster->cfg_core + R_GIPC_IN_SET),
				readl(vcp->vcp_cluster->mbox_init + R_GPR3_CFGREG_SEC));
			break;
		}
		usleep_range(USDELAY_RANGE_MIN, USDELAY_RANGE_MAX);
	}

	if (timeout == 0) {
		dev_err(vcp->dev, "wait [%s] core stop timeout, current status 0x%x\n",
			core_id ? "MMUP_ID" : "VCP_ID", core_status);
	}
}

static void vcp_wait_rdy_signal(struct mtk_vcp_device *vcp, bool rdy)
{
	u32 rdy_signal;
	int timeout = SUSPEND_WAIT_TIMEOUT_MS;

	if (!IS_ERR((void const *) vcp->vcp_cluster->vcp_rdy)) {
		while (--timeout) {
			rdy_signal = readl(vcp->vcp_cluster->vcp_rdy + VLP_AO_RSVD7) & (READY_BIT);
			if (rdy && rdy_signal)
				break;
			else if (!rdy && !rdy_signal)
				break;
			usleep_range(USDELAY_RANGE_MIN, USDELAY_RANGE_MAX);
		}
		if (timeout <= 0)
			dev_err(vcp->dev, "wait vcp %s timeout 0x%x\n",
				rdy ? "set rdy bit" : "clr rdy bit",
				readl(vcp->vcp_cluster->vcp_rdy + VLP_AO_RSVD7));
	} else {
		dev_err(vcp->dev, "illegal vcp rdy signal\n");
	}
}

/*
 * reset vcp and waiting for vcp notify
 * @param reset:    bit[0-3]=0 for vcp enable, =1 for reboot
 *                  bit[4-7]=0 for All, =1 for vcp_A, =2 for vcp_B
 * @return:         0 if success
 */
/*
 * Issue RESET_SET for one core. BL31 (TF-A plat/mediatek/drivers/vcp/rv/
 * vcp_common.c tinysys_vcp_kernel_control()) returns in a0: 1 when the core
 * is now held in reset; 0 when it refused, which vcp_smc_rstn_set() /
 * mmup_smc_rstn_set() do while the core has booted, is not idle and has
 * not reported CORE_RDY_TO_REBOOT; MTK_SIP_E_NOT_SUPPORTED (-2) when the
 * MMUP power is off; SMC_UNK (0xffffffff) without the handler. boot_ok
 * makes BL31 write REBOOT_OK into the core's reboot GPRs.
 */
static bool vcp_reset_set(struct mtk_vcp_device *vcp, u32 op, bool boot_ok,
			  const char *name)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_TINYSYS_VCP_CONTROL, op, boot_ok,
		      0, 0, 0, 0, 0, &res);
	if (res.a0 == 1)
		return true;

	dev_err(vcp->dev, "%s reset-set SMC returned %#lx\n", name, res.a0);
	return false;
}

/*
 * Hold both cores in reset, so that nothing they own can be freed while
 * they run. A core that reported ready is first asked to shut down and
 * given time to reach CORE_RDY_TO_REBOOT, which BL31 requires of a running
 * core. Must run while MM_PROC is powered. Returns false, and leaves
 * cores_released set, when a core could not be put in reset.
 */
static bool vcp_hold_cores(struct mtk_vcp_device *vcp)
{
	struct mtk_vcp_of_cluster *cluster = vcp->vcp_cluster;
	bool held;

	if (is_vcp_ready_by_coreid(VCP_ID)) {
		writel(GIPC_VCP_HART0_SHUT, cluster->cfg_core + R_GIPC_IN_SET);
		if (!wait_core_hart_shutdown(vcp, VCP_ID))
			dev_warn(vcp->dev, "VCP core did not report ready to reboot\n");
	}
	if (is_vcp_ready_by_coreid(MMUP_ID)) {
		writel(GIPC_MMUP_SHUT, cluster->cfg_core + R_GIPC_IN_SET);
		if (!wait_core_hart_shutdown(vcp, MMUP_ID))
			dev_warn(vcp->dev, "MMUP core did not report ready to reboot\n");
	}

	/* boot_ok 0 keeps CORE_RDY_TO_REBOOT, which the next RESET_SET needs */
	held = vcp_reset_set(vcp, MTK_TINYSYS_VCP_KERNEL_OP_RESET_SET, false, "VCP");
	held &= vcp_reset_set(vcp, MTK_TINYSYS_MMUP_KERNEL_OP_RESET_SET, false, "MMUP");

	mutex_lock(&vcp_ready_mutex);
	vcp_ready[VCP_ID] = 0;
	vcp_ready[MMUP_ID] = 0;
	mutex_unlock(&vcp_ready_mutex);

	if (held)
		cluster->cores_released = false;
	else
		dev_err(vcp->dev, "VCP cores not held in reset; their memory stays allocated\n");

	return held;
}

static int reset_vcp(struct mtk_vcp_device *vcp)
{
	struct arm_smccc_res res;
	bool mmup_status = false;
	bool vcp_status = false;

	if (vcp->vcp_cluster->core_nums >= MMUP_ID) {
		/* write vcp reserved memory address/size to GRP1/GRP2
		 * to let vcp setup MPU
		 */
		writel((u32)VCP_PACK_IOVA(vcp_mem_base_iova),
			vcp->vcp_cluster->cfg + VCP_C1_GPR1_DRAM_RESV_ADDR);
		writel((u32)vcp_mem_size,
			vcp->vcp_cluster->cfg + VCP_C1_GPR2_DRAM_RESV_SIZE);

		vcp->vcp_cluster->cores_released = true;
		arm_smccc_smc(MTK_SIP_TINYSYS_VCP_CONTROL,
			      MTK_TINYSYS_MMUP_KERNEL_OP_RESET_RELEASE,
			      1, 0, 0, 0, 0, 0, &res);
		/* 1: released; 0: the core was not in reset */
		if (res.a0 != 1)
			dev_warn(vcp->dev, "MMUP reset-release SMC returned %#lx\n", res.a0);

		read_poll_timeout_atomic(is_vcp_ready_by_coreid,
					 mmup_status, mmup_status,
					 USEC_PER_MSEC,
					 VCP_READY_TIMEOUT_MS * USEC_PER_MSEC,
					 false, MMUP_ID);
		if (!mmup_status) {
			dev_info(vcp->dev, "MMUP_ID bootup timeout. Stop vcp booting\n");
			vcp_hold_cores(vcp);
			return -EINVAL;
		}
	}

	/* write vcp reserved memory address/size to GRP1/GRP2
	 * to let vcp setup MPU
	 */
	writel((u32)VCP_PACK_IOVA(vcp_mem_base_iova),
		vcp->vcp_cluster->cfg + VCP_C0_GPR1_DRAM_RESV_ADDR);
	writel((u32)vcp_mem_size,
		vcp->vcp_cluster->cfg + VCP_C0_GPR2_DRAM_RESV_SIZE);

	vcp->vcp_cluster->cores_released = true;
	arm_smccc_smc(MTK_SIP_TINYSYS_VCP_CONTROL,
		      MTK_TINYSYS_VCP_KERNEL_OP_RESET_RELEASE,
		      1, 0, 0, 0, 0, 0, &res);
	if (res.a0 != 1)
		dev_warn(vcp->dev, "VCP reset-release SMC returned %#lx\n", res.a0);

	read_poll_timeout_atomic(is_vcp_ready_by_coreid,
				 vcp_status, vcp_status,
				 USEC_PER_MSEC,
				 VCP_READY_TIMEOUT_MS * USEC_PER_MSEC,
				 false, VCP_ID);
	if (!vcp_status) {
		dev_info(vcp->dev, "VCP_ID bootup timeout. Stop vcp booting\n");
		vcp_hold_cores(vcp);
		return -EINVAL;
	}

	return 0;
}

static bool is_vcp_suspending(struct mtk_vcp_device *vcp)
{
	return vcp->vcp_cluster->is_suspending ? true : false;
}

static int vcp_enable_pm_clk(struct mtk_vcp_device *vcp, enum feature_id id)
{
	int ret = 0;
	bool suspend_status = false;
	struct slp_ctrl_data ipi_data;

	mutex_lock(&vcp_pw_clk_mutex);
	read_poll_timeout_atomic(is_vcp_suspending,
				 suspend_status, !suspend_status,
				 USEC_PER_MSEC,
				 SUSPEND_WAIT_TIMEOUT_MS * USEC_PER_MSEC,
				 false, vcp);
	if (suspend_status) {
		dev_warn(vcp->dev, "%s blocked by vcp suspend, pwclkcnt(%d)\n",
			 __func__,
			 vcp->vcp_cluster->pwclkcnt);
		mutex_unlock(&vcp_pw_clk_mutex);
		return -ETIMEDOUT;
	}

	if (vcp->vcp_cluster->pwclkcnt == 0) {
		if (!is_vcp_ready_by_coreid(VCP_CORE_TOTAL)) {
			if (reset_vcp(vcp)) {
				mutex_unlock(&vcp_pw_clk_mutex);
				return -EINVAL;
			}
		}
	}
	vcp->vcp_cluster->pwclkcnt++;
	if (id != RTOS_FEATURE_ID) {
		ipi_data.cmd = SLP_WAKE_LOCK;
		ipi_data.feature = id;
		ret = vcp_ipi_send_compl(&vcp_ipidev, IPI_OUT_C_SLEEP_0,
					 &ipi_data, PIN_OUT_C_SIZE_SLEEP_0, 500);
		if (ret < 0) {
			dev_warn(vcp->dev, "%s vcp_ipi_send_compl failed. ret %d\n",
				 __func__, ret);
			mutex_unlock(&vcp_pw_clk_mutex);
			return ret;
		}
	}
	mutex_unlock(&vcp_pw_clk_mutex);

	return ret;
}

static int vcp_disable_pm_clk(struct mtk_vcp_device *vcp, enum feature_id id)
{
	int ret = 0;
	int i = 0;
	bool suspend_status = false;
	struct slp_ctrl_data ipi_data;

	mutex_lock(&vcp_pw_clk_mutex);
	read_poll_timeout_atomic(is_vcp_suspending,
				 suspend_status, !suspend_status,
				 USEC_PER_MSEC,
				 SUSPEND_WAIT_TIMEOUT_MS * USEC_PER_MSEC,
				 false, vcp);
	if (suspend_status) {
		dev_warn(vcp->dev, "%s blocked by vcp suspend, pwclkcnt(%d)\n",
			 __func__,
			 vcp->vcp_cluster->pwclkcnt);
		mutex_unlock(&vcp_pw_clk_mutex);
		return -ETIMEDOUT;
	}

	dev_dbg(vcp->dev, "%s id %d entered %d ready %d %d\n",
		__func__, id,
		vcp->vcp_cluster->pwclkcnt,
		is_vcp_ready_by_coreid(VCP_ID),
		is_vcp_ready_by_coreid(MMUP_ID));

	if (id != RTOS_FEATURE_ID) {
		ipi_data.cmd = SLP_WAKE_UNLOCK;
		ipi_data.feature = id;
		ret = vcp_ipi_send_compl(&vcp_ipidev, IPI_OUT_C_SLEEP_0,
					 &ipi_data, PIN_OUT_C_SIZE_SLEEP_0, 500);
		if (ret < 0) {
			dev_warn(vcp->dev, "%s vcp_ipi_send_compl failed. ret %d\n",
				 __func__, ret);
			mutex_unlock(&vcp_pw_clk_mutex);
			return ret;
		}
	}
	vcp->vcp_cluster->pwclkcnt--;

	if (vcp->vcp_cluster->pwclkcnt <= 0) {
		for (i = 0; i < NUM_FEATURE_ID; i++)
			dev_warn(vcp->dev, "%s Check feature id %d enable cnt %d\n",
				 __func__, feature_table[i].feature, feature_table[i].enable);
		vcp->vcp_cluster->pwclkcnt = 0;
	}
	mutex_unlock(&vcp_pw_clk_mutex);

	return 0;
}

static int mtk_vcp_suspend(struct device *dev)
{
	struct mtk_vcp_device *vcp = platform_get_drvdata(to_platform_device(dev));
	u32 i;

	/* the single-core layout registers no remoteproc */
	if (!vcp)
		return 0;

	mutex_lock(&vcp_A_notify_mutex);
	vcp_extern_notify(VCP_ID, VCP_EVENT_SUSPEND);
	vcp_extern_notify(MMUP_ID, VCP_EVENT_SUSPEND);
	mutex_unlock(&vcp_A_notify_mutex);

	mutex_lock(&vcp_pw_clk_mutex);
	if (!IS_ERR((void const *) vcp->vcp_cluster->vcp_rdy))
		dev_info(vcp->dev, "vcp suspend entered %d %d rdy %x\n",
			 vcp->vcp_cluster->pwclkcnt,
			 vcp->vcp_cluster->is_suspending,
			 readl(vcp->vcp_cluster->vcp_rdy + VLP_AO_RSVD7));
	else
		dev_info(vcp->dev, "vcp suspend entered %d %d\n",
			 vcp->vcp_cluster->pwclkcnt,
			 vcp->vcp_cluster->is_suspending);
	if ((!vcp->vcp_cluster->is_suspending) &&
	     vcp->vcp_cluster->pwclkcnt) {
		vcp->vcp_cluster->is_suspending = true;

		vcp_wait_ready_sync(vcp);
		flush_workqueue(vcp_workqueue);

		mutex_lock(&vcp_ready_mutex);
		for (i = 0; i < VCP_CORE_TOTAL; i++)
			vcp_ready[i] = 0;
		mutex_unlock(&vcp_ready_mutex);

		vcp_wait_suspend_resume(vcp, true);
		vcp_wait_core_stop(vcp, VCP_ID);
		vcp_wait_core_stop(vcp, MMUP_ID);
		vcp_wait_awake_count(vcp);

		/*
		 * Nothing powers MM_PROC off before this returns: runtime PM
		 * is disabled in the noirq phase, and genpd drops the domain
		 * only after this callback. So the runtime PM reference taken
		 * at probe stays, and the ready bit cannot have cleared yet.
		 */
	}
	vcp->vcp_cluster->is_suspending = true;
	mutex_unlock(&vcp_pw_clk_mutex);

	return 0;
}

static int mtk_vcp_resume(struct device *dev)
{
	struct mtk_vcp_device *vcp = platform_get_drvdata(to_platform_device(dev));

	if (!vcp)
		return 0;

	mutex_lock(&vcp_pw_clk_mutex);
	if (!IS_ERR((void const *) vcp->vcp_cluster->vcp_rdy))
		dev_info(vcp->dev, "vcp resume entered %d %d rdy %x\n",
			 vcp->vcp_cluster->pwclkcnt,
			 vcp->vcp_cluster->is_suspending,
			 readl(vcp->vcp_cluster->vcp_rdy + VLP_AO_RSVD7));
	else
		dev_info(vcp->dev, "vcp resume entered %d %d\n",
			 vcp->vcp_cluster->pwclkcnt,
			 vcp->vcp_cluster->is_suspending);

	if (vcp->vcp_cluster->is_suspending &&
	    vcp->vcp_cluster->pwclkcnt) {
		/*
		 * The ready bit lives in the always-on VLP block: the firmware
		 * sets it at boot and nothing clears it, so it survives
		 * MM_PROC going dormant. The firmware brings its own state
		 * back from a dormant MM_PROC (warm boot) and answers the
		 * resume handshake below, so the driver restarts nothing.
		 */
		vcp_wait_rdy_signal(vcp, true);
		vcp_wait_suspend_resume(vcp, false);
	}
	vcp->vcp_cluster->is_suspending = false;
	mutex_unlock(&vcp_pw_clk_mutex);

	mutex_lock(&vcp_A_notify_mutex);
	vcp_extern_notify(MMUP_ID, VCP_EVENT_RESUME);
	vcp_extern_notify(VCP_ID, VCP_EVENT_RESUME);
	mutex_unlock(&vcp_A_notify_mutex);

	return 0;
}

static phys_addr_t vcp_get_reserve_mem_phys(enum vcp_reserve_mem_id_t id)
{
	if (id >= 0 && id < NUMS_MEM_ID)
		return vcp_reserve_mblock[id].start_phys;

	return 0;
}

static dma_addr_t vcp_get_reserve_mem_iova(enum vcp_reserve_mem_id_t id)
{
	if (id >= 0 && id < NUMS_MEM_ID)
		return vcp_reserve_mblock[id].start_iova;

	return 0;
}

static void __iomem *vcp_get_reserve_mem_virt(enum vcp_reserve_mem_id_t id)
{
	if (id >= 0 && id < NUMS_MEM_ID)
		return vcp_reserve_mblock[id].start_virt;

	return NULL;
}

static u32 vcp_get_reserve_mem_size(enum vcp_reserve_mem_id_t id)
{
	if (id >= 0 && id < NUMS_MEM_ID)
		return vcp_reserve_mblock[id].size;

	return 0;
}

static void __iomem *vcp_get_internal_sram_virt(struct mtk_vcp_device *vcp)
{
	return vcp->vcp_cluster->sram_base;
}

static void vcp_free_shared_memory(struct mtk_vcp_device *vcp);

static void vcp_rmem_release(void *data)
{
	of_reserved_mem_device_release(data);
}

static int vcp_reserve_memory_ioremap(struct mtk_vcp_device *vcp)
{
#define MEMORY_TBL_ELEM_NUM (2)
	u32 num = (u32)(sizeof(vcp_reserve_mblock)
			/ sizeof(vcp_reserve_mblock[0]));
	enum vcp_reserve_mem_id_t id;
	u32 vcp_mem_num = 0;
	u32 i = 0, m_idx = 0, m_size = 0;
	u32 offset;
	struct device_node *rmem_node, *shm_node;
	struct resource res;
	struct iommu_domain *domain;
	void __iomem *share_memory_virt;
	phys_addr_t mblock_start_phys, rtos_phys;
	dma_addr_t rtos_iova;
	void __iomem *rtos_virt;
	size_t rtos_size;
	dma_addr_t share_memory_iova;
	size_t share_memory_size;
	size_t mblock_start_size;
	int ret;

	if (num != NUMS_MEM_ID) {
		dev_err(vcp->dev, "actual memory num(%u) is not match mem ID table (%u)\n",
			num, NUMS_MEM_ID);
		WARN_ON(1);
		return -EINVAL;
	}

	rmem_node = of_parse_phandle(vcp->dev->of_node, "memory-region", 0);
	if (!rmem_node) {
		dev_err(vcp->dev, "No reserved memory region found.\n");
		return -EINVAL;
	}

	ret = of_address_to_resource(rmem_node, 0, &res);
	of_node_put(rmem_node);
	if (ret) {
		dev_err(vcp->dev, "failed to parse reserved memory: %d\n", ret);
		return ret;
	}

	mblock_start_phys = (phys_addr_t)res.start;
	mblock_start_size = (u32)resource_size(&res);

	/* Set reserved memory table */
	vcp_mem_num = of_property_count_u32_elems(vcp->dev->of_node, "vcp-mem-tbl")
		      / MEMORY_TBL_ELEM_NUM;
	if (vcp_mem_num <= 0) {
		dev_info(vcp->dev, "vcp-mem-tbl not found\n");
		vcp_mem_num = 0;
	}

	for (i = 0; i < vcp_mem_num; i++) {
		ret = of_property_read_u32_index(vcp->dev->of_node, "vcp-mem-tbl",
						 i * MEMORY_TBL_ELEM_NUM, &m_idx);
		if (ret) {
			dev_err(vcp->dev, "cannot get memory index(%d)\n", i);
			return -EINVAL;
		}

		ret = of_property_read_u32_index(vcp->dev->of_node, "vcp-mem-tbl",
						 (i * MEMORY_TBL_ELEM_NUM) + 1, &m_size);
		if (ret) {
			dev_err(vcp->dev, "Cannot get memory size(%d)(%d)\n", i, m_idx);
			return -EINVAL;
		}

		if (m_idx >= NUMS_MEM_ID) {
			dev_dbg(vcp->dev, "skip unexpected index, %d\n", m_idx);
			continue;
		}

		vcp_reserve_mblock[m_idx].size = m_size;
		dev_dbg(vcp->dev, "reserved: <%d  %d>\n", m_idx, m_size);
	}

	rtos_size = vcp_reserve_mblock[VCP_RTOS_MEM_ID].size;
	if (!rtos_size || rtos_size > mblock_start_size) {
		dev_err(vcp->dev, "RTOS size 0x%zx does not fit the reserved 0x%zx\n",
			rtos_size, mblock_start_size);
		return -EINVAL;
	}

	/*
	 * The firmware's VCP-core DRAM code is linked at core address
	 * 0x00800000 (vcp.img file offsets 0xaa8c6/0xaa8d2: "lui a0,0x853",
	 * "addi a0,a0,1949" build 0x85379d, the "[smi][dbg]" string at file
	 * offset 0xaa99d, section offset 0x5379d), and its boot code maps
	 * that window from ap_dram_start in 128 MiB units (file offset
	 * 0x10074: "lw a0,20(zero)" of the region info, then
	 * "srli a2,a0,27" into remap register 0x2127005c). The low 27 bits
	 * pass through, so the RTOS image must start at an address congruent
	 * to IMG_MEMORY_STATIC_IOVA modulo 128 MiB. (The MMUP core remaps in
	 * 1 MiB units and needs nothing more.)
	 *
	 * With an IOMMU, the image goes at IMG_MEMORY_STATIC_IOVA, backed by
	 * the start of the reserved memory, as ChromeOS does. Without one
	 * the VCP sees physical addresses, so the image goes at the lowest
	 * address in the reserved memory that is congruent.
	 */
	domain = iommu_get_domain_for_dev(vcp->dev);
	if (domain) {
		rtos_phys = mblock_start_phys;
		rtos_iova = IMG_MEMORY_STATIC_IOVA;
	} else {
		rtos_phys = mblock_start_phys +
			    ((IMG_MEMORY_STATIC_IOVA - mblock_start_phys) &
			     (VCP_DRAM_REMAP_ALIGN - 1));
		if (rtos_phys - mblock_start_phys + rtos_size > mblock_start_size)
			return dev_err_probe(vcp->dev, -ENOSPC,
					     "no IOMMU: RTOS image (0x%zx) does not fit in %pa+0x%zx at an address congruent to %#llx modulo 128 MiB\n",
					     rtos_size, &mblock_start_phys,
					     mblock_start_size,
					     (unsigned long long)IMG_MEMORY_STATIC_IOVA);
		rtos_iova = rtos_phys;
		dev_info(vcp->dev, "no IOMMU: RTOS image at physical %pa\n",
			 &rtos_phys);
	}

	vcp_reserve_mblock[VCP_RTOS_MEM_ID].start_phys = rtos_phys;
	rtos_virt = devm_ioremap(vcp->dev, rtos_phys, rtos_size);
	if (!rtos_virt)
		return -ENOMEM;
	vcp_reserve_mblock[VCP_RTOS_MEM_ID].start_virt = rtos_virt;

	if (domain) {
		ret = iommu_map(domain, rtos_iova, rtos_phys, rtos_size,
				IOMMU_READ | IOMMU_WRITE | IOMMU_PRIV, GFP_KERNEL);
		if (ret) {
			dev_err(vcp->dev, "%s iommu map fail, ret:%d.\n", __func__, ret);
			return ret;
		}
	}
	vcp_reserve_mblock[VCP_RTOS_MEM_ID].start_iova = rtos_iova;

	share_memory_size = 0;
	for (id = VDEC_MEM_ID; id < NUMS_MEM_ID; id++) {
		if (vcp_reserve_mblock[id].size == 0)
			continue;
		share_memory_size += vcp_reserve_mblock[id].size;
	}

	ret = dma_set_mask_and_coherent(vcp->dev, DMA_BIT_MASK(DMA_MAX_MASK_BIT));
	if (ret) {
		dev_err(vcp->dev, "64-bit DMA enable failed\n");
		if (domain)
			iommu_unmap(domain, rtos_iova, rtos_size);
		return ret;
	}

	/* a platform device carries its dma_parms; the setter returns void */
	dma_set_max_seg_size(vcp->dev, (u32)DMA_BIT_MASK(33));

	/*
	 * Both cores pass the shared block's address (GPR1, GPR2) through a
	 * fixed table of 128 MiB windows before they set their MPU, and the
	 * MMUP's table maps DRAM only from bus addresses 0x180000000 to
	 * 0x1ffffffff (vcp.img MMUP code 0x1585a, table at 0x1eb30; the MPU
	 * setup at 0x17a28 makes region 11 the block and regions 12 and 13
	 * the rest of 0x30000000-0xb0000000). Behind the IOMMU the block's
	 * IOVA lands there, as on ChromeOS. Without one, its physical address
	 * must, so it comes from the second memory-region, which the board
	 * allocates in that range. A no-map region never returns to the
	 * kernel, so it may stay mapped to the cores whatever happens here.
	 */
	vcp_mem_from_rmem = false;
	shm_node = domain ? NULL :
		   of_parse_phandle(vcp->dev->of_node, "memory-region", 1);
	if (shm_node) {
		struct reserved_mem *shm = of_reserved_mem_lookup(shm_node);

		of_node_put(shm_node);
		if (!shm || shm->size < share_memory_size)
			return dev_err_probe(vcp->dev, -EINVAL,
					     "shared memory region missing or below 0x%zx\n",
					     share_memory_size);
		vcp_mem_base_virt = devm_memremap(vcp->dev, shm->base,
						  share_memory_size, MEMREMAP_WC);
		if (IS_ERR(vcp_mem_base_virt)) {
			ret = PTR_ERR(vcp_mem_base_virt);
			vcp_mem_base_virt = NULL;
			return ret;
		}
		memset(vcp_mem_base_virt, 0, share_memory_size);
		share_memory_iova = shm->base;
		vcp_mem_from_rmem = true;
		/*
		 * Optional third memory-region: a VCP-reachable DMA pool for
		 * firmware-dereferenced encoder rate-control buffers when the
		 * encoder is behind an SMMU while the VCP stays in bypass.
		 */
		ret = of_reserved_mem_device_init_by_idx(vcp->dev,
							 vcp->dev->of_node, 2);
		if (!ret) {
			ret = devm_add_action_or_reset(vcp->dev,
						       vcp_rmem_release,
						       vcp->dev);
			if (ret)
				return ret;
		} else if (ret != -ENODEV && ret != -EINVAL) {
			return ret;
		}
	} else {
		/*
		 * Not device-managed: the VCP keeps using this block until its
		 * cores are held in reset, so vcp_free_shared_memory() frees
		 * it only then.
		 */
		vcp_mem_base_virt = dma_alloc_coherent(vcp->dev, share_memory_size,
						       &share_memory_iova, GFP_KERNEL);
		if (!vcp_mem_base_virt) {
			if (domain)
				iommu_unmap(domain, rtos_iova, rtos_size);
			return -ENOMEM;
		}
	}

	vcp_mem_base_iova = share_memory_iova;
	vcp_mem_size = share_memory_size;

	if (share_memory_iova < VCP_SHARED_WINDOW_START ||
	    share_memory_iova + share_memory_size >= VCP_SHARED_WINDOW_END) {
		dev_err(vcp->dev, "shared memory at %pad+0x%zx is outside the VCP DRAM windows [%#llx, %#llx)\n",
			&share_memory_iova, share_memory_size,
			VCP_SHARED_WINDOW_START, VCP_SHARED_WINDOW_END);
		/* the cores were never released here */
		vcp_free_shared_memory(vcp);
		return -ERANGE;
	}

	share_memory_virt = (void __iomem *)vcp_mem_base_virt;
	offset = 0;
	for (id = VDEC_MEM_ID; id < NUMS_MEM_ID; id++)  {
		if (vcp_reserve_mblock[id].size == 0)
			continue;

		/*
		 * Behind the IOMMU the shared regions come from the DMA
		 * allocator and need not be physically contiguous: they have
		 * no single physical address. Users take the IOVA or the CPU
		 * mapping.
		 */
		vcp_reserve_mblock[id].start_phys = vcp_mem_from_rmem ?
						    share_memory_iova + offset : 0;
		vcp_reserve_mblock[id].start_iova = share_memory_iova + offset;
		vcp_reserve_mblock[id].start_virt = share_memory_virt + offset;
		offset += (u32)vcp_reserve_mblock[id].size;

		dev_dbg(vcp->dev, "share memory [%d] pa:%pa, iova:%pa, virt:%p, len:0x%zx\n",
			id, &vcp_reserve_mblock[id].start_phys,
			&vcp_reserve_mblock[id].start_iova,
			vcp_reserve_mblock[id].start_virt,
			vcp_reserve_mblock[id].size);
	}

	return 0;
}

static void vcp_free_shared_memory(struct mtk_vcp_device *vcp)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(vcp->dev);

	if (vcp->vcp_cluster->cores_released) {
		if (vcp_mem_base_virt && !vcp_mem_from_rmem)
			dev_warn(vcp->dev, "VCP cores not in reset: keeping %zu bytes of shared memory at %pad\n",
				 vcp_mem_size, &vcp_mem_base_iova);
		return;
	}

	if (vcp_mem_base_virt) {
		if (!vcp_mem_from_rmem)
			dma_free_coherent(vcp->dev, vcp_mem_size,
					  vcp_mem_base_virt, vcp_mem_base_iova);
		vcp_mem_base_virt = NULL;
	}

	if (domain && vcp_reserve_mblock[VCP_RTOS_MEM_ID].size) {
		iommu_unmap(domain,
			    vcp_reserve_mblock[VCP_RTOS_MEM_ID].start_iova,
			    vcp_reserve_mblock[VCP_RTOS_MEM_ID].size);
		vcp_reserve_mblock[VCP_RTOS_MEM_ID].size = 0;
	}
}

static int vcp_A_register_feature(struct mtk_vcp_device *vcp, enum feature_id id)
{
	u32 i;
	int ret = 0;

	if (id >= NUM_FEATURE_ID) {
		dev_info(vcp->dev, "%s unsupported feature id %d\n",
			__func__, id);
		return -EINVAL;
	}
	mutex_lock(&vcp_feature_mutex);
	for (i = 0; i < NUM_FEATURE_ID; i++) {
		if (feature_table[i].feature == id)
			feature_table[i].enable++;
	}
	ret = vcp_enable_pm_clk(vcp, id);
	mutex_unlock(&vcp_feature_mutex);

	return ret;
}

static int vcp_A_deregister_feature(struct mtk_vcp_device *vcp, enum feature_id id)
{
	u32 i;
	int ret = 0;

	if (id >= NUM_FEATURE_ID) {
		dev_info(vcp->dev, "%s unsupported feature id %d\n",
			__func__, id);
		return -EINVAL;
	}
	mutex_lock(&vcp_feature_mutex);
	for (i = 0; i < NUM_FEATURE_ID; i++) {
		if (feature_table[i].feature == id) {
			if (feature_table[i].enable == 0) {
				dev_warn(vcp->dev, "%s unbalanced feature id %d enable cnt %d\n",
					__func__, id, feature_table[i].enable);
				mutex_unlock(&vcp_feature_mutex);
				return -EINVAL;
			}
			feature_table[i].enable--;
		}
	}
	ret = vcp_disable_pm_clk(vcp, id);
	mutex_unlock(&vcp_feature_mutex);

	return ret;
}

/*
 * acquire vcp lock flag, keep vcp awake
 * @param vcp_core_id: vcp core id
 * return  0 :get lock success
 *        -EINVAL :get lock timeout
 */
int vcp_awake_lock(void *vcp_core_id)
{
	enum vcp_core_id core_id = (enum vcp_core_id)(uintptr_t)vcp_core_id;
	unsigned long spin_flags;
	int *vcp_awake_count;

	if (core_id >= VCP_CORE_TOTAL)
		return -EINVAL;

	vcp_awake_count = (int *)&vcp_awake_counts[core_id];

	if (!is_vcp_ready_by_coreid(core_id))
		return -EINVAL;

	/* vcp unlock awake */
	spin_lock_irqsave(&vcp_awake_spinlock, spin_flags);

	/* vcp lock awake success*/
	*vcp_awake_count = *vcp_awake_count + 1;

	spin_unlock_irqrestore(&vcp_awake_spinlock, spin_flags);

	return 0;
}

/*
 * release vcp awake lock flag
 * @param vcp_core_id: vcp core id
 * return  0 :release lock success
 *        -EINVAL :release lock fail
 */
int vcp_awake_unlock(void *vcp_core_id)
{
	enum vcp_core_id core_id = (enum vcp_core_id)(uintptr_t)vcp_core_id;
	unsigned long spin_flags;
	int *vcp_awake_count;

	if (core_id >= VCP_CORE_TOTAL)
		return -EINVAL;

	vcp_awake_count = (int *)&vcp_awake_counts[core_id];

	if (!is_vcp_ready_by_coreid(core_id))
		return -EINVAL;

	/* vcp unlock awake */
	spin_lock_irqsave(&vcp_awake_spinlock, spin_flags);
	if (*vcp_awake_count > 0)
		*vcp_awake_count = *vcp_awake_count - 1;

	/* spinlock context safe */
	spin_unlock_irqrestore(&vcp_awake_spinlock, spin_flags);

	return 0;
}

static void vcp_awake_init(void)
{
	vcp_reset_awake_counts();
}

static int mtk_vcp_start(struct rproc *rproc)
{
	struct mtk_vcp_device *vcp = (struct mtk_vcp_device *)rproc->priv;
	int ret;

	/* the load already set both cores' SW_RSTN; this is the secure half */
	vcp_reset_set(vcp, MTK_TINYSYS_VCP_KERNEL_OP_RESET_SET, true, "VCP");
	vcp_reset_set(vcp, MTK_TINYSYS_MMUP_KERNEL_OP_RESET_SET, true, "MMUP");

	ret = vcp_A_register_feature(vcp, RTOS_FEATURE_ID);
	if (ret < 0) {
		dev_err(vcp->dev, "bootup fail\n");
		vcp_A_deregister_feature(vcp, RTOS_FEATURE_ID);
		/* reset_vcp() holds the cores on its own timeouts */
		if (vcp->vcp_cluster->cores_released)
			vcp_hold_cores(vcp);
	} else {
		dev_info(vcp->dev, "bootup successfully\n");
	}

	dev_info(vcp->dev, "%s core0 status: 0x%x, core1 status: 0x%x\n",
		 __func__,
		 readl(vcp->vcp_cluster->cfg + R_CORE0_STATUS),
		 readl(vcp->vcp_cluster->cfg + R_CORE1_STATUS));

	/* a VCP that never reported ready is not running */
	return ret < 0 ? ret : 0;
}

static int mtk_vcp_stop(struct rproc *rproc)
{
	struct mtk_vcp_device *vcp = (struct mtk_vcp_device *)rproc->priv;

	vcp_A_deregister_feature(vcp, RTOS_FEATURE_ID);

	mutex_lock(&vcp_A_notify_mutex);
	vcp_extern_notify(VCP_ID, VCP_EVENT_STOP);
	vcp_extern_notify(MMUP_ID, VCP_EVENT_STOP);
	mutex_unlock(&vcp_A_notify_mutex);

	/* MM_PROC is still powered: remove() drops it after rproc_del() */
	if (!vcp_hold_cores(vcp))
		return -EBUSY;

	return 0;
}

static const struct rproc_ops mtk_vcp_ops = {
	.load		= mtk_vcp_load,
	.start		= mtk_vcp_start,
	.stop		= mtk_vcp_stop,
};

static int vcp_ipi_mbox_init(struct mtk_vcp_device *vcp)
{
	int ret = 0;

	ret = vcp_ipi_table_init(&vcp_mboxdev, vcp->dev, MBOX_COUNT,
				 mt8196_vcp_send_pins, ARRAY_SIZE(mt8196_vcp_send_pins),
				 mt8196_vcp_recv_pins, ARRAY_SIZE(mt8196_vcp_recv_pins));
	if (ret) {
		dev_err(vcp->dev, "vcp_ipi_table_init failed, ret %d\n", ret);
		return ret;
	}

	ret = vcp_ipi_device_register(vcp->ipi_dev, VCP_IPI_COUNT, &vcp_mboxdev);
	if (ret) {
		dev_err(vcp->dev, "ipi_dev_register failed, ret %d\n", ret);
		vcp_ipi_table_free(&vcp_mboxdev);
		return ret;
	}

	return ret;
}

static int vcp_multi_core_init(struct device *dev, struct device_node *np,
			       struct mtk_vcp_of_cluster *vcp_cluster,
			       enum vcp_core_id core_id)
{
	int ret;

	ret = of_property_read_u32(np, "twohart", &vcp_cluster->twohart[core_id]);
	if (ret) {
		dev_err(dev, "%pOF: failed to read twohart property\n", np);
		return ret;
	}
	ret = of_property_read_u32(np, "sram-offset", &vcp_cluster->sram_offset[core_id]);
	if (ret) {
		dev_err(dev, "%pOF: failed to read sram-offset property\n", np);
		return ret;
	}

	vcp_cluster->vcp_ready_notify_wk[core_id].flags = core_id;

	return ret;
}

static bool vcp_is_single_core(struct platform_device *pdev,
			       struct mtk_vcp_of_cluster *vcp_cluster)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev_of_node(dev);
	u32 num_cores = 0;

	for_each_available_child_of_node_scoped(np, child) {
		if (of_device_is_compatible(child, "mediatek,vcp-core") ||
		    of_device_is_compatible(child, "mediatek,mmup-core"))
			num_cores++;
	}
	vcp_cluster->core_nums = num_cores;

	return num_cores < VCP_CORE_TOTAL ? true : false;
}

static int vcp_add_single_core(struct platform_device *pdev,
			       struct mtk_vcp_of_cluster *vcp_cluster)
{
	return 0;
}

static int vcp_add_multi_core(struct platform_device *pdev,
			      struct mtk_vcp_of_cluster *vcp_cluster)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev_of_node(dev);
	struct mtk_vcp_device *vcp;
	struct rproc *rproc;
	const struct mtk_vcp_of_data *vcp_of_data;
	const char *fw_name = "mediatek/mt8196/vcp.img";
	u32 core_id;
	int ret = 0;

	/*
	 * A distribution's image keeps its own name; a board whose DT names
	 * another file (our firmware package's) loads that one instead.
	 */
	of_property_read_string(np, "firmware-name", &fw_name);

	vcp_of_data = of_device_get_match_data(dev);
	rproc = devm_rproc_alloc(dev, np->name, &mtk_vcp_ops,
				 fw_name, sizeof(struct mtk_vcp_device));
	if (!rproc)
		return dev_err_probe(dev, -ENOMEM, "unable to allocate remoteproc\n");

	vcp  = rproc->priv;
	vcp->rproc = rproc;
	vcp->pdev = pdev;
	vcp->dev = dev;
	vcp->data = vcp_of_data;
	vcp->ipi_dev = &vcp_ipidev;
	vcp->ipi_ops = &mt8196_vcp_ipi_ops;
	vcp->vcp_cluster = vcp_cluster;

	rproc->auto_boot = true;
	rproc->sysfs_read_only = true;
	platform_set_drvdata(pdev, vcp);

	ret = vcp_reserve_memory_ioremap(vcp);
	if (ret) {
		dev_err(dev, "vcp_reserve_memory_ioremap failed ret = %d\n", ret);
		return ret;
	}

	for_each_available_child_of_node_scoped(np, child) {
		if (of_device_is_compatible(child, "mediatek,vcp-core"))
			ret = vcp_multi_core_init(dev, child, vcp_cluster, VCP_ID);
		else if (of_device_is_compatible(child, "mediatek,mmup-core"))
			ret = vcp_multi_core_init(dev, child, vcp_cluster, MMUP_ID);
		if (ret)
			goto free_shared;
	}

	ret = vcp_ipi_mbox_init(vcp);
	if (ret) {
		dev_err(dev, "Failed to init vcp ipi-mbox\n");
		goto free_shared;
	}

	ret = vcp->ipi_ops->ipi_register(vcp->ipi_dev, IPI_OUT_C_SLEEP_0,
					 NULL, NULL, &vcp->vcp_cluster->slp_ipi_ack_data);
	if (ret) {
		dev_err(dev, "Failed to register IPI_OUT_C_SLEEP_0\n");
		goto free_mbox;
	}

	ret = vcp->ipi_ops->ipi_register(vcp->ipi_dev, IPI_IN_VCP_READY_0,
					 vcp_A_ready_ipi_handler,
					 vcp, &vcp->vcp_cluster->msg_vcp_ready0);
	if (ret) {
		dev_err(dev, "Failed to register IPI_IN_VCP_READY_0\n");
		goto slp_ipi_unregister;
	}

	ret = vcp->ipi_ops->ipi_register(vcp->ipi_dev, IPI_IN_VCP_READY_1,
					 vcp_A_ready_ipi_handler,
					 vcp, &vcp->vcp_cluster->msg_vcp_ready1);
	if (ret) {
		dev_err(dev, "Failed to register IPI_IN_VCP_READY_1\n");
		goto vcp0_ready_ipi_unregister;
	}

	vcp_awake_init();
	vcp_workqueue = create_singlethread_workqueue("VCP_WQ");
	if (!vcp_workqueue) {
		ret = -ENOMEM;
		goto vcp1_ready_ipi_unregister;
	}

	for (core_id = 0; core_id < VCP_CORE_TOTAL; core_id++) {
		vcp->vcp_cluster->vcp_ready_notify_wk[core_id].dev = dev;
		INIT_WORK(&vcp->vcp_cluster->vcp_ready_notify_wk[core_id].work, vcp_A_notify_ws);
	}

	ret = vcp_wdt_irq_init(vcp);
	if (ret)
		dev_err(dev, "vcp_wdt_irq_init failed\n");

	pm_runtime_get_sync(dev);

	ret = rproc_add(rproc);
	if (ret)
		goto rproc_err;
	return ret;

rproc_err:
	pm_runtime_put_sync(dev);
	destroy_workqueue(vcp_workqueue);
	vcp_workqueue = NULL;
vcp1_ready_ipi_unregister:
	vcp_mbox_ipi_unregister(vcp->ipi_dev, IPI_IN_VCP_READY_1);
vcp0_ready_ipi_unregister:
	vcp_mbox_ipi_unregister(vcp->ipi_dev, IPI_IN_VCP_READY_0);
slp_ipi_unregister:
	vcp_mbox_ipi_unregister(vcp->ipi_dev, IPI_OUT_C_SLEEP_0);
free_mbox:
	vcp_ipi_table_free(&vcp_mboxdev);
free_shared:
	/* the cores were never released here */
	vcp_free_shared_memory(vcp);
	return ret;
}

static int vcp_cluster_init(struct platform_device *pdev,
			    struct mtk_vcp_of_cluster *vcp_cluster)
{
	int ret;

	if (vcp_is_single_core(pdev, vcp_cluster))
		ret = vcp_add_single_core(pdev, vcp_cluster);
	else
		ret = vcp_add_multi_core(pdev, vcp_cluster);

	return ret;
}

static void vcp_unlink_mm_smmu(void *link)
{
	device_link_del(link);
}

/*
 * The MMUP firmware switches the MM infra power: a Linux vote on MM_INFRA1 is
 * a request it serves from an interrupt. The MM SMMU holds such a vote until
 * its noirq suspend, and the MMUP does not halt cleanly while one is held.
 * So the SMMU has to suspend before the VCP and resume after it. The link is
 * stateless: the SMMU probes, and works, long before this driver loads.
 */
static int vcp_link_mm_smmu(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "mediatek,mm-smmu", 0);
	struct platform_device *smmu;
	struct device_link *link;

	/*
	 * When the VCP is behind an IOMMU, the IOMMU core already links VCP
	 * as consumer of the SMMU; adding the reverse link would cycle.
	 */
	if (iommu_get_domain_for_dev(dev))
		return 0;

	if (!np || !of_device_is_available(np))
		return 0;

	smmu = of_find_device_by_node(np);
	if (!smmu)
		return -EPROBE_DEFER;

	link = device_link_add(&smmu->dev, dev, DL_FLAG_STATELESS);
	put_device(&smmu->dev);
	if (!link)
		return -EINVAL;

	return devm_add_action_or_reset(dev, vcp_unlink_mm_smmu, link);
}

static int vcp_device_probe(struct platform_device *pdev)
{
	struct resource *res;
	struct device *dev = &pdev->dev;
	struct mtk_vcp_of_cluster *vcp_cluster;
	int ret;

	ret = vcp_link_mm_smmu(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to link the MM SMMU\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	vcp_cluster = devm_kzalloc(dev, sizeof(*vcp_cluster), GFP_KERNEL);
	if (!vcp_cluster)
		return -ENOMEM;

	vcp_cluster->cfg = devm_platform_ioremap_resource_byname(pdev, "cfg");
	if (IS_ERR(vcp_cluster->cfg))
		return dev_err_probe(dev, PTR_ERR(vcp_cluster->cfg),
				     "Failed to parse and map cfg memory\n");

	/*
	 * The mailboxes themselves belong to the mtk-vcp-mailbox nodes; only
	 * the secure GPRs next to their init block are read here.
	 */
	vcp_cluster->mbox_init = devm_platform_ioremap_resource_byname(pdev, "mbox_init");
	if (IS_ERR(vcp_cluster->mbox_init))
		return dev_err_probe(dev, PTR_ERR(vcp_cluster->mbox_init),
				     "Failed to parse and map mbox_init memory\n");

	vcp_cluster->cfg_core = devm_platform_ioremap_resource_byname(pdev, "cfg_core");
	if (IS_ERR(vcp_cluster->cfg_core))
		return dev_err_probe(dev, PTR_ERR(vcp_cluster->cfg_core),
				     "Failed to parse and map cfg_core memory\n");

	vcp_cluster->vcp_rdy = devm_platform_ioremap_resource_byname(pdev, "vcp_vlp_ao_rsvd7");
	if (IS_ERR(vcp_cluster->vcp_rdy))
		return dev_err_probe(dev, PTR_ERR(vcp_cluster->vcp_rdy),
				     "Failed to parse and map vcp_rdy memory\n");

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	vcp_cluster->sram_base = devm_ioremap_resource(dev, res);
	if (IS_ERR(vcp_cluster->sram_base))
		return dev_err_probe(dev, PTR_ERR(vcp_cluster->sram_base),
				     "Failed to parse and map sram memory\n");
	vcp_cluster->sram_size = (u32)resource_size(res);

	return vcp_cluster_init(pdev, vcp_cluster);
}

static void vcp_device_remove(struct platform_device *pdev)
{
	struct mtk_vcp_device *vcp = platform_get_drvdata(pdev);

	if (!vcp)
		return;

	rproc_del(vcp->rproc);

	if (vcp_workqueue) {
		flush_workqueue(vcp_workqueue);
		destroy_workqueue(vcp_workqueue);
		vcp_workqueue = NULL;
	}

	vcp_mbox_ipi_unregister(vcp->ipi_dev, IPI_IN_VCP_READY_1);
	vcp_mbox_ipi_unregister(vcp->ipi_dev, IPI_IN_VCP_READY_0);
	vcp_mbox_ipi_unregister(vcp->ipi_dev, IPI_OUT_C_SLEEP_0);
	vcp_ipi_table_free(&vcp_mboxdev);
	/* rproc_del() stopped the cores, or left cores_released set */
	vcp_free_shared_memory(vcp);
	pm_runtime_put_sync(&pdev->dev);
}

static void vcp_device_shutdown(struct platform_device *pdev)
{
	struct mtk_vcp_device *vcp = platform_get_drvdata(pdev);
	u32 ret;
	int i;

	if (!vcp)
		return;

	mutex_lock(&vcp_ready_mutex);
	for (i = 0; i < VCP_CORE_TOTAL ; i++)
		vcp_ready[i] = 0;
	mutex_unlock(&vcp_ready_mutex);

	mutex_lock(&vcp_A_notify_mutex);
	vcp_extern_notify(VCP_ID, VCP_EVENT_STOP);
	vcp_extern_notify(MMUP_ID, VCP_EVENT_STOP);
	mutex_unlock(&vcp_A_notify_mutex);

	writel(GIPC_VCP_HART0_SHUT, vcp->vcp_cluster->cfg_core + R_GIPC_IN_SET);
	if (vcp->vcp_cluster->core_nums > VCP_ID) {
		ret = wait_core_hart_shutdown(vcp, VCP_ID);
		if (!ret) {
			dev_warn(&pdev->dev,
				 "wait VCP_ID core hart shutdown timeout\n");
		} else {
			writel(GIPC_MMUP_SHUT, vcp->vcp_cluster->cfg_core + R_GIPC_IN_SET);
		}
	}
}

static const struct mtk_vcp_of_data mt8196_of_data = {
	.vcp_is_ready = is_vcp_ready,
	.vcp_is_suspending = is_vcp_suspending,
	.vcp_register_notify = vcp_A_register_notify,
	.vcp_unregister_notify = vcp_A_unregister_notify,
	.vcp_register_feature = vcp_A_register_feature,
	.vcp_deregister_feature = vcp_A_deregister_feature,
	.vcp_get_mem_phys = vcp_get_reserve_mem_phys,
	.vcp_get_mem_iova = vcp_get_reserve_mem_iova,
	.vcp_get_mem_virt = vcp_get_reserve_mem_virt,
	.vcp_get_mem_size = vcp_get_reserve_mem_size,
	.vcp_get_sram_virt = vcp_get_internal_sram_virt,
};

static const struct dev_pm_ops mtk_vcp_rproc_pm_ops = {
	.suspend_noirq = mtk_vcp_suspend,
	.resume_noirq = mtk_vcp_resume,
};

static const struct of_device_id vcp_of_ids[] = {
	{ .compatible = "mediatek,mt8196-vcp", .data = &mt8196_of_data},
	{}
};
MODULE_DEVICE_TABLE(of, vcp_of_ids);

static struct platform_driver mtk_vcp_device = {
	.probe = vcp_device_probe,
	.remove = vcp_device_remove,
	.shutdown = vcp_device_shutdown,
	.driver = {
		.name = "mtk-vcp",
		.of_match_table = vcp_of_ids,
		.pm = pm_ptr(&mtk_vcp_rproc_pm_ops),
	},
};

module_platform_driver(mtk_vcp_device);

MODULE_DESCRIPTION("MediaTek VCP (Video Companion Processor) remoteproc driver");
MODULE_AUTHOR("Jjian Zhou <jjian.zhou@mediatek.com>");
MODULE_LICENSE("GPL");
