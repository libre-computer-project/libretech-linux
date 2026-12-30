/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2024 MediaTek Inc.
 */

#ifndef __MTK_VCP_PUBLIC_H__
#define __MTK_VCP_PUBLIC_H__

#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/mtk_vcp_ipi.h>

#define VCP_SYNC_TIMEOUT_MS             (999)

/* vcp notify event */
enum VCP_NOTIFY_EVENT {
	VCP_EVENT_READY = 0,
	VCP_EVENT_STOP,
	VCP_EVENT_SUSPEND,
	VCP_EVENT_RESUME,
};

/* vcp reserve memory ID definition */
enum vcp_reserve_mem_id_t {
	VCP_RTOS_MEM_ID,
	VDEC_MEM_ID,
	VENC_MEM_ID,
	MMDVFS_VCP_MEM_ID,
	MMDVFS_MMUP_MEM_ID,
	MMQOS_MEM_ID,
	NUMS_MEM_ID,
};

/* vcp feature ID list */
enum feature_id {
	RTOS_FEATURE_ID,
	VDEC_FEATURE_ID,
	VENC_FEATURE_ID,
	GCE_FEATURE_ID,
	MMDVFS_MMUP_FEATURE_ID,
	MMDVFS_VCP_FEATURE_ID,
	MMDEBUG_FEATURE_ID,
	VMM_FEATURE_ID,
	VDISP_FEATURE_ID,
	MMQOS_FEATURE_ID,
	NUM_FEATURE_ID,
};

/* vcp ipi ID list */
enum {
	IPI_OUT_VDEC_1                 =  0,
	IPI_IN_VDEC_1                  =  1,
	IPI_OUT_C_SLEEP_0              =  2,
	IPI_OUT_TEST_0                 =  3,
	IPI_IN_VCP_READY_0             =  5,
	IPI_OUT_MMDVFS_VCP             =  9,
	IPI_IN_MMDVFS_VCP              = 10,
	IPI_OUT_MMQOS                  = 11,
	IPI_IN_MMQOS                   = 12,
	IPI_OUT_MMDEBUG                = 13,
	IPI_IN_MMDEBUG                 = 14,
	IPI_OUT_C_VCP_HWVOTER_DEBUG    = 15,
	IPI_OUT_VENC_0                 = 16,
	IPI_IN_VENC_0                  = 17,
	IPI_OUT_C_SLEEP_1              = 20,
	IPI_OUT_TEST_1                 = 21,
	IPI_OUT_LOGGER_CTRL_0          = 22,
	IPI_OUT_VCPCTL_1               = 23,
	IPI_IN_LOGGER_CTRL_0           = 25,
	IPI_IN_VCP_READY_1             = 26,
	IPI_OUT_LOGGER_CTRL_1          = 30,
	IPI_IN_LOGGER_CTRL_1           = 31,
	IPI_OUT_VCPCTL_0               = 32,
	IPI_OUT_MMDVFS_MMUP            = 33,
	IPI_IN_MMDVFS_MMUP             = 34,
	IPI_OUT_VDISP                  = 35,
	VCP_IPI_COUNT,
};

struct mtk_vcp_ipi_ops {
	int (*ipi_send)(struct mtk_ipi_device *ipidev, u32 ipi_id,
			void *data, u32 len, u32 timeout_ms);
	int (*ipi_send_compl)(struct mtk_ipi_device *ipidev, u32 ipi_id,
			      void *data, u32 len, u32 timeout_ms);
	int (*ipi_register)(struct mtk_ipi_device *ipidev, int ipi_id,
			    mbox_pin_cb_t cb, void *prdata, void *msg);
	int (*ipi_unregister)(struct mtk_ipi_device *ipidev, int ipi_id);
};

struct mtk_vcp_of_cluster;

struct mtk_vcp_device {
	struct platform_device *pdev;
	struct device *dev;
	struct rproc *rproc;
	struct mtk_ipi_device *ipi_dev;
	struct mtk_vcp_of_cluster *vcp_cluster;
	const struct mtk_vcp_of_data *data;
	const struct mtk_vcp_ipi_ops *ipi_ops;
};

struct mtk_vcp_of_data {
	bool (*vcp_is_ready)(enum feature_id id);
	bool (*vcp_is_suspending)(struct mtk_vcp_device *vcp);
	void (*vcp_register_notify)(enum feature_id id, struct notifier_block *nb);
	void (*vcp_unregister_notify)(enum feature_id id, struct notifier_block *nb);
	int (*vcp_register_feature)(struct mtk_vcp_device *vcp, enum feature_id id);
	int (*vcp_deregister_feature)(struct mtk_vcp_device *vcp, enum feature_id id);
	phys_addr_t (*vcp_get_mem_phys)(enum vcp_reserve_mem_id_t id);
	dma_addr_t (*vcp_get_mem_iova)(enum vcp_reserve_mem_id_t id);
	void __iomem *(*vcp_get_mem_virt)(enum vcp_reserve_mem_id_t id);
	uint32_t (*vcp_get_mem_size)(enum vcp_reserve_mem_id_t id);
	void __iomem *(*vcp_get_sram_virt)(struct mtk_vcp_device *vcp);
};

struct mtk_vcp_device *vcp_get(struct platform_device *pdev);
void vcp_put(struct mtk_vcp_device *vcp);
struct mtk_ipi_device *vcp_get_ipidev(struct mtk_vcp_device *vcp);

/*
 * These inline functions are intended for user drivers that are loaded
 * earlier than the VCP driver, or for built-in drivers that cannot access
 * the symbols of VDP module.
 */
static inline struct mtk_vcp_device *mtk_vcp_get_by_phandle(phandle phandle)
{
	struct rproc *rproc = NULL;

	rproc = rproc_get_by_phandle(phandle);
	if (IS_ERR_OR_NULL(rproc))
		return NULL;

	return rproc->priv;
}
#endif
