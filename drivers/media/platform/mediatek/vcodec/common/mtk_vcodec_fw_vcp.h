/* SPDX-License-Identifier: GPL-2.0 */

#ifndef _MTK_VCODEC_FW_VCP_H_
#define _MTK_VCODEC_FW_VCP_H_

#include <linux/types.h>

#include "mtk_vcodec_fw.h"

/* The decoder's region of the VCP shared memory: LAT VSI, then core VSI */
#define VCODEC_VSI_LEN		0x2000

/* Firmware tables after the two VSIs, as offsets into the region */
#define VCODEC_VP9_FRAME_CTX_START	(2 * VCODEC_VSI_LEN)
#define VCODEC_AV1_TABLE_START		(VCODEC_VSI_LEN + 0x3000)

/* DRAM that the VCP firmware can dereference: see mtk_vcodec_vcp_reachable() */
#define VCODEC_VCP_DRAM_START	0x180000000ULL
#define VCODEC_VCP_DRAM_END	0x200000000ULL
/* bits of a DRAM address that the firmware's map keeps */
#define VCODEC_VCP_WINDOW_MASK	0x0fffffff

/* IPI ids carried in the messages on the VDEC and VENC mailbox pins */
enum mtk_vcodec_vcp_ipi {
	VCP_IPI_ENCODER,
	VCP_IPI_LAT_DECODER,
	VCP_IPI_CORE_DECODER,
	VCP_IPI_MAX,
};

#if IS_ENABLED(CONFIG_VIDEO_MEDIATEK_VCODEC_VCP)
void *mtk_vcodec_vcp_get_vsi(struct mtk_vcodec_fw *fw, bool is_lat);
dma_addr_t mtk_vcodec_vcp_get_shared_iova(struct mtk_vcodec_fw *fw);
void *mtk_vcodec_vcp_get_table(struct mtk_vcodec_fw *fw, u32 offset, size_t size);
void *mtk_vcodec_vcp_get_venc_vsi(struct mtk_vcodec_fw *fw, u32 fw_addr, size_t size);
bool mtk_vcodec_vcp_reachable(dma_addr_t addr, size_t size);
struct device *mtk_vcodec_vcp_get_dev(struct mtk_vcodec_fw *fw);
#else
static inline void *mtk_vcodec_vcp_get_vsi(struct mtk_vcodec_fw *fw, bool is_lat)
{
	return NULL;
}

static inline dma_addr_t mtk_vcodec_vcp_get_shared_iova(struct mtk_vcodec_fw *fw)
{
	return 0;
}

static inline void *mtk_vcodec_vcp_get_table(struct mtk_vcodec_fw *fw, u32 offset,
					     size_t size)
{
	return NULL;
}

static inline void *mtk_vcodec_vcp_get_venc_vsi(struct mtk_vcodec_fw *fw, u32 fw_addr,
						size_t size)
{
	return NULL;
}

static inline bool mtk_vcodec_vcp_reachable(dma_addr_t addr, size_t size)
{
	return false;
}

static inline struct device *mtk_vcodec_vcp_get_dev(struct mtk_vcodec_fw *fw)
{
	return NULL;
}
#endif /* CONFIG_VIDEO_MEDIATEK_VCODEC_VCP */

#endif /* _MTK_VCODEC_FW_VCP_H_ */
