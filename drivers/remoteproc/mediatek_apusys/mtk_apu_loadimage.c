// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2024 MediaTek Inc.
 */

#include <linux/firmware.h>
#include <linux/minmax.h>
#include <linux/overflow.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include <linux/firmware/mediatek/mtk-apu.h>
#include <linux/remoteproc/mtk_apu.h>
#include <linux/remoteproc/mtk_apu_loadimage.h>

#include "mtk_apu_rproc.h"

#define MTK_APU_FW_HEADER_OFFSET	MTK_APU_PTIMG_OFFSET

static int mtk_apusys_rv_load_fw(struct apusys_secure_info_t *sec_info,
				 void *sec_mem_addr_va, struct mtk_apu *apu,
				 const struct firmware *fw)
{
	const void *part = fw->data + MTK_APU_FW_HEADER_OFFSET;
	const struct ptimg_hdr_t *hdr;
	bool have_pm = false, have_xm = false;
	size_t part_ofs, part_sz, off, next;
	u32 img_ofs, ce_sz;
	int ret;

	/* the partition is copied after the code buffer and sec_info */
	part_ofs = sec_info->up_code_buf_ofs + sec_info->up_code_buf_sz +
		   roundup(sizeof(*sec_info), APUSYS_FW_ALIGN);

	/* word 1 of the file: the size of the partition list after the header */
	part_sz = get_unaligned_le32(fw->data + 4);
	dev_dbg(apu->dev, "%s: apu_partition_sz is 0x%zx\n", __func__, part_sz);
	if (part_sz > fw->size - MTK_APU_FW_HEADER_OFFSET) {
		dev_err(apu->dev, "apusys image: partition size 0x%zx past the end (0x%zx)\n",
			part_sz, fw->size);
		return -EINVAL;
	}
	/* the offsets kept in sec_info are 32-bit */
	if (part_ofs > min_t(size_t, apu->resv_mem_size, U32_MAX) ||
	    part_sz > min_t(size_t, apu->resv_mem_size, U32_MAX) - part_ofs) {
		dev_err(apu->dev, "apusys image: partition size 0x%zx larger than reserved memory\n",
			part_sz);
		return -EINVAL;
	}

	/* walk the file; the offsets kept are those of the copy */
	off = 0;
	while ((ret = mtk_apu_ptimg_next(apu->dev, part, part_sz, off, &hdr, &next)) == 0) {
		/* fits: part_ofs + part_sz <= U32_MAX, checked above */
		u32 hdr_ofs = part_ofs + off;

		img_ofs = hdr_ofs + hdr->hdr_size;
		dev_dbg(apu->dev, "header at 0x%zx id %u hdr_size 0x%x img_size 0x%x\n",
			off, hdr->id, hdr->hdr_size, hdr->img_size);

		switch (hdr->id) {
		case PT_ID_APUSYS_FW:
			have_pm = true;
			sec_info->up_fw_ofs = img_ofs;
			sec_info->up_fw_sz = hdr->img_size;
			break;
		case PT_ID_APUSYS_XFILE:
			have_xm = true;
			sec_info->up_xfile_ofs = hdr_ofs;
			sec_info->up_xfile_sz = hdr->hdr_size + hdr->img_size;
			break;
		case PT_ID_MDLA_FW_BOOT:
			sec_info->mdla_fw_boot_ofs = img_ofs;
			sec_info->mdla_fw_boot_sz = hdr->img_size;
			break;
		case PT_ID_MDLA_FW_MAIN:
			sec_info->mdla_fw_main_ofs = img_ofs;
			sec_info->mdla_fw_main_sz = hdr->img_size;
			break;
		case PT_ID_MDLA_XFILE:
			sec_info->mdla_xfile_ofs = hdr_ofs;
			sec_info->mdla_xfile_sz = hdr->hdr_size + hdr->img_size;
			break;
		case PT_ID_MVPU_FW:
			sec_info->mvpu_fw_ofs = img_ofs;
			sec_info->mvpu_fw_sz = hdr->img_size;
			break;
		case PT_ID_MVPU_XFILE:
			sec_info->mvpu_xfile_ofs = hdr_ofs;
			sec_info->mvpu_xfile_sz = hdr->hdr_size + hdr->img_size;
			break;
		case PT_ID_MVPU_SEC_FW:
			sec_info->mvpu_sec_fw_ofs = img_ofs;
			sec_info->mvpu_sec_fw_sz = hdr->img_size;
			break;
		case PT_ID_MVPU_SEC_XFILE:
			sec_info->mvpu_sec_xfile_ofs = hdr_ofs;
			sec_info->mvpu_sec_xfile_sz = hdr->hdr_size + hdr->img_size;
			break;
		case PT_ID_CE_BIN:
			/* the CE copy is hdr_size + img_size bytes from the image start */
			if (check_add_overflow(hdr->hdr_size, hdr->img_size, &ce_sz) ||
			    ce_sz > part_sz - (off + hdr->hdr_size)) {
				dev_err(apu->dev, "apusys image: CE size 0x%x + 0x%x past the end (0x%zx)\n",
					hdr->hdr_size, hdr->img_size, part_sz);
				return -EINVAL;
			}
			sec_info->ce_bin_ofs = img_ofs;
			sec_info->ce_bin_sz = ce_sz;
			break;
		case PT_ID_CE_BIN_DUMMY:
			/* dummy image do nothing */
			break;
		default:
			dev_warn(apu->dev, "Ignore unknown APUSYS image %d\n", hdr->id);
			break;
		}
		off = next;
	}
	if (ret < 0)
		return ret;

	if (!have_pm || !have_xm) {
		dev_err(apu->dev, "APUSYS partition missing - PM: %d, XM: %d\n", have_pm, have_xm);
		return -ENOENT;
	}

	memcpy_toio(sec_mem_addr_va + part_ofs, part, part_sz);

	dev_dbg(apu->dev, "APUSYS part load finished: up_fw_ofs = 0x%x, up_xfile_ofs = 0x%x\n",
		sec_info->up_fw_ofs, sec_info->up_xfile_ofs);

	return 0;
}

static int mtk_apusys_rv_fill_sec_info(struct apusys_secure_info_t *sec_info,
				       const struct mtk_apu_plat_config *config,
				       uint64_t apusys_part_size, struct mtk_apu *apu)
{
	uint64_t coredump_buf_sz = 0, sec_mem_sz = 0;

	sec_info->up_code_buf_ofs = 0;
	apu->up_code_buf_sz = config->up_code_buf_sz;
	sec_info->up_code_buf_sz = config->up_code_buf_sz;
	dev_dbg(apu->dev, "%s: up_code_buf_sz is 0x%x\n", __func__, sec_info->up_code_buf_sz);

	sec_info->up_coredump_ofs = sec_info->up_code_buf_ofs + sec_info->up_code_buf_sz +
				    apusys_part_size - MTK_APU_FW_HEADER_OFFSET;
	sec_info->up_coredump_sz = config->up_coredump_buf_sz;
	dev_dbg(apu->dev, "%s: up_coredump_ofs is 0x%x, up_coredump_sz is 0x%x\n",
		__func__, sec_info->up_coredump_ofs, sec_info->up_coredump_sz);

	sec_info->mdla_coredump_ofs = sec_info->up_coredump_ofs + sec_info->up_coredump_sz;
	sec_info->mdla_coredump_sz = config->mdla_coredump_buf_sz;
	dev_dbg(apu->dev, "%s: mdla_coredump_ofs is 0x%x, mdla_coredump_sz is 0x%x\n",
		__func__, sec_info->mdla_coredump_ofs, sec_info->mdla_coredump_sz);

	sec_info->mvpu_coredump_ofs = sec_info->mdla_coredump_ofs + sec_info->mdla_coredump_sz;
	sec_info->mvpu_coredump_sz = config->mvpu_coredump_buf_sz;
	dev_dbg(apu->dev, "%s: mvpu_coredump_ofs is 0x%x, mvpu_coredump_sz is 0x%x\n",
		__func__, sec_info->mvpu_coredump_ofs, sec_info->mvpu_coredump_sz);

	sec_info->mvpu_sec_coredump_ofs = sec_info->mvpu_coredump_ofs + sec_info->mvpu_coredump_sz;
	sec_info->mvpu_sec_coredump_sz = config->mvpu_sec_coredump_buf_sz;
	dev_dbg(apu->dev, "%s: mvpu_sec_coredump_ofs is 0x%x, mvpu_sec_coredump_sz is 0x%x\n",
		__func__, sec_info->mvpu_sec_coredump_ofs, sec_info->mvpu_sec_coredump_sz);

	coredump_buf_sz = sec_info->up_coredump_sz + sec_info->mdla_coredump_sz +
			  sec_info->mvpu_coredump_sz + sec_info->mvpu_sec_coredump_sz +
			  config->ce_coredump_buf_sz;

	sec_mem_sz = roundup(apusys_part_size - MTK_APU_FW_HEADER_OFFSET +
			     sec_info->up_code_buf_sz + coredump_buf_sz,
			     MTK_APUSYS_SEC_MEM_ALIGN);
	if (sec_mem_sz > apu->resv_mem_size || sec_mem_sz > U32_MAX) {
		dev_err(apu->dev, "secure memory 0x%llx larger than reserved memory 0x%zx\n",
			sec_mem_sz, apu->resv_mem_size);
		return -EINVAL;
	}

	sec_info->total_sz = sec_mem_sz;

	return 0;
}

static bool mtk_apusys_rv_overlap(u64 a, u64 alen, u64 b, u64 blen)
{
	return alen && blen && a < b + blen && b < a + alen;
}

/* the firmware images moved into place, in copy order */
enum { SEC_UP_FW, SEC_MDLA_BOOT, SEC_MDLA_MAIN, SEC_MVPU, SEC_MVPU_SEC, SEC_CE, SEC_NUM };

static int mtk_apusys_rv_initialize_sec_buf(struct apusys_secure_info_t *sec_info,
					    void *sec_mem_addr_va, struct mtk_apu *apu)
{
	struct apusys_secure_info_t *sec_info_ptr =
		sec_mem_addr_va + sec_info->up_code_buf_ofs + sec_info->up_code_buf_sz;
	const u32 src[SEC_NUM] = {
		sec_info->up_fw_ofs, sec_info->mdla_fw_boot_ofs, sec_info->mdla_fw_main_ofs,
		sec_info->mvpu_fw_ofs, sec_info->mvpu_sec_fw_ofs, sec_info->ce_bin_ofs,
	};
	const u32 len[SEC_NUM] = {
		sec_info->up_fw_sz, sec_info->mdla_fw_boot_sz, sec_info->mdla_fw_main_sz,
		sec_info->mvpu_fw_sz, sec_info->mvpu_sec_fw_sz, sec_info->ce_bin_sz,
	};
	u64 dst[SEC_NUM], offset;
	int i, j;

	if (sec_info->up_fw_sz > sec_info->up_code_buf_sz) {
		dev_err(apu->dev, "apusys image: uP firmware 0x%x larger than its buffer 0x%x\n",
			sec_info->up_fw_sz, sec_info->up_code_buf_sz);
		return -EINVAL;
	}

	/* the uP firmware goes to the code buffer, the others after sec_info */
	dst[SEC_UP_FW] = sec_info->up_code_buf_ofs;
	offset = (u64)sec_info->up_code_buf_ofs + sec_info->up_code_buf_sz +
		 roundup(sizeof(struct apusys_secure_info_t), APUSYS_FW_ALIGN);
	for (i = SEC_MDLA_BOOT; i < SEC_NUM; i++) {
		dst[i] = offset;
		offset += len[i];
	}
	if (offset + sec_info->up_coredump_sz + sec_info->mdla_coredump_sz +
	    sec_info->mvpu_coredump_sz + sec_info->mvpu_sec_coredump_sz > sec_info->total_sz) {
		dev_err(apu->dev, "apusys image: sections do not fit the secure memory 0x%x\n",
			sec_info->total_sz);
		return -EINVAL;
	}
	/* a move may not overwrite an image that is still to be moved */
	for (i = 0; i < SEC_NUM; i++)
		for (j = i; j < SEC_NUM; j++)
			if (!(i == j && dst[i] == src[i]) &&
			    mtk_apusys_rv_overlap(dst[i], len[i], src[j], len[j])) {
				dev_err(apu->dev, "apusys image: section %d overlaps section %d\n",
					i, j);
				return -EINVAL;
			}

	sec_info_ptr->total_sz = sec_info->total_sz;
	for (i = 0; i < SEC_NUM; i++)
		memcpy(sec_mem_addr_va + dst[i], sec_mem_addr_va + src[i], len[i]);

	sec_info_ptr->up_code_buf_ofs = dst[SEC_UP_FW];
	sec_info_ptr->up_code_buf_sz = len[SEC_UP_FW];
	sec_info_ptr->mdla_fw_boot_ofs = dst[SEC_MDLA_BOOT];
	sec_info_ptr->mdla_fw_boot_sz = len[SEC_MDLA_BOOT];
	sec_info_ptr->mdla_fw_main_ofs = dst[SEC_MDLA_MAIN];
	sec_info_ptr->mdla_fw_main_sz = len[SEC_MDLA_MAIN];
	sec_info_ptr->mvpu_fw_ofs = dst[SEC_MVPU];
	sec_info_ptr->mvpu_fw_sz = len[SEC_MVPU];
	sec_info_ptr->mvpu_sec_fw_ofs = dst[SEC_MVPU_SEC];
	sec_info_ptr->mvpu_sec_fw_sz = len[SEC_MVPU_SEC];
	sec_info_ptr->ce_bin_ofs = dst[SEC_CE];
	sec_info_ptr->ce_bin_sz = len[SEC_CE];

	sec_info_ptr->up_coredump_ofs = offset;
	sec_info_ptr->up_coredump_sz = sec_info->up_coredump_sz;
	offset += sec_info->up_coredump_sz;

	sec_info_ptr->mdla_coredump_ofs = offset;
	sec_info_ptr->mdla_coredump_sz = sec_info->mdla_coredump_sz;
	offset += sec_info->mdla_coredump_sz;

	sec_info_ptr->mvpu_coredump_ofs = offset;
	sec_info_ptr->mvpu_coredump_sz = sec_info->mvpu_coredump_sz;
	offset += sec_info->mvpu_coredump_sz;

	sec_info_ptr->mvpu_sec_coredump_ofs = offset;
	sec_info_ptr->mvpu_sec_coredump_sz = sec_info->mvpu_sec_coredump_sz;

	return 0;
}

int mtk_apu_load(struct rproc *rproc, const struct firmware *fw)
{
	int ret = 0;
	struct apusys_secure_info_t *sec_info = NULL;
	unsigned int sec_mem_size = 0;
	size_t apusys_part_size = 0;
	struct mtk_apu *apu = rproc->priv;
	struct mtk_apu_plat_config config = apu->platdata->config;

	/* allocate sec_info memory */
	sec_info = kzalloc(sizeof(struct apusys_secure_info_t), GFP_KERNEL);
	if (!sec_info)
		return -ENOMEM;

	if (fw->size < MTK_APU_FW_HEADER_OFFSET) {
		dev_err(apu->dev, "apusys image: size 0x%zx smaller than its header\n", fw->size);
		ret = -EINVAL;
		goto err_apusys_rv_get_buf_sz;
	}
	apusys_part_size = fw->size;
	dev_dbg(apu->dev, "%s: apusys_part_size is 0x%zx\n", __func__, apusys_part_size);

	ret = mtk_apusys_rv_fill_sec_info(sec_info, &config, apusys_part_size, apu);
	if (ret) {
		dev_err(apu->dev, "%s: mtk_apusys_rv_fill_sec_info failed: %d\n", __func__, ret);
		goto err_apusys_rv_get_buf_sz;
	}

	ret = mtk_apusys_rv_load_fw(sec_info, apu->resv_mem_va, apu, fw);
	if (ret) {
		dev_err(apu->dev, "%s: mtk_apusys_rv_load_fw failed: %d\n", __func__, ret);
		goto err_apusys_rv_get_buf_sz;
	}

	ret = mtk_apusys_rv_initialize_sec_buf(sec_info, apu->resv_mem_va, apu);
	if (ret)
		goto err_apusys_rv_get_buf_sz;

	if (sec_info->ce_bin_sz) {
		ret = mtk_apu_rv_smc_call(apu->dev, MTK_APUSYS_KERNEL_OP_APUSYS_SETUP_CE_BIN, 0);
		if (ret) {
			dev_err(apu->dev, "%s: load ce bin failed, ret = %d\n", __func__, ret);
			goto err_apusys_rv_get_buf_sz;
		}
	}

	/* calc apu aee coredump mem info */
	sec_mem_size = sec_info->total_sz;

	/* set memory addr,size to mtk_apu */
	apu->apusys_sec_mem_start = apu->resv_mem_pa;
	apu->apusys_sec_mem_size = sec_mem_size;
	apu->apu_sec_mem_base = apu->resv_mem_va;
	dev_dbg(apu->dev, "%s: apu_apusys-rv_secure: start = 0x%llx, size = 0x%llx\n",
		__func__, apu->apusys_sec_mem_start, apu->apusys_sec_mem_size);

	kfree(sec_info);

	return ret;

err_apusys_rv_get_buf_sz:
	kfree(sec_info);

	return ret;
}
