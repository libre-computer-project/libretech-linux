// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/errno.h>
#include <linux/slab.h>
#include "linux/soc/mediatek/mtk_apu_device.h"
#include "apummu_cmn.h"
#include "apummu_import.h"

/*
 * Left out: the SLB (system level buffer) allocator. ChromeOS calls the
 * MediaTek SLBC driver here, slbc_request(), slbc_release() and
 * slbc_status() on uid UID_SH_APU (EXT), UID_AINR (RSV_S) or UID_APU
 * (GENERAL_S) with type TP_BUFFER. SLBC is not in this kernel, so every SLB
 * request or release fails with -EOPNOTSUPP, as ChromeOS's own slbc_ops.h
 * fallbacks do (-EDISABLED) when CONFIG_MTK_SLBC is off. Callers treat the
 * general SLB as optional; the EXT and RSV_S memory types are unavailable.
 */
static int apummu_slb_type_check(uint32_t type)
{
	switch (type) {
	case APUMMU_MEM_TYPE_EXT:
	case APUMMU_MEM_TYPE_RSV_S:
	case APUMMU_MEM_TYPE_GENERAL_S:
		return -EOPNOTSUPP;
	default:
		AMMU_LOG_ERR("Invalid type %u\n", type);
		return -EINVAL;
	}
}

int apummu_alloc_slb(uint32_t type, uint32_t size, uint32_t slb_wait_time,
			uint64_t *ret_addr, uint64_t *ret_size)
{
	return apummu_slb_type_check(type);
}

int apummu_free_slb(uint32_t type)
{
	return apummu_slb_type_check(type);
}

/* slbc_status() returns the SLB reference count: no SLB is ever held. */
int apummu_check_slb_status(uint32_t type)
{
	int ret = apummu_slb_type_check(type);

	return ret == -EOPNOTSUPP ? 0 : ret;
}
