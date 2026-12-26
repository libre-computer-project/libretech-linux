/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Amlogic G12A/SM1 VDIN TrustZone unlock.
 *
 * VDIN's security words (VIU_SECURE_REG, VDIN0/1_SEC, PREG_VPU_SECURE0/1 and
 * five VIU-B words) are writable only from the secure world, and VDIN writes
 * nothing to DDR until they are opened. The SIP SMC VDIN_SECURE_CFG opens them
 * with the vendor BL31's values; on our chain the handler is in TF-A
 * plat/amlogic/g12a (aml_plat_vdin_secure_cfg).
 *
 * The VIU-B clock (HHI_VPU_CLKB_CNTL, the "viu-b" clock) must be running when
 * it is called: the handler writes the VIU-B words only then, and VDIN keeps
 * writing zeros without them.
 */
#ifndef __MESON_VDIN_H
#define __MESON_VDIN_H

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/types.h>

#define MESON_SIP_VDIN_SECURE_CFG	0x8200008d

/*
 * The handler's x0: VIU_SECURE_REG << 32 | (VIU-B words written ? BIT(31) : 0)
 * | PREG_VPU_SECURE0; all ones when it refused (VPU domain off, VAPB ungated);
 * SMC_UNK on a BL31 without the handler.
 */
#define MESON_VDIN_SECURE_VIUB_WRITTEN	BIT_ULL(31)

static inline u64 meson_vdin_secure_cfg(void)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MESON_SIP_VDIN_SECURE_CFG, 0, 0, 0, 0, 0, 0, 0, &res);
	return res.a0;
}

/* True when the handler ran and wrote the VIU-B words, so VDIN can write DDR. */
static inline bool meson_vdin_secure_open(u64 res)
{
	return res != ~0ULL && res != (u64)(s64)SMCCC_RET_NOT_SUPPORTED &&
	       (res & MESON_VDIN_SECURE_VIUB_WRITTEN);
}

#endif /* __MESON_VDIN_H */
