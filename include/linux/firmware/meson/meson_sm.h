/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 Endless Mobile, Inc.
 * Author: Carlo Caione <carlo@endlessm.com>
 */

#ifndef _MESON_SM_FW_H_
#define _MESON_SM_FW_H_

enum {
	SM_EFUSE_READ,
	SM_EFUSE_WRITE,
	SM_EFUSE_USER_MAX,
	SM_GET_CHIP_ID,
	SM_TEST_N_DIR,
	SM_THERMAL_CALIB_READ,
	SM_A1_PWRC_SET,
	SM_A1_PWRC_GET,
	SM_PWM_I2C_SET,
	SM_HDMIRX_REG_WRITE,
	SM_SEC_REG_READ,
	SM_SEC_REG_WRITE,
};

struct meson_sm_firmware;

int meson_sm_call(struct meson_sm_firmware *fw, unsigned int cmd_index,
		  s32 *ret, u32 arg0, u32 arg1, u32 arg2, u32 arg3, u32 arg4);
int meson_sm_call_write(struct meson_sm_firmware *fw, void *buffer,
			unsigned int b_size, unsigned int cmd_index, u32 arg0,
			u32 arg1, u32 arg2, u32 arg3, u32 arg4);
int meson_sm_call_read(struct meson_sm_firmware *fw, void *buffer,
		       unsigned int bsize, unsigned int cmd_index, u32 arg0,
		       u32 arg1, u32 arg2, u32 arg3, u32 arg4);
struct meson_sm_firmware *meson_sm_get(struct device_node *firmware_node);
int meson_sm_get_thermal_calib(struct meson_sm_firmware *fw, u32 *trim_info,
			       u32 tsensor_id);

#define MESON_SM_SERIAL_SIZE	12
int meson_sm_get_serial(struct meson_sm_firmware *fw, u8 *serial);

struct arm_smccc_1_2_regs;
int meson_sm_call_smc64(struct meson_sm_firmware *fw,
			struct arm_smccc_1_2_regs *regs, const void *in,
			size_t in_len, void *out, size_t out_len);

#endif /* _MESON_SM_FW_H_ */
