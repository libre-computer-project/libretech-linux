/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_ROCKCHIP_OPP_H
#define __SOC_ROCKCHIP_OPP_H

#include <linux/kconfig.h>

struct device;

/* Which of the chip's voltage corrections belongs to the device */
enum rockchip_opp_part {
	ROCKCHIP_OPP_CPU,
	ROCKCHIP_OPP_GPU,
	ROCKCHIP_OPP_NPU,
};

/**
 * struct rockchip_opp_fix - what the OTP says about one part of the chip
 * @grade: speed grade, 0 for the slowest chips and those not known
 * @last_mhz: the last rate that Rockchip lists, or UINT_MAX
 * @min_mhz: first rate that needs more
 * @max_mhz: last rate that needs more
 * @add_uv: how much more
 * @floor_uv: the lowest voltage at any rate
 */
struct rockchip_opp_fix {
	unsigned int grade;
	unsigned int last_mhz;
	unsigned int min_mhz, max_mhz, add_uv;
	unsigned int floor_uv;
};

/* For drivers that select or depend on ROCKCHIP_OPP */
int rockchip_opp_read(struct device *dev, enum rockchip_opp_part part,
		      struct rockchip_opp_fix *fix);
int rockchip_opp_apply(struct device *dev, const struct rockchip_opp_fix *fix,
		       unsigned long running);

#if IS_REACHABLE(CONFIG_ROCKCHIP_OPP)
int rockchip_opp_adjust(struct device *dev, enum rockchip_opp_part part);
#else
static inline int rockchip_opp_adjust(struct device *dev, enum rockchip_opp_part part)
{
	return 0;
}
#endif

#endif
