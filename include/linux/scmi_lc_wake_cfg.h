/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SCMI vendor protocol 0x81 "lc-wake-cfg" (Libre Computer).
 *
 * Served by the Amlogic open SCs and by crust on the Allwinner H5 (vendor
 * SCMI_LC_VENDOR "libre-computer", sub-vendor the SoC and core: gxl-m3,
 * g12a-m3, sm1-m3, g12b-m3, h5-ar100): the run-time wake configuration the SC
 * uses while the board sleeps.  The first setting is the IR wake list -- up to
 * SCMI_LC_WAKE_CFG_IR_MAX (frame, mask) pairs; the SC wakes on a decoded frame
 * for which (frame & mask) == (code & mask).  What a frame is depends on the
 * SC's decoder, which PROTOCOL_ATTRIBUTES names (enum
 * scmi_lc_wake_cfg_ir_encoding): the AO IR hardware decoder's 32-bit word,
 * which is NOT an rc-core scancode (meson-ir), or an rc-core scancode of one
 * protocol (sunxi-cir).
 *
 * Until an agent sets a list the SC uses its board default; U-Boot may set
 * one at boot, and the last writer before a suspend wins.
 */

#ifndef _LINUX_SCMI_LC_WAKE_CFG_H
#define _LINUX_SCMI_LC_WAKE_CFG_H

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/scmi_lc.h>
#include <linux/types.h>

#define SCMI_PROTOCOL_LC_WAKE_CFG	0x81

#define SCMI_LC_WAKE_CFG_IR_MAX		4

struct scmi_protocol_handle;

struct scmi_lc_wake_cfg_ir_list {
	u32 count; /* 0..SCMI_LC_WAKE_CFG_IR_MAX; 0 = IR never wakes */
	u32 code[SCMI_LC_WAKE_CFG_IR_MAX];
	u32 mask[SCMI_LC_WAKE_CFG_IR_MAX];
	bool origin_set; /* the list is a boot key the user set (1.1) */
};

/* PROTOCOL_ATTRIBUTES [15:12] (1.1; 0 from a 1.0 server): what a frame is */
enum scmi_lc_wake_cfg_ir_encoding {
	SCMI_LC_WAKE_CFG_IR_AO_NEC = 0,	/* the Amlogic AO decoder's word */
	SCMI_LC_WAKE_CFG_IR_NEC = 1,	/* rc-core NEC scancode */
	SCMI_LC_WAKE_CFG_IR_NECX = 2,	/* rc-core NECX scancode */
	SCMI_LC_WAKE_CFG_IR_RC6 = 3,	/* rc-core RC6 mode 0 / 6A-32 / MCE */
};

struct scmi_lc_wake_cfg_ir_info {
	u32 max;	/* most entries a list may hold; 0 = no IR messages */
	u32 encoding;	/* enum scmi_lc_wake_cfg_ir_encoding */
};

/*
 * HDMI-CEC wake (msgs 5/6, present when PROTOCOL_ATTRIBUTES bit 8 is set):
 * the SC wakes on User Control Pressed Power / Power Toggle / Power On to the
 * logical address the controller holds, and -- when it knows our physical
 * address -- on Set Stream Path / Routing Change to it.
 */
#define SCMI_LC_WAKE_CFG_CEC_ENABLE	BIT(0)
#define SCMI_LC_WAKE_CFG_CEC_PA_NONE	0xffff /* = CEC_PHYS_ADDR_INVALID */

struct scmi_lc_wake_cfg_cec {
	u32 flags;     /* SCMI_LC_WAKE_CFG_CEC_* */
	u32 phys_addr; /* [15:0], or SCMI_LC_WAKE_CFG_CEC_PA_NONE */
};

/*
 * Ethernet wake (msgs 7/8, present when PROTOCOL_ATTRIBUTES bit 9 is set;
 * the G12A/SM1 SC): ARM is the board's Wake-on-LAN arm the SC holds;
 * CONFIRM says the OS put the PHY into its wake configuration for the
 * coming power-off.  The SC keeps the PHY's supply and watches its wake pin
 * while off only when both are set.
 */
#define SCMI_LC_WAKE_CFG_ETH_ARM	BIT(0)
#define SCMI_LC_WAKE_CFG_ETH_CONFIRM	BIT(1)

/*
 * VAD wake (msgs 9/10, present when PROTOCOL_ATTRIBUTES bit 10 is set; the
 * SM1 SC): LISTEN says the OS left the VAD and its DRAM-fed input running
 * for the coming suspend.  That one sleep keeps DRAM out of self-refresh
 * and wakes on the VAD; the SC clears LISTEN when it ends.
 */
#define SCMI_LC_WAKE_CFG_VAD_LISTEN	BIT(0)

/*
 * PROTOCOL_ATTRIBUTES [23:16] (1.2): the sources the SC wakes on in suspend
 * and off whatever the OS armed, one bit each.
 */
enum scmi_lc_wake_cfg_held_source {
	SCMI_LC_WAKE_CFG_HELD_RTC,	/* the RTC alarm */
	SCMI_LC_WAKE_CFG_HELD_KEY,	/* the board's power key */
	SCMI_LC_WAKE_CFG_HELD_NUM
};

struct scmi_lc_wake_cfg_proto_ops {
	u32 (*held)(const struct scmi_protocol_handle *ph);
	void (*ir_info)(const struct scmi_protocol_handle *ph,
			struct scmi_lc_wake_cfg_ir_info *info);
	int (*ir_wake_set)(const struct scmi_protocol_handle *ph,
			   const struct scmi_lc_wake_cfg_ir_list *list);
	int (*ir_wake_get)(const struct scmi_protocol_handle *ph,
			   struct scmi_lc_wake_cfg_ir_list *list);
	int (*cec_wake_set)(const struct scmi_protocol_handle *ph,
			    const struct scmi_lc_wake_cfg_cec *cfg);
	int (*cec_wake_get)(const struct scmi_protocol_handle *ph,
			    struct scmi_lc_wake_cfg_cec *cfg);
	int (*eth_wake_set)(const struct scmi_protocol_handle *ph, u32 flags);
	int (*eth_wake_get)(const struct scmi_protocol_handle *ph, u32 *flags);
	int (*vad_wake_set)(const struct scmi_protocol_handle *ph, u32 flags);
};

/*
 * For consumers outside the SCMI bus (meson-ir, sunxi-cir, meson-ao-cec):
 * forwarded to the bound lc-wake-cfg client.  -ENODEV when no SC serves the
 * protocol, -EOPNOTSUPP when it serves no CEC messages.
 */
#if IS_REACHABLE(CONFIG_LC_SCMI_WAKE_CFG)
int lc_scmi_ir_wake_info(struct scmi_lc_wake_cfg_ir_info *info);
int lc_scmi_ir_wake_set(const struct scmi_lc_wake_cfg_ir_list *list);
int lc_scmi_ir_wake_get(struct scmi_lc_wake_cfg_ir_list *list);
int lc_scmi_cec_wake_set(const struct scmi_lc_wake_cfg_cec *cfg);
int lc_scmi_cec_wake_get(struct scmi_lc_wake_cfg_cec *cfg);
int lc_scmi_eth_wake_get(u32 *flags);
int lc_scmi_vad_wake_set(u32 flags);
#else
static inline int lc_scmi_ir_wake_info(struct scmi_lc_wake_cfg_ir_info *info)
{
	return -ENODEV;
}

static inline int lc_scmi_ir_wake_set(const struct scmi_lc_wake_cfg_ir_list *list)
{
	return -ENODEV;
}

static inline int lc_scmi_ir_wake_get(struct scmi_lc_wake_cfg_ir_list *list)
{
	return -ENODEV;
}

static inline int lc_scmi_cec_wake_set(const struct scmi_lc_wake_cfg_cec *cfg)
{
	return -ENODEV;
}

static inline int lc_scmi_cec_wake_get(struct scmi_lc_wake_cfg_cec *cfg)
{
	return -ENODEV;
}

static inline int lc_scmi_eth_wake_get(u32 *flags)
{
	return -ENODEV;
}

static inline int lc_scmi_vad_wake_set(u32 flags)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_SCMI_LC_WAKE_CFG_H */
