// SPDX-License-Identifier: GPL-2.0
/*
 * SCMI vendor protocol 0x81 "lc-wake-cfg" (Libre Computer)
 *
 * The wake configuration of the Amlogic open SCs (scp-firmware
 * mod_gxl_lc_wake_cfg.c) and of crust on the Allwinner H5 (IR only):
 *
 *   id 0  PROTOCOL_VERSION
 *   id 1  PROTOCOL_ATTRIBUTES         -> [7:0] most IR entries per SET,
 *                                        [15:12] their encoding (1.1),
 *                                        [23:16] the held sources (1.2)
 *   id 2  PROTOCOL_MESSAGE_ATTRIBUTES
 *   id 3  IR_WAKE_SET  count, code[4], mask[4]   (fixed 36 B); count bit 31
 *                      says the list is a boot key the user set (1.1)
 *   id 4  IR_WAKE_GET  -> count, code[4], mask[4], as set
 *   id 5  CEC_WAKE_SET flags, phys_addr          (GXL)
 *   id 6  CEC_WAKE_GET -> flags, phys_addr
 *   id 7  ETH_WAKE_SET flags                     (G12A/SM1 SC)
 *   id 8  ETH_WAKE_GET -> flags
 *
 * The board DT describes it as a protocol@81 child of the SCMI node
 * (dt-bindings firmware/libretech,scmi.yaml), and the client binds only on
 * firmware reporting vendor "libre-computer", whatever its sub-vendor (NXP's
 * 0x81 is BBM).  An SC built before scp-firmware d6357408 reports an older
 * vendor spelling and gets no lc-wake-cfg device.  The client below exports
 * the calls to meson-ir and sunxi-cir, which turn rc-core's wakeup filter into
 * a list.
 */

#define pr_fmt(fmt) "SCMI lc-wake-cfg - " fmt

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_wakekey.h>
#include <linux/pm_wakeup.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/scmi_protocol.h>
#include <linux/scmi_lc_wake_cfg.h>
#include <linux/suspend.h>
#include <uapi/linux/input-event-codes.h>

#include "../../protocols.h"

#define SCMI_PROTOCOL_SUPPORTED_VERSION		0x10002
#define LC_WAKE_CFG_VERSION_HELD		0x10002

enum scmi_lc_wake_cfg_protocol_cmd {
	LC_WAKE_CFG_IR_WAKE_SET = 0x3,
	LC_WAKE_CFG_IR_WAKE_GET = 0x4,
	LC_WAKE_CFG_CEC_WAKE_SET = 0x5,
	LC_WAKE_CFG_CEC_WAKE_GET = 0x6,
	LC_WAKE_CFG_ETH_WAKE_SET = 0x7,
	LC_WAKE_CFG_ETH_WAKE_GET = 0x8,
	LC_WAKE_CFG_VAD_WAKE_SET = 0x9,
	LC_WAKE_CFG_VAD_WAKE_GET = 0xa,
};

/*
 * PROTOCOL_ATTRIBUTES: [7:0] IR list length; bit 8 the CEC messages exist;
 * bit 9 the Ethernet messages exist (the G12A/SM1 SC, g12a_lc_wake_cfg.h);
 * [15:12] the IR frame encoding (1.1); [23:16] the held sources (1.2).
 */
#define LC_WAKE_CFG_ATTR_IR_MAX		GENMASK(7, 0)
#define LC_WAKE_CFG_ATTR_IR_ENCODING	GENMASK(15, 12)
#define LC_WAKE_CFG_ATTR_HELD		GENMASK(23, 16)
/* IR_WAKE_GET count */
#define LC_WAKE_CFG_IR_COUNT		GENMASK(7, 0)
#define LC_WAKE_CFG_IR_ORIGIN_SET	BIT(31)
#define LC_WAKE_CFG_ATTR_CEC		BIT(8)
#define LC_WAKE_CFG_ATTR_ETH		BIT(9)
#define LC_WAKE_CFG_ATTR_VAD		BIT(10)
#define LC_WAKE_CFG_ETH_ALL		(SCMI_LC_WAKE_CFG_ETH_ARM | \
					 SCMI_LC_WAKE_CFG_ETH_CONFIRM)

/* The wire list, exactly the SC's gxl_ir_wake.h GXL_IR_WAKE_WIRE_WORDS. */
struct scmi_msg_lc_wake_cfg_ir_list {
	__le32 count;
	__le32 code[SCMI_LC_WAKE_CFG_IR_MAX];
	__le32 mask[SCMI_LC_WAKE_CFG_IR_MAX];
};

/* The SC's gxl_cec_wake.h GXL_CEC_WAKE_WIRE_WORDS: flags, phys_addr. */
struct scmi_msg_lc_wake_cfg_cec {
	__le32 flags;
	__le32 phys_addr;
};

struct scmi_lc_wake_cfg_info {
	u32 ir_max;
	u32 ir_encoding;
	u32 held;
	bool cec;
	bool eth;
	bool vad;
};

static void scmi_lc_wake_cfg_ir_info(const struct scmi_protocol_handle *ph,
				     struct scmi_lc_wake_cfg_ir_info *info)
{
	struct scmi_lc_wake_cfg_info *pi = ph->get_priv(ph);

	info->max = pi->ir_max;
	info->encoding = pi->ir_encoding;
}

static u32 scmi_lc_wake_cfg_held(const struct scmi_protocol_handle *ph)
{
	struct scmi_lc_wake_cfg_info *pi = ph->get_priv(ph);

	return pi->held;
}

static int scmi_lc_wake_cfg_eth_wake_set(const struct scmi_protocol_handle *ph,
					 u32 flags)
{
	struct scmi_lc_wake_cfg_info *pi = ph->get_priv(ph);
	struct scmi_xfer *t;
	int ret;

	if (!pi->eth)
		return -EOPNOTSUPP;
	if (flags & ~LC_WAKE_CFG_ETH_ALL)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_WAKE_CFG_ETH_WAKE_SET,
				      sizeof(__le32), 0, &t);
	if (ret)
		return ret;

	*(__le32 *)t->tx.buf = cpu_to_le32(flags);

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_wake_cfg_vad_wake_set(const struct scmi_protocol_handle *ph,
					 u32 flags)
{
	struct scmi_lc_wake_cfg_info *pi = ph->get_priv(ph);
	struct scmi_xfer *t;
	int ret;

	if (!pi->vad)
		return -EOPNOTSUPP;
	if (flags & ~SCMI_LC_WAKE_CFG_VAD_LISTEN)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_WAKE_CFG_VAD_WAKE_SET,
				      sizeof(__le32), 0, &t);
	if (ret)
		return ret;

	*(__le32 *)t->tx.buf = cpu_to_le32(flags);

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_wake_cfg_eth_wake_get(const struct scmi_protocol_handle *ph,
					 u32 *flags)
{
	struct scmi_lc_wake_cfg_info *pi = ph->get_priv(ph);
	struct scmi_xfer *t;
	int ret;

	if (!pi->eth)
		return -EOPNOTSUPP;

	ret = ph->xops->xfer_get_init(ph, LC_WAKE_CFG_ETH_WAKE_GET, 0,
				      sizeof(__le32), &t);
	if (ret)
		return ret;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		if (t->rx.len != sizeof(__le32))
			ret = -EPROTO;
		else
			*flags = le32_to_cpu(*(__le32 *)t->rx.buf);
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_wake_cfg_cec_wake_set(const struct scmi_protocol_handle *ph,
					 const struct scmi_lc_wake_cfg_cec *cfg)
{
	struct scmi_lc_wake_cfg_info *pi = ph->get_priv(ph);
	struct scmi_msg_lc_wake_cfg_cec *req;
	struct scmi_xfer *t;
	int ret;

	if (!pi->cec)
		return -EOPNOTSUPP;
	if (cfg->flags & ~SCMI_LC_WAKE_CFG_CEC_ENABLE || cfg->phys_addr > 0xffff)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_WAKE_CFG_CEC_WAKE_SET,
				      sizeof(*req), 0, &t);
	if (ret)
		return ret;

	req = t->tx.buf;
	req->flags = cpu_to_le32(cfg->flags);
	req->phys_addr = cpu_to_le32(cfg->phys_addr);

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_wake_cfg_cec_wake_get(const struct scmi_protocol_handle *ph,
					 struct scmi_lc_wake_cfg_cec *cfg)
{
	struct scmi_lc_wake_cfg_info *pi = ph->get_priv(ph);
	struct scmi_msg_lc_wake_cfg_cec *resp;
	struct scmi_xfer *t;
	int ret;

	if (!pi->cec)
		return -EOPNOTSUPP;

	ret = ph->xops->xfer_get_init(ph, LC_WAKE_CFG_CEC_WAKE_GET, 0,
				      sizeof(*resp), &t);
	if (ret)
		return ret;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		resp = t->rx.buf;
		if (t->rx.len != sizeof(*resp)) {
			ret = -EPROTO;
		} else {
			cfg->flags = le32_to_cpu(resp->flags);
			cfg->phys_addr = le32_to_cpu(resp->phys_addr);
		}
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_wake_cfg_ir_wake_set(const struct scmi_protocol_handle *ph,
					const struct scmi_lc_wake_cfg_ir_list *list)
{
	struct scmi_lc_wake_cfg_info *pi = ph->get_priv(ph);
	struct scmi_msg_lc_wake_cfg_ir_list *req;
	struct scmi_xfer *t;
	int ret, i;

	if (list->count > pi->ir_max || list->count > SCMI_LC_WAKE_CFG_IR_MAX)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_WAKE_CFG_IR_WAKE_SET,
				      sizeof(*req), 0, &t);
	if (ret)
		return ret;

	req = t->tx.buf;
	req->count = cpu_to_le32(list->count |
				 (list->origin_set ? LC_WAKE_CFG_IR_ORIGIN_SET : 0));
	for (i = 0; i < SCMI_LC_WAKE_CFG_IR_MAX; i++) {
		bool used = i < list->count;

		req->code[i] = cpu_to_le32(used ? list->code[i] : 0);
		req->mask[i] = cpu_to_le32(used ? list->mask[i] : 0);
	}

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_wake_cfg_ir_wake_get(const struct scmi_protocol_handle *ph,
					struct scmi_lc_wake_cfg_ir_list *list)
{
	struct scmi_msg_lc_wake_cfg_ir_list *resp;
	struct scmi_xfer *t;
	int ret, i;

	ret = ph->xops->xfer_get_init(ph, LC_WAKE_CFG_IR_WAKE_GET, 0,
				      sizeof(*resp), &t);
	if (ret)
		return ret;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		resp = t->rx.buf;
		if (t->rx.len != sizeof(*resp)) {
			ret = -EPROTO;
		} else {
			u32 count = le32_to_cpu(resp->count);

			list->count = min_t(u32, FIELD_GET(LC_WAKE_CFG_IR_COUNT,
							   count),
					    SCMI_LC_WAKE_CFG_IR_MAX);
			list->origin_set = count & LC_WAKE_CFG_IR_ORIGIN_SET;
			for (i = 0; i < SCMI_LC_WAKE_CFG_IR_MAX; i++) {
				list->code[i] = le32_to_cpu(resp->code[i]);
				list->mask[i] = le32_to_cpu(resp->mask[i]);
			}
		}
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static const struct scmi_lc_wake_cfg_proto_ops scmi_lc_wake_cfg_proto_ops = {
	.ir_info = scmi_lc_wake_cfg_ir_info,
	.held = scmi_lc_wake_cfg_held,
	.ir_wake_set = scmi_lc_wake_cfg_ir_wake_set,
	.ir_wake_get = scmi_lc_wake_cfg_ir_wake_get,
	.cec_wake_set = scmi_lc_wake_cfg_cec_wake_set,
	.cec_wake_get = scmi_lc_wake_cfg_cec_wake_get,
	.eth_wake_set = scmi_lc_wake_cfg_eth_wake_set,
	.eth_wake_get = scmi_lc_wake_cfg_eth_wake_get,
	.vad_wake_set = scmi_lc_wake_cfg_vad_wake_set,
};

static int scmi_lc_wake_cfg_protocol_init(const struct scmi_protocol_handle *ph)
{
	struct scmi_lc_wake_cfg_info *pi;
	struct scmi_xfer *t;
	u32 version;
	int ret;

	ret = ph->xops->version_get(ph, &version);
	if (ret)
		return ret;

	pi = devm_kzalloc(ph->dev, sizeof(*pi), GFP_KERNEL);
	if (!pi)
		return -ENOMEM;

	ret = ph->xops->xfer_get_init(ph, PROTOCOL_ATTRIBUTES, 0,
				      sizeof(__le32), &t);
	if (ret)
		return ret;
	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		u32 attr = le32_to_cpu(*(__le32 *)t->rx.buf);

		pi->ir_max = FIELD_GET(LC_WAKE_CFG_ATTR_IR_MAX, attr);
		pi->ir_encoding = FIELD_GET(LC_WAKE_CFG_ATTR_IR_ENCODING, attr);
		pi->cec = !!(attr & LC_WAKE_CFG_ATTR_CEC);
		pi->eth = !!(attr & LC_WAKE_CFG_ATTR_ETH);
		pi->vad = !!(attr & LC_WAKE_CFG_ATTR_VAD);
		if (version >= LC_WAKE_CFG_VERSION_HELD)
			pi->held = FIELD_GET(LC_WAKE_CFG_ATTR_HELD, attr);
	}
	ph->xops->xfer_put(ph, t);
	if (ret)
		return ret;

	dev_info(ph->dev, "lc-wake-cfg Version %d.%d, IR wake list of %u (encoding %u), CEC wake %s, Ethernet wake %s, VAD wake %s\n",
		 PROTOCOL_REV_MAJOR(version), PROTOCOL_REV_MINOR(version),
		 pi->ir_max, pi->ir_encoding, pi->cec ? "yes" : "no", pi->eth ? "yes" : "no",
		 pi->vad ? "yes" : "no");

	return ph->set_priv(ph, pi, version);
}

static const struct scmi_protocol scmi_lc_wake_cfg = {
	.id = SCMI_PROTOCOL_LC_WAKE_CFG,
	.owner = THIS_MODULE,
	.instance_init = &scmi_lc_wake_cfg_protocol_init,
	.ops = &scmi_lc_wake_cfg_proto_ops,
	.supported_version = SCMI_PROTOCOL_SUPPORTED_VERSION,
	/*
	 * Vendor-only: matched for any sub-vendor (the SC reports the SoC it
	 * is built for: gxl-m3, g12a-m3, sm1-m3, g12b-m3, h5-ar100) and any
	 * implementation version.
	 */
	.vendor_id = SCMI_LC_VENDOR,
};

/* ---- the client: one SC per system, published to meson-ir, sunxi-cir ---- */

static DEFINE_MUTEX(lc_wake_cfg_lock);
static const struct scmi_lc_wake_cfg_proto_ops *lc_wake_cfg_ops;
static const struct scmi_protocol_handle *lc_wake_cfg_ph;

int lc_scmi_ir_wake_info(struct scmi_lc_wake_cfg_ir_info *info)
{
	int ret = -ENODEV;

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops) {
		lc_wake_cfg_ops->ir_info(lc_wake_cfg_ph, info);
		ret = 0;
	}
	mutex_unlock(&lc_wake_cfg_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(lc_scmi_ir_wake_info);

int lc_scmi_ir_wake_set(const struct scmi_lc_wake_cfg_ir_list *list)
{
	int ret = -ENODEV;

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops)
		ret = lc_wake_cfg_ops->ir_wake_set(lc_wake_cfg_ph, list);
	mutex_unlock(&lc_wake_cfg_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(lc_scmi_ir_wake_set);

int lc_scmi_ir_wake_get(struct scmi_lc_wake_cfg_ir_list *list)
{
	int ret = -ENODEV;

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops)
		ret = lc_wake_cfg_ops->ir_wake_get(lc_wake_cfg_ph, list);
	mutex_unlock(&lc_wake_cfg_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(lc_scmi_ir_wake_get);

int lc_scmi_cec_wake_set(const struct scmi_lc_wake_cfg_cec *cfg)
{
	int ret = -ENODEV;

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops)
		ret = lc_wake_cfg_ops->cec_wake_set(lc_wake_cfg_ph, cfg);
	mutex_unlock(&lc_wake_cfg_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(lc_scmi_cec_wake_set);

int lc_scmi_cec_wake_get(struct scmi_lc_wake_cfg_cec *cfg)
{
	int ret = -ENODEV;

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops)
		ret = lc_wake_cfg_ops->cec_wake_get(lc_wake_cfg_ph, cfg);
	mutex_unlock(&lc_wake_cfg_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(lc_scmi_cec_wake_get);

int lc_scmi_eth_wake_get(u32 *flags)
{
	int ret = -ENODEV;

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops)
		ret = lc_wake_cfg_ops->eth_wake_get(lc_wake_cfg_ph, flags);
	mutex_unlock(&lc_wake_cfg_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(lc_scmi_eth_wake_get);

/* meson-vad, from its suspend: the coming sleep should listen (1 or 0). */
int lc_scmi_vad_wake_set(u32 flags)
{
	int ret = -ENODEV;

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops)
		ret = lc_wake_cfg_ops->vad_wake_set(lc_wake_cfg_ph, flags);
	mutex_unlock(&lc_wake_cfg_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(lc_scmi_vad_wake_set);

/*
 * Held sources (power-and-wake A3, WS1): the SC wakes on them whatever
 * power/wakeup says. Their devices are found in the base DT: the RTC on the
 * SC's path, and the gpio-keys node with the power key. Where both are a PMIC's
 * (the RK3328's RK805: its RTC and power key share the PMIC's interrupt, and
 * the PMIC's own I2C device carries the wake arm), the device is that PMIC.
 * Each shows the hold in power/wakeup_held, and a veto it overrides is logged
 * (A6).
 */
static struct device *lc_wake_cfg_held_dev[SCMI_LC_WAKE_CFG_HELD_NUM];

/* a wake-capable PMIC whose interrupt carries both held sources */
static struct device *lc_wake_cfg_pmic_dev(void)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "rockchip,rk805");
	struct i2c_client *client;

	if (!IS_REACHABLE(CONFIG_I2C) || !np || !of_device_is_available(np) ||
	    !of_property_read_bool(np, "wakeup-source"))
		return NULL;
	client = of_find_i2c_device_by_node(np);

	return client ? &client->dev : NULL;
}

static struct device_node *lc_wake_cfg_rtc_node(void)
{
	static const struct of_device_id rtc_match[] = {
		{ .compatible = "allwinner,sun50i-h5-rtc" },
		{ .compatible = "amlogic,meson-vrtc" },
		{ }
	};

	return of_find_matching_node(NULL, rtc_match);
}

static struct device_node *lc_wake_cfg_key_node(void)
{
	struct device_node *np;
	u32 code;

	for_each_compatible_node(np, NULL, "gpio-keys")
		for_each_available_child_of_node_scoped(np, key)
			if (!of_property_read_u32(key, "linux,code", &code) &&
			    code == KEY_POWER)
				return np;

	return NULL;
}

static void lc_wake_cfg_hold(struct device *dev, u32 held)
{
	int i;

	for (i = 0; i < SCMI_LC_WAKE_CFG_HELD_NUM; i++) {
		struct device_node *np __free(device_node) = NULL;
		struct platform_device *pdev;

		if (!(held & BIT(i)))
			continue;

		np = i == SCMI_LC_WAKE_CFG_HELD_RTC ? lc_wake_cfg_rtc_node() :
						      lc_wake_cfg_key_node();
		pdev = np ? of_find_device_by_node(np) : NULL;
		lc_wake_cfg_held_dev[i] = pdev ? &pdev->dev : lc_wake_cfg_pmic_dev();
		if (!lc_wake_cfg_held_dev[i]) {
			dev_warn(dev, "held wake source %d: no device in the DT\n", i);
			continue;
		}
		device_wakeup_set_held(lc_wake_cfg_held_dev[i], true);
		if (i == 0 || lc_wake_cfg_held_dev[i] != lc_wake_cfg_held_dev[i - 1])
			dev_info(dev, "wake source %s held by firmware\n",
				 dev_name(lc_wake_cfg_held_dev[i]));
	}
}

static void lc_wake_cfg_release_held(void)
{
	int i;

	for (i = 0; i < SCMI_LC_WAKE_CFG_HELD_NUM; i++) {
		if (!lc_wake_cfg_held_dev[i])
			continue;
		device_wakeup_set_held(lc_wake_cfg_held_dev[i], false);
		put_device(lc_wake_cfg_held_dev[i]);
		lc_wake_cfg_held_dev[i] = NULL;
	}
}

static void lc_wake_cfg_log_vetoes(void)
{
	int i;

	for (i = 0; i < SCMI_LC_WAKE_CFG_HELD_NUM; i++) {
		struct device *d = lc_wake_cfg_held_dev[i];

		/* both sources on one PMIC: one line */
		if (i > 0 && d == lc_wake_cfg_held_dev[i - 1])
			continue;
		if (d && device_can_wakeup(d) && !device_may_wakeup(d))
			dev_info(d, "wake veto ignored: held by firmware\n");
	}
}

/*
 * Power-off: tell the SC whether phylib armed a PHY's wake (WoL policy F1).
 * A SYS_OFF_MODE_POWER_OFF_PREPARE handler runs after every device's
 * shutdown, so phy_shutdown() has already armed, or not, by now.  ARM|CONFIRM
 * keeps the PHY's supply and watches its wake pin while off; 0 lets the SC
 * cut them, as a power-off always did.  A restart sends nothing.
 */
static int lc_wake_cfg_poweroff_prepare(struct sys_off_data *data)
{
	u32 flags = 0;
	int ret = -ENODEV;

	lc_wake_cfg_log_vetoes();

#if IS_REACHABLE(CONFIG_PHYLIB)
	if (phy_poweroff_wake_armed())
		flags = SCMI_LC_WAKE_CFG_ETH_ARM | SCMI_LC_WAKE_CFG_ETH_CONFIRM;
#endif

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops)
		ret = lc_wake_cfg_ops->eth_wake_set(lc_wake_cfg_ph, flags);
	mutex_unlock(&lc_wake_cfg_lock);

	if (!ret)
		pr_info("Ethernet wake %s for power-off\n",
			flags ? "confirmed" : "not armed");
	else if (ret != -EOPNOTSUPP && ret != -ENODEV)
		pr_warn("Ethernet wake not sent for power-off: %d\n", ret);

	return NOTIFY_DONE;
}

/*
 * System suspend: the same confirm for the coming sleep (WoL policy F1). A
 * .suspend_late callback runs after every device's .suspend, so phylib has
 * armed the PHY, or not, by now (phy_stop() at the MAC's suspend). ARM|CONFIRM
 * lets the SC watch the PHY's wake pin in this sleep; otherwise CONFIRM is
 * withdrawn and ARM, the board's arm the SC holds, is left as it was. The SC
 * clears CONFIRM itself when its sleep ends; resume clears it too, which also
 * covers an s2idle sleep or a suspend aborted before the SC slept.
 */
static int lc_wake_cfg_eth_wake_update(u32 set, u32 clear)
{
	u32 flags;
	int ret = -ENODEV;

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops) {
		ret = lc_wake_cfg_ops->eth_wake_get(lc_wake_cfg_ph, &flags);
		if (!ret && ((flags | set) & ~clear) != flags)
			ret = lc_wake_cfg_ops->eth_wake_set(lc_wake_cfg_ph,
							    (flags | set) & ~clear);
	}
	mutex_unlock(&lc_wake_cfg_lock);

	return ret;
}

static int lc_wake_cfg_suspend_late(struct device *dev)
{
	bool armed = false;
	int ret;

	/* no firmware runs in s2idle, so nothing is held there */
	if (pm_suspend_target_state == PM_SUSPEND_MEM)
		lc_wake_cfg_log_vetoes();

#if IS_REACHABLE(CONFIG_PHYLIB)
	armed = phy_sleep_wake_armed();
#endif
	if (armed)
		ret = lc_wake_cfg_eth_wake_update(LC_WAKE_CFG_ETH_ALL, 0);
	else
		ret = lc_wake_cfg_eth_wake_update(0,
						  SCMI_LC_WAKE_CFG_ETH_CONFIRM);

	if (!ret)
		dev_info(dev, "Ethernet wake %s for suspend\n",
			 armed ? "confirmed" : "not armed");
	else if (ret != -EOPNOTSUPP && ret != -ENODEV)
		dev_warn(dev, "Ethernet wake not sent for suspend: %d\n", ret);

	/* A failed confirm loses the wake, never the suspend */
	return 0;
}

static int lc_wake_cfg_resume_early(struct device *dev)
{
	int ret;

	ret = lc_wake_cfg_eth_wake_update(0, SCMI_LC_WAKE_CFG_ETH_CONFIRM);
	if (ret && ret != -EOPNOTSUPP && ret != -ENODEV)
		dev_warn(dev, "Ethernet wake confirm not cleared: %d\n", ret);

	return 0;
}

static const struct dev_pm_ops lc_wake_cfg_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(lc_wake_cfg_suspend_late,
				 lc_wake_cfg_resume_early)
};

/*
 * debugfs lc-wake-cfg/eth_wake: the SC's own answer to ETH_WAKE_GET,
 * "flags F" -- bit 0 ARM, bit 1 CONFIRM.
 */
static int lc_wake_cfg_eth_show(struct seq_file *s, void *unused)
{
	u32 flags;
	int ret;

	ret = lc_scmi_eth_wake_get(&flags);
	if (ret)
		return ret;

	seq_printf(s, "flags %x\n", flags);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(lc_wake_cfg_eth);

/*
 * debugfs lc-wake-cfg/cec_wake: the SC's own answer to CEC_WAKE_GET,
 * "flags F phys_addr P" -- what the SC will wake on at the next suspend.
 */
static int lc_wake_cfg_cec_show(struct seq_file *s, void *unused)
{
	struct scmi_lc_wake_cfg_cec cfg;
	int ret;

	ret = lc_scmi_cec_wake_get(&cfg);
	if (ret)
		return ret;

	seq_printf(s, "flags %x phys_addr %04x\n", cfg.flags, cfg.phys_addr);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(lc_wake_cfg_cec);

/*
 * debugfs lc-wake-cfg/ir_wake: the SC's own answer to IR_WAKE_GET, one
 * "frame/mask" pair per line -- the list the SC will match at the next
 * suspend, whoever (U-Boot, meson-ir) set it last.
 */
static int lc_wake_cfg_ir_show(struct seq_file *s, void *unused)
{
	struct scmi_lc_wake_cfg_ir_list list;
	int ret, i;

	ret = lc_scmi_ir_wake_get(&list);
	if (ret)
		return ret;

	seq_printf(s, "count %u\norigin %s\n", list.count,
		   list.origin_set ? "set" : "absent");
	for (i = 0; i < list.count; i++)
		seq_printf(s, "%08x/%08x\n", list.code[i], list.mask[i]);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(lc_wake_cfg_ir);

static struct dentry *lc_wake_cfg_debugfs;

/*
 * The boot keys this SC holds, published as the drivers' start values
 * (pm_wakekey.h; power-and-wake A11): wol_wake from ETH_WAKE_GET's ARM, which
 * U-Boot sent this boot. 0x81 carries no origin: ARM can only be a user's
 * "on" (the key's absent default is off), and no ARM reads as the default.
 */
/*
 * wol_wake's writer (WoL policy P2): the SC holds the arm while running, so
 * every OS change goes back over ETH_WAKE_SET, last writer winning. "on" sets
 * ARM; anything else clears ARM and any CONFIRM with it.
 */
static int lc_wake_cfg_wol_write(const char *value, void *data)
{
	if (!strcmp(value, "on"))
		return lc_wake_cfg_eth_wake_update(SCMI_LC_WAKE_CFG_ETH_ARM, 0);

	return lc_wake_cfg_eth_wake_update(0, LC_WAKE_CFG_ETH_ALL);
}

/*
 * ir_wake: the list U-Boot sent this boot, read before sunxi-cir can write it.
 * Only from an SC that names its frames (1.1): an older one gives no origin,
 * and no driver starts from its list.
 */
static void lc_wake_cfg_publish_ir(void)
{
	struct scmi_lc_wake_cfg_ir_info info;
	struct scmi_lc_wake_cfg_ir_list list;
	char value[PM_WAKEKEY_VALUE_MAX] = "off";
	int i, len = 0;

	if (lc_scmi_ir_wake_info(&info) || !info.max ||
	    info.encoding == SCMI_LC_WAKE_CFG_IR_AO_NEC ||
	    lc_scmi_ir_wake_get(&list))
		return;

	for (i = 0; i < list.count; i++)
		len += scnprintf(value + len, sizeof(value) - len,
				 "%s%08x/%08x", i ? "," : "",
				 list.code[i], list.mask[i]);

	pm_wakekey_publish("ir_wake", value, list.origin_set ?
			   PM_WAKEKEY_SET : PM_WAKEKEY_ABSENT, "scmi-0x81");
}

static void lc_wake_cfg_publish_keys(void)
{
	u32 flags;
	int ret;

	lc_wake_cfg_publish_ir();

	if (lc_scmi_eth_wake_get(&flags))
		return;

	if (flags & SCMI_LC_WAKE_CFG_ETH_ARM)
		pm_wakekey_publish("wol_wake", "on", PM_WAKEKEY_SET, "scmi-0x81");
	else
		pm_wakekey_publish("wol_wake", "off", PM_WAKEKEY_ABSENT,
				   "scmi-0x81");

	ret = pm_wakekey_set_writer("wol_wake", lc_wake_cfg_wol_write, NULL);
	if (ret)
		pr_warn("wol_wake changes will not reach the SC: %d\n", ret);
}

static int lc_wake_cfg_probe(struct scmi_device *sdev)
{
	const struct scmi_lc_wake_cfg_proto_ops *ops;
	struct scmi_protocol_handle *ph;
	int ret;

	if (!sdev->handle)
		return -ENODEV;

	ops = sdev->handle->devm_protocol_get(sdev, SCMI_PROTOCOL_LC_WAKE_CFG,
					      &ph);
	if (IS_ERR(ops))
		return PTR_ERR(ops);

	mutex_lock(&lc_wake_cfg_lock);
	if (lc_wake_cfg_ops) {
		mutex_unlock(&lc_wake_cfg_lock);
		return -EBUSY; /* one SC per system */
	}
	lc_wake_cfg_ph = ph;
	lc_wake_cfg_ops = ops;
	mutex_unlock(&lc_wake_cfg_lock);

	lc_wake_cfg_debugfs = debugfs_create_dir("lc-wake-cfg", NULL);
	debugfs_create_file("ir_wake", 0444, lc_wake_cfg_debugfs, NULL,
			    &lc_wake_cfg_ir_fops);
	debugfs_create_file("cec_wake", 0444, lc_wake_cfg_debugfs, NULL,
			    &lc_wake_cfg_cec_fops);
	debugfs_create_file("eth_wake", 0444, lc_wake_cfg_debugfs, NULL,
			    &lc_wake_cfg_eth_fops);

	lc_wake_cfg_publish_keys();
	lc_wake_cfg_hold(&sdev->dev, ops->held(ph));

	ret = devm_register_sys_off_handler(&sdev->dev,
					    SYS_OFF_MODE_POWER_OFF_PREPARE,
					    SYS_OFF_PRIO_DEFAULT,
					    lc_wake_cfg_poweroff_prepare, NULL);
	if (ret)
		dev_warn(&sdev->dev, "no power-off Ethernet wake confirm: %d\n",
			 ret);

	return 0;
}

static void lc_wake_cfg_remove(struct scmi_device *sdev)
{
	lc_wake_cfg_release_held();
	pm_wakekey_set_writer("wol_wake", NULL, NULL);
	debugfs_remove_recursive(lc_wake_cfg_debugfs);
	lc_wake_cfg_debugfs = NULL;

	mutex_lock(&lc_wake_cfg_lock);
	lc_wake_cfg_ops = NULL;
	lc_wake_cfg_ph = NULL;
	mutex_unlock(&lc_wake_cfg_lock);
}

static const struct scmi_device_id lc_wake_cfg_id_table[] = {
	{ SCMI_PROTOCOL_LC_WAKE_CFG, "lc-wake-cfg", SCMI_LC_VENDOR },
	{ }
};
MODULE_DEVICE_TABLE(scmi, lc_wake_cfg_id_table);

static struct scmi_driver lc_wake_cfg_driver = {
	.name = "scmi-lc-wake-cfg",
	.probe = lc_wake_cfg_probe,
	.remove = lc_wake_cfg_remove,
	.id_table = lc_wake_cfg_id_table,
	.driver = {
		.pm = pm_sleep_ptr(&lc_wake_cfg_pm_ops),
	},
};

static int __init lc_wake_cfg_init(void)
{
	int ret;

	ret = scmi_protocol_register(&scmi_lc_wake_cfg);
	if (ret)
		return ret;

	ret = scmi_register(&lc_wake_cfg_driver);
	if (ret)
		scmi_protocol_unregister(&scmi_lc_wake_cfg);

	return ret;
}
module_init(lc_wake_cfg_init);

static void __exit lc_wake_cfg_exit(void)
{
	scmi_unregister(&lc_wake_cfg_driver);
	scmi_protocol_unregister(&scmi_lc_wake_cfg);
}
module_exit(lc_wake_cfg_exit);

MODULE_ALIAS("scmi-protocol-" __stringify(SCMI_PROTOCOL_LC_WAKE_CFG) "-" SCMI_LC_VENDOR);
MODULE_DESCRIPTION("Libre Computer SCMI wake-configuration vendor protocol");
MODULE_LICENSE("GPL");
