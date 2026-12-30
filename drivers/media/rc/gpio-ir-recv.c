// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2012, Code Aurora Forum. All rights reserved.
 */

#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/gpio/consumer.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_qos.h>
#include <linux/irq.h>
#include <linux/pm_wakeup.h>
#include <linux/scmi_lc_wake_cfg.h>
#include <linux/suspend.h>
#include <media/rc-core.h>

#define GPIO_IR_DEVICE_NAME	"gpio_ir_recv"

struct gpio_rc_dev {
	struct rc_dev *rcdev;
	struct gpio_desc *gpiod;
	int irq;
	struct device *pmdev;
	struct pm_qos_request qos;
	/* the list the firmware decodes this receiver against in the sleep */
	struct scmi_lc_wake_cfg_ir_list wake;
	u32 wake_encoding;
};

/*
 * SoCs where Libre Computer firmware decodes the board's GPIO IR receiver in
 * the sleep and takes its frames as SCMI lc-wake-cfg's IR list (power-and-wake
 * policy W2: a SoC fact our kernel carries): the RK3328's BL31, which has no
 * always-on core and decodes NEC on the receiver's pin before it finishes a
 * wake. Elsewhere an lc-wake-cfg IR list belongs to another receiver (crust's
 * R_CIR on the H5, the AO decoder on GXL) and is not this driver's.
 */
static const char *const gpio_ir_fw_decoded[] = {
	"rockchip,rk3328",
	NULL
};

/* Does the DT describe an SCMI server with lc-wake-cfg? */
static bool gpio_ir_has_wake_cfg(void)
{
	static const struct of_device_id scmi_match[] = {
		{ .compatible = "arm,scmi" },
		{ .compatible = "arm,scmi-smc" },
		{ }
	};
	struct device_node *scmi __free(device_node) =
		of_find_matching_node(NULL, scmi_match);
	u32 reg;

	if (!scmi || !of_device_is_available(scmi))
		return false;

	for_each_available_child_of_node_scoped(scmi, child) {
		if (!of_property_read_u32(child, "reg", &reg) &&
		    reg == SCMI_PROTOCOL_LC_WAKE_CFG)
			return true;
	}

	return false;
}

/* rc-core NEC protocols the server's frame encoding can carry */
static u64 gpio_ir_wake_protocols(u32 encoding)
{
	switch (encoding) {
	case SCMI_LC_WAKE_CFG_IR_AO_NEC:
		return RC_PROTO_BIT_NEC | RC_PROTO_BIT_NECX | RC_PROTO_BIT_NEC32;
	case SCMI_LC_WAKE_CFG_IR_NEC:
		return RC_PROTO_BIT_NEC;
	case SCMI_LC_WAKE_CFG_IR_NECX:
		return RC_PROTO_BIT_NECX;
	default:
		return 0;
	}
}

/*
 * An rc-core NEC scancode and mask as the server's frame: for encoding 0 the
 * NEC word, address | ~address << 8 | command << 16 | ~command << 24, with the
 * complement bytes a plain or extended scancode omits derived, their mask
 * following the byte they complement (as meson-ir); otherwise the scancode.
 */
static int gpio_ir_wake_frame(u32 encoding, enum rc_proto proto, u32 data,
			      u32 mask, u32 *frame, u32 *fmask)
{
	u8 a, na, c, nc, am, nam, cm, ncm;

	if (!(gpio_ir_wake_protocols(encoding) & BIT_ULL(proto)))
		return -EINVAL;
	if (encoding != SCMI_LC_WAKE_CFG_IR_AO_NEC) {
		*frame = data;
		*fmask = mask;
		return 0;
	}

	switch (proto) {
	case RC_PROTO_NEC:
		a = data >> 8;  na = ~a;  c = data;  nc = ~c;
		am = mask >> 8; nam = am; cm = mask; ncm = cm;
		break;
	case RC_PROTO_NECX:
		a = data >> 16;  na = data >> 8;  c = data;  nc = ~c;
		am = mask >> 16; nam = mask >> 8; cm = mask; ncm = cm;
		break;
	default: /* RC_PROTO_NEC32 */
		na = data >> 24;  a = data >> 16;  nc = data >> 8;  c = data;
		nam = mask >> 24; am = mask >> 16; ncm = mask >> 8; cm = mask;
		break;
	}

	*frame = a | na << 8 | c << 16 | (u32)nc << 24;
	*fmask = am | nam << 8 | cm << 16 | (u32)ncm << 24;
	return 0;
}

static int gpio_ir_s_wakeup_filter(struct rc_dev *dev,
				   struct rc_scancode_filter *filter)
{
	struct scmi_lc_wake_cfg_ir_list list = { };
	struct gpio_rc_dev *gpio_dev = dev->priv;
	struct device *parent = dev->dev.parent;
	int ret;

	/* No protocol, or no mask: IR does not wake the board. */
	if (dev->wakeup_protocol != RC_PROTO_UNKNOWN && filter->mask) {
		ret = gpio_ir_wake_frame(gpio_dev->wake_encoding,
					 dev->wakeup_protocol, filter->data,
					 filter->mask, &list.code[0],
					 &list.mask[0]);
		if (ret)
			return ret;
		list.count = 1;
	}

	ret = lc_scmi_ir_wake_set(&list);
	if (ret)
		return ret;

	/*
	 * power/wakeup follows the arm as it comes and goes; a veto stands while
	 * one armed filter replaces another. The veto needs nothing sent: the
	 * firmware filters only a wake this receiver's interrupt raised.
	 */
	if (!list.count != !gpio_dev->wake.count)
		device_set_wakeup_enable(parent, list.count);
	device_wakeup_mark_user(parent);
	gpio_dev->wake = list;

	return 0;
}

/*
 * A NEC word's mask as the scancode's, the inverse of gpio_ir_wake_frame():
 * the mask bytes are address, ~address, command, ~command.
 */
static u32 gpio_ir_wake_scancode_mask(enum rc_proto proto, u32 m)
{
	u32 am = m & 0xff, nam = m >> 8 & 0xff, cm = m >> 16 & 0xff,
	    ncm = m >> 24 & 0xff;

	switch (proto) {
	case RC_PROTO_NEC:
		return am << 8 | cm;
	case RC_PROTO_NECX:
		return am << 16 | nam << 8 | cm;
	default: /* RC_PROTO_NEC32 */
		return nam << 24 | am << 16 | ncm << 8 | cm;
	}
}

/* rc-core's filter shows the list's first entry (encoding 0: the NEC word) */
static void gpio_ir_wake_start(struct device *dev, struct gpio_rc_dev *gpio_dev)
{
	struct rc_dev *rc = gpio_dev->rcdev;
	u32 code = gpio_dev->wake.code[0], mask = gpio_dev->wake.mask[0];
	enum rc_proto proto;

	if (gpio_dev->wake.count) {
		if (gpio_dev->wake_encoding == SCMI_LC_WAKE_CFG_IR_AO_NEC) {
			rc->scancode_wakeup_filter.data =
				ir_nec_bytes_to_scancode(code, code >> 8,
							 code >> 16, code >> 24,
							 &proto);
			rc->scancode_wakeup_filter.mask =
				gpio_ir_wake_scancode_mask(proto, mask);
		} else {
			proto = gpio_dev->wake_encoding == SCMI_LC_WAKE_CFG_IR_NEC ?
				RC_PROTO_NEC : RC_PROTO_NECX;
			rc->scancode_wakeup_filter.data = code;
			rc->scancode_wakeup_filter.mask = mask;
		}
		rc->wakeup_protocol = proto;
	}

	/* Start from the firmware's list; a key the user set is the user's arm. */
	device_set_wakeup_enable(dev, gpio_dev->wake.count);
	if (gpio_dev->wake.origin_set)
		device_wakeup_mark_user(dev);
}

/*
 * Where our firmware decodes this receiver (gpio_ir_fw_decoded) and the DT
 * names its lc-wake-cfg server, take the IR list from it before rc-core
 * registers the device (it creates the wakeup attributes then). Waits for the
 * server's answer, but not for ever: the receiver works without it.
 */
static int gpio_ir_wake_init(struct device *dev, struct gpio_rc_dev *gpio_dev)
{
	struct scmi_lc_wake_cfg_ir_info info;
	u64 protocols;
	int ret;

	if (!IS_REACHABLE(CONFIG_LC_SCMI_WAKE_CFG) ||
	    !of_machine_compatible_match(gpio_ir_fw_decoded) ||
	    !gpio_ir_has_wake_cfg())
		return 0;

	if (lc_scmi_ir_wake_info(&info)) {
		if (driver_deferred_probe_check_state(dev) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "no lc-wake-cfg answer, IR wake list not available\n");
		return 0;
	}

	protocols = gpio_ir_wake_protocols(info.encoding);
	if (!info.max || !protocols)
		return 0;

	ret = lc_scmi_ir_wake_get(&gpio_dev->wake);
	if (ret) {
		gpio_dev->wake.count = 0;
		dev_warn(dev, "IR wake list not read: %d\n", ret);
		return 0;
	}

	gpio_dev->wake_encoding = info.encoding;
	gpio_dev->rcdev->allowed_wakeup_protocols = protocols;
	gpio_dev->rcdev->s_wakeup_filter = gpio_ir_s_wakeup_filter;
	gpio_ir_wake_start(dev, gpio_dev);

	return 0;
}

static irqreturn_t gpio_ir_recv_irq(int irq, void *dev_id)
{
	int val;
	struct gpio_rc_dev *gpio_dev = dev_id;
	struct device *pmdev = gpio_dev->pmdev;

	/*
	 * For some cpuidle systems, not all:
	 * Respond to interrupt taking more latency when cpu in idle.
	 * Invoke asynchronous pm runtime get from interrupt context,
	 * this may introduce a millisecond delay to call resume callback,
	 * where to disable cpuilde.
	 *
	 * Two issues lead to fail to decode first frame, one is latency to
	 * respond to interrupt, another is delay introduced by async api.
	 */
	if (pmdev)
		pm_runtime_get(pmdev);

	val = gpiod_get_value(gpio_dev->gpiod);
	if (val >= 0)
		ir_raw_event_store_edge(gpio_dev->rcdev, val == 1);

	if (pmdev)
		pm_runtime_put_autosuspend(pmdev);

	return IRQ_HANDLED;
}

static int gpio_ir_recv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct gpio_rc_dev *gpio_dev;
	struct rc_dev *rcdev;
	u32 period = 0;
	int rc;

	if (!np)
		return -ENODEV;

	gpio_dev = devm_kzalloc(dev, sizeof(*gpio_dev), GFP_KERNEL);
	if (!gpio_dev)
		return -ENOMEM;

	gpio_dev->gpiod = devm_gpiod_get(dev, NULL, GPIOD_IN);
	if (IS_ERR(gpio_dev->gpiod))
		return dev_err_probe(dev, PTR_ERR(gpio_dev->gpiod),
				     "error getting gpio\n");
	gpio_dev->irq = gpiod_to_irq(gpio_dev->gpiod);
	if (gpio_dev->irq < 0)
		return gpio_dev->irq;

	rcdev = devm_rc_allocate_device(dev, RC_DRIVER_IR_RAW);
	if (!rcdev)
		return -ENOMEM;

	rcdev->priv = gpio_dev;
	rcdev->device_name = GPIO_IR_DEVICE_NAME;
	rcdev->input_phys = GPIO_IR_DEVICE_NAME "/input0";
	rcdev->input_id.bustype = BUS_HOST;
	rcdev->input_id.vendor = 0x0001;
	rcdev->input_id.product = 0x0001;
	rcdev->input_id.version = 0x0100;
	rcdev->dev.parent = dev;
	rcdev->driver_name = KBUILD_MODNAME;
	rcdev->min_timeout = 1;
	rcdev->timeout = IR_DEFAULT_TIMEOUT;
	rcdev->max_timeout = 10 * IR_DEFAULT_TIMEOUT;
	rcdev->allowed_protocols = RC_PROTO_BIT_ALL_IR_DECODER;
	rcdev->map_name = of_get_property(np, "linux,rc-map-name", NULL);
	if (!rcdev->map_name)
		rcdev->map_name = RC_MAP_EMPTY;

	gpio_dev->rcdev = rcdev;
	/*
	 * A DT's "wakeup-source" arms the receiver at probe, as upstream does.
	 * Without it the receiver is still wake-capable, and stays unarmed until
	 * the user writes power/wakeup: a raw GPIO edge wakes on any IR burst, so
	 * the arm is the user's (power-and-wake policy A1, U1), and where the
	 * firmware decodes IR in the sleep it filters what an armed one wakes on.
	 */
	if (of_property_read_bool(np, "wakeup-source"))
		device_init_wakeup(dev, true);
	else
		device_set_wakeup_capable(dev, true);

	/* where our firmware filters it, the arm starts from the firmware's list */
	rc = gpio_ir_wake_init(dev, gpio_dev);
	if (rc)
		return rc;

	rc = devm_rc_register_device(dev, rcdev);
	if (rc < 0) {
		dev_err(dev, "failed to register rc device (%d)\n", rc);
		return rc;
	}

	of_property_read_u32(np, "linux,autosuspend-period", &period);
	if (period) {
		gpio_dev->pmdev = dev;
		pm_runtime_set_autosuspend_delay(dev, period);
		pm_runtime_use_autosuspend(dev);
		pm_runtime_set_suspended(dev);
		pm_runtime_enable(dev);
	}

	platform_set_drvdata(pdev, gpio_dev);

	return devm_request_irq(dev, gpio_dev->irq, gpio_ir_recv_irq,
				IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING,
				"gpio-ir-recv-irq", gpio_dev);
}

static void gpio_ir_recv_remove(struct platform_device *pdev)
{
	struct gpio_rc_dev *gpio_dev = platform_get_drvdata(pdev);
	struct device *pmdev = gpio_dev->pmdev;

	if (pmdev) {
		pm_runtime_get_sync(pmdev);
		cpu_latency_qos_remove_request(&gpio_dev->qos);

		pm_runtime_disable(pmdev);
		pm_runtime_put_noidle(pmdev);
		pm_runtime_set_suspended(pmdev);
	}
}

#ifdef CONFIG_PM
/*
 * What an armed receiver wakes on, one line per suspend (power-and-wake policy
 * A6); an unarmed one wakes nothing and is not named. Where our firmware
 * decodes it (s_wakeup_filter set from its lc-wake-cfg list) it filters the
 * sleep it runs in, `deep`; in s2idle nothing decodes, and the raw edge wakes
 * on any IR burst, as it does with no such firmware.
 */
static void gpio_ir_recv_wake_report(struct device *dev,
				     struct gpio_rc_dev *gpio_dev)
{
	if (gpio_dev->rcdev->s_wakeup_filter &&
	    pm_suspend_target_state == PM_SUSPEND_MEM) {
		if (gpio_dev->wake.count)
			dev_info(dev, "IR wake armed: the firmware's list of %u\n",
				 gpio_dev->wake.count);
		else
			dev_info(dev, "IR wake armed, the firmware's list empty: IR wakes nothing\n");
	} else
		dev_info(dev, "IR wake armed: any IR burst wakes\n");
}

static int gpio_ir_recv_suspend(struct device *dev)
{
	struct gpio_rc_dev *gpio_dev = dev_get_drvdata(dev);

	if (device_may_wakeup(dev)) {
		gpio_ir_recv_wake_report(dev, gpio_dev);
		enable_irq_wake(gpio_dev->irq);
	} else {
		disable_irq(gpio_dev->irq);
	}

	return 0;
}

static int gpio_ir_recv_resume(struct device *dev)
{
	struct gpio_rc_dev *gpio_dev = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(gpio_dev->irq);
	else
		enable_irq(gpio_dev->irq);

	return 0;
}

static int gpio_ir_recv_runtime_suspend(struct device *dev)
{
	struct gpio_rc_dev *gpio_dev = dev_get_drvdata(dev);

	cpu_latency_qos_remove_request(&gpio_dev->qos);

	return 0;
}

static int gpio_ir_recv_runtime_resume(struct device *dev)
{
	struct gpio_rc_dev *gpio_dev = dev_get_drvdata(dev);

	cpu_latency_qos_add_request(&gpio_dev->qos, 0);

	return 0;
}

static const struct dev_pm_ops gpio_ir_recv_pm_ops = {
	.suspend        = gpio_ir_recv_suspend,
	.resume         = gpio_ir_recv_resume,
	.runtime_suspend = gpio_ir_recv_runtime_suspend,
	.runtime_resume  = gpio_ir_recv_runtime_resume,
};
#endif

static const struct of_device_id gpio_ir_recv_of_match[] = {
	{ .compatible = "gpio-ir-receiver", },
	{ },
};
MODULE_DEVICE_TABLE(of, gpio_ir_recv_of_match);

static struct platform_driver gpio_ir_recv_driver = {
	.probe  = gpio_ir_recv_probe,
	.remove = gpio_ir_recv_remove,
	.driver = {
		.name   = KBUILD_MODNAME,
		.of_match_table = gpio_ir_recv_of_match,
#ifdef CONFIG_PM
		.pm	= &gpio_ir_recv_pm_ops,
#endif
	},
};
module_platform_driver(gpio_ir_recv_driver);

MODULE_DESCRIPTION("GPIO IR Receiver driver");
MODULE_LICENSE("GPL v2");
