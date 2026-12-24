// SPDX-License-Identifier: GPL-2.0
/*
 * SCMI vendor protocol 0x85 "lc-power-event" (Libre Computer)
 *
 * The always-on firmware (crust on the Allwinner H5, the open SC on the Amlogic
 * G12A, SM1 and G12B) records what woke or started the system:
 *
 *   id 0  PROTOCOL_VERSION
 *   id 1  PROTOCOL_ATTRIBUTES
 *   id 2  PROTOCOL_MESSAGE_ATTRIBUTES
 *   id 3  GET_REASON         flags -> source, source_detail, stop_cause,
 *                            stop_detail, record flags
 *   id 4  SET_OFF_KEY_ONLY   (not used here)
 *   id 5  GET_OFF_KEY_ONLY   (not used here)
 *
 * After a firmware sleep the record is read, cleared and reported as the wake
 * reason (pm_wakereason.h). A start's record is the bootloader's to read.
 *
 * Only from 1.1: a 1.0 server's clear leaves 0, which the bootloader takes for
 * a power cut at the next warm reset.
 */

#include <linux/module.h>
#include <linux/pm_wakereason.h>
#include <linux/scmi_lc_power_event.h>
#include <linux/scmi_protocol.h>
#include <linux/suspend.h>

#include "../../protocols.h"

#define SCMI_PROTOCOL_SUPPORTED_VERSION		0x10003
#define LC_POWER_EVENT_VERSION_MARK		0x10001

enum scmi_lc_power_event_protocol_cmd {
	LC_POWER_EVENT_GET_REASON = 0x3,
};

#define LC_POWER_EVENT_CLEAR		BIT(0)

#define LC_POWER_EVENT_VALID		BIT(0)
#define LC_POWER_EVENT_WAKE		BIT(1)	/* from suspend, not a start */

struct scmi_msg_lc_power_event_reason {
	__le32 source;
	__le32 source_detail;
	__le32 stop_cause;
	__le32 stop_detail;
	__le32 flags;
};

struct scmi_lc_power_event_info {
	u32 version;
};

struct scmi_lc_power_event_proto_ops {
	u32 (*version)(const struct scmi_protocol_handle *ph);
	int (*take_reason)(const struct scmi_protocol_handle *ph, u32 *source,
			   u32 *detail, u32 *flags);
};

static u32 scmi_lc_power_event_version(const struct scmi_protocol_handle *ph)
{
	struct scmi_lc_power_event_info *pi = ph->get_priv(ph);

	return pi->version;
}

static int scmi_lc_power_event_take_reason(const struct scmi_protocol_handle *ph,
					   u32 *source, u32 *detail, u32 *flags)
{
	struct scmi_msg_lc_power_event_reason *resp;
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, LC_POWER_EVENT_GET_REASON,
				      sizeof(__le32), sizeof(*resp), &t);
	if (ret)
		return ret;

	*(__le32 *)t->tx.buf = cpu_to_le32(LC_POWER_EVENT_CLEAR);

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		resp = t->rx.buf;
		if (t->rx.len != sizeof(*resp)) {
			ret = -EPROTO;
		} else {
			*source = le32_to_cpu(resp->source);
			*detail = le32_to_cpu(resp->source_detail);
			*flags = le32_to_cpu(resp->flags);
		}
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static const struct scmi_lc_power_event_proto_ops scmi_lc_power_event_proto_ops = {
	.version = scmi_lc_power_event_version,
	.take_reason = scmi_lc_power_event_take_reason,
};

static int scmi_lc_power_event_protocol_init(const struct scmi_protocol_handle *ph)
{
	struct scmi_lc_power_event_info *pi;

	pi = devm_kzalloc(ph->dev, sizeof(*pi), GFP_KERNEL);
	if (!pi)
		return -ENOMEM;

	/* 7.4: the core reads the version into ph->version before instance_init. */
	pi->version = ph->version;

	dev_info(ph->dev, "lc-power-event Version %d.%d\n",
		 PROTOCOL_REV_MAJOR(pi->version), PROTOCOL_REV_MINOR(pi->version));

	return ph->set_priv(ph, pi);
}

static const struct scmi_protocol scmi_lc_power_event = {
	.id = SCMI_PROTOCOL_LC_POWER_EVENT,
	.owner = THIS_MODULE,
	.instance_init = &scmi_lc_power_event_protocol_init,
	.ops = &scmi_lc_power_event_proto_ops,
	.supported_version = SCMI_PROTOCOL_SUPPORTED_VERSION,
	/* Vendor-only: any sub-vendor (h5-ar100) */
	.vendor_id = SCMI_LC_VENDOR,
};

struct lc_power_event {
	const struct scmi_lc_power_event_proto_ops *ops;
	struct scmi_protocol_handle *ph;
};

static int lc_power_event_resume_early(struct device *dev)
{
	static const char * const sources[] = {
		[1] = "rtc",
		[2] = "key",
		[3] = "ir",
		[4] = "cec",
		/* 5 is a restart, no wake */
		[6] = "console",	/* 1.2 */
		[7] = "ethernet",	/* 1.2 */
		[8] = "timeout",	/* 1.3: the SC's own wake timer */
		[9] = "vad",		/* 1.4: the SM1 VAD, a listening sleep */
	};
	struct lc_power_event *pe = dev_get_drvdata(dev);
	u32 source, detail, flags;
	char line[16];
	int ret;

	/* no firmware runs in s2idle */
	if (pm_suspend_target_state != PM_SUSPEND_MEM)
		return 0;

	ret = pe->ops->take_reason(pe->ph, &source, &detail, &flags);
	if (ret) {
		dev_warn(dev, "wake reason not read: %d\n", ret);
		return 0;
	}

	/* the raw record, for a wake that reads "unknown" */
	dev_dbg(dev, "record: source %u detail %u flags %#x\n", source, detail,
		flags);

	if (!(flags & LC_POWER_EVENT_VALID) || !(flags & LC_POWER_EVENT_WAKE))
		return 0;

	if (source < ARRAY_SIZE(sources) && sources[source]) {
		pm_wake_reason_report(sources[source]);
	} else if (!source && detail) {
		snprintf(line, sizeof(line), "line %u", detail);
		pm_wake_reason_report(line);
	}

	return 0;
}

static const struct dev_pm_ops lc_power_event_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(NULL, lc_power_event_resume_early)
};

static int lc_power_event_probe(struct scmi_device *sdev)
{
	struct lc_power_event *pe;

	if (!sdev->handle)
		return -ENODEV;

	pe = devm_kzalloc(&sdev->dev, sizeof(*pe), GFP_KERNEL);
	if (!pe)
		return -ENOMEM;

	pe->ops = sdev->handle->devm_protocol_get(sdev,
						  SCMI_PROTOCOL_LC_POWER_EVENT,
						  &pe->ph);
	if (IS_ERR(pe->ops))
		return PTR_ERR(pe->ops);

	if (pe->ops->version(pe->ph) < LC_POWER_EVENT_VERSION_MARK) {
		dev_info(&sdev->dev, "firmware too old to take its wake reason\n");
		return -ENODEV;
	}

	dev_set_drvdata(&sdev->dev, pe);

	return 0;
}

static const struct scmi_device_id lc_power_event_id_table[] = {
	{ SCMI_PROTOCOL_LC_POWER_EVENT, "lc-power-event", SCMI_LC_VENDOR },
	{ }
};
MODULE_DEVICE_TABLE(scmi, lc_power_event_id_table);

static struct scmi_driver lc_power_event_driver = {
	.name = "scmi-lc-power-event",
	.probe = lc_power_event_probe,
	.id_table = lc_power_event_id_table,
	.driver = {
		.pm = pm_sleep_ptr(&lc_power_event_pm_ops),
	},
};

static int __init lc_power_event_init(void)
{
	int ret;

	ret = scmi_protocol_register(&scmi_lc_power_event);
	if (ret)
		return ret;

	ret = scmi_register(&lc_power_event_driver);
	if (ret)
		scmi_protocol_unregister(&scmi_lc_power_event);

	return ret;
}
module_init(lc_power_event_init);

static void __exit lc_power_event_exit(void)
{
	scmi_unregister(&lc_power_event_driver);
	scmi_protocol_unregister(&scmi_lc_power_event);
}
module_exit(lc_power_event_exit);

MODULE_ALIAS("scmi-protocol-" __stringify(SCMI_PROTOCOL_LC_POWER_EVENT) "-" SCMI_LC_VENDOR);
MODULE_DESCRIPTION("Libre Computer SCMI power-event vendor protocol");
MODULE_LICENSE("GPL");
