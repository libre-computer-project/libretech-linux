/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef LINUX_DEVICE_ID_SCMI_H
#define LINUX_DEVICE_ID_SCMI_H

#ifdef __KERNEL__
#include <linux/types.h>
#endif

#define SCMI_NAME_SIZE		32
#define SCMI_VENDOR_SIZE	16
#define SCMI_MODULE_PREFIX	"scmi:"

/**
 * struct scmi_device_id - SCMI device identifier
 *
 * @protocol_id: The SCMI protocol the device is for.
 * @name: The device name, unique per @protocol_id.
 * @vendor_id: Optional. When set, the device is created and the driver bound
 *	       only on an SCMI instance whose firmware reports this vendor
 *	       identifier in BASE PROTOCOL_ATTRIBUTES discovery. Needed by
 *	       drivers of vendor protocols (0x80-0xFF), whose ids every vendor
 *	       allocates independently.
 * @sub_vendor_id: Optional, used only with @vendor_id: the sub-vendor
 *		   identifier the firmware must also report.
 */
struct scmi_device_id {
	__u8 protocol_id;
	char name[SCMI_NAME_SIZE];
	char vendor_id[SCMI_VENDOR_SIZE];
	char sub_vendor_id[SCMI_VENDOR_SIZE];
};

#endif /* ifndef LINUX_DEVICE_ID_SCMI_H */
