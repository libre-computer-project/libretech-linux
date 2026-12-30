/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Read access to the firmware's memory console (coreboot cbmem console) for
 * drivers that need a fact the firmware only reports in its log. The
 * implementation is drivers/firmware/coreboot/memconsole.c.
 */

#ifndef __LINUX_FIRMWARE_COREBOOT_MEMCONSOLE_H
#define __LINUX_FIRMWARE_COREBOOT_MEMCONSOLE_H

#include <linux/errno.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_COREBOOT_MEMCONSOLE_COMMON)
ssize_t memconsole_read_raw(char *buf, loff_t pos, size_t count);
#else
static inline ssize_t memconsole_read_raw(char *buf, loff_t pos, size_t count)
{
	return -ENODEV;
}
#endif

#endif /* __LINUX_FIRMWARE_COREBOOT_MEMCONSOLE_H */
