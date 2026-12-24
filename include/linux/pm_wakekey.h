/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Boot-time wake keys: the bootloader keys that set the arm each wake source
 * starts a boot with (wol_wake, ir_wake, cec_wake, ...), read in one place.
 *
 * A provider publishes each key it carries: the board's always-on firmware
 * where it holds the key (an SCMI vendor client), or the bootloader's
 * hand-off where it does not. A source's driver reads its key when it first
 * attaches and starts from it; any later OS write wins as usual.
 *
 * origin says whether the user set the key or its absent default applies.
 */

#ifndef _LINUX_PM_WAKEKEY_H
#define _LINUX_PM_WAKEKEY_H

#include <linux/errno.h>
#include <linux/types.h>

enum pm_wakekey_origin {
	PM_WAKEKEY_ABSENT,	/* the key's absent default */
	PM_WAKEKEY_SET,		/* set by the user (board config, environment) */
};

/* the longest is ir_wake: four "code/mask" entries */
#define PM_WAKEKEY_VALUE_MAX	80

/*
 * Where the always-on firmware holds a key's arm while running, the provider
 * registers a writer, and the source's driver reports every later OS change
 * through pm_wakekey_note(), so the firmware's copy follows the OS (WoL
 * policy P2: last writer wins). A key with no writer ignores the note.
 */
typedef int (*pm_wakekey_writer_t)(const char *value, void *data);

#ifdef CONFIG_PM_SLEEP
int pm_wakekey_publish(const char *name, const char *value,
		       enum pm_wakekey_origin origin, const char *provider);
int pm_wakekey_get(const char *name, char *value, size_t len,
		   enum pm_wakekey_origin *origin);
int pm_wakekey_set_writer(const char *name, pm_wakekey_writer_t write,
			  void *data);
void pm_wakekey_note(const char *name, const char *value);
#else
static inline int pm_wakekey_publish(const char *name, const char *value,
				     enum pm_wakekey_origin origin,
				     const char *provider)
{
	return -EOPNOTSUPP;
}

static inline int pm_wakekey_get(const char *name, char *value, size_t len,
				 enum pm_wakekey_origin *origin)
{
	return -ENOENT;
}

static inline int pm_wakekey_set_writer(const char *name,
					pm_wakekey_writer_t write, void *data)
{
	return -EOPNOTSUPP;
}

static inline void pm_wakekey_note(const char *name, const char *value)
{
}
#endif

#endif /* _LINUX_PM_WAKEKEY_H */
