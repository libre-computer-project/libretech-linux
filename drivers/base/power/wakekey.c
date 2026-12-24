// SPDX-License-Identifier: GPL-2.0
/*
 * Boot-time wake keys (include/linux/pm_wakekey.h): one table of the
 * bootloader keys that set each wake source's start arm, filled by whichever
 * provider carries each key and read by the source's driver.
 *
 * A key is published once per boot; a second publish of the same key keeps
 * the first and warns, so two providers can never silently disagree.
 * debugfs wakekeys lists the table: "name value origin provider".
 */

#include <linux/debugfs.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/mutex.h>
#include <linux/pm_wakekey.h>
#include <linux/printk.h>
#include <linux/seq_file.h>
#include <linux/string.h>

#define PM_WAKEKEY_MAX		8
#define PM_WAKEKEY_NAME_MAX	32
#define PM_WAKEKEY_PROVIDER_MAX	32

struct pm_wakekey_entry {
	char name[PM_WAKEKEY_NAME_MAX];
	char value[PM_WAKEKEY_VALUE_MAX];
	char provider[PM_WAKEKEY_PROVIDER_MAX];
	enum pm_wakekey_origin origin;
};

struct pm_wakekey_writer {
	char name[PM_WAKEKEY_NAME_MAX];
	pm_wakekey_writer_t write;
	void *data;
};

static DEFINE_MUTEX(pm_wakekey_lock);
static struct pm_wakekey_entry pm_wakekeys[PM_WAKEKEY_MAX];
static unsigned int pm_wakekey_count;
static struct pm_wakekey_writer pm_wakekey_writers[PM_WAKEKEY_MAX];
static unsigned int pm_wakekey_writer_count;

static struct pm_wakekey_entry *pm_wakekey_find(const char *name)
{
	unsigned int i;

	for (i = 0; i < pm_wakekey_count; i++)
		if (!strcmp(pm_wakekeys[i].name, name))
			return &pm_wakekeys[i];

	return NULL;
}

/**
 * pm_wakekey_publish - record a boot-time wake key's resolved value
 * @name: the key, e.g. "wol_wake"
 * @value: its resolved value, the absent default included
 * @origin: whether the user set it
 * @provider: who carried it (for the debugfs listing and warnings)
 *
 * Return: 0, -EEXIST if the key was already published (the first value
 * stays), -ENOSPC if the table is full, -EINVAL for an empty or overlong
 * name or value.
 */
int pm_wakekey_publish(const char *name, const char *value,
		       enum pm_wakekey_origin origin, const char *provider)
{
	struct pm_wakekey_entry *e;
	int ret = 0;

	if (!name || !*name || strlen(name) >= PM_WAKEKEY_NAME_MAX ||
	    !value || strlen(value) >= PM_WAKEKEY_VALUE_MAX)
		return -EINVAL;

	mutex_lock(&pm_wakekey_lock);
	e = pm_wakekey_find(name);
	if (e) {
		pr_warn("wake key %s: %s also offered '%s'; keeping '%s' from %s\n",
			name, provider ?: "?", value, e->value, e->provider);
		ret = -EEXIST;
	} else if (pm_wakekey_count >= PM_WAKEKEY_MAX) {
		ret = -ENOSPC;
	} else {
		e = &pm_wakekeys[pm_wakekey_count++];
		strscpy(e->name, name);
		strscpy(e->value, value);
		strscpy(e->provider, provider ?: "?");
		e->origin = origin;
		pr_info("wake key %s=%s (%s) from %s\n", name, value,
			origin == PM_WAKEKEY_SET ? "set" : "absent", e->provider);
	}
	mutex_unlock(&pm_wakekey_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(pm_wakekey_publish);

/**
 * pm_wakekey_get - read a boot-time wake key
 * @name: the key
 * @value: buffer for its value
 * @len: size of @value
 * @origin: its origin, may be NULL
 *
 * Return: 0, or -ENOENT when no provider published the key (yet).
 */
int pm_wakekey_get(const char *name, char *value, size_t len,
		   enum pm_wakekey_origin *origin)
{
	struct pm_wakekey_entry *e;
	int ret = -ENOENT;

	mutex_lock(&pm_wakekey_lock);
	e = pm_wakekey_find(name);
	if (e) {
		strscpy(value, e->value, len);
		if (origin)
			*origin = e->origin;
		ret = 0;
	}
	mutex_unlock(&pm_wakekey_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(pm_wakekey_get);

/**
 * pm_wakekey_set_writer - register who holds a key's arm while running
 * @name: the key
 * @write: called with each value the OS sets, in process context; NULL
 *	   removes the writer
 * @data: passed to @write
 *
 * Return: 0, -EEXIST if another writer holds the key, -ENOSPC if the table
 * is full, -EINVAL for an empty or overlong name.
 */
int pm_wakekey_set_writer(const char *name, pm_wakekey_writer_t write,
			  void *data)
{
	struct pm_wakekey_writer *w = NULL;
	unsigned int i;
	int ret = 0;

	if (!name || !*name || strlen(name) >= PM_WAKEKEY_NAME_MAX)
		return -EINVAL;

	mutex_lock(&pm_wakekey_lock);
	for (i = 0; i < pm_wakekey_writer_count; i++)
		if (!strcmp(pm_wakekey_writers[i].name, name))
			w = &pm_wakekey_writers[i];

	if (w && write && w->write) {
		ret = -EEXIST;
	} else if (w) {
		w->write = write;
		w->data = data;
	} else if (!write) {
		ret = 0;
	} else if (pm_wakekey_writer_count >= PM_WAKEKEY_MAX) {
		ret = -ENOSPC;
	} else {
		w = &pm_wakekey_writers[pm_wakekey_writer_count++];
		strscpy(w->name, name);
		w->write = write;
		w->data = data;
	}
	mutex_unlock(&pm_wakekey_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(pm_wakekey_set_writer);

/**
 * pm_wakekey_note - report the value the OS just set for a key's source
 * @name: the key, e.g. "wol_wake"
 * @value: the source's new arm, in the key's own vocabulary ("on", "off")
 *
 * Passes it to the key's writer, if any, so the firmware's copy follows the
 * OS. A failed write is logged; the OS's own arm stands either way.
 */
void pm_wakekey_note(const char *name, const char *value)
{
	pm_wakekey_writer_t write = NULL;
	void *data = NULL;
	unsigned int i;
	int ret;

	mutex_lock(&pm_wakekey_lock);
	for (i = 0; i < pm_wakekey_writer_count; i++)
		if (!strcmp(pm_wakekey_writers[i].name, name)) {
			write = pm_wakekey_writers[i].write;
			data = pm_wakekey_writers[i].data;
		}
	mutex_unlock(&pm_wakekey_lock);

	if (!write)
		return;

	ret = write(value, data);
	if (ret)
		pr_warn("wake key %s: writing '%s' back failed: %d\n", name,
			value, ret);
}
EXPORT_SYMBOL_GPL(pm_wakekey_note);

static int pm_wakekey_show(struct seq_file *s, void *unused)
{
	unsigned int i;

	mutex_lock(&pm_wakekey_lock);
	for (i = 0; i < pm_wakekey_count; i++)
		seq_printf(s, "%s %s %s %s\n", pm_wakekeys[i].name,
			   pm_wakekeys[i].value,
			   pm_wakekeys[i].origin == PM_WAKEKEY_SET ? "set" : "absent",
			   pm_wakekeys[i].provider);
	mutex_unlock(&pm_wakekey_lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pm_wakekey);

static int __init pm_wakekey_debugfs_init(void)
{
	debugfs_create_file("wakekeys", 0444, NULL, NULL, &pm_wakekey_fops);

	return 0;
}
late_initcall(pm_wakekey_debugfs_init);
