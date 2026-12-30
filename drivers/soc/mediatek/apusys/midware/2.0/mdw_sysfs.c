// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/device.h>
#include <linux/uaccess.h>

#include "mdw_cmn.h"

static uint32_t g_sched_plcy_show;

static ssize_t reserv_time_remain_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct mdw_device *mdev = mdw_dev;
	uint32_t num = 0;

	if (!mdev) {
		mdw_drv_err("no mdw device\n");
		return -ENODEV;
	}

	/* get dma normal task num */
	num = mdev->plat_funcs->get_info(mdev, MDW_INFO_RESERV_TIME_REMAIN);
	return sysfs_emit(buf, "%u\n", num);
}
static DEVICE_ATTR_RO(reserv_time_remain);

static ssize_t dsp_task_num_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct mdw_device *mdev = mdw_dev;
	uint32_t num = 0;

	if (!mdev) {
		mdw_drv_err("no mdw device\n");
		return -ENODEV;
	}

	/* get dma normal task num */
	num = mdev->plat_funcs->get_info(mdev, MDW_INFO_NORMAL_TASK_DSP);
	return sysfs_emit(buf, "%u\n", num);
}
static DEVICE_ATTR_RO(dsp_task_num);

static ssize_t dla_task_num_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct mdw_device *mdev = mdw_dev;
	uint32_t num = 0;

	if (!mdev) {
		mdw_drv_err("no mdw device\n");
		return -ENODEV;
	}

	/* get dla normal task num */
	num = mdev->plat_funcs->get_info(mdev, MDW_INFO_NORMAL_TASK_DLA);
	return sysfs_emit(buf, "%u\n", num);
}
static DEVICE_ATTR_RO(dla_task_num);

static ssize_t dma_task_num_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct mdw_device *mdev = mdw_dev;
	uint32_t num = 0;

	if (!mdev) {
		mdw_drv_err("no mdw device\n");
		return -ENODEV;
	}

	/* get dma normal task num */
	num = mdev->plat_funcs->get_info(mdev, MDW_INFO_NORMAL_TASK_DMA);
	return sysfs_emit(buf, "%u\n", num);
}
static DEVICE_ATTR_RO(dma_task_num);

static struct attribute *mdw_task_attrs[] = {
	&dev_attr_dsp_task_num.attr,
	&dev_attr_dla_task_num.attr,
	&dev_attr_dma_task_num.attr,
	NULL,
};

static struct attribute_group mdw_devinfo_attr_group = {
	.name	= "queue",
	.attrs	= mdw_task_attrs,
};

//------------------------------
static ssize_t policy_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return -EINVAL;
}

static ssize_t policy_store(struct device *dev,
	struct device_attribute *attr, const char *buf,
	size_t count)
{
	return -EINVAL;
}
static DEVICE_ATTR_RW(policy);

/* hold a CPU latency request while commands are in flight (mdw_lat.c) */
static ssize_t cpu_latency_qos_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	if (!mdw_dev)
		return -ENODEV;

	return sysfs_emit(buf, "%d\n", mdw_lat_enabled(mdw_dev));
}

static ssize_t cpu_latency_qos_store(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	bool on;
	int ret;

	if (!mdw_dev)
		return -ENODEV;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	mdw_lat_set_enable(mdw_dev, on);
	return count;
}
static DEVICE_ATTR_RW(cpu_latency_qos);

static ssize_t cpu_latency_qos_held_show(struct device *dev, struct device_attribute *attr,
					 char *buf)
{
	if (!mdw_dev)
		return -ENODEV;

	return sysfs_emit(buf, "%d\n", mdw_lat_held(mdw_dev));
}
static DEVICE_ATTR_RO(cpu_latency_qos_held);

/* vote DRAM bandwidth while commands are in flight (mdw_lat.c) */
static ssize_t dram_vote_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	if (!mdw_dev)
		return -ENODEV;

	return sysfs_emit(buf, "%d\n", mdw_bw_enabled(mdw_dev));
}

static ssize_t dram_vote_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	bool on;
	int ret;

	if (!mdw_dev)
		return -ENODEV;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	mdw_bw_set_enable(mdw_dev, on);
	return count;
}
static DEVICE_ATTR_RW(dram_vote);

static ssize_t dram_vote_held_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	if (!mdw_dev)
		return -ENODEV;

	return sysfs_emit(buf, "%d\n", mdw_bw_held(mdw_dev));
}
static DEVICE_ATTR_RO(dram_vote_held);

static struct attribute *mdw_sched_attrs[] = {
	&dev_attr_policy.attr,
	&dev_attr_reserv_time_remain.attr,
	&dev_attr_cpu_latency_qos.attr,
	&dev_attr_cpu_latency_qos_held.attr,
	&dev_attr_dram_vote.attr,
	&dev_attr_dram_vote_held.attr,
	NULL,
};

static struct attribute_group mdw_sched_attr_group = {
	.name	= "sched",
	.attrs	= mdw_sched_attrs,
};

//------------------------------
static ssize_t mem_statistics_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int n = 0;

	//ToDo
	//mdw_usr_sys_aee_mem(buf, &n);

	return n;
}
static DEVICE_ATTR_RO(mem_statistics);

static struct attribute *mdw_mem_attrs[] = {
	&dev_attr_mem_statistics.attr,
	NULL,
};

static struct attribute_group mdw_mem_attr_group = {
	.name	= "memory",
	.attrs	= mdw_mem_attrs,
};

//------------------------------
static ssize_t ulog_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct mdw_device *mdev = mdw_dev;
	uint32_t log_lv = 0;

	if (!mdev) {
		mdw_drv_err("no mdw device\n");
		return -ENODEV;
	}

	log_lv = mdev->plat_funcs->get_info(mdev, MDW_INFO_ULOG);
	return sysfs_emit(buf, "%u\n", log_lv);
}

static ssize_t ulog_store(struct device *dev,
	struct device_attribute *attr, const char *buf,
	size_t count)
{
	struct mdw_device *mdev = mdw_dev;
	uint32_t val = 0;

	if (!mdev) {
		mdw_drv_err("no mdw device\n");
		return -ENODEV;
	}

	if (!kstrtouint(buf, 0, &val)) {
		mdw_drv_info("set ulog(%u)\n", val);
		mdev->plat_funcs->set_param(mdev, MDW_INFO_ULOG, val);
	}

	return count;
}
static DEVICE_ATTR_RW(ulog);

static ssize_t klog_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct mdw_device *mdev = mdw_dev;
	uint32_t log_lv = 0;

	if (!mdev) {
		mdw_drv_err("no mdw device\n");
		return -ENODEV;
	}

	log_lv = mdev->plat_funcs->get_info(mdev, MDW_INFO_KLOG);
	return sysfs_emit(buf, "%u\n", log_lv);
}

static ssize_t klog_store(struct device *dev,
	struct device_attribute *attr, const char *buf,
	size_t count)
{
	struct mdw_device *mdev = mdw_dev;
	uint32_t val = 0;

	if (!mdev) {
		mdw_drv_err("no mdw device\n");
		return -ENODEV;
	}

	if (!kstrtouint(buf, 0, &val)) {
		mdw_drv_info("set klog(%u)\n", val);
		mdev->plat_funcs->set_param(mdev, MDW_INFO_KLOG, val);
	}

	return count;
}
static DEVICE_ATTR_RW(klog);

static ssize_t tlog_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	uint32_t log_lv = 0;

	log_lv = cfg_apusys_trace;
	return sysfs_emit(buf, "%u\n", log_lv);
}

static ssize_t tlog_store(struct device *dev,
	struct device_attribute *attr, const char *buf,
	size_t count)
{
	uint32_t val = 0;

	if (!kstrtouint(buf, 0, &val)) {
		mdw_drv_info("set tlog(%u)\n", val);
		cfg_apusys_trace = val;
	}

	return count;
}
static DEVICE_ATTR_RW(tlog);

static struct attribute *mdw_log_attrs[] = {
	&dev_attr_ulog.attr,
	&dev_attr_klog.attr,
	&dev_attr_tlog.attr,
	NULL,
};

static struct attribute_group mdw_log_attr_group = {
	.name	= "log",
	.attrs	= mdw_log_attrs,
};

//------------------------------
int mdw_sysfs_init(struct mdw_device *mdev)
{
	int ret = 0;

	g_sched_plcy_show = 0;

	/* create /sys/class/misc/apusys/xxx */
	ret = sysfs_create_group(&mdev->misc_dev->this_device->kobj,
		&mdw_devinfo_attr_group);
	if (ret)
		mdw_drv_err("create mdw devinfo attr fail, ret %d\n", ret);

	ret = sysfs_create_group(&mdev->misc_dev->this_device->kobj,
		&mdw_sched_attr_group);
	if (ret)
		mdw_drv_err("create mdw sched attr fail, ret %d\n", ret);

	ret = sysfs_create_group(&mdev->misc_dev->this_device->kobj,
		&mdw_log_attr_group);
	if (ret)
		mdw_drv_err("create mdw log attr fail, ret %d\n", ret);

	ret = sysfs_create_group(&mdev->misc_dev->this_device->kobj,
		&mdw_mem_attr_group);
	if (ret)
		mdw_drv_err("create mdw mem attr fail, ret %d\n", ret);

	return ret;
}

void mdw_sysfs_deinit(struct mdw_device *mdev)
{
	struct device *dev = mdev->misc_dev->this_device;

	sysfs_remove_group(&dev->kobj, &mdw_mem_attr_group);
	sysfs_remove_group(&dev->kobj, &mdw_log_attr_group);
	sysfs_remove_group(&dev->kobj, &mdw_sched_attr_group);
	sysfs_remove_group(&dev->kobj, &mdw_devinfo_attr_group);
}
