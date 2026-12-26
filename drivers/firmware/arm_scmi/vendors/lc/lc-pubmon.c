// SPDX-License-Identifier: GPL-2.0
/*
 * SCMI vendor protocol 0x82 "lc-pubmon" (Libre Computer)
 *
 * The GXL open SC (scp-firmware mod_gxl_lc_pubmon.c, built with
 * SCP_GXL_LC_PUBMON) samples the DDR PHY (PUB) into a 1 KiB block in share
 * SRAM it has opened to non-secure reads. This boot's SC answers whether the
 * sampler runs and where the block is; the PUB monitor reads the block only
 * on that answer (policy P15), never on a DT status a bootloader set, so a
 * DTB from any path can never make it read a window the SC did not open.
 *
 *   id 0  PROTOCOL_VERSION         major 1 only
 *   id 1  PROTOCOL_ATTRIBUTES
 *   id 2  PROTOCOL_MESSAGE_ATTRIBUTES
 *   id 3  PUBMON_GET_BLOCK -> flags (bit 0 running), block_ns_addr,
 *                             block_size, block_version
 *
 * The PUB monitor is a platform device that may probe before or after this
 * one, so it registers a callback (lc_scmi_pubmon_watch()) and gets the
 * answer when both are there. Built in, unbind suppressed: the answer is
 * taken once, at bind.
 */

#define pr_fmt(fmt) "SCMI lc-pubmon - " fmt

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scmi_lc.h>
#include <linux/scmi_lc_pubmon.h>
#include <linux/scmi_protocol.h>

#include "../../protocols.h"

#define SCMI_PROTOCOL_SUPPORTED_VERSION	0x10000

enum scmi_lc_pubmon_protocol_cmd {
	LC_PUBMON_GET_BLOCK = 0x3,
};

struct scmi_msg_lc_pubmon_block {
	__le32 flags;
	__le32 block_ns_addr;
	__le32 block_size;
	__le32 block_version;
};

struct scmi_lc_pubmon_proto_ops {
	int (*get_block)(const struct scmi_protocol_handle *ph,
			 struct lc_scmi_pubmon_block *blk);
};

static int scmi_lc_pubmon_get_block(const struct scmi_protocol_handle *ph,
				    struct lc_scmi_pubmon_block *blk)
{
	struct scmi_msg_lc_pubmon_block *resp;
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, LC_PUBMON_GET_BLOCK, 0, sizeof(*resp), &t);
	if (ret)
		return ret;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		resp = t->rx.buf;
		if (t->rx.len != sizeof(*resp)) {
			ret = -EPROTO;
		} else {
			blk->flags = le32_to_cpu(resp->flags);
			blk->addr = le32_to_cpu(resp->block_ns_addr);
			blk->size = le32_to_cpu(resp->block_size);
			blk->version = le32_to_cpu(resp->block_version);
		}
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static const struct scmi_lc_pubmon_proto_ops scmi_lc_pubmon_proto_ops = {
	.get_block = scmi_lc_pubmon_get_block,
};

static int scmi_lc_pubmon_protocol_init(const struct scmi_protocol_handle *ph)
{
	u32 version;
	int ret;

	ret = ph->xops->version_get(ph, &version);
	if (ret)
		return ret;

	dev_info(ph->dev, "lc-pubmon Version %d.%d\n",
		 PROTOCOL_REV_MAJOR(version), PROTOCOL_REV_MINOR(version));

	/* A later major is another contract: refuse it rather than guess. */
	if (PROTOCOL_REV_MAJOR(version) != PROTOCOL_REV_MAJOR(SCMI_PROTOCOL_SUPPORTED_VERSION))
		return -EPROTONOSUPPORT;

	return ph->set_priv(ph, NULL, version);
}

static const struct scmi_protocol scmi_lc_pubmon = {
	.id = SCMI_PROTOCOL_LC_PUBMON,
	.owner = THIS_MODULE,
	.instance_init = &scmi_lc_pubmon_protocol_init,
	.ops = &scmi_lc_pubmon_proto_ops,
	.supported_version = SCMI_PROTOCOL_SUPPORTED_VERSION,
	/* Vendor-only: any sub-vendor (gxl-m3), any implementation. */
	.vendor_id = SCMI_LC_VENDOR,
};

/* ---- the one consumer ---- */

static DEFINE_MUTEX(lc_pubmon_lock);
static struct lc_scmi_pubmon_block lc_pubmon_blk;	/* valid once lc_pubmon_known */
static bool lc_pubmon_known;
static lc_scmi_pubmon_block_fn lc_pubmon_fn;
static void *lc_pubmon_ctx;
static const struct scmi_lc_pubmon_proto_ops *lc_pubmon_ops;	/* valid while this */
static const struct scmi_protocol_handle *lc_pubmon_ph;		/* device is bound  */

/**
 * lc_scmi_pubmon_watch() - be told this boot's SC's answer
 * @fn: called once with the answer, at once if the SC answered already
 * @ctx: passed to @fn, and the key for lc_scmi_pubmon_unwatch()
 *
 * Return: 0, or -EBUSY if another consumer is registered.
 */
int lc_scmi_pubmon_watch(lc_scmi_pubmon_block_fn fn, void *ctx)
{
	guard(mutex)(&lc_pubmon_lock);

	if (lc_pubmon_fn)
		return -EBUSY;
	lc_pubmon_ctx = ctx;
	if (lc_pubmon_known)
		fn(ctx, &lc_pubmon_blk);
	else
		lc_pubmon_fn = fn;
	return 0;
}
EXPORT_SYMBOL_GPL(lc_scmi_pubmon_watch);

/**
 * lc_scmi_pubmon_unwatch() - no longer be told
 * @ctx: as given to lc_scmi_pubmon_watch()
 *
 * After it returns, the callback is not running and will not be called.
 */
void lc_scmi_pubmon_unwatch(void *ctx)
{
	guard(mutex)(&lc_pubmon_lock);

	if (lc_pubmon_ctx == ctx) {
		lc_pubmon_fn = NULL;
		lc_pubmon_ctx = NULL;
	}
}
EXPORT_SYMBOL_GPL(lc_scmi_pubmon_unwatch);

/**
 * lc_scmi_pubmon_requery() - ask this boot's SC again, now
 * @blk: filled with the answer on success
 *
 * The answer is taken once, at bind, and cached: right for a driver that reads
 * the block for the life of its device, wrong for one that comes back over a
 * hibernate restore. The SC it wakes to may not be the SC that answered, and
 * only an SC's own answer proves that it opened this KiB to non-secure reads.
 * This is that question, asked again. The cached bind-time answer is left
 * alone -- it stays the record of what the SC said at bind, which is what a
 * consumer compares a fresh answer against.
 *
 * Context: Process context. Takes lc_pubmon_lock across the transfer, so the
 * handle cannot be forgotten mid-query, and sleeps on the SCMI transport.
 *
 * Return: 0 on a fresh answer, -ENODEV if this boot's SC never answered (no
 * protocol@82, or its device is gone), else the SCMI error.
 */
int lc_scmi_pubmon_requery(struct lc_scmi_pubmon_block *blk)
{
	guard(mutex)(&lc_pubmon_lock);

	if (!lc_pubmon_ops || !lc_pubmon_ph)
		return -ENODEV;

	return lc_pubmon_ops->get_block(lc_pubmon_ph, blk);
}
EXPORT_SYMBOL_GPL(lc_scmi_pubmon_requery);

static void lc_pubmon_forget_handle(void *data)
{
	guard(mutex)(&lc_pubmon_lock);

	lc_pubmon_ops = NULL;
	lc_pubmon_ph = NULL;
}

static int lc_pubmon_probe(struct scmi_device *sdev)
{
	const struct scmi_lc_pubmon_proto_ops *ops;
	struct scmi_protocol_handle *ph;
	struct device *dev = &sdev->dev;
	struct lc_scmi_pubmon_block blk;
	int ret;

	/*
	 * Compat: an SC without the sampler (SCP_GXL_LC_PUBMON off), an older
	 * SC, or the vendor BL30 does not list 0x82, and arm_scmi creates no
	 * device here: the PUB monitor keeps its own sampler and never reads
	 * the SC's KiB. An old DT without protocol@82 is the same.
	 */
	if (!sdev->handle)
		return -ENODEV;

	ops = sdev->handle->devm_protocol_get(sdev, SCMI_PROTOCOL_LC_PUBMON, &ph);
	if (IS_ERR(ops))
		return PTR_ERR(ops);

	ret = ops->get_block(ph, &blk);
	if (ret)
		return dev_err_probe(dev, ret, "PUBMON_GET_BLOCK\n");

	dev_info(dev, "PUB sampler %s, block at %pa, %u bytes, version %u\n",
		 blk.flags & SCMI_LC_PUBMON_F_RUNNING ? "running" : "not running",
		 &blk.addr, blk.size, blk.version);

	/*
	 * The handle is valid only while this device is bound -- the protocol is
	 * devm-released under us when it goes -- so forget it on teardown rather
	 * than let a later requery reach a freed one. Unbind is suppressed, so
	 * that teardown is the SCMI core's own.
	 */
	ret = devm_add_action_or_reset(dev, lc_pubmon_forget_handle, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "handle clear action\n");

	guard(mutex)(&lc_pubmon_lock);
	lc_pubmon_blk = blk;
	lc_pubmon_known = true;
	lc_pubmon_ops = ops;
	lc_pubmon_ph = ph;
	if (lc_pubmon_fn) {
		lc_pubmon_fn(lc_pubmon_ctx, &lc_pubmon_blk);
		lc_pubmon_fn = NULL;
	}
	return 0;
}

static const struct scmi_device_id lc_pubmon_id_table[] = {
	{ SCMI_PROTOCOL_LC_PUBMON, "lc-pubmon", SCMI_LC_VENDOR },
	{ }
};

static struct scmi_driver lc_pubmon_driver = {
	.name = "scmi-lc-pubmon",
	.probe = lc_pubmon_probe,
	.id_table = lc_pubmon_id_table,
	.driver = {
		.suppress_bind_attrs = true,
	},
};

static int __init lc_pubmon_init(void)
{
	int ret;

	ret = scmi_protocol_register(&scmi_lc_pubmon);
	if (ret)
		return ret;

	ret = scmi_register(&lc_pubmon_driver);
	if (ret)
		scmi_protocol_unregister(&scmi_lc_pubmon);

	return ret;
}
module_init(lc_pubmon_init);

MODULE_DESCRIPTION("Libre Computer SCMI PUB telemetry vendor protocol");
MODULE_LICENSE("GPL");
