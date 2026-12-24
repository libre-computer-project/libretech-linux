// SPDX-License-Identifier: GPL-2.0
/*
 * SCMI vendor protocol 0x84 "lc-vrtc" (Libre Computer)
 *
 * The Amlogic open SCs (scp-firmware mod_gxl_lc_vrtc.c, mod_g12a_lc_vrtc.c)
 * report where the vRTC's kept time is: the four-word record the SC itself
 * advances and reads back after a warm reset. The SC lists 0x84 only where that
 * record is readable by non-secure software for the whole boot (on GXL, in the
 * report KiB the SC opens; on SM1 / G12B, in the always non-secure window), so
 * the vRTC never maps a window the SC did not open.
 *
 *
 *   id 0  PROTOCOL_VERSION
 *   id 1  PROTOCOL_ATTRIBUTES  (1.1: bit 0, the SC keeps the record;
 *                               bit 1, the SC starts the system at the alarm
 *                               the OS hands it at power-off;
 *                               bit 2, the SC keeps whether the record is
 *                               known good, and serves MOVE_TIME)
 *   id 2  PROTOCOL_MESSAGE_ATTRIBUTES
 *   id 3  GET_KEPT -> kept_addr, kept_size
 *   id 4  SET_TIME <- seconds lo, hi    (an RTC write: known good)
 *   id 5  MOVE_TIME <- seconds lo, hi   (bit 2: a clock step, the state kept)
 *
 * The kernel requires version 1.1 with bit 0 set: the SC advances the record
 * while it runs and is its only writer, the vRTC reads it and hands a clock set
 * to the SC (lc_scmi_vrtc_set_time()). An SC that answers 1.0 (0x10000), or 1.1
 * with that bit clear, is refused here and reaches the vRTC as one that lists no
 * 0x84 at all: one dev_warn names the version it answered, and the vRTC runs on
 * the system clock and its wake word with no kept time. No open SC ever shipped
 * 1.0, so requiring 1.1 leaves no board without a kept time.
 *
 * The vRTC (rtc-meson-vrtc) is a platform device that may probe before or
 * after this one, so it registers a callback (lc_scmi_vrtc_kept_watch()) and
 * gets the location when both are there, in either order. Built in, unbind
 * suppressed: the location is known once and stays, until a hibernate restore
 * asks again (lc_scmi_vrtc_refresh()).
 */

#define pr_fmt(fmt) "SCMI lc-vrtc - " fmt

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scmi_lc.h>
#include <linux/scmi_lc_vrtc.h>
#include <linux/scmi_protocol.h>

#include "../../protocols.h"

#define SCMI_PROTOCOL_SUPPORTED_VERSION	0x10001

enum scmi_lc_vrtc_protocol_cmd {
	LC_VRTC_GET_KEPT = 0x3,
	LC_VRTC_SET_TIME = 0x4,
	LC_VRTC_MOVE_TIME = 0x5,
};

struct scmi_msg_lc_vrtc_kept {
	__le32 kept_addr;
	__le32 kept_size;
};

struct scmi_msg_lc_vrtc_set_time {
	__le32 secs_lo;
	__le32 secs_hi;
};

struct scmi_lc_vrtc_info {
	bool sc_wakes;
	bool sc_sync;
};

struct scmi_lc_vrtc_proto_ops {
	int (*get_kept)(const struct scmi_protocol_handle *ph,
			struct lc_scmi_vrtc_kept *kept);
	int (*set_time)(const struct scmi_protocol_handle *ph, time64_t t);
	int (*move_time)(const struct scmi_protocol_handle *ph, time64_t t);
	int (*refresh)(const struct scmi_protocol_handle *ph,
		       struct lc_scmi_vrtc_kept *kept);
};

static int scmi_lc_vrtc_get_kept(const struct scmi_protocol_handle *ph,
				 struct lc_scmi_vrtc_kept *kept)
{
	struct scmi_msg_lc_vrtc_kept *resp;
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, LC_VRTC_GET_KEPT, 0, sizeof(*resp), &t);
	if (ret)
		return ret;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		resp = t->rx.buf;
		if (t->rx.len != sizeof(*resp)) {
			ret = -EPROTO;
		} else {
			kept->addr = le32_to_cpu(resp->kept_addr);
			kept->size = le32_to_cpu(resp->kept_size);
		}
	}

	ph->xops->xfer_put(ph, t);

	if (!ret) {
		const struct scmi_lc_vrtc_info *info = ph->get_priv(ph);

		if (info) {
			kept->sc_wakes = info->sc_wakes;
			kept->sc_sync = info->sc_sync;
		}
	}
	return ret;
}

/* SET_TIME and MOVE_TIME: the same payload, seconds low and high. */
static int scmi_lc_vrtc_send_time(const struct scmi_protocol_handle *ph, u8 cmd,
				  time64_t secs)
{
	struct scmi_msg_lc_vrtc_set_time *req;
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, cmd, sizeof(*req), 0, &t);
	if (ret)
		return ret;

	req = t->tx.buf;
	req->secs_lo = cpu_to_le32(lower_32_bits(secs));
	req->secs_hi = cpu_to_le32(upper_32_bits(secs));
	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_vrtc_set_time(const struct scmi_protocol_handle *ph, time64_t secs)
{
	return scmi_lc_vrtc_send_time(ph, LC_VRTC_SET_TIME, secs);
}

/* Only to an SC that claims bit 2: an older one answers NOT_FOUND. */
static int scmi_lc_vrtc_move_time(const struct scmi_protocol_handle *ph, time64_t secs)
{
	const struct scmi_lc_vrtc_info *info = ph->get_priv(ph);

	if (!info || !info->sc_sync)
		return -EOPNOTSUPP;
	return scmi_lc_vrtc_send_time(ph, LC_VRTC_MOVE_TIME, secs);
}

/* A command without parameters that answers one word. */
static int scmi_lc_vrtc_word(const struct scmi_protocol_handle *ph, u8 cmd, u32 *val)
{
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, cmd, 0, sizeof(__le32), &t);
	if (ret)
		return ret;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		if (t->rx.len != sizeof(__le32))
			ret = -EPROTO;
		else
			*val = le32_to_cpu(*(__le32 *)t->rx.buf);
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

/* PROTOCOL_ATTRIBUTES: one word; bit 0 says the SC keeps the record. */
static int scmi_lc_vrtc_attributes(const struct scmi_protocol_handle *ph, u32 *attr)
{
	return scmi_lc_vrtc_word(ph, PROTOCOL_ATTRIBUTES, attr);
}

/* What an SC that keeps nothing is told, once, by name. */
static void lc_vrtc_no_record_warn(const struct scmi_protocol_handle *ph, u32 version)
{
	dev_warn(ph->dev, "lc-vrtc Version %d.%d keeps no record: no kept time\n",
		 PROTOCOL_REV_MAJOR(version), PROTOCOL_REV_MINOR(version));
}

static int scmi_lc_vrtc_refresh(const struct scmi_protocol_handle *ph,
				struct lc_scmi_vrtc_kept *kept)
{
	struct scmi_lc_vrtc_info *info = ph->get_priv(ph);
	u32 version, attr = 0;
	int ret;

	/*
	 * Every claim is re-read here: an SC that keeps nothing leaves the vRTC
	 * with no record, one that does not wake says so with bit 1 clear, and one
	 * that keeps no "known good" with bit 2 clear.
	 */
	if (!info)
		return -ENODEV;
	info->sc_wakes = false;
	info->sc_sync = false;

	/* Sent here: the core's version is the one it read when it was set up. */
	ret = scmi_lc_vrtc_word(ph, PROTOCOL_VERSION, &version);
	if (ret)
		return ret;
	if (version >= LC_VRTC_VERSION_SC_KEEPS) {
		ret = scmi_lc_vrtc_attributes(ph, &attr);
		if (ret)
			return ret;
	}
	if (!lc_vrtc_keeps_record(version, attr)) {
		lc_vrtc_no_record_warn(ph, version);
		/*
		 * As -ENODEV, so that the vRTC drops the record and does not ask
		 * this SC again: an answer that keeps nothing is no transient one.
		 */
		return -ENODEV;
	}

	info->sc_wakes = attr & LC_VRTC_ATTR_SC_WAKES;
	info->sc_sync = attr & LC_VRTC_ATTR_SC_SYNC;

	return scmi_lc_vrtc_get_kept(ph, kept);
}

static const struct scmi_lc_vrtc_proto_ops scmi_lc_vrtc_proto_ops = {
	.get_kept = scmi_lc_vrtc_get_kept,
	.set_time = scmi_lc_vrtc_set_time,
	.move_time = scmi_lc_vrtc_move_time,
	.refresh = scmi_lc_vrtc_refresh,
};

static int scmi_lc_vrtc_protocol_init(const struct scmi_protocol_handle *ph)
{
	struct scmi_lc_vrtc_info *info;
	/* 7.4: the core reads the version into ph->version before instance_init. */
	u32 version = ph->version, attr = 0;
	int ret;

	info = devm_kzalloc(ph->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	if (version >= LC_VRTC_VERSION_SC_KEEPS) {
		ret = scmi_lc_vrtc_attributes(ph, &attr);
		if (ret)
			return ret;
		info->sc_wakes = attr & LC_VRTC_ATTR_SC_WAKES;
		info->sc_sync = attr & LC_VRTC_ATTR_SC_SYNC;
	}

	/*
	 * The kernel has no writer for the record, so an SC that does not keep it
	 * has none either: refuse it as one that lists no 0x84, so the vRTC gets no
	 * kept time and the board keeps its system clock and its wake word. As
	 * -ENODEV, which lc_vrtc_probe() returns as it does for no 0x84 at all:
	 * the driver core logs no probe failure for it, so the warning above is the
	 * one line this expected refusal prints.
	 */
	if (!lc_vrtc_keeps_record(version, attr)) {
		lc_vrtc_no_record_warn(ph, version);
		return -ENODEV;
	}

	dev_info(ph->dev, "lc-vrtc Version %d.%d, the SC keeps the record%s%s\n",
		 PROTOCOL_REV_MAJOR(version), PROTOCOL_REV_MINOR(version),
		 info->sc_sync ? " and whether it is known good" : "",
		 info->sc_wakes ? ", wakes at a poweroff alarm" : "");

	return ph->set_priv(ph, info);
}

static const struct scmi_protocol scmi_lc_vrtc = {
	.id = SCMI_PROTOCOL_LC_VRTC,
	.owner = THIS_MODULE,
	.instance_init = &scmi_lc_vrtc_protocol_init,
	.ops = &scmi_lc_vrtc_proto_ops,
	.supported_version = SCMI_PROTOCOL_SUPPORTED_VERSION,
	/* Vendor-only: any sub-vendor (gxl-m3, sm1-m3, g12b-m3). */
	.vendor_id = SCMI_LC_VENDOR,
};

/* ---- the one consumer ---- */

static DEFINE_MUTEX(lc_vrtc_lock);
static struct lc_scmi_vrtc_kept lc_vrtc_kept;	/* valid once lc_vrtc_known */
static bool lc_vrtc_known;
static lc_scmi_vrtc_kept_fn lc_vrtc_fn;
static void *lc_vrtc_ctx;
/* For lc_scmi_vrtc_set_time(): set with lc_vrtc_known, never cleared (no unbind). */
static const struct scmi_lc_vrtc_proto_ops *lc_vrtc_ops;
static struct scmi_protocol_handle *lc_vrtc_ph;

/**
 * lc_scmi_vrtc_set_time() - hand a clock set to the SC
 * @t: seconds since the epoch
 *
 * Process context. Return: 0; -ENODEV before the SC answered or on an SC
 * without 0x84, or one that keeps no record (lc_vrtc_probe() refused it).
 */
int lc_scmi_vrtc_set_time(time64_t t)
{
	guard(mutex)(&lc_vrtc_lock);

	if (!lc_vrtc_known)
		return -ENODEV;
	return lc_vrtc_ops->set_time(lc_vrtc_ph, t);
}
EXPORT_SYMBOL_GPL(lc_scmi_vrtc_set_time);

/**
 * lc_scmi_vrtc_move_time() - hand a clock step to the SC
 * @t: seconds since the epoch
 *
 * The record moves to @t and keeps whether it is known good; over an invalid
 * record it is written not known good. Process context. Return: as
 * lc_scmi_vrtc_set_time(), and -EOPNOTSUPP from an SC that does not claim
 * PROTOCOL_ATTRIBUTES bit 2.
 */
int lc_scmi_vrtc_move_time(time64_t t)
{
	guard(mutex)(&lc_vrtc_lock);

	if (!lc_vrtc_known)
		return -ENODEV;
	return lc_vrtc_ops->move_time(lc_vrtc_ph, t);
}
EXPORT_SYMBOL_GPL(lc_scmi_vrtc_move_time);

static bool lc_vrtc_kept_ok(const struct lc_scmi_vrtc_kept *kept)
{
	return kept->addr && IS_ALIGNED(kept->addr, sizeof(u32)) && kept->size >= 16;
}

/**
 * lc_scmi_vrtc_refresh() - ask the SC again who keeps the record, and where
 * @kept: the SC's answer, where 0 is returned
 *
 * After a hibernate restore: the power-on loaded the SC anew, and it may be
 * another one. Until it has answered, lc_scmi_vrtc_set_time() is refused.
 * Process context. Return: 0; -ENODEV if no SC has answered in this kernel
 * (the watch, if there is one, is still armed); else an error of the calls.
 */
int lc_scmi_vrtc_refresh(struct lc_scmi_vrtc_kept *kept)
{
	int ret;

	guard(mutex)(&lc_vrtc_lock);

	if (!lc_vrtc_known)
		return -ENODEV;
	ret = lc_vrtc_ops->refresh(lc_vrtc_ph, kept);
	if (ret)
		return ret;
	if (!lc_vrtc_kept_ok(kept))
		return -EINVAL;
	lc_vrtc_kept = *kept;
	return 0;
}
EXPORT_SYMBOL_GPL(lc_scmi_vrtc_refresh);

/**
 * lc_scmi_vrtc_kept_watch() - be told where the kept time is
 * @fn: called once with the location, at once if the SC answered already
 * @ctx: passed to @fn, and the key for lc_scmi_vrtc_kept_unwatch()
 *
 * Return: 0, or -EBUSY if another consumer is registered.
 */
int lc_scmi_vrtc_kept_watch(lc_scmi_vrtc_kept_fn fn, void *ctx)
{
	guard(mutex)(&lc_vrtc_lock);

	if (lc_vrtc_fn)
		return -EBUSY;
	if (lc_vrtc_known) {
		fn(ctx, &lc_vrtc_kept);
		lc_vrtc_fn = NULL;
		lc_vrtc_ctx = ctx;	/* answered; kept only for unwatch */
		return 0;
	}
	lc_vrtc_fn = fn;
	lc_vrtc_ctx = ctx;
	return 0;
}
EXPORT_SYMBOL_GPL(lc_scmi_vrtc_kept_watch);

/**
 * lc_scmi_vrtc_kept_unwatch() - no longer be told
 * @ctx: as given to lc_scmi_vrtc_kept_watch()
 *
 * After it returns, @fn is not running and will not be called.
 */
void lc_scmi_vrtc_kept_unwatch(void *ctx)
{
	guard(mutex)(&lc_vrtc_lock);

	if (lc_vrtc_ctx == ctx) {
		lc_vrtc_fn = NULL;
		lc_vrtc_ctx = NULL;
	}
}
EXPORT_SYMBOL_GPL(lc_scmi_vrtc_kept_unwatch);

/*
 * The probe asks the SC up to this many times, this far apart. The probe runs
 * once: nothing defers or re-runs it, so without a retry one lost reply would
 * leave the whole boot with no kept time, no set reaching the SC and, on GXL,
 * no poweroff wake. A wedged SC costs at most LC_VRTC_PROBE_TRIES transport
 * timeouts plus the gaps.
 */
#define LC_VRTC_PROBE_TRIES	5
#define LC_VRTC_PROBE_GAP_MS	100

/*
 * An error the next try may not see: a reply lost or late (-ETIMEDOUT), the SC
 * busy (SCMI_ERR_BUSY, -EBUSY), the channel not free (-EAGAIN). Every other
 * error is an answer and is not asked again: -ENODEV (the SC keeps no record),
 * and the SC's own status codes, -EIO (SCMI_ERR_GENERIC, and any status the
 * kernel does not know), -ECOMM, -EOPNOTSUPP, -EINVAL, -EPROTO.
 */
static bool lc_vrtc_transient(int err)
{
	return err == -ETIMEDOUT || err == -EBUSY || err == -EAGAIN;
}

/*
 * Run @attempt until it returns 0 or an error that is not transient, at most
 * @tries times, sleeping @gap_ms between. Return: @attempt's last result.
 */
static int lc_vrtc_retry(int (*attempt)(void *ctx), void *ctx, struct device *dev,
			 unsigned int tries, unsigned int gap_ms)
{
	unsigned int i;
	int ret;

	for (i = 1; ; i++) {
		ret = attempt(ctx);
		if (!ret || !lc_vrtc_transient(ret) || i >= tries)
			return ret;
		if (dev)
			dev_warn(dev, "the SC did not answer (%d), asking again (%u of %u)\n",
				 ret, i + 1, tries);
		msleep(gap_ms);
	}
}

struct lc_vrtc_probe_ctx {
	struct scmi_device *sdev;
	const struct scmi_lc_vrtc_proto_ops *ops;
	struct scmi_protocol_handle *ph;
	struct lc_scmi_vrtc_kept kept;
};

/* One try: the protocol (once it is had, it is kept), then GET_KEPT. */
static int lc_vrtc_probe_once(void *data)
{
	struct lc_vrtc_probe_ctx *c = data;
	const struct scmi_lc_vrtc_proto_ops *ops;

	if (!c->ops) {
		ops = c->sdev->handle->devm_protocol_get(c->sdev, SCMI_PROTOCOL_LC_VRTC,
							 &c->ph);
		if (IS_ERR(ops))
			return PTR_ERR(ops);
		c->ops = ops;
	}
	return c->ops->get_kept(c->ph, &c->kept);
}

static int lc_vrtc_probe(struct scmi_device *sdev)
{
	struct lc_vrtc_probe_ctx c = { .sdev = sdev };
	const struct scmi_lc_vrtc_proto_ops *ops;
	struct scmi_protocol_handle *ph;
	struct device *dev = &sdev->dev;
	struct lc_scmi_vrtc_kept kept;
	int ret;

	/*
	 * Compat: an SC built before protocol 0x84 (or the vendor BL30) does
	 * not list it, and arm_scmi creates no device here: the vRTC then has
	 * no kept time, and maps nothing. An old DT without protocol@84 is the
	 * same.
	 */
	if (!sdev->handle)
		return -ENODEV;

	ret = lc_vrtc_retry(lc_vrtc_probe_once, &c, dev, LC_VRTC_PROBE_TRIES,
			    LC_VRTC_PROBE_GAP_MS);
	if (ret && !c.ops)
		return ret;	/* the protocol's own refusal, as before */
	if (ret)
		return dev_err_probe(dev, ret, "GET_KEPT\n");
	ops = c.ops;
	ph = c.ph;
	kept = c.kept;
	if (!lc_vrtc_kept_ok(&kept))
		return dev_err_probe(dev, -EINVAL, "bad kept-time record %pa, %u bytes\n",
				     &kept.addr, kept.size);

	dev_info(dev, "kept time at %pa, %u bytes\n", &kept.addr, kept.size);

	guard(mutex)(&lc_vrtc_lock);
	lc_vrtc_kept = kept;
	lc_vrtc_ops = ops;
	lc_vrtc_ph = ph;
	lc_vrtc_known = true;
	if (lc_vrtc_fn) {
		lc_vrtc_fn(lc_vrtc_ctx, &lc_vrtc_kept);
		lc_vrtc_fn = NULL;
	}
	return 0;
}

static const struct scmi_device_id lc_vrtc_id_table[] = {
	{ SCMI_PROTOCOL_LC_VRTC, "lc-vrtc", SCMI_LC_VENDOR },
	{ }
};

static struct scmi_driver lc_vrtc_driver = {
	.name = "scmi-lc-vrtc",
	.probe = lc_vrtc_probe,
	.id_table = lc_vrtc_id_table,
	.driver = {
		.suppress_bind_attrs = true,
	},
};

static int __init lc_vrtc_init(void)
{
	int ret;

	ret = scmi_protocol_register(&scmi_lc_vrtc);
	if (ret)
		return ret;

	ret = scmi_register(&lc_vrtc_driver);
	if (ret)
		scmi_protocol_unregister(&scmi_lc_vrtc);

	return ret;
}
module_init(lc_vrtc_init);

#if IS_ENABLED(CONFIG_LC_SCMI_VRTC_KUNIT_TEST)
#include "lc-vrtc-test.c"
#endif

MODULE_DESCRIPTION("Libre Computer SCMI vRTC kept-time vendor protocol");
MODULE_LICENSE("GPL");
