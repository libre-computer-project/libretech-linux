// SPDX-License-Identifier: GPL-2.0
/*
 * SCMI vendor protocol 0x86 "lc-dram-hold" (Libre Computer)
 *
 * The Amlogic G12 open SC's refresh governor stops DRAM itself: a
 * once-a-second MR4 read (8-58 us) and a self-refresh park (52-62 us) at each
 * refresh-interval change. A playback FIFO at full rate lasts about 9 us, so
 * each stop replays old samples. A driver holds the SC off those stops while
 * such DMA may run: the first lc_dram_hold_get() sends SET_HOLD 1, and the
 * last lc_dram_hold_put() sends SET_HOLD 0. While held the SC reads no MR4
 * and makes no relax. Its park from 1x to 2x waits for a display blanking
 * window (a park stops the display's port too), so SET_HOLD 1 may answer
 * "pending": the get asks again every 20 ms until it is not, and returns
 * after, before the caller starts its DMA. With no window the SC parks
 * anyway within about 3 s (its stale sample).
 * (scp-firmware mod_g12a_lc_dram_hold.c, SCP_G12A_REFRESH_GOV_MR4_HOLD.)
 *
 *   id 0  PROTOCOL_VERSION
 *   id 1  PROTOCOL_ATTRIBUTES
 *   id 2  PROTOCOL_MESSAGE_ATTRIBUTES
 *   id 3  SET_HOLD hold -> field, pending
 *
 * The SC lists 0x86 only when it honours the hold, so on any other SC no
 * device binds and the calls are no-ops. The SC's state is not known until
 * it answers: the probe sends the count (0) at once, so a hold an earlier
 * kernel left (kexec) is dropped, and a failed SET_HOLD makes the state
 * unknown again and is retried. The caller always goes on: a stream without
 * the hold behaves as before this protocol.
 */

#define pr_fmt(fmt) "SCMI lc-dram-hold - " fmt

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scmi_lc.h>
#include <linux/scmi_lc_dram_hold.h>
#include <linux/scmi_protocol.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "../../protocols.h"

#define SCMI_PROTOCOL_LC_DRAM_HOLD	0x86
#define SCMI_PROTOCOL_SUPPORTED_VERSION	0x10000

#define LC_DH_POLL_MS		20	/* asking again while the park is pending */
#define LC_DH_WAIT_MS		3500	/* the SC's no-window bound, and margin */
#define LC_DH_RETRY_MS		5000	/* resending after a failed SET_HOLD */

enum scmi_lc_dram_hold_protocol_cmd {
	LC_DRAM_HOLD_SET_HOLD = 0x3,
};

struct scmi_lc_dram_hold_proto_ops {
	int (*set_hold)(const struct scmi_protocol_handle *ph, bool hold,
			u32 *field, bool *pending);
};

static int scmi_lc_dram_hold_set_hold(const struct scmi_protocol_handle *ph,
				      bool hold, u32 *field, bool *pending)
{
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, LC_DRAM_HOLD_SET_HOLD, sizeof(__le32),
				      2 * sizeof(__le32), &t);
	if (ret)
		return ret;

	put_unaligned_le32(hold ? 1 : 0, t->tx.buf);
	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		if (t->rx.len != 2 * sizeof(__le32)) {
			ret = -EPROTO;
		} else {
			*field = get_unaligned_le32(t->rx.buf);
			*pending = get_unaligned_le32(t->rx.buf + 4) != 0;
		}
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static const struct scmi_lc_dram_hold_proto_ops scmi_lc_dram_hold_proto_ops = {
	.set_hold = scmi_lc_dram_hold_set_hold,
};

static int scmi_lc_dram_hold_protocol_init(const struct scmi_protocol_handle *ph)
{
	u32 version;
	int ret;

	ret = ph->xops->version_get(ph, &version);
	if (ret)
		return ret;

	dev_info(ph->dev, "lc-dram-hold Version %d.%d\n",
		 PROTOCOL_REV_MAJOR(version), PROTOCOL_REV_MINOR(version));

	return ph->set_priv(ph, NULL, version);
}

static const struct scmi_protocol scmi_lc_dram_hold = {
	.id = SCMI_PROTOCOL_LC_DRAM_HOLD,
	.owner = THIS_MODULE,
	.instance_init = &scmi_lc_dram_hold_protocol_init,
	.ops = &scmi_lc_dram_hold_proto_ops,
	.supported_version = SCMI_PROTOCOL_SUPPORTED_VERSION,
	/* Vendor-only: any sub-vendor, any implementation. */
	.vendor_id = SCMI_LC_VENDOR,
};

/* ---- the count ---- */

static struct {
	struct mutex lock;		/* everything below */
	const struct scmi_lc_dram_hold_proto_ops *ops;
	struct scmi_protocol_handle *ph;
	struct device *dev;
	unsigned int users;
	bool known;			/* the SC answered, and held is its state */
	bool held;			/* the SC last answered SET_HOLD 1 */
	bool pending;			/* ... with its park still due */
	u32 field;			/* the field in the SC's last answer */
	unsigned int sent, failed, late;
	unsigned int worst_ms;		/* the longest wait for a pending park */
	struct delayed_work retry;
} lc_dh = {
	.lock = __MUTEX_INITIALIZER(lc_dh.lock),
};

/* With lc_dh.lock held: one SET_HOLD; on failure the state is unknown. */
static int lc_dh_send(bool want)
{
	bool pending = false;
	u32 field;
	int ret;

	ret = lc_dh.ops->set_hold(lc_dh.ph, want, &field, &pending);
	lc_dh.sent++;
	if (ret) {
		lc_dh.failed++;
		lc_dh.known = false;
		dev_warn_ratelimited(lc_dh.dev, "SET_HOLD %d: %d\n", want, ret);
		schedule_delayed_work(&lc_dh.retry, msecs_to_jiffies(LC_DH_RETRY_MS));
		return ret;
	}
	lc_dh.known = true;
	lc_dh.held = want;
	lc_dh.pending = pending;
	lc_dh.field = field;
	return 0;
}

/* With lc_dh.lock held: make the SC's hold match the count. */
static void lc_dh_sync(void)
{
	bool want = lc_dh.users > 0;

	if (lc_dh.ops && (!lc_dh.known || want != lc_dh.held))
		lc_dh_send(want);
}

static void lc_dh_retry_work(struct work_struct *work)
{
	mutex_lock(&lc_dh.lock);
	lc_dh_sync();
	mutex_unlock(&lc_dh.lock);
}

/*
 * With lc_dh.lock held: while the SC holds with its park still due, ask
 * again (SET_HOLD 1 is idempotent) until it is not.
 */
static void lc_dh_wait_parked(void)
{
	unsigned long start = jiffies;
	unsigned long end = start + msecs_to_jiffies(LC_DH_WAIT_MS);
	unsigned int ms;

	while (lc_dh.known && lc_dh.held && lc_dh.pending) {
		if (time_after(jiffies, end)) {
			lc_dh.late++;
			dev_warn_ratelimited(lc_dh.dev,
					     "park still pending after %u ms\n",
					     LC_DH_WAIT_MS);
			break;
		}
		msleep(LC_DH_POLL_MS);
		if (lc_dh_send(true))
			break;
	}
	ms = jiffies_to_msecs(jiffies - start);
	if (ms > lc_dh.worst_ms)
		lc_dh.worst_ms = ms;
}

void lc_dram_hold_get(void)
{
	mutex_lock(&lc_dh.lock);
	lc_dh.users++;
	lc_dh_sync();
	if (lc_dh.ops)
		lc_dh_wait_parked();
	mutex_unlock(&lc_dh.lock);
}
EXPORT_SYMBOL_GPL(lc_dram_hold_get);

void lc_dram_hold_put(void)
{
	mutex_lock(&lc_dh.lock);
	if (!WARN_ON_ONCE(!lc_dh.users))
		lc_dh.users--;
	lc_dh_sync();
	mutex_unlock(&lc_dh.lock);
}
EXPORT_SYMBOL_GPL(lc_dram_hold_put);

static int lc_dh_state_show(struct seq_file *s, void *unused)
{
	mutex_lock(&lc_dh.lock);
	seq_printf(s,
		   "bound %d users %u known %d held %d pending %d field %02x sent %u failed %u late %u worst_ms %u\n",
		   lc_dh.ops != NULL, lc_dh.users, lc_dh.known, lc_dh.held,
		   lc_dh.pending, lc_dh.field, lc_dh.sent, lc_dh.failed,
		   lc_dh.late, lc_dh.worst_ms);
	mutex_unlock(&lc_dh.lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(lc_dh_state);

static int lc_dh_probe(struct scmi_device *sdev)
{
	const struct scmi_lc_dram_hold_proto_ops *ops;
	struct scmi_protocol_handle *ph;

	/* An SC that does not honour a hold does not list 0x86: no device. */
	if (!sdev->handle)
		return -ENODEV;

	ops = sdev->handle->devm_protocol_get(sdev, SCMI_PROTOCOL_LC_DRAM_HOLD,
					      &ph);
	if (IS_ERR(ops))
		return PTR_ERR(ops);

	mutex_lock(&lc_dh.lock);
	lc_dh.dev = &sdev->dev;
	lc_dh.ph = ph;
	lc_dh.ops = ops;
	lc_dh_sync();		/* the count now: drops a stale hold, or takes one */
	mutex_unlock(&lc_dh.lock);

	debugfs_create_file("state", 0444,
			    debugfs_create_dir("lc-dram-hold", NULL), NULL,
			    &lc_dh_state_fops);
	return 0;
}

static const struct scmi_device_id lc_dh_id_table[] = {
	{ SCMI_PROTOCOL_LC_DRAM_HOLD, "lc-dram-hold", SCMI_LC_VENDOR },
	{ }
};

static struct scmi_driver lc_dh_driver = {
	.name = "scmi-lc-dram-hold",
	.probe = lc_dh_probe,
	.id_table = lc_dh_id_table,
	.driver = {
		/* Built in, never unbound: lc_dh points into the device. */
		.suppress_bind_attrs = true,
	},
};

static int __init lc_dh_init(void)
{
	int ret;

	INIT_DELAYED_WORK(&lc_dh.retry, lc_dh_retry_work);

	ret = scmi_protocol_register(&scmi_lc_dram_hold);
	if (ret)
		return ret;

	ret = scmi_register(&lc_dh_driver);
	if (ret)
		scmi_protocol_unregister(&scmi_lc_dram_hold);

	return ret;
}
module_init(lc_dh_init);

MODULE_DESCRIPTION("Libre Computer SCMI DRAM hold vendor protocol");
MODULE_LICENSE("GPL");
