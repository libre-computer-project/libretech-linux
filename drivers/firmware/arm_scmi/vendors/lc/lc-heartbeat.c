// SPDX-License-Identifier: GPL-2.0
/*
 * SCMI vendor protocol 0x83 "lc-heartbeat" (Libre Computer)
 *
 * The Amlogic G12A/SM1/G12B open SC (scp-firmware mod_g12a_lc_heartbeat.c,
 * built with SCP_G12A_AP_HEARTBEAT) pets the AO watchdog from its MHU poll
 * loop.  Once it has seen this kernel's heartbeat change, it stops that pet
 * when the counter stays still for its grace period, and the AO watchdog
 * resets the chip: a kernel that stops scheduling is reset even when no EE
 * watchdog runs.
 *
 *   id 0  PROTOCOL_VERSION
 *   id 1  PROTOCOL_ATTRIBUTES
 *   id 2  PROTOCOL_MESSAGE_ATTRIBUTES
 *   id 3  GET_WORD -> word_addr, publish_addr, grace_ms
 *
 * The SC lists 0x83 only when it runs the rule, so this driver beats only
 * where something watches, and the SC's build is a board's whole opt-in.
 *
 * The word: [31:28] state, [27:0] a counter this driver advances every
 * second.  States:
 *   RUN     (0x5)  counting
 *   PAUSE   (0x9)  system sleep: the SC keeps petting
 *   RELEASE (0xA)  halt, power-off or kexec: the SC stops watching
 * Anything else reads as "not live" to the SC.  The SC latches only on a
 * change it sees, so the counter starts from the value found + 1: a word an
 * earlier boot left behind is never mistaken for this one.
 *
 * The beat is a delayed_work, not a timer: vpanic() re-enables IRQs before
 * its endless mdelay() loop, so a timer would keep beating inside a panicked
 * kernel (measured on the board, gate G2.1).  Work needs the scheduler, so a
 * panic, a scheduler lockup or a workqueue stall stops the beat; a panic
 * notifier also stops any further write.
 *
 * Restart writes nothing: the reset goes through the EE watchdog, which
 * stops the SC, so a hang on the way down is still reset.  The word is
 * always written whole from the locked copy, and every state write first
 * cancels the work, so a beat on another CPU cannot overwrite PAUSE/RELEASE.
 *
 * Built in only: the kexec test reads kexec_in_progress, which is not
 * exported to modules.
 */

#define pr_fmt(fmt) "SCMI lc-heartbeat - " fmt

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kexec.h>
#include <linux/module.h>
#include <linux/panic_notifier.h>
#include <linux/pm.h>
#include <linux/reboot.h>
#include <linux/scmi_lc.h>
#include <linux/scmi_protocol.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "../../protocols.h"

#define SCMI_PROTOCOL_LC_HEARTBEAT	0x83
#define SCMI_PROTOCOL_SUPPORTED_VERSION	0x10000

enum scmi_lc_heartbeat_protocol_cmd {
	LC_HEARTBEAT_GET_WORD = 0x3,
};

struct scmi_msg_lc_heartbeat_word {
	__le32 word_addr;
	__le32 publish_addr;
	__le32 grace_ms;
};

struct scmi_lc_heartbeat_word {
	u32 word_addr;
	u32 publish_addr;
	u32 grace_ms;
};

struct scmi_lc_heartbeat_proto_ops {
	int (*get_word)(const struct scmi_protocol_handle *ph,
			struct scmi_lc_heartbeat_word *word);
};

static int scmi_lc_heartbeat_get_word(const struct scmi_protocol_handle *ph,
				      struct scmi_lc_heartbeat_word *word)
{
	struct scmi_msg_lc_heartbeat_word *resp;
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, LC_HEARTBEAT_GET_WORD, 0,
				      sizeof(*resp), &t);
	if (ret)
		return ret;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		resp = t->rx.buf;
		if (t->rx.len != sizeof(*resp)) {
			ret = -EPROTO;
		} else {
			word->word_addr = le32_to_cpu(resp->word_addr);
			word->publish_addr = le32_to_cpu(resp->publish_addr);
			word->grace_ms = le32_to_cpu(resp->grace_ms);
		}
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static const struct scmi_lc_heartbeat_proto_ops scmi_lc_heartbeat_proto_ops = {
	.get_word = scmi_lc_heartbeat_get_word,
};

static int scmi_lc_heartbeat_protocol_init(const struct scmi_protocol_handle *ph)
{
	/* 7.4: the core reads the version into ph->version before instance_init. */
	dev_info(ph->dev, "lc-heartbeat Version %d.%d\n",
		 PROTOCOL_REV_MAJOR(ph->version), PROTOCOL_REV_MINOR(ph->version));

	return ph->set_priv(ph, NULL);
}

static const struct scmi_protocol scmi_lc_heartbeat = {
	.id = SCMI_PROTOCOL_LC_HEARTBEAT,
	.owner = THIS_MODULE,
	.instance_init = &scmi_lc_heartbeat_protocol_init,
	.ops = &scmi_lc_heartbeat_proto_ops,
	.supported_version = SCMI_PROTOCOL_SUPPORTED_VERSION,
	/* Vendor-only: any sub-vendor (sm1-m3, g12b-m3), any implementation. */
	.vendor_id = SCMI_LC_VENDOR,
};

/* ---- the beat ---- */

#define LC_HB_STATE		GENMASK(31, 28)
#define LC_HB_COUNTER		GENMASK(27, 0)
#define LC_HB_RUN		0x5
#define LC_HB_PAUSE		0x9
#define LC_HB_RELEASE		0xa
#define LC_HB_PERIOD		HZ

/*
 * The SC's publish, four words the SC writes and nothing else does:
 * [0] magic 'APHB', [1] SC state, [2] last counter the SC saw, [3] the AO
 * watchdog's TCNT (timeout [15:0], count [31:16]).  SC states: 0 unlatched,
 * 1 latched and seeing beats, 2 paused (sleep), 3 stalled (no longer petting:
 * the AO watchdog will reset).
 */
#define LC_HB_PUB_WORDS		4
#define LC_HB_PUB_MAGIC		0x41504842

struct lc_hb {
	struct device *dev;
	void __iomem *word;
	void __iomem *publish;		/* NULL when the SC reported none */
	spinlock_t lock;		/* state, counter, stopped */
	u32 state;
	u32 counter;
	bool stopped;
	bool panicked;			/* set once by the panic notifier */
	struct workqueue_struct *wq;
	struct delayed_work beat;
	struct notifier_block reboot_nb;
	struct notifier_block panic_nb;
};

static u32 lc_hb_compose(struct lc_hb *hb)
{
	return FIELD_PREP(LC_HB_STATE, hb->state) |
	       FIELD_PREP(LC_HB_COUNTER, hb->counter);
}

static void lc_hb_beat(struct work_struct *work)
{
	struct lc_hb *hb = container_of(to_delayed_work(work), struct lc_hb,
					beat);
	unsigned long flags;
	bool again = false;

	spin_lock_irqsave(&hb->lock, flags);
	if (!hb->stopped && !READ_ONCE(hb->panicked)) {
		hb->counter = (hb->counter + 1) & LC_HB_COUNTER;
		writel(lc_hb_compose(hb), hb->word);
		again = true;
	}
	spin_unlock_irqrestore(&hb->lock, flags);

	if (again)
		queue_delayed_work(hb->wq, &hb->beat, LC_HB_PERIOD);
}

/* Cancel the beat, write the state, read it back; restart the beat for RUN. */
static void lc_hb_set_state(struct lc_hb *hb, u32 state)
{
	unsigned long flags;
	u32 written, readback;
	bool run;

	spin_lock_irqsave(&hb->lock, flags);
	hb->stopped = true;
	spin_unlock_irqrestore(&hb->lock, flags);
	cancel_delayed_work_sync(&hb->beat);

	spin_lock_irqsave(&hb->lock, flags);
	hb->state = state;
	written = lc_hb_compose(hb);
	writel(written, hb->word);
	readback = readl(hb->word);
	run = state == LC_HB_RUN;
	hb->stopped = !run;
	spin_unlock_irqrestore(&hb->lock, flags);

	if (run)
		queue_delayed_work(hb->wq, &hb->beat, LC_HB_PERIOD);

	dev_info(hb->dev, "state %x: wrote %08x, read back %08x\n",
		 state, written, readback);
}

static int lc_hb_panic(struct notifier_block *nb, unsigned long action,
		       void *data)
{
	struct lc_hb *hb = container_of(nb, struct lc_hb, panic_nb);

	/* Atomic context: no lock, no cancel; the beat checks this flag. */
	WRITE_ONCE(hb->panicked, true);
	return NOTIFY_DONE;
}

static int lc_hb_reboot(struct notifier_block *nb, unsigned long action,
			void *data)
{
	struct lc_hb *hb = container_of(nb, struct lc_hb, reboot_nb);

	if (action == SYS_HALT || action == SYS_POWER_OFF ||
	    (action == SYS_RESTART && IS_ENABLED(CONFIG_KEXEC_CORE) &&
	     kexec_in_progress))
		lc_hb_set_state(hb, LC_HB_RELEASE);

	return NOTIFY_DONE;
}

static int lc_hb_suspend_noirq(struct device *dev)
{
	lc_hb_set_state(dev_get_drvdata(dev), LC_HB_PAUSE);
	return 0;
}

static int lc_hb_resume_noirq(struct device *dev)
{
	lc_hb_set_state(dev_get_drvdata(dev), LC_HB_RUN);
	return 0;
}

/*
 * debugfs lc-heartbeat/state: this driver's word and the SC's publish, one
 * line each -- "word W" and "sc magic M state S last C tcnt T" -- so a
 * reader sees whether the SC latched on this kernel's beat.
 */
static int lc_hb_state_show(struct seq_file *s, void *unused)
{
	struct lc_hb *hb = s->private;
	u32 pub[LC_HB_PUB_WORDS];
	int i;

	seq_printf(s, "word %08x\n", readl(hb->word));
	if (!hb->publish) {
		seq_puts(s, "sc none\n");
		return 0;
	}
	for (i = 0; i < LC_HB_PUB_WORDS; i++)
		pub[i] = readl(hb->publish + i * sizeof(u32));
	seq_printf(s, "sc magic %08x%s state %u last %07x tcnt %08x\n",
		   pub[0], pub[0] == LC_HB_PUB_MAGIC ? "" : " (not APHB)",
		   pub[1], pub[2], pub[3]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(lc_hb_state);

static const struct dev_pm_ops lc_hb_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(lc_hb_suspend_noirq, lc_hb_resume_noirq)
};

static int lc_hb_probe(struct scmi_device *sdev)
{
	const struct scmi_lc_heartbeat_proto_ops *ops;
	struct scmi_lc_heartbeat_word where;
	struct scmi_protocol_handle *ph;
	struct device *dev = &sdev->dev;
	struct lc_hb *hb;
	u32 found;
	int ret;

	/*
	 * Compat: an SC built before protocol 0x83, or without
	 * SCP_G12A_AP_HEARTBEAT, does not list it, and arm_scmi creates no
	 * device here: this kernel then never beats (backward, policy P14).
	 * An upstream kernel has no driver for protocol@83 and never beats the
	 * word, so the SC never latches (forward).  Both are permanent.
	 */
	if (!sdev->handle)
		return -ENODEV;

	ops = sdev->handle->devm_protocol_get(sdev, SCMI_PROTOCOL_LC_HEARTBEAT,
					      &ph);
	if (IS_ERR(ops))
		return PTR_ERR(ops);

	ret = ops->get_word(ph, &where);
	if (ret)
		return dev_err_probe(dev, ret, "GET_WORD\n");
	if (!where.word_addr || !IS_ALIGNED(where.word_addr, sizeof(u32)))
		return dev_err_probe(dev, -EINVAL, "bad heartbeat word %08x\n",
				     where.word_addr);
	if (where.grace_ms <= 2 * jiffies_to_msecs(LC_HB_PERIOD))
		return dev_err_probe(dev, -EINVAL,
				     "grace %u ms too short for a %u ms beat\n",
				     where.grace_ms,
				     jiffies_to_msecs(LC_HB_PERIOD));

	hb = devm_kzalloc(dev, sizeof(*hb), GFP_KERNEL);
	if (!hb)
		return -ENOMEM;
	hb->dev = dev;
	spin_lock_init(&hb->lock);

	/*
	 * Map WITHOUT requesting: the word lies in the SC's SRAM window, which
	 * the mmio-sram node already claims and reserves it from (the DT's
	 * sc-heartbeat-sram@200).
	 */
	hb->word = devm_ioremap(dev, where.word_addr, sizeof(u32));
	if (!hb->word)
		return -ENOMEM;
	/* The publish is only read (debugfs); an SC that names none has none. */
	if (where.publish_addr && IS_ALIGNED(where.publish_addr, sizeof(u32)))
		hb->publish = devm_ioremap(dev, where.publish_addr,
					   LC_HB_PUB_WORDS * sizeof(u32));

	found = readl(hb->word);
	hb->counter = (FIELD_GET(LC_HB_COUNTER, found) + 1) & LC_HB_COUNTER;
	hb->state = LC_HB_RUN;
	/*
	 * Own workqueue: WQ_MEM_RECLAIM gives the beat a rescuer, so memory
	 * pressure that keeps a pool from creating workers does not stall it
	 * into a false reset; WQ_HIGHPRI keeps it off the nice-0 pool;
	 * WQ_UNBOUND lets any housekeeping CPU beat the SC so an isolated
	 * SCHED_FIFO RT core (with fair_server off) cannot starve it into a
	 * false AO-watchdog reset.  Never destroyed: built in, unbind
	 * suppressed.
	 */
	hb->wq = alloc_workqueue("lc-heartbeat",
				 WQ_MEM_RECLAIM | WQ_HIGHPRI | WQ_UNBOUND, 1);
	if (!hb->wq)
		return -ENOMEM;
	INIT_DELAYED_WORK(&hb->beat, lc_hb_beat);
	dev_set_drvdata(dev, hb);

	hb->reboot_nb.notifier_call = lc_hb_reboot;
	hb->reboot_nb.priority = INT_MIN;	/* last: as late as the chain allows */
	ret = devm_register_reboot_notifier(dev, &hb->reboot_nb);
	if (ret)
		return dev_err_probe(dev, ret, "reboot notifier\n");

	/*
	 * Registered last, once probe cannot fail: built in with unbind
	 * suppressed, the device (and so hb) lives as long as the kernel.
	 */
	hb->panic_nb.notifier_call = lc_hb_panic;
	hb->panic_nb.priority = INT_MAX;	/* first: stop the beat at once */
	atomic_notifier_chain_register(&panic_notifier_list, &hb->panic_nb);

	dev_info(dev, "word %08x, SC publish %08x, grace %u ms: found %08x, starting at counter %07x\n",
		 where.word_addr, where.publish_addr, where.grace_ms, found,
		 hb->counter);
	debugfs_create_file("state", 0444,
			    debugfs_create_dir("lc-heartbeat", NULL), hb,
			    &lc_hb_state_fops);
	lc_hb_set_state(hb, LC_HB_RUN);
	return 0;
}

static const struct scmi_device_id lc_hb_id_table[] = {
	{ SCMI_PROTOCOL_LC_HEARTBEAT, "lc-heartbeat", SCMI_LC_VENDOR },
	{ }
};

static struct scmi_driver lc_hb_driver = {
	.name = "scmi-lc-heartbeat",
	.probe = lc_hb_probe,
	.id_table = lc_hb_id_table,
	.driver = {
		.pm = pm_sleep_ptr(&lc_hb_pm_ops),
		.suppress_bind_attrs = true,
	},
};

static int __init lc_hb_init(void)
{
	int ret;

	ret = scmi_protocol_register(&scmi_lc_heartbeat);
	if (ret)
		return ret;

	ret = scmi_register(&lc_hb_driver);
	if (ret)
		scmi_protocol_unregister(&scmi_lc_heartbeat);

	return ret;
}
module_init(lc_hb_init);

MODULE_DESCRIPTION("Libre Computer SCMI AP heartbeat vendor protocol");
MODULE_LICENSE("GPL");
