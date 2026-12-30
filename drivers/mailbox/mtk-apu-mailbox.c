// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2024 MediaTek Inc.
 */

#include <asm/io.h>
#include <linux/bits.h>
#include <linux/bitops.h>
#include <linux/container_of.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/lockdep.h>
#include <linux/mailbox_controller.h>
#include <linux/mailbox/mtk-apu-mailbox.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>

#define MTK_APU_MBOX_INBOX		(0x0)
#define MTK_APU_MBOX_OUTBOX		(0x20)
#define MTK_APU_MBOX_INBOX_IRQ		(0xc0)
#define MTK_APU_MBOX_OUTBOX_IRQ		(0xc4)
#define MTK_APU_MBOX_INBOX_IRQ_MASK	(0xd0)

#define MTK_APU_MBOX_SPARE_OFF_START	(0x40)
#define MTK_APU_MBOX_SPARE_OFF_END	(0xB0)

/*
 * TX done: the APU clears INBOX_IRQ when it has taken a message, and raises
 * no interrupt for it. The driver checks the register from its own hrtimer,
 * in steps that grow with the wait: the APU usually takes a message within
 * about 20 us, so 5 us steps for the first 100 us, 50 us steps up to 2 ms,
 * then the mailbox core's 1 ms poll period. A done message is reported at
 * most one step late.
 *
 * INBOX_IRQ is read only under the channel lock and only while the core
 * still holds the message as active_req. The core drops it under the same
 * lock in tx_tick(), before a blocking send returns -ETIME and before any
 * client tx_done() runs. So once a client has given up on a message, with
 * whatever tx_tout, or has been told it is done, the driver reads nothing
 * more for it, and the client may let the APU power off.
 *
 * A reply can also release the APU's power, before the timer's next check:
 * the client holds its power reference until the reply is handled, not
 * until TX done. The APU takes a message before it replies, so the receive
 * interrupt settles the message in flight first, while the APU is
 * certainly on and before any client code runs.
 */
#define MTK_APU_MBOX_TXDONE_FAST_NS	(5 * NSEC_PER_USEC)
#define MTK_APU_MBOX_TXDONE_FAST_US	100
#define MTK_APU_MBOX_TXDONE_MID_NS	(50 * NSEC_PER_USEC)
#define MTK_APU_MBOX_TXDONE_MID_US	2000
#define MTK_APU_MBOX_TXDONE_SLOW_NS	NSEC_PER_MSEC

struct mtk_apu_mailbox_platdata {
	u8 msg_mbox_slots;
};

struct mtk_apu_mailbox {
	u8 msg_mbox_slots;
	struct device *dev;
	void __iomem *regs;
	struct mbox_controller mbox;
	struct mtk_apu_mailbox_msg msgs;
	struct hrtimer txdone_timer;
	/* Both under chans[0].lock. */
	ktime_t tx_start;
	bool tx_pending;
};

static inline struct mtk_apu_mailbox *get_mtk_apu_mailbox(struct mbox_controller *mbox)
{
	return container_of(mbox, struct mtk_apu_mailbox, mbox);
}

/*
 * Called with chan->lock held. Returns true when the message in flight was
 * taken and the caller, having dropped the lock, must report TX done; that
 * happens once per message.
 */
static bool mtk_apu_mailbox_tx_taken(struct mtk_apu_mailbox *apu_mbox, struct mbox_chan *chan)
{
	lockdep_assert_held(&chan->lock);

	if (!apu_mbox->tx_pending)
		return false;
	/* The core dropped the message: its client gave up on it. */
	if (chan->active_req == MBOX_NO_MSG) {
		apu_mbox->tx_pending = false;
		return false;
	}
	if (readl(apu_mbox->regs + MTK_APU_MBOX_INBOX_IRQ))
		return false;
	apu_mbox->tx_pending = false;

	return true;
}

static void mtk_apu_mailbox_tx_settle(struct mtk_apu_mailbox *apu_mbox)
{
	struct mbox_chan *chan = &apu_mbox->mbox.chans[0];
	unsigned long flags;
	bool done;

	spin_lock_irqsave(&chan->lock, flags);
	done = mtk_apu_mailbox_tx_taken(apu_mbox, chan);
	spin_unlock_irqrestore(&chan->lock, flags);

	if (done)
		mbox_chan_txdone(chan, 0);
}

static irqreturn_t mtk_apu_mailbox_irq(int irq, void *data)
{
	struct mbox_chan *chan = data;
	struct mtk_apu_mailbox *apu_mbox = get_mtk_apu_mailbox(chan->mbox);
	struct mbox_chan *link = &apu_mbox->mbox.chans[0];
	u32 outbox_irq;

	/* Before the client sees the reply and may release the APU's power. */
	mtk_apu_mailbox_tx_settle(apu_mbox);

	outbox_irq = readl(apu_mbox->regs + MTK_APU_MBOX_OUTBOX_IRQ);
	memcpy_fromio(apu_mbox->msgs.data, apu_mbox->regs + MTK_APU_MBOX_OUTBOX,
		      sizeof(*apu_mbox->msgs.data) * fls(outbox_irq));

	/* The client copies what the message points to here, in hard IRQ. */
	mbox_chan_received_data(link, apu_mbox->msgs.data);

	/*
	 * Acknowledge now, as MediaTek's own APU driver does once the data is
	 * copied: the bottom half may drop the last power reference of the
	 * APU, after which no register of this block may be touched. The APU
	 * may then post its next message, but the line stays masked
	 * (IRQF_ONESHOT) until the thread has passed this one to the client.
	 */
	writel(outbox_irq, apu_mbox->regs + MTK_APU_MBOX_OUTBOX_IRQ);

	return IRQ_WAKE_THREAD;
}

static irqreturn_t mtk_apu_mailbox_irq_thread(int irq, void *data)
{
	struct mbox_chan *chan = data;
	struct mtk_apu_mailbox *apu_mbox = get_mtk_apu_mailbox(chan->mbox);
	struct mbox_chan *link = &apu_mbox->mbox.chans[0];

	/* No register access: the client may power the APU off in here. */
	mbox_chan_received_data_bh(link, apu_mbox->msgs.data);

	return IRQ_HANDLED;
}

static int mtk_apu_mailbox_send_data(struct mbox_chan *chan, void *data)
{
	struct mtk_apu_mailbox *apu_mbox = get_mtk_apu_mailbox(chan->mbox);
	struct mtk_apu_mailbox_msg *msg = data;

	if (msg->data_cnt <= 0 || msg->data_cnt > apu_mbox->msg_mbox_slots) {
		dev_err(apu_mbox->dev, "%s: invalid data_cnt %d\n", __func__, msg->data_cnt);
		return -EINVAL;
	}

	/*
	 *	Mask lowest "data_cnt-1" interrupts bits, so the interrupt on the other side
	 *	triggers only after the last data slot is written (sent). A one-slot
	 *	message masks nothing.
	 */
	writel(msg->data_cnt > 1 ? GENMASK(msg->data_cnt - 2, 0) : 0,
	       apu_mbox->regs + MTK_APU_MBOX_INBOX_IRQ_MASK);
	memcpy_toio(apu_mbox->regs + MTK_APU_MBOX_INBOX,
		    msg->data, sizeof(*msg->data) * msg->data_cnt);

	/* The core calls this with chan->lock held, and sets active_req after it. */
	apu_mbox->tx_start = ktime_get();
	apu_mbox->tx_pending = true;
	hrtimer_start(&apu_mbox->txdone_timer, ns_to_ktime(MTK_APU_MBOX_TXDONE_FAST_NS),
		      HRTIMER_MODE_REL);

	return 0;
}

static enum hrtimer_restart mtk_apu_mailbox_txdone_check(struct hrtimer *timer)
{
	struct mtk_apu_mailbox *apu_mbox =
		container_of(timer, struct mtk_apu_mailbox, txdone_timer);
	struct mbox_chan *chan = &apu_mbox->mbox.chans[0];
	enum hrtimer_restart restart = HRTIMER_NORESTART;
	unsigned long flags;
	s64 waited_us;
	u64 step_ns;
	bool done;

	spin_lock_irqsave(&chan->lock, flags);
	done = mtk_apu_mailbox_tx_taken(apu_mbox, chan);
	/* A send since this expiry has already queued the timer again. */
	if (apu_mbox->tx_pending && !hrtimer_is_queued(timer)) {
		waited_us = ktime_us_delta(ktime_get(), apu_mbox->tx_start);
		if (waited_us < MTK_APU_MBOX_TXDONE_FAST_US)
			step_ns = MTK_APU_MBOX_TXDONE_FAST_NS;
		else if (waited_us < MTK_APU_MBOX_TXDONE_MID_US)
			step_ns = MTK_APU_MBOX_TXDONE_MID_NS;
		else
			step_ns = MTK_APU_MBOX_TXDONE_SLOW_NS;
		hrtimer_forward_now(timer, ns_to_ktime(step_ns));
		restart = HRTIMER_RESTART;
	}
	spin_unlock_irqrestore(&chan->lock, flags);

	/* May submit the next message, which queues this timer again. */
	if (done)
		mbox_chan_txdone(chan, 0);

	return restart;
}

static void mtk_apu_mailbox_shutdown(struct mbox_chan *chan)
{
	struct mtk_apu_mailbox *apu_mbox = get_mtk_apu_mailbox(chan->mbox);

	hrtimer_cancel(&apu_mbox->txdone_timer);
}

static void mtk_apu_mailbox_cancel_timer(void *data)
{
	struct mtk_apu_mailbox *apu_mbox = data;

	hrtimer_cancel(&apu_mbox->txdone_timer);
}

static const struct mbox_chan_ops mtk_apu_mailbox_ops = {
	.send_data = mtk_apu_mailbox_send_data,
	.shutdown = mtk_apu_mailbox_shutdown,
};

static bool mtk_apu_mailbox_regmap_accessible_reg(struct device *dev,
						  unsigned int reg)
{
	if (reg >= MTK_APU_MBOX_SPARE_OFF_START && reg < MTK_APU_MBOX_SPARE_OFF_END)
		return true;
	return false;
}

static const struct regmap_config mtk_apu_mailbox_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x100,
	.readable_reg = mtk_apu_mailbox_regmap_accessible_reg,
	.writeable_reg = mtk_apu_mailbox_regmap_accessible_reg,
};

static int mtk_apu_mailbox_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct mtk_apu_mailbox_platdata *data;
	struct mtk_apu_mailbox *apu_mbox;
	struct regmap *regmap;
	int irq = -1, ret = 0;

	data = of_device_get_match_data(dev);

	apu_mbox = devm_kzalloc(dev, sizeof(*apu_mbox), GFP_KERNEL);
	if (!apu_mbox)
		return -ENOMEM;

	apu_mbox->dev = dev;
	platform_set_drvdata(pdev, apu_mbox);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	apu_mbox->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(apu_mbox->regs))
		return PTR_ERR(apu_mbox->regs);

	apu_mbox->msg_mbox_slots = data->msg_mbox_slots;
	apu_mbox->msgs.data = devm_kcalloc(dev, apu_mbox->msg_mbox_slots,
					   sizeof(*apu_mbox->msgs.data), GFP_KERNEL);
	if (!apu_mbox->msgs.data)
		return -ENOMEM;

	/*
	 * TX done comes from the driver's own timer (see TXDONE above), not
	 * from the core's poll, whose period has a 1 ms floor: with it, about
	 * three sends in four waited for the next 1 ms tick.
	 */
	hrtimer_setup(&apu_mbox->txdone_timer, mtk_apu_mailbox_txdone_check, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	ret = devm_add_action_or_reset(dev, mtk_apu_mailbox_cancel_timer, apu_mbox);
	if (ret)
		return ret;

	apu_mbox->mbox.txdone_irq = true;
	apu_mbox->mbox.txdone_poll = false;
	apu_mbox->mbox.ops = &mtk_apu_mailbox_ops;
	apu_mbox->mbox.dev = dev;
	apu_mbox->mbox.num_chans = 1;
	apu_mbox->mbox.chans = devm_kcalloc(dev, apu_mbox->mbox.num_chans,
					    sizeof(*apu_mbox->mbox.chans),
					    GFP_KERNEL);
	if (!apu_mbox->mbox.chans)
		return -ENOMEM;

	ret = devm_mbox_controller_register(dev, &apu_mbox->mbox);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, mtk_apu_mailbox_irq,
					mtk_apu_mailbox_irq_thread, IRQF_ONESHOT,
					dev_name(dev), apu_mbox->mbox.chans);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request IRQ\n");

	regmap = devm_regmap_init_mmio(dev, apu_mbox->regs, &mtk_apu_mailbox_regmap_config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	return 0;
}

static const struct mtk_apu_mailbox_platdata mt8196_platdata = {
	.msg_mbox_slots = 8,
};

static const struct of_device_id mtk_apu_mailbox_of_match[] = {
	{ .compatible = "mediatek,mt8196-apu-mailbox", .data = &mt8196_platdata },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_apu_mailbox_of_match);

static struct platform_driver mtk_apu_mailbox_driver = {
	.probe = mtk_apu_mailbox_probe,
	.driver = {
		.name = "mtk-apu-mailbox",
		.of_match_table = mtk_apu_mailbox_of_match,
	},
};
module_platform_driver(mtk_apu_mailbox_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek APU Mailbox Driver");
