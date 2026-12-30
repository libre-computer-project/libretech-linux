// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, Fuzhou Rockchip Electronics Co., Ltd
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mailbox_controller.h>
#include <linux/of.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define ROCKCHIP_MAILBOX_A2B_INTEN		0x00
#define ROCKCHIP_MAILBOX_A2B_STATUS		0x04
#define ROCKCHIP_MAILBOX_A2B_CMD(x)		(0x08 + (x) * 8)
#define ROCKCHIP_MAILBOX_A2B_DAT(x)		(0x0c + (x) * 8)

#define ROCKCHIP_MAILBOX_B2A_INTEN		0x28
#define ROCKCHIP_MAILBOX_B2A_STATUS		0x2C
#define ROCKCHIP_MAILBOX_B2A_CMD(x)		(0x30 + (x) * 8)
#define ROCKCHIP_MAILBOX_B2A_DAT(x)		(0x34 + (x) * 8)

#define ROCKCHIP_MAILBOX_NUM_CHANS		4

struct rockchip_mbox_msg {
	u32 cmd;
	int rx_size;
};

/* Per-variant match data; a compatible without one is the rk3368 mailbox. */
struct rockchip_mbox_data {
	bool doorbell;
};

struct rockchip_mbox_chan {
	int idx;
	int irq;
	struct rockchip_mbox_msg *msg;
	struct rockchip_mbox *mb;
};

struct rockchip_mbox {
	struct mbox_controller mbox;
	bool doorbell;
	void __iomem *mbox_base;

	/* Serialises the read-modify-write of B2A_INTEN */
	spinlock_t inten_lock;

	/* The maximum size of buf for each channel */
	u32 buf_size;

	struct rockchip_mbox_chan chans[];
};

static int chan_idx(struct mbox_chan *chan)
{
	struct rockchip_mbox *mb = dev_get_drvdata(chan->mbox->dev);

	return chan - mb->mbox.chans;
}

static int rockchip_mbox_send_data(struct mbox_chan *chan, void *data)
{
	struct rockchip_mbox *mb = dev_get_drvdata(chan->mbox->dev);
	struct rockchip_mbox_msg *msg = data;
	struct rockchip_mbox_chan *chans = mb->chans;

	if (mb->doorbell) {
		/* Carries no data: ring A2B, the reply comes via shmem + B2A. */
		writel_relaxed(0, mb->mbox_base + ROCKCHIP_MAILBOX_A2B_CMD(chan_idx(chan)));
		writel_relaxed(0, mb->mbox_base + ROCKCHIP_MAILBOX_A2B_DAT(chan_idx(chan)));
		return 0;
	}

	if (!msg)
		return -EINVAL;

	if (msg->rx_size > mb->buf_size) {
		dev_err(mb->mbox.dev, "Transmit size over buf size(%d)\n",
			mb->buf_size);
		return -EINVAL;
	}

	dev_dbg(mb->mbox.dev, "Chan[%d]: A2B message, cmd 0x%08x\n",
		chans->idx, msg->cmd);

	mb->chans[chans->idx].msg = msg;

	writel_relaxed(msg->cmd, mb->mbox_base +
		       ROCKCHIP_MAILBOX_A2B_CMD(chans->idx));
	writel_relaxed(msg->rx_size, mb->mbox_base +
		       ROCKCHIP_MAILBOX_A2B_DAT(chans->idx));

	return 0;
}

/*
 * B2A_INTEN holds one enable bit per channel in a plain read/write
 * register (no write-enable half), so each channel flips only its own bit:
 * releasing one client must not silence the others.
 */
static void rockchip_mbox_b2a_inten(struct rockchip_mbox *mb, int idx,
				    bool enable)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&mb->inten_lock, flags);
	val = readl_relaxed(mb->mbox_base + ROCKCHIP_MAILBOX_B2A_INTEN);
	if (enable)
		val |= BIT(idx);
	else
		val &= ~BIT(idx);
	writel_relaxed(val, mb->mbox_base + ROCKCHIP_MAILBOX_B2A_INTEN);
	spin_unlock_irqrestore(&mb->inten_lock, flags);
}

static int rockchip_mbox_startup(struct mbox_chan *chan)
{
	struct rockchip_mbox *mb = dev_get_drvdata(chan->mbox->dev);

	rockchip_mbox_b2a_inten(mb, chan_idx(chan), true);

	return 0;
}

static void rockchip_mbox_shutdown(struct mbox_chan *chan)
{
	struct rockchip_mbox *mb = dev_get_drvdata(chan->mbox->dev);
	int idx = chan_idx(chan);

	rockchip_mbox_b2a_inten(mb, idx, false);

	mb->chans[idx].msg = NULL;
}

static const struct mbox_chan_ops rockchip_mbox_chan_ops = {
	.send_data	= rockchip_mbox_send_data,
	.startup	= rockchip_mbox_startup,
	.shutdown	= rockchip_mbox_shutdown,
};

static irqreturn_t rockchip_mbox_irq(int irq, void *dev_id)
{
	int idx;
	struct rockchip_mbox *mb = (struct rockchip_mbox *)dev_id;
	u32 status = readl_relaxed(mb->mbox_base + ROCKCHIP_MAILBOX_B2A_STATUS);

	for (idx = 0; idx < mb->mbox.num_chans; idx++) {
		if ((status & (1 << idx)) && (irq == mb->chans[idx].irq)) {
			/* Clear mbox interrupt */
			writel_relaxed(1 << idx,
				       mb->mbox_base + ROCKCHIP_MAILBOX_B2A_STATUS);
			return IRQ_WAKE_THREAD;
		}
	}

	return IRQ_NONE;
}

static irqreturn_t rockchip_mbox_isr(int irq, void *dev_id)
{
	int idx;
	struct rockchip_mbox_msg *msg = NULL;
	struct rockchip_mbox *mb = (struct rockchip_mbox *)dev_id;

	for (idx = 0; idx < mb->mbox.num_chans; idx++) {
		if (irq != mb->chans[idx].irq)
			continue;

		msg = mb->chans[idx].msg;
		if (!msg) {
			dev_err(mb->mbox.dev,
				"Chan[%d]: B2A message is NULL\n", idx);
			break; /* spurious */
		}

		mbox_chan_received_data(&mb->mbox.chans[idx], msg);
		mb->chans[idx].msg = NULL;

		dev_dbg(mb->mbox.dev, "Chan[%d]: B2A message, cmd 0x%08x\n",
			idx, msg->cmd);

		break;
	}

	return IRQ_HANDLED;
}

/*
 * A doorbell carries no data, so the B2A interrupt is delivered to the
 * client from the hard IRQ, as mbox_chan_received_data() allows: every
 * client here (SCMI, the M0 I2C offload) is IRQ-safe. A threaded handler
 * is bound to the IRQ's CPU and runs only when that CPU can schedule, so
 * any long non-preemptible stretch there -- a printk burst flushed to the
 * 115200 baud legacy console holds one for 30 ms and more at boot --
 * pushed the reply past SCMI's 30 ms deadline although the M0 had
 * answered in 5 ms. Interrupts still run between console records.
 */
static irqreturn_t rockchip_mbox_doorbell_irq(int irq, void *dev_id)
{
	struct rockchip_mbox *mb = dev_id;
	u32 status = readl_relaxed(mb->mbox_base + ROCKCHIP_MAILBOX_B2A_STATUS);
	int idx;

	for (idx = 0; idx < mb->mbox.num_chans; idx++) {
		if ((status & BIT(idx)) && irq == mb->chans[idx].irq) {
			writel_relaxed(BIT(idx),
				       mb->mbox_base + ROCKCHIP_MAILBOX_B2A_STATUS);
			mbox_chan_received_data(&mb->mbox.chans[idx], NULL);
			return IRQ_HANDLED;
		}
	}

	return IRQ_NONE;
}

static const struct rockchip_mbox_data rk3399_drv_data = {
	.doorbell = true,
};

static const struct of_device_id rockchip_mbox_of_match[] = {
	{ .compatible = "rockchip,rk3368-mailbox" },
	{ .compatible = "rockchip,rk3399-mailbox", .data = &rk3399_drv_data },
	{ }
};
MODULE_DEVICE_TABLE(of, rockchip_mbox_of_match);

static int rockchip_mbox_probe(struct platform_device *pdev)
{
	const struct rockchip_mbox_data *drv_data;
	struct rockchip_mbox *mb;
	struct resource *res;
	struct clk *pclk;
	int ret, irq, i;

	if (!pdev->dev.of_node)
		return -ENODEV;

	drv_data = device_get_match_data(&pdev->dev);

	mb = devm_kzalloc_flex(&pdev->dev, *mb, chans,
			       ROCKCHIP_MAILBOX_NUM_CHANS);
	if (!mb)
		return -ENOMEM;

	mb->mbox.chans = devm_kzalloc_objs(&pdev->dev, *mb->mbox.chans,
					   ROCKCHIP_MAILBOX_NUM_CHANS);
	if (!mb->mbox.chans)
		return -ENOMEM;

	platform_set_drvdata(pdev, mb);

	spin_lock_init(&mb->inten_lock);
	mb->mbox.dev = &pdev->dev;
	mb->mbox.num_chans = ROCKCHIP_MAILBOX_NUM_CHANS;
	mb->mbox.ops = &rockchip_mbox_chan_ops;
	mb->doorbell = drv_data && drv_data->doorbell;
	mb->mbox.txdone_irq = !mb->doorbell;

	mb->mbox_base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(mb->mbox_base))
		return PTR_ERR(mb->mbox_base);

	/* Each channel has two buffers for A2B and B2A */
	mb->buf_size = (size_t)resource_size(res) / (ROCKCHIP_MAILBOX_NUM_CHANS * 2);

	pclk = devm_clk_get_enabled(&pdev->dev, "pclk_mailbox");
	if (IS_ERR(pclk))
		return dev_err_probe(&pdev->dev, PTR_ERR(pclk),
				     "failed to get and enable pclk_mailbox clock\n");

	for (i = 0; i < mb->mbox.num_chans; i++) {
		irq = platform_get_irq(pdev, i);
		if (irq < 0)
			return irq;

		mb->chans[i].idx = i;
		mb->chans[i].irq = irq;
		mb->chans[i].mb = mb;
		mb->chans[i].msg = NULL;

		/*
		 * A doorbell carries an SCMI reply, and the kernel still sends
		 * SCMI requests inside the suspend sequence: bringing a CPU back
		 * between the noirq phases asks cpufreq-dt for that cluster's
		 * clock. A reply interrupt disabled for the noirq phase left
		 * that request to time out, and the CPU never came up (RK3399
		 * `deep` hung on every resume once the CPU clocks went to SCMI).
		 * The handler only acknowledges and completes the reply.
		 */
		if (mb->doorbell)
			ret = devm_request_irq(&pdev->dev, irq,
					       rockchip_mbox_doorbell_irq,
					       IRQF_NO_SUSPEND,
					       dev_name(&pdev->dev), mb);
		else
			ret = devm_request_threaded_irq(&pdev->dev, irq,
							rockchip_mbox_irq,
							rockchip_mbox_isr,
							IRQF_ONESHOT,
							dev_name(&pdev->dev), mb);
		if (ret < 0)
			return ret;
	}

	ret = devm_mbox_controller_register(&pdev->dev, &mb->mbox);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "Failed to register mailbox\n");

	return 0;
}

static struct platform_driver rockchip_mbox_driver = {
	.probe	= rockchip_mbox_probe,
	.driver = {
		.name = "rockchip-mailbox",
		.of_match_table = rockchip_mbox_of_match,
	},
};

module_platform_driver(rockchip_mbox_driver);

MODULE_DESCRIPTION("Rockchip mailbox: communicate between CPU cores and MCU");
MODULE_AUTHOR("Addy Ke <addy.ke@rock-chips.com>");
MODULE_AUTHOR("Caesar Wang <wxt@rock-chips.com>");
