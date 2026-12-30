// SPDX-License-Identifier: (GPL-2.0 OR MIT)
/*
 * Copyright (c) 2024 MediaTek Inc.
 *
 * VCP IPI pins over the mtk-vcp-mailbox controller: each of the VCP's
 * mailboxes is one mailbox channel, and the pins of a mailbox share its
 * 64 slots and 32 signal bits.
 */

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox/mtk-vcp-mailbox.h>
#include <linux/module.h>
#include <linux/remoteproc/mtk_vcp_ipi.h>
#include <linux/slab.h>
#include <linux/string.h>

#define MBOX_SLOT_NUM	(MTK_VCP_MBOX_SLOT_MAX_SIZE / MBOX_SLOT_SIZE)

/**
 * struct mtk_mbox_info - one VCP mailbox
 * @mbdev: mbox device
 * @id: mbox id
 * @slot: how many slots that mbox used
 * @is64d: mbox is64d status, 0:32d, 1: 64d
 * @cl: mailbox client of this channel
 * @chan: the mtk-vcp-mailbox channel
 * @tx_lock: one message in flight per mailbox
 * @tx: the message handed to the controller
 * @tx_buf: the payload of @tx; it lives as long as the mailbox so that the
 *	controller never reads a stale stack frame after a timeout
 */
struct mtk_mbox_info {
	struct mtk_mbox_device *mbdev;
	u32 id;
	u32 slot;
	bool is64d;
	struct mbox_client cl;
	struct mbox_chan *chan;
	struct mutex tx_lock;
	struct mtk_ipi_info tx;
	u32 tx_buf[MBOX_SLOT_NUM];
};

static int vcp_mbox_send(struct mtk_mbox_device *mbdev, struct mtk_mbox_pin_send *pin,
			 void *buf, u32 len, u32 timeout_ms)
{
	struct mtk_mbox_info *minfo;
	int ret;

	if (WARN_ON(pin->mbox >= mbdev->count) || WARN_ON(!buf))
		return IPI_UNAVAILABLE;
	minfo = &mbdev->info_table[pin->mbox];
	if (!minfo->chan)
		return IPI_DEV_ILLEGAL;
	if ((pin->offset + len) > minfo->slot)
		return IPI_NO_MEMORY;

	mutex_lock(&minfo->tx_lock);
	memcpy(minfo->tx_buf, buf, len * MBOX_SLOT_SIZE);
	minfo->tx.msg = minfo->tx_buf;
	minfo->tx.len = len;	/* in 32-bit words, as __iowrite32_copy() counts */
	minfo->tx.id = pin->chan_id;
	minfo->tx.index = pin->pin_index;
	minfo->tx.slot_ofs = pin->offset * MBOX_SLOT_SIZE;
	minfo->cl.tx_tout = timeout_ms;

	/* blocks until the VCP clears the pin bit, or timeout_ms */
	ret = mbox_send_message(minfo->chan, &minfo->tx);
	mutex_unlock(&minfo->tx_lock);

	if (ret == -ETIME)
		return IPI_PIN_BUSY;
	if (ret < 0)
		return IPI_MBOX_ERR;

	return IPI_ACTION_DONE;
}

static void vcp_mbox_rx(struct mbox_client *cl, void *mssg)
{
	struct mtk_mbox_info *minfo = container_of(cl, struct mtk_mbox_info, cl);
	struct mtk_mbox_device *mbdev = minfo->mbdev;
	struct mtk_ipi_info *rx = mssg;
	struct mtk_mbox_pin_recv *pin_recv;
	u32 pin, irq_status, irq_temp = 0;

	irq_status = rx->irq_status;

	/* execute all receive pin handler */
	for (pin = 0; pin < mbdev->recv_count; pin++) {
		pin_recv = &mbdev->pin_recv_table[pin];
		if (pin_recv->mbox != minfo->id)
			continue;

		/* recv irq trigger */
		if (!(BIT(pin_recv->pin_index) & irq_status))
			continue;
		irq_temp |= BIT(pin_recv->pin_index);

		/* check user buf */
		if (!pin_recv->pin_buf) {
			dev_err(mbdev->dev, "%s:null ptr dev=%s ipi_id=%d", __func__,
				mbdev->name, pin_recv->chan_id);
			continue;
		}

		if (pin_recv->offset + pin_recv->msg_size > minfo->slot) {
			dev_err(mbdev->dev, "%s cp to buf fail, mbox=%s chan=%d",
				__func__, mbdev->name, pin_recv->chan_id);
			continue;
		}

		memcpy(pin_recv->pin_buf,
		       (u8 *)rx->msg + pin_recv->offset * MBOX_SLOT_SIZE,
		       pin_recv->msg_size * MBOX_SLOT_SIZE);
		if (pin_recv->recv_opt == MBOX_RECV_MESSAGE && pin_recv->mbox_pin_cb)
			pin_recv->mbox_pin_cb(pin_recv->chan_id, pin_recv->prdata,
					      pin_recv->pin_buf,
					      pin_recv->msg_size * MBOX_SLOT_SIZE);
	}

	if (irq_temp == 0 && irq_status != 0)
		dev_err(mbdev->dev, "%s name=%s pin table err, status=%x",
			__func__, mbdev->name, irq_status);

	/* notify all receive pin handler */
	for (pin = 0; pin < mbdev->recv_count; pin++) {
		pin_recv = &mbdev->pin_recv_table[pin];
		if (pin_recv->mbox != minfo->id)
			continue;

		if ((BIT(pin_recv->pin_index) & irq_status) && mbdev->ipi_cb)
			mbdev->ipi_cb(pin_recv, mbdev->ipi_priv);
	}
}

static void ipi_isr_cb(struct mtk_mbox_pin_recv *pin, void *priv)
{
	struct mtk_ipi_device *ipidev = priv;
	u32 ipi_id = pin->chan_id;

	if (pin->recv_opt == MBOX_RECV_MESSAGE ||
	    atomic_read(&ipidev->table[ipi_id].holder))
		complete(&pin->notify);
}

static bool vcp_ipi_id_valid(struct mtk_ipi_device *ipidev, u32 id)
{
	return ipidev && ipidev->ipi_inited && ipidev->mbdev && id < ipidev->count;
}

int vcp_ipi_send(struct mtk_ipi_device *ipidev, u32 id,
		 void *data, u32 len, u32 timeout_ms)
{
	struct mtk_mbox_pin_send *pin;
	struct device *dev;
	int ret;

	if (!vcp_ipi_id_valid(ipidev, id))
		return IPI_UNAVAILABLE;

	pin = ipidev->table[id].pin_send;
	if (!pin)
		return IPI_UNAVAILABLE;
	dev = ipidev->mbdev->dev;

	if (len > pin->msg_size)
		return IPI_NO_MEMORY;
	else if (!len)
		len = pin->msg_size;

	if (ipidev->pre_cb && ipidev->pre_cb(ipidev->prdata)) {
		dev_err(dev, "IPI %u pre_cb fail.\n", id);
		return IPI_PRE_CB_FAIL;
	}

	/* WAIT Mode: NOT be allowed in atomic/interrupt/IRQ disabled */
	might_sleep();

	mutex_lock(&pin->mutex_send);
	ret = vcp_mbox_send(ipidev->mbdev, pin, data, len, timeout_ms);
	mutex_unlock(&pin->mutex_send);

	if (ipidev->post_cb && ipidev->post_cb(ipidev->prdata)) {
		dev_err(dev, "IPI %u post_cb fail\n", id);
		return IPI_POST_CB_FAIL;
	}

	if (ret != IPI_ACTION_DONE)
		dev_err(dev, "%s IPI %d send fail %d\n", ipidev->name, id, ret);

	return ret;
}
EXPORT_SYMBOL_GPL(vcp_ipi_send);

int vcp_ipi_send_compl(struct mtk_ipi_device *ipidev, u32 id,
		       void *data, u32 len, u32 timeout_ms)
{
	struct mtk_mbox_pin_send *pin_s;
	struct mtk_mbox_pin_recv *pin_r;
	struct device *dev;
	int ret;

	if (!vcp_ipi_id_valid(ipidev, id))
		return IPI_DEV_ILLEGAL;

	pin_s = ipidev->table[id].pin_send;
	pin_r = ipidev->table[id].pin_recv;
	if (!pin_s || !pin_r)
		return IPI_UNAVAILABLE;
	dev = ipidev->mbdev->dev;

	if (len > pin_s->msg_size)
		return IPI_NO_MEMORY;
	else if (!len)
		len = pin_s->msg_size;

	if (ipidev->pre_cb && ipidev->pre_cb(ipidev->prdata)) {
		dev_err(dev, "IPI %u pre_cb fail.\n", id);
		return IPI_PRE_CB_FAIL;
	}

	/* WAIT Mode: NOT be allowed in atomic/interrupt/IRQ disabled */
	might_sleep();

	mutex_lock(&pin_s->mutex_send);

	reinit_completion(&pin_r->notify);
	atomic_inc(&ipidev->table[id].holder);

	ret = vcp_mbox_send(ipidev->mbdev, pin_s, data, len, timeout_ms);
	if (ret != IPI_ACTION_DONE) {
		mutex_unlock(&pin_s->mutex_send);
		atomic_set(&ipidev->table[id].holder, 0);

		if (ipidev->post_cb && ipidev->post_cb(ipidev->prdata)) {
			dev_err(dev, "IPI %u post_cb fail.\n", id);
			return IPI_POST_CB_FAIL;
		}

		dev_err(dev, "%s IPI %d send fail %d\n", ipidev->name, id, ret);
		return IPI_PIN_BUSY;
	}

	/* wait for completion */
	ret = wait_for_completion_timeout(&pin_r->notify,
					  msecs_to_jiffies(timeout_ms));
	atomic_set(&ipidev->table[id].holder, 0);
	ret = ret > 0 ? IPI_ACTION_DONE : IPI_COMPL_TIMEOUT;

	mutex_unlock(&pin_s->mutex_send);

	if (ipidev->post_cb && ipidev->post_cb(ipidev->prdata)) {
		dev_err(dev, "IPI %u post_cb fail\n", id);
		return IPI_POST_CB_FAIL;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(vcp_ipi_send_compl);

int vcp_mbox_ipi_register(struct mtk_ipi_device *ipidev, int id,
			  mbox_pin_cb_t cb, void *prdata, void *msg)
{
	struct mtk_mbox_pin_recv *pin_recv;

	if (id < 0 || !vcp_ipi_id_valid(ipidev, id))
		return IPI_DEV_ILLEGAL;
	if (!msg)
		return IPI_NO_MSGBUF;

	pin_recv = ipidev->table[id].pin_recv;
	if (!pin_recv)
		return IPI_UNAVAILABLE;

	if (pin_recv->pin_buf)
		return IPI_DUPLEX;
	pin_recv->mbox_pin_cb = cb;
	pin_recv->pin_buf = msg;
	pin_recv->prdata = prdata;

	return IPI_ACTION_DONE;
}
EXPORT_SYMBOL_GPL(vcp_mbox_ipi_register);

int vcp_mbox_ipi_unregister(struct mtk_ipi_device *ipidev, int id)
{
	struct mtk_mbox_pin_recv *pin_recv;

	if (id < 0 || !vcp_ipi_id_valid(ipidev, id))
		return IPI_DEV_ILLEGAL;

	pin_recv = ipidev->table[id].pin_recv;
	if (!pin_recv)
		return IPI_UNAVAILABLE;

	/* Drop the ipi and reset the record */
	complete(&pin_recv->notify);

	pin_recv->mbox_pin_cb = NULL;
	pin_recv->pin_buf = NULL;
	pin_recv->prdata = NULL;

	return IPI_ACTION_DONE;
}
EXPORT_SYMBOL_GPL(vcp_mbox_ipi_unregister);

int vcp_ipi_device_register(struct mtk_ipi_device *ipidev, u32 ipi_chan_count,
			    struct mtk_mbox_device *mbdev)
{
	struct mtk_ipi_chan_table *ipi_chan_table;
	u32 index, chan;

	if (!mbdev || !ipidev)
		return -EINVAL;

	ipi_chan_table = devm_kcalloc(mbdev->dev, ipi_chan_count,
				      sizeof(*ipi_chan_table), GFP_KERNEL);
	if (!ipi_chan_table)
		return -ENOMEM;

	for (index = 0; index < ipi_chan_count; index++)
		atomic_set(&ipi_chan_table[index].holder, 0);

	for (index = 0; index < mbdev->send_count; index++) {
		chan = mbdev->pin_send_table[index].chan_id;
		if (chan >= ipi_chan_count)
			return -EINVAL;
		mutex_init(&mbdev->pin_send_table[index].mutex_send);
		ipi_chan_table[chan].pin_send = &mbdev->pin_send_table[index];
	}

	for (index = 0; index < mbdev->recv_count; index++) {
		chan = mbdev->pin_recv_table[index].chan_id;
		if (chan >= ipi_chan_count)
			return -EINVAL;
		init_completion(&mbdev->pin_recv_table[index].notify);
		ipi_chan_table[chan].pin_recv = &mbdev->pin_recv_table[index];
	}

	mbdev->ipi_priv = ipidev;
	ipidev->table = ipi_chan_table;
	ipidev->count = ipi_chan_count;
	ipidev->mbdev = mbdev;
	mbdev->ipi_cb = ipi_isr_cb;
	ipidev->ipi_inited = 1;

	dev_dbg(mbdev->dev, "%s (with %d IPI) has registered.\n",
		ipidev->name, ipi_chan_count);

	return IPI_ACTION_DONE;
}
EXPORT_SYMBOL_GPL(vcp_ipi_device_register);

static int mbox_setup_pin_table(struct mtk_mbox_device *mbdev, u32 mbox)
{
	struct mtk_mbox_pin_send *mbox_pin_send;
	struct mtk_mbox_pin_recv *mbox_pin_recv;
	u32 i, last_ofs = 0, last_idx = 0, last_slot = 0, last_sz = 0;

	mbox_pin_send = mbdev->pin_send_table;
	mbox_pin_recv = mbdev->pin_recv_table;

	for (i = 0; i < mbdev->send_count; i++) {
		if (mbox == mbox_pin_send[i].mbox) {
			mbox_pin_send[i].offset = last_ofs + last_slot;
			mbox_pin_send[i].pin_index = last_idx + last_sz;
			last_idx = mbox_pin_send[i].pin_index;
			if (mbdev->info_table[mbox].is64d) {
				last_sz = DIV_ROUND_UP(mbox_pin_send[i].msg_size, 2);
				last_ofs = last_sz * 2;
				last_slot = last_idx * 2;
			} else {
				last_sz = mbox_pin_send[i].msg_size;
				last_ofs = last_sz;
				last_slot = last_idx;
			}
		} else if (mbox < mbox_pin_send[i].mbox) {
			/* no need to search the rest ipi */
			break;
		}
	}

	for (i = 0; i < mbdev->recv_count; i++) {
		if (mbox == mbox_pin_recv[i].mbox) {
			mbox_pin_recv[i].offset = last_ofs + last_slot;
			mbox_pin_recv[i].pin_index = last_idx + last_sz;
			last_idx = mbox_pin_recv[i].pin_index;
			if (mbdev->info_table[mbox].is64d) {
				last_sz = DIV_ROUND_UP(mbox_pin_recv[i].msg_size, 2);
				last_ofs = last_sz * 2;
				last_slot = last_idx * 2;
			} else {
				last_sz = mbox_pin_recv[i].msg_size;
				last_ofs = last_sz;
				last_slot = last_idx;
			}
		} else if (mbox < mbox_pin_recv[i].mbox) {
			/* no need to search the rest ipi */
			break;
		}
	}

	if (last_idx > 32 ||
	    (last_ofs + last_slot) > (mbdev->info_table[mbox].is64d + 1) * 32) {
		dev_err(mbdev->dev, "mbox%d ofs(%d)/slot(%d) exceed the maximum\n",
			mbox, last_idx, last_ofs + last_slot);
		return -EINVAL;
	}

	return 0;
}

void vcp_ipi_table_free(struct mtk_mbox_device *mbdev)
{
	u32 i;

	if (!mbdev->info_table)
		return;

	for (i = 0; i < mbdev->count; i++) {
		if (!IS_ERR_OR_NULL(mbdev->info_table[i].chan))
			mbox_free_channel(mbdev->info_table[i].chan);
		mbdev->info_table[i].chan = NULL;
	}
}
EXPORT_SYMBOL_GPL(vcp_ipi_table_free);

int vcp_ipi_table_init(struct mtk_mbox_device *mbdev, struct device *dev, u32 count,
		       const struct mtk_vcp_pin_desc *send, u32 send_count,
		       const struct mtk_vcp_pin_desc *recv, u32 recv_count)
{
	struct mtk_mbox_info *minfo;
	u32 i;
	int ret;

	if (!mbdev || !dev)
		return -EINVAL;
	mbdev->count = count;
	mbdev->dev = dev;

	mbdev->info_table = devm_kcalloc(dev, count, sizeof(*mbdev->info_table),
					 GFP_KERNEL);
	mbdev->pin_send_table = devm_kcalloc(dev, send_count,
					     sizeof(*mbdev->pin_send_table), GFP_KERNEL);
	mbdev->pin_recv_table = devm_kcalloc(dev, recv_count,
					     sizeof(*mbdev->pin_recv_table), GFP_KERNEL);
	if (!mbdev->info_table || !mbdev->pin_send_table || !mbdev->pin_recv_table)
		return -ENOMEM;

	mbdev->send_count = send_count;
	for (i = 0; i < send_count; i++) {
		if (send[i].mbox >= count)
			return -EINVAL;
		mbdev->pin_send_table[i].mbox = send[i].mbox;
		mbdev->pin_send_table[i].chan_id = send[i].chan_id;
		mbdev->pin_send_table[i].msg_size = send[i].msg_size;
	}

	mbdev->recv_count = recv_count;
	for (i = 0; i < recv_count; i++) {
		if (recv[i].mbox >= count)
			return -EINVAL;
		mbdev->pin_recv_table[i].mbox = recv[i].mbox;
		mbdev->pin_recv_table[i].chan_id = recv[i].chan_id;
		mbdev->pin_recv_table[i].msg_size = recv[i].msg_size;
		mbdev->pin_recv_table[i].recv_opt = recv[i].recv_opt;
	}

	for (i = 0; i < count; i++) {
		minfo = &mbdev->info_table[i];
		minfo->mbdev = mbdev;
		minfo->id = i;
		minfo->slot = MBOX_SLOT_NUM;
		minfo->is64d = true;
		mutex_init(&minfo->tx_lock);

		ret = mbox_setup_pin_table(mbdev, i);
		if (ret)
			goto err_free;
	}

	for (i = 0; i < count; i++) {
		minfo = &mbdev->info_table[i];
		minfo->cl.dev = dev;
		minfo->cl.tx_block = true;
		minfo->cl.rx_callback = vcp_mbox_rx;
		minfo->chan = mbox_request_channel(&minfo->cl, i);
		if (IS_ERR(minfo->chan)) {
			ret = dev_err_probe(dev, PTR_ERR(minfo->chan),
					    "mbox%u channel request failed\n", i);
			minfo->chan = NULL;
			goto err_free;
		}
	}

	return 0;

err_free:
	vcp_ipi_table_free(mbdev);
	return ret;
}
EXPORT_SYMBOL_GPL(vcp_ipi_table_init);
