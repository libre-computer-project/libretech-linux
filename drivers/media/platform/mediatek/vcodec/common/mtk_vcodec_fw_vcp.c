// SPDX-License-Identifier: GPL-2.0
/*
 * VCP backend: on MT8196 the decoder and encoder firmware run on the video
 * companion processor (VCP) instead of the SCP. Decoder messages go out on
 * the IPI_OUT_VDEC_1 mailbox pin and come back on IPI_IN_VDEC_1, encoder
 * messages on IPI_OUT_VENC_0 and IPI_IN_VENC_0, each tagged with an IPI id;
 * the VSIs live in each one's region of the VCP shared memory.
 */

#include <linux/iopoll.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/remoteproc/mtk_vcp_public.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

#include "../decoder/mtk_vcodec_dec_drv.h"
#include "../decoder/vdec_ipi_msg.h"
#include "../encoder/mtk_vcodec_enc_drv.h"
#include "../encoder/venc_ipi_msg.h"
#include "mtk_vcodec_fw_priv.h"
#include "mtk_vcodec_fw_vcp.h"

#define VCP_IPI_SEND_TIMEOUT_MS	1000U
#define VCP_IPI_ACK_TIMEOUT_MS	10000U
#define VCP_MSG_NODE_CNT	6

/*
 * One message on the VDEC or VENC pins: 18 words, the pins' msg_size in the
 * VCP driver's pin tables.
 */
struct mtk_vcodec_vcp_obj {
	u32 id;
	u32 len;
	u8 share_buf[64];
};

struct mtk_vcodec_vcp_node {
	struct mtk_vcodec_vcp_obj obj;
	struct list_head list;
};

struct mtk_vcodec_vcp_handler {
	mtk_vcodec_ipi_handler handler;
	void *priv;
};

/**
 * struct mtk_vcp - VCP backend state
 * @vcp_dev:		the VCP, referenced from probe to release
 * @ipi_dev:		its IPI device
 * @ack_thread:		runs the handlers of received messages
 * @ipi_mutex:		one message in flight at a time
 * @handler_lock:	protects @handlers
 * @handlers:		message handler for each IPI id
 * @msg_wq:		woken when a message for @acked is handled
 * @acked:		a reply for the IPI id was handled
 * @lock:		protects @free_list and @rx_list
 * @free_list:		unused nodes
 * @rx_list:		received messages for @ack_thread
 * @rx_wq:		wakes @ack_thread
 * @nodes:		message storage
 * @rx:			the receive pin's buffer
 * @out_pin:		send pin: IPI_OUT_VDEC_1 or IPI_OUT_VENC_0
 * @in_pin:		receive pin: IPI_IN_VDEC_1 or IPI_IN_VENC_0
 * @feature:		VDEC_FEATURE_ID or VENC_FEATURE_ID, for the ready check
 * @vsi_addr:		the shared region; for the decoder its LAT VSI
 * @vsi_core_addr:	decoder only: core VSI, VCODEC_VSI_LEN into the region
 * @iova_addr:		device address of the region
 * @vsi_size:		size of the region
 */
struct mtk_vcp {
	struct mtk_vcp_device *vcp_dev;
	struct mtk_ipi_device *ipi_dev;
	struct task_struct *ack_thread;

	struct mutex ipi_mutex;		/* one message in flight */
	struct mutex handler_lock;	/* protects handlers */
	struct mtk_vcodec_vcp_handler handlers[VCP_IPI_MAX];
	wait_queue_head_t msg_wq;
	bool acked[VCP_IPI_MAX];

	spinlock_t lock;		/* protects free_list and rx_list */
	struct list_head free_list;
	struct list_head rx_list;
	wait_queue_head_t rx_wq;
	struct mtk_vcodec_vcp_node nodes[VCP_MSG_NODE_CNT];
	struct mtk_vcodec_vcp_obj rx;

	u32 out_pin;
	u32 in_pin;
	enum feature_id feature;

	void *vsi_addr;
	void *vsi_core_addr;
	dma_addr_t iova_addr;
	u32 vsi_size;
};

/*
 * Every decoder context gets the same two VSIs, so one context could in
 * principle overwrite another's message between fill and use. It cannot:
 *
 * - The LAT VSI is written, sent and read back only under
 *   dev->dec_mutex[MTK_VDEC_LAT0]: vdec_if_init(), vdec_if_decode() (which
 *   covers flush and stream-off, bs == NULL), vdec_if_deinit() and
 *   vdec_if_get_param() (resolution change) all take it, and every codec on
 *   the LAT path has ctx->hw_id == MTK_VDEC_LAT0.
 * - The core VSI is written, sent and read back only in the core_decode
 *   callbacks, which run on the ordered dev->core_workqueue under
 *   dev->dec_mutex[MTK_VDEC_CORE].
 * - Fill, message, hardware wait, end message and read-back of one frame
 *   all happen inside one hold of that lock. The LAT-to-core hand-over
 *   goes through the per-lat_buf share_info copy, never through the VSI.
 * - No codec keeps state in either VSI between frames: each message's
 *   fields are written again under the lock before it is sent.
 * - Firmware tables beyond the core VSI (VP9 default probabilities, AV1
 *   CDF and IQ tables) are copied out right after the INIT ack, under the
 *   LAT0 lock.
 *
 * This holds only if the firmware touches the LAT VSI while it handles a
 * LAT message, and the core VSI while it handles a core message.
 */
void *mtk_vcodec_vcp_get_vsi(struct mtk_vcodec_fw *fw, bool is_lat)
{
	return is_lat ? fw->vcp->vsi_addr : fw->vcp->vsi_core_addr;
}
EXPORT_SYMBOL_GPL(mtk_vcodec_vcp_get_vsi);

dma_addr_t mtk_vcodec_vcp_get_shared_iova(struct mtk_vcodec_fw *fw)
{
	return fw->vcp->iova_addr;
}
EXPORT_SYMBOL_GPL(mtk_vcodec_vcp_get_shared_iova);

/*
 * The encoder's VSI: the firmware acks INIT with the VSI's address in its
 * own map, not on the bus. As in ChromeOS, the offset into the region is
 * taken from the low 28 bits, which both maps keep. NULL if a VSI of @size
 * does not fit there. An address below the region wraps the u32 offset to
 * at least 0xf0000001, which no region reaches, so the first test refuses
 * it; after it, vsi_size - offset cannot wrap. This assumes the region does
 * not cross a 256 MiB boundary: the VCP's shared block holding it is under
 * 1 MiB and sits at a 1 MiB-aligned reserved region, or at an IOVA aligned
 * to its own rounded-up size.
 */
void *mtk_vcodec_vcp_get_venc_vsi(struct mtk_vcodec_fw *fw, u32 fw_addr, size_t size)
{
	struct mtk_vcp *vcp = fw->vcp;
	u32 offset = (fw_addr & VCODEC_VCP_WINDOW_MASK) -
		     ((u32)vcp->iova_addr & VCODEC_VCP_WINDOW_MASK);

	if (fw->fw_use != ENCODER || offset > vcp->vsi_size ||
	    size > vcp->vsi_size - offset)
		return NULL;

	return vcp->vsi_addr + offset;
}
EXPORT_SYMBOL_GPL(mtk_vcodec_vcp_get_venc_vsi);

/*
 * Whether both VCP cores can reach [@addr, @addr + @size): the firmware
 * translates every DRAM address it dereferences through a fixed table of
 * 128 MiB windows; an address outside translates to 0. The RV55 core, which
 * runs the codecs, maps from 0x140000000, the MMUP only from
 * VCODEC_VCP_DRAM_START (its table at 0x1eb30 in vcp.img); both end at
 * VCODEC_VCP_DRAM_END. This takes the range both map.
 */
bool mtk_vcodec_vcp_reachable(dma_addr_t addr, size_t size)
{
	/* addr below END first: END - addr must not wrap */
	return addr >= VCODEC_VCP_DRAM_START && addr < VCODEC_VCP_DRAM_END &&
	       size && size <= VCODEC_VCP_DRAM_END - addr;
}
EXPORT_SYMBOL_GPL(mtk_vcodec_vcp_reachable);

struct device *mtk_vcodec_vcp_get_dev(struct mtk_vcodec_fw *fw)
{
	return fw->vcp && fw->vcp->vcp_dev ? fw->vcp->vcp_dev->dev : NULL;
}
EXPORT_SYMBOL_GPL(mtk_vcodec_vcp_get_dev);

/* A firmware table in the region, or NULL if it does not fit */
void *mtk_vcodec_vcp_get_table(struct mtk_vcodec_fw *fw, u32 offset, size_t size)
{
	struct mtk_vcp *vcp = fw->vcp;

	if (offset > vcp->vsi_size || size > vcp->vsi_size - offset)
		return NULL;

	return vcp->vsi_addr + offset;
}
EXPORT_SYMBOL_GPL(mtk_vcodec_vcp_get_table);

static struct mtk_vcodec_vcp_node *vcp_pop(struct mtk_vcp *vcp, struct list_head *head)
{
	struct mtk_vcodec_vcp_node *node;
	unsigned long flags;

	spin_lock_irqsave(&vcp->lock, flags);
	node = list_first_entry_or_null(head, struct mtk_vcodec_vcp_node, list);
	if (node)
		list_del(&node->list);
	spin_unlock_irqrestore(&vcp->lock, flags);

	return node;
}

static void vcp_push(struct mtk_vcp *vcp, struct mtk_vcodec_vcp_node *node,
		     struct list_head *head)
{
	unsigned long flags;

	spin_lock_irqsave(&vcp->lock, flags);
	list_add_tail(&node->list, head);
	spin_unlock_irqrestore(&vcp->lock, flags);
}

static bool vcp_rx_pending(struct mtk_vcp *vcp)
{
	unsigned long flags;
	bool pending;

	spin_lock_irqsave(&vcp->lock, flags);
	pending = !list_empty(&vcp->rx_list);
	spin_unlock_irqrestore(&vcp->lock, flags);

	return pending;
}

/* Mailbox receive callback, in atomic context: queue for the ack thread */
static int vcp_msg_ack_isr(u32 ipi_id, void *prdata, void *data, u32 len)
{
	struct mtk_vcodec_fw *fw = prdata;
	struct mtk_vcp *vcp = fw->vcp;
	struct mtk_vcodec_vcp_node *node;

	node = vcp_pop(vcp, &vcp->free_list);
	if (!node) {
		dev_err(&fw->pdev->dev, "VCP message dropped: no free node\n");
		return 0;
	}

	memcpy(&node->obj, data, sizeof(node->obj));
	vcp_push(vcp, node, &vcp->rx_list);
	wake_up(&vcp->rx_wq);

	return 0;
}

/* Encoder acks are checked through the decoder's layout: same header */
static_assert(offsetof(struct vdec_vpu_ipi_ack, ap_inst_addr) ==
	      offsetof(struct venc_vpu_ipi_msg_common, venc_inst));

static int vcp_ack_thread(void *arg)
{
	struct mtk_vcodec_fw *fw = arg;
	struct mtk_vcp *vcp = fw->vcp;
	struct mtk_vcodec_vcp_handler *h;
	struct mtk_vcodec_vcp_node *node;
	struct vdec_vpu_ipi_ack *msg;
	u32 id;

	while (!kthread_should_stop()) {
		/* interruptible only to stay out of the hung-task check */
		wait_event_interruptible(vcp->rx_wq,
					 vcp_rx_pending(vcp) || kthread_should_stop());

		node = vcp_pop(vcp, &vcp->rx_list);
		if (!node)
			continue;

		id = node->obj.id;
		msg = (struct vdec_vpu_ipi_ack *)node->obj.share_buf;
		if (id >= VCP_IPI_MAX || node->obj.len > sizeof(node->obj.share_buf) ||
		    !msg->ap_inst_addr) {
			dev_err(&fw->pdev->dev, "invalid VCP message: id %u len %u\n",
				id, node->obj.len);
			vcp_push(vcp, node, &vcp->free_list);
			continue;
		}

		mutex_lock(&vcp->handler_lock);
		h = &vcp->handlers[id];
		if (h->handler)
			h->handler(msg, node->obj.len, h->priv);
		else
			dev_err(&fw->pdev->dev, "no handler for VCP IPI %u\n", id);
		mutex_unlock(&vcp->handler_lock);

		WRITE_ONCE(vcp->acked[id], true);
		wake_up(&vcp->msg_wq);

		vcp_push(vcp, node, &vcp->free_list);
	}

	return 0;
}

static int mtk_vcodec_vcp_ipi_send(struct mtk_vcodec_fw *fw, int id, void *buf,
				   unsigned int len, unsigned int wait)
{
	struct mtk_vcp *vcp = fw->vcp;
	struct mtk_vcodec_vcp_obj obj = { };
	bool ready;
	u32 words;
	int ret;

	if (id < 0 || id >= VCP_IPI_MAX || len > sizeof(obj.share_buf))
		return -EINVAL;

	obj.id = id;
	obj.len = len;
	memcpy(obj.share_buf, buf, len);
	words = DIV_ROUND_UP(offsetof(struct mtk_vcodec_vcp_obj, share_buf) + len,
			     sizeof(u32));

	mutex_lock(&vcp->ipi_mutex);

	ret = read_poll_timeout(vcp->vcp_dev->data->vcp_is_ready, ready, ready,
				USEC_PER_MSEC, VCP_SYNC_TIMEOUT_MS * USEC_PER_MSEC,
				false, vcp->feature);
	if (ret) {
		dev_err(&fw->pdev->dev, "VCP not ready\n");
		goto out;
	}

	WRITE_ONCE(vcp->acked[id], false);
	ret = vcp_ipi_send(vcp->ipi_dev, vcp->out_pin, &obj, words,
			   VCP_IPI_SEND_TIMEOUT_MS);
	if (ret != IPI_ACTION_DONE) {
		dev_err(&fw->pdev->dev, "VCP IPI %d send failed: %d\n", id, ret);
		ret = -EIO;
		goto out;
	}

	/* ChromeOS waits 10 s for the reply, not the caller's @wait */
	if (!wait_event_timeout(vcp->msg_wq, READ_ONCE(vcp->acked[id]),
				msecs_to_jiffies(VCP_IPI_ACK_TIMEOUT_MS))) {
		dev_err(&fw->pdev->dev, "VCP IPI %d: no reply\n", id);
		ret = -ETIMEDOUT;
	} else {
		ret = 0;
	}

out:
	mutex_unlock(&vcp->ipi_mutex);
	return ret;
}

static int mtk_vcodec_vcp_ipi_register(struct mtk_vcodec_fw *fw, int id,
				       mtk_vcodec_ipi_handler handler,
				       const char *name, void *priv)
{
	struct mtk_vcp *vcp = fw->vcp;

	if (id < 0 || id >= VCP_IPI_MAX || !handler)
		return -EINVAL;

	mutex_lock(&vcp->handler_lock);
	vcp->handlers[id].handler = handler;
	vcp->handlers[id].priv = priv;
	mutex_unlock(&vcp->handler_lock);

	return 0;
}

/*
 * The VCP boots on its own (remoteproc auto_boot), so there is nothing to
 * load; but refuse the first open until it runs. The decoder powers VDE for
 * INIT before INIT reaches the ready check in the send, and that power-on
 * is for nothing while no firmware can answer; with no VCP firmware the
 * device then opens never and VDE stays off.
 */
static int mtk_vcodec_vcp_load_firmware(struct mtk_vcodec_fw *fw)
{
	struct mtk_vcp *vcp = fw->vcp;
	bool ready;
	int ret;

	ret = read_poll_timeout(vcp->vcp_dev->data->vcp_is_ready, ready, ready,
				USEC_PER_MSEC, VCP_SYNC_TIMEOUT_MS * USEC_PER_MSEC,
				false, vcp->feature);
	if (ret)
		dev_err(&fw->pdev->dev, "VCP not running\n");

	return ret;
}

/*
 * The VCP firmware does not report a capability; this is the value ChromeOS
 * uses for MT8196. The decoder masks it to the codecs it has VCP paths for.
 */
static unsigned int mtk_vcodec_vcp_get_vdec_capa(struct mtk_vcodec_fw *fw)
{
	return 0xc1d20;
}

/* As ChromeOS for MT8196: bit 0, encode up to 4K */
static unsigned int mtk_vcodec_vcp_get_venc_capa(struct mtk_vcodec_fw *fw)
{
	return 0x1;
}

/* No DTCM mapping: the VSI is in shared DRAM, see mtk_vcodec_vcp_get_vsi() */
static void *mtk_vcodec_vcp_dm_addr(struct mtk_vcodec_fw *fw, u32 dtcm_dmem_addr)
{
	return NULL;
}

static void mtk_vcodec_vcp_release(struct mtk_vcodec_fw *fw)
{
	struct mtk_vcp *vcp = fw->vcp;

	vcp_mbox_ipi_unregister(vcp->ipi_dev, vcp->in_pin);
	kthread_stop(vcp->ack_thread);
	vcp_put(vcp->vcp_dev);
}

static const struct mtk_vcodec_fw_ops mtk_vcodec_vcp_msg = {
	.load_firmware = mtk_vcodec_vcp_load_firmware,
	.get_vdec_capa = mtk_vcodec_vcp_get_vdec_capa,
	.get_venc_capa = mtk_vcodec_vcp_get_venc_capa,
	.map_dm_addr = mtk_vcodec_vcp_dm_addr,
	.ipi_register = mtk_vcodec_vcp_ipi_register,
	.ipi_send = mtk_vcodec_vcp_ipi_send,
	.release = mtk_vcodec_vcp_release,
};

struct mtk_vcodec_fw *mtk_vcodec_fw_vcp_init(void *priv, enum mtk_vcodec_fw_use fw_use)
{
	bool enc = fw_use == ENCODER;
	struct platform_device *plat_dev;
	enum vcp_reserve_mem_id_t mem_id;
	struct mtk_vcodec_fw *fw;
	struct mtk_vcp *vcp;
	u32 min_size;
	int i, ret;

	if (fw_use != DECODER && fw_use != ENCODER)
		return ERR_PTR(-ENODEV);

	plat_dev = enc ? ((struct mtk_vcodec_enc_dev *)priv)->plat_dev :
			 ((struct mtk_vcodec_dec_dev *)priv)->plat_dev;

	fw = devm_kzalloc(&plat_dev->dev, sizeof(*fw), GFP_KERNEL);
	vcp = devm_kzalloc(&plat_dev->dev, sizeof(*vcp), GFP_KERNEL);
	if (!fw || !vcp)
		return ERR_PTR(-ENOMEM);

	fw->type = VCP;
	fw->pdev = plat_dev;
	fw->fw_use = fw_use;
	fw->ops = &mtk_vcodec_vcp_msg;
	fw->vcp = vcp;

	/* the pins of the VCP driver's pin tables, as ChromeOS picks them */
	vcp->out_pin = enc ? IPI_OUT_VENC_0 : IPI_OUT_VDEC_1;
	vcp->in_pin = enc ? IPI_IN_VENC_0 : IPI_IN_VDEC_1;
	vcp->feature = enc ? VENC_FEATURE_ID : VDEC_FEATURE_ID;
	mem_id = enc ? VENC_MEM_ID : VDEC_MEM_ID;
	/* the encoder's VSI is placed by the firmware, checked at INIT ack */
	min_size = enc ? 1 : 2 * VCODEC_VSI_LEN;

	mutex_init(&vcp->ipi_mutex);
	mutex_init(&vcp->handler_lock);
	init_waitqueue_head(&vcp->msg_wq);
	spin_lock_init(&vcp->lock);
	INIT_LIST_HEAD(&vcp->free_list);
	INIT_LIST_HEAD(&vcp->rx_list);
	init_waitqueue_head(&vcp->rx_wq);
	for (i = 0; i < VCP_MSG_NODE_CNT; i++)
		list_add_tail(&vcp->nodes[i].list, &vcp->free_list);

	/* NULL until the VCP driver has bound */
	vcp->vcp_dev = vcp_get(plat_dev);
	if (!vcp->vcp_dev)
		return ERR_PTR(-EPROBE_DEFER);
	vcp->ipi_dev = vcp_get_ipidev(vcp->vcp_dev);

	vcp->vsi_addr = (void __force *)vcp->vcp_dev->data->vcp_get_mem_virt(mem_id);
	vcp->vsi_size = vcp->vcp_dev->data->vcp_get_mem_size(mem_id);
	vcp->iova_addr = vcp->vcp_dev->data->vcp_get_mem_iova(mem_id);
	if (!vcp->vsi_addr || vcp->vsi_size < min_size) {
		dev_err(&plat_dev->dev, "VCP %s memory too small: 0x%x\n",
			enc ? "encoder" : "decoder", vcp->vsi_size);
		ret = -EINVAL;
		goto err_put;
	}
	if (!enc)
		vcp->vsi_core_addr = vcp->vsi_addr + VCODEC_VSI_LEN;

	vcp->ack_thread = kthread_run(vcp_ack_thread, fw,
				      enc ? "venc_vcp_ack" : "vdec_vcp_ack");
	if (IS_ERR(vcp->ack_thread)) {
		ret = PTR_ERR(vcp->ack_thread);
		goto err_put;
	}

	ret = vcp_mbox_ipi_register(vcp->ipi_dev, vcp->in_pin, vcp_msg_ack_isr,
				    fw, &vcp->rx);
	if (ret != IPI_ACTION_DONE) {
		dev_err(&plat_dev->dev, "VCP receive pin register failed: %d\n", ret);
		ret = -EBUSY;
		goto err_stop;
	}

	dev_dbg(&plat_dev->dev, "VCP %s memory: va %p iova %pad size 0x%x\n",
		enc ? "encoder" : "decoder", vcp->vsi_addr, &vcp->iova_addr,
		vcp->vsi_size);

	return fw;

err_stop:
	kthread_stop(vcp->ack_thread);
err_put:
	vcp_put(vcp->vcp_dev);
	return ERR_PTR(ret);
}
