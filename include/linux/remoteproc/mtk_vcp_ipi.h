/* SPDX-License-Identifier: (GPL-2.0 OR MIT) */
/*
 * Copyright (c) 2024 MediaTek Inc.
 */

#ifndef __MTK_VCP_IPI_H__
#define __MTK_VCP_IPI_H__

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/types.h>

/* mbox slot size definition: 1 slot for 4 bytes */
#define MBOX_SLOT_SIZE		0x4

/* IPI result definition */
#define IPI_ACTION_DONE		  0
#define IPI_DEV_ILLEGAL		 -1 /* ipi device is not initial */
#define IPI_DUPLEX		 -2 /* the ipi has be registered */
#define IPI_UNAVAILABLE		 -3 /* can't find this ipi pin define */
#define IPI_NO_MSGBUF		 -4 /* receiver doesn't has message buffer */
#define IPI_NO_MEMORY		 -5 /* message length is large than defined */
#define IPI_PIN_BUSY		 -6 /* send message timeout */
#define IPI_COMPL_TIMEOUT	 -7 /* polling or wait for ack ipi timeout */
#define IPI_PRE_CB_FAIL		 -8 /* pre-callback fail */
#define IPI_POST_CB_FAIL	 -9 /* post-callback fail */
#define IPI_MBOX_ERR		-99 /* some error from the mailbox layer */

struct mtk_mbox_pin_recv;
struct mtk_mbox_info;

typedef int (*ipi_tx_cb_t)(void *);
typedef int (*mbox_pin_cb_t)(u32 ipi_id, void *prdata, void *data, u32 len);
typedef void (*mbox_ipi_cb_t)(struct mtk_mbox_pin_recv *, void *);

/* mbox recv action definition */
enum MBOX_RECV_OPT {
	MBOX_RECV_MESSAGE  = 0,
	MBOX_RECV_ACK      = 1,
};

/**
 * struct mtk_vcp_pin_desc - one IPI pin of the VCP mailboxes
 * @mbox: mailbox number of the pin
 * @chan_id: ipi id carried by the pin
 * @msg_size: message size in 32-bit slots
 * @recv_opt: receive pins only: MBOX_RECV_MESSAGE or MBOX_RECV_ACK
 *
 * The order of the pins inside one mailbox fixes their slot offsets and
 * bit indexes, so a table must keep the firmware's order.
 */
struct mtk_vcp_pin_desc {
	u8 mbox;
	u8 chan_id;
	u8 msg_size;
	u8 recv_opt;
};

/**
 * mbox pin structure, this is for send definition,
 * ipi=endpoint=pin
 * @mbox: mbox number id of the pin, up to 16
 * @offset: message offset in the slots of a mbox
 * @msg_size: message used slots in the mbox, 4 bytes alignment
 * @pin_index: bit offset in the mbox
 * @chan_id: ipc channel id
 * @mutex_send: serialises senders of this pin
 */
struct mtk_mbox_pin_send {
	u32 mbox;
	u32 offset;
	u32 msg_size;
	u32 pin_index;
	u32 chan_id;
	struct mutex mutex_send;
};

/**
 * mbox pin structure, this is for receive definition,
 * ipi=endpoint=pin
 * @mbox: mbox number of the pin, up to 16
 * @offset: message offset in the slots of a mbox
 * @recv_opt: recv option,  0:receive ,1: response
 * @msg_size: message used slots in the mbox, 4 bytes alignment
 * @pin_index: bit offset in the mbox
 * @chan_id: ipc channel id
 * @notify: completion notify process
 * @mbox_pin_cb: callback function
 * @pin_buf: buffer point
 * @prdata: private data
 */
struct mtk_mbox_pin_recv {
	u32 mbox;
	u32 offset;
	u32 recv_opt;
	u32 msg_size;
	u32 pin_index;
	u32 chan_id;
	struct completion notify;
	mbox_pin_cb_t mbox_pin_cb;
	void *pin_buf;
	void *prdata;
};

/**
 * struct mtk_mbox_device - the VCP mailboxes seen as one pin space
 * @dev: vcp device, the mailbox client
 * @name: identity of the device
 * @pin_recv_table: receive pins
 * @pin_send_table: send pins
 * @info_table: one entry per mailbox channel
 * @count: number of mailboxes
 * @recv_count: number of receive pins
 * @send_count: number of send pins
 * @ipi_cb: the callback handler for synchronization layer
 * @ipi_priv: private data for synchronization layer
 */
struct mtk_mbox_device {
	struct device *dev;
	const char *name;
	struct mtk_mbox_pin_recv *pin_recv_table;
	struct mtk_mbox_pin_send *pin_send_table;
	struct mtk_mbox_info *info_table;
	u32 count;
	u32 recv_count;
	u32 send_count;
	mbox_ipi_cb_t ipi_cb;
	void *ipi_priv;
};

/**
 * struct mtk_ipi_chan_table - channel table that belong to mtk_ipi_device
 * @pin_send: the mbox send pin of this channel
 * @pin_recv: the mbox receive pin of this channel
 * @holder: keep 1 if there are ipi waiters (to wait the reply)
 */
struct mtk_ipi_chan_table {
	struct mtk_mbox_pin_send *pin_send;
	struct mtk_mbox_pin_recv *pin_recv;
	atomic_t holder;
};

/**
 * struct mtk_ipi_device - device for represent the tinysys using mtk ipi
 * @name: name of tinysys device
 * @id: device id
 * @mbdev: mtk mbox device
 * @table: channel table with the mbox pins of each ipi
 * @count: number of entries in @table
 * @pre_cb: the callback handler before ipi send data
 * @post_cb: the callback handler after ipi send data
 * @prdata: private data for the callback use
 * @ipi_inited: set when vcp_ipi_device_register() done
 */
struct mtk_ipi_device {
	const char *name;
	int id;
	struct mtk_mbox_device *mbdev;
	struct mtk_ipi_chan_table *table;
	u32 count;
	ipi_tx_cb_t pre_cb;
	ipi_tx_cb_t post_cb;
	void *prdata;
	int ipi_inited;
};

int vcp_ipi_table_init(struct mtk_mbox_device *mbdev, struct device *dev, u32 count,
		       const struct mtk_vcp_pin_desc *send, u32 send_count,
		       const struct mtk_vcp_pin_desc *recv, u32 recv_count);
void vcp_ipi_table_free(struct mtk_mbox_device *mbdev);
int vcp_ipi_device_register(struct mtk_ipi_device *ipidev, u32 ipi_chan_count,
			    struct mtk_mbox_device *mbdev);
int vcp_ipi_send(struct mtk_ipi_device *ipidev, u32 ipi_id,
		 void *data, u32 len, u32 timeout_ms);
int vcp_ipi_send_compl(struct mtk_ipi_device *ipidev, u32 ipi_id,
		       void *data, u32 len, u32 timeout_ms);
int vcp_mbox_ipi_register(struct mtk_ipi_device *ipidev, int ipi_id,
			  mbox_pin_cb_t cb, void *prdata, void *msg);
int vcp_mbox_ipi_unregister(struct mtk_ipi_device *ipidev, int ipi_id);

#endif
