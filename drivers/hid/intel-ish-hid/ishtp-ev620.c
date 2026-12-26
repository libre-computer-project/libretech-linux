// SPDX-License-Identifier: GPL-2.0-only
/*
 * Firmware loading for the Egis EV620 vision sensor behind the Intel ISH
 *
 * The EV620 (an ambient light and human presence sensor on some Acer
 * laptops) has no flash. At power on it runs a boot ROM, and the host has
 * to upload a firmware image and a weights image into its RAM; until then
 * the ISH reports 0 for its light and presence sensors. A warm reboot keeps
 * the images, a power off loses them.
 *
 * Every EV620 command travels as an ISH HOSTIF "raw request" (command 7)
 * aimed at the sensor's LUID, on the same ISHTP connection as the HID
 * traffic, so this lives in the HID client. The sequence, delays and
 * retries follow the vendor's Windows driver.
 *
 * Nothing is sent unless the images are installed (EV620_FW_WEIGHTS and
 * the firmware for the sensor's type): their presence is the opt-in, so a
 * machine without them never sees a raw request. With them, each probe,
 * ISH reset and system resume reads the sensor's IC and RAM versions, and
 * uploads the images only when the sensor sits in its boot ROM.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/hid.h>
#include <linux/intel-ish-client-if.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include "ishtp-hid.h"

#define EV620_FW_TYPE0		"egis/ev620-fw-type0.bin"
#define EV620_FW_TYPE1		"egis/ev620-fw-type1.bin"
#define EV620_FW_WEIGHTS	"egis/ev620-weights.bin"
MODULE_FIRMWARE(EV620_FW_TYPE0);
MODULE_FIRMWARE(EV620_FW_TYPE1);
MODULE_FIRMWARE(EV620_FW_WEIGHTS);

static bool ev620_reload;
module_param(ev620_reload, bool, 0444);
MODULE_PARM_DESC(ev620_reload,
		 "Upload the EV620 images at probe even if the sensor already runs them");

/* The ISH HID device that carries the custom sensors */
#define EV620_ISH_VID		0x8087
#define EV620_ISH_PID		0x0ac2

/*
 * raw request payload: [report id 0][LUID 8][data len u16 = raw len + 4]
 * [request type u16 = 0x0b][raw len u16][raw ...], always 0x110 bytes.
 */
#define EV620_PAYLOAD_LEN	0x110
#define EV620_RAW_OFF		15
#define EV620_RAW_TYPE		0x0b
#define EV620_REQ_LEN		(sizeof(struct hostif_msg_hdr) + EV620_PAYLOAD_LEN)
/* the answer: raw[5] echoes the sequence number, raw[6..] is read data */
#define EV620_RESP_MAX		(sizeof(struct hostif_msg_hdr) + EV620_RAW_OFF + 6 + 16)

/* raw command packet: prefix[9], cmd, len, seq, addr LE32, data */
#define EV620_CMD_LEN		0x40
#define EV620_CHUNK		0xff

#define EV_READ			0x00
#define EV_WRITE		0x01
#define EV_READ_TYPE		0x04
#define EV_FL_START		0x19
#define EV_BOOT			0x1a
#define EV_GET_CRC		0x1b
#define EV_DATA			0xfe	/* not on the wire: raw image bytes */
#define EV_RESET		0xff

#define REG_TYPE		0xf0
#define REG_RAM_VER		0x14003
#define REG_CFG			0x141c0
#define REG_POST2		0x14314
#define REG_POST1		0x14353
#define REG_ALIVE		0x14400
#define REG_IC_VER		0x2003c
#define EV620_IC_VER		0x0620

#define EV620_FW_LEN		0x3800
#define EV620_WEIGHTS_LEN	0x15ff4

#define EV620_TIMEOUT_MS	3000
#define EV620_ATTEMPTS		3
#define EV620_RETRY_MS		5000

static const u8 ev620_luid[8] = { 0x02, 0x8f, 0x3c, 0x00, 0x6c, 0x02, 0x00, 0x02 };
static const u8 ev620_prefix[9] = { 0x00, 0x03, 0x3e, 0x03, 0x00, 0x0e, 0x10, 0x00, 0x0e };

struct ishtp_ev620 {
	struct ishtp_cl_data *client_data;
	struct work_struct work;
	bool stopping;
	bool reload;		/* ev620_reload, used once */
	u8 dev_id;

	wait_queue_head_t wait;
	spinlock_t lock;	/* the fields below */
	bool waiting;
	bool resp_ready;
	size_t resp_len;
	u8 resp[EV620_RESP_MAX];

	u8 req[EV620_REQ_LEN];
};

#define ev_dev(ev)	ishtp_device((ev)->client_data->cl_device)

/* CRC-16, polynomial 0x8005, initial 0, MSB first, no final xor */
static u16 ev620_crc16(const u8 *p, size_t n)
{
	u16 crc = 0;
	int b;

	while (n--) {
		for (b = 7; b >= 0; b--) {
			bool top = !!(crc & 0x8000) ^ ((*p >> b) & 1);

			crc <<= 1;
			if (top)
				crc ^= 0x8005;
		}
		p++;
	}
	return crc;
}

static bool ev620_link_up(struct ishtp_ev620 *ev)
{
	struct ishtp_cl_data *cd = ev->client_data;

	return !READ_ONCE(ev->stopping) && READ_ONCE(cd->init_done) &&
	       !READ_ONCE(cd->suspended);
}

/* Called from process_recv() for every HOSTIF_RAW_REQUEST response */
void ishtp_ev620_rx(struct ishtp_cl_data *client_data,
		    const struct hostif_msg *msg, size_t len)
{
	struct ishtp_ev620 *ev = client_data->ev620;
	unsigned long flags;

	if (!ev)
		return;
	spin_lock_irqsave(&ev->lock, flags);
	if (ev->waiting && !ev->resp_ready) {
		ev->resp_len = min(len, sizeof(ev->resp));
		memcpy(ev->resp, msg, ev->resp_len);
		ev->resp_ready = true;
		wake_up(&ev->wait);
	}
	spin_unlock_irqrestore(&ev->lock, flags);
}

/*
 * One EV620 request. @cmd EV_DATA sends @data as is (an image chunk);
 * any other @cmd builds a command packet. The answer is checked for its
 * sequence number when the request carries data or wants @out, as the
 * Windows driver does.
 */
static int ev620_xfer(struct ishtp_ev620 *ev, u8 cmd, u32 addr,
		      const u8 *data, u8 dlen, u8 *out, u8 olen)
{
	struct hostif_msg_hdr *hdr = (struct hostif_msg_hdr *)ev->req;
	u8 *p = ev->req + sizeof(*hdr), *raw = p + EV620_RAW_OFF;
	u8 rawlen = cmd == EV_DATA ? dlen : EV620_CMD_LEN;
	u8 seq = get_random_u32_below(255);
	const struct hostif_msg *resp;
	unsigned long flags;
	const u8 *r;
	size_t n;
	long t;
	int rv;

	if (!ev620_link_up(ev))
		return -ENOLINK;

	memset(ev->req, 0, sizeof(ev->req));
	hdr->command = HOSTIF_RAW_REQUEST;
	hdr->device_id = ev->dev_id;
	hdr->size = EV620_PAYLOAD_LEN;
	memcpy(p + 1, ev620_luid, sizeof(ev620_luid));
	p[9] = rawlen + 4;
	p[11] = EV620_RAW_TYPE;
	p[13] = rawlen;
	if (cmd == EV_DATA) {
		if (data)
			memcpy(raw, data, dlen);
	} else {
		memcpy(raw, ev620_prefix, sizeof(ev620_prefix));
		raw[9] = cmd;
		raw[10] = dlen;
		raw[11] = seq;
		put_unaligned_le32(addr, raw + 12);
		if (data)
			memcpy(raw + 16, data, dlen);
	}

	spin_lock_irqsave(&ev->lock, flags);
	ev->resp_ready = false;
	ev->waiting = true;
	spin_unlock_irqrestore(&ev->lock, flags);

	rv = ishtp_cl_send(ev->client_data->hid_ishtp_cl, ev->req, sizeof(ev->req));
	if (!rv) {
		t = wait_event_timeout(ev->wait,
				       READ_ONCE(ev->resp_ready) || READ_ONCE(ev->stopping),
				       msecs_to_jiffies(EV620_TIMEOUT_MS));
		if (!READ_ONCE(ev->resp_ready))
			rv = t ? -ENOLINK : -ETIMEDOUT;
	}

	spin_lock_irqsave(&ev->lock, flags);
	ev->waiting = false;
	n = ev->resp_len;
	spin_unlock_irqrestore(&ev->lock, flags);
	if (rv)
		return rv;

	/* nothing writes resp until the next request: no lock needed */
	resp = (const struct hostif_msg *)ev->resp;
	if (n < sizeof(*hdr) + EV620_RAW_OFF || resp->hdr.status ||
	    memcmp(resp->payload + 1, ev620_luid, sizeof(ev620_luid)))
		return -EIO;
	if (cmd == EV_DATA || (!data && !out))
		return 0;

	r = resp->payload + EV620_RAW_OFF;
	if (n < sizeof(*hdr) + EV620_RAW_OFF + 6 + olen)
		return -EIO;
	if (r[5] != seq)
		return -EAGAIN;
	if (out)
		memcpy(out, r + 6, olen);
	return 0;
}

/*
 * The ISH firmware talks to the EV620 itself once its sensors are enabled,
 * and an answer to one of its own requests can arrive in place of ours: a
 * register access whose answer carries another sequence number is resent.
 */
#define EV620_SEQ_TRIES		4

static int ev620_reg(struct ishtp_ev620 *ev, u8 cmd, u32 addr, const u8 *val,
		     u8 *out, u8 len)
{
	int rv, i;

	for (i = 0; i < EV620_SEQ_TRIES; i++) {
		rv = ev620_xfer(ev, cmd, addr, val, len, out, out ? len : 0);
		if (rv != -EAGAIN)
			break;
		dev_dbg(ev_dev(ev), "EV620: answer to another request at 0x%x\n", addr);
	}
	return rv;
}

static int ev620_read(struct ishtp_ev620 *ev, u32 addr, u8 *out, u8 len)
{
	return ev620_reg(ev, EV_READ, addr, NULL, out, len);
}

static int ev620_write(struct ishtp_ev620 *ev, u32 addr, const u8 *val, u8 len)
{
	return ev620_reg(ev, EV_WRITE, addr, val, NULL, len);
}

static int ev620_ctl(struct ishtp_ev620 *ev, u8 cmd)
{
	return ev620_xfer(ev, cmd, 0, NULL, 0, NULL, 0);
}

/* write, then read back, as the Windows driver does */
static int ev620_write_check(struct ishtp_ev620 *ev, u32 addr, const u8 *val, u8 len)
{
	u8 rb[8];
	int rv;

	rv = ev620_write(ev, addr, val, len);
	if (!rv)
		rv = ev620_read(ev, addr, rb, len);
	if (!rv && memcmp(rb, val, len))
		rv = -EIO;
	return rv;
}

static int ev620_upload(struct ishtp_ev620 *ev, const u8 *buf, size_t len)
{
	size_t off, n;
	int rv;

	for (off = 0; off < len; off += n) {
		n = min_t(size_t, len - off, EV620_CHUNK);
		rv = ev620_xfer(ev, EV_DATA, 0, buf + off, n, NULL, 0);
		if (rv)
			return rv;
	}
	return 0;
}

/* Is the sensor running its RAM code? 1 yes, 0 no (boot ROM), <0 error */
static int ev620_running(struct ishtp_ev620 *ev)
{
	u8 b[4] = {};
	int rv;

	rv = ev620_read(ev, REG_RAM_VER, b, 3);
	if (rv)
		return rv;
	if (!get_unaligned_le24(b))
		return 0;
	rv = ev620_read(ev, REG_ALIVE, b, 4);
	if (rv)
		return rv;
	return get_unaligned_le32(b) ? 1 : 0;
}

static int ev620_load_once(struct ishtp_ev620 *ev, const struct firmware *wt)
{
	static const u8 v09 = 0x09, v80 = 0x80, v31 = 0x31, two = 0x02;
	static const u8 cfg[8] = { 0xb4, 0x0e, 0x00, 0x00, 0xb0, 0x0f, 0x00, 0x00 };
	const struct firmware *fw;
	u8 type_byte, crc[16];
	int type, rv, i;

	rv = ev620_write_check(ev, 0x20000, &v09, 1);
	if (!rv)
		rv = ev620_write(ev, 0x20002, &v80, 1);
	if (!rv)
		rv = ev620_write(ev, 0x20200, &v31, 1);
	if (!rv)
		rv = ev620_write(ev, 0x20204, &v80, 1);
	if (!rv)
		rv = ev620_write(ev, REG_CFG, cfg, sizeof(cfg));
	if (!rv)
		rv = ev620_reg(ev, EV_READ_TYPE, REG_TYPE, NULL, &type_byte, 1);
	if (rv)
		return rv;

	type = type_byte == 0xba ? 0 : 1;
	rv = request_firmware_direct(&fw, type ? EV620_FW_TYPE1 : EV620_FW_TYPE0,
				     ev_dev(ev));
	if (rv) {
		dev_warn(ev_dev(ev), "EV620: sensor type %d, no firmware for it (%d)\n",
			 type, rv);
		return -ENOENT;
	}
	if (fw->size != EV620_FW_LEN) {
		dev_warn(ev_dev(ev), "EV620: firmware is %zu bytes, want %u\n",
			 fw->size, EV620_FW_LEN);
		release_firmware(fw);
		return -ENOENT;
	}

	rv = ev620_ctl(ev, EV_RESET);
	if (!rv) {
		msleep(100);
		rv = ev620_ctl(ev, EV_FL_START);
	}
	if (!rv)
		rv = ev620_upload(ev, fw->data, fw->size);
	if (!rv)
		rv = ev620_upload(ev, wt->data, wt->size);
	if (!rv)
		rv = ev620_xfer(ev, EV_GET_CRC, 0, NULL, 0, crc, sizeof(crc));
	if (!rv && (get_unaligned_le16(crc) != ev620_crc16(fw->data, fw->size) ||
		    get_unaligned_le16(crc + 2) != ev620_crc16(wt->data, wt->size))) {
		dev_warn(ev_dev(ev), "EV620: CRC %04x/%04x after upload, want %04x/%04x\n",
			 get_unaligned_le16(crc), get_unaligned_le16(crc + 2),
			 ev620_crc16(fw->data, fw->size), ev620_crc16(wt->data, wt->size));
		rv = -EIO;
	}
	release_firmware(fw);
	if (rv)
		return rv;

	rv = ev620_ctl(ev, EV_BOOT);
	if (rv)
		return rv;
	/* one empty 16 byte data packet after the jump; its answer does not matter */
	ev620_xfer(ev, EV_DATA, 0, NULL, 16, NULL, 0);

	/* the RAM code takes a moment to answer */
	for (i = 0; i < 20; i++) {
		msleep(100);
		rv = ev620_write(ev, REG_POST1, &two, 1);
		if (!rv || rv == -ENOLINK)
			break;
	}
	if (!rv)
		rv = ev620_write(ev, REG_POST2, &two, 1);
	if (!rv)
		dev_info(ev_dev(ev), "EV620: firmware loaded (sensor type %d)\n", type);
	return rv;
}

static void ev620_work(struct work_struct *work)
{
	struct ishtp_ev620 *ev = container_of(work, struct ishtp_ev620, work);
	struct ishtp_cl_data *cd = ev->client_data;
	const struct firmware *wt;
	u8 ic[2];
	unsigned int i;
	int rv;

	/* no images installed: the sensor is not ours to touch */
	if (request_firmware_direct(&wt, EV620_FW_WEIGHTS, ev_dev(ev)))
		return;
	if (wt->size != EV620_WEIGHTS_LEN) {
		dev_warn(ev_dev(ev), "EV620: weights are %zu bytes, want %u\n",
			 wt->size, EV620_WEIGHTS_LEN);
		goto out;
	}

	for (i = 0; i < cd->num_hid_devices; i++)
		if (cd->hid_devices[i].vid == EV620_ISH_VID &&
		    cd->hid_devices[i].pid == EV620_ISH_PID)
			break;
	if (i == cd->num_hid_devices)
		goto out;
	ev->dev_id = cd->hid_devices[i].dev_id;

	rv = ev620_read(ev, REG_IC_VER, ic, sizeof(ic));
	if (rv || get_unaligned_le16(ic) != EV620_IC_VER) {
		dev_info(ev_dev(ev), "EV620: not found (%d, IC %04x)\n", rv,
			 rv ? 0 : get_unaligned_le16(ic));
		goto out;
	}

	for (i = 0; i < EV620_ATTEMPTS; i++) {
		if (i)
			msleep(EV620_RETRY_MS);
		rv = ev620_running(ev);
		if (rv == 1 && !ev->reload) {
			dev_dbg(ev_dev(ev), "EV620: runs its firmware\n");
			goto out;
		}
		if (rv >= 0) {
			ev->reload = false;
			rv = ev620_load_once(ev, wt);
			if (!rv)
				goto out;
		}
		if (rv == -ENOLINK || rv == -ENOENT)
			break;
	}
	if (rv != -ENOLINK)
		dev_warn(ev_dev(ev), "EV620: firmware load failed (%d)\n", rv);
out:
	release_firmware(wt);
}

/* Check the sensor, and load it if needed: after init, reset and resume */
void ishtp_ev620_kick(struct ishtp_cl_data *client_data)
{
	if (client_data->ev620)
		queue_work(system_long_wq, &client_data->ev620->work);
}

void ishtp_ev620_stop(struct ishtp_cl_data *client_data)
{
	struct ishtp_ev620 *ev = client_data->ev620;

	if (!ev)
		return;
	WRITE_ONCE(ev->stopping, true);
	wake_up(&ev->wait);
	cancel_work_sync(&ev->work);
}

int ishtp_ev620_init(struct ishtp_cl_data *client_data)
{
	struct ishtp_ev620 *ev;

	ev = devm_kzalloc(ishtp_device(client_data->cl_device), sizeof(*ev),
			  GFP_KERNEL);
	if (!ev)
		return -ENOMEM;
	ev->client_data = client_data;
	ev->reload = ev620_reload;
	INIT_WORK(&ev->work, ev620_work);
	init_waitqueue_head(&ev->wait);
	spin_lock_init(&ev->lock);
	client_data->ev620 = ev;
	return 0;
}
