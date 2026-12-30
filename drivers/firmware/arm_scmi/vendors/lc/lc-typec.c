// SPDX-License-Identifier: GPL-2.0
/*
 * SCMI vendor protocol 0x80 "lc-typec" (Libre Computer)
 *
 * The RK3399 Cortex-M0 SCMI server owns the rear Type-C power port and
 * exposes it as a UCSI v1.2 PPM. This protocol carries the UCSI register
 * file over SCMI. Every message is answered from the server's RAM state:
 * the A2P channel is shared with clock and reset, so no request waits on
 * I2C or on the PD partner.
 *
 *   id 0  PROTOCOL_VERSION
 *   id 1  PROTOCOL_ATTRIBUTES         -> num_connectors, flags
 *   id 2  PROTOCOL_MESSAGE_ATTRIBUTES
 *   id 3  UCSI_READ   offset, len     -> bytes (len <= 32)
 *   id 4  UCSI_WRITE  offset, len, bytes (len <= 16)
 *   id 5  CONNECTOR_EXT_STATUS conn   -> orientation, mV, mA, pd_rev, owner
 *   id 6  NOTIFY_ENABLE enable
 *   id 7  CONNECTOR_CONTRACT conn     -> flags (bit 0 explicit PD contract), mV, mA
 *         (1.1; U-Boot files it into its power-input record, Linux does not send it)
 *   id 8  ENTER_DP conn, enable       -> (the rear DisplayPort alt mode, the PD half)
 *   id 9  DP_STATUS conn              -> state, pin, status VDO, caps, conf, irq_hpd, fail
 *         (1.2; 1.3 adds ENTER_DP's optional pin assignment)
 *   id 10 HANDOFF conn                -> (U-Boot only: the next OS claims for itself)
 *   id 11 CLAIM_DP conn               -> (this OS uses DP; also an ENTER_DP)
 *   id 12 DP_SUSPEND conn             -> (Exit Mode before a deep sleep)
 *   id 13 EPOCH conn                  -> epoch (the server's start counter)
 *         (1.3)
 *   P2A 0 UCSI_CCI_CHANGED            -> cci
 */

#define pr_fmt(fmt) "SCMI lc-typec - " fmt

#include <linux/bits.h>
#include <linux/module.h>
#include <linux/scmi_protocol.h>
#include <linux/scmi_lc_typec.h>
#include <linux/unaligned.h>

#include "../../protocols.h"
#include "../../notify.h"

/*
 * 1.1 adds message 7, 1.2 messages 8 and 9, 1.3 messages 10..13 and
 * ENTER_DP's assignment word: every earlier message is unchanged, and each
 * op refuses a server older than its message with -EOPNOTSUPP.
 */
#define SCMI_PROTOCOL_SUPPORTED_VERSION		0x10003

enum scmi_lc_typec_protocol_cmd {
	LC_TYPEC_UCSI_READ = 0x3,
	LC_TYPEC_UCSI_WRITE = 0x4,
	LC_TYPEC_CONNECTOR_EXT_STATUS = 0x5,
	LC_TYPEC_NOTIFY_ENABLE = 0x6,
	LC_TYPEC_ENTER_DP = 0x8,
	LC_TYPEC_DP_STATUS = 0x9,
	LC_TYPEC_CLAIM_DP = 0xb,
	LC_TYPEC_DP_SUSPEND = 0xc,
	LC_TYPEC_EPOCH = 0xd,
};

/* the first version with ENTER_DP and DP_STATUS */
#define SCMI_LC_TYPEC_VERSION_DP		0x10002
/* the first with CLAIM_DP, DP_SUSPEND, EPOCH and ENTER_DP's assignment */
#define SCMI_LC_TYPEC_VERSION_CLAIM		0x10003

struct scmi_msg_lc_typec_enter_dp {
	__le32 conn;
	__le32 enable;
	__le32 pin;
};

struct scmi_lc_typec_info {
	u32 version;
	u32 num_connectors;
	u32 flags;
};

struct scmi_msg_resp_lc_typec_dp_status {
	__le32 state;
	__le32 pin;
	__le32 status;
	__le32 caps;
	__le32 conf;
	__le32 irq_hpd;
	__le32 fail_cmd;
};

struct scmi_msg_lc_typec_attributes {
	__le32 num_connectors;
	__le32 flags;
};

struct scmi_msg_lc_typec_ucsi_read {
	__le32 offset;
	__le32 len;
};

struct scmi_msg_lc_typec_ucsi_write {
	__le32 offset;
	__le32 len;
	u8 data[SCMI_LC_TYPEC_WRITE_MAX];
};

struct scmi_msg_resp_lc_typec_ext_status {
	__le32 orientation;
	__le32 contract_mv;
	__le32 contract_ma;
	__le32 pd_rev;
	__le32 owner;
};

struct scmi_lc_typec_cci_payld {
	__le32 cci;
};

static int scmi_lc_typec_attributes_get(const struct scmi_protocol_handle *ph,
					struct scmi_lc_typec_info *pi)
{
	struct scmi_msg_lc_typec_attributes *attr;
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, PROTOCOL_ATTRIBUTES, 0,
				      sizeof(*attr), &t);
	if (ret)
		return ret;

	attr = t->rx.buf;

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		pi->num_connectors = le32_to_cpu(attr->num_connectors);
		pi->flags = le32_to_cpu(attr->flags);
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_typec_info_get(const struct scmi_protocol_handle *ph,
				  u32 *num_connectors, u32 *flags)
{
	struct scmi_lc_typec_info *pi = ph->get_priv(ph);

	if (num_connectors)
		*num_connectors = pi->num_connectors;
	if (flags)
		*flags = pi->flags;

	return 0;
}

static int scmi_lc_typec_ucsi_read(const struct scmi_protocol_handle *ph,
				   u32 offset, u32 len, void *buf)
{
	struct scmi_msg_lc_typec_ucsi_read *req;
	struct scmi_xfer *t;
	int ret;

	if (!len || len > SCMI_LC_TYPEC_READ_MAX)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_TYPEC_UCSI_READ, sizeof(*req),
				      len, &t);
	if (ret)
		return ret;

	req = t->tx.buf;
	req->offset = cpu_to_le32(offset);
	req->len = cpu_to_le32(len);

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		/* The transport trims rx.len to what the server returned. */
		if (t->rx.len != len)
			ret = -EPROTO;
		else
			memcpy(buf, t->rx.buf, len);
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_typec_ucsi_write(const struct scmi_protocol_handle *ph,
				    u32 offset, u32 len, const void *buf)
{
	struct scmi_msg_lc_typec_ucsi_write *req;
	struct scmi_xfer *t;
	int ret;

	if (!len || len > SCMI_LC_TYPEC_WRITE_MAX)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_TYPEC_UCSI_WRITE,
				      offsetof(typeof(*req), data) + len, 0,
				      &t);
	if (ret)
		return ret;

	req = t->tx.buf;
	req->offset = cpu_to_le32(offset);
	req->len = cpu_to_le32(len);
	memcpy(req->data, buf, len);

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int
scmi_lc_typec_connector_ext_status(const struct scmi_protocol_handle *ph,
				   u32 conn,
				   struct scmi_lc_typec_ext_status *st)
{
	struct scmi_lc_typec_info *pi = ph->get_priv(ph);
	struct scmi_msg_resp_lc_typec_ext_status *resp;
	struct scmi_xfer *t;
	int ret;

	if (conn >= pi->num_connectors)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_TYPEC_CONNECTOR_EXT_STATUS,
				      sizeof(__le32), sizeof(*resp), &t);
	if (ret)
		return ret;

	put_unaligned_le32(conn, t->tx.buf);

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		resp = t->rx.buf;
		st->orientation = le32_to_cpu(resp->orientation);
		st->contract_mv = le32_to_cpu(resp->contract_mv);
		st->contract_ma = le32_to_cpu(resp->contract_ma);
		st->pd_rev = le32_to_cpu(resp->pd_rev);
		st->owner = le32_to_cpu(resp->owner);
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_typec_dp_status(const struct scmi_protocol_handle *ph,
				   u32 conn, struct scmi_lc_typec_dp_status *st)
{
	struct scmi_lc_typec_info *pi = ph->get_priv(ph);
	struct scmi_msg_resp_lc_typec_dp_status *resp;
	struct scmi_xfer *t;
	int ret;

	if (pi->version < SCMI_LC_TYPEC_VERSION_DP)
		return -EOPNOTSUPP;
	if (conn >= pi->num_connectors)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_TYPEC_DP_STATUS,
				      sizeof(__le32), sizeof(*resp), &t);
	if (ret)
		return ret;

	put_unaligned_le32(conn, t->tx.buf);

	ret = ph->xops->do_xfer(ph, t);
	if (!ret) {
		resp = t->rx.buf;
		st->state = le32_to_cpu(resp->state);
		st->pin = le32_to_cpu(resp->pin);
		st->status = le32_to_cpu(resp->status);
		st->caps = le32_to_cpu(resp->caps);
		st->conf = le32_to_cpu(resp->conf);
		st->irq_hpd = le32_to_cpu(resp->irq_hpd);
		st->fail_cmd = le32_to_cpu(resp->fail_cmd);
	}

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_typec_enter_dp(const struct scmi_protocol_handle *ph,
				  u32 conn, bool enable, u32 pin)
{
	struct scmi_lc_typec_info *pi = ph->get_priv(ph);
	struct scmi_msg_lc_typec_enter_dp *req;
	struct scmi_xfer *t;
	size_t len;
	int ret;

	if (pi->version < SCMI_LC_TYPEC_VERSION_DP)
		return -EOPNOTSUPP;
	if (conn >= pi->num_connectors)
		return -EINVAL;

	/* a 1.2 server takes no assignment: it chooses */
	len = (pin && pi->version >= SCMI_LC_TYPEC_VERSION_CLAIM) ?
	      sizeof(*req) : offsetof(struct scmi_msg_lc_typec_enter_dp, pin);

	ret = ph->xops->xfer_get_init(ph, LC_TYPEC_ENTER_DP, len, 0, &t);
	if (ret)
		return ret;

	req = t->tx.buf;
	req->conn = cpu_to_le32(conn);
	req->enable = cpu_to_le32(enable ? 1 : 0);
	if (len == sizeof(*req))
		req->pin = cpu_to_le32(pin);

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

/* CLAIM_DP, DP_SUSPEND: a connector in, a status out (1.3) */
static int scmi_lc_typec_conn_cmd(const struct scmi_protocol_handle *ph,
				  u8 msg_id, u32 conn)
{
	struct scmi_lc_typec_info *pi = ph->get_priv(ph);
	struct scmi_xfer *t;
	int ret;

	if (pi->version < SCMI_LC_TYPEC_VERSION_CLAIM)
		return -EOPNOTSUPP;
	if (conn >= pi->num_connectors)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, msg_id, sizeof(__le32), 0, &t);
	if (ret)
		return ret;

	put_unaligned_le32(conn, t->tx.buf);

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_typec_claim_dp(const struct scmi_protocol_handle *ph,
				  u32 conn)
{
	return scmi_lc_typec_conn_cmd(ph, LC_TYPEC_CLAIM_DP, conn);
}

static int scmi_lc_typec_dp_suspend(const struct scmi_protocol_handle *ph,
				    u32 conn)
{
	return scmi_lc_typec_conn_cmd(ph, LC_TYPEC_DP_SUSPEND, conn);
}

static int scmi_lc_typec_epoch(const struct scmi_protocol_handle *ph,
			       u32 conn, u32 *epoch)
{
	struct scmi_lc_typec_info *pi = ph->get_priv(ph);
	struct scmi_xfer *t;
	int ret;

	if (pi->version < SCMI_LC_TYPEC_VERSION_CLAIM)
		return -EOPNOTSUPP;
	if (conn >= pi->num_connectors)
		return -EINVAL;

	ret = ph->xops->xfer_get_init(ph, LC_TYPEC_EPOCH, sizeof(__le32),
				      sizeof(__le32), &t);
	if (ret)
		return ret;

	put_unaligned_le32(conn, t->tx.buf);

	ret = ph->xops->do_xfer(ph, t);
	if (!ret)
		*epoch = get_unaligned_le32(t->rx.buf);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_typec_notify_enable(const struct scmi_protocol_handle *ph,
				       bool enable)
{
	struct scmi_xfer *t;
	int ret;

	ret = ph->xops->xfer_get_init(ph, LC_TYPEC_NOTIFY_ENABLE,
				      sizeof(__le32), 0, &t);
	if (ret)
		return ret;

	put_unaligned_le32(enable ? 1 : 0, t->tx.buf);

	ret = ph->xops->do_xfer(ph, t);

	ph->xops->xfer_put(ph, t);

	return ret;
}

static int scmi_lc_typec_set_notify_enabled(const struct scmi_protocol_handle *ph,
					    u8 evt_id, u32 src_id, bool enable)
{
	int ret;

	if (evt_id != SCMI_EVENT_LC_TYPEC_UCSI_CCI_CHANGED)
		return -EINVAL;

	ret = scmi_lc_typec_notify_enable(ph, enable);
	if (ret)
		pr_debug("FAIL_ENABLED - evt[%X] dom[%d] - ret:%d\n",
			 evt_id, src_id, ret);

	return ret;
}

static void *
scmi_lc_typec_fill_custom_report(const struct scmi_protocol_handle *ph,
				 u8 evt_id, ktime_t timestamp,
				 const void *payld, size_t payld_sz,
				 void *report, u32 *src_id)
{
	const struct scmi_lc_typec_cci_payld *p = payld;
	struct scmi_lc_typec_cci_report *r = report;

	if (evt_id != SCMI_EVENT_LC_TYPEC_UCSI_CCI_CHANGED ||
	    payld_sz != sizeof(*p))
		return NULL;

	r->timestamp = timestamp;
	r->cci = le32_to_cpu(p->cci);
	*src_id = 0;

	return r;
}

/* The P2A message id equals the event's index in this table. */
static const struct scmi_event scmi_lc_typec_events[] = {
	{
		.id = SCMI_EVENT_LC_TYPEC_UCSI_CCI_CHANGED,
		.max_payld_sz = sizeof(struct scmi_lc_typec_cci_payld),
		.max_report_sz = sizeof(struct scmi_lc_typec_cci_report),
	},
};

static const struct scmi_event_ops scmi_lc_typec_event_ops = {
	.set_notify_enabled = scmi_lc_typec_set_notify_enabled,
	.fill_custom_report = scmi_lc_typec_fill_custom_report,
};

static const struct scmi_protocol_events scmi_lc_typec_protocol_events = {
	.queue_sz = SCMI_PROTO_QUEUE_SZ,
	.ops = &scmi_lc_typec_event_ops,
	.evts = scmi_lc_typec_events,
	.num_events = ARRAY_SIZE(scmi_lc_typec_events),
	.num_sources = 1,
};

static const struct scmi_lc_typec_proto_ops scmi_lc_typec_proto_ops = {
	.info_get = scmi_lc_typec_info_get,
	.ucsi_read = scmi_lc_typec_ucsi_read,
	.ucsi_write = scmi_lc_typec_ucsi_write,
	.connector_ext_status = scmi_lc_typec_connector_ext_status,
	.notify_enable = scmi_lc_typec_notify_enable,
	.dp_status = scmi_lc_typec_dp_status,
	.enter_dp = scmi_lc_typec_enter_dp,
	.claim_dp = scmi_lc_typec_claim_dp,
	.dp_suspend = scmi_lc_typec_dp_suspend,
	.epoch = scmi_lc_typec_epoch,
};

static int scmi_lc_typec_protocol_init(const struct scmi_protocol_handle *ph)
{
	struct scmi_lc_typec_info *pi;
	u32 version;
	int ret;

	ret = ph->xops->version_get(ph, &version);
	if (ret)
		return ret;

	pi = devm_kzalloc(ph->dev, sizeof(*pi), GFP_KERNEL);
	if (!pi)
		return -ENOMEM;

	pi->version = version;

	ret = scmi_lc_typec_attributes_get(ph, pi);
	if (ret)
		return ret;

	dev_info(ph->dev,
		 "lc-typec Version %d.%d, %u connector(s), notifications %s\n",
		 PROTOCOL_REV_MAJOR(version), PROTOCOL_REV_MINOR(version),
		 pi->num_connectors,
		 pi->flags & SCMI_LC_TYPEC_ATTR_NOTIFY ? "yes" : "no");

	return ph->set_priv(ph, pi, version);
}

static const struct scmi_protocol scmi_lc_typec = {
	.id = SCMI_PROTOCOL_LC_TYPEC,
	.owner = THIS_MODULE,
	.instance_init = &scmi_lc_typec_protocol_init,
	.ops = &scmi_lc_typec_proto_ops,
	.events = &scmi_lc_typec_protocol_events,
	.supported_version = SCMI_PROTOCOL_SUPPORTED_VERSION,
	/*
	 * Vendor-only: matched for any sub-vendor (the RK3399 server reports
	 * "rk3399-m0") and any implementation version.
	 */
	.vendor_id = SCMI_LC_VENDOR,
};
module_scmi_protocol(scmi_lc_typec);

MODULE_ALIAS("scmi-protocol-" __stringify(SCMI_PROTOCOL_LC_TYPEC) "-" SCMI_LC_VENDOR);
MODULE_DESCRIPTION("Libre Computer SCMI Type-C (UCSI) vendor protocol");
MODULE_LICENSE("GPL");
