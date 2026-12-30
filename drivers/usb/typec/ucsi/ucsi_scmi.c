// SPDX-License-Identifier: GPL-2.0
/*
 * UCSI over the Libre Computer SCMI vendor protocol 0x80 ("lc-typec")
 *
 * The SCMI server (on ROC-RK3399-PC the BL31 Cortex-M0) owns the Type-C
 * power port and runs the PD sink policy itself; Linux sees it as a UCSI
 * v1.2 PPM whose register file is read and written through SCMI. The PPM
 * completes every command inside the UCSI_WRITE of CONTROL, so CCI is
 * final when that SCMI reply returns.
 *
 * Asynchronous connector changes are found by a 100 ms CCI poll, or by the
 * protocol's UCSI_CCI_CHANGED notification when the server advertises it.
 *
 * The driver holds no clocks: the I2C bus the server drives is kept
 * running by the clock provider itself (CLK_IS_CRITICAL), so a probe
 * error, a defer or an unbind here can never gate it.
 *
 * DisplayPort: the server is the only source of DP truth (entry, pin
 * assignment, HPD). The PPM marks the partner's DP mode active through
 * GET_CURRENT_CAM, so the DP alt-mode driver never runs an Enter or Status
 * exchange of its own; this driver drives it instead, by injecting the
 * server's DP_STATUS as Attention VDOs from its own work item.
 *
 * It claims DP at probe (CLAIM_DP: the server exits DP for an OS that never
 * claims), claims again and re-enters with the session's pin assignment
 * when the server's restart epoch changes and after every deep-S3 resume,
 * and exits DP (DP_SUSPEND) before a deep sleep. A server older than
 * lc-typec 1.3 answers none of these and keeps its earlier behaviour.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/scmi_lc_typec.h>
#include <linux/scmi_protocol.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/workqueue.h>

#include "ucsi.h"

#define UCSI_SCMI_POLL_MS		100

/* CCI bits 7:1, the connector that has a change pending */
#define UCSI_SCMI_CCI_CONNECTOR_MASK	GENMASK(7, 1)

/* While DP is entered and the partner's DP mode has no bound driver */
#define UCSI_SCMI_DP_BIND_RETRY		HZ
/* retries of UCSI_SCMI_DP_BIND_RETRY while the core has no connectors yet */
#define UCSI_SCMI_DP_CON_WAIT		30

/* DP_SUSPEND: how long the suspend callback waits for OFF (4x Exit Mode's 50 ms) */
#define UCSI_SCMI_DP_SUSPEND_MS		200
#define UCSI_SCMI_DP_SUSPEND_POLL_MS	20

/* dp_flags */
#define UCSI_SCMI_DP_CON_CHANGE		0	/* a connector change since the last run */
#define UCSI_SCMI_DP_RESTART		1	/* a deep-S3 resume: treat as a server restart */

struct ucsi_scmi {
	struct device *dev;
	struct scmi_device *sdev;
	struct ucsi *ucsi;
	const struct scmi_lc_typec_proto_ops *ops;
	struct scmi_protocol_handle *ph;

	struct delayed_work poll;
	bool polling;
	bool poll_disabled;

	struct notifier_block nb;
	bool nb_registered;

	/* CCI value last handed to ucsi_notify_common() */
	spinlock_t cci_lock;
	u32 last_cci;
	bool last_cci_valid;

	bool yield_reported;

	/*
	 * DP injection (dp_work). dp_alt is the partner's DP altmode of the
	 * current partner session, held with get_device() so its address
	 * names the session; dp_port is the port altmode paired with it
	 * (kept alive by dp_alt's own reference). dp_marked, dp_injected,
	 * dp_hpd and dp_irq_base are the record of this driver BINDING of
	 * dp_alt and are only touched under device_lock(&dp_alt->dev): the
	 * marker devres put on dp_alt while it is bound is released by the
	 * driver core at unbind, under that lock, and resets them.
	 */
	bool dp_supported;
	struct delayed_work dp_work;
	unsigned long dp_flags;
	unsigned int dp_con_wait;
	struct typec_altmode *dp_alt;
	struct typec_altmode *dp_port;
	bool dp_marked;
	bool dp_injected;	/* an ENTERED Attention injected, not yet undone */
	u32 dp_hpd;		/* DP_STATUS_HPD_STATE of the last ENTERED injection */
	u32 dp_irq_base;	/* irq_hpd count already accounted for */

	/* dp_work and the suspend callback only (never concurrently) */
	u32 dp_epoch;		/* the server's restart epoch last read */
	bool dp_epoch_valid;
	bool dp_was_entered;	/* DP was ENTERED when last seen settled */
	/*
	 * DP refused at its DR_Swap (DP_STATUS REFUSED, fail_cmd 0x89): the
	 * server keeps this port's data role, e.g. a USB boot's HOLD_DEVICE.
	 * Final for the partner session: no ENTER_DP is sent until the partner
	 * goes; the data role stays what the server reports.
	 */
	bool dp_refused;
};

static int ucsi_scmi_read(struct ucsi_scmi *us, unsigned int offset,
			  void *val, size_t len)
{
	u8 *buf = val;
	int ret;

	while (len) {
		size_t n = min_t(size_t, len, SCMI_LC_TYPEC_READ_MAX);

		ret = us->ops->ucsi_read(us->ph, offset, n, buf);
		if (ret) {
			dev_warn_ratelimited(us->dev,
					     "UCSI_READ @%u+%zu failed: %d\n",
					     offset, n, ret);
			return ret;
		}
		offset += n;
		buf += n;
		len -= n;
	}

	return 0;
}

static int ucsi_scmi_read_version(struct ucsi *ucsi, u16 *version)
{
	struct ucsi_scmi *us = ucsi_get_drvdata(ucsi);
	__le16 v;
	int ret;

	ret = ucsi_scmi_read(us, UCSI_VERSION, &v, sizeof(v));
	if (!ret)
		*version = le16_to_cpu(v);

	return ret;
}

static int ucsi_scmi_read_cci(struct ucsi *ucsi, u32 *cci)
{
	struct ucsi_scmi *us = ucsi_get_drvdata(ucsi);
	__le32 v;
	int ret;

	ret = ucsi_scmi_read(us, UCSI_CCI, &v, sizeof(v));
	if (!ret)
		*cci = le32_to_cpu(v);

	return ret;
}

static int ucsi_scmi_read_message_in(struct ucsi *ucsi, void *val,
				     size_t val_len)
{
	struct ucsi_scmi *us = ucsi_get_drvdata(ucsi);

	return ucsi_scmi_read(us, UCSI_MESSAGE_IN, val, val_len);
}

/* Record @cci as handled; false if it equals the value handled last. */
static bool ucsi_scmi_cci_is_new(struct ucsi_scmi *us, u32 cci)
{
	unsigned long flags;
	bool changed;

	spin_lock_irqsave(&us->cci_lock, flags);
	changed = !us->last_cci_valid || us->last_cci != cci;
	us->last_cci = cci;
	us->last_cci_valid = true;
	spin_unlock_irqrestore(&us->cci_lock, flags);

	return changed;
}

static void ucsi_scmi_cci_invalidate(struct ucsi_scmi *us)
{
	unsigned long flags;

	spin_lock_irqsave(&us->cci_lock, flags);
	us->last_cci_valid = false;
	spin_unlock_irqrestore(&us->cci_lock, flags);
}

/*
 * A CCI seen outside a command (poll or notification) only ever reports a
 * connector change. Its command bits belong to whichever command ran last
 * and are delivered by async_control; forwarding them from here could
 * complete a command that has been marked pending but not yet written.
 */
static void ucsi_scmi_async_cci(struct ucsi_scmi *us, u32 cci)
{
	if (!ucsi_scmi_cci_is_new(us, cci))
		return;

	if (cci & UCSI_CCI_BUSY)
		return;

	if (cci & UCSI_SCMI_CCI_CONNECTOR_MASK)
		ucsi_notify_common(us->ucsi, cci & UCSI_SCMI_CCI_CONNECTOR_MASK);
}

static int ucsi_scmi_async_control(struct ucsi *ucsi, u64 command)
{
	struct ucsi_scmi *us = ucsi_get_drvdata(ucsi);
	__le64 cmd = cpu_to_le64(command);
	u32 cci;
	int ret;

	ret = us->ops->ucsi_write(us->ph, UCSI_CONTROL, sizeof(cmd), &cmd);
	if (ret) {
		dev_warn_ratelimited(us->dev,
				     "UCSI_WRITE CONTROL 0x%llx failed: %d\n",
				     command, ret);
		return ret;
	}

	/* The PPM completes the command inside the write: CCI is final. */
	ret = ucsi_scmi_read_cci(ucsi, &cci);
	if (ret)
		return ret;

	ucsi_scmi_cci_is_new(us, cci);
	ucsi_notify_common(ucsi, cci);

	return 0;
}

static void ucsi_scmi_update_connector(struct ucsi_connector *con)
{
	con->typec_cap.orientation_aware = true;
}

/* ------------------------------------------------------------------------- */
/* DisplayPort: DP_STATUS -> Attention injection */

/*
 * The marker devres on dp_alt: added while a driver is bound, released by the
 * driver core when that driver unbinds (devres_release_all(), under the
 * device lock). A rebound DP driver starts at data.conf 0, so the record of
 * what this binding was given starts again.
 */
static void ucsi_scmi_dp_unbound(struct device *dev, void *res)
{
	struct ucsi_scmi *us = *(struct ucsi_scmi **)res;

	us->dp_marked = false;
	us->dp_injected = false;
	mod_delayed_work(system_percpu_wq, &us->dp_work, 0);
}

static int ucsi_scmi_dp_match(struct device *dev, void *res, void *data)
{
	return *(struct ucsi_scmi **)res == data;
}

/* Let go of the session's altmode. dp_work is not running. */
static void ucsi_scmi_dp_drop(struct ucsi_scmi *us)
{
	struct typec_altmode *alt = us->dp_alt;

	if (!alt)
		return;

	device_lock(&alt->dev);
	if (us->dp_marked)
		devres_destroy(&alt->dev, ucsi_scmi_dp_unbound,
			       ucsi_scmi_dp_match, us);
	us->dp_marked = false;
	us->dp_injected = false;
	device_unlock(&alt->dev);

	put_device(&alt->dev);
	us->dp_alt = NULL;
	us->dp_port = NULL;
}

/*
 * The partner's DP altmode and the port altmode it pairs with, looked up
 * under con->lock and returned with a reference on the partner's; NULL with
 * none registered. @partner says whether a partner is registered at all.
 */
static struct typec_altmode *ucsi_scmi_dp_find(struct ucsi_connector *con,
					       struct typec_altmode **port,
					       bool *partner)
{
	struct typec_altmode *alt = NULL;
	int i;

	*port = NULL;

	mutex_lock(&con->lock);
	*partner = !!con->partner;
	if (!con->partner)
		goto out;

	for (i = 0; i < UCSI_MAX_ALTMODES && con->partner_altmode[i]; i++) {
		if (con->partner_altmode[i]->svid == USB_TYPEC_DP_SID) {
			alt = con->partner_altmode[i];
			break;
		}
	}
	if (!alt)
		goto out;

	for (i = 0; i < UCSI_MAX_ALTMODES && con->port_altmode[i]; i++) {
		if (typec_altmode_get_partner(alt) == con->port_altmode[i]) {
			*port = con->port_altmode[i];
			break;
		}
	}
	if (!*port) {
		alt = NULL;
		goto out;
	}

	get_device(&alt->dev);
out:
	mutex_unlock(&con->lock);

	return alt;
}

/*
 * The Attention VDO for ENTERED: the partner is the UFP_D of our DFP_D
 * (CON_DFP_D would make dp_altmode_configure() read the raw capability
 * accessors, which a captive-plug monitor's VDO leaves empty), the HPD level
 * the server last saw, PREFER_MULTI_FUNC only when the server configured D,
 * and never IRQ_HPD: the DP driver replays its last status on every later
 * mux call, so a pulse would be replayed too; a level is idempotent.
 */
static u32 ucsi_scmi_dp_entered_vdo(const struct scmi_lc_typec_dp_status *st)
{
	u32 vdo = DP_STATUS_ENABLED | DP_STATUS_CON_UFP_D;

	vdo |= st->status & DP_STATUS_HPD_STATE;
	if (st->pin == BIT(DP_PIN_ASSIGN_D))
		vdo |= DP_STATUS_PREFER_MULTI_FUNC;

	return vdo;
}

/*
 * Under device_lock(&alt->dev) with a driver bound: what this binding gets
 * for @st. Each injection runs dp_altmode_attention(); its Configure is
 * ACKed locally by ucsi_displayport_vdm() and never reaches the PPM.
 */
static void ucsi_scmi_dp_inject(struct ucsi_scmi *us,
				const struct scmi_lc_typec_dp_status *st,
				bool con_change)
{
	u32 vdo, hpd, n = 0;

	/* the count restarts with the server: nothing to replay */
	if (st->irq_hpd >= us->dp_irq_base)
		n = st->irq_hpd - us->dp_irq_base;
	us->dp_irq_base = st->irq_hpd;

	if (st->state != SCMI_LC_TYPEC_DP_ENTERED) {
		/*
		 * Leaving ENTERED, only after an ENTERED injection in this
		 * binding: SWITCH_TO_USB clears a set data.conf and muxes USB;
		 * CON_DISABLED alone would send a second Configure with the
		 * stale conf. Before the first ENTERED nothing is injected:
		 * the mux is already USB from ucsi_partner_change().
		 */
		if (us->dp_injected) {
			typec_altmode_attention(us->dp_port,
						DP_STATUS_SWITCH_TO_USB |
						DP_STATUS_CON_DISABLED);
			us->dp_injected = false;
		}
		return;
	}

	vdo = ucsi_scmi_dp_entered_vdo(st);
	hpd = vdo & DP_STATUS_HPD_STATE;

	if (!us->dp_injected) {
		/* the first ENTERED of this binding already makes the check */
		typec_altmode_attention(us->dp_port, vdo);
		us->dp_injected = true;
		us->dp_hpd = hpd;
		return;
	}

	/*
	 * An IRQ_HPD asks the source for a link-status check: one
	 * re-injection with HPD high per increment, only while HPD is high.
	 */
	if (!hpd)
		n = 0;
	/*
	 * An HPD level change, or a connector change (ucsi_partner_change()
	 * reset the port to TYPEC_STATE_USB), needs the state again.
	 */
	if (!n && (con_change || hpd != us->dp_hpd))
		n = 1;
	while (n--)
		typec_altmode_attention(us->dp_port, vdo);
	us->dp_hpd = hpd;
}

/*
 * The pin assignment this binding registered for the session: the PPM masks
 * both pin-assignment bytes of the partner's VDO to the one it configured.
 * 0 with no partner DP altmode (the server then chooses).
 */
static u32 ucsi_scmi_dp_pin(struct ucsi_scmi *us)
{
	u32 vdo;

	if (!us->dp_alt)
		return 0;
	vdo = us->dp_alt->vdo;

	return (vdo >> 8) & 0xff ?: (vdo >> 16) & 0xff;
}

/*
 * The server restarted (a new epoch) or a deep sleep passed: its DP state and
 * the claim are gone. Claim again, and ask for DP with the session's
 * assignment when it was entered. The OFF injection, if one is owed, comes
 * from the DP_STATUS this run read (a restarted server reads OFF).
 */
static void ucsi_scmi_dp_reclaim(struct ucsi_scmi *us, u32 conn)
{
	int ret;

	ret = us->ops->claim_dp(us->ph, conn);
	if (ret && ret != -EOPNOTSUPP)
		dev_warn(us->dev, "CLAIM_DP failed: %d\n", ret);
	if (!us->dp_was_entered || us->dp_refused)
		return;
	ret = us->ops->enter_dp(us->ph, conn, true, ucsi_scmi_dp_pin(us));
	if (ret)
		dev_warn(us->dev, "ENTER_DP failed: %d\n", ret);
}

/* Read the epoch; true when it changed since the last read. */
static bool ucsi_scmi_dp_epoch_changed(struct ucsi_scmi *us, u32 conn)
{
	bool changed;
	u32 epoch;

	if (us->ops->epoch(us->ph, conn, &epoch))
		return false;	/* a 1.2 server has none */

	changed = us->dp_epoch_valid && epoch != us->dp_epoch;
	us->dp_epoch = epoch;
	us->dp_epoch_valid = true;

	return changed;
}

/*
 * Never run from connector_status(): that runs under con->lock, and the DP
 * driver's work holds dp->lock while calling into UCSI, which takes
 * con->lock, so injecting there deadlocks. Here con->lock is held only for
 * the lookup, and the injection runs under the altmode's device lock, which
 * serialises against the DP driver's unbind (it frees the driver's data and
 * clears ops, which typec_altmode_attention() reads unlocked).
 */
static void ucsi_scmi_dp_work(struct work_struct *work)
{
	struct ucsi_scmi *us = container_of(to_delayed_work(work),
					    struct ucsi_scmi, dp_work);
	struct scmi_lc_typec_dp_status st;
	struct typec_altmode *alt, *port;
	struct ucsi_connector *con;
	struct ucsi_scmi **marker;
	bool con_change, entered, restart, partner;
	int ret;

	con_change = test_and_clear_bit(UCSI_SCMI_DP_CON_CHANGE, &us->dp_flags);

	/*
	 * The core publishes ucsi->connector only after every port has
	 * registered, and calls connector_status() during that: wait for it,
	 * beyond UCSI's own 10 s init retry window, then give up.
	 */
	con = READ_ONCE(us->ucsi->connector);
	if (!con) {
		if (us->dp_con_wait++ < UCSI_SCMI_DP_CON_WAIT)
			schedule_delayed_work(&us->dp_work,
					      UCSI_SCMI_DP_BIND_RETRY);
		return;
	}
	us->dp_con_wait = 0;

	ret = us->ops->dp_status(us->ph, con->num - 1, &st);
	if (ret) {
		dev_warn_ratelimited(us->dev, "con%d: DP_STATUS failed: %d\n",
				     con->num, ret);
		return;
	}
	entered = st.state == SCMI_LC_TYPEC_DP_ENTERED;
	/* kept until a run that read the status can act on it */
	restart = test_and_clear_bit(UCSI_SCMI_DP_RESTART, &us->dp_flags);

	alt = ucsi_scmi_dp_find(con, &port, &partner);
	/* a refusal at the DR_Swap stands until this partner goes */
	if (!partner)
		us->dp_refused = false;
	else if (st.state == SCMI_LC_TYPEC_DP_REFUSED &&
		 st.fail_cmd == SCMI_LC_TYPEC_DP_FAIL_DR_SWAP)
		us->dp_refused = true;
	if (alt != us->dp_alt) {
		/* a new partner session, or none */
		ucsi_scmi_dp_drop(us);
		us->dp_alt = alt;
		us->dp_port = port;
	} else if (alt) {
		put_device(&alt->dev);	/* the session's reference is held */
	}

	/* every status read compares the epoch (event, poll, resume) */
	if (ucsi_scmi_dp_epoch_changed(us, con->num - 1))
		restart = true;
	if (restart) {
		ucsi_scmi_dp_reclaim(us, con->num - 1);
	} else if (entered) {
		us->dp_was_entered = true;
	} else if (st.state == SCMI_LC_TYPEC_DP_OFF ||
		   st.state == SCMI_LC_TYPEC_DP_NO_DP ||
		   st.state == SCMI_LC_TYPEC_DP_REFUSED) {
		us->dp_was_entered = false;	/* settled, not entered */
	}

	if (!alt) {
		/* DP entered before its partner altmode is registered */
		if (entered)
			schedule_delayed_work(&us->dp_work,
					      UCSI_SCMI_DP_BIND_RETRY);
		return;
	}

	device_lock(&alt->dev);
	if (!alt->dev.driver) {
		device_unlock(&alt->dev);
		/* typec_bus is not exported, so no bus notifier: retry */
		if (entered)
			schedule_delayed_work(&us->dp_work,
					      UCSI_SCMI_DP_BIND_RETRY);
		return;
	}

	if (!us->dp_marked) {
		/* a binding not seen before: start its record */
		marker = devres_alloc(ucsi_scmi_dp_unbound, sizeof(*marker),
				      GFP_KERNEL);
		if (!marker) {
			device_unlock(&alt->dev);
			schedule_delayed_work(&us->dp_work,
					      UCSI_SCMI_DP_BIND_RETRY);
			return;
		}
		*marker = us;
		devres_add(&alt->dev, marker);
		us->dp_marked = true;
		us->dp_injected = false;
		/* a rebind replays no past IRQ_HPD */
		us->dp_irq_base = st.irq_hpd;
	}

	ucsi_scmi_dp_inject(us, &st, con_change);
	device_unlock(&alt->dev);
}

static void ucsi_scmi_dp_kick(struct ucsi_scmi *us, bool con_change)
{
	if (!us->dp_supported)
		return;
	if (con_change)
		set_bit(UCSI_SCMI_DP_CON_CHANGE, &us->dp_flags);
	mod_delayed_work(system_percpu_wq, &us->dp_work, 0);
}

static void ucsi_scmi_dp_stop(struct ucsi_scmi *us)
{
	if (us->dp_supported)
		disable_delayed_work_sync(&us->dp_work);
}

static void ucsi_scmi_dp_start(struct ucsi_scmi *us)
{
	if (!us->dp_supported)
		return;
	enable_delayed_work(&us->dp_work);
	ucsi_scmi_dp_kick(us, true);
}

static void ucsi_scmi_connector_status(struct ucsi_connector *con)
{
	struct ucsi_scmi *us = ucsi_get_drvdata(con->ucsi);
	struct scmi_lc_typec_ext_status st;
	enum typec_orientation orientation;
	int ret;

	/*
	 * Every connector change: the server raises one for each DP state,
	 * HPD and IRQ_HPD change, and while DP is entered the core's
	 * ucsi_partner_change() has just reset the port to USB.
	 */
	ucsi_scmi_dp_kick(us, true);

	if (!UCSI_CONSTAT(con, CONNECTED)) {
		typec_set_orientation(con->port, TYPEC_ORIENTATION_NONE);
		return;
	}

	ret = us->ops->connector_ext_status(us->ph, con->num - 1, &st);
	if (ret) {
		dev_warn_ratelimited(us->dev,
				     "con%d: CONNECTOR_EXT_STATUS failed: %d\n",
				     con->num, ret);
		return;
	}

	if (st.owner == SCMI_LC_TYPEC_OWNER_YIELDED && !us->yield_reported) {
		us->yield_reported = true;
		dev_warn(us->dev,
			 "con%d: firmware has yielded the port (foreign I2C writer)\n",
			 con->num);
	}

	switch (st.orientation) {
	case SCMI_LC_TYPEC_ORIENT_NORMAL:
		orientation = TYPEC_ORIENTATION_NORMAL;
		break;
	case SCMI_LC_TYPEC_ORIENT_REVERSE:
		orientation = TYPEC_ORIENTATION_REVERSE;
		break;
	default:
		orientation = TYPEC_ORIENTATION_NONE;
		break;
	}

	typec_set_orientation(con->port, orientation);
}

static const struct ucsi_operations ucsi_scmi_ops = {
	.read_version = ucsi_scmi_read_version,
	.read_cci = ucsi_scmi_read_cci,
	.poll_cci = ucsi_scmi_read_cci,
	.read_message_in = ucsi_scmi_read_message_in,
	.sync_control = ucsi_sync_control_common,
	.async_control = ucsi_scmi_async_control,
	.update_connector = ucsi_scmi_update_connector,
	.connector_status = ucsi_scmi_connector_status,
};

static void ucsi_scmi_poll_work(struct work_struct *work)
{
	struct ucsi_scmi *us = container_of(to_delayed_work(work),
					    struct ucsi_scmi, poll);
	u32 cci;

	if (!ucsi_scmi_read_cci(us->ucsi, &cci))
		ucsi_scmi_async_cci(us, cci);

	schedule_delayed_work(&us->poll, msecs_to_jiffies(UCSI_SCMI_POLL_MS));
}

static int ucsi_scmi_notifier(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct ucsi_scmi *us = container_of(nb, struct ucsi_scmi, nb);
	struct scmi_lc_typec_cci_report *r = data;

	ucsi_scmi_async_cci(us, r->cci);

	return NOTIFY_OK;
}

static void ucsi_scmi_poll_start(struct ucsi_scmi *us)
{
	if (!us->polling)
		return;

	if (us->poll_disabled) {
		enable_delayed_work(&us->poll);
		us->poll_disabled = false;
	}
	schedule_delayed_work(&us->poll, msecs_to_jiffies(UCSI_SCMI_POLL_MS));
}

/* The work re-arms itself, so it is disabled, not merely cancelled. */
static void ucsi_scmi_poll_stop(struct ucsi_scmi *us)
{
	if (!us->polling || us->poll_disabled)
		return;

	disable_delayed_work_sync(&us->poll);
	us->poll_disabled = true;
}

/* The enabled usb-c-connector children of the protocol's node. */
static unsigned int ucsi_scmi_dt_connectors(struct device *dev)
{
	struct fwnode_handle *child;
	unsigned int n = 0;

	device_for_each_child_node(dev, child)
		if (fwnode_device_is_compatible(child, "usb-c-connector"))
			n++;

	return n;
}

static int ucsi_scmi_probe(struct scmi_device *sdev)
{
	const struct scmi_handle *handle = sdev->handle;
	struct scmi_lc_typec_dp_status dp;
	struct device *dev = &sdev->dev;
	struct scmi_protocol_handle *ph;
	struct ucsi_scmi *us;
	u32 num_connectors, flags;
	unsigned int n;
	int ret;

	if (!handle)
		return -ENODEV;

	us = devm_kzalloc(dev, sizeof(*us), GFP_KERNEL);
	if (!us)
		return -ENOMEM;

	us->dev = dev;
	us->sdev = sdev;
	spin_lock_init(&us->cci_lock);
	INIT_DELAYED_WORK(&us->poll, ucsi_scmi_poll_work);
	INIT_DELAYED_WORK(&us->dp_work, ucsi_scmi_dp_work);

	us->ops = handle->devm_protocol_get(sdev, SCMI_PROTOCOL_LC_TYPEC, &ph);
	if (IS_ERR(us->ops))
		return PTR_ERR(us->ops);
	us->ph = ph;

	ret = us->ops->info_get(ph, &num_connectors, &flags);
	if (ret)
		return ret;
	if (!num_connectors)
		return dev_err_probe(dev, -ENODEV, "no connectors\n");

	/*
	 * The OS gets a firmware-driven port only as a usb-c-connector under
	 * this protocol's node, which the shipped device tree states
	 * statically, with the port's TCPC node status "reserved"
	 * (rk3399-roc-pc.dtsi). A tree that describes no connector here gives
	 * the port to another driver, and registering would put a second
	 * owner on it.
	 */
	n = ucsi_scmi_dt_connectors(dev);
	if (!n)
		return dev_err_probe(dev, -ENODEV,
				     "no connector in the DT: the port is not handed to this OS through the firmware\n");
	if (n != num_connectors)
		dev_warn(dev, "firmware reports %u connector(s), the DT describes %u\n",
			 num_connectors, n);

	/* lc-typec 1.2 reports the DP alt mode the server runs */
	us->dp_supported = !us->ops->dp_status(ph, 0, &dp);

	us->ucsi = ucsi_create(dev, &ucsi_scmi_ops);
	if (IS_ERR(us->ucsi))
		return PTR_ERR(us->ucsi);

	ucsi_set_drvdata(us->ucsi, us);
	dev_set_drvdata(dev, us);

	if (flags & SCMI_LC_TYPEC_ATTR_NOTIFY) {
		us->nb.notifier_call = ucsi_scmi_notifier;
		ret = handle->notify_ops->event_notifier_register(handle,
				SCMI_PROTOCOL_LC_TYPEC,
				SCMI_EVENT_LC_TYPEC_UCSI_CCI_CHANGED,
				NULL, &us->nb);
		if (ret)
			dev_warn(dev, "CCI notifications unavailable (%d), polling\n",
				 ret);
		else
			us->nb_registered = true;
	}
	us->polling = !us->nb_registered;

	ret = ucsi_register(us->ucsi);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register UCSI\n");
		goto err_notifier;
	}

	ucsi_scmi_poll_start(us);

	/*
	 * This OS uses DP: without a claim within 60 s of the boot firmware's
	 * HANDOFF the server exits it. A 1.2 server has no claim to take.
	 */
	if (us->dp_supported) {
		ret = us->ops->claim_dp(ph, 0);
		if (ret && ret != -EOPNOTSUPP)
			dev_warn(dev, "CLAIM_DP failed: %d\n", ret);
	}

	dev_info(dev, "UCSI over SCMI, %u connector(s), %s\n", num_connectors,
		 us->nb_registered ? "notified" : "polled");

	return 0;

err_notifier:
	ucsi_scmi_dp_stop(us);
	ucsi_scmi_dp_drop(us);
	if (us->nb_registered)
		handle->notify_ops->event_notifier_unregister(handle,
				SCMI_PROTOCOL_LC_TYPEC,
				SCMI_EVENT_LC_TYPEC_UCSI_CCI_CHANGED,
				NULL, &us->nb);
	ucsi_destroy(us->ucsi);
	return ret;
}

static void ucsi_scmi_remove(struct scmi_device *sdev)
{
	const struct scmi_handle *handle = sdev->handle;
	struct ucsi_scmi *us = dev_get_drvdata(&sdev->dev);

	/* Stop every event source before the core goes away. */
	ucsi_scmi_poll_stop(us);
	if (us->nb_registered)
		handle->notify_ops->event_notifier_unregister(handle,
				SCMI_PROTOCOL_LC_TYPEC,
				SCMI_EVENT_LC_TYPEC_UCSI_CCI_CHANGED,
				NULL, &us->nb);

	/*
	 * The injection work and its 1 s retry go before ucsi_unregister():
	 * ucsi_unregister_port() unregisters the partner under con->lock
	 * while the connector still reads CONNECTED, and an injection waiting
	 * there on the DP driver's lock would never finish.
	 */
	ucsi_scmi_dp_stop(us);
	ucsi_scmi_dp_drop(us);

	/* ucsi_unregister() still issues commands through async_control. */
	ucsi_unregister(us->ucsi);
	ucsi_destroy(us->ucsi);
}

/*
 * Deep S3 only (PM_SUSPEND_MEM; s2idle keeps PERILP and the server running,
 * hibernation ends in a full boot through the boot firmware's HANDOFF):
 * BL31 only signals the server at SYSTEM_SUSPEND, with I2C7 powering off,
 * so no exit can run there. Exit DP now, or refuse the sleep: a sleep with a
 * mode entered is the hazard. dp_work is stopped.
 */
static int ucsi_scmi_dp_suspend(struct ucsi_scmi *us)
{
	struct scmi_lc_typec_dp_status st;
	unsigned long timeout;
	int ret;

	if (!us->dp_supported || pm_suspend_target_state != PM_SUSPEND_MEM)
		return 0;

	ret = us->ops->dp_status(us->ph, 0, &st);
	if (ret) {
		dev_warn(us->dev, "DP_STATUS before suspend failed: %d\n", ret);
		return 0;
	}

	/* a deep-S3 resume is a restart whatever the epoch reads */
	us->dp_was_entered = st.state == SCMI_LC_TYPEC_DP_ENTERED;
	set_bit(UCSI_SCMI_DP_RESTART, &us->dp_flags);

	if (st.state == SCMI_LC_TYPEC_DP_OFF)
		return 0;

	ret = us->ops->dp_suspend(us->ph, 0);
	if (ret == -EOPNOTSUPP)
		return 0;	/* a 1.2 server: as before, nothing to ask */
	if (!ret) {
		timeout = jiffies + msecs_to_jiffies(UCSI_SCMI_DP_SUSPEND_MS);
		do {
			msleep(UCSI_SCMI_DP_SUSPEND_POLL_MS);
			if (!us->ops->dp_status(us->ph, 0, &st) &&
			    st.state == SCMI_LC_TYPEC_DP_OFF)
				return 0;
		} while (time_before(jiffies, timeout));
	}

	/*
	 * Refuse the sleep. An aborted suspend does not call this driver's
	 * resume, so ask for DP back here (DP was not OFF to begin with).
	 */
	dev_warn(us->dev, "DP did not exit (state %u, %d): suspend aborted\n",
		 st.state, ret);
	clear_bit(UCSI_SCMI_DP_RESTART, &us->dp_flags);
	if (!us->dp_refused)
		us->ops->enter_dp(us->ph, 0, true, ucsi_scmi_dp_pin(us));

	return -EBUSY;
}

static int ucsi_scmi_suspend(struct device *dev)
{
	struct ucsi_scmi *us = dev_get_drvdata(dev);
	int ret;

	ucsi_scmi_poll_stop(us);
	ucsi_scmi_dp_stop(us);

	ret = ucsi_scmi_dp_suspend(us);
	if (ret) {
		ucsi_scmi_poll_start(us);
		ucsi_scmi_dp_start(us);
	}

	return ret;
}

static int ucsi_scmi_resume(struct device *dev)
{
	struct ucsi_scmi *us = dev_get_drvdata(dev);

	/* Deep S3 loses the server's state: no CCI value is "seen" any more. */
	ucsi_scmi_cci_invalidate(us);
	ucsi_scmi_poll_start(us);
	ucsi_scmi_dp_start(us);

	return ucsi_resume(us->ucsi);
}

static DEFINE_SIMPLE_DEV_PM_OPS(ucsi_scmi_pm_ops, ucsi_scmi_suspend,
				ucsi_scmi_resume);

static const struct scmi_device_id ucsi_scmi_id_table[] = {
	/* Vendor-only, as the lc-typec protocol registers: any lc server */
	{ SCMI_PROTOCOL_LC_TYPEC, "lc-typec", SCMI_LC_VENDOR },
	{ },
};
MODULE_DEVICE_TABLE(scmi, ucsi_scmi_id_table);

static struct scmi_driver ucsi_scmi_driver = {
	.name = "ucsi-scmi",
	.probe = ucsi_scmi_probe,
	.remove = ucsi_scmi_remove,
	.id_table = ucsi_scmi_id_table,
	.driver = {
		.pm = pm_sleep_ptr(&ucsi_scmi_pm_ops),
	},
};
module_scmi_driver(ucsi_scmi_driver);

MODULE_DESCRIPTION("UCSI driver for the Libre Computer SCMI Type-C protocol");
MODULE_LICENSE("GPL");
