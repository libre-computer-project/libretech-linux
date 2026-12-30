// SPDX-License-Identifier: GPL-2.0-only
/*
 * IEEE 1588 support for Cadence GEM revisions whose timestamp unit (TSU)
 * reports through the PTP event-frame registers only, such as Zynq-7000's
 * (module ID 0x0002, revision 0x0118).
 *
 * Two things set these revisions apart from the ones macb_ptp.c drives:
 *
 *  - The buffer descriptors carry no timestamp. The TSU latches the time of
 *    the last PTP event frame sent and received into one register pair each
 *    (Sync and Delay_Req), and another for the peer-delay messages. So a
 *    frame's timestamp is read when the frame is completed, and a frame whose
 *    latch may have been overwritten gets none: one transmit timestamp of a
 *    kind is outstanding at a time, and a received frame is not stamped while
 *    another that could be an event frame is already waiting behind it, or if
 *    frames were dropped since it was latched. Unicast and VLAN-tagged frames
 *    are not stamped, nor those received at 10 Mbit/s. Not covered: a frame
 *    held up in the receive FIFO, and one that is latched and then discarded
 *    for a bad checksum.
 *
 *  - The timer increments by whole nanoseconds; there is no sub-nanosecond
 *    increment register. The increment is fixed, and the clock is steered in
 *    software, by a timecounter over the raw timer.
 *
 * The TSU runs from pclk unless the devicetree names a tsu_clk. On Zynq-7000
 * pclk is cpu_1x, which follows CPU frequency scaling, so the increment and
 * the conversion are rescaled on a rate change. The time of the change itself
 * is not known, so a change costs a step of some microseconds. A system that
 * needs the clock steady keeps the CPU at one frequency.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/math64.h>
#include <linux/net_tstamp.h>
#include <linux/ptp_classify.h>
#include <linux/ptp_clock_kernel.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/timecounter.h>

#include "macb.h"

/* mult is 2^29 at the nominal rate: a step of 1.9 ppb, and the product of the
 * raw nanoseconds and mult fits 64 bits for 2^35 ns (34 s).
 */
#define GEM_EV_SHIFT		29
#define GEM_EV_OVERFLOW_S	8
#define GEM_EV_MAX_ADJ_PPB	1000000

/* A latched time older than this belongs to some earlier frame */
#define GEM_EV_MAX_AGE_NS	(50 * NSEC_PER_MSEC)

/* A claimed transmit timestamp that never completed is given up after this */
#define GEM_EV_TX_TIMEOUT	(HZ / 10)

/* The longest the receive path waits for a latch to be settled */
#define GEM_EV_SETTLE_MAX_US	40

static u64 gem_ev_raw(struct macb *bp, struct ptp_system_timestamp *sts)
{
	u32 sec, nsec;

	/* A second rollover between the two reads is seen in the seconds. */
	do {
		sec = gem_readl(bp, TSL);
		/* gem_readl() is relaxed: keep the system time reads around TN */
		if (sts)
			rmb();
		ptp_read_system_prets(sts);
		nsec = gem_readl(bp, TN);
		if (sts)
			rmb();
		ptp_read_system_postts(sts);
	} while (sec != gem_readl(bp, TSL));

	return (u64)sec * NSEC_PER_SEC + nsec;
}

static u64 gem_ev_cc_read(struct cyclecounter *cc)
{
	struct macb_ptp_event *ev = container_of(cc, struct macb_ptp_event, cc);

	return gem_ev_raw(ev->bp, NULL);
}

/* Program the increment nearest one clock period, and return the multiplier
 * that turns the raw timer into nanoseconds.
 */
static u32 gem_ev_set_rate(struct macb *bp, unsigned long rate)
{
	u32 incr = clamp(DIV_ROUND_CLOSEST(NSEC_PER_SEC, rate), 1UL, 255UL);

	gem_writel(bp, TI, GEM_BF(NSINCR, incr));

	return div64_u64((u64)NSEC_PER_SEC << GEM_EV_SHIFT, (u64)rate * incr);
}

static struct clk *gem_ev_clk(struct macb *bp)
{
	return IS_ERR_OR_NULL(bp->tsu_clk) ? bp->pclk : bp->tsu_clk;
}

static int gem_ev_adjfine(struct ptp_clock_info *ptp, long scaled_ppm)
{
	struct macb *bp = container_of(ptp, struct macb, ptp_clock_info);
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	timecounter_read(&ev->tc);
	ev->scaled_ppm = scaled_ppm;
	ev->cc.mult = adjust_by_scaled_ppm(ev->nominal, scaled_ppm);
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	return 0;
}

static int gem_ev_adjtime(struct ptp_clock_info *ptp, s64 delta)
{
	struct macb *bp = container_of(ptp, struct macb, ptp_clock_info);
	unsigned long flags;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	timecounter_adjtime(&bp->ptp_event.tc, delta);
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	return 0;
}

static int gem_ev_gettimex(struct ptp_clock_info *ptp, struct timespec64 *ts,
			   struct ptp_system_timestamp *sts)
{
	struct macb *bp = container_of(ptp, struct macb, ptp_clock_info);
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;
	u64 ns;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	ns = timecounter_cyc2time(&ev->tc, gem_ev_raw(bp, sts));
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	*ts = ns_to_timespec64(ns);

	return 0;
}

static int gem_ev_settime(struct ptp_clock_info *ptp,
			  const struct timespec64 *ts)
{
	struct macb *bp = container_of(ptp, struct macb, ptp_clock_info);
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	timecounter_init(&ev->tc, &ev->cc, timespec64_to_ns(ts));
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	return 0;
}

static int gem_ev_enable(struct ptp_clock_info *ptp,
			 struct ptp_clock_request *rq, int on)
{
	return -EOPNOTSUPP;
}

/* Keep the raw delta inside what the conversion can hold. */
static long gem_ev_aux_work(struct ptp_clock_info *ptp)
{
	struct macb *bp = container_of(ptp, struct macb, ptp_clock_info);
	unsigned long flags;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	timecounter_read(&bp->ptp_event.tc);
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	return GEM_EV_OVERFLOW_S * HZ;
}

static const struct ptp_clock_info gem_ev_ptp_caps = {
	.owner		= THIS_MODULE,
	.name		= "gem-ptp-timer",
	.max_adj	= GEM_EV_MAX_ADJ_PPB,
	.adjfine	= gem_ev_adjfine,
	.adjtime	= gem_ev_adjtime,
	.gettimex64	= gem_ev_gettimex,
	.settime64	= gem_ev_settime,
	.enable		= gem_ev_enable,
	.do_aux_work	= gem_ev_aux_work,
};

/* The rate changed under the timer. Account for the time up to now with the
 * old conversion, then start the new increment and conversion from here. Runs
 * under the clk prepare lock, so nothing may call into clk with tsu_clk_lock
 * held.
 */
static int gem_ev_clk_event(struct notifier_block *nb, unsigned long event,
			    void *data)
{
	struct macb_ptp_event *ev = container_of(nb, struct macb_ptp_event, nb);
	struct clk_notifier_data *nd = data;
	struct macb *bp = ev->bp;
	unsigned long flags;

	if (event != POST_RATE_CHANGE || !nd->new_rate)
		return NOTIFY_OK;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	if (!ev->ready) {
		/* init has not started the timer: leave it the new rate */
		bp->tsu_rate = nd->new_rate;
	} else if (bp->tsu_rate != nd->new_rate) {
		timecounter_read(&ev->tc);
		ev->nominal = gem_ev_set_rate(bp, nd->new_rate);
		ev->cc.mult = adjust_by_scaled_ppm(ev->nominal, ev->scaled_ppm);
		bp->tsu_rate = nd->new_rate;
	}
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	return NOTIFY_OK;
}

/* A frame that may latch either register pair, and is never stamped */
#define GEM_EV_ANY	2

/* Which register pair latches this frame: 0 for Sync and Delay_Req, 1 for the
 * peer-delay messages, GEM_EV_ANY for a version 1 message, which has no message
 * type field where version 2 does, and for a VLAN-tagged one, which may not be
 * latched, and negative for a frame that is not a PTP event message. skb->data
 * is at the MAC header.
 */
static int gem_ev_kind(struct sk_buff *skb)
{
	unsigned int class = ptp_classify_raw(skb);
	struct ptp_header *hdr;

	if (class == PTP_CLASS_NONE)
		return -1;
	if ((class & PTP_CLASS_VMASK) == PTP_CLASS_V1 ||
	    (class & PTP_CLASS_VLAN))
		return GEM_EV_ANY;

	hdr = ptp_parse_header(skb, class);
	if (!hdr)
		return -1;

	switch (ptp_get_msgtype(hdr, class)) {
	case PTP_MSGTYPE_SYNC:
	case PTP_MSGTYPE_DELAY_REQ:
		return 0;
	case PTP_MSGTYPE_PDELAY_REQ:
	case PTP_MSGTYPE_PDELAY_RESP:
		return 1;
	}

	return -1;
}

/* The raw time one register pair holds. A frame latched between the two reads
 * is harmless unless it crosses a second, which the seconds show.
 */
static u64 gem_ev_latched(struct macb *bp, bool tx, int kind)
{
	u32 sec, nsec, again;

	do {
		if (tx) {
			sec = kind ? gem_readl(bp, PEFTSL) : gem_readl(bp, EFTSL);
			nsec = kind ? gem_readl(bp, PEFTN) : gem_readl(bp, EFTN);
			again = kind ? gem_readl(bp, PEFTSL) : gem_readl(bp, EFTSL);
		} else {
			sec = kind ? gem_readl(bp, PEFRSL) : gem_readl(bp, EFRSL);
			nsec = kind ? gem_readl(bp, PEFRN) : gem_readl(bp, EFRN);
			again = kind ? gem_readl(bp, PEFRSL) : gem_readl(bp, EFRSL);
		}
	} while (sec != again);

	return (u64)sec * NSEC_PER_SEC + nsec;
}

/* Is this latched time new, and recent enough to be the frame's? Convert it if
 * so. Called with tsu_clk_lock held.
 */
static bool gem_ev_take(struct macb *bp, u64 raw, u64 *last, ktime_t *stamp)
{
	u64 now = gem_ev_raw(bp, NULL);

	if (raw == *last || raw > now || now - raw > GEM_EV_MAX_AGE_NS)
		return false;

	*last = raw;
	*stamp = ns_to_ktime(timecounter_cyc2time(&bp->ptp_event.tc, raw));

	return true;
}

/* A unicast frame may not be latched: PTPUNI is not set on these revisions. */
static bool gem_ev_unicast(struct sk_buff *skb)
{
	return !is_multicast_ether_addr(skb->data);
}

/* An event frame that has no claim is sent, and latches over the one that has.
 * Called with tsu_clk_lock held.
 */
static void gem_ev_tx_spoil(struct macb_ptp_event *ev, int kind)
{
	if (kind != 1)
		ev->tx_spoiled[0] = true;
	if (kind != 0)
		ev->tx_spoiled[1] = true;
}

/* Claim the transmit register pair for this frame, if nothing else has it. */
bool gem_ev_tx_wanted(struct macb *bp, struct sk_buff *skb)
{
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;
	bool claimed = false;
	int kind;

	if (bp->tstamp_config.tx_type != HWTSTAMP_TX_ON)
		return false;

	kind = gem_ev_kind(skb);
	if (kind < 0)
		return false;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	if (ev->ready && kind != GEM_EV_ANY && !gem_ev_unicast(skb) &&
	    (!ev->tx_skb[kind] ||
	     time_after(jiffies, ev->tx_since[kind] + GEM_EV_TX_TIMEOUT))) {
		ev->tx_skb[kind] = skb;
		ev->tx_since[kind] = jiffies;
		ev->tx_spoiled[kind] = false;
		claimed = true;
	} else {
		gem_ev_tx_spoil(ev, kind);
	}
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	return claimed;
}

/* A frame nobody asked to have stamped latches over the claimed one too. */
void gem_ev_tx_untracked(struct macb *bp, struct sk_buff *skb)
{
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;
	int kind;

	if (!READ_ONCE(ev->tx_skb[0]) && !READ_ONCE(ev->tx_skb[1]))
		return;

	kind = gem_ev_kind(skb);
	if (kind < 0)
		return;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	gem_ev_tx_spoil(ev, kind);
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);
}

/* The frame was dropped before it was sent. */
void gem_ev_tx_cancel(struct macb *bp, struct sk_buff *skb)
{
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;
	int kind;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	for (kind = 0; kind < 2; kind++)
		if (ev->tx_skb[kind] == skb)
			ev->tx_skb[kind] = NULL;
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);
}

void gem_ev_txstamp(struct macb *bp, struct sk_buff *skb)
{
	struct skb_shared_hwtstamps hwts = {};
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;
	bool ok = false;
	int kind;

	/* Only a frame that claimed the registers was given this flag. */
	if (!(skb_shinfo(skb)->tx_flags & SKBTX_IN_PROGRESS))
		return;

	kind = gem_ev_kind(skb);
	if (kind < 0 || kind == GEM_EV_ANY)
		return;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	if (ev->tx_skb[kind] == skb) {
		u64 raw = gem_ev_latched(bp, true, kind);

		ev->tx_skb[kind] = NULL;
		if (ev->ready && !ev->tx_spoiled[kind])
			ok = gem_ev_take(bp, raw, &ev->last_tx[kind],
					 &hwts.hwtstamp);
		/* Not for a later frame to take, whoever's it was */
		ev->last_tx[kind] = raw;
	}
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	if (ok)
		skb_tstamp_tx(skb, &hwts);
}

/* How long after its latch an event frame's descriptor is written, in ns: the
 * longest one's time on the wire and a margin for the DMA. 0 if that is not
 * known, or longer than the receive path may wait: at 10 Mbit/s received frames
 * are not stamped.
 */
static u32 gem_ev_settle_ns(struct macb *bp)
{
	int speed = READ_ONCE(bp->ptp_event.speed);

	if (speed < SPEED_100)
		return 0;

	return GEM_RX_EVENT_MAX_LEN * 8 * 1000 / speed + 3000;
}

/* The latch is as the frame arrives and the descriptor as it ends. So when the
 * registers hold a time younger than that, the frame they hold it for may be
 * one whose descriptor is still to come. Wait until it cannot be: rarely, as
 * interrupt and poll latency are longer. A frame held up in the receive FIFO
 * behind others is not covered.
 */
static bool gem_ev_settle(struct macb *bp, u64 raw)
{
	u32 settle = gem_ev_settle_ns(bp);
	int i;

	if (!settle)
		return false;

	for (i = 0; i < GEM_EV_SETTLE_MAX_US; i++) {
		u64 now = gem_ev_raw(bp, NULL);

		if (now < raw || now - raw >= settle)
			return now >= raw;
		udelay(1);
	}

	return false;
}

/* Frames dropped for want of a buffer or of FIFO space latch too. Note the time:
 * what was latched by then may be a dropped frame's. Called from the receive
 * poll, as it starts, which keeps that time close to the drop, and for each
 * event frame.
 */
void gem_ev_rx_check_lost(struct macb *bp)
{
	struct macb_ptp_event *ev = &bp->ptp_event;
	u32 rsr;

	if (!READ_ONCE(ev->ready))
		return;

	rsr = macb_readl(bp, RSR) & (MACB_BIT(BNA) | MACB_BIT(OVR));
	if (rsr)
		macb_writel(bp, RSR, rsr);

	if (READ_ONCE(ev->rx_restarted)) {
		WRITE_ONCE(ev->rx_restarted, false);
		rsr = 1;
	}

	if (rsr)
		ev->rx_lost_raw = gem_ev_raw(bp, NULL);
}

void gem_ev_rxstamp(struct macb *bp, struct sk_buff *skb,
		    struct macb_queue *queue)
{
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;
	bool alone, settled, unicast;
	ktime_t stamp;
	u64 raw;
	int kind;

	if (!READ_ONCE(ev->ready))
		return;

	/* The caller has pulled the Ethernet header. */
	__skb_push(skb, ETH_HLEN);
	kind = gem_ev_kind(skb);
	unicast = gem_ev_unicast(skb);
	__skb_pull(skb, ETH_HLEN);
	if (kind < 0)
		return;
	if (kind == GEM_EV_ANY) {
		/* Not for a later frame to take, unless it may be its own */
		for (kind = 0; kind < 2 && !gem_rx_event_pending(queue); kind++) {
			raw = gem_ev_latched(bp, false, kind);
			spin_lock_irqsave(&bp->tsu_clk_lock, flags);
			ev->last_rx[kind] = raw;
			spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);
		}
		return;
	}

	raw = gem_ev_latched(bp, false, kind);
	settled = gem_ev_settle(bp, raw);
	/* Order the relaxed register reads before the descriptor's: a frame
	 * completed by now may be the one the registers hold.
	 */
	rmb();
	alone = !gem_rx_event_pending(queue);
	gem_ev_rx_check_lost(bp);
	if (raw <= ev->rx_lost_raw)
		alone = false;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	if (ev->ready) {
		/* If it may be another's, remember it, so that the frame
		 * behind this one does not take it for new.
		 */
		if (!settled || !alone || unicast)
			ev->last_rx[kind] = raw;
		else if (gem_ev_take(bp, raw, &ev->last_rx[kind], &stamp))
			skb_hwtstamps(skb)->hwtstamp = stamp;
	}
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);
}

static void gem_ev_stop(struct macb *bp)
{
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags;

	if (ev->nb_ok)
		clk_notifier_unregister(gem_ev_clk(bp), &ev->nb);
	ev->nb_ok = false;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	ev->ready = false;
	memset(ev->tx_skb, 0, sizeof(ev->tx_skb));
	gem_writel(bp, TI, 0);
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);
}

static void gem_ev_ptp_init(struct net_device *netdev)
{
	struct macb *bp = netdev_priv(netdev);
	struct macb_ptp_event *ev = &bp->ptp_event;
	unsigned long flags, rate;
	int kind;

	bp->ptp_clock_info = gem_ev_ptp_caps;

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	ev->bp = bp;
	ev->ready = false;
	ev->scaled_ppm = 0;
	ev->cc.read = gem_ev_cc_read;
	ev->cc.mask = CYCLECOUNTER_MASK(64);
	ev->cc.shift = GEM_EV_SHIFT;
	memset(ev->tx_skb, 0, sizeof(ev->tx_skb));
	ev->rx_lost_raw = 0;
	ev->rx_restarted = false;
	bp->tsu_rate = 0;
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	/* The notifier first, so that a change from here on is seen; then the
	 * rate, with no lock held: clk_get_rate() takes the clk prepare lock,
	 * which the notifier is called under.
	 */
	ev->nb.notifier_call = gem_ev_clk_event;
	ev->nb_ok = !clk_notifier_register(gem_ev_clk(bp), &ev->nb);
	rate = clk_get_rate(gem_ev_clk(bp));
	if (!ev->nb_ok || !rate) {
		netdev_err(netdev, "no usable ptp clock: rate %lu, notifier %s\n",
			   rate, ev->nb_ok ? "registered" : "refused");
		gem_ev_stop(bp);
		return;
	}

	spin_lock_irqsave(&bp->tsu_clk_lock, flags);
	if (!bp->tsu_rate)
		bp->tsu_rate = rate;
	ev->nominal = gem_ev_set_rate(bp, bp->tsu_rate);
	ev->cc.mult = ev->nominal;
	timecounter_init(&ev->tc, &ev->cc, ktime_get_real_ns());
	/* What the registers hold now is from before. */
	for (kind = 0; kind < 2; kind++) {
		ev->last_tx[kind] = gem_ev_latched(bp, true, kind);
		ev->last_rx[kind] = gem_ev_latched(bp, false, kind);
	}
	ev->ready = true;
	spin_unlock_irqrestore(&bp->tsu_clk_lock, flags);

	bp->ptp_clock = ptp_clock_register(&bp->ptp_clock_info, &netdev->dev);
	if (IS_ERR_OR_NULL(bp->ptp_clock)) {
		netdev_err(netdev, "ptp clock register failed\n");
		bp->ptp_clock = NULL;
		gem_ev_stop(bp);
		return;
	}
	ptp_schedule_worker(bp->ptp_clock, GEM_EV_OVERFLOW_S * HZ);

	netdev_info(netdev, "gem-ptp-timer (event registers) registered, clock %u Hz\n",
		    bp->tsu_rate);
}

static void gem_ev_ptp_remove(struct net_device *netdev)
{
	struct macb *bp = netdev_priv(netdev);

	if (bp->ptp_clock)
		ptp_clock_unregister(bp->ptp_clock);
	bp->ptp_clock = NULL;

	gem_ev_stop(bp);
}

static int gem_ev_get_ts_info(struct net_device *netdev,
			      struct kernel_ethtool_ts_info *info)
{
	struct macb *bp = netdev_priv(netdev);

	if (!bp->ptp_clock)
		return ethtool_op_get_ts_info(netdev, info);

	info->so_timestamping = SOF_TIMESTAMPING_TX_SOFTWARE |
				SOF_TIMESTAMPING_TX_HARDWARE |
				SOF_TIMESTAMPING_RX_HARDWARE |
				SOF_TIMESTAMPING_RAW_HARDWARE;
	info->tx_types = BIT(HWTSTAMP_TX_OFF) | BIT(HWTSTAMP_TX_ON);
	info->rx_filters = BIT(HWTSTAMP_FILTER_NONE) |
			   BIT(HWTSTAMP_FILTER_PTP_V2_EVENT);
	info->phc_index = ptp_clock_index(bp->ptp_clock);

	return 0;
}

static int gem_ev_get_hwtst(struct net_device *netdev,
			    struct kernel_hwtstamp_config *cfg)
{
	struct macb *bp = netdev_priv(netdev);

	*cfg = bp->tstamp_config;
	if (!bp->ptp_clock) {
		cfg->tx_type = HWTSTAMP_TX_OFF;
		cfg->rx_filter = HWTSTAMP_FILTER_NONE;
	}

	return 0;
}

static int gem_ev_set_hwtst(struct net_device *netdev,
			    struct kernel_hwtstamp_config *cfg,
			    struct netlink_ext_ack *extack)
{
	struct macb *bp = netdev_priv(netdev);

	if (!bp->ptp_clock)
		return -EOPNOTSUPP;

	switch (cfg->tx_type) {
	case HWTSTAMP_TX_OFF:
	case HWTSTAMP_TX_ON:
		break;
	default:
		return -ERANGE;
	}

	switch (cfg->rx_filter) {
	case HWTSTAMP_FILTER_NONE:
		break;
	case HWTSTAMP_FILTER_PTP_V2_EVENT:
	case HWTSTAMP_FILTER_PTP_V2_L2_EVENT:
	case HWTSTAMP_FILTER_PTP_V2_L4_EVENT:
	case HWTSTAMP_FILTER_PTP_V2_SYNC:
	case HWTSTAMP_FILTER_PTP_V2_L2_SYNC:
	case HWTSTAMP_FILTER_PTP_V2_L4_SYNC:
	case HWTSTAMP_FILTER_PTP_V2_DELAY_REQ:
	case HWTSTAMP_FILTER_PTP_V2_L2_DELAY_REQ:
	case HWTSTAMP_FILTER_PTP_V2_L4_DELAY_REQ:
		cfg->rx_filter = HWTSTAMP_FILTER_PTP_V2_EVENT;
		break;
	default:
		return -ERANGE;
	}

	bp->tstamp_config = *cfg;

	return 0;
}

struct macb_ptp_info gem_ev_ptp_info = {
	.ptp_init	= gem_ev_ptp_init,
	.ptp_remove	= gem_ev_ptp_remove,
	.get_ts_info	= gem_ev_get_ts_info,
	.get_hwtst	= gem_ev_get_hwtst,
	.set_hwtst	= gem_ev_set_hwtst,
};
