// SPDX-License-Identifier: GPL-2.0-only
/*
 * The CONSYS power-on protocol over BTIF, in the kernel: STP framing and the
 * WMT run order that loads the ROM patches, so the Wi-Fi comes up at boot
 * with no userspace step. It replaces the userspace run order that was
 * used to bring CONSYS up,
 * and is the same code as U-Boot's (u-boot
 * drivers/net/wireless/mtk-consys/wmt.c), which passed on an MT8183
 * tablet. The citations are to the GPL sources
 * (wmt/core/stp_core.c, wmt_ic_soc.c, wmt_core.c, linux/osal.c).
 *
 * BTIF (stock btif@1100c000) is a 16550-style byte pipe with a 4-byte
 * register stride and no baud divisor of its own (the 8250 PORT_MTK_BTIF
 * type). It is driven here by polling, at probe time, from the CONSYS node's
 * fourth register window and its "btif" clock; the 8250 driver must not
 * also own it.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/compiler.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <linux/soc/mediatek/mtk-consys.h>

#include "mtk-consys-wmt.h"

/* Off: the Wi-Fi bring-up after the patches is unchanged. Cmdline: mtk_consys.bt_func_on=1 */
static bool bt_func_on;
module_param(bt_func_on, bool, 0444);
MODULE_PARM_DESC(bt_func_on, "send WMT FUNC_ON(BT) after the ROM patches (default off)");

/* Needs bt_func_on: the chip's own STP drops a frame whose task's function is inactive
 * ("function type = %d is inactive, so no en-queue to rx"). Off, so the F3's boot path is
 * unchanged. Cmdline: mtk_consys.bt_func_on=1 mtk_consys.bt_hci_reset=1 */
static bool bt_hci_reset;
module_param(bt_hci_reset, bool, 0444);
MODULE_PARM_DESC(bt_hci_reset, "after FUNC_ON(BT) is accepted, send one HCI_Reset on the BT task and log the answer (default off)");

/* Keep sending FUNC_ON(BT) across a refusal (a well-formed event whose status is
 * not 0) inside the one 18500 ms budget this op already has. Off by default, so a
 * run without it behaves exactly as the integ29 one did: refused once, open fails,
 * the next open is accepted. See the refusal branch of wmt_func_on_bt() for what
 * integ29 measured.
 */
static bool bt_refuse_retry;
module_param(bt_refuse_retry, bool, 0444);
MODULE_PARM_DESC(bt_refuse_retry, "re-send WMT FUNC_ON(BT) after a status!=0 refusal, inside the same budget (default off)");

#define BTIF_RBR_THR		0x00
#define BTIF_IER		0x04
#define BTIF_FCR		0x08
#define BTIF_LCR		0x0c
#define BTIF_LSR		0x14
#define LSR_DR			BIT(0)
#define LSR_THRE		BIT(5)
#define BTIF_DRAIN_MAX		256	/* reads of RBR_THR to empty the RX FIFO */

#define WMT_TASK		4	/* include/stp_exp.h */
#define STP_TASK		5
#define INFO_TASK		6
#define BT_TASK			0	/* BT_TASK_INDX, include/stp_exp.h:44 -- the task HCI rides on */
#define OPCODE_FUNC_CTRL	6	/* ENUM_OPCODE, core/include/wmt_core.h:402-413 */
#define FUNC_ON_STRAY_MAX	8	/* WMT-task frames to look past in one attempt */
#define FUNC_ON_TRY_MAX		6	/* attempts once a refusal may be retried */
#define FUNC_ON_REFUSE_MAX	5	/* refusals to take before giving up */
#define FUNC_ON_REFUSE_MS	500	/* wait between two refusals */
/* HCI on the BT task carries the one-byte packet type in FRONT of the packet, the way the MTK
 * UART transport does: it prepends it on TX (drivers/bluetooth/btmtkuart.c:751) and the h4 layer
 * strips it on RX (the h4_recv_pkt table at :249-253, every receiver hci_recv_frame at :227).
 * STP routes by the header's task nibble, not by that byte (core/stp_core.c:2691). */
#define HCI_PKT_CMD		0x01	/* HCI_COMMAND_PKT */
#define HCI_PKT_EVT		0x04	/* HCI_EVENT_PKT */
#define HCI_EV_COMMAND_COMPLETE	0x0e
#define HCI_EV_COMMAND_STATUS	0xff
/* type | opcode 0x0c03 little-endian | plen 0 -- HCI_OP_RESET, include/net/bluetooth/hci.h:1130.
 * The type byte is payload: the userspace tool's HCI_RESET carried it twice and the chip saw
 * opcode 0x0301 with plen 0x0c, a malformed command, which is why run20's HCI arm read silence. */
static const u8 HCI_RESET[] = { HCI_PKT_CMD, 0x03, 0x0c, 0x00 };
#define GEN_HVR			0x80000000	/* core/include/wmt_ic.h:84-87 */
#define GEN_FVR			0x80000004
#define GEN_HCR			0x80000008
#define GEN_VER_MASK		0xffff
#define PATCH_HDR		28	/* sizeof(WMT_PATCH) */
#define FRAG			1000	/* DEFAULT_PATCH_FRAG_SIZE */
#define RX_MAX			2048

static const char * const wmt_patch_names[] = {
	"ROMv4_be_patch_1_1_hdr.bin",	/* header seq 1 */
	"ROMv4_be_patch_1_0_hdr.bin",	/* header seq 2 */
};
MODULE_FIRMWARE(MTK_CONSYS_FW_PKG("ROMv4_be_patch_1_1_hdr"));
MODULE_FIRMWARE(MTK_CONSYS_FW_PKG("ROMv4_be_patch_1_0_hdr"));
MODULE_FIRMWARE("ROMv4_be_patch_1_1_hdr.bin");
MODULE_FIRMWARE("ROMv4_be_patch_1_0_hdr.bin");

/* the GPL wmt_ic_soc.c arrays */
static const u8 QUERY_STP_CMD[] = { 0x01, 0x04, 0x01, 0x00, 0x04 };
static const u8 SET_STP_CMD[] = { 0x01, 0x04, 0x05, 0x00, 0x03, 0xdb, 0x0e, 0x68, 0x01 };
static const u8 SET_STP_EVT[] = { 0x02, 0x04, 0x02, 0x00, 0x00, 0x03 };
static const u8 RESET_CMD[] = { 0x01, 0x07, 0x01, 0x00, 0x04 };
static const u8 RESET_EVT[] = { 0x02, 0x07, 0x01, 0x00, 0x00 };
static const u8 PATCH_CMD[] = { 0x01, 0x01, 0x00, 0x00, 0x00 };
static const u8 PATCH_EVT[] = { 0x02, 0x01, 0x01, 0x00, 0x00 };
static const u8 PATCH_ADDRESS_CMD[] = {
	0x01, 0x08, 0x10, 0x00, 0x01, 0x01, 0x00, 0x01, 0x3c, 0x02, 0x09, 0x02,
	0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff };
static const u8 PATCH_P_ADDRESS_CMD[] = {
	0x01, 0x08, 0x10, 0x00, 0x01, 0x01, 0x00, 0x01, 0xc4, 0x04, 0x09, 0x02,
	0x00, 0x3f, 0x00, 0x01, 0xff, 0xff, 0xff, 0xff };
static const u8 REG_EVT_OK[] = { 0x02, 0x08, 0x04, 0x00, 0x00, 0x00, 0x00, 0x01 };
#define REG_CMD(a0, a1, a2, a3, v0, v1, v2, v3, m0, m1, m2, m3) { \
	0x01, 0x08, 0x10, 0x00, 0x01, 0x01, 0x00, 0x01, a0, a1, a2, a3, \
	v0, v1, v2, v3, m0, m1, m2, m3 }
static const u8 DLM_CMD[3][20] = {
	REG_CMD(0x60, 0x00, 0x10, 0x80, 0, 0, 0, 0, 0x00, 0x0f, 0x00, 0x00),
	REG_CMD(0x60, 0x00, 0x10, 0x80, 0, 0, 0, 0, 0xf0, 0x00, 0x00, 0x00),
	REG_CMD(0x60, 0x00, 0x10, 0x80, 0, 0, 0, 0, 0x08, 0x00, 0x00, 0x00),
};
static const u8 MCU_CLK_ON[4][20] = {
	REG_CMD(0x10, 0x11, 0x02, 0x81, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x10),
	REG_CMD(0x0c, 0x01, 0x00, 0x80, 0x40, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x00),
	REG_CMD(0x18, 0x11, 0x02, 0x80, 0x07, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x00),
	REG_CMD(0x00, 0x11, 0x02, 0x81, 0x04, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00),
};
static const u8 MCU_CLK_OFF[3][20] = {
	REG_CMD(0x00, 0x11, 0x02, 0x81, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00),
	REG_CMD(0x0c, 0x01, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x00),
	REG_CMD(0x10, 0x11, 0x02, 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10),
};

struct stp {
	struct device *dev;
	void __iomem *btif;
	struct clk *clk;		/* btifc: held only while the BT function is open */
	bool full;
	u8 txseq, txack;
	u8 frame[4 + 5 + FRAG + 2];
	u8 pl[5 + FRAG];
	u8 rx[4 + RX_MAX + 2];
	size_t rx_pos;		/* bytes of the frame in flight, already taken out of the FIFO */
	unsigned long rx_since;	/* when the frame in flight started arriving */
	/* the Bluetooth side (mtk_consys_bt_start): one frame exchange on this byte
	 * pipe at a time, and a poll of the RX FIFO on a work queue -- this DT names
	 * no BTIF interrupt, so nothing tells us a frame arrived.
	 */
	struct mutex lock;
	struct delayed_work rx_work;
	bool open;			/* the pump may run */
	bool bt_on;			/* FUNC_ON(BT) accepted once; the chip drops a
					 * task's frames until its function is on
					 */
	bool asserted;			/* the co-proc's log channel said as much; nothing
					 * after that is framing any more
					 */
	mtk_consys_bt_rx rx_cb;
	void *rx_ctx;
	struct mtk_consys_bt_stats stats;
};

#define STP_POLL_MS		2	/* the Bluetooth pump's idle poll interval */
#define STP_ERR_POLL_MS		20	/* its interval after a frame that did not parse */
#define STP_FRAME_STALL_MS	20	/* how long a partly-arrived frame may sit in the
					 * accumulator before it is thrown away: past this the
					 * tail is not coming, and holding the head would
					 * mis-frame whatever the chip sends next
					 */

static void stp_bt_work(struct work_struct *work);

/* CRC-16, reflected 0xa001, initial 0 (linux/osal.c:59, :338-348) */
static u16 osal_crc16(const u8 *d, int n)
{
	u16 crc = 0;
	int i, b;

	for (i = 0; i < n; i++) {
		crc ^= d[i];
		for (b = 0; b < 8; b++)
			crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
	}
	return crc;
}

/*
 * Take the port over and drain whatever the previous stage left in the RX FIFO, and
 * say how much came out (>= 0) or that it never drained (-ETIMEDOUT).
 * Bounded twice over -- a read count and a 100 ms deadline, the same shape
 * btif_write() uses for THRE and stp_rx_fill() uses for the header. The loop used to
 * be while (LSR_DR) readl(RBR_THR): one stuck data-ready bit holds
 * mtk_consys_wmt_m1() inside it at probe, and a readl that never returns is the
 * same silent stall as the HIF one during the soak, only earlier -- before the
 * console has anything to say.
 */
/* Read the RX FIFO out and throw it away, bounded by a byte count and a deadline. The
 * deadline is what makes this safe: while (LSR_DR) readl(RBR_THR) with one stuck
 * data-ready bit is the same silent stall as the HIF one during the soak, only earlier
 * -- before the console has anything to say (mtk_consys_wmt_m1()'s history).
 */
static int btif_drain(void __iomem *btif, unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);
	int drained = 0;

	while ((readl(btif + BTIF_LSR) & LSR_DR) && drained < BTIF_DRAIN_MAX &&
	       time_before(jiffies, end)) {
		readl(btif + BTIF_RBR_THR);
		drained++;
	}

	return drained;
}

static int btif_init(void __iomem *btif)
{
	int drained;

	writel(0, btif + BTIF_IER);
	writel(0x03, btif + BTIF_LCR);	/* 8N1 */
	writel(0x07, btif + BTIF_FCR);	/* FIFO on, both cleared */
	drained = btif_drain(btif, 100);
	if (readl(btif + BTIF_LSR) & LSR_DR)
		return -ETIMEDOUT;
	return drained;
}

static void btif_write(struct stp *s, const u8 *d, int n)
{
	unsigned long end;
	int i;

	for (i = 0; i < n; i++) {
		end = jiffies + msecs_to_jiffies(100);
		while (!(readl(s->btif + BTIF_LSR) & LSR_THRE) && time_before(jiffies, end))
			cpu_relax();
		writel(d[i], s->btif + BTIF_RBR_THR);
	}
}

/*
 * Take bytes out of the RX FIFO into the frame buffer until @n of them are in hand.
 *
 * What makes this a function and not a loop at the call site: the BTIF FIFO is
 * read-to-drain, so a byte taken out of it is gone. Reading what has arrived of a
 * frame and returning -ETIMEDOUT on the rest -- what btif_read() and a short
 * deadline did -- throws the head of the frame away, and the next pass parses the
 * tail as a new header. integ33 measured the cost: 16 of them in 70 s of LE
 * scanning (`wmt bt: poll: resynced, N bytes drained` with N = 17, 39, 41, 43, 44,
 * one advertising report's worth each, `err 16` against `err 0` on an idle pipe).
 * So the bytes that arrived stay in s->rx between calls and the next call resumes.
 */
static int stp_rx_fill(struct stp *s, int n, unsigned long end)
{
	if (!s->rx_pos)
		s->rx_since = jiffies;
	while (s->rx_pos < n) {
		if (readl(s->btif + BTIF_LSR) & LSR_DR) {
			s->rx[s->rx_pos++] = readl(s->btif + BTIF_RBR_THR) & 0xff;
			continue;
		}
		if (!time_before(jiffies, end))
			break;
		usleep_range(20, 50);
	}

	return s->rx_pos;
}

/* The frame in flight is over, delivered or thrown away: the next byte starts a header. */
static void stp_rx_reset(struct stp *s)
{
	s->rx_pos = 0;
}

/* A frame that has not finished arriving. Nothing was lost -- the bytes are in the
 * accumulator -- so this is a retry, not an error, until the tail stops coming at all:
 * then the head is worth more discarded than kept, because the next frame would be
 * read as its continuation.
 */
static int stp_rx_incomplete(struct stp *s, const char *why, bool quiet, int want)
{
	if (!s->rx_pos) {
		if (!quiet)
			dev_err(s->dev, "wmt %s: no STP header\n", why);
		return -ETIMEDOUT;
	}
	if (time_before(jiffies, s->rx_since + msecs_to_jiffies(STP_FRAME_STALL_MS)))
		return -ETIMEDOUT;

	{
		int dropped = btif_drain(s->btif, 20);

		s->stats.err[MTK_CONSYS_BT_ERR_PART]++;
		dev_err_ratelimited(s->dev, "wmt %s: part: frame stalled at %zu of %d bytes, %d more drained\n",
				    why, s->rx_pos, want, dropped);
		stp_rx_reset(s);
	}

	return -ETIMEDOUT;
}

/* mand: {0x80, task<<4|len_hi, len_lo, 0} + payload + 0x0000; full: seq/ack header + CRC16 */
static void stp_tx(struct stp *s, const u8 *p, int n, int task)
{
	u8 *f = s->frame;

	if (!s->full) {
		f[0] = 0x80;
		f[1] = ((task << 4) & 0xf0) | ((n >> 8) & 0x0f);
		f[2] = n & 0xff;
		f[3] = 0;
		memcpy(f + 4, p, n);
		f[4 + n] = f[5 + n] = 0;
	} else {
		f[0] = 0x80 | ((s->txseq << 3) & 0x38) | (s->txack & 7);
		f[1] = ((task << 4) & 0xf0) | ((n >> 8) & 0x0f);
		f[2] = n & 0xff;
		f[3] = (f[0] + f[1] + f[2]) & 0xff;
		memcpy(f + 4, p, n);
		put_unaligned_le16(osal_crc16(p, n), f + 4 + n);
		s->txseq = (s->txseq + 1) & 7;
	}
	btif_write(s, f, n + 6);
}

static void stp_ack(struct stp *s, u8 seq)
{
	u8 h[4] = { 0x80 | (seq & 7), 0, 0, 0 };

	h[3] = h[0];
	btif_write(s, h, 4);
}

static const char *const stp_err_name[MTK_CONSYS_BT_ERR_MAX] = {
	"len", "mand", "hbits", "hck", "crc", "log",
};

/* Is this firmware log frame the co-proc reporting its own death? The strings are the
 * ones this firmware actually emits, read off the F3's console on integ32: the assert
 * line was `{asser_type=6} , Dump=98`. `asser` is the common prefix of assert,
 * assertion and asser_type, and the dump word is capitalised by the firmware.
 */
static bool stp_log_asserted(const u8 *p, int n)
{
	return strnstr((const char *)p, "asser", n) || strnstr((const char *)p, "Dump", n) ||
	       strnstr((const char *)p, "dump", n) || strnstr((const char *)p, "assert", n);
}

static u32 stp_err_total(const struct stp *s)
{
	u32 i, n = 0;

	for (i = 0; i < MTK_CONSYS_BT_ERR_MAX; i++)
		n += s->stats.err[i];

	return n;
}

/* A frame the parser rejected, named. The six rejections mean different failures: `len`
 * is a length field the header cannot support, `hbits` and `hck` are a header that is not
 * a header (the FIFO is read at an offset -- a lost byte on an interrupt-less pipe),
 * `mand` is the same in mand mode, `crc` is a payload that arrived corrupted, `log` is the
 * co-proc's own log channel carrying the word assert or dump. The poll used to print
 * nothing for any of them and its caller printed one undifferentiated
 * `wmt bt: poll: -5; stopping` before taking the whole BT function down, which is all a
 * 30 s LE scan on integ31 produced (log f3-integ31-checks.txt: the line at 107.576 s,
 * then `sending frame failed (-100)` at 115.645 s because mtk_consys_bt_write() no longer
 * saw an open pipe). Ratelimited: the load that brings it out is a hundred advertising
 * reports a second, and a print per frame would be the new problem.
 */
static int stp_rx_fail(struct stp *s, const char *why, enum mtk_consys_bt_err err,
		       const u8 *h, int n, int task)
{
	s->stats.err[err]++;
	dev_err_ratelimited(s->dev, "wmt %s: %s: hdr %4ph task %d len %d\n", why,
			    err < MTK_CONSYS_BT_ERR_MAX ? stp_err_name[err] : "err", h, task,
			    n);

	return -EIO;
}

/* one payload on task @want into s->rx + 4; returns its length or a negative errno.
 * Frames on other tasks are read, acked and skipped: what identifies the answer is its task, and
 * an answer on the wrong task says the peer's parser for THAT task took our bytes -- run19's
 * HCI_Reset built with the default task came back as the WMT event 02 01 01 00 00, opcode
 * OPCODE_PATCH (core/include/wmt_core.h:404).
 *
 * @want < 0 takes the first frame with a payload on any task. @why NULL means the caller is
 * polling rather than waiting for one answer: the empty-pipe case stays silent, because the
 * poll runs forever on an idle pipe and every empty pass is a -ETIMEDOUT here. A frame that
 * does not parse is a different matter and is named -- see stp_rx_fail().
 */
static int stp_rx_task(struct stp *s, const char *why, unsigned int ms, int want)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);
	u8 *h = s->rx, *p = s->rx + 4;
	bool quiet = !why;
	int n, task, seq;

	if (quiet)
		why = "poll";

	for (;;) {
		if (stp_rx_fill(s, 4, end) < 4)
			return stp_rx_incomplete(s, why, quiet, 4);
		task = (h[1] & 0x70) >> 4;
		n = ((h[1] & 0x0f) << 8) | h[2];
		if (n > RX_MAX) {
			stp_rx_reset(s);
			return stp_rx_fail(s, why, MTK_CONSYS_BT_ERR_LEN, h, n, task);
		}
		if (!s->full) {
			if (h[0] != 0x80) {
				stp_rx_reset(s);
				return stp_rx_fail(s, why, MTK_CONSYS_BT_ERR_MAND, h, n, task);
			}
			if (stp_rx_fill(s, 4 + n + 2, end) < 4 + n + 2)
				return stp_rx_incomplete(s, why, quiet, 4 + n + 2);
		} else {
			if ((h[0] & 0xc0) != 0x80) {
				stp_rx_reset(s);
				return stp_rx_fail(s, why, MTK_CONSYS_BT_ERR_HBITS, h, n, task);
			}
			seq = (h[0] >> 3) & 7;
			if (task == STP_TASK || task == INFO_TASK) {
				/* the firmware's log channel: no CRC, no checksum
				 * (stp_core.c:2155-2161). Its words for an assert are
				 * `{asser_type=6} , Dump=98` (integ32, 105.49 s), which match
				 * neither "assert" nor "dump": the run29 test never fired on a
				 * real assert and the dump came off the FIFO as hbits/len
				 * parse failures instead of being said. `asser` covers assert,
				 * assertion and asser_type; `Dump` is how the firmware
				 * capitalises it. Printed in poll mode too, because a dump
				 * arrives while the pump runs and that is the only copy.
				 */
				if (stp_rx_fill(s, 4 + n, end) < 4 + n)
					return stp_rx_incomplete(s, why, quiet, 4 + n);
				dev_info_ratelimited(s->dev, "wmt %s: firmware log task %d: %.*s\n",
						     why, task, n, p);
				if (stp_log_asserted(p, n)) {
					s->asserted = true;
					s->stats.asserted++;
					stp_rx_reset(s);
					return stp_rx_fail(s, why, MTK_CONSYS_BT_ERR_LOG,
							   h, n, task);
				}
				stp_rx_reset(s);
				continue;
			}
			if (h[3] != ((h[0] + h[1] + h[2]) & 0xff)) {
				stp_rx_reset(s);
				return stp_rx_fail(s, why, MTK_CONSYS_BT_ERR_HCK, h, n, task);
			}
			if (!n) {
				stp_rx_reset(s);
				continue;	/* ack only */
			}
			if (stp_rx_fill(s, 4 + n + 2, end) < 4 + n + 2)
				return stp_rx_incomplete(s, why, quiet, 4 + n + 2);
			if (get_unaligned_le16(p + n) != osal_crc16(p, n)) {
				stp_rx_reset(s);
				return stp_rx_fail(s, why, MTK_CONSYS_BT_ERR_CRC, h, n, task);
			}
			s->txack = seq;
			stp_ack(s, seq);
		}
		stp_rx_reset(s);
		if (want >= 0 && task != want) {
			s->stats.other++;
			continue;
		}
		return n;
	}
}

static int stp_rx(struct stp *s, const char *why, unsigned int ms)
{
	return stp_rx_task(s, why, ms, WMT_TASK);
}

static int wmt_do(struct stp *s, const u8 *cmd, int clen, const u8 *want, const char *why)
{
	int n;

	stp_tx(s, cmd, clen, WMT_TASK);
	n = stp_rx(s, why, 2000);
	if (n < 0)
		return n;
	if (want && (n < 2 || memcmp(s->rx + 4, want, 2))) {
		dev_err(s->dev, "wmt %s: event %*ph\n", why, min(n, 16), s->rx + 4);
		return -EIO;
	}
	return n;
}

/*
 * FUNC_ON(BT): the bytes wmt_func_ctrl() sends for WMTDRV_TYPE_BT
 * (01 06 02 00 00 01). The event is 02 06 01 00 <status>: eType,
 * eOpCode, u2SduLen, then aucParam[0] (wmt_core.c:455-468,
 * wmt_core.h:409). u2SduLen is WMT_STS_LEN, exactly 1
 * (wmt_core.c:469, :506-511). Status is payload byte 4. One resend
 * if the first wait returns nothing, and both attempts share the one
 * budget the driver allows this op: MAX_FUNC_ON_TIME 18500 ms
 * (core/include/wmt_lib.h:86-88, waited by core/wmt_exp.c:157).
 *
 * A frame on the WMT task is not thereby an answer to this command. The
 * firmware also publishes its LTE-coexistence IDC indications here: the
 * opcode is not in ENUM_OPCODE (which stops at OPCODE_INT = 8, wmt_core.h:412),
 * and the only 0x16 in the GPL tree is WMT_IDC_TX_OPCODE_LTE_CONNECTION_STAS
 * (linux/include/wmt_idc.h:37), an IDC family sent as a WMT operation with the
 * opcode at payload byte 1 (core/wmt_lib.c:828-843) under the IDC header
 * {direction, opcode, u16 len} (linux/wmt_idc.c:120-123). So a frame that is
 * not the FUNC_CTRL event is logged and looked past, the way the vendor's
 * wmt_lib worker re-queues the op and wmt_core_rx_flush(WMT_TASK_INDX)
 * (core/wmt_core.c:425, used at :1583, :1594, :1617) drops stale WMT-task
 * events before trusting the next read. The vendor's own wmt_func_ctrl_cmd()
 * stops on an opcode mismatch (core/wmt_core.c:499-503) because its worker
 * retries the whole op; a driver with no worker has to keep waiting here.
 */
static int wmt_func_on_bt(struct stp *s)
{
	static const u8 cmd[] = { 0x01, 0x06, 0x02, 0x00, 0x00, 0x01 };
	unsigned long end = jiffies + msecs_to_jiffies(18500);
	int refused = 0;
	int tries = bt_refuse_retry ? FUNC_ON_TRY_MAX : 2;
	u8 *p;
	int n, try, stray;

	if (s->bt_on) {
		/* The function is on and nothing here ever turns it off (there is no
		 * FUNC_OFF on this path), so a second send goes into an already-on BT
		 * core. integ32 is what that costs: bt_func_on=1 took it at load, the
		 * open -- which could not see that, because only this function's caller
		 * used to record the accept -- sent it again 0.56 s later, and the next
		 * thing the console said was the co-proc's own assert.
		 */
		dev_info(s->dev, "wmt: FUNC_ON(BT): the BT function is already on, not sending it twice\n");
		return 0;
	}

	for (try = 0; try < tries; try++) {
		stp_tx(s, cmd, sizeof(cmd), WMT_TASK);
		for (stray = 0; stray <= FUNC_ON_STRAY_MAX; stray++) {
			n = stp_rx(s, "FUNC_ON(BT)",
				   time_after(end, jiffies) ?
				   jiffies_to_msecs(end - jiffies) : 0);
			if (n == -EIO) {
				/* The pipe stopped framing: the peer is not answering in
				 * frames at all, so a duplicate of the same command cannot
				 * help. This used to fall into the try loop's resend, which
				 * is how integ32 put six FUNC_ON(BT) at an asserting
				 * co-proc (the hbits/len lines over its dump text are the
				 * trace, and `try N: no event (-5)` was each round).
				 */
				dev_err(s->dev, "wmt: FUNC_ON(BT): the pipe stopped framing (%d); not resending\n",
					n);
				return -EIO;
			}
			if (n < 0) {
				dev_info(s->dev, "wmt: FUNC_ON(BT) try %d: no event (%d)\n",
					 try + 1, n);
				break;
			}
			p = s->rx + 4;
			/* Print the whole answer, not the first 16 bytes of it: the STP header
			 * says which task the frame arrived on ((h[1] & 0x70) >> 4, the task
			 * field of include/stp_exp.h), and the WMT header's own three fields --
			 * eType, eOpCode (core/include/wmt_core.h:389) and the 16-bit u2SduLen
			 * -- say what answered. Capping at 16 hid the length of the frame the
			 * F3 actually sent, and the line read as a refusal when it was a
			 * shape we had no name for.
			 */
			if (n < 4 || p[0] != 0x02 || p[1] != OPCODE_FUNC_CTRL) {
				dev_info(s->dev,
					 "wmt: FUNC_ON(BT): not the event, keeping: hdr %4ph task %d n=%d eType 0x%02x eOpCode 0x%02x u2SduLen %u payload %*ph%s\n",
					 s->rx, (s->rx[1] & 0x70) >> 4, n, p[0], p[1],
					 n >= 4 ? get_unaligned_le16(p + 2) : 0,
					 min_t(int, n, 64), p,
					 n > 64 ? " (truncated)" : "");
				continue;
			}
			if (n < 5 || get_unaligned_le16(p + 2) != 1) {
				dev_err(s->dev, "wmt: FUNC_ON(BT): n %d, u2SduLen %u, not WMT_STS_LEN 1\n",
					n, get_unaligned_le16(p + 2));
				return -EIO;
			}
			if (p[4] != 0) {
				dev_err(s->dev, "wmt: FUNC_ON(BT) refused, status %u %*ph\n",
					p[4], min(n, 16), p);
				/* A refusal inside the co-proc's own bring-up is a timing
				 * answer, not a no: on integ29 the attempt BlueZ made when
				 * it powered the adapter on (71.58 s, 68 ms after
				 * mtk_consys.bt.0 was added) was refused while the Wi-Fi
				 * worker still had WIFI_RAM_CODE_6759 to load -- its init
				 * completed at 73.04 s -- and the same frame was accepted
				 * at 78.78 s, right behind three coex IDC indications. So
				 * within the same budget, send it again.
				 */
				if (!bt_refuse_retry || refused >= FUNC_ON_REFUSE_MAX ||
				    !time_after(end, jiffies))
					return -EIO;
				refused++;
				msleep(FUNC_ON_REFUSE_MS);
				break;
			}
			dev_info(s->dev, "wmt: FUNC_ON(BT) accepted %*ph\n", min(n, 16), p);
			s->bt_on = true;
			return 0;
		}
	}
	return -ETIMEDOUT;
}

/*
 * The first HCI command after FUNC_ON(BT), from the kernel, on the task the BT core listens on.
 * One HCI_Reset (HCI_OP_RESET 0x0c03, include/net/bluetooth/hci.h:1130) as {type, opcode LE, plen}
 * on STP task 0 (BT_TASK_INDX, include/stp_exp.h:44), answered by an HCI event on that same task.
 * It never fails the WMT bring-up: this is an arm, and its result is the dev_info line. Six seconds
 * over two sends, because a chip that has just taken FUNC_ON(BT) is answering on a task it has not
 * been asked to use before.
 */
static int hci_reset_bt(struct stp *s)
{
	unsigned long end = jiffies + msecs_to_jiffies(6000);
	u8 *p;
	int n, try;

	for (try = 0; try < 2; try++) {
		dev_info(s->dev, "wmt: HCI_Reset on the BT task, payload %*ph\n",
			 (int)sizeof(HCI_RESET), HCI_RESET);
		stp_tx(s, HCI_RESET, sizeof(HCI_RESET), BT_TASK);
		n = stp_rx_task(s, "HCI_Reset",
				time_after(end, jiffies) ?
				jiffies_to_msecs(end - jiffies) : 0, BT_TASK);
		if (n < 0) {
			dev_info(s->dev, "wmt: HCI_Reset try %d: no answer (%d)\n", try + 1, n);
			continue;
		}
		p = s->rx + 4;
		dev_info(s->dev, "wmt: HCI_Reset answered on task %d, n=%d %*ph\n",
			 (s->rx[1] & 0x70) >> 4, n, min_t(int, n, 16), p);
		if (n >= 7 && p[0] == HCI_PKT_EVT && p[1] == HCI_EV_COMMAND_COMPLETE)
			dev_info(s->dev, "wmt: HCI_Reset COMMAND_COMPLETE opcode 0x%02x%02x status %u -- the BT core answers HCI on the BT task\n",
				 p[5], p[4], p[6]);
		else if (n >= 7 && p[0] == HCI_PKT_EVT && p[1] == HCI_EV_COMMAND_STATUS)
			dev_info(s->dev, "wmt: HCI_Reset COMMAND_STATUS opcode 0x%02x%02x status %u\n",
				 p[6], p[5], p[3]);
		else
			dev_err(s->dev, "wmt: HCI_Reset: not an HCI event on the BT task (type 0x%02x code 0x%02x)\n",
				n >= 1 ? p[0] : 0, n >= 2 ? p[1] : 0);
		return 0;
	}
	dev_info(s->dev, "wmt: HCI_Reset: nothing on the BT task with FUNC_ON(BT) accepted -- the STP link works and the BT core has no HCI entity listening on task 0. That is the BT patch question (run25), not this link\n");
	return -ETIMEDOUT;
}

/* WMT_SET_REG_CMD as a read (wmt_core.c:219-227, :627-634); event value at [12] */
static int wmt_reg_read(struct stp *s, u32 addr, u32 mask, u32 *val, const char *why)
{
	u8 c[20] = { 0x01, 0x08, 0x10, 0x00, 2, 1, 0, 1 };
	int n;

	put_unaligned_le32(addr, c + 8);
	put_unaligned_le32(mask, c + 16);
	n = wmt_do(s, c, sizeof(c), NULL, why);
	if (n < 0)
		return n;
	if (n < 16 || s->rx[4] != 0x02 || s->rx[5] != 0x08 || s->rx[8] != 0) {
		dev_err(s->dev, "wmt %s: bad REG event %*ph\n", why, min(n, 16), s->rx + 4);
		return -EIO;
	}
	*val = get_unaligned_le32(s->rx + 4 + 12) & mask;
	return 0;
}

static int wmt_patch(struct stp *s, const u8 *blob, size_t len, int idx)
{
	const u8 *body = blob + PATCH_HDR;
	size_t blen = len - PATCH_HDR, off;
	int n, f = 0, nfrag = DIV_ROUND_UP(blen, FRAG);
	u8 c[20];

	memcpy(c, PATCH_ADDRESS_CMD, sizeof(c));
	c[8] = 0x18;
	c[9] = 0x05;		/* the ROMv4 base, wmt_ic_soc.c:2908-2911 */
	n = wmt_do(s, c, sizeof(c), REG_EVT_OK, "patch address");
	if (n < 0)
		return n;
	memcpy(c, PATCH_P_ADDRESS_CMD, sizeof(c));
	c[8] = 0x7c;
	c[9] = 0x0b;		/* the second patch-address register, :2912-2913 */
	c[12] = 0;
	c[13] = blob[0x19];
	c[14] = blob[0x1a];
	c[15] = blob[0x1b];	/* the header's address bytes, :2952-2955 */
	n = wmt_do(s, c, sizeof(c), REG_EVT_OK, "part patch address");
	if (n < 0)
		return n;
	for (off = 0; off < blen; off += FRAG, f++) {
		size_t k = min_t(size_t, blen - off, FRAG);

		memcpy(s->pl, PATCH_CMD, 5);
		put_unaligned_le16(1 + k, s->pl + 2);
		s->pl[4] = f == nfrag - 1 ? 3 : (f == 0 ? 1 : 2);	/* :3005-3011 */
		memcpy(s->pl + 5, body + off, k);
		stp_tx(s, s->pl, 5 + k, WMT_TASK);
		n = stp_rx(s, "patch fragment", 2000);
		if (n < 0)
			return n;
		if (n != sizeof(PATCH_EVT) || memcmp(s->rx + 4, PATCH_EVT, n)) {
			dev_err(s->dev, "wmt patch %d fragment %d: event %*ph\n", idx, f + 1,
				min(n, 16), s->rx + 4);
			return -EIO;
		}
	}
	dev_info(s->dev, "wmt: patch %d: %d fragments acked\n", idx, nfrag);
	n = wmt_do(s, RESET_CMD, sizeof(RESET_CMD), RESET_EVT, "wmt reset");
	return n < 0 ? n : 0;
}

int mtk_consys_wmt_m1(struct stp *s, int *bt_ret)
{
	struct device *dev = s->dev;
	const struct firmware *fw[2] = { };
	u32 hcr, hw, fwv;
	int i, ret, bt = 0;

	if (bt_ret)
		*bt_ret = 0;

	for (i = 0; i < 2; i++) {
		ret = mtk_consys_request_firmware(&fw[i], wmt_patch_names[i], dev, false);
		if (ret) {
			dev_err(dev, "wmt: %s: %d\n", wmt_patch_names[i], ret);
			goto out_fw;
		}
		/* header byte 0x18: count << 4 | seq (the stock wmt_launcher's read) */
		if (fw[i]->size <= PATCH_HDR + 0x1c || (fw[i]->data[0x18] >> 4) != 2 ||
		    (fw[i]->data[0x18] & 0xf) != i + 1) {
			dev_err(dev, "wmt: %s: not patch %d of 2\n", wmt_patch_names[i], i + 1);
			ret = -EINVAL;
			goto out_fw;
		}
	}
	ret = btif_init(s->btif);
	if (ret < 0) {
		dev_err(dev, "wmt: BTIF data ready never cleared after 100 ms, no WMT\n");
		goto out;
	}

	ret = wmt_reg_read(s, GEN_HCR, GEN_VER_MASK, &hcr, "GEN_HCR");
	if (!ret)
		ret = wmt_reg_read(s, GEN_HVR, GEN_VER_MASK, &hw, "GEN_HVR");
	if (!ret)
		ret = wmt_reg_read(s, GEN_FVR, GEN_VER_MASK, &fwv, "GEN_FVR");
	if (ret)
		goto out;
	dev_info(dev, "wmt: hwcode 0x%x hw_ver 0x%x fw_ver 0x%x\n", hcr, hw, fwv);

	/* _wmt_soc_mode_ctrl(FULL), wmt_ic_soc.c:1133-1176 */
	ret = wmt_do(s, QUERY_STP_CMD, sizeof(QUERY_STP_CMD), NULL, "query stp");
	if (ret >= 0)
		ret = wmt_do(s, SET_STP_CMD, sizeof(SET_STP_CMD), SET_STP_EVT, "set stp");
	if (ret < 0)
		goto out;
	s->full = true;
	usleep_range(10000, 11000);
	ret = wmt_do(s, QUERY_STP_CMD, sizeof(QUERY_STP_CMD), NULL, "query stp (full)");
	if (ret < 0)
		goto out;

	/* mtk_wcn_soc_sw_init(): DLM, MCU clock up, the patches, MCU clock down (:1246-1316) */
	for (i = 0; i < 3 && ret >= 0; i++)
		ret = wmt_do(s, DLM_CMD[i], 20, REG_EVT_OK, "dlm power");
	for (i = 0; i < 4 && ret >= 0; i++)
		ret = wmt_do(s, MCU_CLK_ON[i], 20, REG_EVT_OK, "mcu clock up");
	if (ret < 0)
		goto out;
	for (i = 0; i < 2; i++) {
		ret = wmt_patch(s, fw[i]->data, fw[i]->size, i + 1);
		if (ret)
			goto out;
	}
	for (i = 0; i < 3 && ret >= 0; i++)
		ret = wmt_do(s, MCU_CLK_OFF[i], 20, REG_EVT_OK, "mcu clock down");
	if (ret < 0)
		goto out;
	ret = wmt_reg_read(s, GEN_HVR, GEN_VER_MASK, &hw, "GEN_HVR after");
	if (!ret)
		ret = wmt_reg_read(s, GEN_FVR, GEN_VER_MASK, &fwv, "GEN_FVR after");
	if (!ret)
		dev_info(dev, "wmt: after the patches hw_ver 0x%x fw_ver 0x%x\n", hw, fwv);
	if (!ret && bt_func_on) {
		bt = wmt_func_on_bt(s);
		if (!bt && bt_hci_reset)
			hci_reset_bt(s);
		else if (bt && bt_hci_reset)
			dev_info(dev, "wmt: bt_hci_reset set but FUNC_ON(BT) did not accept (%d); no HCI sent\n",
				 bt);
	} else if (bt_hci_reset) {
		dev_info(dev, "wmt: bt_hci_reset needs bt_func_on=1 -- the chip drops a frame whose task's function is inactive; no HCI sent\n");
	}
	if (bt_ret)
		*bt_ret = bt;
out:
	/* The STP state is mtk_consys's now, not this function's: the Bluetooth pump
	 * reads the same byte pipe after the run. mtk_consys_stp_free() releases it.
	 */
out_fw:
	for (i = 0; i < 2; i++)
		release_firmware(fw[i]);
	return ret;
}

/* ---- the STP link itself, and the Bluetooth side of it ---- */

struct stp *mtk_consys_stp_alloc(struct device *dev, void __iomem *btif, struct clk *clk)
{
	struct stp *s = kzalloc(sizeof(*s), GFP_KERNEL);

	if (!s)
		return NULL;
	s->dev = dev;
	s->btif = btif;
	s->clk = clk;
	mutex_init(&s->lock);
	INIT_DELAYED_WORK(&s->rx_work, stp_bt_work);
	return s;
}

void mtk_consys_stp_free(struct stp *s)
{
	if (!s)
		return;
	mutex_lock(&s->lock);
	WRITE_ONCE(s->open, false);
	s->rx_cb = NULL;
	mutex_unlock(&s->lock);
	cancel_delayed_work_sync(&s->rx_work);
	kfree(s);
}

/*
 * The Bluetooth pump. BTIF has no interrupt in this DT -- the consys node takes
 * btif@1100c000 as a register window (the M2 doc's finding: the 8250 must not own
 * it because its startup drains the RX FIFO) and the driver requests only the
 * Wi-Fi HIF interrupt -- so the only way to learn a frame arrived is to read the
 * FIFO. Every pass takes the pipe with a trylock: a WMT exchange (probe, or a
 * runtime WMT op) owns it for as long as it waits for its answer, and the poll
 * simply comes back later. Re-polls immediately after a frame came out, so a burst
 * costs one work queue handoff per frame, not one poll interval.
 *
 * A frame that fails to parse is drained and counted, not fatal: the only thing that
 * stops this worker is the BT function closing. It owns no link state, and taking the
 * pipe down because one header did not read also takes the send path down with it.
 */
static void stp_bt_work(struct work_struct *work)
{
	struct stp *s = container_of(to_delayed_work(work), struct stp, rx_work);
	int n, got = 0, miss = 0;

	if (!READ_ONCE(s->open))
		return;
	if (mutex_trylock(&s->lock)) {
		for (;;) {
			n = stp_rx_task(s, NULL, 0, BT_TASK);
			if (n == -ETIMEDOUT)
				break;
			if (n < 0) {
				if (s->asserted) {
					/* Nothing after a co-proc assert is a frame: the bytes
					 * coming out of the FIFO are its dump, and the tally
					 * integ32 left behind (err 12, then 18, for two open
					 * attempts) is that text being counted as hbits and len.
					 * The log frames themselves are printed where they are
					 * read, so say it once here and stop the pump -- only a
					 * WMT restart is left.
					 */
					dev_info_once(s->dev, "wmt bt: co-proc asserted; the pump stops, the dump above is the reason\n");
					break;
				}
				/* A frame that does not parse is a lost byte on a pipe
				 * with no interrupt, not a dead link: the bytes behind a
				 * header we could not read are not a frame either, so
				 * throw them out and come back on the next poll. The pump
				 * used to set open = false here, which stopped the receive
				 * path for good AND failed every later send with -ENETDOWN
				 * -- that is the LE scan on integ31 dying 4 s in
				 * (f3-integ31-checks.txt: `wmt bt: poll: -5; stopping` at
				 * 107.576 s, `sending frame failed (-100)` at 115.645 s,
				 * Disable scan timed out in user space). Only close ends
				 * the pump now. What we discard can include a good frame;
				 * a lost advertising report is the cheaper failure, and
				 * bt_stats counts both.
				 */
				int drained = btif_drain(s->btif, 20);

				/* With the drain: the accumulator starts on the boundary
				 * too, or the next poll would resume a frame whose head we
				 * just threw away.
				 */
				stp_rx_reset(s);
				if (!miss)
					dev_info(s->dev,
						 "wmt bt: poll: resynced, %d bytes drained, pipe open\n",
						 drained);
				miss++;
				break;
			}
			if (miss) {
				dev_info(s->dev,
					 "wmt bt: poll: flowing again after %d parse errors (%u total)\n",
					 miss, stp_err_total(s));
				miss = 0;
			}
			if (!s->rx_cb)
				continue;
			if (n < 2) {
				s->stats.bad++;
				continue;
			}
			got++;
			s->stats.rx++;
			s->rx_cb(s->rx_ctx, s->rx + 4, n);
		}
		mutex_unlock(&s->lock);
	}
	if (READ_ONCE(s->open) && !s->asserted)
		schedule_delayed_work(&s->rx_work,
				      msecs_to_jiffies(got || s->rx_pos ? 0 :
							     (miss ? STP_ERR_POLL_MS :
								      STP_POLL_MS)));
}

/*
 * Bring the BT function up and start the pump. FUNC_ON(BT) is sent by the first thing
 * that needs the BT function to be on, and only once: wmt_func_on_bt() records the
 * accept in s->bt_on itself, so the load-time bt_func_on=1 arm and this open cannot
 * each send one -- that pair is what asserted the co-proc on integ32 (run33). A reopen
 * after a close does not send another either, because nothing on this path ever sends
 * FUNC_OFF, so the function is still on and the chip's BT core says so the way the
 * vendor's own bt_drv does (`BT already on!`, run31's stock RE). The clock is taken
 * here and dropped in stop(), the way btmtkuart_open() takes its own (:430, :470).
 */
int mtk_consys_bt_start(struct stp *s, mtk_consys_bt_rx rx, void *ctx)
{
	int ret;

	if (!s || !s->full)
		return -ENOTCONN;	/* the WMT run never got the link into full mode */
	if (s->open)
		return -EBUSY;
	if (s->asserted) {
		/* The co-proc reported its own assert on the log channel. Its state is not
		 * recoverable by asking again -- that is what integ32 did, twelve times over
		 * two open attempts -- so fail the open with the reason and leave the module
		 * reload as the way back.
		 */
		dev_err(s->dev, "wmt bt: the co-proc asserted (%u log frames); not opening, reload the module after the WMT run\n",
			s->stats.asserted);
		return -EIO;
	}

	ret = clk_prepare_enable(s->clk);
	if (ret)
		return ret;

	mutex_lock(&s->lock);
	if (!s->bt_on) {
		ret = wmt_func_on_bt(s);
		if (ret) {
			mutex_unlock(&s->lock);
			clk_disable_unprepare(s->clk);
			return ret;
		}
	} else {
		/* Named, because the second `hciconfig hci0 up` on integ33 printed
		 * neither `accepted` nor a refusal, and silence is not an answer: this is
		 * the reopen, the function is still on from the first open, and nothing
		 * went to the firmware.
		 */
		dev_info(s->dev, "wmt bt: FUNC_ON(BT) already done at the first open, not sent again\n");
	}
	s->rx_cb = rx;
	s->rx_ctx = ctx;
	WRITE_ONCE(s->open, true);
	mutex_unlock(&s->lock);

	schedule_delayed_work(&s->rx_work, 0);
	dev_info(s->dev, "wmt bt: BT function on; polling BTIF for task %d frames\n", BT_TASK);
	return 0;
}

void mtk_consys_bt_stop(struct stp *s)
{
	if (!s)
		return;
	mutex_lock(&s->lock);
	WRITE_ONCE(s->open, false);
	s->rx_cb = NULL;
	s->rx_ctx = NULL;
	mutex_unlock(&s->lock);
	cancel_delayed_work_sync(&s->rx_work);
	clk_disable_unprepare(s->clk);
	dev_info(s->dev, "wmt bt: BT function closed, tx %u rx %u bad %u other %u err %u asserted %u\n",
		 s->stats.tx, s->stats.rx, s->stats.bad, s->stats.other, stp_err_total(s),
		 s->stats.asserted);
}

/*
 * One HCI frame on the BT task. The frame is the H4 frame, type byte included:
 * the STP header carries no packet type, and the chip's BT core reads that byte
 * (measured on the F3: the answer to {01 03 0c 00} was 04 0e 04 01 03 0c 00 on
 * task 0, run28). @len is bounded by the STP MTU the frame buffer was sized for.
 */
int mtk_consys_bt_write(struct stp *s, const void *pkt, size_t len)
{
	int ret = 0;

	if (!s || !len || len > FRAG)
		return -E2BIG;
	mutex_lock(&s->lock);
	if (!s->open || !s->full) {
		ret = -ENETDOWN;
	} else {
		stp_tx(s, pkt, len, BT_TASK);
		s->stats.tx++;
	}
	mutex_unlock(&s->lock);
	return ret;
}

void mtk_consys_stp_stats(struct stp *s, struct mtk_consys_bt_stats *st)
{
	if (!s || !st)
		return;
	mutex_lock(&s->lock);
	*st = s->stats;
	mutex_unlock(&s->lock);
}
