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
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/soc/mediatek/mtk-consys.h>

#include "mtk-consys-wmt.h"

#define BTIF_RBR_THR		0x00
#define BTIF_IER		0x04
#define BTIF_FCR		0x08
#define BTIF_LCR		0x0c
#define BTIF_LSR		0x14
#define LSR_DR			BIT(0)
#define LSR_THRE		BIT(5)

#define WMT_TASK		4	/* include/stp_exp.h */
#define STP_TASK		5
#define INFO_TASK		6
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
	bool full;
	u8 txseq, txack;
	u8 frame[4 + 5 + FRAG + 2];
	u8 pl[5 + FRAG];
	u8 rx[4 + RX_MAX + 2];
};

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

static void btif_init(void __iomem *btif)
{
	writel(0, btif + BTIF_IER);
	writel(0x03, btif + BTIF_LCR);	/* 8N1 */
	writel(0x07, btif + BTIF_FCR);	/* FIFO on, both cleared */
	while (readl(btif + BTIF_LSR) & LSR_DR)
		readl(btif + BTIF_RBR_THR);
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

static int btif_read(struct stp *s, u8 *d, int n, unsigned long end)
{
	int got = 0;

	while (got < n) {
		if (readl(s->btif + BTIF_LSR) & LSR_DR) {
			d[got++] = readl(s->btif + BTIF_RBR_THR) & 0xff;
			continue;
		}
		if (!time_before(jiffies, end))
			break;
		usleep_range(20, 50);
	}
	return got;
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

/* one WMT payload into s->rx + 4; returns its length or a negative errno */
static int stp_rx(struct stp *s, const char *why, unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);
	u8 *h = s->rx, *p = s->rx + 4;
	int n, task, seq;

	for (;;) {
		if (btif_read(s, h, 4, end) < 4) {
			dev_err(s->dev, "wmt %s: no STP header\n", why);
			return -ETIMEDOUT;
		}
		task = (h[1] & 0x70) >> 4;
		n = ((h[1] & 0x0f) << 8) | h[2];
		if (n > RX_MAX) {
			dev_err(s->dev, "wmt %s: frame of %d bytes (%4ph)\n", why, n, h);
			return -EIO;
		}
		if (!s->full) {
			if (h[0] != 0x80) {
				dev_err(s->dev, "wmt %s: not a mand header %4ph\n", why, h);
				return -EIO;
			}
			if (btif_read(s, p, n + 2, end) < n + 2)
				return -ETIMEDOUT;
		} else {
			if ((h[0] & 0xc0) != 0x80)
				return -EIO;
			seq = (h[0] >> 3) & 7;
			if (task == STP_TASK || task == INFO_TASK) {
				/* the firmware's log channel: no CRC, no checksum (stp_core.c:2155-2161) */
				btif_read(s, p, n, end);
				dev_info(s->dev, "wmt %s: firmware log task %d: %.*s\n", why, task,
					 n, p);
				if (strnstr((char *)p, "assert", n) || strnstr((char *)p, "dump", n))
					return -EIO;
				continue;
			}
			if (h[3] != ((h[0] + h[1] + h[2]) & 0xff)) {
				dev_err(s->dev, "wmt %s: header checksum\n", why);
				return -EIO;
			}
			if (!n)
				continue;	/* ack only */
			if (btif_read(s, p, n + 2, end) < n + 2)
				return -ETIMEDOUT;
			if (get_unaligned_le16(p + n) != osal_crc16(p, n)) {
				dev_err(s->dev, "wmt %s: CRC\n", why);
				return -EIO;
			}
			s->txack = seq;
			stp_ack(s, seq);
		}
		if (task != WMT_TASK)
			continue;
		return n;
	}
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

int mtk_consys_wmt_m1(struct device *dev, void __iomem *btif)
{
	const struct firmware *fw[2] = { };
	u32 hcr, hw, fwv;
	struct stp *s;
	int i, ret;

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
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s) {
		ret = -ENOMEM;
		goto out_fw;
	}
	s->dev = dev;
	s->btif = btif;
	btif_init(btif);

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
out:
	kfree(s);
out_fw:
	for (i = 0; i < 2; i++)
		release_firmware(fw[i]);
	return ret;
}
